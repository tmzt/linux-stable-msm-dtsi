# mmci: don't consume next_data when host_cookie is unset

Status: local fix applied, upstream submission TBD.
Affects: `drivers/mmc/host/mmci.c` — present in every tree checked.

Verified absent on 2026-06-13 against:

- `torvalds/linux master` at
  [062871f1371b2e02a272ff5279c6479aff0a37ef](https://github.com/torvalds/linux/commit/062871f1371b2e02a272ff5279c6479aff0a37ef)
  ("Merge tag 'pinctrl-v7.1-3' ...") — `mmci_dmae_get_next_data` is
  character-identical to ours.
- `gregkh/linux linux-6.12.y` (our baseline's stable line) — no
  commits have touched `drivers/mmc/host/mmci.c` since Dec 2023, so
  6.12.91 == 6.12.y tip on this file. No backport candidate landed.
- `lore.kernel.org` text search for `mmci_dmae_get_next_data` and
  `mmci next_data` returned only 2018-era STM32 patches; no in-flight
  fix for this specific issue (couldn't reach
  `storulf/linux next` directly to confirm absence in the mmc tree;
  worth re-checking via `git fetch` before submission).
Scope: every mmci variant that uses the generic dmae path
(`variant_arm`, `variant_qcom`, `variant_qcom_dml`, `variant_qcom_adm`,
`variant_st_micro_*`, `variant_ux500`).

## Symptom

WARN at the sanity check inside `mmci_dmae_get_next_data` followed by
silent data corruption / deadlock:

```
WARNING: drivers/mmc/host/mmci.c:1261 mmci_dmae_get_next_data+0x60/0x7c
Call trace:
  mmci_dmae_get_next_data from mmci_request
  mmci_request from mmc_start_request
  mmc_start_request from mmc_wait_for_req
  mmc_wait_for_req from mmc_send_adtc_data
  mmc_send_adtc_data from mmc_get_ext_csd
  mmc_get_ext_csd from mmc_select_bus_width
  mmc_select_bus_width from mmc_init_card
  mmc_init_card from mmc_hw_reset
  mmc_hw_reset from mmc_blk_reset
  mmc_blk_reset from mmc_blk_mq_rw_recovery
  ...from blk_mq_dispatch_rq_list
  ...from blkdev_writepages (writeback of a buffered dd write)
```

After the WARN the `dd` (or whichever userspace process was queuing
writes) goes D-state in `__filemap_fdatawait` or never returns from
`close(2)` — its request was completed by mmci as if it had been
prepared, but with the wrong descriptor (a read using a write's TX
descriptor or vice versa). The data plane sees no start bit and
DATATIMEOUT fires, or never fires at all.

## Root cause

mmc-core's two-phase request submission overlaps prep and execution.
For block-layer-issued requests:

1. `mmci_pre_req(N+1)` runs in parallel with execution of request N:
   - `mmci_dmae_prep_data(next=true)` stages a descriptor + channel
     for N+1 in `dmae->next_data`.
   - `mmci_prep_data()` stamps `data->host_cookie = ++host->next_cookie`.
2. Later, `mmci_request(N+1)` calls `mmci_get_next_data(N+1->data)`:
   - The sanity-check passes (cookie set).
   - `next_data` is moved into `dmae->desc_current` + `dmae->cur`.
   - `mmci_dma_start → mmci_prep_data(next=false)` sees the current
     fields populated and returns 0 (already prepped).

Now consider internal ADTC commands issued via `mmc_send_adtc_data`:
they go through `mmc_wait_for_req` directly, which does **not** call
`host->ops->pre_req`. So:

- `data->host_cookie = 0`.
- No descriptor was staged for this request.

This is fine when `next_data` is empty (no block-layer request pre_req'd).
But during **`mmc_blk_mq_rw_recovery → mmc_hw_reset → mmc_init_card`**,
mmc-core re-runs full eMMC init (including `mmc_get_ext_csd` → an
ADTC read). The block layer at that point still has the next write
request in `next_data` (pre_req'd before the failing write that
triggered recovery).

The current `mmci_dmae_get_next_data` does:

```c
WARN_ON(!data->host_cookie && (next->desc || next->chan));

dmae->desc_current = next->desc;
dmae->cur = next->chan;
next->desc = NULL;
next->chan = NULL;
```

The WARN fires (correctly diagnosing that something's wrong) — but
the function then **steals the staged write descriptor and TX channel
and hands them to the EXT_CSD READ**. The subsequent `mmci_dma_start →
mmci_prep_data(next=false)` sees `dmae->cur && desc_current` populated
and returns 0 ("already prepped"), so the EXT_CSD READ is dispatched
with a write descriptor.

Result: the controller's DPSM is armed in the wrong direction relative
to what the CMD is doing, the data plane stalls, and the request never
completes. Recovery is then stuck inside recovery, and any userspace
waiting on the original IO is stuck in D-state forever.

## Fix

Treat the WARN's prediction as authoritative. When `data->host_cookie`
is unset, the request did not go through `pre_req`, and `next_data`
(if populated) belongs to a different, queued request. Don't consume
it; let the internal ADTC's later `mmci_prep_data(next=false)` call
run a fresh inline prep into `dmae->cur / desc_current`.

Keep the WARN — stale `next_data` with no consumer is still a real
mmc-core bookkeeping bug (staged prep was neither consumed nor
unprep'd before an unrelated internal command). We just shouldn't
*act* on it the dangerous way.

```c
void mmci_dmae_get_next_data(struct mmci_host *host, struct mmc_data *data)
{
        struct mmci_dmae_priv *dmae = host->dma_priv;
        struct mmci_dmae_next *next = &dmae->next_data;

        if (!host->use_dma)
                return;

        /*
         * Internal ADTC reads from mmc-core (e.g. mmc_get_ext_csd
         * called via mmc_send_adtc_data from the recovery path) don't
         * go through mmci_pre_req, so host_cookie is 0. If next_data
         * is populated here, mmc-core staged a prep for a queued
         * request and then issued an unrelated internal command
         * without consuming or unprepping that staged state. WARN so
         * the misbehavior is visible, then bail: consuming next_data
         * here would hand a write descriptor / TX channel to a read
         * CMD and hang the data plane.
         */
        if (!data->host_cookie) {
                WARN_ON(next->desc || next->chan);
                return;
        }

        dmae->desc_current = next->desc;
        dmae->cur = next->chan;
        next->desc = NULL;
        next->chan = NULL;
}
```

## Verification

Local reproduction (HTC Speedy, MSM7x30, variant_qcom_adm):

- Before: `dd if=... of=/dev/mmcblk0p22 bs=512` triggers writeback in
  `close(2)`; some write fails (DAT0 timing margin on this SoC's
  ADM-DMA path); `mmc_blk_mq_rw_recovery` fires; the WARN above
  appears; dd D-states permanently; sync hangs; watchdog reboots.
- After (TBD): the recovery's internal `mmc_get_ext_csd` runs through
  inline prep without touching the queued WRITE descriptor; recovery
  completes; the queued WRITE is re-issued or fails cleanly with -EIO
  back to userspace.

## Upstream submission notes

- The same-shape precedent in `drivers/mmc/host/mmc_hsq.c` from 2022
  ("Fix data stomping during mmc recovery", 5.19 stable, see
  https://lkml.iu.edu/hypermail/linux/kernel/2210.0/00944.html) is a
  good template for the cover letter. That patch also addresses
  recovery accidentally consuming state staged for a different
  request.
- Worth checking if maintainers prefer a richer guard, e.g. comparing
  `host->next_cookie` to `data->host_cookie` rather than just checking
  for non-zero. Both work; the simpler form matches existing patterns.
- Test on a Snapdragon (qcom-dml) and an STM32 (variant_stm32) board
  before submission, since both use the same generic path.

---
 drivers/mmc/host/mmci.c | 17 ++++++++++++++++-
 1 file changed, 16 insertions(+), 1 deletion(-)

diff --git a/drivers/mmc/host/mmci.c b/drivers/mmc/host/mmci.c
index f4e73bb94..c56460b22 100644
--- a/drivers/mmc/host/mmci.c
+++ b/drivers/mmc/host/mmci.c
@@ -1258,7 +1258,22 @@ void mmci_dmae_get_next_data(struct mmci_host *host, struct mmc_data *data)
 	if (!host->use_dma)
 		return;
 
-	WARN_ON(!data->host_cookie && (next->desc || next->chan));
+	/*
+	 * Internal ADTC reads from mmc-core (e.g. mmc_get_ext_csd called
+	 * via mmc_send_adtc_data from the recovery path) don't go through
+	 * mmci_pre_req, so host_cookie is 0. If next_data is populated
+	 * here, mmc-core staged a prep for a queued request and then
+	 * issued an unrelated internal command without consuming or
+	 * unprepping that staged state. WARN so the misbehavior is
+	 * visible, then bail: consuming next_data here would hand a
+	 * write descriptor / TX channel to a read CMD and hang the data
+	 * plane. The pending request's prep stays in next_data and gets
+	 * picked up by its own get_next_data call.
+	 */
+	if (!data->host_cookie) {
+		WARN_ON(next->desc || next->chan);
+		return;
+	}
 
 	dmae->desc_current = next->desc;
 	dmae->cur = next->chan;
-- 
2.x.y
