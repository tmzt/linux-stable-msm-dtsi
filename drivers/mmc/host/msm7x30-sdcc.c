// SPDX-License-Identifier: GPL-2.0-only
/*
 *  linux/drivers/mmc/host/msm7x30-sdcc.c - Qualcomm MSM7x30 SDCC host driver
 *
 *  Copyright (C) 2003 Deep Blue Solutions, Ltd, All Rights Reserved.
 *  Copyright (C) 2007 Google, Inc.
 *  Copyright (C) 2009, Code Aurora Forum. All Rights Reserved.
 *  Copyright (C) 2026 Timothy Meade <zt.tmzt@gmail.com>
 *
 *  Author: San Mehat <san@android.com>
 *  Author: Timothy Meade <zt.tmzt@gmail.com>
 *
 *  Targets the MSM7x30 / MSM8x55 SDC IP -- a PL18x-derived block
 *  (mmci.c, Deep Blue Solutions / ST-Ericsson) with Qualcomm-specific
 *  clock / command / status quirks. Re-derived from downstream HTC's
 *  drivers/mmc/host/msm_sdcc.c (San Mehat / Google / CAF) for
 *  mainline conventions: DT bindings, framework-driven clk /
 *  regulator / reset / pinctrl (PCOM-backed providers, see
 *  drivers/{clk,regulator,reset,pinctrl}/.../{clk,pcom-vreg,reset,
 *  pinctrl}-pcom-msm7x30.c), dmaengine slave channel via qcom_adm.
 *
 *  Scope:
 *    - DMA data path through the qcom_adm slave channel ("rxtx" in
 *      DT). DMA is mandatory: probe acquires the channel via
 *      dma_request_chan and fails -ENODEV otherwise. Enough for
 *      SDHC enumeration, ext4 mount, sustained CMD25 multi-block
 *      writes.
 *    - PIO is short-transfer only -- the FIFO path services
 *      transfers smaller than MCI_FIFOSIZE (64 B) which dma_prep
 *      declines (SCR via CMD51, SD_STATUS via ACMD13, etc.).
 *      Multi-block PIO is NOT supported; the half-working
 *      sustained-PIO path was removed because (a) READ was
 *      permanently wrong for >= 4 KiB transfers and (b) with
 *      DMA mandatory, the path could never run in production.
 *    - Single SDC instance per platform_device. Bind via DT
 *      compatible "qcom,msm7x30-sdcc".
 *    - PL18x-style register block (same offsets as
 *      drivers/mmc/host/mmci.h MMCIPOWER..MMCIMASK1, MMCIFIFO at
 *      +0x80) with Qualcomm bit positions (CLK_FLOWENA,
 *      CPSM_DATCMD, CLK_WIDEBUS_{1,4,8}, CLK_SELECT_IN_FBCLK).
 *    - Standard mmc_host_ops: .request, .set_ios, .get_cd. No bus
 *      voltage switch, no card-detect GPIO (microSD on Speedy is
 *      treated as non-removable; userspace polls).
 *    - SDIO (BCM4329) out of scope; would need IRQ-driven CCCR
 *      handling not implemented here.
 *
 *  Notes on downstream deltas we deliberately did NOT port:
 *    - GPIO DAT0 readback before CMD12 on sustained SD writes
 *      (msm_sdcc.c:807-820, gates via plat->dat0_gpio with up to
 *      WRITE_WAIT_DAT0_MAX iterations of udelay(300) waiting for
 *      DAT0 to go high). We rely on MCI_CPSM_QCOM_PROGENA being
 *      set for RSP_BUSY commands, which makes the controller's
 *      CPSM wait for DAT0 release internally before signalling
 *      CMDRESPEND, plus SDC7X30_PROGDONE handling in handle_data
 *      for between-block ACKs. Sustained CMD25 + CMD12 paths work
 *      across many test images without the GPIO read, so we treat
 *      the downstream loop as a belt-and-suspenders workaround for
 *      a firmware variant where PROGENA was unreliable.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dmaengine.h>
#include <linux/dma-mapping.h>
#include <linux/highmem.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mmc/host.h>
#include <linux/mmc/mmc.h>
#include <linux/mmc/sdio.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/soc/qcom/pcom.h>

/*
 * Per-transfer tracing knob. When non-zero, every setup_data,
 * start_cmd, cmd_done, handle_data, data_done, pio_read and set_ios
 * emits a dev_info() line. Off by default for production; flip via
 * `modprobe msm7x30_sdcc debug=1` or at runtime via the sysfs param.
 *
 * One important side effect: the `handle_data:` log was empirically
 * load-bearing -- printk dispatch + 4 MMIO reads supply ~50-100 us of
 * DPSM-settle latency that the MSM7x30 SDC needs between successive
 * PROGDONE acks for sustained multi-block WRITE (CMD25). When debug=0
 * we substitute an explicit udelay() at the same code point so the
 * SDC keeps working without flooding the log.
 */
static int msm7x30_sdcc_debug;
module_param_named(debug, msm7x30_sdcc_debug, int, 0644);
MODULE_PARM_DESC(debug,
		 "0=off (default), 1=verbose per-transfer dev_info trace "
		 "(non-cmd traces; cmd-specific traces are gated by debug_cmds)");

#define sdcc_dbg(_dev, fmt, ...) \
	do { \
		if (msm7x30_sdcc_debug) \
			dev_info((_dev), fmt, ##__VA_ARGS__); \
	} while (0)

/*
 * Per-opcode tracing filter. Backing storage is a u64 bitmap, bit N =
 * opcode N (CMD0..CMD63 cover everything mmc/sd/sdio uses). sdcc_dbg_cmd
 * traces only opcodes whose bit is set in this mask.
 *
 * IMPORTANT: sdcc_dbg_cmd is gated by THIS mask alone, NOT by the debug
 * param. So `modprobe msm7x30-sdcc debug_cmds=5,52,53` traces those
 * three opcodes without also setting debug=1 -- ideal for bring-up
 * where you want a focused CMD trace without the rest of the noise.
 *
 * Default mask is ~0ULL (all opcodes) so any cmd trace fires unless
 * explicitly narrowed. Write the param as a CSV of integers:
 *   echo "53,25" > /sys/module/msm7x30_sdcc/parameters/debug_cmds
 *   cat /sys/module/msm7x30_sdcc/parameters/debug_cmds
 * Empty input or "all" / "0" restores the all-opcodes default.
 *
 * To DISABLE all cmd tracing entirely set the mask to something like
 * "none" -- handled below as the empty-input case.
 */
static u64 msm7x30_sdcc_debug_cmds = ~0ULL;

static int msm7x30_sdcc_debug_cmds_set(const char *val,
				       const struct kernel_param *kp)
{
	u64 mask = 0;
	const char *p = val;
	char *end;

	while (*p == ' ' || *p == '\t')
		p++;
	if (*p == '\0' || *p == '\n' ||
	    !strncasecmp(p, "all", 3)) {
		msm7x30_sdcc_debug_cmds = ~0ULL;
		return 0;
	}
	if (!strncasecmp(p, "none", 4)) {
		msm7x30_sdcc_debug_cmds = 0;
		return 0;
	}

	while (*p) {
		unsigned long op = simple_strtoul(p, &end, 10);

		if (end == p)
			return -EINVAL;
		if (op < 64)
			mask |= 1ULL << op;
		p = end;
		while (*p == ',' || *p == ' ' || *p == '\t' || *p == '\n')
			p++;
	}
	msm7x30_sdcc_debug_cmds = mask;
	return 0;
}

static int msm7x30_sdcc_debug_cmds_get(char *buffer,
				       const struct kernel_param *kp)
{
	u64 mask = msm7x30_sdcc_debug_cmds;
	int n = 0, op;
	bool first = true;

	if (mask == ~0ULL)
		return scnprintf(buffer, PAGE_SIZE, "all\n");
	if (mask == 0)
		return scnprintf(buffer, PAGE_SIZE, "none\n");

	for (op = 0; op < 64; op++) {
		if (!(mask & (1ULL << op)))
			continue;
		n += scnprintf(buffer + n, PAGE_SIZE - n,
			       "%s%d", first ? "" : ",", op);
		first = false;
	}
	n += scnprintf(buffer + n, PAGE_SIZE - n, "\n");
	return n;
}

static const struct kernel_param_ops msm7x30_sdcc_debug_cmds_ops = {
	.set = msm7x30_sdcc_debug_cmds_set,
	.get = msm7x30_sdcc_debug_cmds_get,
};
module_param_cb(debug_cmds, &msm7x30_sdcc_debug_cmds_ops, NULL, 0644);
MODULE_PARM_DESC(debug_cmds,
		 "CSV of opcodes to trace (e.g. \"5,52,53\"); "
		 "\"all\" or empty = all (default), \"none\" = no cmd trace. "
		 "Operates independently of `debug` param.");

#define sdcc_dbg_cmd(_dev, _opcode, fmt, ...) \
	do { \
		if (msm7x30_sdcc_debug_cmds & (1ULL << ((_opcode) & 0x3f))) \
			dev_info((_dev), fmt, ##__VA_ARGS__); \
	} while (0)

/*
 * Cap on mmc->max_blk_count advertised to the MMC core. Default 4096 is the
 * full controller capability; clamping to 1 forces single-block reads/writes
 * (CMD17 / CMD24) so the block layer never issues CMD18 / CMD25 multi-block
 * commands. Used to bisect the multi-block DMA completion path while the
 * single-block path is known-working.
 */
/*
 * Slow-write warn threshold. When a WRITE mrq takes longer than this
 * many milliseconds from request() entry to data_done() completion,
 * emit an unconditional dev_warn. Default 500 ms is ~2x the typical
 * sustained 128 KiB CMD25 of ~250 ms; under that we stay silent.
 * Not debug-gated -- the point is to catch regressions / DPSM stalls
 * in production logs without per-transfer noise.
 */
static int msm7x30_sdcc_slow_write_ms = 500;
module_param_named(slow_write_ms, msm7x30_sdcc_slow_write_ms, int, 0644);
MODULE_PARM_DESC(slow_write_ms,
		 "WRITE-completion latency above this many ms triggers dev_warn (default 500; 0 disables)");

/*
 * Per-block WRITE budget for the "moderately slow" log line.
 * expected_ms = data->blocks * per_block_us / 1000. Elapsed above
 * that logs at dev_info; elapsed above slow_write_ms (catastrophic)
 * still wins and logs at dev_warn. Default 1000 us/block (1 ms) is
 * ~10x the typical sustained ~100 us/block of a healthy card on this
 * hw -- silent on the happy path, surfaces card-side flash GC and
 * controller-side stalls in the long tail. Both watchdogs are
 * unconditional (not debug-gated).
 */
static int msm7x30_sdcc_per_block_us = 1000;
module_param_named(per_block_us, msm7x30_sdcc_per_block_us, int, 0644);
MODULE_PARM_DESC(per_block_us,
		 "Expected per-block WRITE budget in us; elapsed above blocks*this/1000 logs dev_info (default 1000; 0 disables)");

/*
 * DPSM-settle latency between PROGDONE ACK and next IRQ pass for
 * multi-block WRITE (CMD25). Empirically tuned: 50 us is known-good
 * across the population we've tested; 30 us is the current default
 * probe. Removing it entirely wedges the DPSM at block 1 (no
 * DATAEND, no error). Tunable via the dpsm_settle_us module param
 * so on-device characterisation can sweep the range without rebuild.
 */
static int msm7x30_sdcc_dpsm_settle_us = 30;
module_param_named(dpsm_settle_us, msm7x30_sdcc_dpsm_settle_us, int, 0644);
MODULE_PARM_DESC(dpsm_settle_us,
		 "DPSM-settle udelay between WRITE block ACKs in us (default 30; 50 was previously known-good; 0 disables)");

static int msm7x30_sdcc_max_blk = 4096;
module_param_named(max_blk, msm7x30_sdcc_max_blk, int, 0444);
MODULE_PARM_DESC(max_blk,
		 "max blocks per request (default 4096; set to 1 to force single-block xfers)");

/*
 * Force PIO for SDIO CMD53 transfers regardless of size. dma_prep
 * normally accepts xfer_size >= MCI_FIFOSIZE (64 B) and routes through
 * qcom_adm DMA; with this knob set, dma_prep returns -EINVAL for any
 * SDIO (CMD52/CMD53) transfer, so dma_in_use stays false and the
 * sniper_shot PIO path is used.
 *
 * Needed for BCM4329 firmware download on this controller: 64-byte
 * CMD53 WRITEs land exactly at MCI_FIFOSIZE, fall into the DMA path,
 * and silently wedge (cmd_done fires cleanly but data_done never
 * does, even past the DATATIMER cap). PIO sniper_shot completes
 * cleanly for the same transfers.
 *
 * Default 0 (DMA permitted as upstream). Set 1 via DT or module
 * param when the host is paired with brcmfmac on msm7x30.
 */
static int msm7x30_sdcc_force_pio_sdio = 0;
module_param_named(force_pio_sdio, msm7x30_sdcc_force_pio_sdio, int, 0644);
MODULE_PARM_DESC(force_pio_sdio,
		 "force PIO sniper_shot for all SDIO CMD52/53 transfers (default 0)");

/*
 * DMA WRITE streaming mode (Gemini's suggestion). With device_fc=false,
 * qcom_adm generates a CRCI-less SINGLE descriptor instead of BOX-with-
 * CRCI. ADM streams data into MMCIFIFO at AHB rate without waiting for
 * CRCI pulses from the SDC. Used as a diagnostic + workaround for the
 * msm7x30 SDC3 CRCI handshake bug (multi-block CMD53 writes wedge
 * because CRCI 2's block size is unconfigured and AARM can't write
 * CRCI_CTL -- tested in build 20, faulted the SoC).
 *
 * Risk: ADM may overflow FIFO if AHB > SDIO clock. SDC FIFO has
 * hardware full-detect backpressure so writes should be paced, but
 * if backpressure doesn't reach ADM properly, bytes could be dropped.
 *
 * Default 0 (off -- preserves the existing BOX-with-CRCI path for the
 * single-row 64-byte transfers that work). Set 1 to test multi-block
 * via streaming mode. WRITE direction only; READs still use CRCI mode.
 */
static int msm7x30_sdcc_dma_streaming_writes = 0;
module_param_named(dma_streaming_writes,
		   msm7x30_sdcc_dma_streaming_writes, int, 0644);
MODULE_PARM_DESC(dma_streaming_writes,
		 "DMA WRITE direction uses streaming (device_fc=false, no CRCI gating) -- diagnostic for the SDC3 CRCI block size workaround (default 0)");

/*
 * Override src/dst_maxburst handed to qcom_adm in dma_slave_config.
 * Burst encodes CRCI block size via adm_get_blksize():
 *   16 -> 0   (one CRCI pulse = 16 bytes accumulated)
 *   32 -> 1
 *   64 -> 2   (default, matches MCI_FIFOSIZE and downstream box row_len)
 *   128 -> 3
 *   192 -> 4
 *   256 -> 5
 * Theory: the modem may have left CRCI_CTL[2] (SDC3) at blk_size=0
 * (downstream's adm0_crci_conf[2] default), so our default burst=64
 * (blk_size=2) mismatches what the silicon's CRCI accumulator is
 * configured for, and multi-row box transfers stall partway. Setting
 * 16 here forces blk_size=0 in the descriptor, which matches the
 * downstream default for SDC CRCIs. Box row_len also shrinks to 16,
 * making the descriptor 4x as many rows for the same payload -- the
 * sg dma_map cost is identical, the rest is engine-side bookkeeping.
 * Default 0 leaves the existing 64-byte behaviour unchanged.
 */
static int msm7x30_sdcc_dma_burst_bytes = 0;
module_param_named(dma_burst_bytes,
		   msm7x30_sdcc_dma_burst_bytes, int, 0644);
MODULE_PARM_DESC(dma_burst_bytes,
		 "Override src/dst_maxburst (16/32/64/128/192/256) for qcom_adm. 0 = default (MCI_FIFOSIZE=64). Use 16 to force CRCI blk_size=0 matching downstream's adm0_crci_conf default.");

/*
 * Sniper_shot CMD-response handshake. Default order is:
 *   1. write MMCICOMMAND (CPSM clocks CMD on CMD line)
 *   2. write MMCIDATACTRL (DPSM armed; on this controller the DPSM
 *      ignores DATA_PEND and begins clocking DAT lines immediately,
 *      irrespective of CPSM state)
 *   3. CPU loads FIFO words
 *
 * For tiny (4-byte) WRITEs that finish in ~1 SDIO clock cycle the
 * race is invisible: the FIFO is loaded long before the card opens
 * its data-receive window, and the DPSM-clocked bits go into the
 * void without manifesting as a host-visible error.
 *
 * For 64-byte WRITEs (BCM4329 firmware download chunks) the DPSM
 * has 20us of data to clock; if it starts before CMDRESPEND the
 * first bytes hit the wire before the card's data window opens,
 * and the card's CRC over what it actually received doesn't match
 * the host's CRC over the full 64 bytes -> DATA_CRC_FAIL, EILSEQ.
 *
 * cmd_resp_wait_us=N polls MMCISTATUS for MCI_CMDRESPEND between
 * steps 1 and 2, with N as the poll timeout. Setting >0 holds DPSM
 * armed-but-quiet until the card has parsed CMD53 and is in the
 * data window. Default 200us covers CMD53+R5+Nwr comfortably at
 * the slowest probe-time clock (400 kHz).
 *
 * Set 0 to keep the legacy back-to-back order (e.g. to characterize
 * the race or for non-BCM4329 workloads that don't tickle it).
 */
static unsigned int msm7x30_sdcc_sniper_cmd_resp_wait_us = 200;
module_param_named(sniper_cmd_resp_wait_us,
		   msm7x30_sdcc_sniper_cmd_resp_wait_us, uint, 0644);
MODULE_PARM_DESC(sniper_cmd_resp_wait_us,
		 "sniper_shot: poll MMCISTATUS for CMDRESPEND between CMD trigger and DATACTRL arm, up to this many us (default 200, 0 disables)");

/*
 * Sniper_shot DATA_PEND mode -- tested in build 159, CONFIRMED BROKEN:
 * the FIFO refuses writes while DPSM is in armed-but-DATA_PEND state.
 * Same failure mode as pre-load: FIFO stays empty, chip receives zeros
 * (or nothing), the 4-byte chip-init resetcore writes silently corrupt
 * and brcmfmac wedges. Knob kept at default 0 (off) for safety;
 * documented as a dead end. PIO TX for >4-byte transfers is unworkable
 * on this controller -- 64-byte CMD53 WRITEs MUST go through DMA
 * (extended bounce-DMA path at xfer_size == MCI_FIFOSIZE).
 */
static int msm7x30_sdcc_sniper_data_pend = 0;
module_param_named(sniper_data_pend,
		   msm7x30_sdcc_sniper_data_pend, int, 0644);
MODULE_PARM_DESC(sniper_data_pend,
		 "sniper_shot: arm DATACTRL with DPSM_QCOM_DATA_PEND so DPSM waits for CMDRESPEND before clocking (default 1)");

/*
 * SDIO R5 ERROR fast-fail. When set, handle_cmd inspects the R5 flag
 * byte on CMD52/CMD53 responses and, if the chip reports ERROR (or
 * COM_CRC_ERROR / ILLEGAL_COMMAND / FUNCTION_NUMBER / OUT_OF_RANGE),
 * marks the request failed *before* the data phase has a chance to
 * time out. Saves 7s per failed read (we cap MMCIDATATIMER at 8M
 * cycles) and -- more importantly -- disarms the DPSM immediately so
 * the chip can recover its own state without our controller holding
 * CLK/DAT in a stale waiting state. Default ON.
 *
 * Tunable so we can A/B and see whether this changes BCM4329's
 * post-SOCRAM-resetcore stuck-read pattern.
 */
static int msm7x30_sdcc_sdio_r5_fastfail = 1;
module_param_named(sdio_r5_fastfail,
		   msm7x30_sdcc_sdio_r5_fastfail, int, 0644);
MODULE_PARM_DESC(sdio_r5_fastfail,
		 "fail SDIO requests immediately on R5 error flags (default 1)");

/*
 * Comma-separated list of MMIO base addresses (hex, no 0x prefix) to
 * skip at probe-time. Used during WiFi/SDIO bring-up to keep sdcc3
 * (a3000000) from auto-probing -- so brcmfmac doesn't auto-bind while
 * we're iterating on driver params and the chip ends up wedged on
 * boot. After boot you can explicitly `echo a3000000.mmc > .../bind`
 * to bring it up on demand, or clear the list via
 *   echo "" > /sys/module/msm7x30_sdcc/parameters/ignore_addresses
 * and rebind.
 *
 * Probe-time match: pdev->resource[0].start.
 * Examples:
 *   modprobe msm7x30_sdcc ignore_addresses=a3000000
 *   modprobe msm7x30_sdcc ignore_addresses=a3000000,a0500000
 */
static char msm7x30_sdcc_ignore_addresses[64];
module_param_string(ignore_addresses, msm7x30_sdcc_ignore_addresses,
		    sizeof(msm7x30_sdcc_ignore_addresses), 0644);
MODULE_PARM_DESC(ignore_addresses,
		 "comma-separated hex base addresses to skip at probe-time (e.g. \"a3000000\")");

static bool msm7x30_sdcc_should_ignore(resource_size_t addr)
{
	const char *p = msm7x30_sdcc_ignore_addresses;
	char *end;
	u64 v;

	if (!p[0])
		return false;
	while (*p) {
		while (*p == ',' || *p == ' ')
			p++;
		if (!*p)
			break;
		v = simple_strtoull(p, &end, 16);
		if (end == p) {
			/* malformed token; skip until next comma */
			while (*p && *p != ',')
				p++;
			continue;
		}
		if ((resource_size_t)v == addr)
			return true;
		p = end;
	}
	return false;
}

#define DRIVER_NAME		"msm7x30-sdcc"

/*
 * Register offsets and most bit definitions come from mmci.h (the
 * PL18x driver header). The MSM7x30 SDC IP is a PL18x derivative
 * with Qualcomm quirks; we use the MCI_QCOM_* bits where they exist
 * in mmci.h and define the few SDC7X30_* extras locally.
 *
 * Divergences from mainline mmci.h on this SoC:
 *   - SDC7X30_FIFOCNT lives at 0x044, NOT 0x048 (mmci.h's
 *     MMCIFIFOCNT). Mainline's qcom variant works around this by
 *     never reading the register and inferring from RXFIFOHALFFULL
 *     instead; we still read it for diagnostic logging.
 *   - SDC7X30_PROGDONE (BIT(23)) and SDC7X30_SDIOINTR (BIT(22))
 *     are status-bit extensions not in mmci.h.
 *   - DATACTRL block-size encoding is the ACTUAL byte count
 *     shifted by 4, NOT log2-of-blocksize as on standard PL18x /
 *     mainline variant_qcom. Encoding log2 here leaves the DPSM
 *     with a tiny phantom block (e.g. blksz=8 -> log2=3 -> "3
 *     bytes") and the data line transfer never completes.
 *   - MCI_QCOM_CLK_SELECT_IN_FBCLK is the feedback-clock-select
 *     bit (BIT(15)). With it clear, the controller's input-sample
 *     point is undefined and DPSM FIFOs stay empty; we set it
 *     unconditionally on every MMCICLOCK write.
 */
#include "mmci.h"

#define  MCI_CLK_WIDEBUS_1	(0 << 10)
#define  MCI_CLK_WIDEBUS_4	(2 << 10)
#define  MCI_CLK_WIDEBUS_MASK	(3 << 10)
/*
 * mmci.h defines MCI_DPSM_MODE = BIT(2) as the stream-vs-block
 * selector (1 = stream, 0 = block). Our block-mode case has no
 * macro equivalent, so spell it out locally for readability.
 */
#define  MCI_DPSM_MODE_BLOCK	0
#define  MCI_DPSM_BLOCKSZ_SHIFT	4
#define  SDC7X30_SDIOINTR	BIT(22)
#define  SDC7X30_PROGDONE	BIT(23)
#define  SDC7X30_FIFOCNT	0x044	/* mmci.h's MMCIFIFOCNT is 0x048 */
#define  MCI_FIFOSIZE		(16 * 4)
#define  MCI_FIFOHALFSIZE	(MCI_FIFOSIZE / 2)

/*
 * Per downstream htc-kernel-msm7x30 msm_sdcc.h MCI_CLEAR_STATIC_MASK we
 * also clear SDIOINTR (bit 22) and PROGDONE (bit 23). Even when the IRQ
 * mask doesn't enable SDIOINTR, leaving it sticky-set on the controller
 * keeps the modem-side path from re-arming and -- empirically on this
 * SoC -- causes spurious IRQ pulses after several timeouts.
 */
#define MCI_CLEAR_STATIC	(MCI_CMDCRCFAIL | MCI_DATACRCFAIL | \
				 MCI_CMDTIMEOUT | MCI_DATATIMEOUT | \
				 MCI_TXUNDERRUN | MCI_RXOVERRUN  | \
				 MCI_CMDRESPEND | MCI_CMDSENT    | \
				 MCI_DATAEND    | MCI_DATABLOCKEND | \
				 SDC7X30_SDIOINTR   | SDC7X30_PROGDONE)

#define MCI_IRQENABLE_BASE	(MCI_CMDCRCFAIL | MCI_DATACRCFAIL | \
				 MCI_CMDTIMEOUT | MCI_DATATIMEOUT | \
				 MCI_TXUNDERRUN | MCI_RXOVERRUN  | \
				 MCI_CMDRESPEND | MCI_CMDSENT    | \
				 MCI_DATAEND    | SDC7X30_PROGDONE)


struct msm7x30_sdcc {
	struct device		*dev;
	void __iomem		*base;
	int			irq;		/* cmd_irq, MMCIMASK0 events */
	int			pio_irq;	/* MMCIMASK1 events */
	unsigned int		mclk_rate;
	u32			reg_base;	/* phys SDC base */
	struct clk		*mclk;		/* PCOM_CLK_SDCn  via pcom-clk */
	struct clk		*pclk;		/* PCOM_CLK_SDCn_P via pcom-clk */
	struct reset_control	*core_reset;	/* RST_N of the SDC clk domain */
	u32			pwr;		/* last MMCIPOWER value, for restore */
	struct mmc_host		*mmc;

	/*
	 * MSM7x00A short-write quirk. When DT prop
	 * `qcom,write-pad-fifo-bytes` is set on a host, short SDIO
	 * writes (xfer_size < MCI_FIFOSIZE) that would normally take the
	 * PIO path get re-routed through DMA via this static bounce
	 * buffer: setup_data memcpys data->sg into the bounce, zero-pads
	 * up to MCI_FIFOSIZE, and DMA pushes a full 64-byte burst into
	 * MMCIFIFO. MMCIDATALENGTH stays at the original (small) value
	 * so the DPSM clocks out only the real payload; the chip
	 * receives exactly what CMD53 promised. Workaround for the
	 * BCM4329 backplane CMD53 writes during brcmf_chip_set_passive
	 * which the DPSM otherwise refuses to drain.
	 *
	 * The buffer lives inside the struct so devm-allocation gets it
	 * for free; dma_map_single is called once in probe and stays
	 * mapped for the lifetime of the host. Synced for-device after
	 * each memcpy.
	 */
	u32			write_pad_fifo_bytes;
	u8			short_write_bounce[64] __aligned(8);
	dma_addr_t		short_write_bounce_dma;
	bool			dma_uses_bounce;	/* set per-request */

	/*
	 * CMD25 multi-block-write deferral. Set true by setup_data only
	 * when the in-flight cmd is MMC_WRITE_MULTIPLE_BLOCK; in that
	 * case the standard "arm DATACTRL concurrent with cmd" path is
	 * skipped (request() check) and handle_cmd's late arm fires
	 * instead after CMDRESPEND. For every other request the flag
	 * stays false and the standard path runs -- no special cases
	 * downstream.
	 */
	bool			cmd25_defer_dctrl;

	/*
	 * Sniper-shot path flag, set by setup_data when this is a small
	 * PIO write (xfer_size <= MCI_FIFOSIZE, non-READ, non-DMA).
	 * request() then SKIPS its standard early-arm of DATACTRL, and
	 * start_cmd does FIFO-load + DATACTRL arm + CMD trigger as one
	 * tight back-to-back block to minimise the window where the
	 * DPSM (which ignores DATA_PEND on this controller) could
	 * clock the FIFO out before the chip is listening to CMD53.
	 */
	bool			sniper_shot;

	/*
	 * Reset-the-IP-block-on-data-error policy. Default OFF: on a data
	 * error we do a soft recovery (clear latched STATUS bits via
	 * MMCICLEAR, disarm DPSM, re-mask IRQs) and let the upper layer
	 * retry. The IP-block RST_N path (which mirrors downstream's
	 * msmsdcc_reset_and_restore) is the right move for crash-recovery
	 * on flaky SD cards, but for SDIO -- where the chip is stateful
	 * and a host-side RST_N leaves the bus desync'd vs the chip --
	 * it makes things worse. Opt back in by setting the DT property
	 * "qcom,reset-on-error" on per-host basis (typically only sdcc4
	 * for microSD).
	 */
	bool			reset_on_error;

	/*
	 * Optional DMA engine slave channel (qcom_adm "rxtx" handle). When
	 * non-NULL we route data transfers through the ADM/DMOV engine
	 * instead of PIO. The same channel serves both directions; the
	 * dmaengine layer handles per-transfer direction via prep_slave_sg.
	 */
	struct dma_chan		*dma_chan;
	bool			dma_in_use;	/* current request uses DMA */
	bool			dma_submitted;	/* a desc was submit'd; needs */
						/* dmaengine_terminate on cleanup */
	bool			force_ro;	/* DT "read-only;" -> get_ro */

	spinlock_t		lock;	/* protects req_state below */
	struct mmc_request	*mrq;
	struct mmc_command	*cmd;
	struct mmc_data		*data;
	ktime_t			req_start;	/* mrq accepted, for slow-xfer warn */
	/* sg progress for PIO */
	struct sg_mapping_iter	sg_miter;
	unsigned int		xfer_remain;	/* bytes left to push/pull */

	/*
	 * Deferred DATACTRL value. setup_data() computes the DPSM enable
	 * bits + block size + DIRECTION + DMAENABLE but does NOT write
	 * the controller register. The actual write is sequenced per
	 * direction:
	 *   READ : in request(), DMA kick + DATACTRL BEFORE COMMAND. The
	 *          read-side CRCI fires only when the card starts
	 *          streaming data (ms after the cmd response), by which
	 *          time the ADM is long-since waiting on the FIFO.
	 *   WRITE: in handle_cmd() at CMDRESPEND time. Doing it earlier
	 *          lets the ADM push data into the empty TX FIFO before
	 *          the card has officially entered RCV state; the DPSM
	 *          then desyncs and DATAEND never fires for CMD25.
	 */
	u32			dctrl_save;
};

static inline void mci_write(struct msm7x30_sdcc *h, u32 v, unsigned off)
{
	writel_relaxed(v, h->base + off);
}

static inline u32 mci_read(struct msm7x30_sdcc *h, unsigned off)
{
	return readl_relaxed(h->base + off);
}

/* ---- Set up bus clock, power, width via set_ios. -------------------- */

static void msm7x30_sdcc_set_clock(struct msm7x30_sdcc *h, unsigned int hz)
{
	u32 clk = MCI_CLK_ENABLE | MCI_QCOM_CLK_FLOWENA | MCI_QCOM_CLK_SELECT_IN_FBCLK;
	int div;

	if (hz == 0) {
		mci_write(h, 0, MMCICLOCK);
		return;
	}

	/*
	 * The SDC mclk feeds the controller; the in-band SDIO clock is
	 * mclk / (div + 1) with div in [0..255]. Mainline has no MSM7x30
	 * clock-tree driver yet, so mclk is a fixed-rate input from DT
	 * (sdc_mclk fixed-clock at 48 MHz). For higher rates we'd switch
	 * the parent in the future GCC driver -- for now we just choose
	 * the divider that lands at or below the requested rate.
	 */
	div = DIV_ROUND_UP(h->mclk_rate, hz);
	if (div < 1)
		div = 1;
	if (div > 256)
		div = 256;
	clk |= (div - 1);

	switch (h->mmc->ios.bus_width) {
	case MMC_BUS_WIDTH_8:
		clk |= MCI_QCOM_CLK_WIDEBUS_8;
		break;
	case MMC_BUS_WIDTH_4:
		clk |= MCI_CLK_WIDEBUS_4;
		break;
	default:
		clk |= MCI_CLK_WIDEBUS_1;
		break;
	}

	mci_write(h, clk, MMCICLOCK);
}

static void msm7x30_sdcc_set_ios(struct mmc_host *mmc, struct mmc_ios *ios)
{
	struct msm7x30_sdcc *h = mmc_priv(mmc);
	u32 pwr;

	switch (ios->power_mode) {
	case MMC_POWER_OFF:
		pwr = MCI_PWR_OFF;
		break;
	case MMC_POWER_UP:
		pwr = MCI_PWR_UP;
		break;
	case MMC_POWER_ON:
	default:
		pwr = MCI_PWR_ON;
		break;
	}
	mci_write(h, pwr, MMCIPOWER);
	h->pwr = pwr;

	msm7x30_sdcc_set_clock(h, ios->clock);

	/*
	 * Card VDD via the regulator framework. mmc_regulator_set_vqmmc /
	 * mmc_regulator_set_ocr translate ios->vdd (OCR bit) into
	 * regulator_set_voltage + regulator_enable, calling our PCOM-backed
	 * vmmc-supply provider. ios->vdd == 0 disables; non-zero enables at
	 * the OCR-decoded voltage. The 100 ms LDO settle is expressed in DT
	 * as regulator-enable-ramp-delay so the framework waits for us.
	 */
	if (!IS_ERR_OR_NULL(mmc->supply.vmmc))
		mmc_regulator_set_ocr(mmc, mmc->supply.vmmc, ios->vdd);

	sdcc_dbg(h->dev,
		 "set_ios: pwr=%u vdd=%u clk=%u bw=%u -> POWER=0x%08x CLOCK=0x%08x STATUS=0x%08x\n",
		 ios->power_mode, ios->vdd, ios->clock, ios->bus_width,
		 mci_read(h, MMCIPOWER), mci_read(h, MMCICLOCK),
		 mci_read(h, MMCISTATUS));
}

static int msm7x30_sdcc_get_cd(struct mmc_host *mmc)
{
	/* eMMC is non-removable; always report present. */
	return 1;
}

/*
 * Force read-only when the DT host node carries `read-only;`. Used
 * to gate writes to the Speedy eMMC during bring-up (sdcc2). For
 * removable SD (sdcc4) the DT property is absent and we report
 * writable. mmc-core also flags every boot partition force_ro=true
 * at mmc_part_add time, so this only affects the main user area
 * (mmcblk0, mmcblk0gp*, ...).
 */
static int msm7x30_sdcc_get_ro(struct mmc_host *mmc)
{
	struct msm7x30_sdcc *h = mmc_priv(mmc);

	return h->force_ro ? 1 : 0;
}

/* ---- PIO data transfer --------------------------------------------- */

static int msm7x30_sdcc_pio_read(struct msm7x30_sdcc *h, unsigned int *bytes_remain)
{
	struct sg_mapping_iter *miter = &h->sg_miter;
	u32 status;
	int copied = 0;
	unsigned int sentinel = 128;

	/*
	 * We run from the SDC main IRQ handler. sg_miter_next internally
	 * calls sg_miter_stop which under SG_MITER_ATOMIC asserts that
	 * pagefault has been explicitly disabled (not just preemption).
	 * IRQ context disables preempt but not the pagefault counter, so
	 * without this we trip a WARN_ON_ONCE on the first sg-segment
	 * transition. Disable for the duration of the drain.
	 */
	pagefault_disable();

	while (*bytes_remain > 0 && sentinel--) {
		unsigned int seg_remain;

		status = mci_read(h, MMCISTATUS);
		if (!(status & MCI_RXDATAAVLBL))
			break;
		if (!miter->length && !sg_miter_next(miter))
			break;

		/*
		 * sg_miter_next initializes miter->consumed = miter->length
		 * (the "assume user used everything" convention in 6.x).
		 * Track our own offset into the segment instead of using
		 * miter->consumed as a position counter -- when the caller is
		 * done with this segment they'll set miter->consumed to the
		 * bytes actually used before sg_miter_stop advances.
		 */
		seg_remain = miter->length;
		while (seg_remain > 0 && *bytes_remain > 0 && sentinel-- &&
		       (mci_read(h, MMCISTATUS) & MCI_RXDATAAVLBL)) {
			u32 v;
			unsigned int chunk = min(min_t(unsigned int, 4,
						       seg_remain),
						 *bytes_remain);

			/*
			 * MSM7x30 SDC FIFO requires sequential ADDRESSES
			 * (0x080, 0x084, ..., 0x0bc, then wrap) -- NOT an
			 * aliased single port. See downstream msm_sdcc.c:889.
			 */
			v = mci_read(h, MMCIFIFO + (copied % MCI_FIFOSIZE));
			memcpy(miter->addr + (miter->length - seg_remain),
			       &v, chunk);
			seg_remain -= chunk;
			*bytes_remain -= chunk;
			copied += chunk;
		}
		/*
		 * Tell sg_miter how many bytes we used in this mapping --
		 * always <= miter->length (sg_miter_stop's WARN_ON enforces
		 * this). Then if we drained the whole segment, advance to
		 * the next one via sg_miter_next; it internally calls
		 * sg_miter_stop on the current mapping (consuming the value
		 * we just set), then sets up the next page mapping. Don't
		 * manually zero miter->length -- that breaks the
		 * consumed <= length invariant and triggers a stacktrace
		 * inside sg_miter_stop.
		 */
		miter->consumed = miter->length - seg_remain;
		if (seg_remain == 0) {
			if (!sg_miter_next(miter))
				break;
		}
	}
	{
		u32 s = mci_read(h, MMCISTATUS);

		sdcc_dbg(h->dev,
			 "pio_read: copied=%d remain=%u final_status=0x%08x DATAAVLBL=%d FIFOCNT=%u\n",
			 copied, *bytes_remain, s,
			 !!(s & MCI_RXDATAAVLBL),
			 mci_read(h, SDC7X30_FIFOCNT));
	}
	if (sentinel == 0)
		dev_warn_once(h->dev,
			      "pio_read sentinel tripped -- FIFO drain runaway\n");
	pagefault_enable();
	return copied;
}

/*
 * PIO drain is READ-only. Multi-block PIO was removed (see file
 * header), and the protocol-required small-PIO consumers (SCR via
 * CMD51, SD_STATUS via ACMD13) are all reads. A small WRITE arriving
 * here would be an unexpected mmc-core path and is flagged.
 */
static void msm7x30_sdcc_pio_drain(struct msm7x30_sdcc *h)
{
	struct mmc_data *data = h->data;

	if (!data)
		return;
	if (WARN_ON_ONCE(!(data->flags & MMC_DATA_READ)))
		return;
	msm7x30_sdcc_pio_read(h, &h->xfer_remain);
}

/* ---- Command + data submission ------------------------------------- */

static u32 msm7x30_sdcc_cpsm_flags(struct mmc_command *cmd)
{
	u32 c = MCI_CPSM_ENABLE | (cmd->opcode & 0x3f);

	if (cmd->flags & MMC_RSP_PRESENT) {
		c |= MCI_CPSM_RESPONSE;
		if (cmd->flags & MMC_RSP_136)
			c |= MCI_CPSM_LONGRSP;
	}
	/*
	 * DATCMD (CSPM bit 12) tells the controller "wait for a data block
	 * tagged with this command opcode". Downstream msm_sdcc.c:702-705
	 * sets it ONLY for the canonical block-transfer opcodes: READ_SINGLE
	 * (17), READ_MULTIPLE (18), WRITE_BLOCK (24), WRITE_MULTIPLE (25),
	 * SDIO IO_RW_EXTENDED (53). NOT for ADTC commands like SEND_SCR
	 * (51), SEND_EXT_CSD (8 for MMC), SWITCH (6) etc., even though
	 * those also have data phases. Setting DATCMD for SEND_SCR wedges
	 * the DPSM after the (failed) data block: subsequent CMD activity
	 * locks up.
	 */
	switch (cmd->opcode) {
	case 17:	/* READ_SINGLE_BLOCK */
	case 18:	/* READ_MULTIPLE_BLOCK */
	case 24:	/* WRITE_BLOCK */
	case 25:	/* WRITE_MULTIPLE_BLOCK */
	case 53:	/* SDIO IO_RW_EXTENDED */
		c |= MCI_CPSM_QCOM_DATCMD;
		break;
	}
	if (cmd->flags & MMC_RSP_BUSY)
		c |= MCI_CPSM_QCOM_PROGENA;
	return c;
}

/*
 * DMA path: prep_slave_sg through the qcom_adm dma channel. Returns 0
 * on success (caller sets DPSM_DMAENABLE in DATACTRL).
 *
 * Returns -EINVAL for transfers smaller than MCI_FIFOSIZE so they
 * fall through to short PIO (mandatory for SCR / SD_STATUS reads).
 * Any other negative errno is a real failure: with multi-block PIO
 * removed there's no fallback for large transfers, mmc-core will
 * see -EIO via data->error.
 *
 * The ADM/DMOV engine moves bytes between MMCIFIFO (physical) and the
 * sg buffer; the SDC's DPSM gates the FIFO read pointer via the CRCI
 * line. MCI_DPSM_DMAENABLE in DATACTRL tells the DPSM to use the DMA
 * path instead of its internal FIFO-IRQ flow.
 */
static int msm7x30_sdcc_dma_prep(struct msm7x30_sdcc *h, struct mmc_data *data)
{
	struct dma_slave_config cfg = { 0 };
	struct dma_async_tx_descriptor *desc;
	enum dma_transfer_direction dir;
	unsigned int xfer_size;
	int sg_count;

	/*
	 * Probe acquires the channel eagerly and fails -ENODEV if it
	 * can't, so h->dma_chan is always valid here. Belt-and-suspenders
	 * NULL check kept so a future regression doesn't crash.
	 */
	if (!h->dma_chan)
		return -ENODEV;

	/*
	 * Route transfers that fit in the FIFO to short PIO -- mandatory
	 * for SD protocol commands like SEND_SCR (CMD51, 8 B) and
	 * SD_STATUS (ACMD13, 64 B). Returning -EINVAL tells setup_data
	 * to set up sg_miter for the FIFO-IRQ path. Threshold of
	 * MCI_FIFOSIZE (64 B) covers exactly those small commands; any
	 * block-layer read (>= 512 B) or multi-block transfer (4 KiB+)
	 * gets the DMA path.
	 */
	xfer_size = data->blksz * data->blocks;
	h->dma_uses_bounce = false;

	/*
	 * Short-write bounce path. Enabled per-host via DT
	 * `qcom,write-pad-fifo-bytes`. Lets us route tiny SDIO writes
	 * (e.g. BCM4329's 4-byte CMD53 backplane writes from
	 * brcmf_chip_set_passive) through DMA instead of the broken
	 * PIO-write FIFO drain path: we copy into a 64-byte bounce,
	 * zero-pad, and DMA-push the whole 64 bytes into MMCIFIFO. The
	 * DPSM still clocks out only the original payload bytes because
	 * MMCIDATALENGTH is unchanged; the leftover zeros get flushed
	 * by the next MMCIDATACTRL=0 in handle_data on completion.
	 */
	/*
	 * Two ways into the bounce-DMA path:
	 *   (a) xfer_size <  MCI_FIFOSIZE  AND  write_pad_fifo_bytes>0
	 *       Original short-write quirk; copy-and-pad to 64, DMA push,
	 *       DPSM clocks `xfer_size` real bytes (rest discarded).
	 *       Gated by DT prop because zero padding lands at chip
	 *       register addresses xfer_size+1..63 -- only safe when the
	 *       consumer tolerates neighboring-register zero writes
	 *       (brcmfmac chip-init does NOT -- so the DT prop is absent
	 *       on Speedy).
	 *
	 *   (b) xfer_size == MCI_FIFOSIZE (NEW, build 160)
	 *       Exact-fit case. No padding -> no neighbor-register
	 *       corruption risk. Routes brcmfmac's 64-byte CMD53 firmware
	 *       download WRITEs through DMA, dodging the PIO sniper_shot
	 *       race that produces leading-zero corruption (verifymemory
	 *       fail). Confirmed unavoidable in PIO by builds 156-159:
	 *       HWFC/FLOWENA doesn't protect PIO TX, pre-load and
	 *       DATA_PEND both make the FIFO refuse writes, and
	 *       lowering the clock only halves the race window.
	 *       Not gated by DT prop -- always-on for 64-byte writes
	 *       because the standard PIO path simply doesn't work for
	 *       this size on this controller.
	 */
	if (!(data->flags & MMC_DATA_READ) &&
	    ((xfer_size < MCI_FIFOSIZE && h->write_pad_fifo_bytes > 0) ||
	     xfer_size == MCI_FIFOSIZE)) {
		size_t copied;
		int err;

		/*
		 * IMPORTANT: once we commit to the bounce path we MUST NOT
		 * fall through to the legacy PIO short-write path -- that
		 * path is broken for tiny SDIO writes on this controller
		 * (DPSM never fires DATAEND), which is the entire reason
		 * we're here. Any failure inside this block is reported as
		 * -EIO so setup_data's caller path produces a hard request
		 * error instead of silently retrying via the broken PIO.
		 */

		copied = sg_copy_to_buffer(data->sg, data->sg_len,
					   h->short_write_bounce, xfer_size);
		if (copied != xfer_size) {
			dev_err(h->dev,
				"bounce: sg_copy_to_buffer short: %zu of %u\n",
				copied, xfer_size);
			return -EIO;
		}
		if (xfer_size < sizeof(h->short_write_bounce))
			memset(h->short_write_bounce + xfer_size, 0,
			       sizeof(h->short_write_bounce) - xfer_size);
		dma_sync_single_for_device(h->dma_chan->device->dev,
					   h->short_write_bounce_dma,
					   sizeof(h->short_write_bounce),
					   DMA_TO_DEVICE);

		cfg.direction = DMA_MEM_TO_DEV;
		cfg.src_addr = h->short_write_bounce_dma;
		cfg.dst_addr = h->reg_base + MMCIFIFO;
		cfg.src_addr_width = DMA_SLAVE_BUSWIDTH_4_BYTES;
		cfg.dst_addr_width = DMA_SLAVE_BUSWIDTH_4_BYTES;
		cfg.src_maxburst = MCI_FIFOSIZE;
		cfg.dst_maxburst = MCI_FIFOSIZE;
		cfg.device_fc = false;
		err = dmaengine_slave_config(h->dma_chan, &cfg);
		if (err) {
			dev_err(h->dev, "bounce: slave_config err=%d\n", err);
			return -EIO;
		}

		desc = dmaengine_prep_slave_single(h->dma_chan,
				h->short_write_bounce_dma,
				sizeof(h->short_write_bounce),
				DMA_MEM_TO_DEV,
				DMA_PREP_INTERRUPT | DMA_CTRL_ACK);
		if (!desc) {
			dev_err(h->dev,
				"bounce: prep_slave_single returned NULL (src=0x%pad len=%zu)\n",
				&h->short_write_bounce_dma,
				sizeof(h->short_write_bounce));
			return -EIO;
		}

		desc->callback = NULL;
		desc->callback_param = NULL;
		dmaengine_submit(desc);
		h->dma_submitted = true;
		h->dma_uses_bounce = true;
		sdcc_dbg(h->dev,
			 "dma_prep: short-write bounce path, real=%u bytes padded to %u in 1-shot DMA, first u32 of bounce=0x%08x\n",
			 xfer_size, (unsigned int)sizeof(h->short_write_bounce),
			 *(const u32 *)h->short_write_bounce);
		return 0;
	}

	if (xfer_size < MCI_FIFOSIZE)
		return -EINVAL;

	/*
	 * Optional force-PIO-for-SDIO knob. brcmfmac issues 64-byte
	 * CMD53 byte-mode WRITEs that hit the DMA path here and wedge
	 * silently (cmd_done OK, no data_done). With force_pio_sdio=1
	 * we refuse any SDIO transfer here so the request falls back
	 * to sniper_shot PIO.
	 */
	if (msm7x30_sdcc_force_pio_sdio && h->mrq && h->mrq->cmd &&
	    (h->mrq->cmd->opcode == SD_IO_RW_EXTENDED ||
	     h->mrq->cmd->opcode == SD_IO_RW_DIRECT))
		return -EINVAL;

	dir = (data->flags & MMC_DATA_READ) ?
		DMA_DEV_TO_MEM : DMA_MEM_TO_DEV;

	cfg.direction = dir;
	cfg.src_addr = h->reg_base + MMCIFIFO;
	cfg.dst_addr = h->reg_base + MMCIFIFO;
	cfg.src_addr_width = DMA_SLAVE_BUSWIDTH_4_BYTES;
	cfg.dst_addr_width = DMA_SLAVE_BUSWIDTH_4_BYTES;
	/*
	 * Burst is in BYTES per qcom_adm's adm_get_blksize() (valid:
	 * 16/32/64/128/192/256). MCI_FIFOSIZE (64) matches downstream's
	 * box row size and the SDC's FIFO depth -- the SDC pulses CRCI
	 * each time a full FIFO is ready, and the ADM drains exactly one
	 * row per pulse. device_fc=true selects the BOX-with-CRCI path
	 * in qcom_adm rather than a single CRCI-less SINGLE descriptor
	 * (which races the FIFO and never advances the read pointer).
	 */
	cfg.src_maxburst = msm7x30_sdcc_dma_burst_bytes ?: MCI_FIFOSIZE;
	cfg.dst_maxburst = msm7x30_sdcc_dma_burst_bytes ?: MCI_FIFOSIZE;
	/*
	 * Streaming-mode override for WRITE direction only (Gemini's
	 * suggestion). With device_fc=false, qcom_adm builds a SINGLE
	 * descriptor that streams without CRCI gating -- workaround for
	 * the SDC3 multi-block CRCI handshake bug (CRCI_CTL block size
	 * unconfigured + AARM can't write it). Reads always use CRCI
	 * (DPSM produces, ADM consumes -- needs flow control to track
	 * how many bytes are ready).
	 */
	if (msm7x30_sdcc_dma_streaming_writes && dir == DMA_MEM_TO_DEV) {
		cfg.device_fc = false;
		dev_info_ratelimited(h->dev,
			"DMA streaming-write mode: device_fc=false (CRCI-less)\n");
	} else {
		cfg.device_fc = true;
	}

	if (dmaengine_slave_config(h->dma_chan, &cfg))
		return -EINVAL;

	sg_count = dma_map_sg(h->dma_chan->device->dev, data->sg, data->sg_len,
			      (dir == DMA_DEV_TO_MEM) ? DMA_FROM_DEVICE :
			                                DMA_TO_DEVICE);
	if (sg_count <= 0)
		return -EINVAL;

	desc = dmaengine_prep_slave_sg(h->dma_chan, data->sg, sg_count, dir,
				       DMA_PREP_INTERRUPT | DMA_CTRL_ACK);
	if (!desc) {
		dma_unmap_sg(h->dma_chan->device->dev, data->sg, data->sg_len,
			     (dir == DMA_DEV_TO_MEM) ? DMA_FROM_DEVICE :
			                               DMA_TO_DEVICE);
		return -EIO;
	}

	dmaengine_submit(desc);
	h->dma_submitted = true;

	return 0;
}

static void msm7x30_sdcc_setup_data(struct msm7x30_sdcc *h, struct mmc_data *data)
{
	unsigned int sg_flags = SG_MITER_ATOMIC;
	u32 dctrl;
	int dma_ret = -ENODEV;

	h->data = data;
	h->xfer_remain = data->blksz * data->blocks;
	/*
	 * Sniper-shot is for SDIO byte-mode CMD53 writes only (and only
	 * for short ones that fit in the FIFO). Gating tightly to SDIO
	 * because the MMC/SD WRITE path is well-tested in the standard
	 * early-arm / CMD25-deferred flow; we'd rather not regress it
	 * for the sake of a quirk that only the BCM4329 chip-init
	 * tickles. The check is:
	 *   - short transfer (fits in FIFO)
	 *   - WRITE direction
	 *   - cmd is SDIO CMD53 (SD_IO_RW_EXTENDED, opcode 53)
	 */
	h->sniper_shot = !(data->flags & MMC_DATA_READ) &&
			 (data->blksz * data->blocks) <= MCI_FIFOSIZE &&
			 h->mrq && h->mrq->cmd &&
			 h->mrq->cmd->opcode == SD_IO_RW_EXTENDED;
	h->dma_in_use = false;
	data->bytes_xfered = 0;

	/*
	 * Data timeout. mmc-core / SDIO core publish the card-side budget
	 * via data->timeout_ns (typ 1s for SDIO byte-mode reads). The MSM
	 * MMCIDATATIMER decrements at the card-bus clock (sclk), not the
	 * IP-block mclk, so we have to derive sclk from the live divisor
	 * in MMCICLOCK: sclk = mclk_rate / (div + 1). Otherwise a "2s"
	 * cap based on mclk turns into ~40s real time at the post-init
	 * sclk of a couple MHz, which is exactly what we saw on BCM4329
	 * backplane stalls.
	 *
	 * Convert ns -> sclk_cycles, floor at 100ms, cap at 2s.
	 */
	{
		u32 clk_reg = mci_read(h, MMCICLOCK);
		u32 div = (clk_reg & 0xff) + 1;
		u32 sclk = h->mclk_rate / div;
		u64 cycles = 0;

		if (data->timeout_ns)
			cycles = div_u64((u64)data->timeout_ns * (u64)sclk,
					 1000000000ULL);
		if (!cycles)
			cycles = sclk / 10;		/* 100 ms floor */
		if (cycles > 2ULL * sclk)
			cycles = 2ULL * sclk;		/* 2 s cap */
		/*
		 * Absolute belt-cap: regardless of the math above, never
		 * write more than 0x800000 (8M cycles) into MMCIDATATIMER.
		 * At any plausible sclk in use here that lands under ~2 s
		 * real time, and bounds the worst-case "I got the math
		 * wrong" failure mode to a 200ms - 20s window instead of
		 * the 40s wedges we saw on builds 118/119.
		 */
		if (cycles > 0x800000ULL)
			cycles = 0x800000ULL;
		dev_info_once(h->dev,
			"MMCIDATATIMER: CLOCK=0x%08x div=%u sclk=%u timeout_ns=%u -> %u cycles\n",
			clk_reg, div, sclk, data->timeout_ns, (u32)cycles);
		mci_write(h, (u32)cycles, MMCIDATATIMER);
	}
	/*
	 * Data length the DPSM clocks out (TX) or in (RX). For the
	 * bounce-buffer WRITE path we tell the controller the FULL
	 * padded size (e.g. 64 B), not the original 4 B -- DPSM needs
	 * MMCIDATALENGTH and the DMA descriptor size to AGREE, else
	 * the FIFO desyncs and DATAEND never fires. The chip will
	 * receive 64 bytes via DAT[3:0]; for backplane register writes
	 * brcmfmac wants atomic 4-byte updates, so this is only safe
	 * because the surrounding 60 zero-pad bytes write to addresses
	 * that brcmfmac wasn't trying to touch -- if that's not the
	 * case (e.g. some other client uses this host) the
	 * `qcom,write-pad-fifo-bytes` DT prop should be off.
	 */
	if (!(data->flags & MMC_DATA_READ) &&
	    h->xfer_remain < MCI_FIFOSIZE &&
	    h->write_pad_fifo_bytes > 0)
		mci_write(h, h->write_pad_fifo_bytes, MMCIDATALENGTH);
	else
		mci_write(h, h->xfer_remain, MMCIDATALENGTH);

	/*
	 * dma_prep returns 0 for the DMA path (xfer >= MCI_FIFOSIZE,
	 * channel + sg config OK), or -EINVAL for short transfers that
	 * deliberately route to PIO (SCR/SD_STATUS). Any other errno is
	 * a real DMA failure; with multi-block PIO removed we'd see
	 * data->error rather than recover. The PIO setup below covers
	 * both the -EINVAL short-PIO route and the (rare) failure path.
	 */
	dma_ret = msm7x30_sdcc_dma_prep(h, data);
	if (dma_ret == 0) {
		h->dma_in_use = true;
		/*
		 * If DMA is in use, the sniper_shot PIO path must NOT
		 * fire -- otherwise request()'s standard early-arm
		 * branch and start_cmd()'s sniper_shot branch both
		 * decline (the former gated on !sniper_shot, the latter
		 * on !dma_in_use), and we'd end up writing only CMD
		 * with neither DATACTRL armed nor DMA issued -- card
		 * responds, data phase never starts, slow_write log
		 * never fires, wedge.
		 *
		 * Clear sniper_shot here so request() takes the
		 * standard arm-DATACTRL + dma_async_issue_pending
		 * path. Important for the brcmfmac CMA-bounce case
		 * where 64-byte CMD53 WRITEs satisfy BOTH the
		 * sniper_shot eligibility (size <= MCI_FIFOSIZE,
		 * SDIO CMD53, WRITE) and DMA eligibility (the source
		 * is dma_alloc_coherent contiguous memory, so
		 * dma_prep succeeds).
		 */
		h->sniper_shot = false;
	} else {
		sg_flags |= (data->flags & MMC_DATA_READ) ? SG_MITER_TO_SG :
							    SG_MITER_FROM_SG;
		sg_miter_start(&h->sg_miter, data->sg, data->sg_len, sg_flags);

		/*
		 * No PIO pre-fill in setup_data. Per Gemini diagnosis: the
		 * msm7x30 DPSM ignores DATA_PEND, so arming DATACTRL early
		 * starts the DPSM clocking the FIFO immediately onto DAT
		 * lines -- before CMD53 is sent and the chip is listening.
		 * Our 4 bytes get clocked into the void. By the time
		 * start_cmd writes MMCICMD, the FIFO is empty again.
		 *
		 * Fix: tight-group the FIFO load + DATACTRL arm + CMD
		 * trigger in start_cmd (the "sniper shot" path) for the
		 * short PIO WRITE case. setup_data just stages sg_miter.
		 */
	}

	/*
	 * Block-size encoding matches downstream msm_sdcc.c:742
	 *   datactrl = MCI_DPSM_ENABLE | (data->blksz << 4)
	 * Actual byte count in bits 15:4, NOT log2.
	 */
	dctrl = MCI_DPSM_ENABLE | MCI_DPSM_MODE_BLOCK |
		(data->blksz << MCI_DPSM_BLOCKSZ_SHIFT);
	if (data->flags & MMC_DATA_READ)
		dctrl |= MCI_DPSM_DIRECTION;
	if (h->dma_in_use)
		dctrl |= MCI_DPSM_DMAENABLE;
	/*
	 * MCI_DPSM_QCOM_DATA_PEND was investigated but does NOT work
	 * for the brcmfmac CMD53 chip-init writes -- the bit appears
	 * to gate FIFO writes from the CPU too, not just DPSM
	 * streaming, so pre-fill silently drops bytes. Downstream
	 * msm_sdcc reactive-fills the FIFO from the TXFIFOHALFEMPTY
	 * IRQ AFTER the DPSM starts (msm_sdcc.c:902 msmsdcc_pio_write
	 * called from the IRQ handler when MCI_TXFIFOHALFEMPTY fires).
	 * That's what we do below in the IRQ mask setup + handle_data
	 * path. DATACTRL is armed concurrent with CMD (early arm in
	 * request()), DPSM starts clocking on CMDRESPEND, FIFO is
	 * empty so TXFIFOHALFEMPTY fires immediately, IRQ handler
	 * fills FIFO, DPSM keeps clocking, DATAEND fires when done.
	 */
	/*
	 * Stash for the per-direction write sequencing in request().
	 * Writing DATACTRL here would arm the DPSM too early for WRITEs
	 * -- the SDC immediately fires a one-shot CRCI edge that the ADM
	 * (kicked further down the call chain) wouldn't catch.
	 */
	h->dctrl_save = dctrl;

	/*
	 * Standard data-plane sequencing is: arm DATACTRL concurrent
	 * with the command (whether READ or WRITE -- the DPSM doesn't
	 * actually clock any bytes onto DAT[3:0] until the card
	 * ack's). The ONE exception is the MMC CMD25 multi-block
	 * write: kicking the ADM and arming the DPSM before the card
	 * has acknowledged CMD25 desyncs the FIFO consumer (DPSM) from
	 * the FIFO producer (ADM) -- the DPSM begins clocking before
	 * the ADM has CRCI'd anything in -- and DATAEND never fires.
	 * So CMD25 alone keeps the legacy deferred-arm path: setup_data
	 * stashes dctrl_save but doesn't write DATACTRL, and handle_cmd
	 * does it after CMDRESPEND.
	 *
	 * All other writes (CMD24 single-block, CMD53 SDIO byte/block
	 * mode, anything else) get the standard concurrent-arm path
	 * below in request(). brcmfmac's BCM4329 chip-init CMD53
	 * writes need this because the chip opens its data window
	 * immediately on seeing CMD53 and walks away if the host
	 * hasn't armed the DPSM by then.
	 */
	/*
	 * Defer DATACTRL arm until after CMDRESPEND for:
	 *   - MMC CMD25 multi-block writes (original reason: DPSM/ADM
	 *     desync if DATACTRL armed before R1)
	 *   - ALL DMA writes (added build sdccv4-05): the qcom_adm
	 *     channel takes some time to actually start executing the
	 *     descriptor after dma_async_issue_pending returns. If we
	 *     arm DPSM before ADM has fed any bytes, FIFO underruns,
	 *     DPSM clocks garbage onto DAT lines, card NACKs with
	 *     DATACRCFAIL (-EILSEQ). Downstream msm_sdcc avoids this
	 *     by writing DATACTRL inside the ADM's exec_func callback
	 *     -- which fires when the channel is about to start. The
	 *     upstream dmaengine API has no equivalent "about to
	 *     execute" hook, so we approximate by deferring the
	 *     DATACTRL write to handle_cmd's post-CMDRESPEND branch
	 *     (~5us after dma_async_issue_pending, plenty for the ADM
	 *     to have begun feeding via CRCI flow control).
	 *
	 *   DMA reads are unaffected because DPSM waits for the card's
	 *   start bit on DAT0 before clocking, no race with the ADM.
	 */
	h->cmd25_defer_dctrl =
		!(data->flags & MMC_DATA_READ) &&
		h->mrq && h->mrq->cmd &&
		(h->mrq->cmd->opcode == MMC_WRITE_MULTIPLE_BLOCK ||
		 h->dma_in_use);

	dev_info_ratelimited(h->dev,
		 "setup_data: CMD%u %s blksz=%u blocks=%u total=%u  PATH=%s dma_prep_ret=%d  dctrl=0x%08x defer_dctrl=%d sniper=%d\n",
		 h->mrq && h->mrq->cmd ? h->mrq->cmd->opcode : 0,
		 (data->flags & MMC_DATA_READ) ? "READ" : "WRITE",
		 data->blksz, data->blocks,
		 (unsigned int)(data->blksz * data->blocks),
		 h->dma_in_use ? "DMA" : "PIO",
		 dma_ret, dctrl,
		 h->cmd25_defer_dctrl, h->sniper_shot);
}

static void msm7x30_sdcc_start_cmd(struct msm7x30_sdcc *h, struct mmc_command *cmd)
{
	u32 c = msm7x30_sdcc_cpsm_flags(cmd);

	h->cmd = cmd;
	mci_write(h, cmd->arg, MMCIARGUMENT);

	/*
	 * Sniper-shot: tight-grouped DATACTRL arm + FIFO load + CMD
	 * trigger for small PIO writes. The msm7x30 DPSM ignores the
	 * DATA_PEND bit, so any DATACTRL write with DATAENABLE set
	 * starts the DPSM clocking immediately. We can NOT pre-fill
	 * the FIFO and arm DATACTRL in setup_data because the DPSM
	 * will clock whatever's in the FIFO out onto DAT[3:0] before
	 * the CMD53 ever fires, broadcasting the data into the void
	 * (chip isn't listening yet). The chip starts listening once
	 * it sees CMD53 on the CMD line.
	 *
	 * The race window has to be made as small as humanly possible:
	 *   1. Arm DATACTRL  (DPSM starts; FIFO empty → DAT[3:0] idle)
	 *   2. Load FIFO     (DPSM now has bytes; starts clocking out)
	 *   3. Trigger CMD   (chip sees CMD53, starts listening on DAT)
	 *
	 * If the CPU pushes steps 1-3 in three back-to-back writel()
	 * calls, the time between step 1 (DPSM woken) and step 3 (chip
	 * listening) is on the order of nanoseconds -- well below the
	 * one-byte-per-SDIO-clock (~80 ns at 25 MHz) tick the DPSM
	 * needs to actually drive a bit onto DAT0. The chip catches
	 * up before the first real data bit leaves the host.
	 *
	 * Caveat: this races against IRQs. We're called from request()
	 * which holds h->lock spin_lock_irqsave -- IRQs are off on this
	 * CPU, and we're a UP kernel, so nothing can preempt us between
	 * the three writes. If the kernel ever becomes SMP this needs
	 * a manual preempt_disable wrap.
	 */
	if (h->sniper_shot && cmd->data &&
	    !(cmd->data->flags & MMC_DATA_READ) &&
	    !h->dma_in_use) {
		struct mmc_data *data = cmd->data;
		unsigned int remain = h->xfer_remain;

		/*
		 * Sniper-shot ordering: CMD first, DATACTRL+FIFO after.
		 * Earlier ordering (DATACTRL → FIFO → CMD) put data on DAT
		 * lines before the chip had seen CMD53 on the CMD line --
		 * the chip then entered an error state (next reads came
		 * back with ILLEGAL_COMMAND / ERROR in R5). With CMD first,
		 * the chip ACKs CMD53 and enters its receive window;
		 * THEN the host arms DPSM and loads the FIFO; DPSM clocks
		 * the data out into the now-open chip receive window.
		 */

		/* --- 1. TRIGGER CMD --- */
		mci_write(h, c, MMCICOMMAND);

		/*
		 * --- 1.5. WAIT FOR CMDRESPEND ---
		 *
		 * On this controller the DPSM ignores DATA_PEND and starts
		 * clocking DAT as soon as DATACTRL is armed -- which races
		 * the still-in-flight CMD on the CMD line. Tiny WRITEs
		 * (~1 SDIO clock cycle of data) finish their data phase
		 * before the card opens its receive window; the host
		 * reports DATAEND, card sees nothing, no error visible.
		 * 64-byte WRITEs spend ~20us on the wire and bleed the
		 * leading bytes into the void -> card CRC mismatch ->
		 * DATA_CRC_FAIL / -EILSEQ.
		 *
		 * Poll MCI_CMDRESPEND so DATACTRL arms only after the card
		 * has parsed CMD53 and is in the data-receive window.
		 * Skip if the knob is 0 (disabled) or there's no data.
		 */
		if (msm7x30_sdcc_sniper_cmd_resp_wait_us) {
			unsigned int us = 0;

			while (us < msm7x30_sdcc_sniper_cmd_resp_wait_us) {
				if (mci_read(h, MMCISTATUS) & MCI_CMDRESPEND)
					break;
				udelay(1);
				us++;
			}
			if (us == msm7x30_sdcc_sniper_cmd_resp_wait_us)
				sdcc_dbg_cmd(h->dev, cmd->opcode,
					     "sniper_shot: CMDRESPEND wait timed out (%uus); arming DATACTRL anyway\n",
					     us);
		}

		/* --- 2. ARM DATACTRL --- */
		u32 dctrl_written = h->dctrl_save;
		if (msm7x30_sdcc_sniper_data_pend)
			dctrl_written |= MCI_DPSM_QCOM_DATA_PEND;
		mci_write(h, dctrl_written, MMCIDATACTRL);

		/* --- 3. LOAD FIFO (with per-burst FIFOCNT diag) --- */
		{
			unsigned int loaded_words = 0;
			u32 fifocnt_seen[8] = {};
			unsigned int fc_idx = 0;

			pagefault_disable();
			while (remain && sg_miter_next(&h->sg_miter)) {
				const u32 *src = h->sg_miter.addr;
				size_t bytes = min(h->sg_miter.length,
						   (size_t)remain);
				size_t whole = bytes & ~(size_t)3;
				size_t i = whole;
				size_t w;

				/* Push word-by-word so we can sample FIFOCNT
				 * after every 4 words during the first load. */
				for (w = 0; w < (whole >> 2); w++) {
					__raw_writel(src[w], h->base + MMCIFIFO);
					loaded_words++;
					if ((loaded_words & 3) == 0 &&
					    fc_idx < ARRAY_SIZE(fifocnt_seen))
						fifocnt_seen[fc_idx++] =
							mci_read(h, SDC7X30_FIFOCNT);
				}
				if (i < bytes) {
					u32 last = 0;
					size_t j;

					for (j = 0; i + j < bytes; j++)
						last |= ((const u8 *)src)[i + j] << (j * 8);
					mci_write(h, last, MMCIFIFO);
					i = bytes;
				}
				remain -= i;
				h->sg_miter.consumed = i;
				h->xfer_remain -= i;
			}
			pagefault_enable();

			dev_dbg(h->dev,
				"sniper_shot: CMD%u arg=0x%08x dctrl=0x%08x loaded=%u bytes, FIFOCNT_post=%u FIFOCNT_seq=[%u %u %u %u %u %u %u %u]\n",
				cmd->opcode, cmd->arg, dctrl_written,
				(unsigned int)(data->blksz * data->blocks) - remain,
				mci_read(h, SDC7X30_FIFOCNT),
				fifocnt_seen[0], fifocnt_seen[1],
				fifocnt_seen[2], fifocnt_seen[3],
				fifocnt_seen[4], fifocnt_seen[5],
				fifocnt_seen[6], fifocnt_seen[7]);
		}
	} else {
		mci_write(h, c, MMCICOMMAND);
	}

	sdcc_dbg_cmd(h->dev, cmd->opcode,
		 "start_cmd: CMD%u arg=0x%08x cpsm=0x%08x STATUS=0x%08x MASK=0x%08x\n",
		 cmd->opcode, cmd->arg, c,
		 mci_read(h, MMCISTATUS), mci_read(h, MMCIMASK0));
}

static void msm7x30_sdcc_request(struct mmc_host *mmc, struct mmc_request *mrq)
{
	struct msm7x30_sdcc *h = mmc_priv(mmc);
	unsigned long flags;

	spin_lock_irqsave(&h->lock, flags);
	WARN_ON(h->mrq);
	h->mrq = mrq;
	h->req_start = ktime_get();

	if (mrq->data)
		msm7x30_sdcc_setup_data(h, mrq->data);

	/*
	 * IRQ mask: DMA path doesn't need FIFO IRQs (the engine handles
	 * the bytes); we only need cmd/data-state events. PIO path needs
	 * the FIFO bits to wake up the drain.
	 */
	if (mrq->data && !h->dma_in_use) {
		u32 m = MCI_IRQENABLE_BASE;

		/*
		 * READ path needs RX FIFO IRQs to drain. WRITE path does NOT
		 * use TXFIFOHALFEMPTY -- TXFIFOHALFEMPTY is a state bit that
		 * stays asserted as long as the FIFO is below half-full, and
		 * we have no PIO-write fill loop to clear it (we rely on
		 * DATAEND / PROGDONE to know the write is done). Enabling it
		 * here used to cause the IRQ handler to spin until the
		 * iteration cap fired during brcmfmac's set_passive CMD53
		 * writes. PROGDONE (in IRQENABLE_BASE) is the actual
		 * completion signal we want for writes.
		 */
		if (mrq->data->flags & MMC_DATA_READ)
			m |= MCI_RXFIFOHALFFULL | MCI_RXDATAAVLBL;
		mci_write(h, m, MMCIMASK0);
	} else {
		mci_write(h, MCI_IRQENABLE_BASE, MMCIMASK0);
	}

	/*
	 * Standard data-plane sequencing: arm the DMA engine + write
	 * DATACTRL BEFORE the command. Works for reads (DPSM sits
	 * waiting for the card to start streaming) and for the
	 * vast majority of writes (CMD24 single-block, CMD53 SDIO
	 * byte/block mode, ...). The DPSM doesn't actually clock any
	 * bytes onto DAT[3:0] until the card responds.
	 *
	 * The ONE exception is MMC/SD multi-block writes (CMD25),
	 * which on this controller desync if DATACTRL is armed before
	 * R1 response -- DPSM begins clocking before ADM has CRCI'd
	 * anything in, FIFO underruns, DATAEND never fires.
	 * cmd25_defer_dctrl (set in setup_data) opts those out.
	 */
	if (mrq->data && !h->cmd25_defer_dctrl && !h->sniper_shot) {
		u32 pre_status = mci_read(h, MMCISTATUS);
		u32 pre_fifocnt = mci_read(h, SDC7X30_FIFOCNT);
		u32 pre_datalen = mci_read(h, MMCIDATALENGTH);

		if (h->dma_in_use)
			dma_async_issue_pending(h->dma_chan);
		mci_write(h, h->dctrl_save, MMCIDATACTRL);

		dev_dbg(h->dev,
			"early_arm: %s CMD%u arg=0x%08x PRE: STATUS=0x%08x FIFOCNT=%u DATALEN=%u dctrl=0x%08x POST: STATUS=0x%08x FIFOCNT=%u DATACTRL_rb=0x%08x\n",
			(mrq->data->flags & MMC_DATA_READ) ? "READ" : "WRITE",
			mrq->cmd->opcode, mrq->cmd->arg,
			pre_status, pre_fifocnt, pre_datalen,
			h->dctrl_save,
			mci_read(h, MMCISTATUS),
			mci_read(h, SDC7X30_FIFOCNT),
			mci_read(h, MMCIDATACTRL));
	} else if (mrq->data && h->sniper_shot) {
		dev_dbg(h->dev,
			"early_arm: WRITE CMD%u arg=0x%08x SKIPPED -- sniper_shot, start_cmd will arm DATACTRL + load FIFO + trigger CMD as tight block\n",
			mrq->cmd->opcode, mrq->cmd->arg);
	}

	msm7x30_sdcc_start_cmd(h, mrq->cmd);

	/*
	 * CMD25 multi-block-write deferral: when cmd25_defer_dctrl is
	 * set we DID NOT arm DATACTRL above. handle_cmd's post-
	 * CMDRESPEND branch does it then. See setup_data for the
	 * detection logic and the desync explanation.
	 *
	 * The WRITE data plane is armed from the IRQ handler in
	 * handle_cmd() when MCI_CMDRESPEND fires -- at that point we
	 * know the card has accepted the command and is ready to receive.
	 * This matches mainline mmci.c's start_data path.
	 */

	spin_unlock_irqrestore(&h->lock, flags);
}

/* ---- IRQ handler ---------------------------------------------------- */

static void msm7x30_sdcc_handle_cmd(struct msm7x30_sdcc *h, u32 status)
{
	struct mmc_command *cmd = h->cmd;
	struct mmc_request *mrq;
	int has_data;

	if (!cmd)
		return;

	if (status & MCI_CMDTIMEOUT) {
		cmd->error = -ETIMEDOUT;
		sdcc_dbg_cmd(mmc_dev(h->mmc), cmd->opcode,
			 "cmd_done: CMD%d TIMEOUT (status=0x%08x)\n",
			 cmd->opcode, status);
	} else if ((status & MCI_CMDCRCFAIL) &&
		   (cmd->flags & MMC_RSP_CRC)) {
		cmd->error = -EILSEQ;
		sdcc_dbg_cmd(mmc_dev(h->mmc), cmd->opcode,
			 "cmd_done: CMD%d CRCFAIL (status=0x%08x resp0=0x%08x)\n",
			 cmd->opcode, status, mci_read(h, MMCIRESPONSE0));
	} else if (status & (MCI_CMDRESPEND | MCI_CMDSENT |
			     MCI_CMDCRCFAIL)) {
		/*
		 * Response received. CMDCRCFAIL is treated as success when
		 * the command's response format has no CRC (R3 OCR, R4 SDIO
		 * OCR): the controller still computes a CRC over the
		 * stuffing bits and flags failure, but the response payload
		 * in RESPONSEn is valid.
		 */
		cmd->error = 0;
		if (cmd->flags & MMC_RSP_PRESENT) {
			cmd->resp[0] = mci_read(h, MMCIRESPONSE0);
			cmd->resp[1] = mci_read(h, MMCIRESPONSE1);
			cmd->resp[2] = mci_read(h, MMCIRESPONSE2);
			cmd->resp[3] = mci_read(h, MMCIRESPONSE3);
			sdcc_dbg_cmd(mmc_dev(h->mmc), cmd->opcode,
				 "cmd_done: CMD%d %s resp=[%08x %08x %08x %08x]\n",
				 cmd->opcode,
				 (status & MCI_CMDCRCFAIL) ?
					"RESPEND(nocrc)" : "RESPEND",
				 cmd->resp[0], cmd->resp[1],
				 cmd->resp[2], cmd->resp[3]);
		} else {
			sdcc_dbg_cmd(mmc_dev(h->mmc), cmd->opcode,
				 "cmd_done: CMD%d SENT (no response expected)\n",
				 cmd->opcode);
		}

		/*
		 * SDIO R5 ERROR fast-fail. CMD52 (SD_IO_RW_DIRECT, 52) and
		 * CMD53 (SD_IO_RW_EXTENDED, 53) carry R5 responses where the
		 * chip can flag a function-level error in the flag byte
		 * (resp[0][15:8] on msmsdcc). If ERROR / COM_CRC_ERROR /
		 * ILLEGAL_COMMAND is set, the chip is refusing the
		 * transaction and won't drive DAT lines for the data phase.
		 * Disarm DPSM and fail immediately instead of waiting for
		 * MMCIDATATIMER (8M cycles = ~7s at our sclk).
		 *
		 * Also helps the chip recover: leaving DPSM armed holds CLK
		 * active and may keep the chip's TRN-busy state asserted.
		 * Releasing the bus lets the chip clear its own state for
		 * the next CMD.
		 */
		if (msm7x30_sdcc_sdio_r5_fastfail &&
		    !cmd->error && (cmd->flags & MMC_RSP_PRESENT) &&
		    (cmd->opcode == SD_IO_RW_DIRECT ||
		     cmd->opcode == SD_IO_RW_EXTENDED)) {
			u32 r5_err = R5_STATUS(cmd->resp[0]);
			if (r5_err) {
				dev_dbg(h->dev,
					"r5_fastfail: CMD%u R5 status=0x%08x mask=0x%08x -- skipping data phase\n",
					cmd->opcode, cmd->resp[0], r5_err);
				cmd->error = -EIO;
				mci_write(h, 0, MMCIDATACTRL); /* disarm DPSM */
				if (h->data)
					h->data->error = -EIO;
			}
		}

		/*
		 * WRITE data plane: arm the ADM and write DATACTRL with
		 * DMAENABLE now that the card has acknowledged the command
		 * and is committed to RCV state. Doing this earlier (e.g.
		 * from request() before the response) lets the ADM push
		 * data into the TX FIFO while the DPSM is still pre-command;
		 * for multi-block CMD25 this desynchronises the DPSM and
		 * DATAEND never fires. Matches mainline mmci.c which fires
		 * its data plane from the IRQ path.
		 */
		/*
		 * Late (deferred) DATACTRL arm. Only fires for the CMD25
		 * deferral path -- everything else armed DATACTRL early
		 * in request() concurrent with the command. See setup_data
		 * and request() for the rationale.
		 */
		if (h->cmd25_defer_dctrl &&
		    !cmd->error && h->data &&
		    !(h->data->flags & MMC_DATA_READ)) {
			u32 pre_status = mci_read(h, MMCISTATUS);
			u32 pre_fifocnt = mci_read(h, SDC7X30_FIFOCNT);
			u32 pre_datalen = mci_read(h, MMCIDATALENGTH);

			if (h->dma_in_use)
				dma_async_issue_pending(h->dma_chan);
			mci_write(h, h->dctrl_save, MMCIDATACTRL);

			dev_dbg(h->dev,
				"cmd25_late_arm: CMD%u done, arming DPSM. PRE: STATUS=0x%08x FIFOCNT=%u DATALEN=%u DATACTRL_about_to=0x%08x POST: STATUS=0x%08x FIFOCNT=%u\n",
				cmd->opcode, pre_status, pre_fifocnt,
				pre_datalen, h->dctrl_save,
				mci_read(h, MMCISTATUS),
				mci_read(h, SDC7X30_FIFOCNT));
		}
	} else {
		/* Not a command-status IRQ; nothing to do here. */
		return;
	}

	mrq = h->mrq;
	has_data = !!(h->data);
	h->cmd = NULL;

	/*
	 * SDIO CMD53 byte-mode race: when a CMD53 PIO read fits entirely
	 * in one IRQ cycle, both DATAEND and CMDRESPEND latch in the same
	 * MCI_STATUS read. handle_data runs first, completes the request
	 * via data_done, and clears h->mrq. Then handle_cmd runs for the
	 * still-asserted CMDRESPEND bit with h->mrq == NULL, and the
	 * mmc_request_done(NULL) below derefs NULL and oopses. data_done
	 * already issued mmc_request_done(mrq); we just need to skip the
	 * second one here.
	 */
	if (!mrq) {
		dev_dbg(h->dev,
			"handle_cmd: CMD%u completed but mrq already released by data_done (CMD53 byte-mode race)\n",
			cmd->opcode);
		return;
	}

	if (cmd->error || !has_data) {
		/* No data phase, or command failed: complete the request. */
		if (cmd->error && h->data) {
			enum dma_data_direction dir =
				(h->data->flags & MMC_DATA_READ) ?
				DMA_FROM_DEVICE : DMA_TO_DEVICE;

			if (h->dma_in_use) {
				dmaengine_terminate_async(h->dma_chan);
				if (!h->dma_uses_bounce)
					dma_unmap_sg(h->dma_chan->device->dev,
						     h->data->sg,
						     h->data->sg_len, dir);
				h->dma_in_use = false;
				h->dma_submitted = false;
				h->dma_uses_bounce = false;
			} else {
				/*
				 * PIO completion path. pagefault_disable wrap:
				 * sg_miter_stop's WARN_ON_ONCE(!pagefault_
				 * disabled()) under SG_MITER_ATOMIC otherwise
				 * fires from IRQ ctx.
				 */
				pagefault_disable();
				sg_miter_stop(&h->sg_miter);
				pagefault_enable();
				if (h->dma_submitted && h->dma_chan) {
					dmaengine_terminate_async(h->dma_chan);
					dma_unmap_sg(h->dma_chan->device->dev,
						     h->data->sg,
						     h->data->sg_len, dir);
					h->dma_submitted = false;
				}
			}
			h->data = NULL;
		}
		h->mrq = NULL;
		mci_write(h, MCI_IRQENABLE_BASE, MMCIMASK0);
		spin_unlock(&h->lock);
		mmc_request_done(h->mmc, mrq);
		spin_lock(&h->lock);
		return;
	}
	/* Otherwise wait for data-phase completion in the data IRQ path. */
}

/*
 * Reset the entire SDC IP via PCOM clock-regime reset.
 *
 * Asserts the SDC core clock's RST_N line (puts the IP block in reset:
 * every register, state machine, and FIFO returns to power-on defaults --
 * crucially including the STATUS bits like RXACTIVE/CMDACTIVE that aren't
 * clearable through MCICLEAR). Then deasserts RST_N to release the IP.
 *
 * The controller registers (POWER, CLOCK) and our IRQ mask need to be
 * re-programmed afterwards. Mirrors downstream's msmsdcc_reset_and_restore()
 * which calls clk_reset(CLK_RESET_ASSERT/DEASSERT) on its host->clk.
 */
/*
 * Soft recovery: clear latched STATUS bits, disarm DPSM, reload IRQ
 * mask. Does NOT touch RST_N or controller power/clock state, so the
 * SDIO bus stays in sync with the chip. This is what we want for SDIO
 * data errors -- the chip is stateful, a missed data phase is not a
 * controller failure, and toggling RST_N leaves the bus desync'd vs
 * the chip's still-live state machine.
 *
 * STATUS bits like RXACTIVE/CMDACTIVE/DATABLOCKEND are sticky and
 * MCICLEAR can't normally clear them while a CMD/DAT operation is in
 * progress -- but after a data error the operation has aborted, so
 * writing MMCIDATACTRL=0 first puts the DPSM idle and then MCICLEAR
 * does drop the static bits. If STATUS still has the stuck pattern
 * afterwards the upper layer's retry will surface the issue; we don't
 * cascade into RST_N.
 */
static void msm7x30_sdcc_reset_soft(struct msm7x30_sdcc *h)
{
	u32 status_before, status_after;

	status_before = mci_read(h, MMCISTATUS);

	mci_write(h, 0, MMCIDATACTRL);		/* disarm DPSM */
	mci_write(h, MCI_CLEAR_STATIC, MMCICLEAR); /* drop sticky STATUS bits */
	mci_write(h, MCI_IRQENABLE_BASE, MMCIMASK0); /* re-mask */

	status_after = mci_read(h, MMCISTATUS);
	dev_info(h->dev,
		 "reset_soft: STATUS 0x%08x -> 0x%08x (no RST_N)\n",
		 status_before, status_after);
}

/*
 * Hard recovery: asserts the SDC core clock's RST_N line. Every
 * register, state machine and FIFO returns to power-on defaults --
 * including the STATUS bits that aren't otherwise clearable. Then
 * controller power/clock and IRQ mask are restored.
 *
 * Used for crash-recovery on flaky SD cards. Mirrors downstream's
 * msmsdcc_reset_and_restore() which calls clk_reset(ASSERT/DEASSERT)
 * on host->clk. Gated by the DT prop "qcom,reset-on-error"; default
 * recovery is the soft path above.
 */
static void msm7x30_sdcc_reset_hard(struct msm7x30_sdcc *h)
{
	u32 saved_clock = mci_read(h, MMCICLOCK);
	int ret;

	if (!h->core_reset) {
		dev_warn_once(h->dev, "no reset control; skipping reset\n");
		return;
	}

	dev_info(h->dev, "reset_hard: asserting RST_N (saved CLOCK=0x%08x PWR=0x%08x)\n",
		 saved_clock, h->pwr);

	ret = reset_control_assert(h->core_reset);
	if (ret)
		dev_warn(h->dev, "reset_control_assert: %d\n", ret);
	udelay(20);
	ret = reset_control_deassert(h->core_reset);
	if (ret)
		dev_warn(h->dev, "reset_control_deassert: %d\n", ret);

	/* Restore power and clock; the reset cleared them. */
	mci_write(h, h->pwr, MMCIPOWER);
	mci_write(h, saved_clock, MMCICLOCK);
	mci_write(h, 0, MMCIDATACTRL);
	mci_write(h, 0, MMCIMASK1);
	mci_write(h, MCI_IRQENABLE_BASE, MMCIMASK0);
	mci_write(h, MCI_CLEAR_STATIC, MMCICLEAR);

	dev_info(h->dev, "reset_hard: done, STATUS=0x%08x\n",
		 mci_read(h, MMCISTATUS));
}

/*
 * Data-error recovery dispatch. Default = soft (clear bits, no RST_N).
 * Hosts that set "qcom,reset-on-error" in DT (typically only sdcc4
 * microSD) get the legacy downstream RST_N path.
 */
static void msm7x30_sdcc_reset_and_restore(struct msm7x30_sdcc *h)
{
	if (h->reset_on_error)
		msm7x30_sdcc_reset_hard(h);
	else
		msm7x30_sdcc_reset_soft(h);
}

static void msm7x30_sdcc_handle_data(struct msm7x30_sdcc *h, u32 status)
{
	struct mmc_data *data = h->data;
	struct mmc_request *mrq;
	unsigned int xfer_before = h->xfer_remain;

	if (!data)
		return;

	/*
	 * MSM7x30 SDC DPSM-settle latency: in multi-block WRITE (CMD25)
	 * the DPSM advances to block N+1 only after PROGDONE has been
	 * ACK'd via MMCICLEAR. Without sufficient settle time between the
	 * ACK and the next IRQ servicing pass, the DPSM wedges -- no
	 * DATAEND, no error, just frozen at block 1.
	 *
	 * Either path supplies the latency: the debug=1 dev_info dispatch
	 * + four MMIO reads naturally take 50-100 us; the debug=0 path
	 * uses udelay(dpsm_settle_us) -- runtime-tunable so we can sweep
	 * the lower bound without a rebuild.
	 */
	if (msm7x30_sdcc_debug)
		dev_info(h->dev,
			 "handle_data: %s status=0x%08x FIFOCNT=%u MASK0=0x%08x DATALEN=%u DATACTRL=0x%08x xfer_remain=%u\n",
			 (data->flags & MMC_DATA_READ) ? "READ" : "WRITE",
			 status,
			 mci_read(h, SDC7X30_FIFOCNT),
			 mci_read(h, MMCIMASK0),
			 mci_read(h, MMCIDATALENGTH),
			 mci_read(h, MMCIDATACTRL),
			 h->xfer_remain);
	else if (msm7x30_sdcc_dpsm_settle_us > 0)
		udelay(msm7x30_sdcc_dpsm_settle_us);

	/* PIO drain only applies when DMA is NOT active; with DMA the
	 * ADM engine has been moving bytes asynchronously and h->xfer_remain
	 * isn't tracked. drain handles RX only -- TXFIFOHALFEMPTY removed
	 * from this dispatch because pio_drain WARN_ON_ONCEs on !MMC_DATA_READ
	 * and would no-op anyway. */
	if (!h->dma_in_use &&
	    (status & (MCI_RXDATAAVLBL | MCI_RXFIFOHALFFULL)))
		msm7x30_sdcc_pio_drain(h);

	if (status & MCI_DATATIMEOUT)
		data->error = -ETIMEDOUT;
	else if (status & MCI_DATACRCFAIL)
		data->error = -EILSEQ;
	else if (status & (MCI_TXUNDERRUN | MCI_RXOVERRUN))
		data->error = -EIO;
	else if (status & MCI_DATAEND)
		data->error = 0;
	else
		return;	/* still running */

	if (h->dma_in_use) {
		enum dma_data_direction dir;

		/* Use terminate_async because we're in IRQ context;
		 * terminate_sync waits on the completion tasklet which
		 * cannot run while we hold this IRQ. */
		if (data->error)
			dmaengine_terminate_async(h->dma_chan);
		/*
		 * Bounce-path: data->sg was never dma_map_sg'd; the
		 * permanent bounce mapping done at probe stays valid.
		 * Nothing to unmap.
		 */
		if (!h->dma_uses_bounce) {
			dir = (data->flags & MMC_DATA_READ) ?
				DMA_FROM_DEVICE : DMA_TO_DEVICE;
			dma_unmap_sg(h->dma_chan->device->dev, data->sg,
				     data->sg_len, dir);
		}
		if (!data->error)
			data->bytes_xfered = data->blksz * data->blocks;
		h->dma_submitted = false;
		h->dma_uses_bounce = false;
	} else {
		/* PIO completion path. */
		if ((data->flags & MMC_DATA_READ) &&
		    (!data->error || data->error == -EILSEQ))
			msm7x30_sdcc_pio_drain(h);

		/*
		 * pagefault_disable wrap: SG_MITER_ATOMIC + IRQ context.
		 * sg_miter_stop's WARN_ON_ONCE(!pagefault_disabled()) only
		 * counts explicit pagefault_disable / __pagefault_disabled
		 * counter, not in_irq() -- so even though preempt is off,
		 * the WARN fires unless we bump the counter ourselves.
		 */
		pagefault_disable();
		sg_miter_stop(&h->sg_miter);
		pagefault_enable();
		if (!data->error)
			data->bytes_xfered =
				data->blksz * data->blocks - h->xfer_remain;

		/*
		 * Dry-run cleanup: a DMA descriptor was prep'd and submitted
		 * but never issued. Cancel it now so it doesn't linger in the
		 * vchan queue. terminate_async is safe from IRQ context
		 * (terminate_sync would sleep waiting on the tasklet).
		 */
		if (h->dma_submitted && h->dma_chan) {
			dmaengine_terminate_async(h->dma_chan);
			if (data->sg && data->sg_len)
				dma_unmap_sg(h->dma_chan->device->dev,
					     data->sg, data->sg_len,
					     (data->flags & MMC_DATA_READ) ?
					     DMA_FROM_DEVICE : DMA_TO_DEVICE);
			h->dma_submitted = false;
		}
	}

	/*
	 * Short-drain promotion. The controller can raise DATAEND while
	 * we never managed to pull any FIFO words (RXDATAAVLBL stays
	 * asserted with FIFOCNT=0 -- controller bug or unusual semantics).
	 * In that case status indicates "success" but data->bytes_xfered
	 * is 0 and mmc-core then reads back uninitialised buffer as the
	 * SCR -> "invalid bus width" -EINVAL. Promote to -EIO so our
	 * reset_and_restore path runs and the next attempt starts clean,
	 * AND so mmc-core sees an explicit error instead of a silent
	 * zero-byte transfer.
	 */
	if (!data->error && data->bytes_xfered <
	    (unsigned int)data->blksz * data->blocks) {
		sdcc_dbg(mmc_dev(h->mmc),
			 "data_done: short drain (xfered=%u expected=%u) -- promoting to -EIO\n",
			 data->bytes_xfered,
			 data->blksz * data->blocks);
		data->error = -EIO;
	}

	sdcc_dbg(mmc_dev(h->mmc),
		 "data_done: %s status=0x%08x err=%d drained=%u of %u (xfered=%u)\n",
		 (data->flags & MMC_DATA_READ) ? "READ" : "WRITE",
		 status, data->error,
		 xfer_before - h->xfer_remain,
		 data->blksz * data->blocks,
		 data->bytes_xfered);

	/*
	 * For short read transfers (typically the 8-byte SCR on CMD51 or
	 * the 64-byte CSR on CMD13/etc.), dump the buffer so we can tell
	 * "good bytes in wrong order" from "garbage". A real SCR starts
	 * with byte 0 in {0x00, 0x01, 0x02} (SCR_STRUCTURE high nibble = 0)
	 * and byte 0 low nibble = SD_SPEC version; bus_widths is at byte 2.
	 */
	if ((data->flags & MMC_DATA_READ) && data->sg &&
	    data->sg->length <= 64) {
		void *kaddr = kmap_local_page(sg_page(data->sg));

		if (kaddr) {
			print_hex_dump(KERN_INFO, "data: ",
				       DUMP_PREFIX_OFFSET, 16, 1,
				       kaddr + data->sg->offset,
				       min_t(size_t, data->sg->length, 32),
				       false);
			kunmap_local(kaddr);
		}
	}

	mrq = h->mrq;
	/*
	 * Mirror of the CMD53 byte-mode NULL guard in handle_cmd: h->mrq
	 * may have been cleared by a concurrent handle_cmd path that ran
	 * earlier in the same IRQ cycle (e.g. command-error branch nulled
	 * everything). Without a check, mrq->stop below and the trailing
	 * mmc_request_done(h->mmc, mrq) both NULL-deref. Bail cleanly:
	 * there's no request to complete.
	 */
	if (!mrq) {
		dev_dbg(h->dev,
			"data_done: mrq already released by handle_cmd; nothing to complete\n");
		h->data = NULL;
		mci_write(h, MCI_IRQENABLE_BASE, MMCIMASK0);
		mci_write(h, 0, MMCIDATACTRL);
		return;
	}
	h->data = NULL;
	h->mrq = NULL;
	mci_write(h, MCI_IRQENABLE_BASE, MMCIMASK0);
	mci_write(h, 0, MMCIDATACTRL);	/* disarm DPSM */

	/*
	 * On data errors, reset the entire SDC IP block via PCOM
	 * RESET_ASSERT/DEASSERT (downstream's msmsdcc_reset_and_restore).
	 * Without this the controller stays with RXACTIVE / CMDACTIVE /
	 * DATABLOCKEND latched in STATUS from the failed transfer and the
	 * next request wedges on a stale state machine. MCICLEAR can't
	 * clear those state bits -- only an IP reset can.
	 */
	if (data->error) {
		spin_unlock(&h->lock);
		msm7x30_sdcc_reset_and_restore(h);
		spin_lock(&h->lock);
	}

	/*
	 * Slow-write watchdog. Unconditional (not debug-gated). Two tiers:
	 *   - dev_warn at "catastrophic" (>= slow_write_ms): DPSM stall,
	 *     wedge-and-recover, request-level failure surfacing as a
	 *     long latency.
	 *   - dev_info at "above expectation" (> blocks * per_block_us):
	 *     long-tail completions, card-side flash GC. Quieter so we
	 *     don't spam dmesg during sustained writes.
	 * Both report block count, blksz, xfered, err, elapsed and
	 * expected ms so the log alone is enough to triage.
	 *
	 * Placed BEFORE the mrq->stop dispatch -- CMD25 multi-block
	 * writes always carry an mrq->stop (CMD12), so anything after
	 * that branch never fires for the actual sustained-write
	 * workload we care about measuring. The data transfer is
	 * already complete here (this is data_done), so elapsed from
	 * req_start to now is the right metric regardless of whether
	 * the stop has run yet.
	 */
	if (!(data->flags & MMC_DATA_READ)) {
		s64 elapsed_ms = ktime_ms_delta(ktime_get(), h->req_start);
		/*
		 * blocks * per_block_us fits in u32 across all realistic
		 * inputs (max_blk_count <= 4096; per_block_us realistically
		 * <= 1e6) so we avoid 64-bit divide here.
		 */
		u32 expected_ms = msm7x30_sdcc_per_block_us > 0
			? (data->blocks * (u32)msm7x30_sdcc_per_block_us) / 1000
			: 0;

		if (msm7x30_sdcc_slow_write_ms > 0 &&
		    elapsed_ms >= msm7x30_sdcc_slow_write_ms)
			dev_warn(mmc_dev(h->mmc),
				 "very slow WRITE: %lld ms (expected ~%u) for %u blocks x %u (xfered=%u err=%d)\n",
				 elapsed_ms, expected_ms,
				 data->blocks, data->blksz,
				 data->bytes_xfered, data->error);
		else if (expected_ms > 0 && elapsed_ms > expected_ms)
			dev_info(mmc_dev(h->mmc),
				 "slow WRITE: %lld ms (expected ~%u) for %u blocks x %u (xfered=%u err=%d)\n",
				 elapsed_ms, expected_ms,
				 data->blocks, data->blksz,
				 data->bytes_xfered, data->error);
	}

	if (mrq->stop) {
		/*
		 * Issue stop synchronously (mmc core may also queue one)
		 * and defer mmc_request_done to the cmd IRQ that completes
		 * the stop. Reinstating h->mrq tells cmd_done that the
		 * pending mrq still needs final completion.
		 */
		msm7x30_sdcc_start_cmd(h, mrq->stop);
		h->mrq = mrq;
		return;
	}

	spin_unlock(&h->lock);
	mmc_request_done(h->mmc, mrq);
	spin_lock(&h->lock);
}

static irqreturn_t msm7x30_sdcc_irq(int irq, void *dev_id)
{
	struct msm7x30_sdcc *h = dev_id;
	u32 status, mask;
	unsigned int iter = 0;

	spin_lock(&h->lock);
	for (;;) {
		/*
		 * Gate the loop exit on bits actually enabled in MASK0. When
		 * h->data goes NULL (e.g. handle_cmd completed a CMD-only
		 * request), MASK0 has been narrowed back to MCI_IRQENABLE_BASE
		 * which excludes the FIFO bits. Stale FIFO state on the
		 * controller (RXDATAAVLBL / RXFIFOHALFFULL) would otherwise
		 * keep the outer loop spinning forever: bits in STATUS but no
		 * corresponding mask bit means the IRQ line itself wouldn't be
		 * asserted, so the only way out is to ignore them here too.
		 */
		mask = mci_read(h, MMCIMASK0);
		status = mci_read(h, MMCISTATUS) & mask;
		if (!status)
			break;

		/*
		 * Defensive iteration cap. If the controller's STATUS keeps
		 * asserting a bit in our MASK that no handler clears, we'd
		 * spin here forever with IRQs effectively off (we're in IRQ
		 * context, no scheduling), and USB / kmsg / userspace die.
		 * Witnessed during BCM4329 chip-init when a CMD53 stalls and
		 * the controller leaves RXFIFOHALFFULL / RXDATAAVLBL latched.
		 * Cap at 1000 iterations -- well above any normal request --
		 * and on exit narrow MMCIMASK0 to the base (no FIFO bits)
		 * so the IRQ line de-asserts. mmc-core's per-request timer
		 * will then surface the stall as -ETIMEDOUT cleanly.
		 */
		if (++iter > 1000) {
			dev_warn_ratelimited(h->dev,
				"msm7x30_sdcc_irq: bailing after %u iters, STATUS=0x%08x MASK0=0x%08x\n",
				iter, status, mask);
			mci_write(h, MCI_IRQENABLE_BASE, MMCIMASK0);
			break;
		}

		mci_write(h, status & MCI_CLEAR_STATIC, MMCICLEAR);

		if (status & (MCI_CMDRESPEND | MCI_CMDSENT |
			      MCI_CMDCRCFAIL | MCI_CMDTIMEOUT))
			msm7x30_sdcc_handle_cmd(h, status);

		if (status & (MCI_DATAEND | MCI_DATATIMEOUT |
			      MCI_DATACRCFAIL | MCI_TXUNDERRUN |
			      MCI_RXOVERRUN | MCI_RXDATAAVLBL |
			      MCI_RXFIFOHALFFULL |
			      MCI_TXFIFOHALFEMPTY |
			      SDC7X30_PROGDONE))
			msm7x30_sdcc_handle_data(h, status);
	}
	spin_unlock(&h->lock);
	return IRQ_HANDLED;
}

/*
 * pio_irq (vic 101) -- step 1 of the incremental two-IRQ port. This
 * handler does NOT drive PIO transfers: MMCIMASK1 stays at 0. But on
 * MSM7x30 the SDC has been observed to raise vic 101 independently of
 * MASK1 for sticky bits (SDIOINTR / PROGDONE), leaving the IRQ line
 * latched and the kernel seeing spurious IRQs. Acking those bits keeps
 * the line clean.
 *
 * Returns IRQ_NONE when nothing sticky to claim, so other handlers on
 * a shared line aren't starved.
 */
static irqreturn_t msm7x30_sdcc_pio_irq(int irq, void *dev_id)
{
	struct msm7x30_sdcc *h = dev_id;
	u32 status, sticky;
	unsigned long flags;
	irqreturn_t ret = IRQ_NONE;

	spin_lock_irqsave(&h->lock, flags);

	status = mci_read(h, MMCISTATUS);
	sticky = status & (SDC7X30_SDIOINTR | SDC7X30_PROGDONE);
	if (sticky) {
		mci_write(h, sticky, MMCICLEAR);
		ret = IRQ_HANDLED;
	}

	spin_unlock_irqrestore(&h->lock, flags);
	return ret;
}

/* ---- Probe / remove ------------------------------------------------- */

static const struct mmc_host_ops msm7x30_sdcc_ops = {
	.request	= msm7x30_sdcc_request,
	.set_ios	= msm7x30_sdcc_set_ios,
	.get_cd		= msm7x30_sdcc_get_cd,
	.get_ro		= msm7x30_sdcc_get_ro,
};


static ssize_t host_recycle_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct msm7x30_sdcc *h = dev_get_drvdata(dev);
	int ret;

	if (!h || !h->mmc)
		return -ENODEV;

	dev_info(dev,
		 "host_recycle: removing host (chip OFF via pwrseq), 200 ms, then re-adding\n");
	mmc_remove_host(h->mmc);
	msleep(200);
	ret = mmc_add_host(h->mmc);
	if (ret) {
		dev_err(dev, "host_recycle: mmc_add_host failed: %d\n", ret);
		return ret;
	}
	dev_info(dev, "host_recycle: done; SDIO rescan will re-probe brcmfmac\n");
	return count;
}
static DEVICE_ATTR_WO(host_recycle);

static int msm7x30_sdcc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mmc_host *mmc;
	struct msm7x30_sdcc *h;
	struct resource *mmio;
	int ret;

	/*
	 * Optional skip-list (ignore_addresses module param). Allows
	 * holding sdcc3 off auto-probe while iterating on WiFi bring-up
	 * params. Match against the MMIO base from the first resource.
	 * Explicit `echo .. > .../bind` still works -- the driver core
	 * will call probe() again, this gate fires the same way until
	 * the user clears the skip list at runtime.
	 */
	mmio = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (mmio && msm7x30_sdcc_should_ignore(mmio->start)) {
		dev_info(dev,
			 "probe skipped (matches ignore_addresses=%s); clear and re-bind to enable\n",
			 msm7x30_sdcc_ignore_addresses);
		return -ENODEV;
	}

	mmc = mmc_alloc_host(sizeof(*h), dev);
	if (!mmc)
		return -ENOMEM;
	h = mmc_priv(mmc);
	h->mmc = mmc;
	h->dev = dev;
	spin_lock_init(&h->lock);

	/*
	 * DMA channel acquisition is the FIRST thing we touch after
	 * the host alloc -- a -EPROBE_DEFER bounces us out before we
	 * spend cycles on ioremap, IRQ requests, clocks, regulator,
	 * pinctrl and the probe-quiesce check, all of which the kernel
	 * would dutifully redo on every deferred-retry. Probe aborts
	 * -ENODEV when no qcom_adm channel can be obtained: multi-block
	 * data movement on this driver runs through DMA, period.
	 */
	h->dma_chan = dma_request_chan(dev, "rxtx");
	if (IS_ERR(h->dma_chan)) {
		ret = PTR_ERR(h->dma_chan);
		h->dma_chan = NULL;
		if (ret == -EPROBE_DEFER) {
			ret = dev_err_probe(dev, ret,
					    "dma_request_chan rxtx\n");
			goto err_free_host;
		}
		dev_err(dev, "dma_request_chan rxtx failed (%d); aborting\n",
			ret);
		ret = -ENODEV;
		goto err_free_host;
	}
	dev_info(dev, "DMA channel acquired: %s\n",
		 dma_chan_name(h->dma_chan));

	h->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(h->base)) {
		ret = PTR_ERR(h->base);
		goto err_free_host;
	}

	h->irq = platform_get_irq(pdev, 0);
	if (h->irq < 0) {
		ret = h->irq;
		goto err_free_host;
	}
	/*
	 * pio_irq (vic 101 on SDC4) is dedicated to MMCIMASK1 events. Per
	 * downstream's resource layout, the SDC has TWO independent IRQ
	 * lines. With only vic 100 (cmd_irq) registered, any controller
	 * event that hardware-routes to vic 101 (e.g. latched SDIOINTR
	 * pulses observed on this SoC) leaves the line asserted with no
	 * Linux handler -- which is fine until a sticky bit accumulates,
	 * then the kernel sees a "spurious" IRQ storm and disables the
	 * line. Register a minimal handler that just acks the sticky bits.
	 * MASK1 itself is left at 0 here; this is the
	 *   "ack stickies, don't enable FIFO yet"
	 * step in the incremental bring-up.
	 */
	h->pio_irq = platform_get_irq_byname_optional(pdev, "pio_irq");
	if (h->pio_irq < 0)
		h->pio_irq = platform_get_irq_optional(pdev, 1);
	/* pio_irq is optional for this step; if DT only provides one IRQ
	 * we silently continue with cmd_irq alone (matches -194 behaviour). */
	if (h->pio_irq < 0)
		h->pio_irq = 0;

	/*
	 * reg_base feeds DMA slave-config (cfg.src_addr / dst_addr =
	 * reg_base + MMCIFIFO). The MMIO mapping itself is via the
	 * devm_platform_ioremap below; this is just the physical addr
	 * the qcom_adm engine needs to write the FIFO.
	 */
	{
		struct resource res;

		if (of_address_to_resource(dev->of_node, 0, &res) == 0)
			h->reg_base = res.start;
	}

	/*
	 * SDC pin mux via pinctrl framework. Downstream's board file
	 * config_gpio_table(sdcard_on_gpio_table) runs before
	 * msm_add_sdcc(); pinctrl-pcom-msm7x30 routes the same PCOM RPC
	 * 37 sequence through pinctrl_select_state, applied here at
	 * probe via the standard "default" state.
	 *
	 * Errors are non-fatal -- the modem CMM may partially reject a
	 * group on some firmware variants (the provider continues
	 * pin-by-pin). The aliveness check after clk + MCI_PWR_UP will
	 * catch a truly dead controller.
	 *
	 * Card VDD is no longer enabled here -- vmmc-supply is wired in
	 * DT and the mmc core's mmc_regulator_set_ocr fires it from
	 * set_ios on MMC_POWER_UP, before the first MMCIPOWER write.
	 */
	ret = PTR_ERR_OR_ZERO(devm_pinctrl_get_select_default(dev));
	if (ret == -EPROBE_DEFER)
		goto err_free_host;
	if (ret)
		dev_warn(dev, "pinctrl default state: %d (continuing)\n", ret);

	/*
	 * Optional HTC-specific eMMC RST pulse. Speedy boards wire
	 * SPEEDY_GPIO_EMMC_RST (TLMM 88) to the eMMC's RST_n input;
	 * downstream's board-speedy.c also configures it as
	 * GPIO/OUTPUT/NO_PULL/8mA at boot, but never drives a value at
	 * runtime.  When booted via fastboot (cold-handoff from HBOOT,
	 * which didn't enable SDC2 to load us) the eMMC + modem-side
	 * SDC2 clock arbiter need a kick to come up:
	 *
	 *   1. The pinctrl provider has already applied the pin config
	 *      (emmc_rst_pin group), so func/dir/pull/drv are right.
	 *   2. Drive low via PCOM_GPIO_OUT for >= eMMC tRST_W (per JEDEC
	 *      eMMC 4.x, ~1 us minimum; we hold for 10 ms to also
	 *      satisfy controller-side reset hold times comfortably).
	 *   3. Drive high to release reset; wait ~100 ms for the eMMC
	 *      to come out of init mode.
	 *
	 * Gated on the DT prop "qcom,htc-emmc-rst-pcom-gpio" -- present
	 * only on sdcc2 (Speedy eMMC); sdcc4 (microSD) is unaffected.
	 *
	 * Side effect: pulsing the RST line also clears any TEMPORARY
	 * eMMC write-protect group on the boot/recovery partitions,
	 * which is how this hook also unblocks dd-to-mmcblk0p22 from
	 * userspace after the SDC2 host is up.
	 */
	{
		u32 rst_gpio;

		if (!of_property_read_u32(dev->of_node,
					  "qcom,htc-emmc-rst-pcom-gpio",
					  &rst_gpio)) {
			unsigned int g, v;

			dev_info(dev,
				 "pulsing eMMC RST_n on GPIO %u via PCOM\n",
				 rst_gpio);
			g = rst_gpio; v = 0;
			ret = qcom_pcom_call(PCOM_GPIO_OUT, &g, &v);
			if (ret)
				dev_warn(dev, "  GPIO_OUT %u <- 0 ret=%d (continuing)\n",
					 rst_gpio, ret);
			/* eMMC tRST_W spec: >= 1 us; 1 ms is comfortable. */
			usleep_range(1000, 1500);

			g = rst_gpio; v = 1;
			ret = qcom_pcom_call(PCOM_GPIO_OUT, &g, &v);
			if (ret)
				dev_warn(dev, "  GPIO_OUT %u <- 1 ret=%d (continuing)\n",
					 rst_gpio, ret);
			/* eMMC tPSU (post-reset setup): ~200 us; 5 ms generous. */
			usleep_range(5000, 6000);
		}
	}

	/*
	 * Clocks via CCF: the "mclk" / "apb_pclk" handles in DT point at
	 * the pcom-clk-msm7x30 provider, which routes enable / disable /
	 * set_rate through qcom_pcom_call. AHB-side gate first, then
	 * controller core clock. devm_clk_get_enabled pairs get +
	 * prepare_enable into a single devm-tracked call -- no manual
	 * clk_disable_unprepare in remove or on probe failure.
	 */
	h->pclk = devm_clk_get_enabled(dev, "apb_pclk");
	if (IS_ERR(h->pclk)) {
		ret = dev_err_probe(dev, PTR_ERR(h->pclk),
				    "clk_get_enabled apb_pclk\n");
		goto err_free_host;
	}
	h->mclk = devm_clk_get_enabled(dev, "mclk");
	if (IS_ERR(h->mclk)) {
		ret = dev_err_probe(dev, PTR_ERR(h->mclk),
				    "clk_get_enabled mclk\n");
		goto err_free_host;
	}

	ret = clk_set_rate(h->mclk, 400000);
	if (ret)
		dev_warn(dev, "clk_set_rate mclk 400kHz: %d (continuing)\n", ret);

	/*
	 * Reset control for the SDC IP block, used by reset_and_restore
	 * to recover after a data CRC fail. Backed by the pcom-reset
	 * provider, which assert/deassert via PCOM_CLKCTL_RPC_RESET_*.
	 * Optional: drivers that lack DT 'resets' fall back to skipping
	 * reset_and_restore with a warn-once.
	 */
	h->core_reset = devm_reset_control_get_optional(dev, "core");
	if (IS_ERR(h->core_reset)) {
		ret = dev_err_probe(dev, PTR_ERR(h->core_reset),
				    "reset_control_get core\n");
		goto err_free_host;
	}

	/*
	 * Probe-time aliveness check. Try to set MCI_PWR_UP and read it
	 * back. If the readback is still 0 then the controller register
	 * block is dead -- AHB/core clocks aren't actually delivering --
	 * and any command we'd issue from mmc_rescan would fire CPSM,
	 * never get an IRQ back, and leave the SDC IRQ line strobing
	 * (which wedges userspace IRQ servicing including the USB
	 * gadget's CDC ACM/ECM endpoints, killing ssh). Bail out of
	 * probe before mmc_add_host -- the mmc core won't issue commands
	 * to a host that never registered, and msm7x30-sdcc.ko unloads
	 * cleanly so the next iteration can retry without a reboot.
	 */
	mci_write(h, MCI_PWR_UP, MMCIPOWER);
	if (mci_read(h, MMCIPOWER) == 0) {
		dev_err(dev,
			"controller register block dead (POWER write returns 0) -- aborting probe to avoid IRQ wedge\n");
		ret = -ENODEV;
		goto err_free_host;
	}

	/*
	 * mclk rate -- no clk framework consumer to query, just assume
	 * the nominal MSM7x30 SDC_MCLK rate. set_ios's divider math
	 * uses this as the parent rate.
	 */
	h->mclk_rate = 48000000;

	mmc_of_parse(mmc);

	/*
	 * Optional TX-FIFO min-fill quirk (DT prop, sdcc3 only currently).
	 * See struct member comment.
	 */
	if (of_property_read_u32(dev->of_node, "qcom,write-pad-fifo-bytes",
				 &h->write_pad_fifo_bytes))
		h->write_pad_fifo_bytes = 0;
	if (h->write_pad_fifo_bytes > sizeof(h->short_write_bounce))
		h->write_pad_fifo_bytes = sizeof(h->short_write_bounce);
	/*
	 * Set up the bounce-DMA mapping whenever we have a DMA channel --
	 * needed for the always-on exact-FIFO-size (64-byte CMD53 from
	 * brcmfmac FW download) bounce path added in build 160, even when
	 * the write-pad-fifo-bytes DT prop is absent. The short-write
	 * (<MCI_FIFOSIZE) padded variant still requires the DT prop,
	 * but the mapping is shared.
	 */
	if (h->dma_chan) {
		/*
		 * Map on the dma_chan's device (qcom_adm), NOT on the SDC
		 * platform device -- they have different DMA masks/IOMMU
		 * domains. dma_unmap_single in remove pairs with this.
		 */
		struct device *dmadev = h->dma_chan->device->dev;

		h->short_write_bounce_dma = dma_map_single(dmadev,
				h->short_write_bounce,
				sizeof(h->short_write_bounce),
				DMA_TO_DEVICE);
		if (dma_mapping_error(dmadev, h->short_write_bounce_dma)) {
			dev_warn(dev,
				 "TX-FIFO min-fill quirk: dma_map_single failed; disabling bounce path\n");
			h->write_pad_fifo_bytes = 0;
		} else {
			dev_info(dev,
				 "TX-FIFO min-fill quirk: short-write bounce buf @ dma=0x%pad, pad-to=%u bytes\n",
				 &h->short_write_bounce_dma,
				 h->write_pad_fifo_bytes);
		}
	} else if (h->write_pad_fifo_bytes) {
		dev_warn(dev,
			 "TX-FIFO min-fill quirk requested but no DMA channel; disabling\n");
		h->write_pad_fifo_bytes = 0;
	}

	/*
	 * vmmc-supply via DT. mmc_regulator_get_supply caches the regulator
	 * handle on mmc->supply.vmmc and narrows mmc->ocr_avail to the
	 * voltage range the supply can actually produce. Without a
	 * vmmc-supply property the call is a no-op and mmc->supply.vmmc
	 * stays NULL/ERR_PTR; set_ios short-circuits the regulator path.
	 */
	ret = mmc_regulator_get_supply(mmc);
	if (ret) {
		dev_err(dev, "mmc_regulator_get_supply: %d\n", ret);
		goto err_free_host;
	}

	mmc->ops = &msm7x30_sdcc_ops;
	mmc->f_min = max(h->mclk_rate / 256, 100000U);
	mmc->f_max = min(h->mclk_rate, 48000000U);
	if (!mmc->ocr_avail)
		mmc->ocr_avail = MMC_VDD_27_28 | MMC_VDD_28_29 | MMC_VDD_29_30 |
				 MMC_VDD_30_31 | MMC_VDD_31_32 | MMC_VDD_32_33 |
				 MMC_VDD_33_34 | MMC_VDD_34_35 | MMC_VDD_35_36;
	mmc->caps |= MMC_CAP_MMC_HIGHSPEED | MMC_CAP_SD_HIGHSPEED;
	/*
	 * Skip eMMC boot partitions across the board. RPMB stays
	 * exposed as ioctl-only and is harmless. mmcblk0boot[01] are
	 * not part of the bring-up scope -- userspace would never write
	 * to them anyway under the read-only DT gate, but keeping the
	 * block devices out of the way avoids accidental probing.
	 */
	mmc->caps2 |= MMC_CAP2_BOOTPART_NOACC;

	/*
	 * Force read-only when DT carries `read-only;`. Used for
	 * Speedy eMMC bring-up (sdcc2) where we don't want any writes
	 * landing on the user area while the data path is still being
	 * shaken out. sdcc4 (microSD) leaves the property unset and
	 * stays writable.
	 */
	h->force_ro = of_property_read_bool(dev->of_node, "read-only");
	if (h->force_ro)
		dev_info(dev, "DT read-only set -- get_ro will report RO\n");

	/*
	 * Per-host data-error recovery policy. Default OFF -> soft recovery
	 * (clear STATUS bits + disarm DPSM + reclear IRQs). Setting
	 * "qcom,reset-on-error" enables the legacy downstream RST_N path.
	 * See struct member comment for the rationale.
	 */
	h->reset_on_error =
		of_property_read_bool(dev->of_node, "qcom,reset-on-error");
	dev_info(dev, "data-error recovery: %s\n",
		 h->reset_on_error ? "RST_N (legacy)" : "soft (clear STATUS + disarm DPSM)");
	mmc->max_segs = 32;
	mmc->max_seg_size = 65535;
	mmc->max_req_size = 512 * 4096;
	mmc->max_blk_size = 4096;
	mmc->max_blk_count = clamp(msm7x30_sdcc_max_blk, 1, 4096);

	/*
	 * DT prop `qcom,broken-sg`: cap mmc->max_segs at 1, forcing the
	 * MMC core to issue single-buffer requests (no multi-segment
	 * scatter-gather). Per Gemini's hint for the BCM4329-on-msm7x30
	 * verifymemory corruption: the qcom_adm DMA descriptor chaining
	 * path (slave_sg) may be where bytes drop; restricting to one
	 * sg entry forces a single descriptor, dodging chain bugs.
	 * Standardized name to be `broken-sg` (no qcom, prefix) too, so
	 * we accept either form.
	 */
	if (of_property_read_bool(dev->of_node, "qcom,broken-sg") ||
	    of_property_read_bool(dev->of_node, "broken-sg")) {
		dev_info(dev, "broken-sg: capping mmc->max_segs to 1 (single-buffer requests only)\n");
		mmc->max_segs = 1;
	}

	/* Mask all IRQs, clear pending. */
	mci_write(h, 0, MMCIMASK0);
	mci_write(h, 0, MMCIMASK1);
	mci_write(h, MCI_CLEAR_STATIC, MMCICLEAR);

	/*
	 * Probe-time hardware quiesce. STATUS at probe consistently shows
	 * 0x00602c00 (CMDACTIVE|RXACTIVE|DATABLOCKEND|RXDATAAVLBL|SDIOINTR)
	 * even though we haven't issued any command yet -- suggesting HBOOT
	 * left the controller in some mid-transfer state. Two non-destructive
	 * remedies:
	 *   1) Write DATACTRL=0 to disarm any DPSM HBOOT may have left armed.
	 *      Real-time state bits RXACTIVE/CMDACTIVE/RXDATAAVLBL are driven
	 *      from DPSM/CPSM state, so they only clear once the state
	 *      machines return to IDLE.
	 *   2) Pop up to 32 FIFO words to drain any HBOOT residue (counter
	 *      tied to RXDATAAVLBL clears when the FIFO empties).
	 * Logged so we can correlate STATUS before/after.
	 */
	{
		u32 status_before = mci_read(h, MMCISTATUS);
		u32 fifocnt_before = mci_read(h, SDC7X30_FIFOCNT);
		unsigned int popped = 0, nonzero = 0;
		int i;

		mci_write(h, 0, MMCIDATACTRL);

		for (i = 0; i < 32; i++) {
			u32 cur = mci_read(h, MMCISTATUS);

			if (!(cur & MCI_RXDATAAVLBL))
				break;
			if (mci_read(h, MMCIFIFO))
				nonzero++;
			popped++;
		}

		dev_info(dev,
			 "probe quiesce: STATUS 0x%08x -> 0x%08x  FIFOCNT %u -> %u  popped=%u (nonzero=%u)\n",
			 status_before, mci_read(h, MMCISTATUS),
			 fifocnt_before, mci_read(h, SDC7X30_FIFOCNT),
			 popped, nonzero);
		mci_write(h, MCI_CLEAR_STATIC, MMCICLEAR);
	}

	ret = devm_request_irq(dev, h->irq, msm7x30_sdcc_irq, 0,
			       dev_name(dev), h);
	if (ret) {
		dev_err(dev, "request_irq(cmd_irq) failed: %d\n", ret);
		goto err_free_host;
	}
	if (h->pio_irq) {
		ret = devm_request_irq(dev, h->pio_irq, msm7x30_sdcc_pio_irq,
				       0, dev_name(dev), h);
		if (ret) {
			dev_err(dev, "request_irq(pio_irq) failed: %d\n", ret);
			goto err_free_host;
		}
	}

	platform_set_drvdata(pdev, h);

	ret = mmc_add_host(mmc);
	if (ret) {
		dev_err(dev, "mmc_add_host failed: %d\n", ret);
		goto err_release_dma;
	}

	/*
	 * Per-host power-cycle knob. `echo 1 > host_recycle` calls
	 * mmc_remove_host + mmc_add_host on JUST this host -- so on
	 * sdcc3 (BCM4329 WiFi) the bound SDIO driver (brcmfmac) gets
	 * cleanly removed, mmc_power_off invokes pwrseq's power_off
	 * (drives TLMM 36 LOW = WL_REG_ON deasserted = chip OFF), 200 ms
	 * later we re-add the host, mmc_power_up calls pwrseq again
	 * (TLMM 36 HIGH, chip cold-boots), and brcmfmac re-probes on
	 * the fresh chip. sdcc2 (eMMC) is untouched. Useful for
	 * iterating brcmfmac bring-up without re-enumerating eMMC.
	 */
	ret = device_create_file(dev, &dev_attr_host_recycle);
	if (ret)
		dev_warn(dev, "host_recycle sysfs: %d\n", ret);

	dev_info(dev, "msm7x30-sdcc registered, mclk=%u Hz, irq=%d pio_irq=%d (%s)\n",
		 h->mclk_rate, h->irq, h->pio_irq,
		 h->dma_chan ? "DMA+PIO" : "PIO");
	return 0;

err_release_dma:
	if (h->dma_chan)
		dma_release_channel(h->dma_chan);

err_free_host:
	mmc_free_host(mmc);
	return ret;
}

static void msm7x30_sdcc_remove(struct platform_device *pdev)
{
	struct msm7x30_sdcc *h = platform_get_drvdata(pdev);

	device_remove_file(&pdev->dev, &dev_attr_host_recycle);
	mmc_remove_host(h->mmc);
	mci_write(h, 0, MMCIMASK0);
	if (h->dma_chan) {
		dmaengine_terminate_sync(h->dma_chan);
		if (h->write_pad_fifo_bytes && h->short_write_bounce_dma)
			dma_unmap_single(h->dma_chan->device->dev,
					 h->short_write_bounce_dma,
					 sizeof(h->short_write_bounce),
					 DMA_TO_DEVICE);
		dma_release_channel(h->dma_chan);
	}
	mmc_free_host(h->mmc);
}

static const struct of_device_id msm7x30_sdcc_of_match[] = {
	{ .compatible = "qcom,msm7x30-sdcc" },
	{ }
};
MODULE_DEVICE_TABLE(of, msm7x30_sdcc_of_match);

static struct platform_driver msm7x30_sdcc_driver = {
	.probe	= msm7x30_sdcc_probe,
	.remove	= msm7x30_sdcc_remove,
	.driver	= {
		.name		= DRIVER_NAME,
		.of_match_table	= msm7x30_sdcc_of_match,
	},
};
module_platform_driver(msm7x30_sdcc_driver);

MODULE_AUTHOR("San Mehat <san@android.com>");
MODULE_AUTHOR("Timothy Meade <zt.tmzt@gmail.com>");
MODULE_DESCRIPTION("Qualcomm MSM7x30 SDC host driver (PIO+DMA)");
MODULE_LICENSE("GPL");
/*
 * qcom_adm supplies the "rxtx" slave channel we eager-acquire at
 * probe. Pre-load it so probe doesn't bounce through deferred-probe
 * waiting for the dmaengine framework.
 */
MODULE_SOFTDEP("pre: qcom_adm");
