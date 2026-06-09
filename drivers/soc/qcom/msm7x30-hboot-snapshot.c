// SPDX-License-Identifier: GPL-2.0-only
/*
 * MSM7x30 HBOOT register snapshot
 *
 * Reads the ADM (DMOV) register space and prints the four SDC-owned CRCIs
 * (1=SDC1, 2=SDC3, 4=SDC2, 5=SDC4) and channels 18..21 -- the state that
 * HBOOT (and whatever the modem did during its own boot) left for us.
 *
 * Originally registered as early_initcall, but on this silicon even the
 * narrowed reads at that boot stage SoC-reset us (presumably the modem
 * is mid-init and touches the same registers). Switched in sdccv4-45 to
 * a debugfs trigger: cat /sys/kernel/debug/msm7x30-hboot/snapshot dumps
 * the registers to dmesg AND to the seq_file output. Run before loading
 * qcom_adm / msm7x30_sdcc to capture the modem-handoff state.
 *
 * Not strictly the "HBOOT" snapshot anymore (rcS has done some setup by
 * the time userspace can cat the file), but still pre-driver and the
 * read window is by then safe.
 *
 * Builtin only; no module-load equivalent.
 */

#include <linux/debugfs.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/printk.h>
#include <linux/seq_file.h>

#define ADM_PHYS_BASE	0xac400000
#define ADM_REG_SIZE	0x1000

/* MSM7x30 layout: ee_size=0x400, AARM EE = 2, so EE base = 0x800. */
#define EE_OFFS		(2 * 0x400)

#define CH_CMD_PTR(c)		(EE_OFFS + 0x000 + (c) * 4)
#define CH_RSLT(c)		(EE_OFFS + 0x040 + (c) * 4)
#define CH_FLUSH0(c)		(EE_OFFS + 0x080 + (c) * 4)
#define CH_STATUS(c)		(EE_OFFS + 0x200 + (c) * 4)
#define CH_RSLT_CONF(c)		(EE_OFFS + 0x300 + (c) * 4)
#define CRCI_CTL(c)		(EE_OFFS + 0x400 + (c) * 4)
#define SD_IRQ_STATUS		(EE_OFFS + 0x380)

static const u8 sdc_crcis[] = { 1, 2, 4, 5 };

static int hboot_snapshot_show(struct seq_file *s, void *v)
{
	void __iomem *r;
	u32 sd_irq;
	int i;

	r = ioremap(ADM_PHYS_BASE, ADM_REG_SIZE);
	if (!r) {
		seq_puts(s, "ioremap failed\n");
		return 0;
	}

	sd_irq = readl_relaxed(r + SD_IRQ_STATUS);
	seq_printf(s,
		   "msm7x30-hboot: ADM @ 0x%08x (AARM EE bank @ +0x%x)\n",
		   ADM_PHYS_BASE, EE_OFFS);
	seq_printf(s, "  SD_IRQ_STATUS = 0x%08x\n", sd_irq);
	pr_info("msm7x30-hboot: SD_IRQ_STATUS = 0x%08x\n", sd_irq);

	for (i = 0; i < ARRAY_SIZE(sdc_crcis); i++) {
		u8 crci = sdc_crcis[i];
		u32 v = readl_relaxed(r + CRCI_CTL(crci));

		seq_printf(s,
			   "  CRCI_CTL[%2u] = 0x%08x  BLK_SZ=%u%s%s\n",
			   crci, v, v & 0xf,
			   (v & BIT(17)) ? " RST" : "",
			   (v & BIT(18)) ? " MUX_SEL" : "");
		pr_info("msm7x30-hboot:   CRCI_CTL[%2u] = 0x%08x  BLK_SZ=%u%s%s\n",
			crci, v, v & 0xf,
			(v & BIT(17)) ? " RST" : "",
			(v & BIT(18)) ? " MUX_SEL" : "");
	}

	/*
	 * CH_STATUS / CH_RSLT / CH_CMD_PTR reads SoC-reset us (sdccv4-45
	 * test). CH_RSLT reads in particular may latch / clear pending
	 * completion state; CMD_PTR reads are similarly risky. Skip the
	 * channel-state block entirely; CRCI_CTL above is the data we
	 * actually want for the multi-row BOX wedge investigation.
	 */
	seq_puts(s, "  (CH_* reads disabled -- SoC-reset prone)\n");

	iounmap(r);
	return 0;
}

DEFINE_SHOW_ATTRIBUTE(hboot_snapshot);

static struct dentry *hboot_snapshot_dir;

static int __init msm7x30_hboot_snapshot_init(void)
{
	hboot_snapshot_dir = debugfs_create_dir("msm7x30-hboot", NULL);
	debugfs_create_file("snapshot", 0444, hboot_snapshot_dir, NULL,
			    &hboot_snapshot_fops);
	pr_info("msm7x30-hboot: snapshot available via /sys/kernel/debug/msm7x30-hboot/snapshot\n");
	return 0;
}
late_initcall(msm7x30_hboot_snapshot_init);
