// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2013-2015, The Linux Foundation. All rights reserved.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/soc/qcom/pcom.h>
#include <linux/device.h>
#include <linux/dmaengine.h>
#include <linux/dma-mapping.h>
#include <linux/dma/qcom_adm.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/of_dma.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>

#include "../dmaengine.h"
#include "../virt-dma.h"

/*
 * ADM registers - calculated from channel number and security domain.
 *
 * Per-Security-Domain (SD/EE) regions are stacked at variant->ee_size apart.
 * Newer IPQ8064-era silicon has ee_size=0x800; older MSM7x30-era DMOV ("ADM"
 * before it was renamed) has ee_size=0x400. The remaining offsets are stable
 * across variants.
 */
#define ADM_CHAN_MULTI			0x4
#define ADM_CI_MULTI			0x4
#define ADM_CRCI_MULTI			0x4
#define ADM_CHAN_OFFS(chan)		(ADM_CHAN_MULTI * (chan))
#define ADM_CI_OFFS(ci)			(ADM_CHAN_OFF(ci))
#define ADM_CH_CONF(chan)		(0x240 + ADM_CHAN_OFFS(chan))
#define ADM_CI_CONF(ci)			(0x390 + (ci) * ADM_CI_MULTI)
#define ADM_GP_CTL			0x3d8

/* Inline helpers replace the old EE-using macros — defined further down
 * (after struct adm_device + struct adm_variant) so they can see the
 * variant's ee_size. */

/* channel status */
#define ADM_CH_STATUS_VALID		BIT(1)

/* channel result */
#define ADM_CH_RSLT_VALID		BIT(31)
#define ADM_CH_RSLT_ERR			BIT(3)
#define ADM_CH_RSLT_FLUSH		BIT(2)
#define ADM_CH_RSLT_TPD			BIT(1)

/* channel conf */
#define ADM_CH_CONF_SHADOW_EN		BIT(12)
#define ADM_CH_CONF_MPU_DISABLE		BIT(11)
#define ADM_CH_CONF_PERM_MPU_CONF	BIT(9)
#define ADM_CH_CONF_FORCE_RSLT_EN	BIT(7)
#define ADM_CH_CONF_SEC_DOMAIN(ee)	((((ee) & 0x3) << 4) | (((ee) & 0x4) << 11))

/* channel result conf */
#define ADM_CH_RSLT_CONF_FLUSH_EN	BIT(1)
#define ADM_CH_RSLT_CONF_IRQ_EN		BIT(0)

/* CRCI CTL */
#define ADM_CRCI_CTL_MUX_SEL		BIT(18)
#define ADM_CRCI_CTL_RST		BIT(17)

/* CI configuration */
#define ADM_CI_RANGE_END(x)		((x) << 24)
#define ADM_CI_RANGE_START(x)		((x) << 16)
#define ADM_CI_BURST_4_WORDS		BIT(2)
#define ADM_CI_BURST_8_WORDS		BIT(3)

/* GP CTL */
#define ADM_GP_CTL_LP_EN		BIT(12)
#define ADM_GP_CTL_LP_CNT(x)		((x) << 8)

/* Command pointer list entry */
#define ADM_CPLE_LP			BIT(31)
#define ADM_CPLE_CMD_PTR_LIST		BIT(29)

/* Command list entry */
#define ADM_CMD_LC			BIT(31)
#define ADM_CMD_DST_CRCI(n)		(((n) & 0xf) << 7)
#define ADM_CMD_SRC_CRCI(n)		(((n) & 0xf) << 3)

#define ADM_CMD_TYPE_SINGLE		0x0
#define ADM_CMD_TYPE_BOX		0x3

#define ADM_CRCI_MUX_SEL		BIT(4)
#define ADM_DESC_ALIGN			8
#define ADM_MAX_XFER			(SZ_64K - 1)
#define ADM_MAX_ROWS			(SZ_64K - 1)
/*
 * MSM7x30 silicon has channels 0..21 (at least), and the SDCs use
 * channels 18-21 with CRCIs that may be hard-wired to those specific
 * channels in silicon. Upstream's 16-channel cap forced us to use
 * artificial channel numbers 8-11 in DT for SDC1-4, which appeared
 * to work for single-row CRCI transfers (e.g. one block 64-byte CMD53)
 * but multi-row transfers (4KB+ multi-block CMD53) silently wedged --
 * suggesting CRCI 2 silicon route only reaches channel 20.
 * Bump to 24 so DT can use channels 18-21 (downstream HTC msm7x30
 * dma.h: DMOV_SDC1_CHAN=18 / SDC2=19 / SDC3=20 / SDC4=21).
 */
#define ADM_MAX_CHANNELS		24

/*
 * Diagnostic: dump every box / single descriptor right before submitting
 * to the hardware. Off by default. Set qcom_adm.dump_descriptors=1 on the
 * modprobe command line (or echo into /sys/module/qcom_adm/parameters/
 * dump_descriptors) to see what the ADM is actually being asked to do.
 */
static int qcom_adm_dump_descriptors;
module_param_named(dump_descriptors, qcom_adm_dump_descriptors, int, 0644);
MODULE_PARM_DESC(dump_descriptors,
		 "Dump box/single descriptors right before CMD_PTR write (default 0)");

/*
 * Diagnostic: write CRCI_CTL[crci] = BLK_SZ(0) once for each CRCI we
 * actually use, decoupled from the per-xfer crci_blk_writes path which
 * would write the burst-derived BLK_SZ. Theory for MSM7x30 / SDC3
 * multi-row BOX wedge: the modem may have left CRCI_CTL[2] at some
 * non-zero block-size; downstream's adm0_crci_conf[2] is BLK_SZ=0, and
 * the SDC's per-FIFO-fill CRCI pulse cadence matches that. Setting
 * BLK_SZ=0 once should make the ADM's accumulator match the SDC's
 * pulse without writing CRCI_CTL on every transfer (which historically
 * faulted the SoC -- but that was for CRCI 13, mapping confusion).
 * Default 0; set qcom_adm.init_crci_blk_zero=1 to enable.
 */
static int qcom_adm_init_crci_blk_zero;
module_param_named(init_crci_blk_zero, qcom_adm_init_crci_blk_zero,
		   int, 0644);
MODULE_PARM_DESC(init_crci_blk_zero,
		 "Write CRCI_CTL[crci]=BLK_SZ(0) once at first xfer per CRCI (default 0)");

/*
 * Wedge watchdog: if a transfer doesn't complete (RSLT_VALID IRQ) within
 * this many ms, dump the channel's hardware state and CMD pointer. 0
 * disables. Useful for the MSM7x30 multi-row BOX WRITE wedge -- the
 * channel sits with FIFOCNT=32 and never IRQs.
 */
static int qcom_adm_wedge_timeout_ms;
module_param_named(wedge_timeout_ms, qcom_adm_wedge_timeout_ms, int, 0644);
MODULE_PARM_DESC(wedge_timeout_ms,
		 "Dump ADM channel state if a transfer doesn't IRQ within N ms (0=off)");

static int qcom_adm_wedge_poll_ms = 50;
module_param_named(wedge_poll_ms, qcom_adm_wedge_poll_ms, int, 0644);
MODULE_PARM_DESC(wedge_poll_ms,
		 "Wedge watchdog: poll cadence in ms once armed (default 50)");

static int qcom_adm_wedge_poll_count = 60;
module_param_named(wedge_poll_count, qcom_adm_wedge_poll_count, int, 0644);
MODULE_PARM_DESC(wedge_poll_count,
		 "Wedge watchdog: number of polls before triggering PCOM reset (default 60 -> ~3 s at 50 ms cadence)");

/*
 * Read every CRCI_CTL once and log the value. Available as a runtime knob
 * (writable via sysfs) so we can flip it on after boot when modem is settled.
 * Was unconditional at probe in sdccv4-32 -- ok as a module (probed at
 * t=96 s) but caused a SoC reset when probed early as builtin (sdccv4-36).
 */
static int qcom_adm_dump_crci_at_probe;
module_param_named(dump_crci_at_probe, qcom_adm_dump_crci_at_probe, int, 0644);
MODULE_PARM_DESC(dump_crci_at_probe,
		 "Dump CRCI_CTL[0..15] at qcom_adm probe (default 0; risk SoC reset if probe runs before modem is up)");

#define ADM_WEDGE_RESET_REASON_BOOTLOADER	0x77665500

/*
 * Wedge debug: when we want to see the SDC controller's own registers
 * alongside the ADM channel state, this table maps DMOV channel ids to
 * SDC reg-block physical bases (per MSM7x30 layout). The wedge sampler
 * does a one-shot ioremap and reads MMCISTATUS / MMCIDATALENGTH /
 * SDC7X30_FIFOCNT so we can tell whether the engine has been silently
 * scribbling over MMCIDATALENGTH (etc) -- the "fell back to linear BOX"
 * theory.
 *
 * MMCISTATUS = 0x34, MMCIDATALENGTH = 0x28, SDC7X30_FIFOCNT = 0x44.
 */
static const struct {
	u32 chan;
	u32 phys;
	const char *name;
} adm_wedge_sdc_lut[] = {
	{ 18, 0xa0400000, "sdc1" },
	{ 19, 0xa0500000, "sdc2/eMMC" },
	{ 20, 0xa3000000, "sdc3/wifi" },
	{ 21, 0xa3100000, "sdc4/microSD" },
};

struct adm_desc_hw_box {
	u32 cmd;
	u32 src_addr;
	u32 dst_addr;
	u32 row_len;
	u32 num_rows;
	u32 row_offset;
};

struct adm_desc_hw_single {
	u32 cmd;
	u32 src_addr;
	u32 dst_addr;
	u32 len;
};

struct adm_async_desc {
	struct virt_dma_desc vd;
	struct adm_device *adev;

	size_t length;
	enum dma_transfer_direction dir;
	dma_addr_t dma_addr;
	size_t dma_len;

	void *cpl;
	dma_addr_t cp_addr;
	u32 crci;
	u32 mux;
	u32 blk_size;

	/* Optional synchronous callback; see qcom_adm_desc_set_pre_exec(). */
	void (*pre_exec)(void *data);
	void *pre_exec_data;
};

struct adm_chan {
	struct virt_dma_chan vc;
	struct adm_device *adev;

	/* parsed from DT */
	u32 id;			/* channel id */

	struct adm_async_desc *curr_txd;
	struct dma_slave_config slave;
	u32 crci;
	u32 mux;
	struct list_head node;

	int error;
	int initialized;

	/*
	 * Wedge watchdog: armed in adm_start_dma when the transfer is
	 * kicked; cancelled in adm_dma_irq on RSLT_VALID. If it fires,
	 * we poll the channel state every wedge_poll_ms for up to
	 * wedge_poll_count iterations, then trigger a PCOM-backed
	 * fastboot reset. wedge_armed is set true on kick, false on
	 * IRQ; the poll loop bails early if cleared.
	 */
	struct delayed_work wedge_dump;
	atomic_t wedge_armed;
};

static inline struct adm_chan *to_adm_chan(struct dma_chan *common)
{
	return container_of(common, struct adm_chan, vc.chan);
}

/*
 * Per-SoC ADM/DMOV variant data:
 *  - ee_size: stride between per-Execution-Environment (security-domain)
 *    register banks. IPQ8064/MSM8x60 use 0x800; MSM7x30 and older DMOV use
 *    0x400.
 *  - has_clocks: IPQ8064 has core+iface clocks via the clk framework; on
 *    MSM7x30 the ADM/DMOV runs from a clock managed by the modem (PCOM)
 *    and there is no mainline clk for it yet, so probe must tolerate
 *    missing clocks.
 *  - has_resets: similarly, IPQ8064 has dedicated reset_controllers; on
 *    MSM7x30 they're not exposed in mainline.
 */
struct adm_variant {
	u32 ee_size;
	bool has_clocks;
	bool has_resets;
	/*
	 * Whether probe should do a blanket CRCI/CI/GP-CTL initialisation.
	 * On IPQ8064/MSM8x60 the AARM owns the whole ADM and is free to
	 * reset all 16 CRCIs and reprogram client interfaces. On MSM7x30
	 * the baseband modem owns the SoC's CRCIs for USB / NAND / camera /
	 * audio / etc. and is actively using them at the time we probe --
	 * blanket-resetting them faults / reboots the SoC. We let the
	 * later per-transfer configuration handle our channels only.
	 */
	bool global_init;
	/*
	 * Per-transfer register writes in adm_start_dma(). On IPQ8064 the
	 * driver programs ADM_CH_CONF (MPU/security domain) and ADM_CRCI_CTL
	 * (CRCI block size + mux) every time a transfer is kicked off; on
	 * MSM7x30 downstream's msm_dmov_enqueue_cmd_ext writes ONLY the
	 * CMD_PTR register per-transfer. CH_CONF carries MPU bits the older
	 * silicon doesn't implement, and CRCI block-size programming is done
	 * implicitly via the descriptor command word, so writing those
	 * registers on MSM7x30 destabilises the SoC.
	 */
	bool chan_conf_writes;	/* write ADM_CH_CONF on first txfer */
	bool crci_blk_writes;	/* write ADM_CRCI_CTL each xfer */
	/*
	 * MSM7x30 / "DMOV" expects CMD_PTR_LIST (bit 29) set in the channel
	 * CMD_PTR register to indicate the value is a pointer to a list of
	 * descriptor pointers. IPQ8064 ADM uses the same encoding but the
	 * mainline qcom_adm driver lays out its descriptors so the bit is
	 * already part of the cpl entries -- not the channel register. On
	 * MSM7x30 the bit goes in the CMD_PTR register itself.
	 */
	bool cmd_ptr_list_flag;
};

struct adm_device {
	const struct adm_variant *variant;
	void __iomem *regs;
	struct device *dev;
	struct dma_device common;
	struct device_dma_parameters dma_parms;
	struct adm_chan *channels;

	u32 ee;

	/*
	 * Bitmap of CRCIs we've already pre-initialised with BLK_SZ=0
	 * via the init_crci_blk_zero module param (16 CRCIs max).
	 */
	u16 crci_blk_zero_done;

	struct clk *core_clk;
	struct clk *iface_clk;

	struct reset_control *clk_reset;
	struct reset_control *c0_reset;
	struct reset_control *c1_reset;
	struct reset_control *c2_reset;
	int irq;
};

static inline u32 adm_ee_offs(struct adm_device *adev, u32 ee)
{
	return adev->variant->ee_size * ee;
}
static inline u32 adm_chan_ee_offs(struct adm_device *adev, u32 chan, u32 ee)
{
	return ADM_CHAN_OFFS(chan) + adm_ee_offs(adev, ee);
}
static inline u32 adm_ch_cmd_ptr(struct adm_device *adev, u32 chan, u32 ee)
{
	return adm_chan_ee_offs(adev, chan, ee);
}
static inline u32 adm_ch_rslt(struct adm_device *adev, u32 chan, u32 ee)
{
	return 0x40 + adm_chan_ee_offs(adev, chan, ee);
}
static inline u32 adm_ch_flush_state0(struct adm_device *adev, u32 chan, u32 ee)
{
	return 0x80 + adm_chan_ee_offs(adev, chan, ee);
}
static inline u32 adm_ch_status_sd(struct adm_device *adev, u32 chan, u32 ee)
{
	return 0x200 + adm_chan_ee_offs(adev, chan, ee);
}
static inline u32 adm_ch_rslt_conf(struct adm_device *adev, u32 chan, u32 ee)
{
	return 0x300 + adm_chan_ee_offs(adev, chan, ee);
}
static inline u32 adm_sec_domain_irq_status(struct adm_device *adev, u32 ee)
{
	return 0x380 + adm_ee_offs(adev, ee);
}
static inline u32 adm_crci_ctl(struct adm_device *adev, u32 crci, u32 ee)
{
	return 0x400 + (crci) * ADM_CRCI_MULTI + adm_ee_offs(adev, ee);
}

/**
 * adm_free_chan - Frees dma resources associated with the specific channel
 *
 * @chan: dma channel
 *
 * Free all allocated descriptors associated with this channel
 */
static void adm_free_chan(struct dma_chan *chan)
{
	/* free all queued descriptors */
	vchan_free_chan_resources(to_virt_chan(chan));
}

/**
 * adm_get_blksize - Get block size from burst value
 *
 * @burst: Burst size of transaction
 */
static int adm_get_blksize(unsigned int burst)
{
	int ret;

	switch (burst) {
	case 16:
	case 32:
	case 64:
	case 128:
		ret = ffs(burst >> 4) - 1;
		break;
	case 192:
		ret = 4;
		break;
	case 256:
		ret = 5;
		break;
	default:
		ret = -EINVAL;
		break;
	}

	return ret;
}

/**
 * adm_process_fc_descriptors - Process descriptors for flow controlled xfers
 *
 * @achan: ADM channel
 * @desc: Descriptor memory pointer
 * @sg: Scatterlist entry
 * @crci: CRCI value
 * @burst: Burst size of transaction
 * @direction: DMA transfer direction
 */
static void *adm_process_fc_descriptors(struct adm_chan *achan, void *desc,
					struct scatterlist *sg, u32 crci,
					u32 burst,
					enum dma_transfer_direction direction)
{
	struct adm_desc_hw_box *box_desc = NULL;
	struct adm_desc_hw_single *single_desc;
	u32 remainder = sg_dma_len(sg);
	u32 rows, row_offset, crci_cmd;
	u32 mem_addr = sg_dma_address(sg);
	u32 *incr_addr = &mem_addr;
	u32 *src, *dst;

	if (direction == DMA_DEV_TO_MEM) {
		crci_cmd = ADM_CMD_SRC_CRCI(crci);
		row_offset = burst;
		src = &achan->slave.src_addr;
		dst = &mem_addr;
	} else {
		crci_cmd = ADM_CMD_DST_CRCI(crci);
		row_offset = burst << 16;
		src = &mem_addr;
		dst = &achan->slave.dst_addr;
	}

	while (remainder >= burst) {
		box_desc = desc;
		box_desc->cmd = ADM_CMD_TYPE_BOX | crci_cmd;
		box_desc->row_offset = row_offset;
		box_desc->src_addr = *src;
		box_desc->dst_addr = *dst;

		rows = remainder / burst;
		rows = min_t(u32, rows, ADM_MAX_ROWS);
		box_desc->num_rows = rows << 16 | rows;
		box_desc->row_len = burst << 16 | burst;

		*incr_addr += burst * rows;
		remainder -= burst * rows;
		desc += sizeof(*box_desc);
	}

	/* if leftover bytes, do one single descriptor */
	if (remainder) {
		single_desc = desc;
		single_desc->cmd = ADM_CMD_TYPE_SINGLE | crci_cmd;
		single_desc->len = remainder;
		single_desc->src_addr = *src;
		single_desc->dst_addr = *dst;
		desc += sizeof(*single_desc);

		if (sg_is_last(sg))
			single_desc->cmd |= ADM_CMD_LC;
	} else {
		if (box_desc && sg_is_last(sg))
			box_desc->cmd |= ADM_CMD_LC;
	}

	return desc;
}

/**
 * adm_process_non_fc_descriptors - Process descriptors for non-fc xfers
 *
 * @achan: ADM channel
 * @desc: Descriptor memory pointer
 * @sg: Scatterlist entry
 * @direction: DMA transfer direction
 */
static void *adm_process_non_fc_descriptors(struct adm_chan *achan, void *desc,
					    struct scatterlist *sg,
					    enum dma_transfer_direction direction)
{
	struct adm_desc_hw_single *single_desc;
	u32 remainder = sg_dma_len(sg);
	u32 mem_addr = sg_dma_address(sg);
	u32 *incr_addr = &mem_addr;
	u32 *src, *dst;

	if (direction == DMA_DEV_TO_MEM) {
		src = &achan->slave.src_addr;
		dst = &mem_addr;
	} else {
		src = &mem_addr;
		dst = &achan->slave.dst_addr;
	}

	do {
		single_desc = desc;
		single_desc->cmd = ADM_CMD_TYPE_SINGLE;
		single_desc->src_addr = *src;
		single_desc->dst_addr = *dst;
		single_desc->len = (remainder > ADM_MAX_XFER) ?
				ADM_MAX_XFER : remainder;

		remainder -= single_desc->len;
		*incr_addr += single_desc->len;
		desc += sizeof(*single_desc);
	} while (remainder);

	/* set last command if this is the end of the whole transaction */
	if (sg_is_last(sg))
		single_desc->cmd |= ADM_CMD_LC;

	return desc;
}

/**
 * adm_prep_slave_sg - Prep slave sg transaction
 *
 * @chan: dma channel
 * @sgl: scatter gather list
 * @sg_len: length of sg
 * @direction: DMA transfer direction
 * @flags: DMA flags
 * @context: transfer context (unused)
 */
static struct dma_async_tx_descriptor *adm_prep_slave_sg(struct dma_chan *chan,
							 struct scatterlist *sgl,
							 unsigned int sg_len,
							 enum dma_transfer_direction direction,
							 unsigned long flags,
							 void *context)
{
	struct adm_chan *achan = to_adm_chan(chan);
	struct adm_device *adev = achan->adev;
	struct adm_async_desc *async_desc;
	struct scatterlist *sg;
	dma_addr_t cple_addr;
	u32 i, burst;
	u32 single_count = 0, box_count = 0, crci = 0;
	void *desc;
	u32 *cple;
	int blk_size = 0;

	if (!is_slave_direction(direction)) {
		dev_err(adev->dev, "invalid dma direction\n");
		return NULL;
	}

	/*
	 * get burst value from slave configuration
	 */
	burst = (direction == DMA_MEM_TO_DEV) ?
		achan->slave.dst_maxburst :
		achan->slave.src_maxburst;

	/* if using flow control, validate burst and crci values */
	if (achan->slave.device_fc) {
		blk_size = adm_get_blksize(burst);
		if (blk_size < 0) {
			dev_err(adev->dev, "invalid burst value: %d\n",
				burst);
			return NULL;
		}

		crci = achan->crci & 0xf;
		if (!crci || achan->crci > 0x1f) {
			dev_err(adev->dev, "invalid crci value\n");
			return NULL;
		}
	}

	/* iterate through sgs and compute allocation size of structures */
	for_each_sg(sgl, sg, sg_len, i) {
		if (achan->slave.device_fc) {
			box_count += DIV_ROUND_UP(sg_dma_len(sg) / burst,
						  ADM_MAX_ROWS);
			if (sg_dma_len(sg) % burst)
				single_count++;
		} else {
			single_count += DIV_ROUND_UP(sg_dma_len(sg),
						     ADM_MAX_XFER);
		}
	}

	async_desc = kzalloc(sizeof(*async_desc), GFP_NOWAIT);
	if (!async_desc) {
		dev_err(adev->dev, "not enough memory for async_desc struct\n");
		return NULL;
	}

	async_desc->mux = achan->mux ? ADM_CRCI_CTL_MUX_SEL : 0;
	async_desc->crci = crci;
	async_desc->blk_size = blk_size;
	async_desc->dma_len = single_count * sizeof(struct adm_desc_hw_single) +
				box_count * sizeof(struct adm_desc_hw_box) +
				sizeof(*cple) + 2 * ADM_DESC_ALIGN;

	async_desc->cpl = kzalloc(async_desc->dma_len, GFP_NOWAIT);
	if (!async_desc->cpl) {
		dev_err(adev->dev, "not enough memory for cpl struct\n");
		goto free;
	}

	async_desc->adev = adev;

	/* both command list entry and descriptors must be 8 byte aligned */
	cple = PTR_ALIGN(async_desc->cpl, ADM_DESC_ALIGN);
	desc = PTR_ALIGN(cple + 1, ADM_DESC_ALIGN);

	for_each_sg(sgl, sg, sg_len, i) {
		async_desc->length += sg_dma_len(sg);

		if (achan->slave.device_fc)
			desc = adm_process_fc_descriptors(achan, desc, sg, crci,
							  burst, direction);
		else
			desc = adm_process_non_fc_descriptors(achan, desc, sg,
							      direction);
	}

	async_desc->dma_addr = dma_map_single(adev->dev, async_desc->cpl,
					      async_desc->dma_len,
					      DMA_TO_DEVICE);
	if (dma_mapping_error(adev->dev, async_desc->dma_addr)) {
		dev_err(adev->dev, "dma mapping error for cpl\n");
		goto free;
	}

	cple_addr = async_desc->dma_addr + ((void *)cple - async_desc->cpl);

	/* init cmd list */
	dma_sync_single_for_cpu(adev->dev, cple_addr, sizeof(*cple),
				DMA_TO_DEVICE);
	*cple = ADM_CPLE_LP;
	*cple |= (async_desc->dma_addr + ADM_DESC_ALIGN) >> 3;
	dma_sync_single_for_device(adev->dev, cple_addr, sizeof(*cple),
				   DMA_TO_DEVICE);

	return vchan_tx_prep(&achan->vc, &async_desc->vd, flags);

free:
	kfree(async_desc);
	return NULL;
}

/*
 * qcom_adm_desc_set_pre_exec - attach a synchronous pre-execution
 * callback to a slave-sg descriptor.
 *
 * @fn fires from adm_start_dma right before the channel CMD_PTR write,
 * under achan->vc.lock with IRQs off; must not sleep. Lets a consumer
 * land a peripheral register atomically with the ADM hardware kick --
 * matches the downstream msm_dmov "exec_func" model that the MSM7x30
 * SDC + mmci pairing needs for the DPSM/DMA handshake.
 */
void qcom_adm_desc_set_pre_exec(struct dma_async_tx_descriptor *tx,
				void (*fn)(void *), void *data)
{
	struct virt_dma_desc *vd = container_of(tx, struct virt_dma_desc, tx);
	struct adm_async_desc *async_desc =
		container_of(vd, struct adm_async_desc, vd);

	async_desc->pre_exec = fn;
	async_desc->pre_exec_data = data;
}
EXPORT_SYMBOL_GPL(qcom_adm_desc_set_pre_exec);

/**
 * adm_terminate_all - terminate all transactions on a channel
 * @chan: dma channel
 *
 * Dequeues and frees all transactions, aborts current transaction
 * No callbacks are done
 *
 */
static int adm_terminate_all(struct dma_chan *chan)
{
	struct adm_chan *achan = to_adm_chan(chan);
	struct adm_device *adev = achan->adev;
	unsigned long flags;
	LIST_HEAD(head);

	spin_lock_irqsave(&achan->vc.lock, flags);
	vchan_get_all_descriptors(&achan->vc, &head);

	/* send flush command to terminate current transaction */
	writel_relaxed(0x0,
		       adev->regs + adm_ch_flush_state0(adev, achan->id, adev->ee));

	spin_unlock_irqrestore(&achan->vc.lock, flags);

	atomic_set(&achan->wedge_armed, 0);
	cancel_delayed_work_sync(&achan->wedge_dump);

	vchan_dma_desc_free_list(&achan->vc, &head);

	return 0;
}

static int adm_slave_config(struct dma_chan *chan, struct dma_slave_config *cfg)
{
	struct adm_chan *achan = to_adm_chan(chan);
	struct qcom_adm_peripheral_config *config = cfg->peripheral_config;
	unsigned long flag;

	spin_lock_irqsave(&achan->vc.lock, flag);
	memcpy(&achan->slave, cfg, sizeof(struct dma_slave_config));
	if (cfg->peripheral_size == sizeof(*config))
		achan->crci = config->crci;
	spin_unlock_irqrestore(&achan->vc.lock, flag);

	return 0;
}

static void adm_dump_descriptors(struct adm_device *adev,
				 struct adm_chan *achan,
				 struct adm_async_desc *async_desc)
{
	void *desc, *end;
	int idx = 0;

	desc = PTR_ALIGN(async_desc->cpl, ADM_DESC_ALIGN);
	desc = PTR_ALIGN(desc + sizeof(u32), ADM_DESC_ALIGN);
	end = (void *)async_desc->cpl + async_desc->dma_len;

	dev_info(adev->dev,
		 "ADM ch%u dir=%d len=%zu crci=%u mux=0x%x blk_size=%u cpl@%pad cmd_ptr=0x%08x\n",
		 achan->id, async_desc->dir, async_desc->length,
		 async_desc->crci, async_desc->mux, async_desc->blk_size,
		 &async_desc->dma_addr,
		 (u32)(ALIGN(async_desc->dma_addr, ADM_DESC_ALIGN) >> 3));

	while (desc < end) {
		u32 cmd = *(u32 *)desc;
		u32 type = cmd & 0x3;

		if (type == ADM_CMD_TYPE_BOX) {
			struct adm_desc_hw_box *b = desc;

			dev_info(adev->dev,
				 "  [%d] BOX cmd=0x%08x src=0x%08x dst=0x%08x row_len=0x%08x num_rows=0x%08x row_offset=0x%08x %s\n",
				 idx, b->cmd, b->src_addr, b->dst_addr,
				 b->row_len, b->num_rows, b->row_offset,
				 (b->cmd & ADM_CMD_LC) ? "LC" : "");
			desc += sizeof(*b);
		} else if (type == ADM_CMD_TYPE_SINGLE) {
			struct adm_desc_hw_single *s = desc;

			dev_info(adev->dev,
				 "  [%d] SINGLE cmd=0x%08x src=0x%08x dst=0x%08x len=%u %s\n",
				 idx, s->cmd, s->src_addr, s->dst_addr,
				 s->len,
				 (s->cmd & ADM_CMD_LC) ? "LC" : "");
			desc += sizeof(*s);
		} else {
			dev_info(adev->dev,
				 "  [%d] UNKNOWN type=%u cmd=0x%08x (stopping walk)\n",
				 idx, type, cmd);
			break;
		}

		if (cmd & ADM_CMD_LC)
			break;
		idx++;
	}
}

/*
 * The MSM7x30 ADM has 16 CRCI lines but most are routed to modem-owned
 * peripherals (CRCI 0,3,6..15 cover modem audio/baseband paths per
 * downstream's adm0_crci_conf table). Touching those at the wrong time
 * appears to perturb the modem. We only read the four CRCIs we actually
 * use: SDC1=1, SDC3=2, SDC2=4, SDC4=5.
 */
static const u8 adm_sdc_crcis[] = { 1, 2, 4, 5 };

static void adm_dump_crci_ctl(struct adm_device *adev, const char *tag)
{
	int i;

	dev_info(adev->dev,
		 "CRCI_CTL[SDC-allowlist] read (%s) ee=%u:\n", tag, adev->ee);
	for (i = 0; i < ARRAY_SIZE(adm_sdc_crcis); i++) {
		u8 crci = adm_sdc_crcis[i];
		u32 v = readl_relaxed(adev->regs +
				      adm_crci_ctl(adev, crci, adev->ee));

		dev_info(adev->dev,
			 "  CRCI_CTL[%2u] = 0x%08x (BLK_SZ=%u%s%s)\n",
			 crci, v, v & 0xf,
			 (v & ADM_CRCI_CTL_RST) ? " RST" : "",
			 (v & ADM_CRCI_CTL_MUX_SEL) ? " MUX_SEL" : "");
	}
}

static void adm_wedge_sample(struct adm_chan *achan, const char *tag)
{
	struct adm_device *adev = achan->adev;
	struct adm_async_desc *async_desc = achan->curr_txd;
	u32 status, rslt, flush, sd_irq;
	u32 crci_ctl = 0;
	u32 crci = 0;
	int i;

	status = readl_relaxed(adev->regs +
			       adm_ch_status_sd(adev, achan->id, adev->ee));
	rslt = readl_relaxed(adev->regs +
			     adm_ch_rslt(adev, achan->id, adev->ee));
	flush = readl_relaxed(adev->regs +
			      adm_ch_flush_state0(adev, achan->id, adev->ee));
	sd_irq = readl_relaxed(adev->regs +
			       adm_sec_domain_irq_status(adev, adev->ee));

	if (async_desc && async_desc->crci) {
		crci = async_desc->crci;
		crci_ctl = readl_relaxed(adev->regs +
					 adm_crci_ctl(adev, crci, adev->ee));
	}

	dev_warn(adev->dev,
		 "ADM WEDGE ch%u %s: CH_STATUS=0x%08x CH_RSLT=0x%08x FLUSH_STATE0=0x%08x SD_IRQ=0x%08x CRCI[%u]_CTL=0x%08x\n",
		 achan->id, tag, status, rslt, flush, sd_irq, crci, crci_ctl);

	/*
	 * Look up the SDC controller paired with this channel and dump
	 * its MMCISTATUS / MMCIDATALENGTH / FIFOCNT so we can correlate
	 * ADM state with what the SDC peripheral thinks is happening.
	 */
	for (i = 0; i < ARRAY_SIZE(adm_wedge_sdc_lut); i++) {
		void __iomem *sdc;
		u32 sdc_status, sdc_datalen, sdc_fifocnt;

		if (adm_wedge_sdc_lut[i].chan != achan->id)
			continue;

		sdc = ioremap(adm_wedge_sdc_lut[i].phys, 0x100);
		if (!sdc) {
			dev_warn(adev->dev,
				 "  %s: ioremap(0x%08x) failed\n",
				 adm_wedge_sdc_lut[i].name,
				 adm_wedge_sdc_lut[i].phys);
			break;
		}
		sdc_status = readl_relaxed(sdc + 0x34);
		sdc_datalen = readl_relaxed(sdc + 0x28);
		sdc_fifocnt = readl_relaxed(sdc + 0x44);
		iounmap(sdc);

		dev_warn(adev->dev,
			 "  %s: STATUS=0x%08x DATALEN=%u FIFOCNT=%u\n",
			 adm_wedge_sdc_lut[i].name,
			 sdc_status, sdc_datalen, sdc_fifocnt);
		break;
	}
}

static void adm_wedge_dump_work(struct work_struct *w)
{
	struct adm_chan *achan = container_of(to_delayed_work(w),
					      struct adm_chan, wedge_dump);
	struct adm_device *adev = achan->adev;
	unsigned int data1, data2;
	int i, ret;

	adm_wedge_sample(achan, "T0");

	for (i = 1; i <= qcom_adm_wedge_poll_count; i++) {
		if (!atomic_read(&achan->wedge_armed)) {
			dev_warn(adev->dev,
				 "ADM ch%u: completed during poll, no reset\n",
				 achan->id);
			return;
		}
		msleep(qcom_adm_wedge_poll_ms);
		if (i == qcom_adm_wedge_poll_count ||
		    (i & 0x7) == 0) {
			char tag[16];

			scnprintf(tag, sizeof(tag), "P%d", i);
			adm_wedge_sample(achan, tag);
		}
	}

	if (!atomic_read(&achan->wedge_armed)) {
		dev_warn(adev->dev,
			 "ADM ch%u: completed after final poll, no reset\n",
			 achan->id);
		return;
	}

	dev_err(adev->dev,
		"ADM ch%u: still wedged after %d polls (%d ms); triggering PCOM reset to fastboot\n",
		achan->id, qcom_adm_wedge_poll_count,
		qcom_adm_wedge_poll_count * qcom_adm_wedge_poll_ms);

	data1 = ADM_WEDGE_RESET_REASON_BOOTLOADER;
	data2 = 0;
	ret = qcom_pcom_call(PCOM_RESET_CHIP, &data1, &data2);
	if (ret)
		dev_err(adev->dev,
			"PCOM_RESET_CHIP failed: %d -- falling through\n",
			ret);

	mdelay(5000);
	for (;;)
		cpu_relax();
}

/**
 * adm_start_dma - start next transaction
 * @achan: ADM dma channel
 */
static void adm_start_dma(struct adm_chan *achan)
{
	struct virt_dma_desc *vd = vchan_next_desc(&achan->vc);
	struct adm_device *adev = achan->adev;
	struct adm_async_desc *async_desc;

	lockdep_assert_held(&achan->vc.lock);

	if (!vd)
		return;

	list_del(&vd->node);

	/* write next command list out to the CMD FIFO */
	async_desc = container_of(vd, struct adm_async_desc, vd);
	achan->curr_txd = async_desc;

	/* reset channel error */
	achan->error = 0;

	if (!achan->initialized) {
		/*
		 * ADM_CH_CONF carries MPU permission + security-domain bits
		 * that newer ADM silicon (IPQ8064/MSM8x60) requires programming
		 * per-channel. On MSM7x30 the DMOV doesn't implement those
		 * bits and downstream never writes this register at all --
		 * doing so destabilises the SoC.
		 */
		if (adev->variant->chan_conf_writes) {
			writel(ADM_CH_CONF_SHADOW_EN |
			       ADM_CH_CONF_PERM_MPU_CONF |
			       ADM_CH_CONF_MPU_DISABLE |
			       ADM_CH_CONF_SEC_DOMAIN(adev->ee),
			       adev->regs + ADM_CH_CONF(achan->id));
		}

		/*
		 * RSLT_CONF (IRQ enable + flush-on-result) is per-channel on
		 * both variants; downstream MSM7x30 sets it once per channel
		 * at probe time, qcom_adm does it lazily on first transfer.
		 */
		writel(ADM_CH_RSLT_CONF_IRQ_EN | ADM_CH_RSLT_CONF_FLUSH_EN,
		       adev->regs + adm_ch_rslt_conf(adev, achan->id, adev->ee));

		achan->initialized = 1;
	}

	/*
	 * Set the CRCI block size if this transaction requires CRCI. On
	 * MSM7x30 the CRCI block size is implicit in the descriptor command
	 * word (the modem owns CRCI_CTL on this SoC and re-writing it
	 * disrupts the modem's own clients).
	 */
	if (adev->variant->crci_blk_writes && async_desc->crci) {
		writel(async_desc->mux | async_desc->blk_size,
		       adev->regs + adm_crci_ctl(adev, async_desc->crci, adev->ee));
	}

	/*
	 * One-shot: write BLK_SZ(0) once per CRCI we use. Diagnostic for
	 * the MSM7x30 multi-row BOX wedge -- decoupled from per-xfer burst
	 * (descriptor row_len stays at burst, but the CRCI accumulator is
	 * reset to 16-byte-per-pulse expectation matching downstream's
	 * adm0_crci_conf[2] default).
	 */
	if (qcom_adm_init_crci_blk_zero && async_desc->crci &&
	    !(adev->crci_blk_zero_done & BIT(async_desc->crci))) {
		dev_info(adev->dev,
			 "CRCI[%u]: writing BLK_SZ(0) one-shot (init_crci_blk_zero)\n",
			 async_desc->crci);
		writel(async_desc->mux,
		       adev->regs + adm_crci_ctl(adev, async_desc->crci, adev->ee));
		adev->crci_blk_zero_done |= BIT(async_desc->crci);
	}

	/* make sure IRQ enable doesn't get reordered */
	wmb();

	if (qcom_adm_dump_descriptors)
		adm_dump_descriptors(adev, achan, async_desc);

	/* Optional vendor extension; see qcom_adm_desc_set_pre_exec(). */
	if (async_desc->pre_exec)
		async_desc->pre_exec(async_desc->pre_exec_data);

	/*
	 * Write next command list out to the channel CMD_PTR register.
	 * MSM7x30 (downstream "DMOV") requires the CMD_PTR_LIST flag set in
	 * the register so the engine treats the value as a pointer to a list
	 * of descriptor pointers; IPQ8064/MSM8x60 ADM encodes that bit
	 * inside the cpl entry itself instead.
	 */
	{
		u32 cmd_ptr = ALIGN(async_desc->dma_addr, ADM_DESC_ALIGN) >> 3;

		if (adev->variant->cmd_ptr_list_flag)
			cmd_ptr |= ADM_CPLE_CMD_PTR_LIST;

		writel(cmd_ptr,
		       adev->regs + adm_ch_cmd_ptr(adev, achan->id, adev->ee));
	}

	if (qcom_adm_wedge_timeout_ms > 0) {
		atomic_set(&achan->wedge_armed, 1);
		schedule_delayed_work(&achan->wedge_dump,
				      msecs_to_jiffies(qcom_adm_wedge_timeout_ms));
	}
}

/**
 * adm_dma_irq - irq handler for ADM controller
 * @irq: IRQ of interrupt
 * @data: callback data
 *
 * IRQ handler for the bam controller
 */
static irqreturn_t adm_dma_irq(int irq, void *data)
{
	struct adm_device *adev = data;
	u32 srcs, i;
	struct adm_async_desc *async_desc;
	unsigned long flags;

	srcs = readl_relaxed(adev->regs +
			adm_sec_domain_irq_status(adev, adev->ee));

	for (i = 0; i < ADM_MAX_CHANNELS; i++) {
		struct adm_chan *achan = &adev->channels[i];
		u32 status, result;

		if (srcs & BIT(i)) {
			status = readl_relaxed(adev->regs +
					       adm_ch_status_sd(adev, i, adev->ee));

			/* if no result present, skip */
			if (!(status & ADM_CH_STATUS_VALID))
				continue;

			result = readl_relaxed(adev->regs +
				adm_ch_rslt(adev, i, adev->ee));

			/* no valid results, skip */
			if (!(result & ADM_CH_RSLT_VALID))
				continue;

			/*
			 * Channel completed -- clear armed flag (so any
			 * in-progress wedge_dump_work bails out) and
			 * cancel pending delayed_work.
			 */
			atomic_set(&achan->wedge_armed, 0);
			cancel_delayed_work(&achan->wedge_dump);

			/* flag error if transaction was flushed or failed */
			if (result & (ADM_CH_RSLT_ERR | ADM_CH_RSLT_FLUSH))
				achan->error = 1;

			spin_lock_irqsave(&achan->vc.lock, flags);
			async_desc = achan->curr_txd;

			achan->curr_txd = NULL;

			if (async_desc) {
				vchan_cookie_complete(&async_desc->vd);

				/* kick off next DMA */
				adm_start_dma(achan);
			}

			spin_unlock_irqrestore(&achan->vc.lock, flags);
		}
	}

	return IRQ_HANDLED;
}

/**
 * adm_tx_status - returns status of transaction
 * @chan: dma channel
 * @cookie: transaction cookie
 * @txstate: DMA transaction state
 *
 * Return status of dma transaction
 */
static enum dma_status adm_tx_status(struct dma_chan *chan, dma_cookie_t cookie,
				     struct dma_tx_state *txstate)
{
	struct adm_chan *achan = to_adm_chan(chan);
	struct virt_dma_desc *vd;
	enum dma_status ret;
	unsigned long flags;
	size_t residue = 0;

	ret = dma_cookie_status(chan, cookie, txstate);
	if (ret == DMA_COMPLETE || !txstate)
		return ret;

	spin_lock_irqsave(&achan->vc.lock, flags);

	vd = vchan_find_desc(&achan->vc, cookie);
	if (vd)
		residue = container_of(vd, struct adm_async_desc, vd)->length;

	spin_unlock_irqrestore(&achan->vc.lock, flags);

	/*
	 * residue is either the full length if it is in the issued list, or 0
	 * if it is in progress.  We have no reliable way of determining
	 * anything in between
	 */
	dma_set_residue(txstate, residue);

	if (achan->error)
		return DMA_ERROR;

	return ret;
}

/**
 * adm_issue_pending - starts pending transactions
 * @chan: dma channel
 *
 * Issues all pending transactions and starts DMA
 */
static void adm_issue_pending(struct dma_chan *chan)
{
	struct adm_chan *achan = to_adm_chan(chan);
	unsigned long flags;

	spin_lock_irqsave(&achan->vc.lock, flags);

	if (vchan_issue_pending(&achan->vc) && !achan->curr_txd)
		adm_start_dma(achan);
	spin_unlock_irqrestore(&achan->vc.lock, flags);
}

/**
 * adm_dma_free_desc - free descriptor memory
 * @vd: virtual descriptor
 *
 */
static void adm_dma_free_desc(struct virt_dma_desc *vd)
{
	struct adm_async_desc *async_desc = container_of(vd,
			struct adm_async_desc, vd);

	dma_unmap_single(async_desc->adev->dev, async_desc->dma_addr,
			 async_desc->dma_len, DMA_TO_DEVICE);
	kfree(async_desc->cpl);
	kfree(async_desc);
}

static void adm_channel_init(struct adm_device *adev, struct adm_chan *achan,
			     u32 index)
{
	achan->id = index;
	achan->adev = adev;

	INIT_DELAYED_WORK(&achan->wedge_dump, adm_wedge_dump_work);
	atomic_set(&achan->wedge_armed, 0);

	vchan_init(&achan->vc, &adev->common);
	achan->vc.desc_free = adm_dma_free_desc;
}

/**
 * adm_dma_xlate
 * @dma_spec:	pointer to DMA specifier as found in the device tree
 * @ofdma:	pointer to DMA controller data
 *
 * This can use either 1-cell or 2-cell formats, the first cell
 * identifies the slave device, while the optional second cell
 * contains the crci value.
 *
 * Returns pointer to appropriate dma channel on success or NULL on error.
 */
static struct dma_chan *adm_dma_xlate(struct of_phandle_args *dma_spec,
			       struct of_dma *ofdma)
{
	struct dma_device *dev = ofdma->of_dma_data;
	struct dma_chan *chan, *candidate = NULL;
	struct adm_chan *achan;

	if (!dev || dma_spec->args_count > 2)
		return NULL;

	list_for_each_entry(chan, &dev->channels, device_node)
		if (chan->chan_id == dma_spec->args[0]) {
			candidate = chan;
			break;
		}

	if (!candidate)
		return NULL;

	achan = to_adm_chan(candidate);
	if (dma_spec->args_count == 2)
		achan->crci = dma_spec->args[1];
	else
		achan->crci = 0;

	return dma_get_slave_channel(candidate);
}

static int adm_dma_probe(struct platform_device *pdev)
{
	struct adm_device *adev;
	int ret;
	u32 i;

	adev = devm_kzalloc(&pdev->dev, sizeof(*adev), GFP_KERNEL);
	if (!adev)
		return -ENOMEM;

	adev->dev = &pdev->dev;

	/* Variant data selects EE register stride and which probe steps
	 * (clocks, resets) apply on this SoC. */
	adev->variant = of_device_get_match_data(&pdev->dev);
	if (!adev->variant) {
		dev_err(adev->dev, "missing variant data in of_match\n");
		return -EINVAL;
	}

	adev->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(adev->regs))
		return PTR_ERR(adev->regs);

	adev->irq = platform_get_irq(pdev, 0);
	if (adev->irq < 0)
		return adev->irq;

	ret = of_property_read_u32(pdev->dev.of_node, "qcom,ee", &adev->ee);
	if (ret) {
		dev_err(adev->dev, "Execution environment unspecified\n");
		return ret;
	}

	if (adev->variant->has_clocks) {
		adev->core_clk = devm_clk_get(adev->dev, "core");
		if (IS_ERR(adev->core_clk))
			return PTR_ERR(adev->core_clk);

		adev->iface_clk = devm_clk_get(adev->dev, "iface");
		if (IS_ERR(adev->iface_clk))
			return PTR_ERR(adev->iface_clk);
	}

	if (adev->variant->has_resets) {
		adev->clk_reset = devm_reset_control_get_exclusive(&pdev->dev, "clk");
		if (IS_ERR(adev->clk_reset)) {
			dev_err(adev->dev, "failed to get ADM0 reset\n");
			return PTR_ERR(adev->clk_reset);
		}

		adev->c0_reset = devm_reset_control_get_exclusive(&pdev->dev, "c0");
		if (IS_ERR(adev->c0_reset)) {
			dev_err(adev->dev, "failed to get ADM0 C0 reset\n");
			return PTR_ERR(adev->c0_reset);
		}

		adev->c1_reset = devm_reset_control_get_exclusive(&pdev->dev, "c1");
		if (IS_ERR(adev->c1_reset)) {
			dev_err(adev->dev, "failed to get ADM0 C1 reset\n");
			return PTR_ERR(adev->c1_reset);
		}

		adev->c2_reset = devm_reset_control_get_exclusive(&pdev->dev, "c2");
		if (IS_ERR(adev->c2_reset)) {
			dev_err(adev->dev, "failed to get ADM0 C2 reset\n");
			return PTR_ERR(adev->c2_reset);
		}
	}

	if (adev->variant->has_clocks) {
		ret = clk_prepare_enable(adev->core_clk);
		if (ret) {
			dev_err(adev->dev, "failed to prepare/enable core clock\n");
			return ret;
		}

		ret = clk_prepare_enable(adev->iface_clk);
		if (ret) {
			dev_err(adev->dev, "failed to prepare/enable iface clock\n");
			goto err_disable_core_clk;
		}
	}

	if (adev->variant->has_resets) {
		reset_control_assert(adev->clk_reset);
		reset_control_assert(adev->c0_reset);
		reset_control_assert(adev->c1_reset);
		reset_control_assert(adev->c2_reset);

		udelay(2);

		reset_control_deassert(adev->clk_reset);
		reset_control_deassert(adev->c0_reset);
		reset_control_deassert(adev->c1_reset);
		reset_control_deassert(adev->c2_reset);
	}

	adev->channels = devm_kcalloc(adev->dev, ADM_MAX_CHANNELS,
				      sizeof(*adev->channels), GFP_KERNEL);

	if (!adev->channels) {
		ret = -ENOMEM;
		goto err_disable_clks;
	}

	/* allocate and initialize channels */
	INIT_LIST_HEAD(&adev->common.channels);

	for (i = 0; i < ADM_MAX_CHANNELS; i++)
		adm_channel_init(adev, &adev->channels[i], i);

	if (adev->variant->global_init) {
		/* reset CRCIs */
		for (i = 0; i < 16; i++)
			writel(ADM_CRCI_CTL_RST, adev->regs +
				adm_crci_ctl(adev, i, adev->ee));

		/* configure client interfaces */
		writel(ADM_CI_RANGE_START(0x40) | ADM_CI_RANGE_END(0xb0) |
		       ADM_CI_BURST_8_WORDS, adev->regs + ADM_CI_CONF(0));
		writel(ADM_CI_RANGE_START(0x2a) | ADM_CI_RANGE_END(0x2c) |
		       ADM_CI_BURST_8_WORDS, adev->regs + ADM_CI_CONF(1));
		writel(ADM_CI_RANGE_START(0x12) | ADM_CI_RANGE_END(0x28) |
		       ADM_CI_BURST_8_WORDS, adev->regs + ADM_CI_CONF(2));
		writel(ADM_GP_CTL_LP_EN | ADM_GP_CTL_LP_CNT(0xf),
		       adev->regs + ADM_GP_CTL);
	}

	ret = devm_request_irq(adev->dev, adev->irq, adm_dma_irq,
			       0, "adm_dma", adev);
	if (ret)
		goto err_disable_clks;

	/*
	 * Diagnostic: read every CRCI_CTL on this EE once and log it.
	 * Originally unconditional, but as built-in (sdccv4-36) probe
	 * runs before the modem is fully settled and this read triggers
	 * a SoC reset. Gated behind dump_crci_at_probe=1 so it can be
	 * set at runtime via sysfs after boot (when modem is up).
	 */
	if (qcom_adm_dump_crci_at_probe)
		adm_dump_crci_ctl(adev, "probe");

	platform_set_drvdata(pdev, adev);

	adev->common.dev = adev->dev;
	adev->common.dev->dma_parms = &adev->dma_parms;

	/* set capabilities */
	dma_cap_zero(adev->common.cap_mask);
	dma_cap_set(DMA_SLAVE, adev->common.cap_mask);
	dma_cap_set(DMA_PRIVATE, adev->common.cap_mask);

	/* initialize dmaengine apis */
	adev->common.directions = BIT(DMA_DEV_TO_MEM | DMA_MEM_TO_DEV);
	adev->common.residue_granularity = DMA_RESIDUE_GRANULARITY_DESCRIPTOR;
	adev->common.src_addr_widths = DMA_SLAVE_BUSWIDTH_4_BYTES;
	adev->common.dst_addr_widths = DMA_SLAVE_BUSWIDTH_4_BYTES;
	adev->common.device_free_chan_resources = adm_free_chan;
	adev->common.device_prep_slave_sg = adm_prep_slave_sg;
	adev->common.device_issue_pending = adm_issue_pending;
	adev->common.device_tx_status = adm_tx_status;
	adev->common.device_terminate_all = adm_terminate_all;
	adev->common.device_config = adm_slave_config;

	ret = dma_async_device_register(&adev->common);
	if (ret) {
		dev_err(adev->dev, "failed to register dma async device\n");
		goto err_disable_clks;
	}

	ret = of_dma_controller_register(pdev->dev.of_node, adm_dma_xlate,
					 &adev->common);
	if (ret)
		goto err_unregister_dma;

	return 0;

err_unregister_dma:
	dma_async_device_unregister(&adev->common);
err_disable_clks:
	clk_disable_unprepare(adev->iface_clk);
err_disable_core_clk:
	clk_disable_unprepare(adev->core_clk);

	return ret;
}

static void adm_dma_remove(struct platform_device *pdev)
{
	struct adm_device *adev = platform_get_drvdata(pdev);
	struct adm_chan *achan;
	u32 i;

	of_dma_controller_free(pdev->dev.of_node);
	dma_async_device_unregister(&adev->common);

	for (i = 0; i < ADM_MAX_CHANNELS; i++) {
		achan = &adev->channels[i];

		/* mask IRQs for this channel/EE pair */
		writel(0, adev->regs + adm_ch_rslt_conf(adev, achan->id, adev->ee));

		tasklet_kill(&adev->channels[i].vc.task);
		adm_terminate_all(&adev->channels[i].vc.chan);
	}

	devm_free_irq(adev->dev, adev->irq, adev);

	clk_disable_unprepare(adev->core_clk);
	clk_disable_unprepare(adev->iface_clk);
}

/*
 * IPQ8064 / MSM8x60 family: full clk + reset framework integration,
 * 0x800 register stride between EE banks.
 */
static const struct adm_variant adm_ipq8064_variant = {
	.ee_size = 0x800,
	.has_clocks = true,
	.has_resets = true,
	.global_init = true,
	.chan_conf_writes = true,
	.crci_blk_writes = true,
	.cmd_ptr_list_flag = false,
};

/*
 * MSM7x30 ADM ("DMOV"): older 32-bit silicon where clocks and resets are
 * managed by the modem via PCOM rather than the Linux clk framework, so
 * we don't request them here. EE bank stride is 0x400 (half the IPQ8064
 * size).
 */
static const struct adm_variant adm_msm7x30_variant = {
	.ee_size = 0x400,
	.has_clocks = false,
	.has_resets = false,
	.global_init = false,
	/*
	 * Match downstream arch/arm/mach-msm/dma.c per-transfer behaviour:
	 * only the CMD_PTR register is written on enqueue, and it includes
	 * the CMD_PTR_LIST flag (bit 29) to mark the value as a pointer to
	 * a list of descriptor pointers (DMOV_CMD_PTR_LIST). Skipping the
	 * CH_CONF write avoids the MPU/sec-domain bits that older DMOV
	 * silicon doesn't model; skipping the per-xfer CRCI_CTL write
	 * keeps us from clobbering the block size configured implicitly
	 * by the descriptor command word.
	 */
	.chan_conf_writes = false,
	/*
	 * sdccv4-21: confirmed by test that writing CRCI_CTL DOES
	 * fault the SoC (instant reboot on msm7x30-sdcc module load).
	 * Comment correct -- the modem owns CRCI_CTL and AARM EE has
	 * no permission. Stays at false; we live with whatever block
	 * sizes the modem/HBOOT pre-programmed and accept that
	 * multi-block CRCI handshakes don't work for SDC3 (CRCI 2).
	 * Workaround: force single-block CMD53 via brcmfmac knobs
	 * (ramrw_max_chunk=64 force_byte_mode=1) so each transfer is
	 * one row in the box descriptor, needs only one CRCI pulse.
	 */
	.crci_blk_writes = false,
	.cmd_ptr_list_flag = true,
};

static const struct of_device_id adm_of_match[] = {
	{ .compatible = "qcom,adm",            .data = &adm_ipq8064_variant },
	{ .compatible = "qcom,msm7x30-dmov",   .data = &adm_msm7x30_variant },
	{}
};
MODULE_DEVICE_TABLE(of, adm_of_match);

static struct platform_driver adm_dma_driver = {
	.probe = adm_dma_probe,
	.remove_new = adm_dma_remove,
	.driver = {
		.name = "adm-dma-engine",
		.of_match_table = adm_of_match,
	},
};

module_platform_driver(adm_dma_driver);

MODULE_AUTHOR("Andy Gross <agross@codeaurora.org>");
MODULE_DESCRIPTION("QCOM ADM DMA engine driver");
MODULE_LICENSE("GPL v2");
