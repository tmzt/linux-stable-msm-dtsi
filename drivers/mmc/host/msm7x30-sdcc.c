// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm MSM7x30 SDC (Secure Digital Controller) host driver.
 *
 * Targets the MSM7x30 / MSM8x55 SDC IP -- a PL18x-derived block with
 * Qualcomm-specific clock / command / status quirks. Mainline's mmci.c
 * has a variant_qcom but it's targeted at APQ8064+ where the SDC is
 * paired with a BAM DMA engine; MSM7x30's SDC uses the legacy msm_dmov
 * DMA path (not yet implemented here) so the mmci.c qcom_variant_init
 * stub (when CONFIG_MMC_QCOM_DML is unset) leaves host->ops NULL and
 * crashes on the first command.
 *
 * Scope of this driver, v1:
 *   - PIO data transfer only (no DMA). Enough for eMMC enumeration,
 *     partition reads, rootfs mount at slow throughput. SDIO (BCM4329)
 *     is intentionally out of scope until DMA lands -- 4-bit SDIO at
 *     real block sizes would saturate the PIO path.
 *   - Single SDC instance per platform_device. Bind via DT compatible
 *     "qcom,msm7x30-sdcc".
 *   - PL18x-style register block (same offsets as drivers/mmc/host/
 *     mmci.h MMCIPOWER..MMCIMASK1, MMCIFIFO at +0x80) with Qualcomm
 *     bit positions (CLK_FLOWENA, CPSM_DATCMD, CLK_WIDEBUS_{1,4,8}).
 *   - Standard mmc_host_ops: .request, .set_ios, .get_cd. No bus
 *     voltage switch, no card-detect GPIO (eMMC is non-removable).
 *
 * Based on (but not copy-paste of) downstream drivers/mmc/host/
 * msm_sdcc.c, simplified for mainline conventions.
 *
 * Copyright (C) 2026 Timothy Meade <zt.tmzt@gmail.com>
 */

/* clk framework dropped -- inline PCOM cmd 20/24 instead. */
#include <linux/delay.h>
#include <linux/dmaengine.h>
#include <linux/dma-mapping.h>
#include <linux/highmem.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mmc/host.h>
#include <linux/mmc/mmc.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
/*
 * Inline PCOM (proc_comm) — direct copy of downstream
 * arch/arm/mach-msm/proc_comm.c logic, lifted here so the SDC driver
 * is self-contained for this bring-up phase. No external module
 * dependency; all PCOM bookkeeping is private to this driver.
 *
 * Will be split back out into a shared driver once SDC bring-up is
 * confirmed and audio/camera/vreg consumers need the same path.
 */

/* PROC_COMM register offsets within the SMEM PCOM slot (offset 0 of
 * the qcom,smem region). */
#define INLINE_PCOM_APP_COMMAND	0x00
#define INLINE_PCOM_APP_STATUS	0x04
#define INLINE_PCOM_APP_DATA1	0x08
#define INLINE_PCOM_APP_DATA2	0x0c
#define INLINE_PCOM_MDM_STATUS	0x14

#define INLINE_PCOM_CMD_IDLE	0
#define INLINE_PCOM_CMD_DONE	1
#define INLINE_PCOM_READY	1
#define INLINE_PCOM_CMD_FAIL	4

/* PCOM commands we actually use. */
#define PCOM_RPC_GPIO_TLMM_CONFIG_EX	37
#define PCOM_CLKCTL_RPC_ENABLE		20
#define PCOM_CLKCTL_RPC_SET_RATE	24
#define PCOM_VREG_SWITCH		30
#define PCOM_VREG_SET_LEVEL		31
/*
 * Clock-regime reset assert/deassert. Each one toggles the per-clock-domain
 * RST_N line in the GCC -- which puts the entire SDC IP block into reset
 * (all registers, state machines, FIFO go to power-on defaults). Matches
 * downstream's pc_clk_reset() in clock-pcom.c, used by msmsdcc_reset_and_restore
 * to recover the controller after a data CRC fail or other wedge.
 * Position in proc_comm.h enum (counted from PCOM_CMD_IDLE = 0).
 */
#define PCOM_CLKCTL_RPC_RESET_ASSERT	110
#define PCOM_CLKCTL_RPC_RESET_DEASSERT	111

/* PCOM clock ids (downstream clock-pcom.h). */
#define PCOM_CLK_SDC1		19
#define PCOM_CLK_SDC1_P		20
#define PCOM_CLK_SDC2		21
#define PCOM_CLK_SDC2_P		22
#define PCOM_CLK_SDC3		23
#define PCOM_CLK_SDC3_P		24
#define PCOM_CLK_SDC4		25
#define PCOM_CLK_SDC4_P		26

/* PCOM vreg ids (downstream arch/arm/mach-msm/vreg.c). */
#define PCOM_VREG_MMC		18	/* SDC controller IP supply  */
#define PCOM_VREG_GP10		35	/* HTC Speedy µSD slot VDD   */

/* Physical addresses. */
#define INLINE_PCOM_SMEM_PHYS	0x00400000U	/* PROC_COMM at offset 0. */
#define INLINE_PCOM_GCC_PHYS	0xC0182000U	/* doorbell at +0x8. */
#define INLINE_PCOM_DOORBELL	6		/* A2M_INT bit for PCOM. */

/* TIMEOUT in udelay(1) iterations, matches downstream proc_comm.c. */
#define INLINE_PCOM_TIMEOUT	15000000U

static void __iomem *inline_pcom_base;
static void __iomem *inline_pcom_gcc;
static DEFINE_MUTEX(inline_pcom_lock);

/*
 * Direct port of downstream's proc_comm_wait_for: tight udelay(1) busy
 * poll, exact timing fidelity. No yield inside this loop -- adding
 * usleep_range or msleep here introduces scheduling jitter that
 * empirically changes whether the modem dispatches us. Yield points
 * are pushed up one level (between PCOM calls) where they don't
 * affect a single round-trip.
 */
static int inline_pcom_wait_for(void __iomem *addr, unsigned int value)
{
	unsigned int timeout = INLINE_PCOM_TIMEOUT;

	for (;;) {
		if (readl(addr) == value)
			return 0;
		udelay(1);
		if (timeout-- == 0)
			return -ETIMEDOUT;
	}
}

/* Direct port of msm_proc_comm. Bounded outer retry (downstream
 * retries forever; we cap to avoid hanging on a wedged modem).
 * Mutex instead of spin_lock_irqsave because our typical call takes
 * seconds (vs ms downstream) and keeping IRQs disabled that long
 * wedges USB / network -- mutex still serializes callers but lets
 * IRQ handlers run during the udelay busy-wait. */
static int inline_pcom_call(unsigned int cmd, unsigned int *data1,
			    unsigned int *data2)
{
	int ret = -ETIMEDOUT;
	int attempts;

	if (!inline_pcom_base)
		return -ENODEV;

	mutex_lock(&inline_pcom_lock);

	for (attempts = 0; attempts < 8; attempts++) {
		if (inline_pcom_wait_for(inline_pcom_base + INLINE_PCOM_MDM_STATUS,
					 INLINE_PCOM_READY))
			continue;

		writel(cmd,                inline_pcom_base + INLINE_PCOM_APP_COMMAND);
		writel(data1 ? *data1 : 0, inline_pcom_base + INLINE_PCOM_APP_DATA1);
		writel(data2 ? *data2 : 0, inline_pcom_base + INLINE_PCOM_APP_DATA2);

		writel(1U << INLINE_PCOM_DOORBELL, inline_pcom_gcc + 0x8);

		if (inline_pcom_wait_for(inline_pcom_base + INLINE_PCOM_APP_COMMAND,
					 INLINE_PCOM_CMD_DONE))
			continue;

		if (readl(inline_pcom_base + INLINE_PCOM_APP_STATUS) !=
		    INLINE_PCOM_CMD_FAIL) {
			if (data1)
				*data1 = readl(inline_pcom_base + INLINE_PCOM_APP_DATA1);
			if (data2)
				*data2 = readl(inline_pcom_base + INLINE_PCOM_APP_DATA2);
			ret = 0;
		} else {
			ret = -EIO;
		}
		break;
	}

	writel(INLINE_PCOM_CMD_IDLE, inline_pcom_base + INLINE_PCOM_APP_COMMAND);

	mutex_unlock(&inline_pcom_lock);
	return ret;
}

static int inline_pcom_init(struct device *dev)
{
	if (inline_pcom_base)
		return 0;

	/*
	 * Uncached mapping. CRITICAL: downstream maps SHARED_RAM as
	 * MT_DEVICE (uncached). With a cached mapping (e.g.,
	 * MEMREMAP_WB) the CPU's writes to APP_COMMAND / APP_DATA
	 * sit in L1 cache and never reach physical RAM where the
	 * modem reads from; modem sees stale data, doesn't dispatch
	 * our cmd, and we hit the 15s timeout despite the modem
	 * being perfectly responsive. ioremap on this no-map'd
	 * reserved region matches the downstream device-memory
	 * semantics.
	 */
	inline_pcom_base = devm_ioremap(dev, INLINE_PCOM_SMEM_PHYS, 0x20);
	if (!inline_pcom_base)
		return dev_err_probe(dev, -ENOMEM, "ioremap PCOM SMEM\n");

	inline_pcom_gcc = devm_ioremap(dev, INLINE_PCOM_GCC_PHYS, 0x10);
	if (!inline_pcom_gcc) {
		inline_pcom_base = NULL;
		return dev_err_probe(dev, -ENOMEM, "ioremap PCOM GCC IPC\n");
	}

	dev_info(dev, "inline PCOM ready: smem@0x%x (uncached) gcc@0x%x ipc-bit=%u MDM_STATUS=0x%x APP_COMMAND=0x%x\n",
		 INLINE_PCOM_SMEM_PHYS, INLINE_PCOM_GCC_PHYS,
		 INLINE_PCOM_DOORBELL,
		 readl(inline_pcom_base + INLINE_PCOM_MDM_STATUS),
		 readl(inline_pcom_base + INLINE_PCOM_APP_COMMAND));
	return 0;
}

/*
 * use_dma controls whether we ever try to acquire a qcom_adm channel.
 * Default 1. Channel acquisition is LAZY: we don't call dma_request_chan
 * at probe time -- only on the first data-phase transfer that meets the
 * size threshold. This keeps DMA out of the command-only init phase
 * entirely (CMD0/CMD5/CMD52/CMD8/CMD55/CMD41/CMD2/CMD3/CMD9/CMD7), so
 * if the DMA engine misbehaves it can only affect data transfers, not
 * card identification. USB CDC log buffering means apparent hangs at
 * CMD0 of mmc_sd_init_card's second pass can actually be data-phase
 * failures masked by lagged stdout -- moving DMA out of the cmd path
 * sidesteps that ambiguity.
 */
/*
 * use_dma values:
 *   0 = PIO only, never touch DMA framework
 *   1 = full DMA path -- prep, submit, issue_pending, DPSM_DMAENABLE bit
 *   2 = DRY RUN -- acquire channel, slave_config, prep_slave_sg, submit,
 *       but skip dma_async_issue_pending AND skip DPSM_DMAENABLE bit.
 *       PIO actually moves the bytes; the DMA descriptor sits in the
 *       submitted queue and gets terminated on completion. Used to bisect
 *       which step in the DMA pipeline destabilises the system.
 */
static int msm7x30_sdcc_use_dma = 1;
module_param_named(use_dma, msm7x30_sdcc_use_dma, int, 0444);
MODULE_PARM_DESC(use_dma,
		 "0=PIO only, 1=full DMA (default), 2=dry-run DMA setup but PIO actually transfers");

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
 * we substitute an explicit udelay(50) at the same code point so the
 * SDC keeps working without flooding the log.
 */
static int msm7x30_sdcc_debug;
module_param_named(debug, msm7x30_sdcc_debug, int, 0644);
MODULE_PARM_DESC(debug,
		 "0=off (default), 1=verbose per-transfer dev_info trace");

#define sdcc_dbg(_dev, fmt, ...) \
	do { \
		if (msm7x30_sdcc_debug) \
			dev_info((_dev), fmt, ##__VA_ARGS__); \
	} while (0)

/*
 * Cap on mmc->max_blk_count advertised to the MMC core. Default 4096 is the
 * full controller capability; clamping to 1 forces single-block reads/writes
 * (CMD17 / CMD24) so the block layer never issues CMD18 / CMD25 multi-block
 * commands. Used to bisect the multi-block DMA completion path while the
 * single-block path is known-working.
 */
static int msm7x30_sdcc_max_blk = 4096;
module_param_named(max_blk, msm7x30_sdcc_max_blk, int, 0444);
MODULE_PARM_DESC(max_blk,
		 "max blocks per request (default 4096; set to 1 to force single-block xfers)");

#define DRIVER_NAME		"msm7x30-sdcc"

/* PL18x-style register offsets; same as drivers/mmc/host/mmci.h. */
#define MCI_POWER		0x000
#define  MCI_PWR_OFF		0x00
#define  MCI_PWR_UP		0x02
#define  MCI_PWR_ON		0x03

#define MCI_CLOCK		0x004
#define  MCI_CLK_ENABLE		BIT(8)
#define  MCI_CLK_PWRSAVE	BIT(9)
#define  MCI_CLK_WIDEBUS_1	(0 << 10)
#define  MCI_CLK_WIDEBUS_4	(2 << 10)
#define  MCI_CLK_WIDEBUS_8	(3 << 10)
#define  MCI_CLK_WIDEBUS_MASK	(3 << 10)
#define  MCI_CLK_FLOWENA	BIT(12)
#define  MCI_CLK_INVERTOUT	BIT(13)
/*
 * Feedback-clock select. The MSM SDC controller samples incoming DAT/CMD
 * data with a feedback clock derived from the outgoing SDCx_CLK pin. With
 * this bit clear, the input-sample point is undefined and the controller
 * can never see card responses on DAT lines: command-line responses still
 * latch (different path), but DPSM FIFOs stay empty and every data read
 * fails CRC over zeros. Mirrors variant_qcom's MCI_QCOM_CLK_SELECT_IN_FBCLK
 * in the upstream mmci driver.
 */
#define  MCI_CLK_SELECT_IN_FBCLK	BIT(15)

#define MCI_ARGUMENT		0x008

#define MCI_COMMAND		0x00c
#define  MCI_CPSM_RESPONSE	BIT(6)
#define  MCI_CPSM_LONGRSP	BIT(7)
#define  MCI_CPSM_ENABLE	BIT(10)
#define  MCI_CPSM_PROGENA	BIT(11)
#define  MCI_CPSM_DATCMD	BIT(12)
#define  MCI_CPSM_MCIABORT	BIT(13)

#define MCI_RESPCMD		0x010
#define MCI_RESPONSE0		0x014
#define MCI_RESPONSE1		0x018
#define MCI_RESPONSE2		0x01c
#define MCI_RESPONSE3		0x020
#define MCI_DATATIMER		0x024
#define MCI_DATALENGTH		0x028

#define MCI_DATACTRL		0x02c
#define  MCI_DPSM_ENABLE	BIT(0)
#define  MCI_DPSM_DIRECTION	BIT(1)
#define  MCI_DPSM_MODE_BLOCK	(0 << 2)
#define  MCI_DPSM_DMAENABLE	BIT(3)
/*
 * Block-size encoding matches downstream htc-kernel-msm7x30 msm_sdcc.c:742
 *     datactrl = MCI_DPSM_ENABLE | (data->blksz << 4);
 * It's the ACTUAL byte count shifted by 4, NOT log2-of-blocksize like stock
 * PL18x / mainline variant_qcom. Encoding log2 here leaves the DPSM with a
 * tiny phantom block (e.g. blksz=8 -> log2=3 -> "3 bytes") and the data
 * line transfer never completes meaningfully.
 */
#define  MCI_DPSM_BLOCKSZ_SHIFT	4

#define MCI_DATACNT		0x030

#define MCI_STATUS		0x034
#define  MCI_STA_CMDCRCFAIL	BIT(0)
#define  MCI_STA_DATACRCFAIL	BIT(1)
#define  MCI_STA_CMDTIMEOUT	BIT(2)
#define  MCI_STA_DATATIMEOUT	BIT(3)
#define  MCI_STA_TXUNDERRUN	BIT(4)
#define  MCI_STA_RXOVERRUN	BIT(5)
#define  MCI_STA_CMDRESPEND	BIT(6)
#define  MCI_STA_CMDSENT	BIT(7)
#define  MCI_STA_DATAEND	BIT(8)
#define  MCI_STA_DATABLOCKEND	BIT(10)
#define  MCI_STA_TXACTIVE	BIT(12)
#define  MCI_STA_RXACTIVE	BIT(13)
#define  MCI_STA_TXFIFOHALFEMPTY BIT(14)
#define  MCI_STA_RXFIFOHALFFULL	BIT(15)
#define  MCI_STA_TXFIFOFULL	BIT(16)
#define  MCI_STA_RXFIFOFULL	BIT(17)
#define  MCI_STA_TXFIFOEMPTY	BIT(18)
#define  MCI_STA_RXFIFOEMPTY	BIT(19)
#define  MCI_STA_TXDATAAVLBL	BIT(20)
#define  MCI_STA_RXDATAAVLBL	BIT(21)
#define  MCI_STA_SDIOINTR	BIT(22)
#define  MCI_STA_PROGDONE	BIT(23)

#define MCI_CLEAR		0x038
/*
 * Per downstream htc-kernel-msm7x30 msm_sdcc.h MCI_CLEAR_STATIC_MASK we
 * also clear SDIOINTR (bit 22) and PROGDONE (bit 23). Even when the IRQ
 * mask doesn't enable SDIOINTR, leaving it sticky-set on the controller
 * keeps the modem-side path from re-arming and -- empirically on this
 * SoC -- causes spurious IRQ pulses after several timeouts.
 */
#define  MCI_CLEAR_STATIC	(MCI_STA_CMDCRCFAIL | MCI_STA_DATACRCFAIL | \
				 MCI_STA_CMDTIMEOUT | MCI_STA_DATATIMEOUT | \
				 MCI_STA_TXUNDERRUN | MCI_STA_RXOVERRUN  | \
				 MCI_STA_CMDRESPEND | MCI_STA_CMDSENT    | \
				 MCI_STA_DATAEND    | MCI_STA_DATABLOCKEND | \
				 MCI_STA_SDIOINTR   | MCI_STA_PROGDONE)

#define MCI_MASK0		0x03c
#define MCI_MASK1		0x040
#define MCI_FIFOCNT		0x044

#define MCI_FIFO		0x080	/* 16 x u32 PIO fifo, ends at 0x0bc */
#define MCI_FIFOSIZE		(16 * 4)
#define MCI_FIFOHALFSIZE	(MCI_FIFOSIZE / 2)

#define MCI_IRQENABLE_BASE	(MCI_STA_CMDCRCFAIL | MCI_STA_DATACRCFAIL | \
				 MCI_STA_CMDTIMEOUT | MCI_STA_DATATIMEOUT | \
				 MCI_STA_TXUNDERRUN | MCI_STA_RXOVERRUN  | \
				 MCI_STA_CMDRESPEND | MCI_STA_CMDSENT    | \
				 MCI_STA_DATAEND    | MCI_STA_PROGDONE)


struct msm7x30_sdcc {
	struct device		*dev;
	void __iomem		*base;
	int			irq;		/* cmd_irq, MMCIMASK0 events */
	int			pio_irq;	/* MMCIMASK1 events */
	unsigned int		mclk_rate;
	u32			reg_base;	/* phys SDC base, for vreg lookup */
	unsigned int		pcom_core_clk;	/* PCOM_CLK_SDCn  */
	unsigned int		pcom_pclk;	/* PCOM_CLK_SDCn_P */
	u32			pwr;		/* last MCI_POWER value, for restore */
	bool			vreg_on;	/* card VDD currently enabled */
	struct mmc_host		*mmc;

	/*
	 * Optional DMA engine slave channel (qcom_adm "rxtx" handle). When
	 * non-NULL we route data transfers through the ADM/DMOV engine
	 * instead of PIO. The same channel serves both directions; the
	 * dmaengine layer handles per-transfer direction via prep_slave_sg.
	 */
	struct dma_chan		*dma_chan;
	bool			dma_in_use;	/* current request uses DMA */
	bool			dma_tried;	/* lazy-acquire attempted */
	bool			dma_submitted;	/* a desc was submit'd; needs */
						/* dmaengine_terminate on cleanup */

	spinlock_t		lock;	/* protects req_state below */
	struct mmc_request	*mrq;
	struct mmc_command	*cmd;
	struct mmc_data		*data;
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
	u32 clk = MCI_CLK_ENABLE | MCI_CLK_FLOWENA | MCI_CLK_SELECT_IN_FBCLK;
	int div;

	if (hz == 0) {
		mci_write(h, 0, MCI_CLOCK);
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
		clk |= MCI_CLK_WIDEBUS_8;
		break;
	case MMC_BUS_WIDTH_4:
		clk |= MCI_CLK_WIDEBUS_4;
		break;
	default:
		clk |= MCI_CLK_WIDEBUS_1;
		break;
	}

	mci_write(h, clk, MCI_CLOCK);
}

/* Forward declarations -- definitions live further down with the rest of
 * the PCOM helpers. */
struct sdc_pcom_vreg;
static const struct sdc_pcom_vreg *msm7x30_sdcc_lookup_vreg(u32 reg_base);
static int msm7x30_sdcc_pcom_vreg_enable(struct device *dev,
					 const struct sdc_pcom_vreg *v);
static int msm7x30_sdcc_pcom_vreg_disable(struct device *dev,
					  const struct sdc_pcom_vreg *v);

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
	mci_write(h, pwr, MCI_POWER);
	h->pwr = pwr;

	msm7x30_sdcc_set_clock(h, ios->clock);

	/*
	 * Card VDD via PCOM. Downstream's translate_vdd path: cut the LDO
	 * on POWER_OFF and re-enable on POWER_UP/POWER_ON. Without this,
	 * the MCI_POWER register write changes the controller's idea of
	 * power state but the card itself stays alive across retries --
	 * leaving the card in some uncommitted state from the previous
	 * init attempt, which compounds and eventually wedges (lockup on
	 * retry after a failed SCR read).
	 */
	/*
	 * Card VDD via PCOM. We track on/off via ios->vdd AND
	 * ios->power_mode: downstream's translate_vdd uses ios->vdd as the
	 * authoritative voltage signal. mmc-core sets vdd=0 in mmc_power_off
	 * and to the chosen OCR bit in mmc_power_up; power_mode is the
	 * coarse state machine. Either signal going to "off" means cut the
	 * rail; either going to "on" means raise it.
	 */
	{
		const struct sdc_pcom_vreg *v =
			msm7x30_sdcc_lookup_vreg(h->reg_base);
		bool want_off = (ios->power_mode == MMC_POWER_OFF) ||
				(ios->vdd == 0);

		if (v && want_off && h->vreg_on) {
			msm7x30_sdcc_pcom_vreg_disable(h->dev, v);
			h->vreg_on = false;
		} else if (v && !want_off && !h->vreg_on) {
			msm7x30_sdcc_pcom_vreg_enable(h->dev, v);
			h->vreg_on = true;
		}
	}

	sdcc_dbg(h->dev,
		 "set_ios: pwr=%u vdd=%u clk=%u bw=%u -> POWER=0x%08x CLOCK=0x%08x STATUS=0x%08x vreg=%d\n",
		 ios->power_mode, ios->vdd, ios->clock, ios->bus_width,
		 mci_read(h, MCI_POWER), mci_read(h, MCI_CLOCK),
		 mci_read(h, MCI_STATUS), h->vreg_on);
}

static int msm7x30_sdcc_get_cd(struct mmc_host *mmc)
{
	/* eMMC is non-removable; always report present. */
	return 1;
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

		status = mci_read(h, MCI_STATUS);
		if (!(status & MCI_STA_RXDATAAVLBL))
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
		       (mci_read(h, MCI_STATUS) & MCI_STA_RXDATAAVLBL)) {
			u32 v;
			unsigned int chunk = min(min_t(unsigned int, 4,
						       seg_remain),
						 *bytes_remain);

			/*
			 * MSM7x30 SDC FIFO requires sequential ADDRESSES
			 * (0x080, 0x084, ..., 0x0bc, then wrap) -- NOT an
			 * aliased single port. See downstream msm_sdcc.c:889.
			 */
			v = mci_read(h, MCI_FIFO + (copied % MCI_FIFOSIZE));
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
		u32 s = mci_read(h, MCI_STATUS);

		sdcc_dbg(h->dev,
			 "pio_read: copied=%d remain=%u final_status=0x%08x DATAAVLBL=%d FIFOCNT=%u\n",
			 copied, *bytes_remain, s,
			 !!(s & MCI_STA_RXDATAAVLBL),
			 mci_read(h, MCI_FIFOCNT));
	}
	if (sentinel == 0)
		dev_warn_once(h->dev,
			      "pio_read sentinel tripped -- FIFO drain runaway\n");
	pagefault_enable();
	return copied;
}

static int msm7x30_sdcc_pio_write(struct msm7x30_sdcc *h, unsigned int *bytes_remain)
{
	struct sg_mapping_iter *miter = &h->sg_miter;
	u32 status;
	int copied = 0;

	while (*bytes_remain > 0) {
		status = mci_read(h, MCI_STATUS);
		if (!(status & MCI_STA_TXFIFOHALFEMPTY))
			break;
		if (!miter->length && !sg_miter_next(miter))
			break;
		while (miter->consumed < miter->length &&
		       *bytes_remain > 0 &&
		       (mci_read(h, MCI_STATUS) & MCI_STA_TXFIFOHALFEMPTY)) {
			u32 v = 0;
			unsigned int chunk =
				min_t(unsigned, 4,
				      miter->length - miter->consumed);
			unsigned int chunk2 = min(chunk, *bytes_remain);

			memcpy(&v, miter->addr + miter->consumed, chunk2);
			/* See pio_read for why we cycle addresses. */
			mci_write(h, v, MCI_FIFO + (copied % MCI_FIFOSIZE));
			miter->consumed += chunk2;
			*bytes_remain -= chunk2;
			copied += chunk2;
		}
	}
	return copied;
}

static void msm7x30_sdcc_pio_drain(struct msm7x30_sdcc *h)
{
	struct mmc_data *data = h->data;

	if (!data)
		return;
	if (data->flags & MMC_DATA_READ)
		msm7x30_sdcc_pio_read(h, &h->xfer_remain);
	else
		msm7x30_sdcc_pio_write(h, &h->xfer_remain);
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
		c |= MCI_CPSM_DATCMD;
		break;
	}
	if (cmd->flags & MMC_RSP_BUSY)
		c |= MCI_CPSM_PROGENA;
	return c;
}

/*
 * DMA path: prep_slave_sg through the qcom_adm dma channel. Returns 0 on
 * success (caller sets DPSM_DMAENABLE in DATACTRL), or a negative errno on
 * failure -- caller falls back to PIO.
 *
 * The ADM/DMOV engine moves bytes between MCI_FIFO (physical) and the sg
 * buffer; the SDC's DPSM gates the FIFO read pointer via the CRCI line.
 * MCI_DPSM_DMAENABLE in DATACTRL tells the DPSM to use the DMA path
 * instead of its internal FIFO-IRQ flow.
 */
static int msm7x30_sdcc_dma_prep(struct msm7x30_sdcc *h, struct mmc_data *data)
{
	struct dma_slave_config cfg = { 0 };
	struct dma_async_tx_descriptor *desc;
	enum dma_transfer_direction dir;
	unsigned int xfer_size;
	int sg_count;

	if (!msm7x30_sdcc_use_dma)
		return -ENODEV;

	/*
	 * Lazy acquire on first data-phase transfer. Done here, not at
	 * probe, so the SDC command-only init flow never touches the DMA
	 * framework. If qcom_adm isn't loaded yet at probe but is by the
	 * time the first read fires, we transparently pick up DMA.
	 */
	if (!h->dma_chan && !h->dma_tried) {
		h->dma_tried = true;
		h->dma_chan = dma_request_chan(h->dev, "rxtx");
		if (IS_ERR(h->dma_chan)) {
			long err = PTR_ERR(h->dma_chan);

			dev_info(h->dev,
				 "lazy DMA acquire failed (err=%ld), staying on PIO\n",
				 err);
			h->dma_chan = NULL;
			return -ENODEV;
		}
		dev_info(h->dev, "DMA channel acquired (lazy): %s\n",
			 dma_chan_name(h->dma_chan));
	}
	if (!h->dma_chan)
		return -ENODEV;

	/*
	 * Decline DMA for transfers that fit comfortably in the FIFO --
	 * setup overhead (dma_map_sg, descriptor build, IRQ round-trip)
	 * exceeds what PIO would cost. Most important case: SD spec
	 * SEND_SCR (CMD51) reads 8 bytes; SD_STATUS (ACMD13) reads 64.
	 * Downstream's msmsdcc_config_dma similarly rejects unsuitable
	 * small/misaligned transfers and falls back to PIO. Threshold of
	 * MCI_FIFOSIZE (64 bytes) covers exactly those small transfers
	 * while still routing real block-layer reads (>= 512 bytes) and
	 * multi-block reads (4 KiB+) through DMA where the throughput
	 * benefit matters.
	 */
	xfer_size = data->blksz * data->blocks;
	if (xfer_size < MCI_FIFOSIZE)
		return -EINVAL;

	dir = (data->flags & MMC_DATA_READ) ?
		DMA_DEV_TO_MEM : DMA_MEM_TO_DEV;

	cfg.direction = dir;
	cfg.src_addr = h->reg_base + MCI_FIFO;
	cfg.dst_addr = h->reg_base + MCI_FIFO;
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
	cfg.src_maxburst = MCI_FIFOSIZE;
	cfg.dst_maxburst = MCI_FIFOSIZE;
	cfg.device_fc = true;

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

	if (msm7x30_sdcc_use_dma == 2) {
		/*
		 * Dry-run mode: descriptor is queued but caller should not
		 * set DPSM_DMAENABLE and should not issue_pending. Return
		 * non-zero so setup_data falls through to PIO sg_miter setup.
		 * The submitted descriptor will be cancelled in handle_data
		 * via dmaengine_terminate_async.
		 */
		return -EAGAIN;
	}
	return 0;
}

static void msm7x30_sdcc_setup_data(struct msm7x30_sdcc *h, struct mmc_data *data)
{
	unsigned int sg_flags = SG_MITER_ATOMIC;
	u32 dctrl;
	int dma_ret = -ENODEV;

	h->data = data;
	h->xfer_remain = data->blksz * data->blocks;
	h->dma_in_use = false;
	data->bytes_xfered = 0;

	/* Timeout: 0xffffffff is "never", let MMC core's nsec value drive it. */
	mci_write(h, data->timeout_clks ? data->timeout_clks : 0xffffffff,
		  MCI_DATATIMER);
	mci_write(h, h->xfer_remain, MCI_DATALENGTH);

	/*
	 * Try DMA first. If it fails (no channel / unsuitable sg / config
	 * error), fall back to PIO by setting up the sg_miter. The DPSM
	 * routes via DMA only when MCI_DPSM_DMAENABLE is set in DATACTRL.
	 */
	dma_ret = msm7x30_sdcc_dma_prep(h, data);
	if (dma_ret == 0) {
		h->dma_in_use = true;
	} else {
		sg_flags |= (data->flags & MMC_DATA_READ) ? SG_MITER_TO_SG :
							    SG_MITER_FROM_SG;
		sg_miter_start(&h->sg_miter, data->sg, data->sg_len, sg_flags);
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
	 * Stash for the per-direction write sequencing in request().
	 * Writing DATACTRL here would arm the DPSM too early for WRITEs
	 * -- the SDC immediately fires a one-shot CRCI edge that the ADM
	 * (kicked further down the call chain) wouldn't catch.
	 */
	h->dctrl_save = dctrl;

	sdcc_dbg(h->dev,
		 "setup_data: %s blksz=%u blocks=%u datactrl=0x%08x (%s, dma_prep=%d)\n",
		 (data->flags & MMC_DATA_READ) ? "READ" : "WRITE",
		 data->blksz, data->blocks, dctrl,
		 h->dma_in_use ? "DMA" : "PIO", dma_ret);
}

static void msm7x30_sdcc_start_cmd(struct msm7x30_sdcc *h, struct mmc_command *cmd)
{
	u32 c = msm7x30_sdcc_cpsm_flags(cmd);

	h->cmd = cmd;
	mci_write(h, cmd->arg, MCI_ARGUMENT);
	mci_write(h, c, MCI_COMMAND);

	sdcc_dbg(h->dev,
		 "start_cmd: CMD%u arg=0x%08x cpsm=0x%08x STATUS=0x%08x MASK=0x%08x\n",
		 cmd->opcode, cmd->arg, c,
		 mci_read(h, MCI_STATUS), mci_read(h, MCI_MASK0));
}

static void msm7x30_sdcc_request(struct mmc_host *mmc, struct mmc_request *mrq)
{
	struct msm7x30_sdcc *h = mmc_priv(mmc);
	unsigned long flags;

	spin_lock_irqsave(&h->lock, flags);
	WARN_ON(h->mrq);
	h->mrq = mrq;

	if (mrq->data)
		msm7x30_sdcc_setup_data(h, mrq->data);

	/*
	 * IRQ mask: DMA path doesn't need FIFO IRQs (the engine handles
	 * the bytes); we only need cmd/data-state events. PIO path needs
	 * the FIFO bits to wake up the drain.
	 */
	if (mrq->data && !h->dma_in_use) {
		u32 m = MCI_IRQENABLE_BASE;

		m |= (mrq->data->flags & MMC_DATA_READ) ?
			(MCI_STA_RXFIFOHALFFULL | MCI_STA_RXDATAAVLBL) :
			MCI_STA_TXFIFOHALFEMPTY;
		mci_write(h, m, MCI_MASK0);
	} else {
		mci_write(h, MCI_IRQENABLE_BASE, MCI_MASK0);
	}

	/*
	 * READ path: arm the DMA engine + write DATACTRL BEFORE the
	 * command. The SDC's CRCI edge for a read fires only when the
	 * card actually starts streaming data (milliseconds after the
	 * response), by which time the ADM is long-since waiting on the
	 * FIFO. Matches mainline mmci_dmae_start ordering.
	 */
	if (mrq->data && (mrq->data->flags & MMC_DATA_READ)) {
		if (h->dma_in_use)
			dma_async_issue_pending(h->dma_chan);
		mci_write(h, h->dctrl_save, MCI_DATACTRL);
	}

	msm7x30_sdcc_start_cmd(h, mrq->cmd);

	/*
	 * WRITE: do NOT kick DMA or write DATACTRL here. For multi-block
	 * CMD25, pushing data into the TX FIFO before the card has sent
	 * its R1 response desynchronises the DPSM -- the SDC sees data
	 * available before the card is officially in RCV state. The DPSM
	 * then never sends the first block and DATAEND never fires.
	 *
	 * The WRITE data plane is armed from the IRQ handler in
	 * handle_cmd() when MCI_STA_CMDRESPEND fires -- at that point we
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

	if (status & MCI_STA_CMDTIMEOUT) {
		cmd->error = -ETIMEDOUT;
		sdcc_dbg(mmc_dev(h->mmc),
			 "cmd_done: CMD%d TIMEOUT (status=0x%08x)\n",
			 cmd->opcode, status);
	} else if ((status & MCI_STA_CMDCRCFAIL) &&
		   (cmd->flags & MMC_RSP_CRC)) {
		cmd->error = -EILSEQ;
		sdcc_dbg(mmc_dev(h->mmc),
			 "cmd_done: CMD%d CRCFAIL (status=0x%08x resp0=0x%08x)\n",
			 cmd->opcode, status, mci_read(h, MCI_RESPONSE0));
	} else if (status & (MCI_STA_CMDRESPEND | MCI_STA_CMDSENT |
			     MCI_STA_CMDCRCFAIL)) {
		/*
		 * Response received. CMDCRCFAIL is treated as success when
		 * the command's response format has no CRC (R3 OCR, R4 SDIO
		 * OCR): the controller still computes a CRC over the
		 * stuffing bits and flags failure, but the response payload
		 * in RESPONSEn is valid.
		 */
		cmd->error = 0;
		if (cmd->flags & MMC_RSP_PRESENT) {
			cmd->resp[0] = mci_read(h, MCI_RESPONSE0);
			cmd->resp[1] = mci_read(h, MCI_RESPONSE1);
			cmd->resp[2] = mci_read(h, MCI_RESPONSE2);
			cmd->resp[3] = mci_read(h, MCI_RESPONSE3);
			sdcc_dbg(mmc_dev(h->mmc),
				 "cmd_done: CMD%d %s resp=[%08x %08x %08x %08x]\n",
				 cmd->opcode,
				 (status & MCI_STA_CMDCRCFAIL) ?
					"RESPEND(nocrc)" : "RESPEND",
				 cmd->resp[0], cmd->resp[1],
				 cmd->resp[2], cmd->resp[3]);
		} else {
			sdcc_dbg(mmc_dev(h->mmc),
				 "cmd_done: CMD%d SENT (no response expected)\n",
				 cmd->opcode);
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
		if (!cmd->error && h->data &&
		    !(h->data->flags & MMC_DATA_READ)) {
			if (h->dma_in_use)
				dma_async_issue_pending(h->dma_chan);
			mci_write(h, h->dctrl_save, MCI_DATACTRL);
		}
	} else {
		/* Not a command-status IRQ; nothing to do here. */
		return;
	}

	mrq = h->mrq;
	has_data = !!(h->data);
	h->cmd = NULL;

	if (cmd->error || !has_data) {
		/* No data phase, or command failed: complete the request. */
		if (cmd->error && h->data) {
			enum dma_data_direction dir =
				(h->data->flags & MMC_DATA_READ) ?
				DMA_FROM_DEVICE : DMA_TO_DEVICE;

			if (h->dma_in_use) {
				dmaengine_terminate_async(h->dma_chan);
				dma_unmap_sg(h->dma_chan->device->dev,
					     h->data->sg, h->data->sg_len, dir);
				h->dma_in_use = false;
				h->dma_submitted = false;
			} else {
				/* PIO completion path (incl. use_dma=2 dry run
				 * where a desc was submit'd but never issued).
				 * pagefault_disable wrap: sg_miter_stop's
				 * WARN_ON_ONCE(!pagefault_disabled()) under
				 * SG_MITER_ATOMIC otherwise fires from IRQ ctx.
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
		mci_write(h, MCI_IRQENABLE_BASE, MCI_MASK0);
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
static void msm7x30_sdcc_reset_and_restore(struct msm7x30_sdcc *h)
{
	unsigned int id;
	u32 saved_clock = mci_read(h, MCI_CLOCK);
	int ret;

	if (!h->pcom_core_clk) {
		dev_warn_once(h->dev, "no PCOM core clk id; skipping reset\n");
		return;
	}

	dev_info(h->dev, "reset_and_restore: asserting RST_N for SDC clk id=%u (saved CLOCK=0x%08x PWR=0x%08x)\n",
		 h->pcom_core_clk, saved_clock, h->pwr);

	id = h->pcom_core_clk;
	ret = inline_pcom_call(PCOM_CLKCTL_RPC_RESET_ASSERT, &id, NULL);
	if (ret)
		dev_warn(h->dev, "PCOM RESET_ASSERT ret=%d\n", ret);
	udelay(20);
	id = h->pcom_core_clk;
	ret = inline_pcom_call(PCOM_CLKCTL_RPC_RESET_DEASSERT, &id, NULL);
	if (ret)
		dev_warn(h->dev, "PCOM RESET_DEASSERT ret=%d\n", ret);

	/* Restore power and clock; the reset cleared them. */
	mci_write(h, h->pwr, MCI_POWER);
	mci_write(h, saved_clock, MCI_CLOCK);
	mci_write(h, 0, MCI_DATACTRL);
	mci_write(h, 0, MCI_MASK1);
	mci_write(h, MCI_IRQENABLE_BASE, MCI_MASK0);
	mci_write(h, MCI_CLEAR_STATIC, MCI_CLEAR);

	dev_info(h->dev, "reset_and_restore: done, STATUS=0x%08x\n",
		 mci_read(h, MCI_STATUS));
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
	 * ACK'd via MCI_CLEAR. Without sufficient settle time between the
	 * ACK and the next IRQ servicing pass, the DPSM wedges -- no
	 * DATAEND, no error, just frozen at block 1.
	 *
	 * Either path below supplies the ~50 us of latency the DPSM needs:
	 * the debug=1 dev_info dispatch + four MMIO reads naturally take
	 * 50-100 us; the debug=0 udelay(50) substitutes a clean equivalent
	 * without flooding the log. Empirically tuned -- removing the
	 * latency entirely was the regression between build 236 and 244.
	 */
	if (msm7x30_sdcc_debug)
		dev_info(h->dev,
			 "handle_data: %s status=0x%08x FIFOCNT=%u MASK0=0x%08x DATALEN=%u DATACTRL=0x%08x xfer_remain=%u\n",
			 (data->flags & MMC_DATA_READ) ? "READ" : "WRITE",
			 status,
			 mci_read(h, MCI_FIFOCNT),
			 mci_read(h, MCI_MASK0),
			 mci_read(h, MCI_DATALENGTH),
			 mci_read(h, MCI_DATACTRL),
			 h->xfer_remain);
	else
		udelay(50);

	/* PIO drain only applies when DMA is NOT active; with DMA the
	 * ADM engine has been moving bytes asynchronously and h->xfer_remain
	 * isn't tracked. */
	if (!h->dma_in_use &&
	    (status & (MCI_STA_RXDATAAVLBL | MCI_STA_RXFIFOHALFFULL |
		      MCI_STA_TXFIFOHALFEMPTY)))
		msm7x30_sdcc_pio_drain(h);

	if (status & MCI_STA_DATATIMEOUT)
		data->error = -ETIMEDOUT;
	else if (status & MCI_STA_DATACRCFAIL)
		data->error = -EILSEQ;
	else if (status & (MCI_STA_TXUNDERRUN | MCI_STA_RXOVERRUN))
		data->error = -EIO;
	else if (status & MCI_STA_DATAEND)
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
		dir = (data->flags & MMC_DATA_READ) ? DMA_FROM_DEVICE :
		                                      DMA_TO_DEVICE;
		dma_unmap_sg(h->dma_chan->device->dev, data->sg,
			     data->sg_len, dir);
		if (!data->error)
			data->bytes_xfered = data->blksz * data->blocks;
		h->dma_submitted = false;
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
	h->data = NULL;
	h->mrq = NULL;
	mci_write(h, MCI_IRQENABLE_BASE, MCI_MASK0);
	mci_write(h, 0, MCI_DATACTRL);	/* disarm DPSM */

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

	if (mrq->stop) {
		/* Issue stop synchronously; mmc core may also queue one. */
		msm7x30_sdcc_start_cmd(h, mrq->stop);
		/* For brevity v1: defer completion to next cmd IRQ. */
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
		mask = mci_read(h, MCI_MASK0);
		status = mci_read(h, MCI_STATUS) & mask;
		if (!status)
			break;

		mci_write(h, status & MCI_CLEAR_STATIC, MCI_CLEAR);

		if (status & (MCI_STA_CMDRESPEND | MCI_STA_CMDSENT |
			      MCI_STA_CMDCRCFAIL | MCI_STA_CMDTIMEOUT))
			msm7x30_sdcc_handle_cmd(h, status);

		if (status & (MCI_STA_DATAEND | MCI_STA_DATATIMEOUT |
			      MCI_STA_DATACRCFAIL | MCI_STA_TXUNDERRUN |
			      MCI_STA_RXOVERRUN | MCI_STA_RXDATAAVLBL |
			      MCI_STA_RXFIFOHALFFULL |
			      MCI_STA_TXFIFOHALFEMPTY |
			      MCI_STA_PROGDONE))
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

	status = mci_read(h, MCI_STATUS);
	sticky = status & (MCI_STA_SDIOINTR | MCI_STA_PROGDONE);
	if (sticky) {
		mci_write(h, sticky, MCI_CLEAR);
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
};

/*
 * Per-instance pin mux tables matching downstream HTC kernel's
 * arch/arm/mach-msm/board-speedy-mmc.c:
 *   sdcard_on_gpio_table[]   (sdc4 / microSD)
 *   movinand_on_gpio_table[] (sdc2 / eMMC)
 * Encoded as 5 cells per pin: (gpio, alt-func, dir, pull, drive). dir
 * 1=OUT, pull {0=NONE,1=DOWN,2=UP,3=KEEPER}, drv {0..7 = 2..16 mA in
 * steps of 2}.
 *
 * The SDC controller cannot drive a CLK signal to the card if its CLK
 * pin is still in default GPIO func. The pinctrl framework path has
 * proved unreliable on this baseband (intermittent timeouts on the
 * critical CLK pin), so we replicate downstream's board-init pattern:
 * apply the table inline at probe time directly via the PCOM transport
 * with retries, before any other bring-up step. Matches what HBOOT's
 * predecessor kernel did and the modem CMM clearly services.
 */
struct sdc_pcom_pin {
	u8	gpio;
	u8	func;	/* 0=GPIO, 1=SDC alt-func, etc. */
	u8	dir;	/* 0=IN, 1=OUT */
	u8	pull;	/* 0=NONE, 1=DOWN, 2=UP, 3=KEEPER */
	u8	drv;	/* 0=2mA..7=16mA */
};

/*
 * PCOM_GPIO_CFG pull encoding (from htc-kernel-msm7x30 proc_comm.h):
 *   0 = NO_PULL, 1 = PULL_DOWN, 3 = PULL_UP. (2 is undefined.)
 * Speedy SDC4 CMD/DAT need PULL_UP so the open-drain lines idle high;
 * without it, when the card releases a line the controller samples 0
 * and every data block fails CRC over zeros.
 * Reference: htc-kernel-msm7x30 board-speedy-mmc.c:44-49
 */
static const struct sdc_pcom_pin sdc4_pcom_pins[] = {
	/* gpio, func, dir, pull, drv */
	{ 58, 1, 1, 0, 7 },	/* CLK,  out, no-pull, 16mA */
	{ 59, 1, 1, 3, 3 },	/* CMD,  out, pull-up, 8mA  */
	{ 60, 1, 1, 3, 3 },	/* DAT3 */
	{ 61, 1, 1, 3, 3 },	/* DAT2 */
	{ 62, 1, 1, 3, 3 },	/* DAT1 */
	{ 63, 1, 1, 3, 3 },	/* DAT0 */
};

static const struct sdc_pcom_pin sdc2_pcom_pins[] = {
	{ 64, 1, 1, 0, 3 },	/* CLK */
	{ 65, 1, 1, 0, 3 },	/* CMD */
	{ 66, 1, 1, 0, 3 },	/* DAT3 */
	{ 67, 1, 1, 0, 3 },	/* DAT2 */
	{ 68, 1, 1, 0, 3 },	/* DAT1 */
	{ 69, 1, 1, 0, 3 },	/* DAT0 */
	{ 115, 1, 1, 0, 3 },	/* DAT4 */
	{ 114, 1, 1, 0, 3 },	/* DAT5 */
	{ 113, 1, 1, 0, 3 },	/* DAT6 */
	{ 112, 1, 1, 0, 3 },	/* DAT7 */
};

static inline u32 pcom_gpio_cfg_word(const struct sdc_pcom_pin *p)
{
	return ((p->gpio & 0x3ff) << 4) |
	       ((p->func & 0xf)        ) |
	       ((p->dir  & 0x1)   << 14) |
	       ((p->pull & 0x3)   << 15) |
	       ((p->drv  & 0xf)   << 17);
}

static int msm7x30_sdcc_apply_pins(struct device *dev,
				   const struct sdc_pcom_pin *pins,
				   unsigned int npins)
{
	unsigned int i;
	int ret, fail = 0;

	dev_info(dev, "applying %u SDC pins via PCOM RPC 37\n", npins);
	for (i = 0; i < npins; i++) {
		u32 word = pcom_gpio_cfg_word(&pins[i]);
		u32 data = word;

		ret = inline_pcom_call(PCOM_RPC_GPIO_TLMM_CONFIG_EX, &data, NULL);
		/* Log AFTER the call so we don't perturb the tight poll
		 * inside it with intermediate printk timing. */
		if (ret) {
			dev_warn(dev,
				 "pin %u/%u (gpio=%u func=%u word=0x%08x): PCOM ret=%d\n",
				 i + 1, npins, pins[i].gpio, pins[i].func,
				 word, ret);
			fail++;
		} else {
			dev_info(dev,
				 "pin %u/%u (gpio=%u func=%u word=0x%08x): OK\n",
				 i + 1, npins, pins[i].gpio, pins[i].func,
				 word);
		}
		/* Yield between pins so other tasks (dropbear, USB
		 * housekeeping) get scheduler time even if the PCOM
		 * call took a long time to complete. */
		cond_resched();
	}
	if (fail)
		dev_warn(dev, "%d/%u SDC pins failed PCOM apply\n",
			 fail, npins);
	else
		dev_info(dev, "all %u SDC pins applied\n", npins);
	return fail ? -EIO : 0;
}

static int msm7x30_sdcc_pcom_pinmux(struct device *dev, u32 reg_base)
{
	switch (reg_base) {
	case 0xa0500000:	/* SDC2 / eMMC */
		return msm7x30_sdcc_apply_pins(dev, sdc2_pcom_pins,
					       ARRAY_SIZE(sdc2_pcom_pins));
	case 0xa3100000:	/* SDC4 / microSD (NOT 0xa0700000 -- separate cluster) */
		return msm7x30_sdcc_apply_pins(dev, sdc4_pcom_pins,
					       ARRAY_SIZE(sdc4_pcom_pins));
	default:
		dev_info(dev,
			 "no inline pin table for SDC @ 0x%08x; trusting HBOOT/pinctrl\n",
			 reg_base);
		return 0;
	}
}

/*
 * Inline PMIC vreg control via PCOM_VREG_SWITCH / PCOM_VREG_SET_LEVEL.
 * Mirrors downstream's vreg_get + vreg_set_level + vreg_enable pattern.
 * Downstream's speedy_sdslot_switchvdd does set_level(2900) + enable
 * before any MMC command goes to the card.
 *
 * Per-board vreg list, indexed by SDC reg base. Each entry carries the
 * PCOM vreg id and the voltage to set. NULL entry == no vreg needed
 * (e.g. eMMC powered from a fixed always-on rail).
 */
struct sdc_pcom_vreg {
	unsigned int	id;
	unsigned int	mv;
};

static const struct sdc_pcom_vreg sdc4_vreg = {
	.id = PCOM_VREG_GP10,
	.mv = 2900,
};

static int msm7x30_sdcc_pcom_vreg_enable(struct device *dev,
					 const struct sdc_pcom_vreg *v)
{
	unsigned int id, val;
	int ret;

	if (!v || !v->id)
		return 0;

	id = v->id;
	val = v->mv;
	ret = inline_pcom_call(PCOM_VREG_SET_LEVEL, &id, &val);
	dev_info(dev, "PCOM VREG_SET_LEVEL id=%u mv=%u -> ret=%d\n",
		 v->id, v->mv, ret);
	if (ret)
		return ret;
	cond_resched();

	id = v->id;
	val = 1;	/* enable */
	ret = inline_pcom_call(PCOM_VREG_SWITCH, &id, &val);
	dev_info(dev, "PCOM VREG_SWITCH id=%u enable=1 -> ret=%d\n",
		 v->id, ret);
	if (ret)
		return ret;
	cond_resched();

	/*
	 * SD spec requires VDD stable for at least 1 ms before first CMD
	 * goes to the card; some cards need more (250 ms is the spec
	 * cap). PCOM_VREG_SWITCH returns success when the modem has
	 * commanded the PMIC to enable the LDO, but doesn't wait for the
	 * rail to actually ramp. Sleep 100 ms here so the slot voltage is
	 * stable by the time mmc_rescan starts pushing commands.
	 */
	msleep(100);

	return 0;
}

static int msm7x30_sdcc_pcom_vreg_disable(struct device *dev,
					  const struct sdc_pcom_vreg *v)
{
	unsigned int id, val;
	int ret;

	if (!v || !v->id)
		return 0;

	id = v->id;
	val = 0;	/* disable */
	ret = inline_pcom_call(PCOM_VREG_SWITCH, &id, &val);
	dev_info(dev, "PCOM VREG_SWITCH id=%u enable=0 -> ret=%d\n",
		 v->id, ret);
	return ret;
}

static const struct sdc_pcom_vreg *msm7x30_sdcc_lookup_vreg(u32 reg_base)
{
	switch (reg_base) {
	case 0xa3100000:	/* SDC4 / microSD: gp10 */
		return &sdc4_vreg;
	default:
		return NULL;
	}
}

static int msm7x30_sdcc_pcom_power(struct device *dev, u32 reg_base)
{
	switch (reg_base) {
	case 0xa3100000:	/* SDC4 / microSD: gp10 */
		return msm7x30_sdcc_pcom_vreg_enable(dev, &sdc4_vreg);
	default:
		/* sdcc2/eMMC and others -- assumed fixed-rail powered, no
		 * vreg switching needed at probe. */
		return 0;
	}
}

static int msm7x30_sdcc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mmc_host *mmc;
	struct msm7x30_sdcc *h;
	int ret;

	/* Lazy-init the inline PCOM transport on first SDC probe. */
	ret = inline_pcom_init(dev);
	if (ret)
		return ret;

	mmc = mmc_alloc_host(sizeof(*h), dev);
	if (!mmc)
		return -ENOMEM;
	h = mmc_priv(mmc);
	h->mmc = mmc;
	h->dev = dev;
	spin_lock_init(&h->lock);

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
	 * Pin mux first, before clock enable. Downstream's board file
	 * config_gpio_table(sdcard_on_gpio_table) runs before
	 * msm_add_sdcc(); we replicate that order here. The PCOM
	 * transport handles retry / modem-busy backoff internally
	 * (see qcom_pcom_msm7x30 pcom_max_attempts). If the apply
	 * fails for some pins we still continue -- the aliveness
	 * check after clk_prepare_enable + MCI_PWR_UP will catch a
	 * truly dead controller and bail without an IRQ wedge.
	 */
	{
		struct resource res;

		if (of_address_to_resource(dev->of_node, 0, &res) == 0) {
			h->reg_base = res.start;
			msm7x30_sdcc_pcom_pinmux(dev, res.start);
			/* Power the card slot rail before issuing any MMC
			 * commands. Matches downstream's
			 * speedy_sdslot_switchvdd path -- vreg set_level
			 * then enable, before mmc_add_host triggers
			 * mmc_rescan -> set_ios(POWER_UP). */
			if (msm7x30_sdcc_pcom_power(dev, res.start) == 0 &&
			    msm7x30_sdcc_lookup_vreg(res.start))
				h->vreg_on = true;
		}
	}

	/*
	 * Inline clock control via direct PCOM calls -- downstream
	 * board-init pattern. Resolves the per-instance PCOM clock id
	 * from the platform reg base (same lookup as the pin mux), then:
	 *   1. PCOM_CLKCTL_RPC_SET_RATE on the core clock (mclk) at
	 *      400 kHz to match downstream msmsdcc_fmin-class init.
	 *   2. PCOM_CLKCTL_RPC_ENABLE on pclk first (AHB-side gate),
	 *      then on mclk (controller core clock).
	 * Skips the clk framework entirely; consumers of the modem-owned
	 * clocks via clk_get aren't getting registered here.
	 */
	{
		const struct {
			u32 reg;
			unsigned int core_id;
			unsigned int pclk_id;
		} sdc_clk_map[] = {
			{ 0xa0400000, PCOM_CLK_SDC1, PCOM_CLK_SDC1_P },
			{ 0xa0500000, PCOM_CLK_SDC2, PCOM_CLK_SDC2_P },
			{ 0xa3000000, PCOM_CLK_SDC3, PCOM_CLK_SDC3_P },
			{ 0xa3100000, PCOM_CLK_SDC4, PCOM_CLK_SDC4_P },
		};
		struct resource res;
		unsigned int core_id = 0, pclk_id = 0, i;
		unsigned int id, rate;

		if (of_address_to_resource(dev->of_node, 0, &res) == 0) {
			for (i = 0; i < ARRAY_SIZE(sdc_clk_map); i++) {
				if (sdc_clk_map[i].reg == res.start) {
					core_id = sdc_clk_map[i].core_id;
					pclk_id = sdc_clk_map[i].pclk_id;
					h->pcom_core_clk = core_id;
					h->pcom_pclk = pclk_id;
					break;
				}
			}
		}
		if (core_id) {
			id = core_id;
			rate = 400000;
			ret = inline_pcom_call(PCOM_CLKCTL_RPC_SET_RATE,
					     &id, &rate);
			dev_info(dev, "PCOM SET_RATE mclk id=%u rate=%u Hz -> ret=%d\n",
				 core_id, rate, ret);
			if (ret == -EPROBE_DEFER)
				goto err_free_host;
			if (ret)
				dev_warn(dev, "SET_RATE mclk: %d (continuing)\n",
					 ret);
			cond_resched();

			id = pclk_id;
			ret = inline_pcom_call(PCOM_CLKCTL_RPC_ENABLE, &id, NULL);
			dev_info(dev, "PCOM ENABLE pclk id=%u -> ret=%d\n",
				 pclk_id, ret);
			if (ret)
				dev_warn(dev, "ENABLE pclk: %d (continuing)\n",
					 ret);
			cond_resched();

			id = core_id;
			ret = inline_pcom_call(PCOM_CLKCTL_RPC_ENABLE, &id, NULL);
			dev_info(dev, "PCOM ENABLE mclk id=%u -> ret=%d\n",
				 core_id, ret);
			if (ret)
				dev_warn(dev, "ENABLE mclk: %d (continuing)\n",
					 ret);
		} else {
			dev_warn(dev, "no PCOM clock IDs for reg 0x%llx\n",
				 (u64)res.start);
		}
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
	mci_write(h, MCI_PWR_UP, MCI_POWER);
	if (mci_read(h, MCI_POWER) == 0) {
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

	mmc->ops = &msm7x30_sdcc_ops;
	mmc->f_min = max(h->mclk_rate / 256, 100000U);
	mmc->f_max = min(h->mclk_rate, 48000000U);
	mmc->ocr_avail = MMC_VDD_27_28 | MMC_VDD_28_29 | MMC_VDD_29_30 |
			 MMC_VDD_30_31 | MMC_VDD_31_32 | MMC_VDD_32_33 |
			 MMC_VDD_33_34 | MMC_VDD_34_35 | MMC_VDD_35_36;
	mmc->caps |= MMC_CAP_MMC_HIGHSPEED | MMC_CAP_SD_HIGHSPEED;
	mmc->max_segs = 32;
	mmc->max_seg_size = 65535;
	mmc->max_req_size = 512 * 4096;
	mmc->max_blk_size = 4096;
	mmc->max_blk_count = clamp(msm7x30_sdcc_max_blk, 1, 4096);

	/* Mask all IRQs, clear pending. */
	mci_write(h, 0, MCI_MASK0);
	mci_write(h, 0, MCI_MASK1);
	mci_write(h, MCI_CLEAR_STATIC, MCI_CLEAR);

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
		u32 status_before = mci_read(h, MCI_STATUS);
		u32 fifocnt_before = mci_read(h, MCI_FIFOCNT);
		unsigned int popped = 0, nonzero = 0;
		int i;

		mci_write(h, 0, MCI_DATACTRL);

		for (i = 0; i < 32; i++) {
			u32 cur = mci_read(h, MCI_STATUS);

			if (!(cur & MCI_STA_RXDATAAVLBL))
				break;
			if (mci_read(h, MCI_FIFO))
				nonzero++;
			popped++;
		}

		dev_info(dev,
			 "probe quiesce: STATUS 0x%08x -> 0x%08x  FIFOCNT %u -> %u  popped=%u (nonzero=%u)\n",
			 status_before, mci_read(h, MCI_STATUS),
			 fifocnt_before, mci_read(h, MCI_FIFOCNT),
			 popped, nonzero);
		mci_write(h, MCI_CLEAR_STATIC, MCI_CLEAR);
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

	/*
	 * DMA channel acquisition is LAZY -- deferred to first data-phase
	 * transfer in msm7x30_sdcc_dma_prep(). Probe does not call
	 * dma_request_chan, so the entire SDC command-only init path
	 * (CMD0/CMD52/CMD5/CMD8/CMD55/CMD41/CMD2/CMD3/CMD9/CMD7) runs
	 * without any DMA framework involvement. This sidesteps an
	 * empirically-observed wedge that previously appeared to be at
	 * CMD0 of mmc_sd_init_card's second pass but was actually masked
	 * by USB CDC stdout lag making the data phase look like the
	 * command phase.
	 */
	h->dma_chan = NULL;
	h->dma_tried = false;
	if (!msm7x30_sdcc_use_dma)
		dev_info(dev, "use_dma=0: DMA disabled, PIO only\n");
	else
		dev_info(dev, "DMA lazy-acquire on first data transfer\n");

	platform_set_drvdata(pdev, h);

	ret = mmc_add_host(mmc);
	if (ret) {
		dev_err(dev, "mmc_add_host failed: %d\n", ret);
		goto err_release_dma;
	}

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

	mmc_remove_host(h->mmc);
	mci_write(h, 0, MCI_MASK0);
	if (h->dma_chan) {
		dmaengine_terminate_sync(h->dma_chan);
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

MODULE_AUTHOR("Timothy Meade <zt.tmzt@gmail.com>");
MODULE_DESCRIPTION("Qualcomm MSM7x30 SDC host driver (PIO+DMA)");
MODULE_LICENSE("GPL");
/* No MODULE_SOFTDEP -- inline PCOM is self-contained. */
