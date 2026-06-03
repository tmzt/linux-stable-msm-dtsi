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

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mmc/host.h>
#include <linux/mmc/mmc.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/soc/qcom/pcom.h>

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
#define  MCI_CLK_SELECTIN	BIT(14)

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
#define  MCI_DPSM_BLOCKSZ_SHIFT	4
#define  MCI_DPSM_BLOCKSZ_MASK	(0xf << 4)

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
#define  MCI_CLEAR_STATIC	(MCI_STA_CMDCRCFAIL | MCI_STA_DATACRCFAIL | \
				 MCI_STA_CMDTIMEOUT | MCI_STA_DATATIMEOUT | \
				 MCI_STA_TXUNDERRUN | MCI_STA_RXOVERRUN  | \
				 MCI_STA_CMDRESPEND | MCI_STA_CMDSENT    | \
				 MCI_STA_DATAEND    | MCI_STA_DATABLOCKEND)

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
				 MCI_STA_DATAEND)

/* PIO sub-mask used while data transfer is active. */
#define MCI_PIO_IRQMASK_TX	(MCI_STA_TXFIFOHALFEMPTY)
#define MCI_PIO_IRQMASK_RX	(MCI_STA_RXFIFOHALFFULL | MCI_STA_RXDATAAVLBL)

struct msm7x30_sdcc {
	struct device		*dev;
	void __iomem		*base;
	int			irq;
	struct clk		*mclk;
	struct clk		*pclk;
	unsigned int		mclk_rate;
	struct mmc_host		*mmc;

	spinlock_t		lock;	/* protects req_state below */
	struct mmc_request	*mrq;
	struct mmc_command	*cmd;
	struct mmc_data		*data;
	/* sg progress for PIO */
	struct sg_mapping_iter	sg_miter;
	unsigned int		xfer_remain;	/* bytes left to push/pull */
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
	u32 clk = MCI_CLK_ENABLE | MCI_CLK_FLOWENA;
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

	msm7x30_sdcc_set_clock(h, ios->clock);

	dev_info(h->dev,
		 "set_ios: pwr=%u clk=%u bw=%u -> POWER=0x%08x CLOCK=0x%08x STATUS=0x%08x\n",
		 ios->power_mode, ios->clock, ios->bus_width,
		 mci_read(h, MCI_POWER), mci_read(h, MCI_CLOCK),
		 mci_read(h, MCI_STATUS));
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

	while (*bytes_remain > 0) {
		status = mci_read(h, MCI_STATUS);
		if (!(status & MCI_STA_RXDATAAVLBL))
			break;
		if (!miter->length && !sg_miter_next(miter))
			break;
		while (miter->consumed < miter->length &&
		       *bytes_remain > 0 &&
		       (mci_read(h, MCI_STATUS) & MCI_STA_RXDATAAVLBL)) {
			u32 v = mci_read(h, MCI_FIFO);
			unsigned int chunk =
				min_t(unsigned, 4,
				      miter->length - miter->consumed);
			unsigned int chunk2 = min(chunk, *bytes_remain);

			memcpy(miter->addr + miter->consumed, &v, chunk2);
			miter->consumed += chunk2;
			*bytes_remain -= chunk2;
			copied += chunk2;
		}
	}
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
			mci_write(h, v, MCI_FIFO);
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
	if (mmc_cmd_type(cmd) == MMC_CMD_ADTC)
		c |= MCI_CPSM_DATCMD;
	if (cmd->flags & MMC_RSP_BUSY)
		c |= MCI_CPSM_PROGENA;
	return c;
}

static void msm7x30_sdcc_setup_data(struct msm7x30_sdcc *h, struct mmc_data *data)
{
	unsigned int sg_flags = SG_MITER_ATOMIC;
	u32 dctrl;
	int blksz_log2;

	h->data = data;
	h->xfer_remain = data->blksz * data->blocks;
	data->bytes_xfered = 0;

	sg_flags |= (data->flags & MMC_DATA_READ) ? SG_MITER_TO_SG :
						    SG_MITER_FROM_SG;
	sg_miter_start(&h->sg_miter, data->sg, data->sg_len, sg_flags);

	/* Timeout: 0xffffffff is "never", let MMC core's nsec value drive it. */
	mci_write(h, data->timeout_clks ? data->timeout_clks : 0xffffffff,
		  MCI_DATATIMER);
	mci_write(h, h->xfer_remain, MCI_DATALENGTH);

	blksz_log2 = ffs(data->blksz) - 1;
	dctrl = MCI_DPSM_ENABLE | MCI_DPSM_MODE_BLOCK |
		((blksz_log2 << MCI_DPSM_BLOCKSZ_SHIFT) & MCI_DPSM_BLOCKSZ_MASK);
	if (data->flags & MMC_DATA_READ)
		dctrl |= MCI_DPSM_DIRECTION;
	mci_write(h, dctrl, MCI_DATACTRL);
}

static void msm7x30_sdcc_start_cmd(struct msm7x30_sdcc *h, struct mmc_command *cmd)
{
	u32 c = msm7x30_sdcc_cpsm_flags(cmd);

	h->cmd = cmd;
	mci_write(h, cmd->arg, MCI_ARGUMENT);
	mci_write(h, c, MCI_COMMAND);

	dev_info(h->dev,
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

	msm7x30_sdcc_start_cmd(h, mrq->cmd);

	/* While data is active, unmask PIO half-fifo IRQs too. */
	if (mrq->data) {
		u32 m = MCI_IRQENABLE_BASE;

		m |= (mrq->data->flags & MMC_DATA_READ) ?
			MCI_PIO_IRQMASK_RX : MCI_PIO_IRQMASK_TX;
		mci_write(h, m, MCI_MASK0);
	} else {
		mci_write(h, MCI_IRQENABLE_BASE, MCI_MASK0);
	}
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
	} else if ((status & MCI_STA_CMDCRCFAIL) &&
		   (cmd->flags & MMC_RSP_CRC)) {
		cmd->error = -EILSEQ;
	} else if (status & (MCI_STA_CMDRESPEND | MCI_STA_CMDSENT)) {
		cmd->error = 0;
		if (cmd->flags & MMC_RSP_PRESENT) {
			cmd->resp[0] = mci_read(h, MCI_RESPONSE0);
			cmd->resp[1] = mci_read(h, MCI_RESPONSE1);
			cmd->resp[2] = mci_read(h, MCI_RESPONSE2);
			cmd->resp[3] = mci_read(h, MCI_RESPONSE3);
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
			sg_miter_stop(&h->sg_miter);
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

static void msm7x30_sdcc_handle_data(struct msm7x30_sdcc *h, u32 status)
{
	struct mmc_data *data = h->data;
	struct mmc_request *mrq;

	if (!data)
		return;

	if (status & (MCI_STA_RXDATAAVLBL | MCI_STA_RXFIFOHALFFULL |
		      MCI_STA_TXFIFOHALFEMPTY))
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

	/* Final drain on success to capture any straggler bytes. */
	if (!data->error && data->flags & MMC_DATA_READ)
		msm7x30_sdcc_pio_drain(h);

	sg_miter_stop(&h->sg_miter);
	if (!data->error)
		data->bytes_xfered = data->blksz * data->blocks - h->xfer_remain;

	mrq = h->mrq;
	h->data = NULL;
	h->mrq = NULL;
	mci_write(h, MCI_IRQENABLE_BASE, MCI_MASK0);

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
	u32 status;

	spin_lock(&h->lock);
	for (;;) {
		status = mci_read(h, MCI_STATUS);
		if (!(status & (MCI_STA_CMDRESPEND | MCI_STA_CMDSENT |
				MCI_STA_CMDCRCFAIL | MCI_STA_CMDTIMEOUT |
				MCI_STA_DATAEND | MCI_STA_DATATIMEOUT |
				MCI_STA_DATACRCFAIL | MCI_STA_TXUNDERRUN |
				MCI_STA_RXOVERRUN | MCI_STA_RXDATAAVLBL |
				MCI_STA_RXFIFOHALFFULL |
				MCI_STA_TXFIFOHALFEMPTY)))
			break;

		mci_write(h, status & MCI_CLEAR_STATIC, MCI_CLEAR);

		if (status & (MCI_STA_CMDRESPEND | MCI_STA_CMDSENT |
			      MCI_STA_CMDCRCFAIL | MCI_STA_CMDTIMEOUT))
			msm7x30_sdcc_handle_cmd(h, status);

		if (status & (MCI_STA_DATAEND | MCI_STA_DATATIMEOUT |
			      MCI_STA_DATACRCFAIL | MCI_STA_TXUNDERRUN |
			      MCI_STA_RXOVERRUN | MCI_STA_RXDATAAVLBL |
			      MCI_STA_RXFIFOHALFFULL |
			      MCI_STA_TXFIFOHALFEMPTY))
			msm7x30_sdcc_handle_data(h, status);
	}
	spin_unlock(&h->lock);
	return IRQ_HANDLED;
}

/* ---- Probe / remove ------------------------------------------------- */

static const struct mmc_host_ops msm7x30_sdcc_ops = {
	.request	= msm7x30_sdcc_request,
	.set_ios	= msm7x30_sdcc_set_ios,
	.get_cd		= msm7x30_sdcc_get_cd,
};

static int msm7x30_sdcc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mmc_host *mmc;
	struct msm7x30_sdcc *h;
	int ret;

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

	h->mclk = devm_clk_get(dev, "mclk");
	if (IS_ERR(h->mclk)) {
		ret = dev_err_probe(dev, PTR_ERR(h->mclk),
				    "failed to get mclk\n");
		goto err_free_host;
	}
	h->pclk = devm_clk_get(dev, "apb_pclk");
	if (IS_ERR(h->pclk)) {
		ret = dev_err_probe(dev, PTR_ERR(h->pclk),
				    "failed to get apb_pclk\n");
		goto err_free_host;
	}

	ret = clk_prepare_enable(h->pclk);
	if (ret)
		goto err_free_host;
	ret = clk_prepare_enable(h->mclk);
	if (ret)
		goto err_disable_pclk;

	/*
	 * SDC core clock on Speedy is modem-owned (SH2_OWN_ROW1 BIT(25)=0
	 * after HBOOT) -- local SDC{n}_NS writes from the apps side are
	 * silently dropped by the modem arbiter. Ask the modem to set a
	 * rate and enable the core clock via PCOM RPC. The AHB gate
	 * (SDCn_P_CLK) at GLBL_CLK_ENA_2 we can write locally and
	 * gcc-msm7x30's branch clock already does that for us; trying to
	 * PCOM-enable it too gets a no-reply timeout from the modem
	 * (probably because it considers the gate already on per HBOOT).
	 */
	{
		const struct {
			u32 reg;
			unsigned int inst;
			unsigned int core_id;
		} sdc_map[] = {
			{ 0xa0400000, 1, PCOM_CLK_SDC1 },
			{ 0xa0500000, 2, PCOM_CLK_SDC2 },
			{ 0xa0600000, 3, PCOM_CLK_SDC3 },
			{ 0xa0700000, 4, PCOM_CLK_SDC4 },
		};
		struct resource res;
		unsigned int core_id = 0, inst = 0, i;

		if (of_address_to_resource(dev->of_node, 0, &res) == 0) {
			for (i = 0; i < ARRAY_SIZE(sdc_map); i++) {
				if (sdc_map[i].reg == res.start) {
					inst = sdc_map[i].inst;
					core_id = sdc_map[i].core_id;
					break;
				}
			}
		}
		if (core_id) {
			unsigned int id = core_id;
			unsigned int rate = 400000;
			unsigned int ver_d1 = 0, ver_d2 = 0;

			dev_info(dev,
				 "pre-PCOM (SDC%u): POWER=0x%08x CLOCK=0x%08x STATUS=0x%08x\n",
				 inst, mci_read(h, MCI_POWER),
				 mci_read(h, MCI_CLOCK),
				 mci_read(h, MCI_STATUS));

			/* Sanity check: which modem firmware are we talking
			 * to? PCOM_GET_MODEM_VERSION should return a build
			 * id in data1/data2. If this comes back zero or
			 * times out, every other PCOM call is suspect. */
			ret = qcom_pcom_call(PCOM_GET_MODEM_VERSION,
					     &ver_d1, &ver_d2);
			dev_info(dev,
				 "PCOM_GET_MODEM_VERSION -> ret=%d d1=0x%08x d2=0x%08x\n",
				 ret, ver_d1, ver_d2);

			/* Try the original CLKCTL_RPC path first. */
			id = core_id;
			dev_info(dev, "PCOM SET_RATE (CLKCTL) SDC%u id=%u rate=%u Hz...\n",
				 inst, id, rate);
			ret = qcom_pcom_call(PCOM_CLKCTL_RPC_SET_RATE,
					     &id, &rate);
			if (ret == -EPROBE_DEFER) {
				dev_info(dev,
					 "PCOM not up yet, deferring probe\n");
				goto err_disable_mclk;
			}
			if (ret)
				dev_warn(dev,
					 "PCOM SET_RATE SDC%u failed: %d\n",
					 inst, ret);

			id = core_id;
			dev_info(dev, "PCOM ENABLE (CLKCTL) SDC%u id=%u...\n",
				 inst, id);
			ret = qcom_pcom_call(PCOM_CLKCTL_RPC_ENABLE,
					     &id, NULL);
			if (ret)
				dev_warn(dev,
					 "PCOM ENABLE SDC%u failed: %d\n",
					 inst, ret);

			/* Also try the REGIME_SEC variant -- this is the
			 * 7x30 era "block subsystem" enable, distinct from
			 * the older CLKCTL family. If CLKCTL is a no-op on
			 * this firmware, REGIME_SEC may be what actually
			 * drives the SDC hardware. */
			id = core_id;
			dev_info(dev, "PCOM ENABLE (REGIME_SEC) SDC%u id=%u...\n",
				 inst, id);
			ret = qcom_pcom_call(PCOM_CLK_REGIME_SEC_ENABLE,
					     &id, NULL);
			dev_info(dev,
				 "PCOM REGIME_SEC_ENABLE -> ret=%d\n", ret);

			/* IS_ON query -- ask modem whether it thinks the
			 * clock is currently on. */
			id = core_id;
			ver_d1 = 0;
			ret = qcom_pcom_call(PCOM_CLK_REGIME_SEC_IS_ON,
					     &id, &ver_d1);
			dev_info(dev,
				 "PCOM REGIME_SEC_IS_ON -> ret=%d state=0x%x\n",
				 ret, ver_d1);

			dev_info(dev,
				 "post-PCOM (SDC%u): POWER=0x%08x CLOCK=0x%08x STATUS=0x%08x\n",
				 inst, mci_read(h, MCI_POWER),
				 mci_read(h, MCI_CLOCK),
				 mci_read(h, MCI_STATUS));

			/* Diag: peek at the GCC clock-control registers to
			 * see whether the modem actually toggled anything
			 * in response to our PCOM calls. SDC2_NS BIT(9) is
			 * the branch enable for SDC2_CLK; GLBL_CLK_ENA_2
			 * BIT(8) is SDC2_P (we wrote that locally via the
			 * gcc-msm7x30 branch). */
			{
				void __iomem *gcc = ioremap(0xaba01000, 0x1000);

				if (gcc) {
					u32 sdc_ns_off = 0x00a4 + (inst - 1) * 8;
					u32 sdc_ns = readl_relaxed(gcc + sdc_ns_off);
					u32 glbl2  = readl_relaxed(gcc + 0x03c0);
					u32 own1   = readl_relaxed(gcc + 0x041c);

					dev_info(dev,
						 "post-PCOM (SDC%u) GCC: NS@0x%03x=0x%08x GLBL2=0x%08x OWN_ROW1=0x%08x\n",
						 inst, sdc_ns_off, sdc_ns,
						 glbl2, own1);
					iounmap(gcc);
				}
			}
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
		goto err_disable_mclk;
	}

	h->mclk_rate = clk_get_rate(h->mclk);
	if (!h->mclk_rate) {
		/*
		 * Fixed-clock DT may report 0 rate. Fall back to the
		 * msm7x30 sdc_mclk nominal rate so we have something
		 * sane to divide for set_ios.
		 */
		h->mclk_rate = 48000000;
		dev_info(dev, "mclk reports 0 Hz, assuming %u Hz\n",
			 h->mclk_rate);
	}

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
	mmc->max_blk_count = 4096;

	/* Mask all IRQs, clear pending. */
	mci_write(h, 0, MCI_MASK0);
	mci_write(h, MCI_CLEAR_STATIC, MCI_CLEAR);

	ret = devm_request_irq(dev, h->irq, msm7x30_sdcc_irq, 0,
			       dev_name(dev), h);
	if (ret) {
		dev_err(dev, "request_irq failed: %d\n", ret);
		goto err_disable_mclk;
	}

	platform_set_drvdata(pdev, h);

	ret = mmc_add_host(mmc);
	if (ret) {
		dev_err(dev, "mmc_add_host failed: %d\n", ret);
		goto err_disable_mclk;
	}

	dev_info(dev, "msm7x30-sdcc registered, mclk=%u Hz, irq=%d (PIO)\n",
		 h->mclk_rate, h->irq);
	return 0;

err_disable_mclk:
	clk_disable_unprepare(h->mclk);
err_disable_pclk:
	clk_disable_unprepare(h->pclk);
err_free_host:
	mmc_free_host(mmc);
	return ret;
}

static void msm7x30_sdcc_remove(struct platform_device *pdev)
{
	struct msm7x30_sdcc *h = platform_get_drvdata(pdev);

	mmc_remove_host(h->mmc);
	mci_write(h, 0, MCI_MASK0);
	clk_disable_unprepare(h->mclk);
	clk_disable_unprepare(h->pclk);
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
MODULE_DESCRIPTION("Qualcomm MSM7x30 SDC host driver (PIO)");
MODULE_LICENSE("GPL");
MODULE_SOFTDEP("pre: qcom-pcom-msm7x30");
