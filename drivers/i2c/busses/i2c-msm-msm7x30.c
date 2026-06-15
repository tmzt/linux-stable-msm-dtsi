// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm legacy MSM I2C controller driver for MSM7x30.
 *
 * Ported from the downstream HTC MSM7x30 kernel
 * (drivers/i2c/busses/i2c-msm.c, "Copyright (C) 2007 Google, Inc." with later
 * additions from Code Aurora Forum, 2009). That driver targets the small,
 * pre-QUP I2C block found on MSM7x00A / MSM7x25 / MSM7x27 / MSM7x30, used on
 * MSM7x30 for the "PWB I2C" buses 0 and 1 (the QUP variant on MSM7x30 lives
 * separately at 0xA8300000 and is handled by i2c-qup-msm7x30.c).
 *
 * The register interface is a tiny five-register window
 * (WRITE_DATA / CLK_CTL / STATUS / READ_DATA / INTERFACE_SELECT) with a
 * one-byte-at-a-time FIFO driven from the single bus IRQ. Bit semantics
 * (write tags, status flags, the bus-active timing) are preserved verbatim
 * from the downstream driver; only the bus glue (platform_data -> OF,
 * ad-hoc clk_enable -> clk_prepare_enable, manual request_mem_region /
 * ioremap -> devm_ioremap_resource, etc.) has been modernised for mainline.
 *
 * Notable simplifications vs. downstream:
 *   - No wake_lock / is_suspended bookkeeping. The i2c core / runtime PM
 *     can be layered on later.
 *   - No msm_set_i2c_mux() bus-recovery path. The block does set up a
 *     GPIO bit-banged "9-clock recovery" sequence downstream, but it
 *     depends on TLMM register access we have routed through PCOM
 *     pinctrl; deferring until needed in practice.
 *   - No clock auto-gating timer. The core clock is prepared+enabled for
 *     the lifetime of the device.
 *   - i2c_add_adapter() instead of i2c_add_numbered_adapter() -- the bus
 *     number is allocated dynamically and consumers reference by phandle.
 *   - Single PCOM-mediated "core" clock; downstream's CLK_PCOM("i2c_clk")
 *     covers both gates on this block.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

/* Legacy MSM I2C registers */
enum {
	I2C_WRITE_DATA          = 0x00,
	I2C_CLK_CTL             = 0x04,
	I2C_STATUS              = 0x08,
	I2C_READ_DATA           = 0x0c,
	I2C_INTERFACE_SELECT    = 0x10,

	I2C_WRITE_DATA_DATA_BYTE            = 0xff,
	I2C_WRITE_DATA_ADDR_BYTE            = 1U << 8,
	I2C_WRITE_DATA_LAST_BYTE            = 1U << 9,

	I2C_CLK_CTL_FS_DIVIDER_VALUE        = 0xff,
	I2C_CLK_CTL_HS_DIVIDER_VALUE        = 7U << 8,

	I2C_STATUS_WR_BUFFER_FULL           = 1U << 0,
	I2C_STATUS_RD_BUFFER_FULL           = 1U << 1,
	I2C_STATUS_BUS_ERROR                = 1U << 2,
	I2C_STATUS_PACKET_NACKED            = 1U << 3,
	I2C_STATUS_ARB_LOST                 = 1U << 4,
	I2C_STATUS_INVALID_WRITE            = 1U << 5,
	I2C_STATUS_FAILED                   = 3U << 6,
	I2C_STATUS_BUS_ACTIVE               = 1U << 8,
	I2C_STATUS_BUS_MASTER               = 1U << 9,
	I2C_STATUS_ERROR_MASK               = 0xfc,

	I2C_INTERFACE_SELECT_INTF_SELECT    = 1U << 0,
	I2C_INTERFACE_SELECT_SCL            = 1U << 8,
	I2C_INTERFACE_SELECT_SDA            = 1U << 9,
};

struct msm_i2c_dev {
	struct device      *dev;
	void __iomem       *base;
	int                 irq;
	struct clk         *clk;
	struct i2c_adapter  adapter;

	/*
	 * Bus-recovery state. i2c-core's i2c_generic_scl_recovery() needs
	 * GPIO descriptors for SCL/SDA so it can bit-bang the 9-clock
	 * unstick pattern when a slave holds the bus. The pinctrl states
	 * let it switch SCL/SDA from i2c alt-func to GPIO and back.
	 */
	struct i2c_bus_recovery_info rinfo;
	struct gpio_desc            *scl_gpiod;
	struct gpio_desc            *sda_gpiod;
	struct pinctrl              *pctrl;
	struct pinctrl_state        *pins_default;
	struct pinctrl_state        *pins_gpio;

	spinlock_t          lock;

	struct i2c_msg     *msg;
	int                 rem;
	int                 pos;
	int                 cnt;
	int                 ret;
	bool                need_flush;
	int                 flush_cnt;
	struct completion  *complete;

	/* Diagnostic snapshot of the last completed transfer, used in the
	 * IRQ error path. Preserved verbatim from downstream. */
	int                 last_addr;
	int                 reg;
	int                 last_reg;
	int                 last_flag;

	u32                 clk_freq;
};

static void msm_i2c_write_delay(struct msm_i2c_dev *dev)
{
	/* If scl is still high we have >4us (for 100kbps) to write the data
	 * register before we risk hitting a bug where the controller releases
	 * scl too soon after driving sda low. Writing the data after the
	 * scheduled release time for scl also avoids the bug. */
	if (readl(dev->base + I2C_INTERFACE_SELECT) & I2C_INTERFACE_SELECT_SCL)
		return;
	udelay(6);
}

static bool msm_i2c_fill_write_buffer(struct msm_i2c_dev *dev)
{
	uint16_t val;

	if (dev->pos < 0) {
		val = I2C_WRITE_DATA_ADDR_BYTE | dev->msg->addr << 1;
		if (dev->msg->flags & I2C_M_RD)
			val |= 1;
		if (dev->rem == 1 && dev->msg->len == 0)
			val |= I2C_WRITE_DATA_LAST_BYTE;
		msm_i2c_write_delay(dev);
		writel(val, dev->base + I2C_WRITE_DATA);
		dev->pos++;
		return true;
	}

	if (dev->msg->flags & I2C_M_RD)
		return false;

	if (!dev->cnt)
		return false;

	/* Ready to take a byte */
	val = dev->msg->buf[dev->pos];
	if (dev->cnt == 1 && dev->rem == 1)
		val |= I2C_WRITE_DATA_LAST_BYTE;

	msm_i2c_write_delay(dev);
	writel(val, dev->base + I2C_WRITE_DATA);
	dev->pos++;
	dev->cnt--;
	return true;
}

static void msm_i2c_read_buffer(struct msm_i2c_dev *dev)
{
	/*
	 * There's something in the FIFO.
	 * Are we expecting data or flush crap?
	 */
	if ((dev->msg->flags & I2C_M_RD) && dev->pos >= 0 && dev->cnt) {
		switch (dev->cnt) {
		case 1:
			if (dev->pos != 0)
				break;
			dev->need_flush = true;
			fallthrough;
		case 2:
			writel(I2C_WRITE_DATA_LAST_BYTE,
			       dev->base + I2C_WRITE_DATA);
		}
		dev->msg->buf[dev->pos] = readl(dev->base + I2C_READ_DATA);
		dev->cnt--;
		dev->pos++;
	} else { /* FLUSH */
		if (dev->flush_cnt & 1) {
			/*
			 * Stop requests are sometimes ignored, but writing
			 * more than one request generates a write error.
			 */
			writel(I2C_WRITE_DATA_LAST_BYTE,
			       dev->base + I2C_WRITE_DATA);
		}
		readl(dev->base + I2C_READ_DATA);
		if (dev->need_flush)
			dev->need_flush = false;
		else
			dev->flush_cnt++;
	}
}

static void msm_i2c_interrupt_locked(struct msm_i2c_dev *dev)
{
	uint32_t status = readl(dev->base + I2C_STATUS);
	bool not_done = true;

	if (!dev->msg) {
		dev_err(dev->dev,
			"IRQ but nothing to do!, status %x\n", status);
		return;
	}
	if (status & I2C_STATUS_ERROR_MASK)
		goto out_err;

	if (!(status & I2C_STATUS_WR_BUFFER_FULL))
		not_done = msm_i2c_fill_write_buffer(dev);
	if (status & I2C_STATUS_RD_BUFFER_FULL)
		msm_i2c_read_buffer(dev);

	if (dev->pos >= 0 && dev->cnt == 0) {
		if (dev->rem > 1) {
			dev->rem--;
			dev->msg++;
			dev->pos = -1;
			dev->cnt = dev->msg->len;
		} else if (!not_done && !dev->need_flush)
			goto out_complete;
	}
	return;

out_err:
	dev_err(dev->dev,
		"error, status %x (%02X,%02X,%02X)(%02X,%02X,%02X)(cnt:%d,pos:%d)\n",
		status, dev->msg->addr, dev->reg, dev->msg->flags,
		dev->last_addr, dev->last_reg, dev->last_flag,
		dev->cnt, dev->pos);
	dev->ret = -EIO;
out_complete:
	complete(dev->complete);
}

static irqreturn_t msm_i2c_interrupt(int irq, void *devid)
{
	struct msm_i2c_dev *dev = devid;

	spin_lock(&dev->lock);
	msm_i2c_interrupt_locked(dev);
	spin_unlock(&dev->lock);

	return IRQ_HANDLED;
}

static int msm_i2c_poll_notbusy(struct msm_i2c_dev *dev, int warn)
{
	uint32_t retries = 0;

	while (retries != 200) {
		uint32_t status = readl(dev->base + I2C_STATUS);

		if (!(status & I2C_STATUS_BUS_ACTIVE)) {
			if (retries && warn)
				dev_warn(dev->dev,
					 "Warning bus was busy (%d)\n",
					 retries);
			return 0;
		}
		if (retries++ > 100)
			msleep(10);
	}
	dev_err(dev->dev, "Error waiting for notbusy\n");
	return -ETIMEDOUT;
}

static int msm_i2c_xfer(struct i2c_adapter *adap, struct i2c_msg msgs[],
			int num)
{
	DECLARE_COMPLETION_ONSTACK(complete);
	struct msm_i2c_dev *dev = i2c_get_adapdata(adap);
	int ret;
	long timeout;
	unsigned long flags;
	uint8_t slave_reg = -1;

	enable_irq(dev->irq);

	if (msgs->buf != NULL)
		slave_reg = msgs->buf[0];

	ret = msm_i2c_poll_notbusy(dev, 1);
	if (ret) {
		dev_err(dev->dev,
			"Still busy in starting xfer (%02X,%02X,%02X)(%02X,%02X,%02X)\n",
			msgs->addr, slave_reg, msgs->flags,
			dev->last_addr, dev->last_reg, dev->last_flag);
		/*
		 * Legacy MSM I2C doesn't auto-reset state after a NACK or
		 * timeout -- BUS_ACTIVE stays asserted indefinitely. Kick
		 * the i2c-core recovery (9 SCL pulses via gpio bit-bang)
		 * to unstick whatever slave is hanging on, then retry one
		 * more time. If recovery isn't wired up (no scl-/sda-gpios
		 * in DT) i2c_recover_bus is a no-op and we fall through to
		 * the original error path unchanged.
		 */
		if (adap->bus_recovery_info) {
			dev_info(dev->dev, "running bus recovery\n");
			i2c_recover_bus(adap);
			if (msm_i2c_poll_notbusy(dev, 0) == 0) {
				dev_info(dev->dev, "recovery cleared busy\n");
				goto post_recovery;
			}
		}
		goto err;
	}
post_recovery:

	spin_lock_irqsave(&dev->lock, flags);
	if (dev->flush_cnt) {
		dev_warn(dev->dev, "%d unrequested bytes read\n",
			 dev->flush_cnt);
	}
	dev->msg = msgs;
	dev->rem = num;
	dev->pos = -1;
	dev->ret = num;
	dev->need_flush = false;
	dev->flush_cnt = 0;
	dev->cnt = msgs->len;
	dev->reg = slave_reg;
	dev->complete = &complete;

	msm_i2c_interrupt_locked(dev);
	spin_unlock_irqrestore(&dev->lock, flags);

	/*
	 * Now that we've set up the xfer, the ISR will transfer the data
	 * and wake us up with dev->ret set if there was an error.
	 */
	timeout = wait_for_completion_timeout(&complete, HZ);
	if (msm_i2c_poll_notbusy(dev, 0))
		dev_err(dev->dev,
			"Still busy after xfer completion (%02X)\n",
			msgs->addr);

	spin_lock_irqsave(&dev->lock, flags);
	if (dev->flush_cnt) {
		dev_warn(dev->dev, "%d unrequested bytes read\n",
			 dev->flush_cnt);
	}
	ret = dev->ret;
	dev->last_addr = dev->msg->addr;
	dev->last_reg = dev->reg;
	dev->last_flag = dev->msg->flags;
	dev->complete = NULL;
	dev->msg = NULL;
	dev->rem = 0;
	dev->pos = 0;
	dev->ret = 0;
	dev->flush_cnt = 0;
	dev->cnt = 0;
	spin_unlock_irqrestore(&dev->lock, flags);

	if (!timeout) {
		dev_err(dev->dev, "Transaction timed out\n");
		ret = -ETIMEDOUT;
	}

	if (ret < 0)
		dev_err(dev->dev,
			"Error during data xfer (%d) (%02X,%02X,%02X)\n",
			ret, msgs->addr, dev->reg, msgs->flags);
err:
	disable_irq(dev->irq);
	return ret;
}

static u32 msm_i2c_func(struct i2c_adapter *adap)
{
	return I2C_FUNC_I2C | (I2C_FUNC_SMBUS_EMUL & ~I2C_FUNC_SMBUS_QUICK);
}

/*
 * Custom bus recovery, mirroring downstream msm_i2c_recover_bus_busy
 * exactly. i2c-core's stock i2c_generic_scl_recovery does only the
 * 9-SCL-pulse bit-bang via GPIO, which clears a stuck slave but does
 * NOT clear the legacy MSM I2C controller's own internal "I'm bus
 * master mid-transaction" state once it gets latched. To clear that
 * we have to:
 *   1. Switch pins to GPIO mode so the controller stops driving lines.
 *   2. Issue a WRITE_DATA poke with the LAST_BYTE tag so the controller
 *      thinks "ok, I finished my byte, drop bus master".
 *      - If WR_BUFFER_FULL: drain via WRITE_DATA_LAST_BYTE (no payload).
 *      - If BUS_MASTER (no buffer): poke LAST_BYTE | 0xff.
 *      - If RD_BUFFER_FULL: poke LAST_BYTE then read READ_DATA to
 *        drain the latched receive byte.
 *   3. 9 SCL pulses to unstick any slave that was clock-stretching.
 *   4. Switch pins back to I2C alt-func.
 *
 * The pinctrl pieces are pulled from the recovery_info we configured at
 * probe; if they aren't wired up this whole routine no-ops (returns 0).
 */
static int msm_i2c_recover_bus(struct i2c_adapter *adap)
{
	struct msm_i2c_dev *dev = i2c_get_adapdata(adap);
	u32 status;
	int i;

	if (!dev->scl_gpiod || !dev->sda_gpiod ||
	    IS_ERR_OR_NULL(dev->pctrl) ||
	    IS_ERR_OR_NULL(dev->pins_default) ||
	    IS_ERR_OR_NULL(dev->pins_gpio))
		return 0;

	status = readl(dev->base + I2C_STATUS);
	dev_info(dev->dev, "recover_bus: entry status=0x%08x\n", status);

	pinctrl_select_state(dev->pctrl, dev->pins_gpio);

	if (status & I2C_STATUS_RD_BUFFER_FULL) {
		writel(I2C_WRITE_DATA_LAST_BYTE, dev->base + I2C_WRITE_DATA);
		readl(dev->base + I2C_READ_DATA);
	} else if (status & I2C_STATUS_WR_BUFFER_FULL) {
		writel(I2C_WRITE_DATA_LAST_BYTE, dev->base + I2C_WRITE_DATA);
	} else if (status & I2C_STATUS_BUS_MASTER) {
		writel(I2C_WRITE_DATA_LAST_BYTE | 0xff,
		       dev->base + I2C_WRITE_DATA);
	}

	/* 9 SCL pulses via gpiod -- standard slave-unstick pattern. */
	for (i = 0; i < 9; i++) {
		gpiod_direction_output(dev->scl_gpiod, 0);
		udelay(5);
		gpiod_direction_input(dev->scl_gpiod);
		udelay(5);
	}

	pinctrl_select_state(dev->pctrl, dev->pins_default);

	status = readl(dev->base + I2C_STATUS);
	dev_info(dev->dev, "recover_bus: exit status=0x%08x\n", status);
	return 0;
}

static const struct i2c_algorithm msm_i2c_algo = {
	.master_xfer	= msm_i2c_xfer,
	.functionality	= msm_i2c_func,
};

static int msm_i2c_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct msm_i2c_dev *i2c;
	struct resource *mem;
	int irq;
	int fs_div;
	int hs_div;
	int i2c_clk;
	int clk_ctl;
	u32 clk_freq = 100000;
	int ret;

	i2c = devm_kzalloc(dev, sizeof(*i2c), GFP_KERNEL);
	if (!i2c)
		return -ENOMEM;

	i2c->dev = dev;

	mem = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!mem)
		return dev_err_probe(dev, -ENODEV, "no mem resource\n");
	i2c->base = devm_ioremap_resource(dev, mem);
	if (IS_ERR(i2c->base))
		return dev_err_probe(dev, PTR_ERR(i2c->base),
				     "failed to map I2C region\n");

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return dev_err_probe(dev, irq, "no IRQ\n");
	i2c->irq = irq;

	i2c->clk = devm_clk_get(dev, "core");
	if (IS_ERR(i2c->clk))
		return dev_err_probe(dev, PTR_ERR(i2c->clk),
				     "failed to get core clock\n");

	of_property_read_u32(np, "clock-frequency", &clk_freq);
	if (clk_freq < 100000 || clk_freq > 400000) {
		dev_warn(dev,
			 "clock-frequency %u out of range, clamping to 100000\n",
			 clk_freq);
		clk_freq = 100000;
	}
	i2c->clk_freq = clk_freq;

	spin_lock_init(&i2c->lock);

	ret = clk_prepare_enable(i2c->clk);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to enable core clock\n");

	/*
	 * Program the bus rate divider.  The block runs from a fixed 19.2 MHz
	 * input on this SoC; the formula matches downstream verbatim:
	 *   I2C_FS_CLK = I2C_CLK / (2 * (FS_DIVIDER_VALUE + 3))
	 *   I2C_HS_CLK = I2C_CLK / (3 * (HS_DIVIDER_VALUE + 1))
	 */
	i2c_clk = 19200000;
	fs_div = ((i2c_clk / clk_freq) / 2) - 3;
	hs_div = 3;
	clk_ctl = ((hs_div & 0x7) << 8) | (fs_div & 0xff);
	writel(clk_ctl, i2c->base + I2C_CLK_CTL);
	dev_dbg(dev, "clk_ctl %x, %d Hz\n",
		clk_ctl, i2c_clk / (2 * ((clk_ctl & 0xff) + 3)));

	platform_set_drvdata(pdev, i2c);

	i2c_set_adapdata(&i2c->adapter, i2c);
	i2c->adapter.algo = &msm_i2c_algo;
	i2c->adapter.dev.parent = dev;
	i2c->adapter.dev.of_node = np;
	strscpy(i2c->adapter.name, "MSM I2C adapter",
		sizeof(i2c->adapter.name));

	/*
	 * Bus recovery wiring. The SCL/SDA gpio descriptors and the two
	 * pinctrl states ("default" for i2c alt-func, "gpio" for the bit-
	 * bang sequence) are all optional -- if any are missing we don't
	 * advertise recovery_info and i2c-core just won't try to recover.
	 *
	 * When all parts are present, i2c-core's i2c_generic_scl_recovery
	 * does the standard "9 SCL pulses to unstick a stalled slave"
	 * pattern through our get_scl / set_scl / get_sda callbacks.
	 * We also try a one-shot recovery at probe to clear any state
	 * HBOOT may have left on the bus.
	 */
	i2c->scl_gpiod = devm_gpiod_get_optional(dev, "scl", GPIOD_OUT_HIGH);
	if (IS_ERR(i2c->scl_gpiod)) {
		ret = PTR_ERR(i2c->scl_gpiod);
		dev_err_probe(dev, ret, "scl-gpios lookup failed\n");
		goto err_clk_disable;
	}
	i2c->sda_gpiod = devm_gpiod_get_optional(dev, "sda", GPIOD_OUT_HIGH);
	if (IS_ERR(i2c->sda_gpiod)) {
		ret = PTR_ERR(i2c->sda_gpiod);
		dev_err_probe(dev, ret, "sda-gpios lookup failed\n");
		goto err_clk_disable;
	}
	i2c->pctrl = devm_pinctrl_get(dev);
	if (!IS_ERR(i2c->pctrl)) {
		i2c->pins_default = pinctrl_lookup_state(i2c->pctrl, "default");
		i2c->pins_gpio    = pinctrl_lookup_state(i2c->pctrl, "gpio");
	}
	if (i2c->scl_gpiod && i2c->sda_gpiod &&
	    !IS_ERR_OR_NULL(i2c->pctrl) &&
	    !IS_ERR_OR_NULL(i2c->pins_default) &&
	    !IS_ERR_OR_NULL(i2c->pins_gpio)) {
		i2c->rinfo.recover_bus  = msm_i2c_recover_bus;
		i2c->rinfo.scl_gpiod    = i2c->scl_gpiod;
		i2c->rinfo.sda_gpiod    = i2c->sda_gpiod;
		i2c->rinfo.pinctrl      = i2c->pctrl;
		i2c->rinfo.pins_default = i2c->pins_default;
		i2c->rinfo.pins_gpio    = i2c->pins_gpio;
		i2c->adapter.bus_recovery_info = &i2c->rinfo;
		dev_info(dev, "bus recovery enabled (scl-gpios + sda-gpios + pinctrl)\n");
	} else {
		dev_dbg(dev, "bus recovery disabled (missing dts wires)\n");
	}

	ret = devm_request_irq(dev, i2c->irq, msm_i2c_interrupt,
			       IRQF_TRIGGER_RISING, "msm_i2c", i2c);
	if (ret) {
		dev_err_probe(dev, ret, "request_irq failed\n");
		goto err_clk_disable;
	}
	disable_irq(i2c->irq);

	ret = i2c_add_adapter(&i2c->adapter);
	if (ret) {
		dev_err_probe(dev, ret, "i2c_add_adapter failed\n");
		goto err_clk_disable;
	}

	/*
	 * One-shot probe-time bus recovery if BUS_ACTIVE is stuck. HBOOT
	 * may have left a slave clock-stretching SCL low; without this
	 * the very first i2c_xfer times out with "Still busy in starting
	 * xfer". Recovery is a no-op if not configured above.
	 */
	if (i2c->adapter.bus_recovery_info) {
		u32 status = readl(i2c->base + I2C_STATUS);

		if (status & I2C_STATUS_BUS_ACTIVE) {
			dev_info(dev,
				 "probe: bus stuck at status=0x%08x, running recovery\n",
				 status);
			i2c_recover_bus(&i2c->adapter);
			dev_info(dev, "probe: post-recovery status=0x%08x\n",
				 readl(i2c->base + I2C_STATUS));
		}
	}

	return 0;

err_clk_disable:
	clk_disable_unprepare(i2c->clk);
	return ret;
}

static void msm_i2c_remove(struct platform_device *pdev)
{
	struct msm_i2c_dev *i2c = platform_get_drvdata(pdev);

	i2c_del_adapter(&i2c->adapter);
	clk_disable_unprepare(i2c->clk);
}

static const struct of_device_id msm_i2c_msm7x30_of_match[] = {
	{ .compatible = "qcom,i2c-msm7x30" },
	{ }
};
MODULE_DEVICE_TABLE(of, msm_i2c_msm7x30_of_match);

static struct platform_driver msm_i2c_msm7x30_driver = {
	.probe  = msm_i2c_probe,
	.remove = msm_i2c_remove,
	.driver = {
		.name           = "i2c-msm-msm7x30",
		.of_match_table = msm_i2c_msm7x30_of_match,
	},
};
module_platform_driver(msm_i2c_msm7x30_driver);

MODULE_AUTHOR("Code Aurora Forum");
MODULE_DESCRIPTION("Qualcomm legacy MSM I2C controller (MSM7x30)");
MODULE_LICENSE("GPL v2");
