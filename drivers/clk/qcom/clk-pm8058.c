// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm PM8058 PMIC clock buffer driver.
 *
 * PM8058 exposes a small set of gated clock buffer outputs that route
 * an internal reference (typically the 32 kHz LPO or 19.2 MHz XO)
 * out to dedicated pads. The buffer cells are enabled individually
 * via SSBI register writes through the parent PM8058 mfd regmap.
 *
 * Used on MSM7x30 / HTC Speedy to gate the 32 kHz LPO routed to
 * BCM4329 LPO_IN via PM8058 GPIO 38 func2: the pinctrl side wires
 * the buffer output to the pad, this driver gates the buffer itself.
 * Without this gate enabled the pad is dark, the chip's PMU has no
 * sequencer clock, and any BCM4329 core-reset transition wedges the
 * backplane (we observed exactly this on sdccv7-199).
 *
 * Register layout per downstream BSP source for PM8058:
 *   CLK_BUF_A0  0x196
 *   CLK_BUF_A1  0x197
 *   CLK_BUF_A2  0x198
 *   CLK_BUF_D0  0x199
 *   CLK_BUF_D1  0x19a
 * Each register has bit 7 = output enable (active high); lower bits
 * are drive-strength / pull / mode and are left at PMIC defaults
 * (the kernel touches only the enable bit here).
 */

#include <linux/bitops.h>
#include <linux/clk-provider.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include <dt-bindings/clock/qcom,pm8058.h>

#define PM8058_CLK_BUF_ENABLE	BIT(7)

struct pm8058_clk_buf {
	struct clk_hw	hw;
	struct regmap	*regmap;
	u16		reg;
};

#define to_pm8058_clk_buf(_hw) container_of(_hw, struct pm8058_clk_buf, hw)

static int pm8058_clk_buf_prepare(struct clk_hw *hw)
{
	struct pm8058_clk_buf *buf = to_pm8058_clk_buf(hw);
	unsigned int before = 0xff, after = 0xff;
	int ret;

	/*
	 * Read-modify-write the enable bit only: regmap_update_bits with a
	 * single-bit mask preserves HBOOT's per-buffer configuration in the
	 * lower 7 bits (drive strength, source select, output buffer mode)
	 * untouched. Logging before/after lets us confirm the rmw lands
	 * cleanly and that nothing else inside the byte shifted.
	 */
	regmap_read(buf->regmap, buf->reg, &before);
	ret = regmap_update_bits(buf->regmap, buf->reg,
				 PM8058_CLK_BUF_ENABLE,
				 PM8058_CLK_BUF_ENABLE);
	regmap_read(buf->regmap, buf->reg, &after);
	pr_info("pm8058-clk: prepare reg=0x%03x HBOOT=0x%02x -> 0x%02x (rmw bit7, ret=%d)\n",
		buf->reg, before, after, ret);
	return ret;
}

static void pm8058_clk_buf_unprepare(struct clk_hw *hw)
{
	struct pm8058_clk_buf *buf = to_pm8058_clk_buf(hw);

	/* rmw: clear only bit 7, preserve HBOOT's lower-7-bit config. */
	regmap_update_bits(buf->regmap, buf->reg, PM8058_CLK_BUF_ENABLE, 0);
}

static int pm8058_clk_buf_is_prepared(struct clk_hw *hw)
{
	struct pm8058_clk_buf *buf = to_pm8058_clk_buf(hw);
	unsigned int val;
	int ret;

	ret = regmap_read(buf->regmap, buf->reg, &val);
	if (ret)
		return ret;

	return !!(val & PM8058_CLK_BUF_ENABLE);
}

static const struct clk_ops pm8058_clk_buf_ops = {
	.prepare	= pm8058_clk_buf_prepare,
	.unprepare	= pm8058_clk_buf_unprepare,
	.is_prepared	= pm8058_clk_buf_is_prepared,
};

struct pm8058_clk_desc {
	const char *name;
	u16 reg;
	unsigned long flags;
};

static const struct pm8058_clk_desc pm8058_clks[] = {
	/*
	 * CLK_BUF_A0 drives BCM4329 LPO_IN on MSM7x30 (HBOOT enables it
	 * during boot and the chip's PMU sequencer depends on continuous
	 * LPO presence). Mark CLK_IS_CRITICAL so the clk framework
	 * auto-prepares it at registration -- the framework holds the
	 * refcount, every consumer's clk_disable_unprepare becomes a no-op
	 * on the real bit-7 write, and HBOOT's enable state is preserved
	 * regardless of which consumer (if any) is bound to it.
	 *
	 * Other buffers (A1/A2/D0/D1) are left without CLK_IS_CRITICAL --
	 * CLK_IGNORE_UNUSED still preserves their HBOOT state through the
	 * unused-disable pass, but consumers (none in tree currently) can
	 * still toggle them dynamically if a use case comes up.
	 */
	[PM8058_CLK_BUF_A0] = { "pm8058_clk_buf_a0", 0x196, CLK_IS_CRITICAL },
	[PM8058_CLK_BUF_A1] = { "pm8058_clk_buf_a1", 0x197, 0 },
	[PM8058_CLK_BUF_A2] = { "pm8058_clk_buf_a2", 0x198, 0 },
	[PM8058_CLK_BUF_D0] = { "pm8058_clk_buf_d0", 0x199, 0 },
	[PM8058_CLK_BUF_D1] = { "pm8058_clk_buf_d1", 0x19a, 0 },
};

#define PM8058_NUM_CLKS ARRAY_SIZE(pm8058_clks)

struct pm8058_clk_data {
	struct pm8058_clk_buf bufs[PM8058_NUM_CLKS];
	struct clk_hw_onecell_data onecell;
};

static int pm8058_clk_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pm8058_clk_data *data;
	struct regmap *regmap;
	int i, ret;

	regmap = dev_get_regmap(dev->parent, NULL);
	if (!regmap)
		return dev_err_probe(dev, -ENODEV,
				     "parent PM8058 regmap not found\n");

	data = devm_kzalloc(dev,
			    struct_size(data, onecell.hws, PM8058_NUM_CLKS),
			    GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	data->onecell.num = PM8058_NUM_CLKS;

	for (i = 0; i < PM8058_NUM_CLKS; i++) {
		struct pm8058_clk_buf *buf = &data->bufs[i];
		struct clk_init_data init = {
			.name = pm8058_clks[i].name,
			.ops = &pm8058_clk_buf_ops,
			/*
			 * Don't let clk_unprepare_unused() turn off buffers
			 * that the kernel has no DT consumer for. HBOOT may
			 * have left a buffer enabled for a peripheral the
			 * kernel doesn't model (e.g. the modem-side USB PHY
			 * reference clock on MSM7x30 -- the UDC handoff
			 * depends on it). is_prepared reads the live bit, so
			 * without CLK_IGNORE_UNUSED the clk core sees a
			 * prepared-but-refcount-0 clock and unprepares it.
			 */
			.flags = CLK_IGNORE_UNUSED | pm8058_clks[i].flags,
		};

		buf->hw.init = &init;
		buf->regmap = regmap;
		buf->reg = pm8058_clks[i].reg;

		ret = devm_clk_hw_register(dev, &buf->hw);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to register %s\n",
					     init.name);

		data->onecell.hws[i] = &buf->hw;
	}

	ret = devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get,
					  &data->onecell);
	if (ret)
		return ret;

	for (i = 0; i < PM8058_NUM_CLKS; i++) {
		unsigned int v = 0xff;

		regmap_read(regmap, pm8058_clks[i].reg, &v);
		dev_info(dev, "%s reg=0x%03x HBOOT=0x%02x (enable bit %s)\n",
			 pm8058_clks[i].name, pm8058_clks[i].reg, v,
			 (v & PM8058_CLK_BUF_ENABLE) ? "set" : "clear");
	}

	return 0;
}

static const struct of_device_id pm8058_clk_of_match[] = {
	{ .compatible = "qcom,pm8058-clk" },
	{ }
};
MODULE_DEVICE_TABLE(of, pm8058_clk_of_match);

static struct platform_driver pm8058_clk_driver = {
	.probe = pm8058_clk_probe,
	.driver = {
		.name = "pm8058-clk",
		.of_match_table = pm8058_clk_of_match,
	},
};
module_platform_driver(pm8058_clk_driver);

MODULE_DESCRIPTION("Qualcomm PM8058 clock buffer driver");
MODULE_LICENSE("GPL");
