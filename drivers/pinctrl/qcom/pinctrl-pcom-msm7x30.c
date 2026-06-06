// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm MSM7x30 PCOM-backed TLMM pinctrl provider.
 *
 * On MSM7x30 the TLMM mux / pull / drive-strength registers are owned
 * by the modem ARM9 firmware (AMSS) and not directly writable from the
 * apps CPU. Downstream HTC kernels work around this by packing each
 * pin's config into a 32-bit word with the PCOM_GPIO_CFG macro and
 * sending it via PCOM RPC ordinal 37 (PCOM_RPC_GPIO_TLMM_CONFIG_EX);
 * the modem then applies the config to TLMM_CFG on the apps' behalf.
 *
 * Pin config word layout (downstream proc_comm.h, mirrored here):
 *
 *   bits 0-3   : alt-function (0 = GPIO, 1..15 = SoC-defined)
 *   bits 4-13  : GPIO number  (0..1023)
 *   bit  14    : direction    (0 = input, 1 = output)
 *   bits 15-16 : pull         (0 = none, 1 = down, 3 = up; 2 reserved)
 *   bits 17-20 : drive str.   (0 = 2 mA .. 7 = 16 mA)
 *
 * NOTE: pull = 2 is reserved on this baseband -- downstream's
 * PCOM_GPIO_CFG macro does NOT use it for pull-up. Pull-up is 3.
 * (Earlier versions of this comment listed 2 = up / 3 = keeper, that
 * was wrong and the inline-PCOM path in msm7x30-sdcc using 3 for
 * pull-up was the source of truth.)
 *
 * Binding: each child node of the controller is one named pinctrl
 * group. The group's `qcom,pcom-pins` property carries 5 cells per
 * pin (gpio, func, dir, pull, drive) in the same encoding above.
 * Devices reference groups via `pinctrl-0 = <&group_label>;`.
 *
 * Failure policy: continue-on-failure. Each pin's PCOM call is logged
 * (warn on non-zero return) but the rest of the group still applies --
 * the modem CMM is partially stripped on at least one Speedy
 * firmware variant, so a single UNREGISTERED return shouldn't block
 * the whole group. The end-to-end test is whether the consumer device
 * comes alive after `.set_mux`, not whether every PCOM call succeeds.
 *
 * Copyright (C) 2026 Timothy Meade <zt.tmzt@gmail.com>
 */

#include <linux/device.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pinctrl/pinctrl.h>
#include <linux/pinctrl/pinmux.h>
#include <linux/pinctrl/pinconf-generic.h>
#include <linux/slab.h>
#include <linux/soc/qcom/pcom.h>

#define PCOM_TLMM_CELLS_PER_PIN	5

/*
 * Pack a (gpio, func, dir, pull, drv) tuple into the 32-bit word the
 * modem expects. Bit layout taken from downstream proc_comm.h's
 * PCOM_GPIO_CFG macro -- keep these in sync if it ever changes.
 */
static inline u32 pcom_gpio_cfg_pack(u32 gpio, u32 func, u32 dir,
				     u32 pull, u32 drv)
{
	return ((gpio & 0x3ff) << 4) |
	       ((func & 0xf)        ) |
	       ((dir  & 0x1)   << 14) |
	       ((pull & 0x3)   << 15) |
	       ((drv  & 0xf)   << 17);
}

struct pcom_tlmm_group {
	const char	*name;
	const u32	*cells;		/* points into devm-allocated array */
	unsigned int	npins;
};

struct pcom_tlmm {
	struct device		*dev;
	struct pinctrl_dev	*pctrl;
	struct pinctrl_desc	desc;

	struct pcom_tlmm_group	*groups;
	unsigned int		ngroups;

	/*
	 * Single dummy "function" -- our groups don't share function
	 * semantics in the usual sense (each pin in a group carries its
	 * own alt-function in the encoded cells), so we expose a single
	 * function that maps to every group. set_mux unpacks per-pin.
	 */
	const char		**group_names;	/* for the function's groups list */
};

#define FUNCTION_NAME	"pcom"

/* ---- pinctrl_ops -------------------------------------------------- */

static int pcom_tlmm_get_groups_count(struct pinctrl_dev *pctldev)
{
	struct pcom_tlmm *p = pinctrl_dev_get_drvdata(pctldev);

	return p->ngroups;
}

static const char *pcom_tlmm_get_group_name(struct pinctrl_dev *pctldev,
					    unsigned int selector)
{
	struct pcom_tlmm *p = pinctrl_dev_get_drvdata(pctldev);

	if (selector >= p->ngroups)
		return NULL;
	return p->groups[selector].name;
}

static int pcom_tlmm_get_group_pins(struct pinctrl_dev *pctldev,
				    unsigned int selector,
				    const unsigned int **pins,
				    unsigned int *npins)
{
	/*
	 * We don't enumerate a pin namespace -- the pinctrl framework's
	 * notion of "pins" assumes a fixed table per SoC, but PCOM lets
	 * us address any GPIO 0..1023 without registering each one. Tell
	 * the framework we have zero pins per group; .set_mux still gets
	 * the selector and reads the cells directly.
	 */
	*pins = NULL;
	*npins = 0;
	return 0;
}

static int pcom_tlmm_dt_node_to_map(struct pinctrl_dev *pctldev,
				    struct device_node *np,
				    struct pinctrl_map **map,
				    unsigned int *num_maps)
{
	struct pinctrl_map *new_map;

	new_map = kzalloc(sizeof(*new_map), GFP_KERNEL);
	if (!new_map)
		return -ENOMEM;

	new_map->type = PIN_MAP_TYPE_MUX_GROUP;
	new_map->data.mux.function = FUNCTION_NAME;
	new_map->data.mux.group = np->name;

	*map = new_map;
	*num_maps = 1;
	return 0;
}

static void pcom_tlmm_dt_free_map(struct pinctrl_dev *pctldev,
				  struct pinctrl_map *map,
				  unsigned int num_maps)
{
	kfree(map);
}

static const struct pinctrl_ops pcom_tlmm_pinctrl_ops = {
	.get_groups_count	= pcom_tlmm_get_groups_count,
	.get_group_name		= pcom_tlmm_get_group_name,
	.get_group_pins		= pcom_tlmm_get_group_pins,
	.dt_node_to_map		= pcom_tlmm_dt_node_to_map,
	.dt_free_map		= pcom_tlmm_dt_free_map,
};

/* ---- pinmux_ops --------------------------------------------------- */

static int pcom_tlmm_get_functions_count(struct pinctrl_dev *pctldev)
{
	return 1;
}

static const char *pcom_tlmm_get_function_name(struct pinctrl_dev *pctldev,
					       unsigned int selector)
{
	return selector == 0 ? FUNCTION_NAME : NULL;
}

static int pcom_tlmm_get_function_groups(struct pinctrl_dev *pctldev,
					 unsigned int selector,
					 const char * const **groups,
					 unsigned int * const num_groups)
{
	struct pcom_tlmm *p = pinctrl_dev_get_drvdata(pctldev);

	if (selector != 0)
		return -EINVAL;
	*groups = p->group_names;
	*num_groups = p->ngroups;
	return 0;
}

static int pcom_tlmm_set_mux(struct pinctrl_dev *pctldev,
			     unsigned int func_selector,
			     unsigned int group_selector)
{
	struct pcom_tlmm *p = pinctrl_dev_get_drvdata(pctldev);
	struct pcom_tlmm_group *g;
	unsigned int i;
	int ret, failures = 0;

	if (group_selector >= p->ngroups)
		return -EINVAL;
	g = &p->groups[group_selector];

	dev_info(p->dev, "applying group '%s' (%u pins) via PCOM RPC 37\n",
		 g->name, g->npins);

	for (i = 0; i < g->npins; i++) {
		const u32 *c = &g->cells[i * PCOM_TLMM_CELLS_PER_PIN];
		u32 word = pcom_gpio_cfg_pack(c[0], c[1], c[2], c[3], c[4]);
		u32 data = word;

		ret = qcom_pcom_call(PCOM_RPC_GPIO_TLMM_CONFIG_EX, &data, NULL);
		if (ret) {
			dev_warn(p->dev,
				 "  pin %u (gpio=%u func=%u dir=%u pull=%u drv=%u, word=0x%08x): PCOM ret=%d\n",
				 i, c[0], c[1], c[2], c[3], c[4], word, ret);
			failures++;
		} else {
			dev_dbg(p->dev,
				"  pin %u (gpio=%u func=%u dir=%u pull=%u drv=%u, word=0x%08x): OK\n",
				i, c[0], c[1], c[2], c[3], c[4], word);
		}
	}

	if (failures)
		dev_warn(p->dev,
			 "group '%s': %d/%u PCOM calls failed (continuing per policy)\n",
			 g->name, failures, g->npins);
	else
		dev_info(p->dev, "group '%s': all %u pins applied\n",
			 g->name, g->npins);

	return 0;	/* Continue-on-failure: never report failure to consumers. */
}

static const struct pinmux_ops pcom_tlmm_pinmux_ops = {
	.get_functions_count	= pcom_tlmm_get_functions_count,
	.get_function_name	= pcom_tlmm_get_function_name,
	.get_function_groups	= pcom_tlmm_get_function_groups,
	.set_mux		= pcom_tlmm_set_mux,
	.strict			= false,
};

/* ---- DT parsing + probe ------------------------------------------ */

static int pcom_tlmm_parse_groups(struct pcom_tlmm *p)
{
	struct device *dev = p->dev;
	struct device_node *parent = dev->of_node;
	struct device_node *child;
	unsigned int i = 0, n = 0;
	int ret;

	for_each_child_of_node(parent, child)
		n++;
	if (!n) {
		dev_err(dev, "no pinctrl group child nodes\n");
		return -EINVAL;
	}

	p->groups = devm_kcalloc(dev, n, sizeof(*p->groups), GFP_KERNEL);
	p->group_names = devm_kcalloc(dev, n, sizeof(*p->group_names),
				      GFP_KERNEL);
	if (!p->groups || !p->group_names)
		return -ENOMEM;

	for_each_child_of_node(parent, child) {
		struct pcom_tlmm_group *g = &p->groups[i];
		const __be32 *prop;
		int len;
		u32 *cells;
		unsigned int j, ncells;

		prop = of_get_property(child, "qcom,pcom-pins", &len);
		if (!prop || len <= 0 || (len % 4) != 0) {
			dev_warn(dev,
				 "group '%pOFn': missing/malformed qcom,pcom-pins -- skipping\n",
				 child);
			continue;
		}
		ncells = len / 4;
		if (ncells % PCOM_TLMM_CELLS_PER_PIN) {
			dev_warn(dev,
				 "group '%pOFn': %u cells not a multiple of %u (5 cells/pin) -- skipping\n",
				 child, ncells, PCOM_TLMM_CELLS_PER_PIN);
			continue;
		}

		cells = devm_kcalloc(dev, ncells, sizeof(*cells), GFP_KERNEL);
		if (!cells)
			return -ENOMEM;
		for (j = 0; j < ncells; j++)
			cells[j] = be32_to_cpu(prop[j]);

		g->name = devm_kstrdup(dev, child->name, GFP_KERNEL);
		g->cells = cells;
		g->npins = ncells / PCOM_TLMM_CELLS_PER_PIN;
		p->group_names[i] = g->name;
		i++;
		dev_info(dev, "registered group '%s' with %u pin(s)\n",
			 g->name, g->npins);
	}
	p->ngroups = i;

	ret = p->ngroups ? 0 : -EINVAL;
	return ret;
}

static int pcom_tlmm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pcom_tlmm *p;
	int ret;

	p = devm_kzalloc(dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	p->dev = dev;

	ret = pcom_tlmm_parse_groups(p);
	if (ret) {
		dev_err(dev, "failed to parse pinctrl groups: %d\n", ret);
		return ret;
	}

	p->desc.name		= dev_name(dev);
	p->desc.owner		= THIS_MODULE;
	p->desc.pctlops		= &pcom_tlmm_pinctrl_ops;
	p->desc.pmxops		= &pcom_tlmm_pinmux_ops;
	p->desc.npins		= 0;
	p->desc.pins		= NULL;

	p->pctrl = devm_pinctrl_register(dev, &p->desc, p);
	if (IS_ERR(p->pctrl))
		return dev_err_probe(dev, PTR_ERR(p->pctrl),
				     "pinctrl register\n");

	dev_info(dev, "ready: %u group(s) backed by PCOM RPC 37\n",
		 p->ngroups);
	return 0;
}

static const struct of_device_id pcom_tlmm_of_match[] = {
	{ .compatible = "qcom,pcom-tlmm-msm7x30" },
	{ }
};
MODULE_DEVICE_TABLE(of, pcom_tlmm_of_match);

static struct platform_driver pcom_tlmm_driver = {
	.probe	= pcom_tlmm_probe,
	.driver	= {
		.name		= "pcom-tlmm-msm7x30",
		.of_match_table	= pcom_tlmm_of_match,
	},
};
module_platform_driver(pcom_tlmm_driver);

MODULE_AUTHOR("Timothy Meade <zt.tmzt@gmail.com>");
MODULE_DESCRIPTION("Qualcomm MSM7x30 PCOM-backed TLMM pinctrl");
MODULE_LICENSE("GPL");
MODULE_SOFTDEP("pre: qcom-pcom-msm7x30");
