// SPDX-License-Identifier: GPL-2.0
/*
 * Qualcomm MSM7x30 HSUSB PHY driver.
 *
 * MSM7x30 owns the apps half of the USB HS controller (ChipIdea HDRC at
 * 0xA3600000) but the actual ULPI transceiver is on the modem side of the
 * fence -- the apps processor has no direct ULPI register access. Bringing
 * the PHY out of reset and configuring its signalling is done by an RPC
 * service the modem advertises:
 *
 *   HSUSB_API  prog=0x30000064  vers=0x00010001 or 0x00010002
 *     procedure 2 = init_phy
 *     procedure 6 = vbus_pwr_up
 *     procedure 7 = vbus_pwr_down
 *
 * The procedure-2 (init_phy) call takes no arguments and produces a
 * void reply on success. Downstream calls it once during USB controller
 * probe via msm_hsusb_phy_reset() and that's enough for the chipidea
 * controller to enumerate the cable.
 *
 * We expose a single generic-PHY instance bound by DT (compatible
 * "qcom,msm7x30-hsusb-phy"). The ChipIdea glue (ci_hdrc_msm7x30) gets
 * the phy through the phys= reference on the usb0 node and calls our
 * .init via phy_init() before .power_on. We do the RPC there.
 *
 * Copyright (C) 2026 Timothy Meade <zt.tmzt@gmail.com>
 */

#include <linux/module.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>

/*
 * Forward declarations for the two AF_QCONCRPC entry points we depend on.
 * The full header lives at net/qconcrpc/qconcrpc.h; pulling it in from a
 * driver/ file would be a layering violation, and there is no uapi/linux/
 * surface for this kernel-internal RPC client yet. Kept narrow on purpose
 * so the dependency is visible at the top of the file.
 */
int qconcrpc_kcall(u32 prog, u32 vers, u32 proc,
		   const void *args, size_t args_len,
		   void *reply, size_t reply_cap,
		   size_t *reply_actual,
		   unsigned int timeout_ms);
bool qconcrpc_transport_ready(void);

#define HSUSB_API_PROG		0x30000064u
/* Both v1 and v2 export init_phy at proc=2. Try v2 first (newer modems),
 * fall back to v1 if the modem doesn't advertise v2. */
#define HSUSB_API_VERS_V2	0x00010002u
#define HSUSB_API_VERS_V1	0x00010001u
#define HSUSB_PROC_INIT_PHY	2u

#define MSM7X30_HSUSB_RPC_TIMEOUT_MS	500u

struct msm7x30_hsusb_phy {
	struct device *dev;
	struct phy *phy;
};

static int msm7x30_hsusb_call_init_phy(struct device *dev)
{
	int ret;

	dev_info(dev, "msm7x30-hsusb-phy: calling HSUSB_API init_phy (prog=0x%08x vers=0x%08x)\n",
		 HSUSB_API_PROG, HSUSB_API_VERS_V2);
	ret = qconcrpc_kcall(HSUSB_API_PROG, HSUSB_API_VERS_V2,
			     HSUSB_PROC_INIT_PHY,
			     NULL, 0, NULL, 0, NULL,
			     MSM7X30_HSUSB_RPC_TIMEOUT_MS);
	if (ret == -ENOENT) {
		dev_info(dev, "msm7x30-hsusb-phy: vers=0x%08x not advertised, retrying with vers=0x%08x\n",
			 HSUSB_API_VERS_V2, HSUSB_API_VERS_V1);
		ret = qconcrpc_kcall(HSUSB_API_PROG, HSUSB_API_VERS_V1,
				     HSUSB_PROC_INIT_PHY,
				     NULL, 0, NULL, 0, NULL,
				     MSM7X30_HSUSB_RPC_TIMEOUT_MS);
	}
	if (ret) {
		dev_err(dev, "msm7x30-hsusb-phy: HSUSB_API init_phy failed: %d\n",
			ret);
		return ret;
	}
	dev_info(dev, "msm7x30-hsusb-phy: HSUSB_API init_phy ok\n");
	return 0;
}

static int msm7x30_hsusb_phy_init(struct phy *phy)
{
	struct msm7x30_hsusb_phy *p = phy_get_drvdata(phy);
	bool ready;
	int ret;

	ready = qconcrpc_transport_ready();
	dev_info(p->dev, "msm7x30-hsusb-phy: .init entry, transport_ready=%d\n",
		 ready);
	if (!ready) {
		/*
		 * If the modem's RPC transport hasn't come up yet (we boot
		 * before RPCCALL probes, in principle), defer. The chipidea
		 * core retries phy_init via deferred-probe when something
		 * else completes successfully.
		 */
		dev_info(p->dev, "msm7x30-hsusb-phy: .init -> EPROBE_DEFER\n");
		return -EPROBE_DEFER;
	}

	ret = msm7x30_hsusb_call_init_phy(p->dev);
	dev_info(p->dev, "msm7x30-hsusb-phy: .init returns %d\n", ret);
	return ret;
}

static int msm7x30_hsusb_phy_power_on(struct phy *phy)
{
	struct msm7x30_hsusb_phy *p = phy_get_drvdata(phy);

	/* HBOOT already brought USB clocks/rails up; init_phy in .init is
	 * enough to make the controller enumerate. Leave power_on as a
	 * no-op until we wire vbus_pwr_up (HSUSB_API proc=6) for runtime
	 * cable detection. */
	dev_info(p->dev, "msm7x30-hsusb-phy: .power_on (no-op)\n");
	return 0;
}

static int msm7x30_hsusb_phy_power_off(struct phy *phy)
{
	struct msm7x30_hsusb_phy *p = phy_get_drvdata(phy);

	dev_info(p->dev, "msm7x30-hsusb-phy: .power_off (no-op)\n");
	return 0;
}

static const struct phy_ops msm7x30_hsusb_phy_ops = {
	.init		= msm7x30_hsusb_phy_init,
	.power_on	= msm7x30_hsusb_phy_power_on,
	.power_off	= msm7x30_hsusb_phy_power_off,
	.owner		= THIS_MODULE,
};

static int msm7x30_hsusb_phy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct msm7x30_hsusb_phy *p;
	struct phy_provider *provider;

	p = devm_kzalloc(dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	p->dev = dev;

	p->phy = devm_phy_create(dev, dev->of_node, &msm7x30_hsusb_phy_ops);
	if (IS_ERR(p->phy))
		return dev_err_probe(dev, PTR_ERR(p->phy),
				     "devm_phy_create failed\n");
	phy_set_drvdata(p->phy, p);

	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);
	if (IS_ERR(provider))
		return dev_err_probe(dev, PTR_ERR(provider),
				     "devm_of_phy_provider_register failed\n");

	dev_info(dev, "msm7x30-hsusb-phy: registered (will RPC HSUSB_API init_phy on phy_init)\n");
	return 0;
}

static const struct of_device_id msm7x30_hsusb_phy_of_match[] = {
	{ .compatible = "qcom,msm7x30-hsusb-phy" },
	{ }
};
MODULE_DEVICE_TABLE(of, msm7x30_hsusb_phy_of_match);

static struct platform_driver msm7x30_hsusb_phy_driver = {
	.probe	= msm7x30_hsusb_phy_probe,
	.driver = {
		.name		= "msm7x30-hsusb-phy",
		.of_match_table	= msm7x30_hsusb_phy_of_match,
	},
};
module_platform_driver(msm7x30_hsusb_phy_driver);

MODULE_AUTHOR("Timothy Meade <zt.tmzt@gmail.com>");
MODULE_DESCRIPTION("Qualcomm MSM7x30 HSUSB PHY (modem RPC init_phy)");
MODULE_LICENSE("GPL");
