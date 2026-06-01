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

#include <linux/delay.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/qconcrpc.h>

#define HSUSB_API_PROG		0x30000064u
/* Both v1 and v2 export init_phy at proc=2. Try v2 first (newer modems),
 * fall back to v1 if the modem doesn't advertise v2. */
#define HSUSB_API_VERS_V2	0x00010002u
#define HSUSB_API_VERS_V1	0x00010001u
#define HSUSB_PROC_INIT_PHY	2u

#define MSM7X30_HSUSB_RPC_TIMEOUT_MS	500u
/*
 * Empirically the modem's init_phy reply comes back before the PHY +
 * VREG_USB are actually fully settled. A short guard window catches
 * that race; cold-boot retry below catches any leftover failures.
 *
 *   <20 ms (10 ms tried): host saw "short read" / BOS descriptor
 *           failures (PHY hadn't fully come up before chipidea
 *           pulled D+).
 *    15 ms: clean since the apps-side early USBCMD.RST disconnect
 *           landed -- chipidea starts gadget bring-up later, so the
 *           PHY has more wall time after init_phy regardless.
 *    30 ms: previous conservative value.
 *
 * Bumping down from 30 -> 15. Retry below catches anything that
 * regresses.
 */
#define MSM7X30_HSUSB_PHY_SETTLE_MS	15u
#define MSM7X30_HSUSB_PHY_RETRY_MS	20u

struct msm7x30_hsusb_phy {
	struct device *dev;
	struct phy *phy;
	/* qconcrpc_device for the modem-side HSUSB_API service. Acquired at
	 * platform probe time via qconcrpc_device_get() (returns NULL ->
	 * -EPROBE_DEFER until the modem advertises the service); released
	 * automatically through devm cleanup. */
	struct qconcrpc_device *qd;
};

static int msm7x30_hsusb_call_init_phy(struct msm7x30_hsusb_phy *p)
{
	ktime_t t0 = ktime_get();
	s64 us_rpc, us_total;
	int ret;

	ret = qconcrpc_call(p->qd, HSUSB_PROC_INIT_PHY,
			    NULL, 0, NULL, 0, NULL,
			    MSM7X30_HSUSB_RPC_TIMEOUT_MS);
	us_rpc = ktime_us_delta(ktime_get(), t0);
	if (ret) {
		dev_err(p->dev,
			"msm7x30-hsusb-phy: HSUSB_API init_phy failed after %lld us: %d\n",
			us_rpc, ret);
		return ret;
	}
	msleep(MSM7X30_HSUSB_PHY_SETTLE_MS);
	us_total = ktime_us_delta(ktime_get(), t0);
	dev_info(p->dev,
		 "msm7x30-hsusb-phy: HSUSB_API init_phy ok at t=%llu ms (rpc=%lld us, +settle=%u ms, total=%lld us)\n",
		 ktime_to_ms(ktime_get_boottime()),
		 us_rpc, MSM7X30_HSUSB_PHY_SETTLE_MS, us_total);
	return 0;
}

/* Cold-boot retry wrapper: try once, on failure or on first cold boot
 * give it another shot after a longer delay so the modem-side state
 * machine can resync. */
static int msm7x30_hsusb_call_init_phy_retry(struct msm7x30_hsusb_phy *p)
{
	int ret = msm7x30_hsusb_call_init_phy(p);

	if (ret) {
		dev_warn(p->dev,
			 "msm7x30-hsusb-phy: init_phy retry after %u ms\n",
			 MSM7X30_HSUSB_PHY_RETRY_MS);
		msleep(MSM7X30_HSUSB_PHY_RETRY_MS);
		ret = msm7x30_hsusb_call_init_phy(p);
	}
	return ret;
}

static int msm7x30_hsusb_phy_init(struct phy *phy)
{
	struct msm7x30_hsusb_phy *p = phy_get_drvdata(phy);

	/* qd was acquired at probe time -- no need to poll for the modem
	 * transport here; deferred-probe already guaranteed it's alive.
	 * chipidea calls phy_init() once during its own bring-up; the
	 * apps-side early disconnect in ci_hdrc_msm7x30_probe has already
	 * cleared HBOOT's leftover descriptor state by this point. */
	return msm7x30_hsusb_call_init_phy_retry(p);
}

static int msm7x30_hsusb_phy_power_on(struct phy *phy)
{
	/*
	 * No-op. .init already issued init_phy via RPC and the modem has
	 * brought up VREG_USB / AHB clocks / PHY registers. Calling
	 * init_phy again here from inside chipidea's enumeration window
	 * tears the PHY state down mid-BOS and causes host-side
	 * "unable to get BOS descriptor" failures.
	 *
	 * If we ever need an on-demand re-reset (e.g. for runtime power
	 * management), expose it via a custom phy_ops .reset callback or
	 * a sysfs trigger rather than abusing .power_on.
	 */
	return 0;
}

static int msm7x30_hsusb_phy_power_off(struct phy *phy)
{
	return 0;
}

static const struct phy_ops msm7x30_hsusb_phy_ops = {
	.init		= msm7x30_hsusb_phy_init,
	.power_on	= msm7x30_hsusb_phy_power_on,
	.power_off	= msm7x30_hsusb_phy_power_off,
	.owner		= THIS_MODULE,
};

static void msm7x30_hsusb_devm_qd_put(void *data)
{
	qconcrpc_device_put((struct qconcrpc_device *)data);
}

static int msm7x30_hsusb_phy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct msm7x30_hsusb_phy *p;
	struct phy_provider *provider;
	int ret;

	p = devm_kzalloc(dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	p->dev = dev;

	/*
	 * Resolve the modem-side HSUSB_API service via the qconcrpc bus.
	 * Try the newer V2 first, fall back to V1. If the modem hasn't
	 * advertised the service yet (NEW_SERVER not received), defer --
	 * the kernel will re-run this probe when the qconcrpc_device gets
	 * registered.
	 */
	p->qd = qconcrpc_device_get(HSUSB_API_PROG, HSUSB_API_VERS_V2);
	if (!p->qd)
		p->qd = qconcrpc_device_get(HSUSB_API_PROG, HSUSB_API_VERS_V1);
	if (!p->qd)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "HSUSB_API qconcrpc service not advertised yet\n");

	ret = devm_add_action_or_reset(dev, msm7x30_hsusb_devm_qd_put, p->qd);
	if (ret)
		return ret;

	dev_info(dev, "msm7x30-hsusb-phy: bound to HSUSB_API @ %s at t=%llu ms\n",
		 dev_name(&p->qd->dev),
		 ktime_to_ms(ktime_get_boottime()));

	p->phy = devm_phy_create(dev, dev->of_node, &msm7x30_hsusb_phy_ops);
	if (IS_ERR(p->phy))
		return dev_err_probe(dev, PTR_ERR(p->phy),
				     "devm_phy_create failed\n");
	phy_set_drvdata(p->phy, p);

	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);
	if (IS_ERR(provider))
		return dev_err_probe(dev, PTR_ERR(provider),
				     "devm_of_phy_provider_register failed\n");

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
