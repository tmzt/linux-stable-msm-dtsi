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
 * VREG_USB are actually fully settled. A guard window catches that race;
 * cold-boot retry below catches any leftover failures.
 *
 *   <20 ms: host saw "short read" / BOS descriptor failures (PHY
 *           hadn't fully come up before chipidea pulled D+).
 *    30 ms: clean first-boot when the FB placeholder kept clocks warm.
 *   100 ms: needed on -usb2 (placeholder disabled, only the MDDI pusher
 *           keeps MDP/MDDI busy) -- host was still seeing
 *           "BOS descriptor too short" / "device descriptor read/64
 *           error -110/-71" at 30 ms.
 *
 * The settle becomes an interrupt-completion wait once the modem IRQ
 * ACK path lands; until then this is a fixed sleep.
 */
#define MSM7X30_HSUSB_PHY_SETTLE_MS	100u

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
	int ret;

	ret = qconcrpc_call(p->qd, HSUSB_PROC_INIT_PHY,
			    NULL, 0, NULL, 0, NULL,
			    MSM7X30_HSUSB_RPC_TIMEOUT_MS);
	if (ret) {
		dev_err(p->dev, "msm7x30-hsusb-phy: HSUSB_API init_phy failed: %d\n",
			ret);
		return ret;
	}
	dev_info(p->dev, "msm7x30-hsusb-phy: HSUSB_API init_phy ok\n");
	msleep(MSM7X30_HSUSB_PHY_SETTLE_MS);
	return 0;
}

/* Cold-boot retry wrapper: try once, on failure or on first cold boot
 * give it another shot after a longer delay so the modem-side state
 * machine can resync. */
static int msm7x30_hsusb_call_init_phy_retry(struct msm7x30_hsusb_phy *p)
{
	int ret = msm7x30_hsusb_call_init_phy(p);

	if (ret) {
		dev_warn(p->dev, "msm7x30-hsusb-phy: init_phy retry after 100 ms\n");
		msleep(100);
		ret = msm7x30_hsusb_call_init_phy(p);
	}
	return ret;
}

static int msm7x30_hsusb_phy_init(struct phy *phy)
{
	struct msm7x30_hsusb_phy *p = phy_get_drvdata(phy);
	int ret;

	/*
	 * Wait until the qconcrpc bus has been quiet for 500 ms (no new
	 * NEW_SERVER announcements) before issuing init_phy. Even though
	 * deferred-probe already guaranteed HSUSB_API itself is alive, the
	 * modem keeps advertising additional services for a while after
	 * that -- if init_phy fires mid-burst, the modem-side state machine
	 * is still moving and the PHY isn't fully wired. With the FB
	 * placeholder gone (memory: msm7x30-fb-msm7x30-usb-coupling) the
	 * boot is fast enough that chipidea's phy_init runs ~1 ms after
	 * HSUSB_API appears, well before the burst ends, and the host then
	 * sees BOS-too-short / ETIMEDOUT / EPROTO on descriptor reads.
	 *
	 * 500 ms quiet / 5 s overall timeout is conservative; tighten once
	 * we have a real "modem rpc bring-up done" signal.
	 */
	ret = qconcrpc_wait_for_idle(500, 5000);
	if (ret)
		dev_warn(p->dev,
			 "msm7x30-hsusb-phy: bus-idle wait timed out (%d); "
			 "proceeding with init_phy\n", ret);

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

	dev_info(dev, "msm7x30-hsusb-phy: bound to HSUSB_API @ %s\n",
		 dev_name(&p->qd->dev));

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
