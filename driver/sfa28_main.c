// SPDX-License-Identifier: GPL-2.0-only
/*
 * Slice 0 minimal platform driver skeleton for Siflower SF19A28 WiFi.
 *
 * Verifies out-of-tree Kbuild against OpenWrt Linux 6.18+, Device Tree binding
 * for both LB (`wifi@11000000`) and HB (`wifi@17800000`), RAM deployment, and
 * clean insmod/rmmod lifecycle on a clean sf_smac-free base image.
 */

#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>

enum sfa28_band {
	SFA28_BAND_LB = 0,
	SFA28_BAND_HB = 1,
};

struct sfa28_band_cfg {
	enum sfa28_band band;
	const char *name;
};

static const struct sfa28_band_cfg sfa28_lb_cfg = {
	.band = SFA28_BAND_LB,
	.name = "lb",
};

static const struct sfa28_band_cfg sfa28_hb_cfg = {
	.band = SFA28_BAND_HB,
	.name = "hb",
};

static int sfa28_wifi_probe(struct platform_device *pdev)
{
	const struct sfa28_band_cfg *cfg = of_device_get_match_data(&pdev->dev);
	struct resource *wlan_res, *dsp_res, mem_res;
	struct device_node *mem_node;
	struct phy *rf_phy;
	int ipc_irq, ret;

	if (!cfg)
		return -EINVAL;

	/* Acquire the Catena RF PHY registered by sfa28_rf.ko (defers until ready). */
	rf_phy = devm_phy_get(&pdev->dev, "rf");
	if (IS_ERR(rf_phy))
		return dev_err_probe(&pdev->dev, PTR_ERR(rf_phy),
				     "failed to acquire RF PHY\n");

	wlan_res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "wlan");
	if (!wlan_res)
		return dev_err_probe(&pdev->dev, -ENODEV, "missing 'wlan' reg\n");

	dsp_res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "dsp-control");
	if (!dsp_res)
		return dev_err_probe(&pdev->dev, -ENODEV, "missing 'dsp-control' reg\n");

	mem_node = of_parse_phandle(pdev->dev.of_node, "memory-region", 0);
	if (!mem_node)
		return dev_err_probe(&pdev->dev, -ENODEV, "missing 'memory-region'\n");

	ret = of_address_to_resource(mem_node, 0, &mem_res);
	of_node_put(mem_node);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "invalid 'memory-region'\n");

	/* interrupts[1] is IPC_HOST (GIC 89 for LB, GIC 185 for HB). */
	ipc_irq = platform_get_irq(pdev, 1);
	if (ipc_irq < 0)
		return ipc_irq;

	dev_info(&pdev->dev,
		 "probed %s: wlan=%pR dsp-ctrl=%pR dsp-mem=%pR ipc-irq=%d rf-phy=%s\n",
		 cfg->name, wlan_res, dsp_res, &mem_res, ipc_irq,
		 dev_name(&rf_phy->dev));

	return 0;
}

static void sfa28_wifi_remove(struct platform_device *pdev)
{
	const struct sfa28_band_cfg *cfg = of_device_get_match_data(&pdev->dev);

	dev_info(&pdev->dev, "removed %s\n", cfg ? cfg->name : "unknown");
}

static const struct of_device_id sfa28_wifi_of_match[] = {
	{ .compatible = "siflower,sf19a2890-lb-wmac", .data = &sfa28_lb_cfg },
	{ .compatible = "siflower,sf19a2890-hb-wmac", .data = &sfa28_hb_cfg },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, sfa28_wifi_of_match);

static struct platform_driver sfa28_wifi_driver = {
	.probe = sfa28_wifi_probe,
	.remove = sfa28_wifi_remove,
	.driver = {
		.name = "sfa28-wifi",
		.of_match_table = sfa28_wifi_of_match,
	},
};
module_platform_driver(sfa28_wifi_driver);

MODULE_DESCRIPTION("Siflower SF19A28 open-source WiFi driver");
MODULE_LICENSE("GPL v2");
