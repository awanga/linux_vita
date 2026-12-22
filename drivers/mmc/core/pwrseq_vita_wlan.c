// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * pwrseq_vita_wlan.c - mmc-pwrseq driver for the PS Vita's SD8787 WiFi module
 *
 * The Vita's SD8787 SDIO WiFi chip is powered through the Ernie syscon
 * (SPI) and a clockgen chip (I2C), which doesn't fit the standard
 * pwrseq_sd8787 driver's direct GPIO control of powerdown/reset pins.
 *
 * Power-on sequence (pre_power_on):
 *   1. Enable 27MHz WlanBt reference clock (clockgen I2C)
 *   2. Power on wireless via Ernie syscon (cmd 0x88A)
 *   3. De-assert WLANBT reset via Ernie syscon (cmd 0x88F)
 *
 * The SD host sets its pads to 1.8 V at probe, so the MMC core's own power
 * up and SDIO enumeration follow without a host restart.
 */

#include <linux/delay.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/platform_device.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/device.h>
#include <linux/err.h>

#include <linux/spi/spi.h>
#include <linux/mmc/host.h>
#include <linux/mfd/vita-syscon.h>

#include "pwrseq.h"

struct mmc_pwrseq_vita_wlan {
	struct mmc_pwrseq pwrseq;
	struct vita_syscon *syscon;
};

#define to_pwrseq_vita_wlan(p) container_of(p, struct mmc_pwrseq_vita_wlan, pwrseq)

static void mmc_pwrseq_vita_wlan_pre_power_on(struct mmc_host *host)
{
	struct mmc_pwrseq_vita_wlan *pwrseq = to_pwrseq_vita_wlan(host->pwrseq);
	int ret;

	/* Power on: clockgen enable, Ernie power, Ernie reset deassert */
	ret = vita_syscon_wlan_power_on(pwrseq->syscon);
	if (ret)
		dev_err(pwrseq->pwrseq.dev,
			"WLAN power-on sequence failed: %d\n", ret);
}

static void mmc_pwrseq_vita_wlan_power_off(struct mmc_host *host)
{
	struct mmc_pwrseq_vita_wlan *pwrseq = to_pwrseq_vita_wlan(host->pwrseq);
	int ret;

	ret = vita_syscon_wlan_power_off(pwrseq->syscon);
	if (ret)
		dev_err(pwrseq->pwrseq.dev,
			"WLAN power-off sequence failed: %d\n", ret);
}

static const struct mmc_pwrseq_ops mmc_pwrseq_vita_wlan_ops = {
	.pre_power_on = mmc_pwrseq_vita_wlan_pre_power_on,
	.power_off = mmc_pwrseq_vita_wlan_power_off,
};

static const struct of_device_id mmc_pwrseq_vita_wlan_of_match[] = {
	{ .compatible = "sony,vita-pwrseq-wlan" },
	{ /* sentinel */ },
};
MODULE_DEVICE_TABLE(of, mmc_pwrseq_vita_wlan_of_match);

static int mmc_pwrseq_vita_wlan_probe(struct platform_device *pdev)
{
	struct mmc_pwrseq_vita_wlan *pwrseq;
	struct device *dev = &pdev->dev;
	struct device_node *syscon_np;
	struct device *syscon_dev;
	struct vita_syscon *syscon;

	pwrseq = devm_kzalloc(dev, sizeof(*pwrseq), GFP_KERNEL);
	if (!pwrseq)
		return -ENOMEM;

	/*
	 * Look up the sony,syscon phandle to get the syscon struct.
	 * The syscon driver stores it as SPI driver data.
	 */
	syscon_np = of_parse_phandle(dev->of_node, "sony,syscon", 0);
	if (!syscon_np) {
		dev_err(dev, "missing sony,syscon phandle\n");
		return -EINVAL;
	}

	syscon_dev = bus_find_device_by_of_node(&spi_bus_type, syscon_np);
	of_node_put(syscon_np);
	if (!syscon_dev) {
		dev_dbg(dev, "syscon device not ready, deferring\n");
		return -EPROBE_DEFER;
	}

	syscon = spi_get_drvdata(to_spi_device(syscon_dev));
	put_device(syscon_dev);
	if (!syscon) {
		dev_dbg(dev, "syscon not probed yet, deferring\n");
		return -EPROBE_DEFER;
	}

	pwrseq->syscon = syscon;
	pwrseq->pwrseq.dev = dev;
	pwrseq->pwrseq.ops = &mmc_pwrseq_vita_wlan_ops;
	pwrseq->pwrseq.owner = THIS_MODULE;
	platform_set_drvdata(pdev, pwrseq);

	dev_info(dev, "Vita WLAN power sequencer registered\n");

	return mmc_pwrseq_register(&pwrseq->pwrseq);
}

static void mmc_pwrseq_vita_wlan_remove(struct platform_device *pdev)
{
	struct mmc_pwrseq_vita_wlan *pwrseq = platform_get_drvdata(pdev);

	mmc_pwrseq_unregister(&pwrseq->pwrseq);
}

static struct platform_driver mmc_pwrseq_vita_wlan_driver = {
	.probe = mmc_pwrseq_vita_wlan_probe,
	.remove_new = mmc_pwrseq_vita_wlan_remove,
	.driver = {
		.name = "pwrseq_vita_wlan",
		.of_match_table = mmc_pwrseq_vita_wlan_of_match,
	},
};

module_platform_driver(mmc_pwrseq_vita_wlan_driver);
MODULE_DESCRIPTION("Power sequence support for PS Vita SD8787 WiFi module");
MODULE_LICENSE("GPL v2");
