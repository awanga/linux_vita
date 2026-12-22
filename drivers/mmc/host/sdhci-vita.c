// SPDX-License-Identifier: GPL-2.0-only
/*
 * SDHCI driver for the PlayStation Vita (SDIF controllers)
 *
 * The Vita SoC has 4 SDIF hosts using standard SDHCI registers:
 *   SDIF0 (0xE0B00000) - eMMC
 *   SDIF1 (0xE0C00000) - Game card
 *   SDIF2 (0xE0C10000) - WLAN/BT (Marvell SD8787 SDIO)
 *   SDIF3 (0xE0C20000) - microSD (SD2Vita mod)
 *
 * Each host's clock gate and reset come from the pervasive clock and reset
 * providers.
 */

#include <linux/clk.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/log2.h>
#include <linux/mfd/syscon.h>
#include <linux/mmc/host.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/reset.h>

#include "sdhci.h"

struct sdhci_vita {
	bool pads_1v8;
};

static unsigned int sdhci_vita_get_max_clock(struct sdhci_host *host)
{
	return 48000000;
}

/*
 * A host whose pads run at 1.8 V powers its card at 1.8 V.  The SDIO card on
 * SDIF2 offers only 2.7-3.6 V in its OCR, so the core negotiates 3.3 V for it;
 * the bus still runs at 1.8 V.
 */
static void sdhci_vita_set_power(struct sdhci_host *host, unsigned char mode,
				 unsigned short vdd)
{
	struct sdhci_vita *vita = sdhci_priv(host);

	if (vita->pads_1v8 && mode != MMC_POWER_OFF)
		vdd = ilog2(MMC_VDD_165_195);

	sdhci_set_power_and_bus_voltage(host, mode, vdd);
}

static const struct sdhci_ops sdhci_vita_ops = {
	.set_clock = sdhci_set_clock,
	.set_bus_width = sdhci_set_bus_width,
	.reset = sdhci_reset,
	.set_uhs_signaling = sdhci_set_uhs_signaling,
	.get_max_clock = sdhci_vita_get_max_clock,
	.set_power = sdhci_vita_set_power,
};

/*
 * Pads left at 3.3 V time out every command to a 1.8 V card.  Returns 1 if
 * the pads were set to 1.8 V, 0 if the host has none.
 */
static int sdhci_vita_set_pads_1v8(struct device *dev)
{
	struct regmap *regmap;
	unsigned int args[2];
	int ret;

	regmap = syscon_regmap_lookup_by_phandle_args(dev->of_node,
						      "sony,pad-voltage-1v8",
						      ARRAY_SIZE(args), args);
	if (PTR_ERR(regmap) == -ENOENT)
		return 0;
	if (IS_ERR(regmap))
		return dev_err_probe(dev, PTR_ERR(regmap),
				     "no pad-voltage syscon\n");
	if (args[1] > 31)
		return dev_err_probe(dev, -EINVAL, "pad-voltage bit %u\n",
				     args[1]);

	ret = regmap_set_bits(regmap, args[0], BIT(args[1]));
	return ret ?: 1;
}

static void sdhci_vita_reset_assert(void *rst)
{
	reset_control_assert(rst);
}

static int sdhci_vita_probe(struct platform_device *pdev)
{
	struct sdhci_host *host;
	struct sdhci_vita *vita;
	struct reset_control *rst;
	struct clk *clk;
	struct resource *iomem;
	void __iomem *ioaddr;
	u32 bus_index;
	u16 version;
	u32 caps, present;
	int irq, pads_1v8, ret;

	ret = of_property_read_u32(pdev->dev.of_node, "sony,bus-index", &bus_index);
	if (ret) {
		dev_err(&pdev->dev, "missing sony,bus-index property\n");
		return ret;
	}
	if (bus_index > 3) {
		dev_err(&pdev->dev, "invalid bus-index %u\n", bus_index);
		return -EINVAL;
	}

	clk = devm_clk_get_enabled(&pdev->dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(&pdev->dev, PTR_ERR(clk),
				     "SDIF%u: no clock\n", bus_index);

	rst = devm_reset_control_get_exclusive(&pdev->dev, NULL);
	if (IS_ERR(rst))
		return dev_err_probe(&pdev->dev, PTR_ERR(rst),
				     "SDIF%u: no reset\n", bus_index);
	ret = reset_control_deassert(rst);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(&pdev->dev, sdhci_vita_reset_assert, rst);
	if (ret)
		return ret;

	pads_1v8 = sdhci_vita_set_pads_1v8(&pdev->dev);
	if (pads_1v8 < 0)
		return pads_1v8;

	/* Map SDHCI registers to read diagnostics regardless of IRQ */
	ioaddr = devm_platform_get_and_ioremap_resource(pdev, 0, &iomem);
	if (IS_ERR(ioaddr))
		return PTR_ERR(ioaddr);

	version = readw(ioaddr + SDHCI_HOST_VERSION);
	caps = readl(ioaddr + SDHCI_CAPABILITIES);
	present = readl(ioaddr + SDHCI_PRESENT_STATE);

	dev_info(&pdev->dev,
		 "SDIF%u @ 0x%08x: version 0x%04x, caps 0x%08x, caps1 0x%08x, present 0x%08x%s\n",
		 bus_index, (u32)iomem->start, version, caps,
		 readl(ioaddr + SDHCI_CAPABILITIES_1),
		 present,
		 (present & (1 << 16)) ? " [card present]" : " [no card]");
	dev_info(&pdev->dev,
		 "SDIF%u: base_clk=%uMHz timeout_clk=%u%s max_blk=%u%s%s%s%s%s\n",
		 bus_index,
		 (caps >> 8) & 0x3f,
		 caps & 0x3f,
		 (caps & (1 << 7)) ? "MHz" : "kHz",
		 512 << ((caps >> 16) & 0x3),
		 (caps & (1 << 21)) ? " HS" : "",
		 (caps & (1 << 22)) ? " SDMA" : "",
		 (caps & (1 << 19)) ? " ADMA2" : "",
		 (caps & (1 << 24)) ? " 3.3V" : "",
		 (caps & (1 << 26)) ? " 1.8V" : "");

	/* Check if we have an interrupt -- full SDHCI needs one */
	irq = platform_get_irq_optional(pdev, 0);
	if (irq < 0) {
		dev_info(&pdev->dev,
			 "SDIF%u: no IRQ assigned, hardware probe only\n",
			 bus_index);
		return 0;
	}

	/* Full SDHCI host registration */
	host = sdhci_alloc_host(&pdev->dev, sizeof(*vita));
	if (IS_ERR(host))
		return PTR_ERR(host);

	vita = sdhci_priv(host);
	vita->pads_1v8 = pads_1v8;

	host->ioaddr = ioaddr;
	host->irq = irq;
	host->ops = &sdhci_vita_ops;
	host->quirks = SDHCI_QUIRK_NO_SIMULT_VDD_AND_POWER |
		       SDHCI_QUIRK_BROKEN_TIMEOUT_VAL |
		       SDHCI_QUIRK_CAP_CLOCK_BASE_BROKEN |
		       SDHCI_QUIRK_BROKEN_CARD_DETECTION;

	/*
	 * Restrict OCR per bus to match Vita hardware voltage requirements.
	 * vita-libbaremetal sets:
	 *   SDIF0 (eMMC):   MMC_VDD_165_195  (1.8V)
	 *   SDIF1 (GC):     MMC_VDD_32_33 | MMC_VDD_33_34  (3.3V)
	 *   SDIF2 (WLAN):   MMC_VDD_165_195  (1.8V)
	 *   SDIF3 (microSD): MMC_VDD_32_33 | MMC_VDD_33_34  (3.3V)
	 *
	 * The SDHCI capabilities report both 3.3V and 1.8V for all buses;
	 * the pad voltage is the pervasive misc register's, set at probe.
	 */
	switch (bus_index) {
	case 0: /* eMMC -- 1.8V only */
		host->ocr_mask = MMC_VDD_165_195;
		break;
	case 2: /* WLAN/BT -- hardware I/O is 1.8V (pervasive 0x124 bit 2),
		 * but the SD8787 reports OCR voltage range 0xFF8000 (2.7V-3.6V)
		 * and does NOT advertise 1.65-1.95V support.  On the Vita, the
		 * pad voltage is forced by the pervasive register, not negotiated.
		 * We must advertise a voltage the card supports so the SDIO OCR
		 * handshake succeeds, but we always set SDHCI_POWER_180 in the
		 * POWER_CONTROL register (see sdhci_vita_set_power()).
		 */
		host->ocr_mask = MMC_VDD_32_33 | MMC_VDD_33_34;
		break;
	case 1: /* Game card */
	case 3: /* microSD */
		host->ocr_mask = MMC_VDD_32_33 | MMC_VDD_33_34;
		break;
	}

	/*
	 * The capabilities name 4096-byte blocks, a value the specification
	 * reserves; take the 512 bytes the core would fall back to.
	 */
	sdhci_read_caps(host);
	host->caps &= ~SDHCI_MAX_BLOCK_MASK;

	ret = mmc_of_parse(host->mmc);
	if (ret)
		goto err_free;

	ret = sdhci_add_host(host);
	if (ret)
		goto err_free;

	platform_set_drvdata(pdev, host);
	return 0;

err_free:
	sdhci_free_host(host);
	return ret;
}

static void sdhci_vita_remove(struct platform_device *pdev)
{
	struct sdhci_host *host = platform_get_drvdata(pdev);

	if (host) {
		sdhci_remove_host(host, 0);
		sdhci_free_host(host);
	}
}

static const struct of_device_id sdhci_vita_of_match[] = {
	{ .compatible = "sony,cxd5315-sdhci" },
	{}
};
MODULE_DEVICE_TABLE(of, sdhci_vita_of_match);

static struct platform_driver sdhci_vita_driver = {
	.driver = {
		.name = "sdhci-vita",
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
		.of_match_table = sdhci_vita_of_match,
	},
	.probe = sdhci_vita_probe,
	.remove_new = sdhci_vita_remove,
};
module_platform_driver(sdhci_vita_driver);

MODULE_DESCRIPTION("SDHCI driver for PlayStation Vita");
MODULE_LICENSE("GPL v2");
