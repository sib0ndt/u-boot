// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright (C) 2024
 * Realtek SDHCI U-Boot Driver
 */

#include <linux/types.h>
#include <dm.h>
#include <malloc.h>
#include <sdhci.h>
#include <linux/bitops.h>
#include <linux/delay.h>

#include <linux/io.h>

struct rtk_sdhci_plat {
	struct mmc_config cfg;
	struct mmc mmc;
};

static void rtk_sdhci_init_clkrst(void)
{
	/* Enable all clocks in clk_en_2 (0x98000054) */
	writel(0xffffffff, 0x98000054);
	
	/* De-assert resets in rst2 (0x98000004) and rst6 (0x98000014) */
	/* Upper 16 bits are write enable masks */
	writel(0xffffffff, 0x98000004);
	writel(0xffffffff, 0x98000014);
}

static int rtk_sdhci_probe(struct udevice *dev)
{
	struct mmc_uclass_priv *upriv = dev_get_uclass_priv(dev);
	struct rtk_sdhci_plat *plat = dev_get_plat(dev);
	struct sdhci_host *host = dev_get_priv(dev);
	int ret;

	debug("rtk_sdhci_probe: start\n");
	host->name = dev->name;
	host->ioaddr = dev_read_addr_ptr(dev);
	if (!host->ioaddr) {
		printf("rtk_sdhci_probe: no ioaddr\n");
		return -EINVAL;
	}
	debug("rtk_sdhci_probe: ioaddr=%p\n", host->ioaddr);

	rtk_sdhci_init_clkrst();

	host->quirks = SDHCI_QUIRK_WAIT_SEND_CMD |
		       SDHCI_QUIRK_BROKEN_R1B;

	host->max_clk = 208000000;
	
	host->mmc = &plat->mmc;
	host->mmc->dev = dev;
	host->mmc->priv = host;
	upriv->mmc = host->mmc;

	ret = sdhci_setup_cfg(&plat->cfg, host, host->max_clk, 400000);
	if (ret) {
		printf("rtk_sdhci_probe: setup_cfg failed %d\n", ret);
		return ret;
	}

	ret = sdhci_probe(dev);
	debug("rtk_sdhci_probe: sdhci_probe returned %d\n", ret);
	return ret;
}

static int rtk_sdhci_bind(struct udevice *dev)
{
	struct rtk_sdhci_plat *plat = dev_get_plat(dev);
	debug("rtk_sdhci_bind: %s\n", dev->name);
	return sdhci_bind(dev, &plat->mmc, &plat->cfg);
}

static const struct udevice_id rtk_sdhci_ids[] = {
	{ .compatible = "Realtek,rtk1295-sdio" },
	{ }
};

U_BOOT_DRIVER(rtk_sdhci_drv) = {
	.name = "rtk_sdhci",
	.id = UCLASS_MMC,
	.of_match = rtk_sdhci_ids,
	.ops = &sdhci_ops,
	.bind = rtk_sdhci_bind,
	.probe = rtk_sdhci_probe,
	.priv_auto = sizeof(struct sdhci_host),
	.plat_auto = sizeof(struct rtk_sdhci_plat),
};
