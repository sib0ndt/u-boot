#define DEBUG
#include <config.h>
#include <linux/types.h>
#include <linux/kernel.h>
#include <dm.h>
#include <mmc.h>
#include <linux/io.h>
#include <malloc.h>
#include "rtksdmmc.h"

extern void rtk_sdmmc_init_setup(struct mmc *mmc);
extern int rtk_sdmmc_request(struct mmc *mmc, struct mmc_cmd *cmd, struct mmc_data *data);
extern void rtk_sdmmc_set_ios(struct mmc *mmc, unsigned int ios_caps);
extern int rtk_sdmmc_getcd(struct mmc *mmc);

struct rtk_sdmmc_host *sd_rtk_sdmmc_host;
struct mmc *sd_mmc;

static int rtk_sd_send_cmd(struct udevice *dev, struct mmc_cmd *cmd, struct mmc_data *data)
{
	struct mmc *mmc = mmc_get_mmc_dev(dev);
	int ret;
	
	ret = rtk_sdmmc_request(mmc, cmd, data);
	return ret;
}

static int rtk_sd_set_ios(struct udevice *dev)
{
	struct mmc *mmc = mmc_get_mmc_dev(dev);
	struct rtk_sdmmc_host *rtk_host = (struct rtk_sdmmc_host *)mmc->priv;
	u8 bus_before, bus_after;

	bus_before = readb(rtk_host->sdmmc_base + 0x185);

	rtk_sdmmc_set_ios(mmc, 0x6); /* MMC_IOS_CLK | MMC_IOS_BUSWIDTH */
	bus_after = readb(rtk_host->sdmmc_base + 0x185);

	static u32 last_voltage = MMC_SIGNAL_VOLTAGE_330;
	int ret = 0;

	if (mmc->signal_voltage != last_voltage) {
		ret = rtk_sdmmc_switch_voltage(mmc, mmc->signal_voltage);
		if (ret == 0)
			last_voltage = mmc->signal_voltage;
		else
			last_voltage = MMC_SIGNAL_VOLTAGE_330;
	}

	return ret;
}

static int rtk_sd_get_cd(struct udevice *dev)
{
	struct mmc *mmc = mmc_get_mmc_dev(dev);
	int cd = rtk_sdmmc_getcd(mmc);
	return cd;
}

static int rtk_sd_execute_tuning(struct udevice *dev, uint opcode)
{
	struct mmc *mmc = mmc_get_mmc_dev(dev);
	return rtk_sdmmc_execute_tuning(mmc, opcode);
}

static int rtk_sd_wait_dat0(struct udevice *dev, int state, int timeout_us)
{
	struct mmc *mmc = mmc_get_mmc_dev(dev);
	struct rtk_sdmmc_host *rtk_host = (struct rtk_sdmmc_host *)mmc->priv;

	if (state == 0) {
		return rtk_sdmmc_wait_voltage_stable_low(rtk_host);
	} else {
		return rtk_sdmmc_wait_voltage_stable_high(rtk_host);
	}
}

static const struct dm_mmc_ops rtk_sd_ops = {
	.send_cmd = rtk_sd_send_cmd,
	.set_ios = rtk_sd_set_ios,
	.get_cd = rtk_sd_get_cd,
	.wait_dat0 = rtk_sd_wait_dat0,
#if CONFIG_IS_ENABLED(MMC_SUPPORTS_TUNING)
	.execute_tuning = rtk_sd_execute_tuning,
#endif
};

struct rtk_sd_plat {
	struct mmc mmc;
	struct mmc_config cfg;
};

static int rtk_sd_probe(struct udevice *dev)
{
	struct rtk_sd_plat *plat = dev_get_plat(dev);
	struct mmc_uclass_priv *upriv = dev_get_uclass_priv(dev);
	struct rtk_sdmmc_host *rtk_host;

	plat->cfg.name = "sdcard";
	plat->cfg.host_caps = MMC_MODE_4BIT | MMC_MODE_HS | MMC_MODE_HS_52MHz |
			      MMC_CAP(UHS_SDR12) | MMC_CAP(UHS_SDR25) |
			      MMC_CAP(UHS_SDR50) | MMC_CAP(UHS_SDR104) |
			      MMC_CAP(UHS_DDR50);
	plat->cfg.voltages = MMC_VDD_32_33 | MMC_VDD_33_34 | MMC_VDD_165_195;
	plat->cfg.f_min = 10000000 >> 8;
	plat->cfg.f_max = 208000000;
	plat->cfg.b_max = 65535;

	plat->mmc.dev = dev;
	plat->mmc.priv = dev;
	plat->mmc.cfg = &plat->cfg;

	upriv->mmc = &plat->mmc;

	/* Setup the legacy globals */
	rtk_host = malloc(sizeof(struct rtk_sdmmc_host));
	if (!rtk_host)
		return -ENOMEM;
	memset(rtk_host, 0, sizeof(*rtk_host));
	
	/* Set base addresses manually as done in legacy init */
	rtk_host->sdmmc_base = 0x98010400;
	rtk_host->crt_base = 0x98000000;
	rtk_host->emmc_base = 0x98012000;
	rtk_host->sysbrdg = 0x9801A000;
	
	plat->mmc.priv = rtk_host;
	rtk_host->mmc = &plat->mmc;

	sd_rtk_sdmmc_host = rtk_host;
	sd_mmc = &plat->mmc;

	/* Initialize MMC hardware controller */
writel(0xffffffff, 0x98000050);
	writel(0xffffffff, 0x98000054);
	writel(0xffffffff, 0x98000058);
	writel(0xffffffff, 0x98000004);
	writel(0xffffffff, 0x98000014);
	rtk_sdmmc_init_setup(&plat->mmc);

	return 0;
}

static const struct udevice_id rtk_sd_ids[] = {
	{ .compatible = "Realtek,rtk1295-sdmmc" },
	{ }
};

static int rtk_sd_bind(struct udevice *dev)
{
	struct rtk_sd_plat *plat = dev_get_plat(dev);
	return mmc_bind(dev, &plat->mmc, &plat->cfg);
}

U_BOOT_DRIVER(rtk_sdmmc) = {
	.name		= "rtk_sdmmc",
	.id		= UCLASS_MMC,
	.of_match	= rtk_sd_ids,
	.bind		= rtk_sd_bind,
	.probe		= rtk_sd_probe,
	.ops		= &rtk_sd_ops,
	.plat_auto	= sizeof(struct rtk_sd_plat),
};
