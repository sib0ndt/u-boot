#include <config.h>
#include <linux/types.h>
#include <linux/kernel.h>
#include <dm.h>
#include <dm/device_compat.h>
#include <mmc.h>
#include <linux/io.h>

extern int rtkemmc_init_setup(void);
extern int rtkemmc_request(struct mmc *mmc, struct mmc_cmd *cmd, struct mmc_data *data);
extern int rtkemmc_set_ios(struct mmc *mmc, unsigned int ios_caps);
extern int mmc_Tuning_HS200(void);
extern int mmc_Tuning_HS400(void);
extern u32 g_tx_best;
extern u32 g_rx_best;

struct rtk_emmc_plat {
	struct mmc mmc;
	struct mmc_config cfg;
	int ios_error;
};

static int rtk_emmc_send_cmd(struct udevice *dev, struct mmc_cmd *cmd, struct mmc_data *data)
{
	struct mmc *mmc = mmc_get_mmc_dev(dev);
	struct rtk_emmc_plat *plat = dev_get_plat(dev);
	int ret;

	/* Some MMC core callers cannot propagate a failed initial set_ios. */
	if (plat->ios_error)
		return plat->ios_error;

	if (cmd->cmdidx == MMC_CMD_STOP_TRANSMISSION)
		return 0;

	ret = rtkemmc_request(mmc, cmd, data);

	if (ret == 0x0100 || ret == -1 || ret == -3)
		return -ETIMEDOUT;
	else if (ret != 0)
		return -EIO;
	return 0;
}

static int rtk_emmc_set_ios(struct udevice *dev)
{
	struct mmc *mmc = mmc_get_mmc_dev(dev);
	struct rtk_emmc_plat *plat = dev_get_plat(dev);
	
	/* Force U-Boot to track the hardware's 1.8V signal voltage */
	mmc->signal_voltage = MMC_SIGNAL_VOLTAGE_180;

	plat->ios_error = rtkemmc_set_ios(mmc, 0x6);
	return plat->ios_error;
}

#if CONFIG_IS_ENABLED(MMC_HS200_SUPPORT) || CONFIG_IS_ENABLED(MMC_HS400_SUPPORT)
static int rtk_emmc_execute_tuning(struct udevice *dev, uint opcode)
{
	struct mmc *mmc = mmc_get_mmc_dev(dev);
	int ret = 0;

	/*
	 * mmc->hs400_tuning is set by the MMC core in mmc_select_hs400()
	 * before calling execute_tuning(). At that point selected_mode is
	 * still MMC_HS_200 (the card hasn't switched to HS400 yet), so we
	 * must check hs400_tuning first to distinguish HS200-for-HS400 from
	 * a plain HS200 tuning.
	 */
	if (mmc->hs400_tuning) {
		printf("[RTK eMMC] Execute HS200 tuning (HS400 preparation)\n");
		ret = mmc_Tuning_HS200();
		if (ret)
			printf("[RTK eMMC] HS200 tuning (HS400 prep) failed (%d)\n", ret);
	} else if (mmc->selected_mode == MMC_HS_400) {
		printf("[RTK eMMC] Execute HS400 tuning\n");
		ret = mmc_Tuning_HS400();
		if (ret)
			printf("[RTK eMMC] HS400 tuning failed (%d), falling back\n", ret);
	} else if (mmc->selected_mode == MMC_HS_200) {
		printf("[RTK eMMC] Execute HS200 tuning\n");
		ret = mmc_Tuning_HS200();
		if (ret)
			printf("[RTK eMMC] HS200 tuning failed (%d)\n", ret);
	}

	return ret;
}
#endif

static int rtk_emmc_get_cd(struct udevice *dev)
{
	return 1;
}

/* Called by the MMC core before CMD0, including every forced rescan. */
static int rtk_emmc_reinit(struct udevice *dev)
{
	struct rtk_emmc_plat *plat = dev_get_plat(dev);
	int ret = rtkemmc_init_setup();

	plat->ios_error = ret;
	if (ret)
		dev_err(dev, "controller reinitialization failed: %d\n", ret);

	return ret;
}

static const struct dm_mmc_ops rtk_emmc_ops = {
	.reinit = rtk_emmc_reinit,
	.send_cmd = rtk_emmc_send_cmd,
	.set_ios = rtk_emmc_set_ios,
	.get_cd = rtk_emmc_get_cd,
#if CONFIG_IS_ENABLED(MMC_HS200_SUPPORT) || CONFIG_IS_ENABLED(MMC_HS400_SUPPORT)
	.execute_tuning = rtk_emmc_execute_tuning,
#endif
};

static int rtk_emmc_probe(struct udevice *dev)
{
	struct rtk_emmc_plat *plat = dev_get_plat(dev);
	struct mmc_uclass_priv *upriv = dev_get_uclass_priv(dev);
	int ret;

	plat->cfg.name = "rtk_emmc";
	plat->cfg.host_caps = MMC_MODE_HS_52MHz | MMC_MODE_HS | MMC_MODE_8BIT | MMC_MODE_4BIT;
	plat->cfg.voltages = MMC_VDD_165_195;
	plat->cfg.f_min = 400000;
	plat->cfg.f_max = 200000000;
	plat->cfg.b_max = 64; /* Match EMMC_MAX_XFER_BLKCNT */

	/* Parse DT properties (mmc-hs200-1_8v, mmc-hs400-1_8v, etc.) */
	ret = mmc_of_parse(dev, &plat->cfg);
	if (ret)
		return ret;

	/* Respect the board's DT modes, including conservative SDR-only boot. */
	plat->cfg.host_caps &= ~MMC_MODE_HS400_ES;

	/* Parse reference_phase from DTS (<tx_def tx_val rx_def rx_val>) */
	u32 ref_phase[4];
	if (!dev_read_u32_array(dev, "reference_phase", ref_phase, 4)) {
		if (ref_phase[0]) /* tx_user_defined */
			g_tx_best = ref_phase[1];
		if (ref_phase[2]) /* rx_user_defined */
			g_rx_best = ref_phase[3];
		printf("[RTK eMMC] DTS reference_phase: TX=0x%x, RX=0x%x\n",
		       g_tx_best, g_rx_best);
	}

	plat->mmc.dev = dev;
	plat->mmc.priv = dev;
	plat->mmc.cfg = &plat->cfg;

	upriv->mmc = &plat->mmc;

	/* Hardware setup is performed by .reinit before every initialization. */
	printf("[RTK eMMC] DT boot clock limit: %u Hz\n", plat->cfg.f_max);

	return 0;
}

static const struct udevice_id rtk_emmc_ids[] = {
	{ .compatible = "Realtek,rtk1295-emmc" },
	{ }
};

static int rtk_emmc_bind(struct udevice *dev)
{
	struct rtk_emmc_plat *plat = dev_get_plat(dev);

	return mmc_bind(dev, &plat->mmc, &plat->cfg);
}

U_BOOT_DRIVER(rtk_emmc) = {
	.name		= "rtk_emmc",
	.id		= UCLASS_MMC,
	.of_match	= rtk_emmc_ids,
	.bind		= rtk_emmc_bind,
	.probe		= rtk_emmc_probe,
	.ops		= &rtk_emmc_ops,
	.plat_auto	= sizeof(struct rtk_emmc_plat),
};
