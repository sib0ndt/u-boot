// SPDX-License-Identifier: GPL-2.0
/*
 *  phy-rtk-usb2.c RTK usb2.0 PHY driver for U-Boot
 *
 * Copyright (C) 2023 Realtek Semiconductor Corporation
 *
 */

#include <linux/bitops.h>
#include <linux/delay.h>
#include <clk.h>
#include <dm.h>
#include <generic-phy.h>
#include <reset.h>
#include <asm/io.h>
#include <linux/bitops.h>
#include <linux/delay.h>

#include <env.h>
#include <vsprintf.h>

#define PHY_NEW_REG_REQ BIT(25)
#define PHY_VSTS_BUSY   BIT(23)
#define PHY_VCTRL_SHIFT 8
#define PHY_REG_DATA_MASK 0xff

#define GET_LOW_NIBBLE(addr) ((addr) & 0x0f)
#define GET_HIGH_NIBBLE(addr) (((addr) & 0xf0) >> 4)

#define OFFEST_PHY_READ 0x20
#define SET_PAGE_OFFSET 0xf4
#define SET_PAGE_0 0x9b
#define SET_PAGE_1 0xbb

#define SENSITIVITY_CTRL (BIT(4) | BIT(5) | BIT(6))
#define ENABLE_AUTO_SENSITIVITY_CALIBRATION BIT(2)

struct rtk_usb2phy {
	void __iomem *vstatus;
	void __iomem *gusb2phyacc0;
	int vstatus_index;
};

static int utmi_wait_register(void __iomem *reg, u32 mask, u32 result)
{
	int timeout = 100;
	u32 val;

	do {
		val = readl(reg);
		if ((val & mask) == result)
			return 0;
		udelay(5);
	} while (--timeout);

	printf("%s: timeout waiting for PHY! reg=%p, mask=0x%08x, result=0x%08x, val=0x%08x\n", __func__, reg, mask, result, val);
	return -ETIMEDOUT;
}

static u8 rtk_phy_read(struct rtk_usb2phy *priv, u8 addr)
{
	void __iomem *reg_gusb2phyacc0 = priv->gusb2phyacc0;
	u32 val;

	addr -= OFFEST_PHY_READ;

	if (utmi_wait_register(reg_gusb2phyacc0, PHY_VSTS_BUSY, 0))
		return 0;

	val = PHY_NEW_REG_REQ | (GET_LOW_NIBBLE(addr) << PHY_VCTRL_SHIFT);
	writel(val, reg_gusb2phyacc0);
	if (utmi_wait_register(reg_gusb2phyacc0, PHY_VSTS_BUSY, 0))
		return 0;

	val = PHY_NEW_REG_REQ | (GET_HIGH_NIBBLE(addr) << PHY_VCTRL_SHIFT);
	writel(val, reg_gusb2phyacc0);
	if (utmi_wait_register(reg_gusb2phyacc0, PHY_VSTS_BUSY, 0))
		return 0;

	val = readl(reg_gusb2phyacc0);
	return (u8)(val & PHY_REG_DATA_MASK);
}

static int rtk_phy_write(struct rtk_usb2phy *priv, u8 addr, u8 data)
{
	u32 val;
	void __iomem *reg_wrap_vstatus = priv->vstatus;
	void __iomem *reg_gusb2phyacc0 = priv->gusb2phyacc0;
	int shift_bits = priv->vstatus_index * 8;

	writel((u32)data << shift_bits, reg_wrap_vstatus);

	if (utmi_wait_register(reg_gusb2phyacc0, PHY_VSTS_BUSY, 0))
		return -ETIMEDOUT;

	val = PHY_NEW_REG_REQ | (GET_LOW_NIBBLE(addr) << PHY_VCTRL_SHIFT);
	writel(val, reg_gusb2phyacc0);
	if (utmi_wait_register(reg_gusb2phyacc0, PHY_VSTS_BUSY, 0))
		return -ETIMEDOUT;

	val = PHY_NEW_REG_REQ | (GET_HIGH_NIBBLE(addr) << PHY_VCTRL_SHIFT);
	writel(val, reg_gusb2phyacc0);
	if (utmi_wait_register(reg_gusb2phyacc0, PHY_VSTS_BUSY, 0))
		return -ETIMEDOUT;

	return 0;
}

static int rtk_phy_set_page(struct rtk_usb2phy *priv, int page)
{
	switch (page) {
	case 0:
		return rtk_phy_write(priv, SET_PAGE_OFFSET, SET_PAGE_0);
	case 1:
		return rtk_phy_write(priv, SET_PAGE_OFFSET, SET_PAGE_1);
	default:
		printf("%s: error page=%d\n", __func__, page);
	}
	return -EINVAL;
}

static int rtk_usb2phy_power_on(struct phy *phy)
{
	struct rtk_usb2phy *priv = dev_get_priv(phy->dev);
	u8 data;
	u8 swing = 0x68;
	char *env_swing;

	/* 
	 * NOTE: RTD1619 Clock and Soft Reset registers are locked in EL3 (TrustZone).
	 * U-Boot runs in EL2, so we CANNOT touch 0x98000000, 0x98000004, 0x98000008, 0x9800000C.
	 * Any writes to them will be ignored, and reads will return dummy values (e.g. 0x55555555).
	 * We rely on LK (Little Kernel) running `usb start` in EL3 to enable the clocks.
	 *
	 * We can, however, write to the ISO power gate.
	 */
	writel(0x0ff00073, 0x98007FB0);

	/* Set page 0 */
	rtk_phy_set_page(priv, 0);

	env_swing = env_get("usb_phy_swing");
	if (env_swing)
		swing = simple_strtoul(env_swing, NULL, 16);

	/* Write PHY Swing parameter for RTD1619 */
	rtk_phy_write(priv, 0xe4, swing);
	if (env_swing)
		printf("RTK PHY: Tuned TX Swing to 0x%02x\n", swing);

	/* do_rtk_phy_toggle */
	rtk_phy_set_page(priv, 0);
	data = rtk_phy_read(priv, 0xe7);
	rtk_phy_write(priv, 0xe7, data | SENSITIVITY_CTRL);

	rtk_phy_set_page(priv, 1);
	data = rtk_phy_read(priv, 0xe0);
	rtk_phy_write(priv, 0xe0, data & (~ENABLE_AUTO_SENSITIVITY_CALIBRATION));
	mdelay(1); /* WAJIB: Hardware butuh waktu jeda saat kalibrasi PHY */
	rtk_phy_write(priv, 0xe0, data | ENABLE_AUTO_SENSITIVITY_CALIBRATION);

	return 0;
}

static int rtk_usb2phy_power_off(struct phy *phy)
{
	return 0;
}

static struct phy_ops rtk_usb2phy_ops = {
	.power_on = rtk_usb2phy_power_on,
	.power_off = rtk_usb2phy_power_off,
};

static int rtk_usb2phy_probe(struct udevice *dev)
{
	struct rtk_usb2phy *priv = dev_get_priv(dev);

	priv->gusb2phyacc0 = dev_read_addr_index_ptr(dev, 0);
	if (!priv->gusb2phyacc0)
		return -EINVAL;

	priv->vstatus = dev_read_addr_index_ptr(dev, 1);
	if (!priv->vstatus)
		return -EINVAL;

	/* Usually there is only 1 PHY per node in U-Boot device tree, index 0 */
	priv->vstatus_index = 0;

	return 0;
}

static const struct udevice_id rtk_usb2phy_ids[] = {
	{ .compatible = "realtek,rtd1619-usb2phy" },
	{ }
};

U_BOOT_DRIVER(rtk_usb2phy) = {
	.name		= "rtk_usb2phy",
	.id		= UCLASS_PHY,
	.of_match	= rtk_usb2phy_ids,
	.probe		= rtk_usb2phy_probe,
	.ops		= &rtk_usb2phy_ops,
	.priv_auto	= sizeof(struct rtk_usb2phy),
};
