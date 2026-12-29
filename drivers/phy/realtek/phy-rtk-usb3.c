#include <linux/bitops.h>
#include <linux/delay.h>
#include <dm.h>
#include <generic-phy.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <asm/io.h>

#define USB_MDIO_CTRL_PHY_BUSY BIT(7)
#define USB_MDIO_CTRL_PHY_WRITE BIT(0)
#define USB_MDIO_CTRL_PHY_ADDR_SHIFT 8
#define USB_MDIO_CTRL_PHY_DATA_SHIFT 16

#define PHY_ADDR_0X09 0x09
#define REG_0X09_FORCE_CALIBRATION BIT(9)

struct phy_data {
	u8 addr;
	u16 data;
};

struct rtk_usb3phy {
	void __iomem *reg_mdio_ctl;
};

static int utmi_wait_register(void __iomem *reg, u32 mask, u32 result)
{
	int count = 100;
	u32 val;

	while (count--) {
		val = readl(reg);
		if ((val & mask) == result)
			return 0;
		udelay(10);
	}
	printf("%s: timeout waiting for PHY! reg=%p, mask=0x%08x, result=0x%08x, val=0x%08x\n", __func__, reg, mask, result, val);
	return -ETIMEDOUT;
}

static u16 rtk_phy_read(struct rtk_usb3phy *priv, char addr)
{
	u32 tmp = (addr << USB_MDIO_CTRL_PHY_ADDR_SHIFT);
	writel(tmp, priv->reg_mdio_ctl);
	utmi_wait_register(priv->reg_mdio_ctl, USB_MDIO_CTRL_PHY_BUSY, 0);
	return (readl(priv->reg_mdio_ctl) >> USB_MDIO_CTRL_PHY_DATA_SHIFT) & 0xffff;
}

static int rtk_phy_write(struct rtk_usb3phy *priv, char addr, u16 data)
{
	u32 val = USB_MDIO_CTRL_PHY_WRITE |
		  (addr << USB_MDIO_CTRL_PHY_ADDR_SHIFT) |
		  ((u32)data << USB_MDIO_CTRL_PHY_DATA_SHIFT);
	writel(val, priv->reg_mdio_ctl);
	return utmi_wait_register(priv->reg_mdio_ctl, USB_MDIO_CTRL_PHY_BUSY, 0);
}

static const struct phy_data rtd1619_phy_data[] = {
	{0x08, 0x3591},
	{0x26, 0x840b},
	{0x28, 0xf842},
};

static int rtk_usb3phy_init(struct phy *phy)
{
	struct rtk_usb3phy *priv = dev_get_priv(phy->dev);
	int i;
	u16 data;

	/* Write static parameters */
	for (i = 0; i < ARRAY_SIZE(rtd1619_phy_data); i++) {
		rtk_phy_write(priv, rtd1619_phy_data[i].addr, rtd1619_phy_data[i].data);
	}
	
	/* Toggle calibration */
	data = rtk_phy_read(priv, 0x09);
	rtk_phy_write(priv, 0x09, data & ~0x10);
	mdelay(1);
	rtk_phy_write(priv, 0x09, data | 0x10);

	return 0;
}

static int rtk_usb3phy_power_on(struct phy *phy)
{
	return 0;
}

static int rtk_usb3phy_power_off(struct phy *phy)
{
	return 0;
}

static struct phy_ops rtk_usb3phy_ops = {
	.init = rtk_usb3phy_init,
	.power_on = rtk_usb3phy_power_on,
	.power_off = rtk_usb3phy_power_off,
};

static int rtk_usb3phy_probe(struct udevice *dev)
{
	struct rtk_usb3phy *priv = dev_get_priv(dev);

	priv->reg_mdio_ctl = (void __iomem *)dev_read_addr_ptr(dev);
	if (!priv->reg_mdio_ctl)
		return -EINVAL;

	return 0;
}

static const struct udevice_id rtk_usb3phy_ids[] = {
	{ .compatible = "realtek,rtd1619-usb3phy" },
	{ }
};

U_BOOT_DRIVER(rtk_usb3phy) = {
	.name		= "rtk_usb3phy",
	.id		= UCLASS_PHY,
	.of_match	= rtk_usb3phy_ids,
	.ops		= &rtk_usb3phy_ops,
	.probe		= rtk_usb3phy_probe,
	.priv_auto	= sizeof(struct rtk_usb3phy),
};
