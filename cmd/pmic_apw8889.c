/*
 * cmd/pmic_apw8889.c - RTD1619 PMIC APW8889 Control via I2C0 (0x98007D00)
 *
 * Copyright (C) 2026
 */

#include <vsprintf.h>
#include <command.h>
#include <asm/io.h>
#include <linux/delay.h>
#include <linux/string.h>

#define I2C_BASE 0x98007D00
#define IC_CON (I2C_BASE + 0x00)
#define IC_TAR (I2C_BASE + 0x04)
#define IC_DATA_CMD (I2C_BASE + 0x10)
#define IC_CLR_TX_ABRT (I2C_BASE + 0x54)
#define IC_ENABLE (I2C_BASE + 0x6c)
#define IC_STATUS (I2C_BASE + 0x70)
#define IC_TX_ABRT_SOURCE (I2C_BASE + 0x80)

#define PMIC_ADDR 0x12

static void i2c_clear_abort(void)
{
	readl(IC_CLR_TX_ABRT);
}

/* Drain any stale data from the RX FIFO and clear all interrupt status */
static void i2c_flush(void)
{
	int i;
	/* Read up to 16 entries from RX FIFO to drain it */
	for (i = 0; i < 16; i++) {
		if (!(readl(IC_STATUS) & 0x8)) /* RFNE = 0, empty */
			break;
		readl(IC_DATA_CMD);
	}
	/* Clear all interrupts by reading IC_CLR_INTR */
	readl(I2C_BASE + 0x40);
	i2c_clear_abort();
}

static void i2c_init_controller(void)
{
	u32 val;

	/* 0a. Konfigurasi Pinmux I2C0 (GPIO_12 dan GPIO_13) */
	/* Register MUX ada di ISO pinctrl 0x9804E000 (dari DTS pinctrl@9804E000) */
	/* gpio_12 = bit [23:22], gpio_13 = bit [25:24]. Function 1 = I2C0 */
	val = readl(0x9804E000);
	val &= ~((3 << 22) | (3 << 24));
	val |=  ((1 << 22) | (1 << 24));
	writel(val, 0x9804E000);

	/* 0b. Aktifkan Internal Pull-up untuk GPIO_12 dan GPIO_13 */
	/* PCOF register di 0x9804E018 */
	/* gpio_12: PULEN=bit 17, PULSEL=bit 18 */
	/* gpio_13: PULEN=bit 21, PULSEL=bit 22 */
	val = readl(0x9804E018);
	val &= ~((1 << 17) | (1 << 18) | (1 << 21) | (1 << 22));
	val |= (1 << 17) | (1 << 18) | (1 << 21) | (1 << 22);
	writel(val, 0x9804E018);

	/* 1. Enable I2C0 Clock in ISO Domain (BIT 9) */
	val = readl(0x9800708C);
	val |= (1 << 9);
	writel(val, 0x9800708C);

	/* 1b. Konfigurasi SDA Delay (0x98007084) */
	val = readl(0x98007084);
	val &= ~0x11F;       /* Clear SDA_DEL_EN dan SEL */
	val |= (1 << 8) | 1; /* EN=1, SEL=1 (518ns) */
	writel(val, 0x98007084);

	/* 2. De-assert I2C0 Reset in ISO Domain (BIT 11) */
	val = readl(0x98007088);
	val |= (1 << 11);
	writel(val, 0x98007088);

	udelay(100);

	/* 3. Disable I2C core to configure it */
	writel(0, IC_ENABLE);
	udelay(10);
	writel(0, I2C_BASE + 0x30); /* Mask all interrupts */

	/* 3b. Configure SDA Hold (0x7C) */
	writel(0x1E, I2C_BASE + 0x7C); /* 30 counts hold time */

	/* Slave Disable (0x40) | Restart En (0x20) | Standard Speed (0x02) | Master (0x01) */
	writel(0x63, IC_CON);

	/* Standard Speed Dividers (~100KHz) */
	writel(524, I2C_BASE + 0x14); /* IC_SS_SCL_HCNT */
	writel(531, I2C_BASE + 0x18); /* IC_SS_SCL_LCNT */

	/* Fast Speed Dividers (~400KHz) */
	writel(119, I2C_BASE + 0x1c); /* IC_FS_SCL_HCNT */
	writel(126, I2C_BASE + 0x20); /* IC_FS_SCL_LCNT */

	writel(0, I2C_BASE + 0x38); /* IC_RX_TL */
	writel(0, I2C_BASE + 0x3c); /* IC_TX_TL */

	/* Set target address BEFORE enabling */
	writel(PMIC_ADDR, IC_TAR);

	/* Enable controller */
	writel(1, IC_ENABLE);
	udelay(10);

	/* Clear any residual abort/interrupt state */
	i2c_flush();
}

static int i2c_write_reg(u8 reg, u8 val)
{
	int timeout = 1000;

	i2c_init_controller();

	writel(reg, IC_DATA_CMD);
	writel(val | (1 << 9), IC_DATA_CMD); /* STOP bit on last byte */

	/* Wait for TX FIFO to empty and controller to go idle */
	while (timeout--) {
		if (readl(IC_TX_ABRT_SOURCE) & 0x1FFFF) {
			i2c_clear_abort();
			return -1;
		}
		/* TFE (bit 2) = TX FIFO empty AND activity (bit 0) = 0 */
		if ((readl(IC_STATUS) & 0x04) && !(readl(IC_STATUS) & 0x01))
			break;
		udelay(10);
	}

	if (readl(IC_TX_ABRT_SOURCE) & 0x1FFFF) {
		i2c_clear_abort();
		return -1;
	}
	return 0;
}

static int i2c_read_reg(u8 reg)
{
	int val = -1;
	int timeout = 2000;

	i2c_init_controller();

	/* Write register address (no STOP, will RESTART) */
	writel(reg, IC_DATA_CMD);
	/* Read command with STOP: bit8=READ, bit9=STOP */
	writel((1 << 8) | (1 << 9), IC_DATA_CMD);

	while (timeout--) {
		/* Check for actual abort (only bits 0-16 matter) */
		if (readl(IC_TX_ABRT_SOURCE) & 0x1FFFF) {
			i2c_clear_abort();
			return -1;
		}
		/* Check if RX FIFO has data */
		if (readl(IC_STATUS) & 0x8) { /* RFNE */
			val = readl(IC_DATA_CMD) & 0xFF;
			break;
		}
		udelay(10);
	}

	/* Wait for controller idle */
	timeout = 500;
	while (timeout-- && (readl(IC_STATUS) & 0x1))
		udelay(10);

	return val;
}

struct rail_info {
	const char *name;
	const char *desc;
	u8 reg_nrm;
	u8 reg_on_mask;
	int min_uv;
	int max_uv;
	int step_uv;
	int shift;
	int mask;
};

static const struct rail_info rails[] = {
	{ "dc1",  "vd33",   0x0B, 0x80, 2200000, 3600000, 25000, 0, 0x3F },
	{ "dc2",  "core",   0x0C, 0x40,  550000, 1337500, 12500, 0, 0x3F },
	{ "dc3",  "cpudvs", 0x0D, 0x20,  550000, 1337500, 12500, 0, 0x3F },
	{ "dc4",  "gpudvs", 0x0E, 0x10,  550000, 1337500, 12500, 0, 0x3F },
	{ "dc5",  "ddr",    0x00, 0x08,       0,       0,     0, 0, 0    }, 
	{ "dc6",  "vd18",   0x0F, 0x04,  800000, 2060000, 20000, 0, 0x3F }, 
	{ "ldo1", "vd25",   0x10, 0x01, 1780000, 3300000, 40000, 0, 0x3F },
};

static const struct rail_info *find_rail(const char *name)
{
	int i;
	for (i = 0; i < ARRAY_SIZE(rails); i++) {
		if (!strcmp(rails[i].name, name) || !strcmp(rails[i].desc, name))
			return &rails[i];
	}
	return NULL;
}

static int do_pmic_status(void)
{
	int i;
	int onoff = i2c_read_reg(0x05); /* APW8889_REG_ONOFF */
	
	if (onoff < 0) {
		printf("Gagal membaca dari PMIC APW8889 (I2C addr 0x%02x)\n", PMIC_ADDR);
		return CMD_RET_FAILURE;
	}

	printf("APW8889 PMIC Status (I2C Bus 0)\n");
	printf("═══════════════════════════════════════\n");
	
	for (i = 0; i < ARRAY_SIZE(rails); i++) {
		const struct rail_info *r = &rails[i];
		int is_on = !!(onoff & r->reg_on_mask);
		
		if (r->min_uv == 0) {
			printf("  %-4s (%-6s) : Fixed    [%s]\n", 
				r->name, r->desc, is_on ? "\x1b[32mON\x1b[0m" : "\x1b[31mOFF\x1b[0m");
			continue;
		}

		int reg_val = i2c_read_reg(r->reg_nrm);
		if (reg_val < 0) {
			printf("  %-4s (%-6s) : Error\n", r->name, r->desc);
			continue;
		}
		
		int sel = (reg_val >> r->shift) & r->mask;
		int mv = (r->min_uv + (sel * r->step_uv)) / 1000;
		
		printf("  %-4s (%-6s) : %4d mV  [%s]\n", 
			r->name, r->desc, mv, is_on ? "\x1b[32mON\x1b[0m" : "\x1b[31mOFF\x1b[0m");
	}
	
	printf("═══════════════════════════════════════\n");
	return CMD_RET_SUCCESS;
}

static int do_pmic_set(int argc, char *const argv[])
{
	if (argc < 4)
		return CMD_RET_USAGE;

	const struct rail_info *r = find_rail(argv[2]);
	if (!r) {
		printf("Rail '%s' tidak ditemukan!\n", argv[2]);
		return CMD_RET_FAILURE;
	}

	if (r->min_uv == 0) {
		printf("Rail %s adalah fixed voltage!\n", r->name);
		return CMD_RET_FAILURE;
	}

	int target_mv = simple_strtoul(argv[3], NULL, 10);
	int target_uv = target_mv * 1000;

	if (target_uv < r->min_uv || target_uv > r->max_uv) {
		printf("Error: %d mV di luar batas (%d mV - %d mV)\n", 
			target_mv, r->min_uv/1000, r->max_uv/1000);
		return CMD_RET_FAILURE;
	}

	int sel = (target_uv - r->min_uv) / r->step_uv;
	int real_uv = r->min_uv + (sel * r->step_uv);
	
	int old_reg = i2c_read_reg(r->reg_nrm);
	if (old_reg < 0) {
		printf("Gagal membaca PMIC!\n");
		return CMD_RET_FAILURE;
	}

	int new_reg = (old_reg & ~(r->mask << r->shift)) | ((sel & r->mask) << r->shift);
	
	if (i2c_write_reg(r->reg_nrm, new_reg) < 0) {
		printf("Gagal menulis ke PMIC!\n");
		return CMD_RET_FAILURE;
	}

	printf("  %s: Diatur ke %d mV (Reg: 0x%02x)\n", r->name, real_uv/1000, new_reg);
	return CMD_RET_SUCCESS;
}

static int do_pmic_get(int argc, char *const argv[])
{
	if (argc < 3)
		return CMD_RET_USAGE;

	const struct rail_info *r = find_rail(argv[2]);
	if (!r) {
		printf("Rail '%s' tidak ditemukan!\n", argv[2]);
		return CMD_RET_FAILURE;
	}

	if (r->min_uv == 0) {
		printf("Rail %s adalah fixed voltage.\n", r->name);
		return CMD_RET_SUCCESS;
	}

	int reg_val = i2c_read_reg(r->reg_nrm);
	if (reg_val < 0) {
		printf("Gagal membaca PMIC!\n");
		return CMD_RET_FAILURE;
	}

	int sel = (reg_val >> r->shift) & r->mask;
	int mv = (r->min_uv + (sel * r->step_uv)) / 1000;
	
	printf("  %s (%s): %d mV\n", r->name, r->desc, mv);
	return CMD_RET_SUCCESS;
}

static int do_pmic_cpufreq(int argc, char *const argv[])
{
	if (argc < 3)
		return CMD_RET_USAGE;

	int freq = simple_strtoul(argv[2], NULL, 10);
	int target_mv = 0;

	/* Berdasarkan OPP Table dari dtb_pabrik.dts */
	if (freq <= 600) target_mv = 787;
	else if (freq <= 700) target_mv = 812;
	else if (freq <= 800) target_mv = 850;
	else if (freq <= 900) target_mv = 900;
	else if (freq <= 1000) target_mv = 950;
	else if (freq <= 1100) target_mv = 1012;
	else if (freq <= 1200) target_mv = 1050;
	else if (freq <= 1300) target_mv = 1112;
	else if (freq <= 1400) target_mv = 1125;
	else {
		printf("Frekuensi tidak dikenal (Maksimum 1400 MHz)\n");
		return CMD_RET_FAILURE;
	}

	printf("Mengatur tegangan DC3 (cpudvs) untuk %d MHz -> %d mV\n", freq, target_mv);

	char mv_str[10];
	sprintf(mv_str, "%d", target_mv);
	char *const set_args[] = { "pmic_apw", "set", "dc3", mv_str };
	return do_pmic_set(4, set_args);
}

static int do_pmic_dump(void)
{
	int i;
	printf("APW8889 Register Dump:\n");
	for (i = 0; i <= 0x1E; i++) {
		int val = i2c_read_reg(i);
		if (i % 8 == 0)
			printf("\n%02x: ", i);
		if (val < 0)
			printf("-- ");
		else
			printf("%02x ", val);
	}
	printf("\n");
	return CMD_RET_SUCCESS;
}

static int do_pmic_debug(void)
{
	u32 val;
	int timeout;

	printf("=== PMIC APW8889 I2C Debug ===\n\n");

	/* 1. Print ISO domain status */
	printf("[1] ISO Domain:\n");
	printf("  ISO_CLK_EN  (0x9800708C) = 0x%08x  (I2C0 clk = bit9)\n", readl(0x9800708C));
	printf("  ISO_SOFT_RST(0x98007088) = 0x%08x  (I2C0 rst = bit11)\n", readl(0x98007088));

	/* 2. Init controller */
	printf("\n[2] Inisialisasi I2C controller...\n");
	i2c_init_controller();

	/* 3. Dump I2C registers after init */
	printf("\n[3] I2C0 Register setelah init:\n");
	printf("  IC_CON          (0x00) = 0x%08x\n", readl(I2C_BASE + 0x00));
	printf("  IC_TAR          (0x04) = 0x%08x\n", readl(I2C_BASE + 0x04));
	printf("  IC_SS_SCL_HCNT  (0x14) = 0x%08x\n", readl(I2C_BASE + 0x14));
	printf("  IC_SS_SCL_LCNT  (0x18) = 0x%08x\n", readl(I2C_BASE + 0x18));
	printf("  IC_INTR_MASK    (0x30) = 0x%08x\n", readl(I2C_BASE + 0x30));
	printf("  IC_RAW_INTR     (0x34) = 0x%08x\n", readl(I2C_BASE + 0x34));
	printf("  IC_ENABLE       (0x6C) = 0x%08x\n", readl(I2C_BASE + 0x6C));
	printf("  IC_STATUS       (0x70) = 0x%08x\n", readl(I2C_BASE + 0x70));
	printf("  IC_TX_ABRT      (0x80) = 0x%08x\n", readl(I2C_BASE + 0x80));

	/* 4. Try a single read transaction step by step */
	printf("\n[4] Mencoba baca register 0x00 dari PMIC 0x%02x...\n", PMIC_ADDR);

	/* Write register address */
	printf("  -> Menulis reg addr 0x00 ke IC_DATA_CMD...\n");
	writel(0x00, IC_DATA_CMD);
	udelay(100);
	printf("     IC_STATUS     = 0x%08x\n", readl(I2C_BASE + 0x70));
	printf("     IC_RAW_INTR   = 0x%08x\n", readl(I2C_BASE + 0x34));
	val = readl(I2C_BASE + 0x80);
	printf("     IC_TX_ABRT    = 0x%08x (abort bits = 0x%05x)\n", val, val & 0x1FFFF);

	if (val & 0x1FFFF) {
		printf("  !! ABORT terdeteksi saat menulis address!\n");
		printf("     Bit 0 (7B_ADDR_NOACK) = %d\n", !!(val & 1));
		printf("     Bit 1 (10ADDR1_NOACK) = %d\n", !!(val & 2));
		printf("     Bit 3 (TXDATA_NOACK)  = %d\n", !!(val & 8));
		printf("     Bit 7 (SBYTE_ACKDET)  = %d\n", !!(val & 0x80));
		i2c_clear_abort();
		printf("  !! Kemungkinan: PMIC tidak merespons di alamat 0x%02x\n", PMIC_ADDR);
		printf("  !! Coba jalankan: pmic_apw scan\n");
		return CMD_RET_FAILURE;
	}

	/* Issue read command */
	printf("  -> Menulis READ+STOP ke IC_DATA_CMD...\n");
	writel((1 << 8) | (1 << 9), IC_DATA_CMD);

	/* Poll for data */
	printf("  -> Menunggu data dari PMIC...\n");
	timeout = 2000;
	while (timeout--) {
		val = readl(I2C_BASE + 0x80);
		if (val & 0x1FFFF) {
			printf("  !! ABORT saat read: TX_ABRT = 0x%08x\n", val);
			printf("     Bit 0 (7B_ADDR_NOACK) = %d\n", !!(val & 1));
			printf("     Bit 3 (TXDATA_NOACK)  = %d\n", !!(val & 8));
			i2c_clear_abort();
			return CMD_RET_FAILURE;
		}
		if (readl(IC_STATUS) & 0x8) { /* RFNE */
			val = readl(IC_DATA_CMD) & 0xFF;
			printf("  -> BERHASIL! Data = 0x%02x\n", val);
			return CMD_RET_SUCCESS;
		}
		udelay(10);
	}

	printf("  !! TIMEOUT - tidak ada data dari PMIC\n");
	printf("     IC_STATUS     = 0x%08x\n", readl(I2C_BASE + 0x70));
	printf("     IC_RAW_INTR   = 0x%08x\n", readl(I2C_BASE + 0x34));
	printf("     IC_TX_ABRT    = 0x%08x\n", readl(I2C_BASE + 0x80));

	return CMD_RET_FAILURE;
}

static int do_pmic_scanall(void)
{
	ulong bases[] = { 0x98007D00, 0x98007C00 };
	const char *names[] = { "I2C0", "I2C1" };
	/* Alamat power IC yang diketahui dari DTS */
	u32 pmic_addrs[] = { 0x12, 0x41 };
	const char *pmic_names[] = { "APW8889/G2237", "SY8827E" };
	int b, p, addr;
	u32 val;

	printf("=== Scan Jalur Power Controller RTD1619 ===\n\n");

	/* Konfigurasi Pinmux - BASE ISO = 0x9804E000 (dari DTS pinctrl@9804E000) */
	/* pmux_regoff=0x000 untuk gpio_12/13/14/15 */
	val = readl(0x9804E000);
	printf("PMUX 0x9804E000 sebelum = 0x%08x\n", val);
	/* gpio_12 [23:22]=1 (i2c0), gpio_13 [25:24]=1 (i2c0) */
	/* gpio_14 [27:26]=1 (i2c1), gpio_15 [29:28]=1 (i2c1) */
	val &= ~((3 << 22) | (3 << 24) | (3 << 26) | (3 << 28));
	val |=  ((1 << 22) | (1 << 24) | (1 << 26) | (1 << 28));
	writel(val, 0x9804E000);
	printf("PMUX 0x9804E000 setelah = 0x%08x\n", readl(0x9804E000));

	/* Pull-up (PCOF) base juga di 0x9804E000 + pcof_regoff */
	/* gpio_12: pcof_regoff=0x018, pcof_regbit=17 (PULEN=bit0, PULSEL=bit1) */
	/* gpio_13: pcof_regoff=0x018, pcof_regbit=21 */
	val = readl(0x9804E018);
	val |= (1 << 17) | (1 << 18) | (1 << 21) | (1 << 22);
	/* gpio_14: pcof_regoff=0x018, pcof_regbit=25 */
	/* gpio_15: pcof_regoff=0x018, pcof_regbit=29 */
	val |= (1 << 25) | (1 << 26) | (1 << 29) | (1 << 30);
	writel(val, 0x9804E018);

	/* Enable clock I2C0 (bit9) dan I2C1 (bit6) */
	val = readl(0x9800708C);
	val |= (1 << 9) | (1 << 6);
	writel(val, 0x9800708C);

	/* De-assert reset I2C0 (bit11) dan I2C1 (bit0) */
	val = readl(0x98007088);
	val |= (1 << 11) | (1 << 0);
	writel(val, 0x98007088);

	/* SDA Delay untuk I2C0 */
	val = readl(0x98007084);
	val &= ~0x11F;
	val |= (1 << 8) | 1;
	writel(val, 0x98007084);

	udelay(200);

	printf("\n--- Probe Power IC yang Diketahui ---\n");
	for (b = 0; b < 2; b++) {
		ulong base = bases[b];

		for (p = 0; p < 2; p++) {
			int timeout;

			/* Disable, configure, re-enable */
			writel(0, base + 0x6C);
			udelay(10);
			writel(0, base + 0x30);
			writel(0x63, base + 0x00); /* Standard speed, master */
			writel(pmic_addrs[p], base + 0x04);
			writel(0x020C, base + 0x14); /* SS_SCL_HCNT */
			writel(0x0213, base + 0x18); /* SS_SCL_LCNT */
			writel(0x1E, base + 0x7C);   /* SDA_HOLD */
			writel(1, base + 0x6C);
			udelay(100);

			/* Clear previous abort */
			readl(base + 0x54);

			/* Send read + stop */
			writel((1 << 8) | (1 << 9), base + 0x10);

			timeout = 3000;
			while (timeout--) {
				val = readl(base + 0x80);
				if (val & 0x1FFFF) break;
				if (readl(base + 0x70) & 0x8) {
					readl(base + 0x10);
					break;
				}
				udelay(10);
			}

			val = readl(base + 0x80);
			if (!(val & 0x1FFFF)) {
				printf("[%s] 0x%02x (%s) => DITEMUKAN!\n",
					names[b], pmic_addrs[p], pmic_names[p]);
			} else {
				printf("[%s] 0x%02x (%s) => tidak ada (ABRT=0x%05x)\n",
					names[b], pmic_addrs[p], pmic_names[p], val & 0x1FFFF);
				readl(base + 0x54);
			}

			writel(0, base + 0x6C);
			udelay(10);
		}
	}

	/* Full scan pada kedua bus */
	printf("\n--- Full I2C Bus Scan ---\n");
	for (b = 0; b < 2; b++) {
		ulong base = bases[b];
		int found = 0;

		printf("[%s] ", names[b]);
		for (addr = 0x03; addr <= 0x77; addr++) {
			int timeout;

			writel(0, base + 0x6C);
			udelay(5);
			writel(0, base + 0x30);
			writel(0x63, base + 0x00);
			writel(addr, base + 0x04);
			writel(0x020C, base + 0x14);
			writel(0x0213, base + 0x18);
			writel(0x1E, base + 0x7C);
			writel(1, base + 0x6C);
			udelay(50);

			readl(base + 0x54);
			writel((1 << 8) | (1 << 9), base + 0x10);

			timeout = 1000;
			while (timeout--) {
				val = readl(base + 0x80);
				if (val & 0x1FFFF) break;
				if (readl(base + 0x70) & 0x8) {
					readl(base + 0x10);
					break;
				}
				udelay(10);
			}

			val = readl(base + 0x80);
			if (!(val & 0x1FFFF)) {
				printf("0x%02x ", addr);
				found++;
			}
			readl(base + 0x54);
			writel(0, base + 0x6C);
		}
		if (!found) printf("(kosong)");
		printf("\n");
	}

	printf("\nI2C3-5 (MISC domain): tidak di-clock.\n");
	return 0;
}

static int do_pmic_scan(void)
{
	int addr, found = 0;

	printf("Scanning I2C bus 0 (0x98007D00)...\n");
	printf("     0  1  2  3  4  5  6  7  8  9  a  b  c  d  e  f\n");

	for (addr = 0; addr < 0x80; addr++) {
		u32 val;
		int timeout = 500;

		if (addr % 16 == 0)
			printf("%02x: ", addr);

		/* Skip reserved addresses */
		if (addr < 0x03 || addr > 0x77) {
			printf("   ");
			if (addr % 16 == 15) printf("\n");
			continue;
		}

		/* Re-init with this target address */
		writel(0, IC_ENABLE);
		udelay(10);
		writel(0x63, I2C_BASE + 0x00);
		writel(addr, I2C_BASE + 0x04);
		writel(1, IC_ENABLE);
		udelay(10);
		i2c_flush();

		/* Send a read command */
		writel((1 << 8) | (1 << 9), IC_DATA_CMD);

		while (timeout--) {
			val = readl(I2C_BASE + 0x80);
			if (val & 0x1FFFF) {
				break;
			}
			if (readl(IC_STATUS) & 0x8) {
				readl(IC_DATA_CMD); /* drain */
				break;
			}
			udelay(10);
		}

		val = readl(I2C_BASE + 0x80);
		if (!(val & 0x1FFFF) || (readl(IC_STATUS) & 0x8)) {
			/* Device responded */
			printf("%02x ", addr);
			found++;
		} else {
			printf("-- ");
			i2c_clear_abort();
		}

		if (addr % 16 == 15)
			printf("\n");

		/* Drain any remaining data */
		while (readl(IC_STATUS) & 0x8)
			readl(IC_DATA_CMD);
	}

	printf("\n%d device(s) ditemukan.\n", found);
	return CMD_RET_SUCCESS;
}

static int do_pmic_apw(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
	if (argc < 2)
		return CMD_RET_USAGE;

	if (!strcmp(argv[1], "status"))
		return do_pmic_status();
	else if (!strcmp(argv[1], "get"))
		return do_pmic_get(argc, argv);
	else if (!strcmp(argv[1], "set"))
		return do_pmic_set(argc, argv);
	else if (!strcmp(argv[1], "cpufreq"))
		return do_pmic_cpufreq(argc, argv);
	else if (!strcmp(argv[1], "dump"))
		return do_pmic_dump();
	else if (!strcmp(argv[1], "debug"))
		return do_pmic_debug();
	else if (!strcmp(argv[1], "scan"))
		return do_pmic_scan();
	else if (!strcmp(argv[1], "scanall"))
		return do_pmic_scanall();

	printf("Usage:\n");
	printf("pmic_apw status                 - Tampilkan status semua tegangan PMIC\n");
	printf("pmic_apw get <rail>            - Baca tegangan rail tertentu (dc1-dc6, ldo1)\n");
	printf("pmic_apw set <rail> <mV>       - Atur tegangan rail dalam millivolt\n");
	printf("pmic_apw cpufreq <MHz>         - Set tegangan CPU sesuai OPP table\n");
	printf("pmic_apw dump                  - Dump seluruh register APW8889\n");
	printf("pmic_apw debug                 - Debug register I2C0\n");
	printf("pmic_apw scan                  - Scan perangkat di I2C0\n");
	printf("pmic_apw scanall               - Cari PMIC di semua I2C controller\n\n");
	return 0;
}

U_BOOT_CMD(
	pmic_apw, 4, 1, do_pmic_apw,
	"Kontrol PMIC Anpec APW8889 (I2C) - RTD1619",
	"status | get <rail> | set <rail> <mV> | cpufreq <MHz> | dump | debug | scan | scanall"
);
