/*
 * cmd/usb_power.c - RTD1619 Power Control via SMC + ISO direct write
 *
 * Menginisialisasi port hardware (USB, Ethernet, UART, dll) dari U-Boot (EL2) 
 * tanpa perlu menjalankan inisialisasi di Little Kernel (EL3) terlebih dahulu.
 *
 * Cara kerja:
 *   1. Register CRT (0x98000000) dikunci oleh TrustZone di EL3
 *      → Kita akses via SMC call ke ATF (function ID: 0x8400ffff/0x8400fffe)
 *   2. Register ISO (0x98007000) bisa diakses langsung dari EL2
 *      → Kita tulis langsung (writel/readl)
 *
 * Referensi SMC function ID ditemukan di:
 *   linux-7.1.3/drivers/soc/realtek/common/rtk_mmio.c (crt_regs[])
 *
 * Copyright (C) 2026
 */

#include <command.h>
#include <vsprintf.h>
#include <asm/io.h>
#include <linux/delay.h>
#include <linux/string.h>

/* ──────────── SMC Function IDs (dari ATF RTD16xx) ──────────── */
#define SMC_CRT_READ    0x8400fffe  /* Read:  smc(0x8400fffe, phys_addr) → x0=value */
#define SMC_CRT_WRITE   0x8400ffff  /* Write: smc(0x8400ffff, phys_addr, value)      */

/* ──────────── CRT Domain (0x98000000) — DIKUNCI, akses via SMC ──────────── */
#define CRT_BASE        0x98000000
#define CRT_SOFT_RST1   (CRT_BASE + 0x000)  /* Soft Reset 1 */
#define CRT_SOFT_RST2   (CRT_BASE + 0x004)  /* Soft Reset 2 */
#define CRT_SOFT_RST4   (CRT_BASE + 0x00C)  /* Soft Reset 4 */
#define CRT_SOFT_RST6   (CRT_BASE + 0x014)  /* Soft Reset 6 */
#define CRT_CLK_EN1     (CRT_BASE + 0x050)  /* Clock Enable 1 */
#define CRT_CLK_EN2     (CRT_BASE + 0x054)  /* Clock Enable 2 */

/* ──────────── ISO Domain (0x98007000) — TERBUKA, akses langsung ──────────── */
#define ISO_BASE        0x98007000
#define ISO_SOFT_RST    0x98007088  /* ISO Soft Reset */
#define ISO_CLK_EN      0x9800708C  /* ISO Clock Enable */
#define ISO_USB_PWRGATE 0x98007FB0  /* ISO USB Power Gate */

/*
 * ISO_SOFT_RST (0x98007088) - Reset bits
 * Bit 1 = de-assert reset (aktif), Bit 0 = assert reset (mati)
 */
#define RSTN_VFD            BIT(0)
#define RSTN_IR             BIT(1)
#define RSTN_CEC0           BIT(2)
#define RSTN_CEC1           BIT(3)
#define RSTN_DP             BIT(4)
#define RSTN_CBUSTX         BIT(5)
#define RSTN_CBUSRX         BIT(6)
#define RSTN_EFUSE          BIT(7)
#define RSTN_UR0            BIT(8)
#define RSTN_GMAC           BIT(9)
#define RSTN_GPHY           BIT(10)
#define RSTN_I2C_0          BIT(11)
#define RSTN_I2C_1          BIT(12)
#define RSTN_CBUS           BIT(13)
#define RSTN_USB_DRD        BIT(14)
#define RSTN_USB_HOST       BIT(15)
#define RSTN_USB_PHY_0      BIT(16)
#define RSTN_USB_PHY_1      BIT(17)
#define RSTN_USB_PHY_2      BIT(18)
#define RSTN_USB            BIT(19)
#define RSTN_TYPE_C         BIT(20)
#define RSTN_USB_U3_HOST    BIT(21)
#define RSTN_USB3_PHY0_POW  BIT(22)
#define RSTN_USB3_P0_MDIO   BIT(23)
#define RSTN_USB3_PHY1_POW  BIT(24)
#define RSTN_USB3_P1_MDIO   BIT(25)

#define ISO_RESET_ALL_MASK  (RSTN_VFD | RSTN_IR | RSTN_CEC0 | RSTN_CEC1 | \
                             RSTN_DP | RSTN_CBUSTX | RSTN_CBUSRX | \
                             RSTN_EFUSE | RSTN_UR0 | RSTN_GMAC | RSTN_GPHY | \
                             RSTN_I2C_0 | RSTN_I2C_1 | RSTN_CBUS | \
                             RSTN_USB_DRD | RSTN_USB_HOST | RSTN_USB_PHY_0 | \
                             RSTN_USB_PHY_1 | RSTN_USB_PHY_2 | RSTN_USB | \
                             RSTN_TYPE_C | RSTN_USB_U3_HOST | \
                             RSTN_USB3_PHY0_POW | RSTN_USB3_P0_MDIO | \
                             RSTN_USB3_PHY1_POW | RSTN_USB3_P1_MDIO)

/*
 * ISO_CLK_EN (0x9800708C) - Clock bits
 * Bit 1 = clock enabled, Bit 0 = clock disabled
 */
#define CLK_EN_MISC_MIX     BIT(0)
#define CLK_EN_MISC_VFD     BIT(1)
#define CLK_EN_MISC_CEC0    BIT(2)
#define CLK_EN_CBUSRX_SYS   BIT(3)
#define CLK_EN_CBUSTX_SYS   BIT(4)
#define CLK_EN_CBUS_SYS     BIT(5)
#define CLK_EN_CBUS_OSC     BIT(6)
#define CLK_EN_MISC_IR      BIT(7)
#define CLK_EN_MISC_UR0     BIT(8)
#define CLK_EN_I2C0         BIT(9)
#define CLK_EN_I2C1         BIT(10)
#define CLK_EN_ETN_250M     BIT(11)
#define CLK_EN_ETN_SYS      BIT(12)
#define CLK_EN_USB_DRD      BIT(13)
#define CLK_EN_USB_HOST     BIT(14)
#define CLK_EN_USB_U3_HOST  BIT(15)
#define CLK_EN_USB          BIT(16)

#define ISO_CLK_ALL_MASK    (CLK_EN_MISC_MIX | CLK_EN_MISC_VFD | \
                             CLK_EN_MISC_CEC0 | CLK_EN_CBUSRX_SYS | \
                             CLK_EN_CBUSTX_SYS | CLK_EN_CBUS_SYS | \
                             CLK_EN_CBUS_OSC | CLK_EN_MISC_IR | \
                             CLK_EN_MISC_UR0 | CLK_EN_I2C0 | CLK_EN_I2C1 | \
                             CLK_EN_ETN_250M | CLK_EN_ETN_SYS | \
                             CLK_EN_USB_DRD | CLK_EN_USB_HOST | \
                             CLK_EN_USB_U3_HOST | CLK_EN_USB)

/* ──────────── SMC Call Functions ──────────── */

static unsigned long smc_call(unsigned long fid, unsigned long a1, unsigned long a2)
{
    register unsigned long x0 asm("x0") = fid;
    register unsigned long x1 asm("x1") = a1;
    register unsigned long x2 asm("x2") = a2;
    register unsigned long x3 asm("x3");

    asm volatile(
        "smc #0\n"
        : "+r" (x0), "+r" (x1), "+r" (x2), "=r" (x3)
        :
        : "memory"
    );

    return x0;
}

/* Baca register CRT yang dikunci via SMC ke ATF */
static u32 crt_read(unsigned long addr)
{
    return (u32)smc_call(SMC_CRT_READ, addr, 0);
}

/* Tulis register CRT yang dikunci via SMC ke ATF */
static void crt_write(unsigned long addr, u32 val)
{
    smc_call(SMC_CRT_WRITE, addr, val);
}

/* ──────────── Helper: Print bit status ──────────── */

struct bit_desc {
    u32 mask;
    const char *name;
};

static const struct bit_desc rst_bits[] = {
    { RSTN_VFD,           "VFD (Panel)  " },
    { RSTN_IR,            "IR (Remote)  " },
    { RSTN_CEC0,          "HDMI CEC0    " },
    { RSTN_CEC1,          "HDMI CEC1    " },
    { RSTN_DP,            "DisplayPort  " },
    { RSTN_CBUSTX,        "CBUS TX      " },
    { RSTN_CBUSRX,        "CBUS RX      " },
    { RSTN_EFUSE,         "eFUSE        " },
    { RSTN_UR0,           "UART 0 (Konsol)" },
    { RSTN_GMAC,          "GMAC (LAN)   " },
    { RSTN_GPHY,          "GPHY (LAN)   " },
    { RSTN_I2C_0,         "I2C 0        " },
    { RSTN_I2C_1,         "I2C 1        " },
    { RSTN_CBUS,          "CBUS Control " },
    { RSTN_USB_DRD,       "USB_DRD      " },
    { RSTN_USB_HOST,      "USB_HOST     " },
    { RSTN_USB_PHY_0,     "USB_PHY_0    " },
    { RSTN_USB_PHY_1,     "USB_PHY_1    " },
    { RSTN_USB_PHY_2,     "USB_PHY_2    " },
    { RSTN_USB,           "USB          " },
    { RSTN_TYPE_C,        "TYPE_C       " },
    { RSTN_USB_U3_HOST,   "USB_U3_HOST  " },
    { RSTN_USB3_PHY0_POW, "USB3_PHY0_POW" },
    { RSTN_USB3_P0_MDIO,  "USB3_P0_MDIO " },
    { RSTN_USB3_PHY1_POW, "USB3_PHY1_POW" },
    { RSTN_USB3_P1_MDIO,  "USB3_P1_MDIO " },
};

static const struct bit_desc clk_bits[] = {
    { CLK_EN_MISC_MIX,    "MISC MIX     " },
    { CLK_EN_MISC_VFD,    "VFD (Panel)  " },
    { CLK_EN_MISC_CEC0,   "HDMI CEC0    " },
    { CLK_EN_CBUSRX_SYS,  "CBUS RX SYS  " },
    { CLK_EN_CBUSTX_SYS,  "CBUS TX SYS  " },
    { CLK_EN_CBUS_SYS,    "CBUS SYS     " },
    { CLK_EN_CBUS_OSC,    "CBUS OSC     " },
    { CLK_EN_MISC_IR,     "IR (Remote)  " },
    { CLK_EN_MISC_UR0,    "UART 0 (Konsol)" },
    { CLK_EN_I2C0,        "I2C 0        " },
    { CLK_EN_I2C1,        "I2C 1        " },
    { CLK_EN_ETN_250M,    "LAN (250M)   " },
    { CLK_EN_ETN_SYS,     "LAN (SYS)    " },
    { CLK_EN_USB_DRD,     "USB_DRD      " },
    { CLK_EN_USB_HOST,    "USB_HOST     " },
    { CLK_EN_USB_U3_HOST, "USB_U3_HOST  " },
    { CLK_EN_USB,         "USB          " },
};

static void print_bits(const char *title, u32 val, const struct bit_desc *bits, int count)
{
    int i;
    printf("\n%s (value: 0x%08x)\n", title, val);
    printf("  %-16s %s\n", "Nama", "Status");
    printf("  %-16s %s\n", "────────────────", "──────");
    for (i = 0; i < count; i++) {
        int active = !!(val & bits[i].mask);
        printf("  %-16s %s\n", bits[i].name,
               active ? "✓ AKTIF" : "✗ MATI");
    }
}

/* ──────────── Subcommand: status ──────────── */

static int do_usb_power_status(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
    u32 iso_rst, iso_clk, iso_pwrgate;
    u32 crt_rst1, crt_rst2, crt_clken1, crt_clken2;

    printf("===================================================\n");
    printf("  RTD1619 Hardware ISO Status Report\n");
    printf("===================================================\n");

    /* ISO domain — direct read */
    iso_rst     = readl(ISO_SOFT_RST);
    iso_clk     = readl(ISO_CLK_EN);
    iso_pwrgate = readl(ISO_USB_PWRGATE);

    print_bits("ISO Reset (0x98007088)", iso_rst, rst_bits, ARRAY_SIZE(rst_bits));
    print_bits("ISO Clock (0x9800708C)", iso_clk, clk_bits, ARRAY_SIZE(clk_bits));
    printf("\nISO USB Power Gate (0x98007FB0): 0x%08x\n", iso_pwrgate);

    /* CRT domain — via SMC */
    printf("\n-- CRT Domain (via SMC ke EL3) --\n");
    crt_rst1   = crt_read(CRT_SOFT_RST1);
    crt_rst2   = crt_read(CRT_SOFT_RST2);
    crt_clken1 = crt_read(CRT_CLK_EN1);
    crt_clken2 = crt_read(CRT_CLK_EN2);

    printf("  CRT Soft Reset 1  (0x98000000): 0x%08x\n", crt_rst1);
    printf("  CRT Soft Reset 2  (0x98000004): 0x%08x\n", crt_rst2);
    printf("  CRT Clock Enable 1 (0x98000050): 0x%08x\n", crt_clken1);
    printf("  CRT Clock Enable 2 (0x98000054): 0x%08x\n", crt_clken2);

    printf("\n===================================================\n");
    return 0;
}

/* ──────────── Global API ──────────── */

/* ──────────── Konfigurasi GPIO VBUS ──────────── */
#define GPIO_BANK_A_DIR_REG  0x98007100
#define GPIO_BANK_A_DATO_REG 0x98007104
#define GPIO_BANK_B_DIR_REG  0x98007118
#define GPIO_BANK_B_DATO_REG 0x9800711c

void rtk_usb_power_off_silent(void)
{
    u32 val;
    const u32 USB_CLK_MASK = CLK_EN_USB_DRD | CLK_EN_USB_HOST | CLK_EN_USB_U3_HOST | CLK_EN_USB;
    const u32 USB_RST_MASK = RSTN_USB_DRD | RSTN_USB_HOST | RSTN_USB_PHY_0 | \
                             RSTN_USB_PHY_1 | RSTN_USB_PHY_2 | RSTN_USB | \
                             RSTN_TYPE_C | RSTN_USB_U3_HOST | \
                             RSTN_USB3_PHY0_POW | RSTN_USB3_P0_MDIO | \
                             RSTN_USB3_PHY1_POW | RSTN_USB3_P1_MDIO;

    /* 1. Matikan VBUS Listrik Fisik (GPIO) */
    val = readl(GPIO_BANK_A_DATO_REG);
    val &= ~0x00800000; /* Pin 23 LOW */
    writel(val, GPIO_BANK_A_DATO_REG);
    
    val = readl(GPIO_BANK_B_DATO_REG);
    val &= ~0x00030000; /* Pin 48, 49 LOW */
    writel(val, GPIO_BANK_B_DATO_REG);

    /* Tunggu VBUS discharge sepenuhnya sebelum matikan controller */
    mdelay(200);

    /* 2. Matikan ISO Power Gate USB */
    writel(0x00000000, ISO_USB_PWRGATE);
    udelay(100);

    /* 3. Assert Reset USB (Set bit ke 0) tanpa menyentuh LAN/lainnya */
    val = readl(ISO_SOFT_RST);
    val &= ~USB_RST_MASK;
    writel(val, ISO_SOFT_RST);
    udelay(100);

    /* 4. Matikan Clock USB (Set bit ke 0) tanpa menyentuh LAN/lainnya */
    val = readl(ISO_CLK_EN);
    val &= ~USB_CLK_MASK;
    writel(val, ISO_CLK_EN);
    udelay(100);
}

/*
 * rtk_usb_clock_off_silent() - Kebalikan dari rtk_iso_power_on_silent()
 *
 * Mematikan SEMUA clock USB dan assert reset di ISO + CRT domain,
 * TAPI VBUS listrik (GPIO) TETAP MENYALA.
 *
 * Berguna saat ingin "melepaskan" controller USB tanpa mencabut
 * power fisik ke device yang terhubung.
 *
 * Urutan: kebalikan dari power_on
 *   1. CRT Reset Assert (set bit reset USB)
 *   2. CRT Clock Disable (clear bit clock USB)
 *   3. ISO USB Power Gate OFF
 *   4. ISO Reset Assert (clear bit reset USB)
 *   5. ISO Clock Disable (clear bit clock USB)
 *   6. GPIO VBUS — TIDAK DISENTUH (tetap HIGH)
 */
void rtk_usb_clock_off_silent(void)
{
    u32 val;
    const u32 USB_CLK_MASK = CLK_EN_USB_DRD | CLK_EN_USB_HOST |
                             CLK_EN_USB_U3_HOST | CLK_EN_USB;
    const u32 USB_RST_MASK = RSTN_USB_DRD | RSTN_USB_HOST |
                             RSTN_USB_PHY_0 | RSTN_USB_PHY_1 |
                             RSTN_USB_PHY_2 | RSTN_USB |
                             RSTN_TYPE_C | RSTN_USB_U3_HOST |
                             RSTN_USB3_PHY0_POW | RSTN_USB3_P0_MDIO |
                             RSTN_USB3_PHY1_POW | RSTN_USB3_P1_MDIO;

    /* ── CRT Domain (via SMC) — matikan dulu karena paling "atas" ── */

    /*
     * 1. CRT Reset Assert USB
     *    Kebalikan dari langkah 5 di power_on:
     *    Set bit 0x354 di RST1 dan 0x3C di RST2 (assert reset)
     */
    val = crt_read(CRT_SOFT_RST1);
    crt_write(CRT_SOFT_RST1, val | 0x354);
    val = crt_read(CRT_SOFT_RST2);
    crt_write(CRT_SOFT_RST2, val | 0x3C);
    mdelay(2);

    /*
     * 2. CRT Clock Disable USB
     *    Kebalikan dari langkah 4 di power_on:
     *    Clear bit 0x40150151 di 0x98000008
     */
    val = crt_read(0x98000008);
    val &= ~0x40150151;
    crt_write(0x98000008, val);
    udelay(100);

    /* ── ISO Domain (akses langsung) ── */

    /* 3. Matikan ISO USB Power Gate */
    writel(0x00000000, ISO_USB_PWRGATE);
    udelay(100);

    /* 4. Assert Reset USB di ISO (clear bit = assert reset) */
    val = readl(ISO_SOFT_RST);
    val &= ~USB_RST_MASK;
    writel(val, ISO_SOFT_RST);
    udelay(100);

    /* 5. Matikan Clock USB di ISO (clear bit = clock off) */
    val = readl(ISO_CLK_EN);
    val &= ~USB_CLK_MASK;
    writel(val, ISO_CLK_EN);
    udelay(100);

    /*
     * 6. GPIO VBUS — SENGAJA TIDAK DISENTUH
     *    Pin 23 (Bank A), Pin 48/49 (Bank B) tetap HIGH
     *    agar listrik 5V ke device USB tetap mengalir.
     */
}

void rtk_iso_power_on_silent(void)
{
    u32 val;

    /* ── ISO Domain (akses langsung OK dari EL2) ── */

    /* 1. ISO Clock Enable */
    val = readl(ISO_CLK_EN);
    val |= ISO_CLK_ALL_MASK;
    writel(val, ISO_CLK_EN);
    udelay(100);

    /* 2. ISO Reset De-assert */
    val = readl(ISO_SOFT_RST);
    val |= ISO_RESET_ALL_MASK;
    writel(val, ISO_SOFT_RST);
    udelay(100);

    /* 3. USB Power Gate */
    writel(0x0ff00073, ISO_USB_PWRGATE);
    udelay(100);

    /* ── CRT Domain (WAJIB via SMC! writel() ke 0x98000000 di-ignore di EL2) ── */

    /*
     * 4. CRT Clock Enable via SMC
     *    Nilai dari dump LK yang sudah berjalan:
     *    - 0x98000008 (SYS_CLOCK_ENABLE):  0x50150151
     *    - 0x9800000C (SYS_CLOCK_ENABLE1): 0x40000000
     *    Kita pakai read-modify-write agar tidak menimpa bit lain.
     */
    val = crt_read(0x98000008);
    val |= 0x40150151;
    crt_write(0x98000008, val);

    /* LK set 0x9800000C to 0x00000000, so we just clear it or leave it. */
    val = crt_read(0x9800000C);
    val &= ~0x40000000; /* Jangan set bit ini karena di LK bernilai 0 */
    crt_write(0x9800000C, val);
    udelay(100);

    /*
     * 5. CRT Reset Toggle via SMC
     *    Bit 0x354 di RST1 dan 0x3C di RST2 adalah bit reset USB.
     *    Sequence: Assert (set bit) → delay → De-assert (clear bit)
     */
    val = crt_read(CRT_SOFT_RST1);
    crt_write(CRT_SOFT_RST1, val | 0x354);
    val = crt_read(CRT_SOFT_RST2);
    crt_write(CRT_SOFT_RST2, val | 0x3C);
    mdelay(2);

    val = crt_read(CRT_SOFT_RST1);
    crt_write(CRT_SOFT_RST1, val & ~0x354);
    val = crt_read(CRT_SOFT_RST2);
    crt_write(CRT_SOFT_RST2, val & ~0x3C);
    mdelay(10);

    /* ── GPIO VBUS Power (akses langsung OK) ── */

    /* 6. GPIO Bank A — Pin 23 HIGH (Port 0 DRD VBUS) */
    val = readl(GPIO_BANK_A_DIR_REG);
    val |= 0x00800000;
    writel(val, GPIO_BANK_A_DIR_REG);

    val = readl(GPIO_BANK_A_DATO_REG);
    val |= 0x00800000;
    writel(val, GPIO_BANK_A_DATO_REG);

    /* 7. GPIO Bank B — Pin 48,49 HIGH (Port 1,2 VBUS), Pin 58 LOW */
    val = readl(GPIO_BANK_B_DIR_REG);
    val |= 0x04030000; /* Pin 48, 49, 58 Output */
    writel(val, GPIO_BANK_B_DIR_REG);

    val = readl(GPIO_BANK_B_DATO_REG);
    val |= 0x00030000;  /* Pin 48, 49 HIGH */
    val &= ~0x04000000; /* Pin 58 LOW */
    writel(val, GPIO_BANK_B_DATO_REG);

    mdelay(10); // Dikurangi dari 1000ms agar booting tidak nge-hang
}

/* ──────────── Subcommand: on ──────────── */

static int do_usb_power_on(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
    u32 val;

    printf("===================================================\n");
    printf("  RTD1619 ISO Hardware ON -- Memulai inisialisasi...\n");
    printf("===================================================\n");

    /* ── Langkah 1: Aktifkan Clock di ISO domain ── */
    printf("\n[1/4] Mengaktifkan ISO Clock (0x9800708C)...\n");
    val = readl(ISO_CLK_EN);
    printf("  Sebelum: 0x%08x\n", val);
    val |= ISO_CLK_ALL_MASK;
    writel(val, ISO_CLK_EN);
    udelay(100);
    printf("  Sesudah: 0x%08x\n", readl(ISO_CLK_EN));

    /* ── Langkah 2: De-assert Reset di ISO domain ── */
    printf("\n[2/4] De-assert ISO Reset (0x98007088)...\n");
    val = readl(ISO_SOFT_RST);
    printf("  Sebelum: 0x%08x\n", val);
    val |= ISO_RESET_ALL_MASK;
    writel(val, ISO_SOFT_RST);
    udelay(100);
    printf("  Sesudah: 0x%08x\n", readl(ISO_SOFT_RST));

    /* ── Langkah 3: Set ISO USB Power Gate ── */
    printf("\n[3/4] Mengatur USB Power Gate (ISO 0x98007FB0)...\n");
    printf("  Sebelum: 0x%08x\n", readl(ISO_USB_PWRGATE));
    writel(0x0ff00073, ISO_USB_PWRGATE);
    udelay(100);
    printf("  Sesudah: 0x%08x\n", readl(ISO_USB_PWRGATE));

    /* ── Langkah 3.5: Set GPIO VBUS (Bank A & B) ── */
    printf("\n[3.5/4] Mengatur VBUS GPIO (Bank A Pin 23, Bank B Pin 48,49)...\n");
    
    val = readl(GPIO_BANK_A_DIR_REG);
    val |= 0x00800000;
    writel(val, GPIO_BANK_A_DIR_REG);
    val = readl(GPIO_BANK_A_DATO_REG);
    val |= 0x00800000;
    writel(val, GPIO_BANK_A_DATO_REG);

    val = readl(GPIO_BANK_B_DIR_REG);
    val |= 0x04030000;
    writel(val, GPIO_BANK_B_DIR_REG);
    val = readl(GPIO_BANK_B_DATO_REG);
    val |= 0x00030000;
    val &= ~0x04000000;
    writel(val, GPIO_BANK_B_DATO_REG);

    /* ── Langkah 4: Pastikan CRT clock/reset tidak memblokir ── */
    printf("\n[4/4] Memverifikasi CRT register via SMC ke EL3...\n");

    val = crt_read(CRT_CLK_EN1);
    printf("  CRT CLK_EN1 (0x98000050): 0x%08x\n", val);
    val = crt_read(CRT_CLK_EN2);
    printf("  CRT CLK_EN2 (0x98000054): 0x%08x\n", val);
    val = crt_read(CRT_SOFT_RST1);
    printf("  CRT RST1   (0x98000000): 0x%08x\n", val);

    /* Tunggu stabilisasi */
    mdelay(10);

    printf("\n===================================================\n");
    printf("  ISO Hardware ON selesai!\n");
    printf("  Semua komponen (USB, LAN, IR, I2C, VFD) telah menyala.\n");
    printf("===================================================\n");

    return 0;
}

/* ──────────── Subcommand: off ──────────── */

static int do_usb_power_off(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
    u32 val;
    printf("===================================================\n");
    printf("  Mematikan SEMUA perangkat ISO domain...\n");
    
    /* 1. Matikan VBUS Listrik Fisik (GPIO) */
    val = readl(GPIO_BANK_A_DATO_REG);
    val &= ~0x00800000; /* Pin 23 LOW */
    writel(val, GPIO_BANK_A_DATO_REG);
    
    val = readl(GPIO_BANK_B_DATO_REG);
    val &= ~0x00030000; /* Pin 48, 49 LOW */
    writel(val, GPIO_BANK_B_DATO_REG);

    /* 2. Matikan USB Power Gate */
    writel(0x00000000, ISO_USB_PWRGATE);
    
    /* 3. Assert Reset (Set 0 untuk mematikan) */
    writel((u32)~ISO_RESET_ALL_MASK, ISO_SOFT_RST);
    
    /* 4. Matikan Clock (Set 0 untuk mematikan) */
    writel((u32)~ISO_CLK_ALL_MASK, ISO_CLK_EN);
    
    printf("  SELESAI. Semua power ISO (USB/LAN/VFD) mati.\n");
    printf("===================================================\n");
    return 0;
}

/* ──────────── Subcommand: usb_off ──────────── */

static int do_usb_power_usb_off(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
    printf("===================================================\n");
    printf("  Mematikan Power USB Saja...\n");

    rtk_usb_power_off_silent();

    printf("  SELESAI. Port USB mati, komponen lain tetap menyala.\n");
    printf("===================================================\n");
    return 0;
}

/* ──────────── Subcommand: clk_off ──────────── */

static int do_usb_power_clk_off(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
    printf("===================================================\n");
    printf("  Mematikan Clock/Reset USB (VBUS listrik tetap ON)...\n");

    rtk_usb_clock_off_silent();

    printf("  SELESAI. Clock USB mati, VBUS 5V tetap menyala.\n");
    printf("===================================================\n");
    return 0;
}

static unsigned long parse_hex(const char *str)
{
    unsigned long val = 0;
    if (str[0] == '0' && (str[1] == 'x' || str[1] == 'X'))
        str += 2;
    while (*str) {
        char c = *str++;
        if (c >= '0' && c <= '9')
            val = (val << 4) | (c - '0');
        else if (c >= 'a' && c <= 'f')
            val = (val << 4) | (c - 'a' + 10);
        else if (c >= 'A' && c <= 'F')
            val = (val << 4) | (c - 'A' + 10);
        else
            break;
    }
    return val;
}

/* ──────────── Subcommand: crt_write ──────────── */

static int do_usb_power_crt(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
    unsigned long addr, val;

    if (argc < 4) {
        printf("Usage: usb_power crt <address> <value>\n");
        printf("Contoh: usb_power crt 98000050 FFFFFFFF\n");
        printf("  -> Menulis 0xFFFFFFFF ke CRT 0x98000050 via SMC\n");
        return CMD_RET_USAGE;
    }

    addr = parse_hex(argv[2]);
    val  = parse_hex(argv[3]);

    printf("SMC Write ke EL3: addr=0x%08lx, val=0x%08lx\n", addr, val);
    printf("  Sebelum: 0x%08x\n", crt_read(addr));
    crt_write(addr, (u32)val);
    udelay(100);
    printf("  Sesudah: 0x%08x\n", crt_read(addr));

    return 0;
}

/* ──────────── Subcommand: crt_read ──────────── */

static int do_usb_power_crt_read(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
    unsigned long addr;

    if (argc < 3) {
        printf("Usage: usb_power read <address>\n");
        printf("Contoh: usb_power read 98000050\n");
        return CMD_RET_USAGE;
    }

    addr = parse_hex(argv[2]);
    printf("SMC Read dari EL3: addr=0x%08lx -> 0x%08x\n", addr, crt_read(addr));

    return 0;
}

/* ──────────── Subcommand: dump_el3 ──────────── */

static int do_usb_power_dump_el3(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
    unsigned long src_addr, dest_addr, size;
    unsigned long i;

    if (argc < 5) {
        printf("Usage: usb_power dump_el3 <src_secure_addr> <dest_ram_addr> <size_bytes>\n");
        printf("Contoh: usb_power dump_el3 0x7e73a000 0x08000000 0x100000\n");
        printf("  -> Membaca 1MB dari TrustZone 0x7e73a000 ke RAM 0x08000000\n");
        return CMD_RET_USAGE;
    }

    src_addr = parse_hex(argv[2]);
    dest_addr = parse_hex(argv[3]);
    size = parse_hex(argv[4]);

    printf("Memulai EL3 Memory Dump...\n");
    printf("  Source (Secure) : 0x%08lx\n", src_addr);
    printf("  Dest (RAM)      : 0x%08lx\n", dest_addr);
    printf("  Size            : 0x%08lx bytes\n", size);

    /* Baca setiap 4 byte (32-bit) dari EL3 dan tulis langsung ke RAM */
    for (i = 0; i < size; i += 4) {
        u32 val = crt_read(src_addr + i);
        *((volatile u32 *)(dest_addr + i)) = val;

        /* Print progress setiap 1MB agar tidak disangka hang */
        if ((i > 0) && (i % 0x100000 == 0)) {
            printf("  Tersalin: %lu MB...\n", i / 0x100000);
        }
    }

    printf("Berhasil menyalin %lu bytes!\n", size);
    printf("Silakan simpan ke Flashdisk dengan perintah:\n");
    printf("  fatwrite usb 0:1 0x%08lx dump_el3.bin 0x%08lx\n", dest_addr, size);

    return 0;
}

/* ──────────── Main Command Handler ──────────── */

static int do_usb_power(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
    if (argc < 2)
        return CMD_RET_USAGE;

    if (!strcmp(argv[1], "status"))
        return do_usb_power_status(cmdtp, flag, argc, argv);
    else if (!strcmp(argv[1], "on"))
        return do_usb_power_on(cmdtp, flag, argc, argv);
    else if (!strcmp(argv[1], "off"))
        return do_usb_power_off(cmdtp, flag, argc, argv);
    else if (!strcmp(argv[1], "usb_off"))
        return do_usb_power_usb_off(cmdtp, flag, argc, argv);
    else if (!strcmp(argv[1], "clk_off"))
        return do_usb_power_clk_off(cmdtp, flag, argc, argv);
    else if (!strcmp(argv[1], "crt"))
        return do_usb_power_crt(cmdtp, flag, argc, argv);
    else if (!strcmp(argv[1], "read"))
        return do_usb_power_crt_read(cmdtp, flag, argc, argv);
    else if (!strcmp(argv[1], "dump_el3"))
        return do_usb_power_dump_el3(cmdtp, flag, argc, argv);
    else
        return CMD_RET_USAGE;

    return 0;
}

U_BOOT_CMD(
    usb_power, 5, 1, do_usb_power,
    "Kontrol daya ISO Hardware (USB, LAN, VFD, dll) via SMC ke EL3 + ISO direct",
    "status                 - Tampilkan status hardware\n"
    "usb_power on           - Nyalakan power USB, LAN, VFD, dll\n"
    "usb_power off          - Matikan semua clock dan reset di ISO domain\n"
    "usb_power usb_off      - Matikan power USB saja (LAN tetap menyala)\n"
    "usb_power clk_off      - Matikan clock USB saja (VBUS listrik tetap ON)\n"
    "usb_power crt <addr> <val> - Tulis register CRT via SMC (hex tanpa 0x)\n"
    "usb_power read <addr>  - Baca register apapun via SMC (hex tanpa 0x)\n"
    "usb_power dump_el3 <src> <dest> <size> - Copy memory EL3 ke RAM\n"
);

/* ──────────── Perintah Kustom: usb_vbus ──────────── */

static int do_usb_vbus(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
    u32 dir, data;

    if (argc < 2)
        return CMD_RET_USAGE;

    /* Set Pin 48 dan 49 sebagai Output (1) */
    dir = readl(GPIO_BANK_B_DIR_REG);
    dir |= 0x00030000;
    writel(dir, GPIO_BANK_B_DIR_REG);

    /* Baca nilai Data Out saat ini */
    data = readl(GPIO_BANK_B_DATO_REG);

    if (strcmp(argv[1], "on") == 0) {
        printf("Menyalakan 5V VBUS (GPIO 48 & 49 HIGH)...\n");
        data |= 0x00030000; /* Set High */
    } else if (strcmp(argv[1], "off") == 0) {
        printf("Mematikan 5V VBUS (GPIO 48 & 49 LOW)...\n");
        data &= ~0x00030000; /* Set Low */
    } else {
        return CMD_RET_USAGE;
    }

    /* Tembak langsung ke memori Register! */
    writel(data, GPIO_BANK_B_DATO_REG);
    
    return CMD_RET_SUCCESS;
}

U_BOOT_CMD(
    usb_vbus, 2, 1, do_usb_vbus,
    "Kontrol langsung MOSFET Listrik 5V USB via Register GPIO",
    "on  - Nyalakan Listrik VBUS (5V)\n"
    "off - Matikan Listrik VBUS (5V)"
);
