#include <command.h>
#include <asm/io.h>
#include <linux/delay.h>

static int do_usb_rtk(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
	u32 val;
	u32 addr;
	u32 found = 0;

	printf("RTK USB Ultimate Init & Scan...\n");

	printf("--- BEFORE ---\n");
	printf("SYS_SOFT_RESET1 (0x98000000): 0x%08x\n", readl((void *)(uintptr_t)0x98000000));
	printf("SYS_SOFT_RESET2 (0x98000004): 0x%08x\n", readl((void *)(uintptr_t)0x98000004));
	printf("SYS_CLOCK_ENABLE (0x98000008): 0x%08x\n", readl((void *)(uintptr_t)0x98000008));
	printf("SYS_CLOCK_ENABLE1 (0x9800000c): 0x%08x\n", readl((void *)(uintptr_t)0x9800000c));
	printf("ISO_USB_CTRL (0x98007FB0): 0x%08x\n", readl((void *)(uintptr_t)0x98007FB0));

	/* 1. Clone EXACT LK State */
	printf("\n--- CLONING LK STATE ---\n");
	writel(0x0ff00073, (void *)(uintptr_t)0x98007FB0);
	writel(0x50150151, (void *)(uintptr_t)0x98000008);
	writel(0x40000000, (void *)(uintptr_t)0x9800000c);
	
	/* Toggling Reset to LK State */
	writel(0x01450001 | 0x354, (void *)(uintptr_t)0x98000000);
	writel(0x00000114 | 0x3c, (void *)(uintptr_t)0x98000004);
	mdelay(2);
	writel(0x01450001, (void *)(uintptr_t)0x98000000);
	writel(0x00000114, (void *)(uintptr_t)0x98000004);
	mdelay(10);

	printf("\n--- AFTER ---\n");
	printf("SYS_SOFT_RESET1 (0x98000000): 0x%08x\n", readl((void *)(uintptr_t)0x98000000));
	printf("SYS_SOFT_RESET2 (0x98000004): 0x%08x\n", readl((void *)(uintptr_t)0x98000004));
	printf("SYS_CLOCK_ENABLE (0x98000008): 0x%08x\n", readl((void *)(uintptr_t)0x98000008));
	printf("SYS_CLOCK_ENABLE1 (0x9800000c): 0x%08x\n", readl((void *)(uintptr_t)0x9800000c));
	printf("ISO_USB_CTRL (0x98007FB0): 0x%08x\n", readl((void *)(uintptr_t)0x98007FB0));

	printf("\n--- CHECKING KNOWN IDS ---\n");
	printf("DWC3 ID (0x9802c120): 0x%08x\n", readl((void *)(uintptr_t)0x9802c120));
	printf("DWC3 ID (0x98028120): 0x%08x\n", readl((void *)(uintptr_t)0x98028120));
	printf("XHCI ID (0x98020000): 0x%08x\n", readl((void *)(uintptr_t)0x98020000));
	printf("XHCI ID (0x98029000): 0x%08x\n", readl((void *)(uintptr_t)0x98029000));
	printf("XHCI ID (0x98050000): 0x%08x\n", readl((void *)(uintptr_t)0x98050000));

	printf("\n--- PHY REGS ---\n");
	printf("PHY0 2.0 (0x98028280): 0x%08x\n", readl((void *)(uintptr_t)0x98028280));
	printf("PHY0 CTRL (0x98013214): 0x%08x\n", readl((void *)(uintptr_t)0x98013214));
	printf("PHY1 2.0 (0x98031280): 0x%08x\n", readl((void *)(uintptr_t)0x98031280));
	printf("PHY1 CTRL (0x98013c14): 0x%08x\n", readl((void *)(uintptr_t)0x98013c14));
	printf("PHY2 2.0 (0x98058280): 0x%08x\n", readl((void *)(uintptr_t)0x98058280));
	printf("PHY2 CTRL (0x98013e14): 0x%08x\n", readl((void *)(uintptr_t)0x98013e14));

	printf("\n--- SCANNING FOR DWC3 MAGIC (0x5533xxxx) ---\n");
	for (addr = 0x98020000; addr < 0x98060000; addr += 4) {
		val = readl((void *)(uintptr_t)addr);
		if ((val & 0xffff0000) == 0x55330000) {
			printf("FOUND DWC3 MAGIC AT 0x%08x : 0x%08x !!!\n", addr, val);
			found = 1;
		}
	}

	if (!found) {
		printf("Did not find any 0x5533xxxx in 0x98020000 - 0x98030000 space.\n");
	}
	
	return 0;
}

U_BOOT_CMD(
	usb_rtk, 1, 1, do_usb_rtk,
	"Ultimate RTK USB Initialization and Scanner",
	""
);
