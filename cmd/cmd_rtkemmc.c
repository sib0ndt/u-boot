#include <command.h>
#include <vsprintf.h>
#include <command.h>
#include <asm/io.h>
#include <asm/arch/rtkemmc.h>

static int do_rtkemmc_dump(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
	printf("==== RTK eMMC Register Dump ====\n");
	printf("CR_EMMC_CTRL         = 0x%08x\n", cr_readl(CR_EMMC_CTRL));
	printf("CR_EMMC_STATUS       = 0x%08x\n", cr_readl(CR_EMMC_STATUS));
	printf("CR_EMMC_CTYPE        = 0x%08x\n", cr_readl(CR_EMMC_CTYPE));
	printf("CR_EMMC_RINTSTS      = 0x%08x\n", cr_readl(CR_EMMC_RINTSTS));
	printf("CR_EMMC_INTMASK      = 0x%08x\n", cr_readl(CR_EMMC_INTMASK));
	printf("CR_EMMC_BMOD         = 0x%08x\n", cr_readl(CR_EMMC_BMOD));
	printf("CR_EMMC_FIFOTH       = 0x%08x\n", cr_readl(CR_EMMC_FIFOTH));
	printf("CR_EMMC_TMOUT        = 0x%08x\n", cr_readl(CR_EMMC_TMOUT));
	printf("CR_EMMC_CMD          = 0x%08x\n", cr_readl(CR_EMMC_CMD));
	printf("CR_EMMC_CMDARG       = 0x%08x\n", cr_readl(CR_EMMC_CMDARG));
	printf("CR_EMMC_UHSREG       = 0x%08x\n", cr_readl(CR_EMMC_UHSREG));
	printf("CR_EMMC_DDR_REG      = 0x%08x\n", cr_readl(CR_EMMC_DDR_REG));
	printf("CR_EMMC_CARD_THR_CTL = 0x%08x\n", cr_readl(CR_EMMC_CARD_THR_CTL));
	printf("CR_EMMC_CLKDIV       = 0x%08x\n", cr_readl(CR_EMMC_CLKDIV));
	printf("CR_EMMC_IDSTS        = 0x%08x\n", cr_readl(CR_EMMC_IDSTS));
	printf("CR_EMMC_DBADDR       = 0x%08x\n", cr_readl(CR_EMMC_DBADDR));
	printf("CR_EMMC_BYTCNT       = 0x%08x\n", cr_readl(CR_EMMC_BYTCNT));
	return 0;
}

U_BOOT_CMD(
	rtkemmc_dump, 1, 0, do_rtkemmc_dump,
	"Dump Realtek eMMC registers",
	""
);

static int do_rtkemmc_desc(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
	int i;
	unsigned int* desc = (unsigned int*)0x00300000;
	printf("==== RTK eMMC IDMAC Descriptors ====\n");
	printf("rw_descriptor base = %p\n", desc);
	for (i = 0; i < 4; i++) {
		printf("DESC[%d]: 0x%08x 0x%08x 0x%08x 0x%08x\n", i, 
			desc[i*4], desc[i*4+1], desc[i*4+2], desc[i*4+3]);
	}
	
	printf("\n==== RTK eMMC IP_DESC Registers ====\n");
	printf("CR_EMMC_IP_DESC0 = 0x%08x\n", cr_readl(CR_BASE_ADDR + 0x4a0));
	printf("CR_EMMC_IP_DESC1 = 0x%08x\n", cr_readl(CR_BASE_ADDR + 0x4a4));
	printf("CR_EMMC_IP_DESC2 = 0x%08x\n", cr_readl(CR_BASE_ADDR + 0x4a8));
	printf("CR_EMMC_IP_DESC3 = 0x%08x\n", cr_readl(CR_BASE_ADDR + 0x4ac));
	
	printf("\n==== FIFO Window Data (Top 4 words) ====\n");
	printf("FIFO[0]: 0x%08x\n", cr_readl(CR_BASE_ADDR + 0x200));
	printf("FIFO[1]: 0x%08x\n", cr_readl(CR_BASE_ADDR + 0x200));
	printf("FIFO[2]: 0x%08x\n", cr_readl(CR_BASE_ADDR + 0x200));
	printf("FIFO[3]: 0x%08x\n", cr_readl(CR_BASE_ADDR + 0x200));
	
	return 0;
}

U_BOOT_CMD(
	rtkemmc_desc, 1, 0, do_rtkemmc_desc,
	"Dump Realtek eMMC descriptors and FIFO",
	""
);

#include <mmc.h>
#include <malloc.h>

static const u8 tuning_blk_pattern_8bit[] = {
	0xff, 0xff, 0x00, 0xff, 0xff, 0xff, 0x00, 0x00,
	0xff, 0xff, 0xcc, 0xcc, 0xcc, 0x33, 0xcc, 0xcc,
	0xcc, 0x33, 0x33, 0xcc, 0xcc, 0xcc, 0xff, 0xff,
	0xff, 0xee, 0xff, 0xff, 0xff, 0xee, 0xee, 0xff,
	0xff, 0xff, 0xdd, 0xff, 0xff, 0xff, 0xdd, 0xdd,
	0xff, 0xff, 0xff, 0xbb, 0xff, 0xff, 0xff, 0xbb,
	0xbb, 0xff, 0xff, 0xff, 0x77, 0xff, 0xff, 0xff,
	0x77, 0x77, 0xff, 0x77, 0xbb, 0xdd, 0xee, 0xff,
	0xff, 0xff, 0xff, 0x00, 0xff, 0xff, 0xff, 0x00,
	0x00, 0xff, 0xff, 0xcc, 0xcc, 0xcc, 0x33, 0xcc,
	0xcc, 0xcc, 0x33, 0x33, 0xcc, 0xcc, 0xcc, 0xff,
	0xff, 0xff, 0xee, 0xff, 0xff, 0xff, 0xee, 0xee,
	0xff, 0xff, 0xff, 0xdd, 0xff, 0xff, 0xff, 0xdd,
	0xdd, 0xff, 0xff, 0xff, 0xbb, 0xff, 0xff, 0xff,
	0xbb, 0xbb, 0xff, 0xff, 0xff, 0x77, 0xff, 0xff,
	0xff, 0x77, 0x77, 0xff, 0x77, 0xbb, 0xdd, 0xee,
};

extern void phase(unsigned int tx_phase, unsigned int rx_phase);
extern void rtkemmc_set_freq(unsigned int set_ldo);
extern void rtkemmc_set_div(unsigned int div);
extern void rtkemmc_set_pad_driving(unsigned int clk, unsigned int cmd, unsigned int dat, unsigned int ds);
#ifndef EMMC_CLOCK_DIV_NON
#define EMMC_CLOCK_DIV_NON 0
#define EMMC_CLOCK_DIV_2 1
#define EMMC_CLOCK_DIV_256 7
#endif
int mmc_switch(struct mmc *mmc, u8 set, u8 index, u8 value);

static int do_rtkemmc_tune(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
	struct mmc *mmc;
	struct mmc_cmd cmd;
	struct mmc_data data;
	u8 *buffer;
	int i;
	u32 rx_window = 0;

	mmc = find_mmc_device(0);
	if (!mmc) {
		printf("MMC 0 not found\n");
		return 1;
	}

	buffer = memalign(ARCH_DMA_MINALIGN, 128);
	if (!buffer) {
		printf("Memalign failed\n");
		return 1;
	}

	printf("==== RTK eMMC Pattern Tuning Test (CMD21) ====\n");
	printf("Force switching eMMC to HS200 mode...\n");

	// Switch eMMC to HS200
	int err = mmc_switch(mmc, MMC_SWITCH_MODE_WRITE_BYTE, EXT_CSD_HS_TIMING, EXT_CSD_TIMING_HS200);
	if (err) {
		printf("Failed to switch to HS200\n");
	} else {
		printf("Switched eMMC to HS200. Changing host clock to 200MHz and maxing pad driving...\n");
		rtkemmc_set_freq(0xa6);
		rtkemmc_set_div(EMMC_CLOCK_DIV_NON);
		rtkemmc_set_pad_driving(0x7, 0x7, 0x7, 0x7);
		udelay(100);

		printf("Verifying 128-byte HS200 Tuning Pattern byte-by-byte\n");

		for (i = 0; i < 32; i++) {
			phase(0xff, i);
			cr_writel(cr_readl(CR_EMMC_OTHER1) & 0xfffffff7, CR_EMMC_OTHER1);
			udelay(1);
			cr_writel(cr_readl(CR_EMMC_OTHER1) | 0x8, CR_EMMC_OTHER1);
			udelay(1);

			cmd.cmdidx = MMC_CMD_SEND_TUNING_BLOCK_HS200; // CMD21
			cmd.resp_type = MMC_RSP_R1;
			cmd.cmdarg = 0;

			data.dest = (char *)buffer;
			data.blocks = 1;
			data.blocksize = 128;
			data.flags = MMC_DATA_READ;

			memset(buffer, 0, 128);

			err = mmc_send_cmd(mmc, &cmd, &data);
			if (err) {
				printf("Phase %02d: CMD21 Failed (%d)\n", i, err);
			} else {
				if (memcmp(buffer, tuning_blk_pattern_8bit, 128) == 0) {
					printf("Phase %02d: PASS (Pattern Match)\n", i);
					rx_window |= (1 << i);
				} else {
					printf("Phase %02d: FAIL (Pattern Mismatch)\n", i);
				}
			}
		}

		printf("RX_WINDOW = 0x%08x\n", rx_window);

		printf("Restoring eMMC to HS52 mode...\n");
		// Restore host clock to 50MHz (DDR52 logic uses DIV_2, SDR52 uses DIV_2 too)
		rtkemmc_set_freq(0x57);
		rtkemmc_set_div(EMMC_CLOCK_DIV_2);
		udelay(100);

		// Switch eMMC back to HS52
		err = mmc_switch(mmc, MMC_SWITCH_MODE_WRITE_BYTE, EXT_CSD_HS_TIMING, EXT_CSD_TIMING_HS);
		if (err) {
			printf("Warning: Failed to restore HS52\n");
		}
		
		printf("Restoring pad driving to default...\n");
		rtkemmc_set_pad_driving(0x0, 0x0, 0x0, 0x0);
	}

	free(buffer);
	return 0;
}

U_BOOT_CMD(
	rtkemmc_tune, 1, 0, do_rtkemmc_tune,
	"Test CMD21 tuning pattern phase window",
	""
);

