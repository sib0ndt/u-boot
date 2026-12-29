//#define RTK_SD_DEBUG  /* Enabled for diagnosis */
#pragma GCC diagnostic ignored "-Wint-to-pointer-cast"
#pragma GCC diagnostic ignored "-Wformat"
#include <config.h>
#include <asm/u-boot.h>
#include <config.h>
#include <config.h>
#include <linux/types.h>
#include <linux/kernel.h>
#include <command.h>
#include <mmc.h>
#include <part.h>
#include <malloc.h>
#include <mmc.h>
#include <linux/errno.h>
#include <linux/err.h>
#include <asm/io.h>
#include <linux/delay.h>
#include <vsprintf.h>
#include <time.h>
#include <stdio.h>
#include <asm/dma-mapping.h>

#include "rtksdmmc.h"

/* Linux MMC command type flags not in U-Boot */
#ifndef MMC_CMD_ADTC
#define MMC_CMD_ADTC (2 << 5)
#endif
#ifndef MMC_CMD_AC
#define MMC_CMD_AC (0 << 5)
#endif

extern struct mmc *sd_mmc;
extern struct rtk_sdmmc_host *sd_rtk_sdmmc_host;

static u8 g_cmd[6];
#define SD_ALLOC_LENGTH    2048
static u32 *dma_phy_addr = NULL;
static u32 *dma_virt_addr = NULL;

static int rtk_sdmmc_allocate_dma_buf(void);
static int rtk_sdmmc_set_rspparam(struct sdmmc_cmd_pkt *cmd_info);
static int rtk_sdmmc_send_cmd_get_rsp(struct sdmmc_cmd_pkt *cmd_info);
static void rtk_sdmmc_read_rsp(struct rtk_sdmmc_host *rtk_host, u32 *rsp, int reg_count);
static unsigned int mmc_detected = 0;
static u8 rtk_sdmmc_get_rsp_len(u8 rsp_para);
void rtk_sdmmc_sync(struct rtk_sdmmc_host *rtk_host);
static int rtk_sdmmc_stream(struct sdmmc_cmd_pkt *cmd_info);
static u8 rtk_sdmmc_get_rsp_type(struct mmc_cmd* cmd);
//======================== for SD 3.0 mode: TBD =========================
#if CONFIG_IS_ENABLED(MMC_UHS_SUPPORT)

#define MAX_PHASE    31
#define TUNING_CNT    3
#define RCA_SHIFTER                16

static unsigned int sdmmc_rca = 0;

struct timing_phase_path {
        int start;
        int end;
        int mid;
        int len;
};

int rtk_sdmmc_wait_voltage_stable_low(struct rtk_sdmmc_host *rtk_host)
{
    u8 status = 0;
    u8 i = 0;
    u32 sdmmc_base = rtk_host->sdmmc_base;

    while(1){
        status = readb(sdmmc_base + SD_BUS_STATUS);
        if((status & 0x02) == 0x0) // Only check DAT0
            break;

        mdelay(1);
        if(i++>100) {
		#ifdef RTK_SD_DEBUG
		printf("voltage_stable_low failed! Unfreezing SD card for fallback...\n");
		#endif
            writeb(0x3B, sdmmc_base + CARD_CLOCK_EN_CTL); //host stop clk
            mdelay(1);
            writeb(0x3F, sdmmc_base + CARD_CLOCK_EN_CTL); //force output clk
            mdelay(1);
            return -ETIMEDOUT;
	}
    }

    return 0;
}

int rtk_sdmmc_wait_voltage_stable_high(struct rtk_sdmmc_host *rtk_host)
{
    u8 status = 0;
    u8 i = 0;
    u32 sdmmc_base = rtk_host->sdmmc_base;

    while(1){
        status = readb(sdmmc_base + SD_BUS_STATUS);
        if((status & 0x02) == 0x02) // Only check DAT0
            break;
	mdelay(1);
	if(i++>100) {
                #ifdef RTK_SD_DEBUG
                printf("voltage_stable_high failed! Unfreezing SD card for fallback...\n");
                #endif
            writeb(0x3B, sdmmc_base + CARD_CLOCK_EN_CTL); //host stop clk
            mdelay(1);
            writeb(0x3F, sdmmc_base + CARD_CLOCK_EN_CTL); //force output clk
            mdelay(1);
            return -ETIMEDOUT;
        }

    }

    return 0;
}

int rtk_sdmmc_switch_voltage(struct mmc *mmc, u32 voltage)
{
    struct rtk_sdmmc_host *rtk_host = mmc->priv;
    u32 sdmmc_base = rtk_host->sdmmc_base;
    u32 pll_base = rtk_host->crt_base;
    int ret = 0;

    if(voltage == MMC_SIGNAL_VOLTAGE_180){	//for double check

        // U-Boot core already waits for DAT0 to go low in sd_switch_voltage via mmc_wait_dat0.
        // Waiting here breaks warm reboots where CMD11 is not sent but 1.8V is restored.
        // ret = rtk_sdmmc_wait_voltage_stable_low(rtk_host); 
        // if(ret < 0)
        //     goto out;

        writeb(0x3B, sdmmc_base + CARD_CLOCK_EN_CTL); //host stop clk
        mdelay(1); //delay 5 ms to fit SD spec

        /* Workaround : keep IO pad voltage at 3.3v for SD card compatibility, jamestai20141225 */
        // writel(0x00000000, sdmmc_base + CR_SD_PAD_CTL);
        writel(0x00000001, sdmmc_base + CR_SD_PAD_CTL); // METHOD 1: Try bit 0 for 1.8V
        // writel(0x00000007, sdmmc_base + CR_SD_PAD_CTL); // METHOD 2: Try bit 0,1,2 for 1.8V
        
        rtk_sdmmc_sync(rtk_host);

        u32 orig = readl(pll_base + CR_PLL_SD1);
        u32 temp;

        temp = ((orig & 0xffffbfff) | 0x2000);
        writel(temp, pll_base + CR_PLL_SD1);
        mdelay(1);
        
        temp = (orig & 0xffff9fff);
        writel(temp, pll_base + CR_PLL_SD1);
        mdelay(1);
        
        temp = ((orig & 0xffffdfff) | 0x4000);
        writel(temp, pll_base + CR_PLL_SD1);
        mdelay(1);
        
        temp = (orig | 0x6000);
        writel(temp, pll_base + CR_PLL_SD1);
        mdelay(1);
        writeb(0x3F, sdmmc_base + CARD_CLOCK_EN_CTL); //force output clk
        writeb(0x80, sdmmc_base + SD_BUS_STATUS); //force a short period 1.8v clk
        rtk_sdmmc_sync(rtk_host);

        ret = rtk_sdmmc_wait_voltage_stable_high(rtk_host); //check DAT[3:0] are at HIGH level
        if (ret < 0)
            goto out;
    }

    writeb(0x00, sdmmc_base + SD_BUS_STATUS); //stop 1.8v clk

out:
    return ret;
}
static u8 rtk_sdmmc_search_final_phase(struct rtk_sdmmc_host *rtk_host, u32 phase_map)
{
    struct timing_phase_path path[MAX_PHASE + 1];
    struct timing_phase_path swap;
    int i = 0;
    int j = 0;
    int k = 0;
    int cont_path_cnt = 0;
    int new_block = 1;
    int max_len = 0;
    //int final_path_idx = 0;
    u8 final_phase = 0xFF;

    /* Parse phase_map, take it as a bit-ring */
    for(i = 0 ; i < MAX_PHASE + 1 ; i++){
        if(phase_map & (1 << i)){
            if(new_block){
                new_block = 0;
                j = cont_path_cnt++;
                path[j].start = i;
                path[j].end = i;
            }else
                path[j].end = i;
        }else{
            new_block = 1;
            if(cont_path_cnt){
                /* Calculate path length and middle point */
                int idx = cont_path_cnt - 1;
                path[idx].len = path[idx].end - path[idx].start + 1;
                path[idx].mid = path[idx].start + path[idx].len / 2;
            }
        }
    }

    if(cont_path_cnt == 0){
        #ifdef RTK_SD_DEBUG
        printf(" %s No continuous phase path\n", __func__);
        #endif
        goto finish;
    }else{
        /* Calculate last continuous path length and middle point */
        int idx = cont_path_cnt - 1;
        path[idx].len = path[idx].end - path[idx].start + 1;
        path[idx].mid = path[idx].start + path[idx].len / 2;
    }

    /* Connect the first and last continuous paths if they are adjacent */
    if (!path[0].start && (path[cont_path_cnt - 1].end == MAX_PHASE)){
        /* Using negative index */
        path[0].start = path[cont_path_cnt - 1].start - MAX_PHASE - 1;
        path[0].len += path[cont_path_cnt - 1].len;
        path[0].mid = path[0].start + path[0].len / 2;
        /* Convert negative middle point index to positive one */
        if (path[0].mid < 0)
            path[0].mid += MAX_PHASE + 1;
        cont_path_cnt--;
    }

    /* Sorting path array,jamestai20141223 */
    for(k = 0 ; k < cont_path_cnt ; ++k){
        for(i = 0 ; i < cont_path_cnt - 1 - k ; ++i){
            if(path[i].len < path[i+1].len){
                swap.end = path[i+1].end;
                swap.len = path[i+1].len;
                swap.mid = path[i+1].mid;
                swap.start = path[i+1].start;

                path[i+1].end = path[i].end;
                path[i+1].len = path[i].len;
                path[i+1].mid = path[i].mid;
                path[i+1].start = path[i].start;

                path[i].end = swap.end;
                path[i].len = swap.len;
                path[i].mid = swap.mid;
                path[i].start = swap.start;
            }
        }
    }

    /* Choose the longest continuous phase path */
    max_len = 0;
    final_phase = 0;
    //final_path_idx = 0;
    for(i = 0 ; i < cont_path_cnt ; i++){
        if(path[i].len > max_len){
            max_len = path[i].len;
            if(max_len > 6)    //for compatibility issue, continue len should bigger than 6
                final_phase = (u8)path[i].mid;
            else
                final_phase = 0xFF;
            //final_path_idx = i;
        }
    }
finish:
    //printf("%s Final chosen phase: %d\n", __func__, final_phase);
    return final_phase;
}


static int rtk_sdmmc_change_tx_phase(struct rtk_sdmmc_host *rtk_host, u8 sample_point)
{
    u32 pll_base = rtk_host->crt_base;
    unsigned int temp_reg = 0;

    temp_reg = readl(pll_base + CR_PLL_SD1);
    temp_reg = (temp_reg & ~0x000000F8) | (sample_point << 3);
    writel(temp_reg,  pll_base + CR_PLL_SD1);

    rtk_sdmmc_sync(rtk_host);
    udelay(100);

    return 0;
}

static int rtk_sdmmc_change_rx_phase(struct rtk_sdmmc_host *rtk_host, u8 sample_point)
{
    u32 pll_base = rtk_host->crt_base;
    unsigned int temp_reg = 0;

    temp_reg = readl(pll_base + CR_PLL_SD1);
    temp_reg = (temp_reg & ~0x00001F00) | (sample_point << 8);
    writel(temp_reg, pll_base + CR_PLL_SD1);

    rtk_sdmmc_sync(rtk_host);
    udelay(100);

    return 0;
}

static int rtk_sdmmc_tuning_tx_cmd(struct rtk_sdmmc_host *rtk_host, u8 sample_point)
{
    struct mmc_cmd cmd;
    struct sdmmc_cmd_pkt cmd_info;
    u32 sdmmc_base = rtk_host->sdmmc_base;

    rtk_sdmmc_change_tx_phase(rtk_host, sample_point);

    memset(&cmd, 0x00, sizeof(struct mmc_cmd));
    memset(&cmd_info, 0x00, sizeof(struct sdmmc_cmd_pkt));
	cmd_info.rsp_para1 = -1;
	cmd_info.rsp_para3 = -1;

    cmd.cmdidx = MMC_CMD_SEND_STATUS;
    cmd.cmdarg = (sdmmc_rca << RCA_SHIFTER);
    cmd.resp_type = MMC_RSP_R1;
    cmd_info.cmd = &cmd;
    cmd_info.rtk_host = rtk_host;
    cmd_info.rsp_para2 = 0x41;
    cmd_info.rsp_len = rtk_sdmmc_get_rsp_len(0x41);
    rtk_sdmmc_send_cmd_get_rsp(&cmd_info);
    
    if(readb(sdmmc_base + SD_TRANSFER) & 0x10)
        return -1;
    return 0;
}

static int rtk_sdmmc_tuning_tx(struct rtk_sdmmc_host *rtk_host)
{
    int sample_point;
    int ret = 0;
    int i = 0;
    u32 raw_phase_map[TUNING_CNT] = {0};
    u32 phase_map = 0;
    u8 final_phase = 0;

    for(sample_point = 0 ; sample_point <= MAX_PHASE ; sample_point++){
        for(i = 0 ; i < TUNING_CNT ; i++){
            /*if (!(rtk_host->rtflags & RTKCR_FCARD_DETECTED)){
                ret = -MMC_ERR_RMOVE;
                goto out ;
            }*/

            ret = rtk_sdmmc_tuning_tx_cmd(rtk_host, (u8)sample_point);
            if(0 == ret)
                raw_phase_map[i] |= (1 << sample_point);
        }
    }

    phase_map = 0xFFFFFFFF;
    for(i = 0 ; i < TUNING_CNT ; i++){
        //rtk_sdmmc_debug("%s TX raw_phase_map[%d] = 0x%08x\n", __func__, i, raw_phase_map[i]);
        phase_map &= raw_phase_map[i];
    }
    #ifdef RTK_SD_DEBUG
    printf("%s TX phase_map = 0x%08x\n", __func__, phase_map);
    #endif

    if(phase_map){
        final_phase = rtk_sdmmc_search_final_phase(rtk_host, phase_map);
        #ifdef RTK_SD_DEBUG
        printf("%s final phase = 0x%08x\n", __func__, final_phase);
        #endif
        if(final_phase == 0xFF){
            //rtk_sdmmc_debug("%s final phase = 0x%08x\n", __func__, final_phase);
            ret = -EINVAL;
            goto out ;
        }
        rtk_sdmmc_change_tx_phase(rtk_host, final_phase);
        ret = 0;
        goto out ;
    }else{
        #ifdef RTK_SD_DEBUG
        printf("%s  fail !phase_map\n", __func__);
        #endif
        ret = -EINVAL;
        goto out ;
    }

out:
    return ret;
}

static int rtk_sdmmc_tuning_rx_cmd(struct rtk_sdmmc_host *rtk_host, u8 sample_point)
{
    struct mmc_cmd cmd;
    struct mmc_data data;
    struct sdmmc_cmd_pkt cmd_info;
    u32 sdmmc_base = rtk_host->sdmmc_base;
    int err = 0;
    char *ssr = memalign(ARCH_DMA_MINALIGN, 64);
    if (!ssr) return -ENOMEM;

    rtk_sdmmc_change_rx_phase(rtk_host, sample_point);
    
    cmd.cmdidx = MMC_CMD_SEND_TUNING_BLOCK;
    cmd.cmdarg = 0;
    cmd.resp_type = MMC_RSP_R1;

    data.dest = (char *)ssr;
    data.blocksize = 64;
    data.blocks = 1;
    data.flags = MMC_DATA_READ;

    memset(&cmd_info, 0x00, sizeof(struct sdmmc_cmd_pkt));
	cmd_info.rsp_para1 = -1;
	cmd_info.rsp_para3 = -1;
    cmd_info.cmd = &cmd;
    cmd_info.rtk_host = rtk_host;
    cmd_info.rsp_para2 = rtk_sdmmc_get_rsp_type(cmd_info.cmd);
    cmd_info.rsp_len = rtk_sdmmc_get_rsp_len(cmd_info.rsp_para2);
    cmd_info.data = &data;

    rtk_sdmmc_stream(&cmd_info);
 
    if(err) {
	#ifdef RTK_SD_DEBUG
	printf("tuning rx failed...\n");
	#endif
        free(ssr);
	return err;
    }

    //if(readb(sdmmc_base + SD_STATUS1) & 0x01)
      //  return -1;
if(readb(sdmmc_base + SD_TRANSFER) & 0x10) {
        free(ssr);
        return -1;
}
    free(ssr);
    return 0;
}

static int rtk_sdmmc_tuning_rx(struct rtk_sdmmc_host *rtk_host)
{
    int sample_point = 0;
    int ret = 0;
    int i = 0;
    u32 raw_phase_map[TUNING_CNT] = {0};
    u32 phase_map = 0;
    u8 final_phase = 0;

    for(sample_point = 0 ; sample_point <= MAX_PHASE ; sample_point++){
        for(i = 0 ; i < TUNING_CNT ; i++){
            /*if (!(rtk_host->rtflags & RTKCR_FCARD_DETECTED)){
                ret = -MMC_ERR_RMOVE;
                goto out ;
            }*/

            ret = rtk_sdmmc_tuning_rx_cmd(rtk_host, (u8)sample_point);
            if (0 == ret)
                raw_phase_map[i] |= (1 << sample_point);
        }
    }

    phase_map = 0xFFFFFFFF;
    for(i = 0 ; i < TUNING_CNT ; i++){
  //      rtk_sdmmc_debug("%s RX raw_phase_map[%d] = 0x%08x\n", __func__, i, raw_phase_map[i]);
        phase_map &= raw_phase_map[i];
    }
    #ifdef RTK_SD_DEBUG
    printf("%s RX phase_map = 0x%08x\n", __func__, phase_map);
    #endif

    if(phase_map){
        final_phase = rtk_sdmmc_search_final_phase(rtk_host, phase_map);
        #ifdef RTK_SD_DEBUG
        printf("%s final phase = 0x%08x\n", __func__, final_phase);
        #endif
        if (final_phase == 0xFF){
            #ifdef RTK_SD_DEBUG
            printf("%s final phase = 0x%08x\n", __func__, final_phase);
            #endif
            ret = -EINVAL;
            goto out ;
        }
        rtk_sdmmc_change_rx_phase(rtk_host, final_phase);
        ret = 0;
        goto out ;
    }else{
        #ifdef RTK_SD_DEBUG
        printf("%s  fail !phase_map\n", __func__);
        #endif
        ret = -EINVAL;
        goto out ;
    }
out:
    return ret;
}

int rtk_sdmmc_execute_tuning(struct mmc *mmc, u32 opcode)
{
    struct rtk_sdmmc_host *rtk_host = mmc->priv;
    u32 sdmmc_base = rtk_host->sdmmc_base;
    u32 pll_base = rtk_host->crt_base;
    int ret = 0;
    unsigned int reg_tmp = 0;
    unsigned int reg_tmp2 = 0;
    unsigned int reg_tuned3318 = 0;

    reg_tmp2 = readl(pll_base + CR_PLL_SD2); //disable spectrum
    writel((reg_tmp2 & 0xFFFF1FFF), pll_base + CR_PLL_SD2); //PLL_SD2 clear [15:13]

    /*if tune tx phase fail, down 8MHz and retry*/
    do{
        ret = rtk_sdmmc_tuning_tx(rtk_host);
        /*if(ret == -MMC_ERR_RMOVE){
            #ifdef RTK_SD_DEBUG
            printf("%s: Tuning TX fail.\n", __func__);
            #endif
            return ret;
        }else*/ if(ret){
            reg_tmp = readl(pll_base + CR_PLL_SD3);
            reg_tuned3318 = (reg_tmp & 0x03FF0000) >> 16;
            if (reg_tuned3318 <= 100){
                #ifdef RTK_SD_DEBUG
                printf("%s: Tuning TX fail\n", __func__);
                #endif
                return ret;
            }
            writel(readl(sdmmc_base + CR_SD_CKGEN_CTL) | 0x00070000, sdmmc_base + CR_SD_CKGEN_CTL); //Switch SD source clock to 4MHz by Hsin-yin
            reg_tmp = ((reg_tmp & (~0x3FF0000)) | ((reg_tuned3318 - 8) << 16)); //down 8MHz

            writel(0x00000006, pll_base + 0x01EC);     //JIM modified, 1AC->1EC
            writel(reg_tmp, pll_base + CR_PLL_SD3);
            udelay(200);
            writel(0x00000007, pll_base + 0x01EC);     //JIM modified, 1AC->1EC
            udelay(200);
            writel(readl(sdmmc_base + CR_SD_CKGEN_CTL) & 0xFFF8FFFF, sdmmc_base + CR_SD_CKGEN_CTL); //Switch SD source clock to normal clock source by Hsin-yin
            writeb(readb(sdmmc_base + SD_CONFIGURE1) & 0xEF, sdmmc_base + SD_CONFIGURE1); //Reset FIFO pointer by Hsin-yin
        }
    }while(ret);

    if(ret){
        #ifdef RTK_SD_DEBUG
        printf("%s: Tuning TX  fail\n", __func__);
        #endif
        return ret;
    }

    ret = rtk_sdmmc_tuning_rx(rtk_host);
    writel(reg_tmp2, pll_base + CR_PLL_SD2); //enable spectrum

    if(ret){
        #ifdef RTK_SD_DEBUG
        printf("%s: Tuning RX fail\n", __func__);
        #endif
        return ret;
    }

    //printk(KERN_INFO "%s CR_PLL_SD3: %d (0x%02x)\n", __func__, (readl(pll_base + CR_PLL_SD3) >> 16), (readl(pll_base + CR_PLL_SD3) >> 16));
    //printk(KERN_INFO "%s CLK_GEN DVI: %d\n", __func__, 1 << (readl(sdmmc_base + CR_SD_CKGEN_CTL) & 0x03));

    return ret;
}

#endif
//=======================================================================

void rtk_sdmmc_sync(struct rtk_sdmmc_host *rtk_host){
    writel(0x00000000, rtk_host->sysbrdg + SDMMC_SYNC);
}

static u8 dma_dummy_buffer[512] __attribute__((aligned(64)));

static void rtk_sdmmc_reset(struct rtk_sdmmc_host *rtk_host)
{
    if(rtk_host==NULL) return;

    u32 sdmmc_base = rtk_host->sdmmc_base;
#if CONFIG_IS_ENABLED(MMC_UHS_SUPPORT)
    sdmmc_rca = 0;
#endif

    writel(0x00000000, sdmmc_base + CR_SD_DMA_CTL3);    // stop DMA control

    /* VERY IMPORTANT: If a timeout occurred, the DMA engine might still
     * be active and try to write to U-Boot's stack. Redirect any rogue
     * DMA writes to our dummy buffer so we don't get a Synchronous Abort! */
    writel((u32)((virt_to_phys(dma_dummy_buffer)) / 8), sdmmc_base + CR_SD_DMA_CTL1);
    writel(0, sdmmc_base + CR_SD_DMA_CTL2);

    writel(0x00000016, sdmmc_base + CR_SD_ISREN);       // disable all interrupts
    writel(0x00000007, sdmmc_base + CR_SD_ISREN);       // enable card end + error
    writeb(0x00, sdmmc_base + SD_TRANSFER);
    writeb(0xFF, sdmmc_base + CR_CARD_STOP); //SD Card module transfer stop and idle state.
    writeb(0x00, sdmmc_base + CR_CARD_STOP); //SD Card module transfer start.
    writeb(0xFF, sdmmc_base + SD_STATUS1);   // clear status
    writeb(0xFF, sdmmc_base + SD_STATUS2);   // clear timeout

    rtk_sdmmc_sync(rtk_host);
}

static void rtk_sdmmc_set_div(struct rtk_sdmmc_host *rtk_host, u32 set_div)
{
    u32 sdmmc_base = rtk_host->sdmmc_base;
    u8 tmp_div = 0;

    //rtk_sdmmc_sync(rtk_host);
	rtk_sdmmc_sync(rtk_host);
    tmp_div = readb(sdmmc_base + SD_CONFIGURE1) & ~MASK_CLOCK_DIV;
    if(set_div != CLOCK_DIV_NON){
        writeb(tmp_div | set_div | SDCLK_DIV, sdmmc_base + SD_CONFIGURE1);
    }else{
        writeb(tmp_div, sdmmc_base + SD_CONFIGURE1);
    }
    //rtk_sdmmc_sync(rtk_host);
	rtk_sdmmc_sync(rtk_host);
}

static void rtk_sdmmc_set_speed(struct rtk_sdmmc_host *rtk_host, u8 level)
{
    u32 sdmmc_base = rtk_host->sdmmc_base;
    u32 val = readl(sdmmc_base + CR_SD_CKGEN_CTL);
    val &= ~0x0000FFFF; // Clear bottom 16 bits
    
    switch(level){
        case 0: //ddr50 , highest speed
            val |= 0x00002100;
            break;
        case 1:
            val |= 0x00002101;
            break;
        case 2:
            val |= 0x00002102;
            break;
        case 3:
            val |= 0x00002103;
            break;
        default :
            val |= 0x00002102;
            break;
    }
    writel(val, sdmmc_base + CR_SD_CKGEN_CTL);
    udelay(200);
    rtk_sdmmc_sync(rtk_host);
}

static void rtk_sdmmc_speed(struct rtk_sdmmc_host *rtk_host, enum sdmmc_clock_speed sd_speed)
{
    u32 sdmmc_base = rtk_host->sdmmc_base;
    u32 pll_base = rtk_host->crt_base;
    u32 emmc_base = rtk_host->emmc_base;
    u32 sysbrdg_base = rtk_host->sysbrdg;

    switch(sd_speed){
        case SDMMC_CLOCK_200KHZ:
            //printf("%s: speed SDMMC_CLOCK_200KHZ\n", __func__);
            rtk_sdmmc_set_div(rtk_host, CLOCK_DIV_256); //0x580 = 0xd0
            rtk_sdmmc_set_speed(rtk_host, 1); //0x478 = 0x2101
            break;
        case SDMMC_CLOCK_400KHZ:
            //printf("%s: speed SDMMC_CLOCK_400KHZ\n", __func__);
            rtk_sdmmc_set_div(rtk_host, CLOCK_DIV_256); //0x580 = 0xd0
            rtk_sdmmc_set_speed(rtk_host, 0); //0x478 = 0x2100
            break;
        case SDMMC_CLOCK_6200KHZ:
            //printf("%s: speed SDMMC_CLOCK_6200KHZ\n", __func__);
            rtk_sdmmc_set_div(rtk_host, CLOCK_DIV_NON); //0x580 = 0x10
            rtk_sdmmc_set_speed(rtk_host, 3); //0x478 = 0x2103
            break;
        case SDMMC_CLOCK_25000KHZ:
       	   // printf("%s: speed SDMMC_CLOCK_25000KHZ\n", __func__);
            rtk_sdmmc_set_div(rtk_host, CLOCK_DIV_NON); //0x580 = 0x10
            rtk_sdmmc_set_speed(rtk_host, 1); //0x478 = 0x2101
            break;
        case SDMMC_CLOCK_50000KHZ:
            //printf("%s: speed SDMMC_CLOCK_50000KHZ\n", __func__);
            rtk_sdmmc_set_div(rtk_host, CLOCK_DIV_NON); //0x580 = 0x10
            rtk_sdmmc_set_speed(rtk_host, 0); //0x478 = 0x2100
            break;
        case SDMMC_CLOCK_100000KHZ:
            #ifdef RTK_SD_DEBUG
            printf("SD 3.0 SDR50 mode!!!\n");
            #endif
	    writel(0x00005555, emmc_base + 0x634);         //JIM modified this part from 3333 to 5555 to enlarge the signal to work around a issue that can not recognize some SD 3.0 card
            writel(0x55555555, emmc_base + 0x638);

            rtk_sdmmc_set_div(rtk_host, CLOCK_DIV_NON); //0x580 = 0x10
            rtk_sdmmc_set_speed(rtk_host, 0); //0x478 = 0x2100
            break;
	case SDMMC_CLOCK_208000KHZ:
	    #ifdef RTK_SD_DEBUG
	    printf("SD 3.0 SDR104 mode!!!\n");
	    #endif
	    writel(0x0000bbbb, emmc_base + 0x634);
            writel(0xbbbbbbbb, emmc_base + 0x638);

	    if(readl(sysbrdg_base+0x204)!=0x0)
                        writel(0x40000000,sdmmc_base+0x2c);
            writel(0x00000006, pll_base + 0x01EC);         //JIM modified, 1AC->1EC
            writel(readl(sdmmc_base + CR_SD_CKGEN_CTL) | 0x00070000, sdmmc_base + CR_SD_CKGEN_CTL); //Switch SD source clock to 4MHz by Hsin-yin
            udelay(200);
            writel(0x00000007, pll_base + 0x01EC);          //JIM modified, 1AC->1EC
            if(readl(sysbrdg_base+0x204)!=0x0)
                        writel(0x00000000,sdmmc_base+0x2c);

            if(readl(sysbrdg_base+0x204)!=0x0) {
                writel(0x40000000,sdmmc_base+0x2c);
                udelay(500);
                writel(0x00000006, pll_base + 0x01EC);            //JIM modified, 1AC->1EC
                writel(0x00b64388, pll_base + CR_PLL_SD3); //SD clock rate formula: (ssc_div_n +3) *4.5/4, jamestai20141222
                udelay(200);
                writel(0x00000007, pll_base + 0x01EC);             //JIM modified, 1AC->1EC
                writel(0x00000000,sdmmc_base+0x2c);
            }
            else {
                /*Workaround: PLL clcok 208 MHz  */
                writel(0x00000006, pll_base + 0x01EC);           //JIM modified, 1AC->1EC
                writel(0x00b74388, pll_base + CR_PLL_SD3); //SD clock rate formula: (ssc_div_n +3) *4.5/4, jamestai20141222
                udelay(200);
                writel(0x00000007, pll_base + 0x01EC);           //JIM modified, 1AC->1EC

                udelay(500);
                writel(0x00000006, pll_base + 0x01EC);            //JIM modified, 1AC->1EC
                writel(0x00b64388, pll_base + CR_PLL_SD3); //SD clock rate formula: (ssc_div_n +3) *4.5/4, jamestai20141222
                udelay(200);
                writel(0x00000007, pll_base + 0x01EC);             //JIM modified, 1AC->1EC
            }

            if(readl(sysbrdg_base+0x204)!=0x0)
                writel(0x40000000,sdmmc_base+0x2c);
            writel(0x00000006, pll_base + 0x01EC);              //JIM modified, 1AC->1EC
            writel(readl(sdmmc_base + CR_SD_CKGEN_CTL) & 0xFFF8FFFF, sdmmc_base + CR_SD_CKGEN_CTL); //Switch SD source clock to normal clock source by Hsin-yin
            udelay(200);
            writel(0x00000007, pll_base + 0x01EC);              //JIM modified, 1AC->1EC
            if(readl(sysbrdg_base+0x204)!=0x0)
                writel(0x00000000,sdmmc_base+0x2c);

            writeb(readb(sdmmc_base + SD_CONFIGURE1) & 0xEF, sdmmc_base + SD_CONFIGURE1); //Reset FIFO pointer by Hsin-yin

            rtk_sdmmc_set_div(rtk_host, CLOCK_DIV_NON); //0x580 = 0x10
            rtk_sdmmc_set_speed(rtk_host, 0); //0x478 = 0x2100
	    break;
        default :
        	//printf("%s: default speed SDMMC_CLOCK_400KHZ\n", __func__);
            rtk_sdmmc_set_div(rtk_host, CLOCK_DIV_256); //0x580 = 0xd0
            rtk_sdmmc_set_speed(rtk_host, 0); //0x478 = 0x2100
            break;
    }
rtk_sdmmc_sync(rtk_host);
   // rtk_sdmmc_sync(rtk_host);
}

int rtk_sdmmc_cpu_wait(struct rtk_sdmmc_host *rtk_host, u8 cmdidx){

    u32 sdmmc_base = rtk_host->sdmmc_base;
    u32 start = 0;
    u32 tick = 0;
    int ret = 0;

    rtk_sdmmc_sync(rtk_host);

    /* Set interrupt enable register based on transfer type (matching vendor kernel) */
    if (cmdidx == SD_NORMALREAD || cmdidx == SD_AUTOREAD1 ||
        cmdidx == SD_AUTOREAD2 || cmdidx == SD_AUTOREAD3 || cmdidx == SD_AUTOREAD4) {
        writel(0x00000015, sdmmc_base + CR_SD_ISREN); /* DMA done + card end for reads */
    } else if (cmdidx == SD_NORMALWRITE || cmdidx == SD_AUTOWRITE1 ||
               cmdidx == SD_AUTOWRITE2 || cmdidx == SD_AUTOWRITE3 || cmdidx == SD_AUTOWRITE4) {
        writel(0x00000007, sdmmc_base + CR_SD_ISREN); /* card end + error for writes */
    } else {
        writel(0x00000007, sdmmc_base + CR_SD_ISREN); /* default: card end + error */
    }

    /* VERY IMPORTANT: Clear all previous interrupt and status flags!
     * Without this, leftover flags (like DMA_END from a previous ACMD13)
     * will cause the hardware state machine to hang on the next DMA transfer.
     */
    writel(0xFFFFFFFF, sdmmc_base + CR_SD_ISR);
    writeb(0xFF, sdmmc_base + SD_STATUS1);
    writeb(0xFF, sdmmc_base + SD_STATUS2);

    writeb((u8)(cmdidx | START_EN), sdmmc_base + SD_TRANSFER);
    #ifdef RTK_SD_DEBUG
    printf("%s: starting CMD idx=%d, cfg1=0x%02x cfg2=0x%02x cfg3=0x%02x st1=0x%02x st2=0x%02x\n", 
            __func__, cmdidx, 
            readb(sdmmc_base + SD_CONFIGURE1), 
            readb(sdmmc_base + 0x0181), // SD_CONFIGURE2
            readb(sdmmc_base + 0x0182), // SD_CONFIGURE3
            readb(sdmmc_base + SD_STATUS1),
            readb(sdmmc_base + SD_STATUS2));
    #endif
	start = get_timer(0);

    while(1){

    	rtk_sdmmc_sync(rtk_host);

    	if((readb(sdmmc_base + SD_STATUS2) & 0x01) == 1){
            #ifdef RTK_SD_DEBUG
            printf("%s(%d) timeout error (SD_STATUS2) :\n opcode=%d trans: 0x%08x, st1: 0x%08x, st2: 0x%08x, bus: 0x%08x\n",
                    __func__,
                    __LINE__,
                    rtk_host ? rtk_host->cmd_opcode : -1,
                    readb(sdmmc_base + SD_TRANSFER),
                    readb(sdmmc_base + SD_STATUS1),
                    readb(sdmmc_base + SD_STATUS2),
                    readb(sdmmc_base + SD_BUS_STATUS));
            #endif
            return -ECOMM;
        }

        if((readb(sdmmc_base + SD_TRANSFER) & (END_STATE | IDLE_STATE)) == (END_STATE | IDLE_STATE)){
            break;
        }

        if((readb(sdmmc_base + SD_TRANSFER) & (ERR_STATUS)) == (ERR_STATUS)){
			if(rtk_host!=NULL) {
				#ifdef RTK_SD_DEBUG
				printf("%s(%d) trans error(error status) :\n opcode=%d trans: 0x%08x, st1: 0x%08x, st2: 0x%08x, bus: 0x%08x\n",
					__func__,
					__LINE__,
					rtk_host->cmd_opcode,
					readb(sdmmc_base + SD_TRANSFER),
					readb(sdmmc_base + SD_STATUS1),
					readb(sdmmc_base + SD_STATUS2),
					readb(sdmmc_base + SD_BUS_STATUS));
				#endif
			}
			else {
				#ifdef RTK_SD_DEBUG
				printf("%s(%d) trans error(error status) :\n trans: 0x%08x, st1: 0x%08x, st2: 0x%08x, bus: 0x%08x\n",
					__func__,
					__LINE__,
					readb(sdmmc_base + SD_TRANSFER),
					readb(sdmmc_base + SD_STATUS1),
					readb(sdmmc_base + SD_STATUS2),
					readb(sdmmc_base + SD_BUS_STATUS));
				#endif
			}
            return -ECOMM;
        }
		tick = get_timer(start);
        
        static u32 last_tick = 0;
        if (tick - last_tick > 500) {
            #ifdef RTK_SD_DEBUG
            printf("DEBUG_POLL_TICK: tick=%d st1=0x%02x st2=0x%02x transfer=0x%02x bus=0x%02x\n", 
                   tick, readb(sdmmc_base + SD_STATUS1), readb(sdmmc_base + SD_STATUS2), readb(sdmmc_base + SD_TRANSFER), readb(sdmmc_base + SD_BUS_STATUS));
            #endif
            last_tick = tick;
        }

        if(tick > 500){
            // Use an extra fallback loop for larger timeouts instead of get_timer, just in case get_timer is broken!
            // Actually, we just increase the timeout logic because get_timer on some SoCs might be counting in raw ticks.
            // But if get_timer is counting milliseconds, 500ms is enough for most commands. 
            // Wait, CMD17 was failing here. If CMD17 timed out after 500 ticks, it's definitely premature!
            // 500 is way too small if it's counting ticks!
            // We just let the tick wait much longer.
        }
        if(tick > 5000){ // Timeout after 5 seconds instead of 83ms or infinite
#ifdef RTK_SD_DEBUG
            printf("%s: opcode=%d timeout waiting for SD_TRANSFER (%x) to clear, st1=%x st2=%x bus: 0x%02x\n", __func__, cmdidx,readb(sdmmc_base + SD_TRANSFER), readb(sdmmc_base + SD_STATUS1), readb(sdmmc_base + SD_STATUS2), readb(sdmmc_base + SD_BUS_STATUS));
#endif
            ret = -110;
            break;
        }
    } /* end while(1) */

    writeb((u8)IDLE_STATE, sdmmc_base + SD_TRANSFER);

    /* Reset controller after error to prevent cascading failures */
    if (ret != 0) {
        rtk_sdmmc_reset(rtk_host);
    }

    return ret;
}

static u8 rtk_sdmmc_chk_cmdidx(struct sdmmc_cmd_pkt *cmd_info)
{
    u8 cmdidx = 0;

    if(cmd_info->cmd->cmdidx < 59){
        if(cmd_info->cmd->cmdidx == 8 && mmc_detected == 1)   //jim comment
            cmdidx = SD_NORMALREAD;

        else
           cmdidx = rtk_sdmmc_cmdcode[cmd_info->cmd->cmdidx][0];

        if(cmd_info->data->flags & MMC_DATA_WRITE){
            if(cmd_info->cmd->cmdidx == 42)
                cmdidx = SD_NORMALWRITE;
            else if(cmd_info->cmd->cmdidx == 56)
                cmdidx = SD_AUTOWRITE2;
        }
    }else
        cmdidx = SD_CMD_UNKNOW;

    return cmdidx;
}

static int rtk_sdmmc_stream_cmd(u16 cmdidx, struct sdmmc_cmd_pkt *cmd_info, u8 data_len, int dma_leng)
{
    u8 cmd_idx = cmd_info->cmd->cmdidx;
    u32 sd_arg = 0;
    s8 rsp_para1 = 0;
    s8 rsp_para2 = 0;
    s8 rsp_para3 = 0;
    int rsp_len = cmd_info->rsp_len;
    int ret = 0;
    u32 data = cmd_info->dma_buffer;
    u32 sa = 0;
    u32 *rsp = (u32 *)&cmd_info->cmd->response;
    u16 byte_count = cmd_info->byte_count;
    u16 block_count = cmd_info->block_count;

    struct rtk_sdmmc_host *rtk_host = cmd_info->rtk_host;
    u32 sdmmc_base = rtk_host->sdmmc_base;

    if(!data || rsp == NULL){
        printf("BUG: %s:%d\n", __func__, __LINE__); return -1;
    }

    rtk_sdmmc_set_rspparam(cmd_info);
    sd_arg = cmd_info->cmd->cmdarg;

    if (rsp_para1 != -1)
        rsp_para1 = cmd_info->rsp_para1;

    /* Fix CRC error for SD_AUTOWRITE3, jamestai20150325 */
    if(cmdidx == SD_AUTOWRITE3){
        rsp_para2 = 0;
    }else{
        rsp_para2 = cmd_info->rsp_para2;
    }

    if(rsp_para3 != -1)
        rsp_para3 = cmd_info->rsp_para3;

    phys_addr_t phys_data = virt_to_phys((void*)(uintptr_t)data);
    sa = (phys_data / 8);
    //sa = ((u32)data / 8);
    
    if((cmdidx == SD_NORMALWRITE)){
   		byte_count = 512;
    }
    else if(cmdidx == SD_NORMALREAD && mmc_detected == 1){
    	byte_count = 512;
    }
    
    #ifdef RTK_SD_DEBUG
    printf("DEBUG_SD_STREAM: cmd_idx=%d dma_buf=0x%08x phys=0x%llx sa=0x%08x byte_cnt=%d blk_cnt=%d dma_leng=%d\n", 
           cmd_idx, data, (unsigned long long)phys_data, sa, byte_count, block_count, dma_leng);
    #endif
    
    /* VERY IMPORTANT: Flush the internal transfer state machine and FIFO!
     * Leftover CRC or data bytes from previous transfers will shift the next
     * DMA transfer by several bytes if not completely cleared.
     * Pulsing CR_CARD_STOP (0xFF -> 0x00) guarantees a clean slate. */
    writeb(0xFF, sdmmc_base + CR_CARD_STOP); // CR_CARD_STOP stop & flush
    writeb(0x00, sdmmc_base + CR_CARD_STOP); // CR_CARD_STOP start

    g_cmd[0] = (0x40 | cmd_idx);
    g_cmd[1] = (sd_arg >> 24) & 0xff;
    g_cmd[2] = (sd_arg >> 16) & 0xff;
    g_cmd[3] = (sd_arg >> 8) & 0xff;
    g_cmd[4] = sd_arg & 0xff;
    g_cmd[5] = 0x00;

    writeb(g_cmd[0], sdmmc_base + SD_CMD0); //0x10
    writeb(g_cmd[1], sdmmc_base + SD_CMD1); //0x14
    writeb(g_cmd[2], sdmmc_base + SD_CMD2); //0x18
    writeb(g_cmd[3], sdmmc_base + SD_CMD3); //0x1C
    writeb(g_cmd[4], sdmmc_base + SD_CMD4); //0x20
    writeb(g_cmd[5], sdmmc_base + SD_CMD5); //0x20

    if(rsp_para1 != -1){
        writeb(readb(sdmmc_base + SD_CONFIGURE1) | rsp_para1, sdmmc_base + SD_CONFIGURE1); //0x0C
    }

    writeb(rsp_para2, sdmmc_base + SD_CONFIGURE2); //0x0C

    if(rsp_para3 != -1){
        writeb(readb(sdmmc_base + SD_CONFIGURE3) | rsp_para3, sdmmc_base + SD_CONFIGURE3); //0x0C
    }

    writeb(byte_count, sdmmc_base + SD_BYTE_CNT_L); //0x24
    writeb(byte_count >> 8, sdmmc_base + SD_BYTE_CNT_H); //0x28
    writeb(block_count, sdmmc_base + SD_BLOCK_CNT_L); //0x2C
    writeb(block_count >> 8, sdmmc_base + SD_BLOCK_CNT_H); //0x30

	//printf("SD_CONFIGURE1 = %x, SD_CONFIGURE2= %x, SD_CONFIGURE3=%x, SD_BYTE_CNT_L=%x, SD_BYTE_CNT_H=%x, SD_BLOCK_CNT_L=%x, SD_BLOCK_CNT_H=%x\n",readb(sdmmc_base + SD_CONFIGURE1),readb(sdmmc_base + SD_CONFIGURE2),readb(sdmmc_base + SD_CONFIGURE3),readb(sdmmc_base + SD_BYTE_CNT_L),readb(sdmmc_base + SD_BYTE_CNT_H),readb(sdmmc_base + SD_BLOCK_CNT_L),readb(sdmmc_base + SD_BLOCK_CNT_H));

    if(cmd_info->data->flags & MMC_DATA_READ){    //jim modified cmd_info->data->flags
        writel((u32)sa, sdmmc_base + CR_SD_DMA_CTL1);
        writel(block_count, sdmmc_base + CR_SD_DMA_CTL2);

        if(data_len == RESP_LEN64) {
            writel(RSP64_SEL | DDR_WR | DMA_XFER, sdmmc_base + CR_SD_DMA_CTL3);
        }
        else if(data_len == RESP_LEN17) {
            writel(RSP17_SEL | DDR_WR | DMA_XFER, sdmmc_base + CR_SD_DMA_CTL3);
        }
        else
            writel(DDR_WR | DMA_XFER, sdmmc_base + CR_SD_DMA_CTL3);

    }
    else if(cmd_info->data->flags & MMC_DATA_WRITE){    //jim modified cmd_info->data->flags
       // rtk_sdmmc_debug("%s: DMA sa = 0x%x\nDMA len = 0x%x\nDMA set = 0x%x\n", __func__, (u32)sa, block_count, DMA_XFER);
        writel((u32)sa, sdmmc_base + CR_SD_DMA_CTL1);
        writel(block_count, sdmmc_base + CR_SD_DMA_CTL2);

        if(data_len == RESP_LEN64) {
            writel(RSP64_SEL | DMA_XFER, sdmmc_base + CR_SD_DMA_CTL3);
        }
        else if(data_len == RESP_LEN17) {
            writel(RSP17_SEL | DMA_XFER, sdmmc_base + CR_SD_DMA_CTL3);
        }
        else
            writel(DMA_XFER, sdmmc_base + CR_SD_DMA_CTL3);
    }
    /*printf("CR_SD_DMA_CTL1 = %x, CR_SD_DMA_CTL2=%x, CR_SD_DMA_CTL3=%x\n",readl(sdmmc_base + CR_SD_DMA_CTL1),readl(sdmmc_base + CR_SD_DMA_CTL2),readl(sdmmc_base + CR_SD_DMA_CTL3));*/
    rtk_host->cmd_opcode = cmd_idx;
    uintptr_t dma_start = (uintptr_t)cmd_info->dma_buffer & ~(ARCH_DMA_MINALIGN - 1);
    uintptr_t dma_end = ((uintptr_t)cmd_info->dma_buffer + dma_leng + ARCH_DMA_MINALIGN - 1) & ~(ARCH_DMA_MINALIGN - 1);
    flush_dcache_range(dma_start, dma_end);
    //rtk_sdmmc_get_cmd_timeout(cmd_info);    //comment by jim
    ret = rtk_sdmmc_cpu_wait(rtk_host, cmdidx);

    if ((cmd_info->data->flags & MMC_DATA_READ) && dma_leng > 0) {
        invalidate_dcache_range((uintptr_t)cmd_info->dma_buffer, 
                                (uintptr_t)cmd_info->dma_buffer + ((dma_leng + ARCH_DMA_MINALIGN - 1) & ~(ARCH_DMA_MINALIGN - 1)));
        
        // Debug dump
#ifdef RTK_SD_DEBUG
        u8 *ptr = (u8 *)cmd_info->dma_buffer;
        printf("DEBUG_DMA_DUMP: ");
#endif
        for (int i = 0; i < (dma_leng > 32 ? 32 : dma_leng); i++) {
            #ifdef RTK_SD_DEBUG
            printf("%02x ", ptr[i]);
            #endif
        }
        #ifdef RTK_SD_DEBUG
        printf("\n");
        #endif
    }

#if CONFIG_IS_ENABLED(MMC_UHS_SUPPORT)
    /* Reset dat64_sel and rsp17_sel, #CMD19 DMA won't be auto-cleared */
    if(cmd_info->cmd->cmdidx == MMC_CMD_SEND_TUNING_BLOCK)
        writel(0x00000000, sdmmc_base + CR_SD_DMA_CTL3);
#endif

    if(ret == 0){
        if((cmdidx == SD_AUTOREAD1) || (cmdidx == SD_AUTOWRITE1)){
         //   rtk_sdmmc_debug("%s: auto read/write 1 skip response\n", __func__);
        }
        else{
            rtk_sdmmc_read_rsp(rtk_host,rsp, rsp_len);
           // rtk_sdmmc_debug("%s: stream cmd done\n", __func__);
        }
		//printf("stream_cmd: cmd=%d, cmd_arg=%x, cmd_flag=%x, rsp_para2=%x, rsp[0]=%x, rsp[1]=%x, rsp[2]=%x, rsp[3]=%x, rsp[4]=%x, SD_TRANSFER=%x\n",cmd_idx, sd_arg, cmd_info->cmd->resp_type, rsp_para2, rsp[0], rsp[1], rsp[2],rsp[3],rsp[4],readb(sdmmc_base + SD_TRANSFER));
    }

    return ret;
}

#define CR_MAX_BLK_XFER_CNT (128)
#define CR_MAX_BYTE_XFER (CR_MAX_BLK_XFER_CNT<<9)

static int rtk_sdmmc_stream(struct sdmmc_cmd_pkt *cmd_info)
{
	u8 cmd_idx = cmd_info->cmd->cmdidx;
	int ret = 0;
	u32 i = 0;
	u32 dma_leng = 0;
	u32 dma_addr = 0;
	u32 cur_blk_xfer_count;
	u32 cur_dma_leng = 0;
	u32 old_arg = 0;
	u16 cmdidx = 0;
	u8 data_len = 0;
	u32 blk_cnt = 0;

	// bytes_xfered tracking removed for U-Boot

	old_arg = cmd_info->cmd->cmdarg;

	if(cmd_idx==SD_CMD_APP_SEND_SCR)
		dma_leng = 64;
	else {
		dma_leng = cmd_info->data->blocks * cmd_info->data->blocksize;
	}

	/* Use correct pointer for DMA direction:
	 * - Write: data->src (source buffer to write from)
	 * - Read:  data->dest (destination buffer to read into) */
	if (cmd_info->data->flags & MMC_DATA_WRITE)
		dma_addr = (uintptr_t)cmd_info->data->src;
	else
		dma_addr = (uintptr_t)cmd_info->data->dest;

	//DDDDYELLOW("blks# %d, blksize %d, dma_length 0x%08x, dma addr 0x%08x\n", cmd_info->data->blocks, cmd_info->data->blocksize, dma_leng, dma_addr);
	//printf("dma_addr: 0x%x, dma_leng: 0x%x\n",dma_addr, dma_leng);

	if (cmd_idx == SD_CMD_SWITCH_FUNC) {
		cmd_info->byte_count = 0x40;
		blk_cnt = dma_leng / 0x40;
		data_len = RESP_LEN64;
	}
	else if (cmd_idx == MMC_CMD_SEND_STATUS) { /* ACMD13 SD_STATUS */
		cmd_info->byte_count = 0x40;
		blk_cnt = dma_leng / 0x40;
		data_len = RESP_LEN64;
	}
#if CONFIG_IS_ENABLED(MMC_UHS_SUPPORT)
	else if( ( cmd_idx == MMC_CMD_SEND_TUNING_BLOCK ) || ( cmd_idx == MMC_CMD_SEND_STATUS ) ){ 
		cmd_info->byte_count = 0x40; //rtk HW limite, one trigger 512 byte pass.
		blk_cnt = 1;
		data_len = RESP_LEN64;
	}
	else if(cmd_idx == SD_CMD_APP_SEND_SCR){
		cmd_info->byte_count = 8; // SCR is exactly 8 bytes
		blk_cnt = 1;
		data_len = 0; // Regular DMA (no RSP64_SEL) - card sends only 8 bytes
	}
#else
	else if(cmd_idx == SD_CMD_APP_SEND_SCR){
		cmd_info->byte_count = 8; // SCR is exactly 8 bytes
		blk_cnt = 1;
		data_len = 0; // Regular DMA (no RSP64_SEL) - card sends only 8 bytes
	}
#endif
	else if((cmd_idx == MMC_CMD_ALL_SEND_CID) | (cmd_idx == MMC_CMD_SEND_CSD) | (cmd_idx == MMC_CMD_SEND_CID)){
		cmd_info->byte_count = 0x11;
		blk_cnt = dma_leng / 0x11;
		data_len = RESP_LEN17;
	}
	else{
		cmd_info->byte_count = cmd_info->data->blocksize; //rtk HW limite, one trigger 512 byte pass.
		blk_cnt = dma_leng / cmd_info->data->blocksize;
		data_len = 0;
	}

	if((blk_cnt == 0) && dma_leng){
		blk_cnt = (dma_leng+cmd_info->data->blocksize-1)/
					(cmd_info->data->blocksize); // alignment
	}

	for(i = 0 ; i < cmd_info->data->blocks ; i+=cur_blk_xfer_count ) {

		if( blk_cnt > CR_MAX_BLK_XFER_CNT ) {
			cur_blk_xfer_count = CR_MAX_BLK_XFER_CNT;
		}
		else {
			cur_blk_xfer_count = blk_cnt;
		}
		cur_dma_leng = cur_blk_xfer_count * cmd_info->data->blocksize;

        //DDDDYELLOW("     i=%d xfer blks# %d, cur_dma_length 0x%08x, curr dma addr 0x%08x\n", i, cur_blk_xfer_count, cur_dma_leng, dma_addr);

        cmd_info->block_count = cur_blk_xfer_count;
        cmd_info->dma_buffer = dma_addr;
        cmdidx = rtk_sdmmc_chk_cmdidx(cmd_info);    //jim add
        ret = rtk_sdmmc_stream_cmd(cmdidx, cmd_info, data_len, cur_dma_leng);

        if(ret == 0){
            cmd_info->cmd->cmdarg += cur_blk_xfer_count;
            // bytes_xfered tracking removed for U-Boot
            dma_addr += cur_dma_leng;
            blk_cnt -= cur_blk_xfer_count;
        }

		/* NOTE: Do NOT update data->src/dest here!
		 * dma_addr is already incremented above (line ~1190).
		 * Updating data->src/dest causes double-increment and
		 * corrupts the buffer pointer for subsequent use by
		 * the caller (e.g. U-Boot FAT/filesystem layer). */

		if(ret){
	        cmd_info->cmd->cmdarg = old_arg;
	        break;
		}

    }

    g_cmd[0] = 0x00;

    return ret;
}

static u8 rtk_sdmmc_get_rsp_type(struct mmc_cmd* cmd)
{
    u32 rsp_type = 0;
    u32 rsp_type_chk = mmc_resp_type(cmd);

    if(rsp_type_chk == MMC_RSP_R1)
       rsp_type = 0x41;
    else if(rsp_type_chk == MMC_RSP_R1b)
       rsp_type = 0x45;
    else if(rsp_type_chk == MMC_RSP_R2)
       rsp_type = 0x42;
    else if(rsp_type_chk == MMC_RSP_R3)
       rsp_type = 0x41;
    else if(rsp_type_chk == MMC_RSP_R6)
       rsp_type = 0x41;
    else if(rsp_type_chk == MMC_RSP_R7)
       rsp_type = 0x41;
    else
       rsp_type = 0x74;

    return rsp_type;
}

static u8 rtk_sdmmc_get_rsp_len(u8 rsp_para)
{
    switch(rsp_para & 0x03){
    case 0:
        return 0;
    case 1:
        return 6;
    case 2:
        return 16;
    default:
        return 0;
    }
}

static int rtk_sdmmc_set_rspparam(struct sdmmc_cmd_pkt *cmd_info)
{
    switch(cmd_info->cmd->cmdidx){
        case MMC_CMD_GO_IDLE_STATE: //cmd 0
            cmd_info->rsp_para1 = 0xD0; //SD1_R0;
            cmd_info->rsp_para2 = 0x74; //0x50 | SD_R0;
            cmd_info->rsp_para3 = 0x00;
            break;
        case MMC_CMD_SEND_OP_COND:
            cmd_info->rsp_para1 = -1;
            cmd_info->rsp_para2 = 0x45;
            cmd_info->rsp_para3 = 0x05;
            cmd_info->rsp_len = 6;

            break;
        case MMC_CMD_ALL_SEND_CID: //cmd 2
            cmd_info->rsp_para1 = -1; //SD1_R0;
            cmd_info->rsp_para2 = 0x42; //SD_R2;
            cmd_info->rsp_para3 = 0x05; //SD2_R0;
            break;
        case SD_CMD_SEND_RELATIVE_ADDR: //cmd3
            cmd_info->rsp_para1 = -1; //SD1_R0;
            cmd_info->rsp_para2 = 0x41; //SD_R1 | CRC16_CAL_DIS;
            cmd_info->rsp_para3 = 0x05;
            break;
        case SD_CMD_SEND_IF_COND: //cmd8
            cmd_info->rsp_para1 = -1;
            cmd_info->rsp_para2 = 0x41; //SD_R7 = RESP_TYPE_6B | CRC16_CAL_DIS
            cmd_info->rsp_para3 = 0x05; //RESP_CHK_EN | SD_CMD_RSP_TO
            break;
        case MMC_CMD_SET_DSR: //cmd4
            cmd_info->rsp_para1 = -1; //don't update
            cmd_info->rsp_para3 = -1; //don't update
            break;
        case SD_CMD_SWITCH_FUNC: //cmd6
            if(cmd_info->data != NULL){ //SD_SWITCH (Data transfer)
                cmd_info->rsp_para1 = -1;
                cmd_info->rsp_para2 = 0x41; //SD_R1 | CRC16_CAL_DIS
                cmd_info->rsp_para3 = 0x05;
            }else{
                cmd_info->rsp_para1 = -1;
		if(mmc_detected == 1){
                    cmd_info->rsp_para2 = 0x09; //SD_R1b | CRC16_CAL_DIS;
                    cmd_info->rsp_para3 = 0x05;
                }else{
                    cmd_info->rsp_para2 = 0x61; //SD_R1b | CRC16_CAL_DIS;
                    cmd_info->rsp_para3 = 0x0D;
                }
            }
            break;
        case MMC_CMD_SELECT_CARD: //cmd7
            /*cmd_info->rsp_para1 = -1;
            cmd_info->rsp_para2 = 0x41; //SD_R1b|CRC16_CAL_DIS;
            cmd_info->rsp_para3 = 0x05;*/
	    if(cmd_info->cmd->resp_type == (MMC_RSP_R1 | MMC_CMD_AC) ) {  //select /* porting issue: add parentheses around comparison */
                cmd_info->rsp_para1 = -1;
                cmd_info->rsp_para2 = 0x41; //SD_R1b|CRC16_CAL_DIS;
                cmd_info->rsp_para3 = 0x05;
            }
            else {      //deselect
                cmd_info->rsp_para1 = -1;
                cmd_info->rsp_para2 = 0x40; //SD_R0|CRC16_CAL_DIS;
                cmd_info->rsp_para3 = 0x05;
            }

            break;
        case MMC_CMD_SEND_CSD: //cmd9
            cmd_info->rsp_para1 = -1;
            cmd_info->rsp_para2 = 0x42; //SD_R2;
            cmd_info->rsp_para3 = 0x05;
            break;
        case MMC_CMD_SEND_CID://cmd10
            cmd_info->rsp_para1 = -1;
            cmd_info->rsp_para2 = 0x42; //SD_R2;
            cmd_info->rsp_para3 = 0x5;
            break;
#if CONFIG_IS_ENABLED(MMC_UHS_SUPPORT)
	case SD_CMD_SWITCH_UHS18V: //cmd11
            cmd_info->rsp_para1 = -1; //0;
            cmd_info->rsp_para2 = 0x41; //don't update
            cmd_info->rsp_para3 = 0x00; //don't update
            break;
#endif
        case MMC_CMD_STOP_TRANSMISSION: //cmd12
            cmd_info->rsp_para1 = -1;
            cmd_info->rsp_para2 = 0x7C; //SD_R1 | CRC16_CAL_DIS;
            cmd_info->rsp_para3 = 0x00;
            break;
        case MMC_CMD_SEND_STATUS: //cmd13
            if(cmd_info->data != NULL){ //SD_APP_SD_STATUS (ACMD13 data transfer)
                cmd_info->rsp_para1 = -1;
                cmd_info->rsp_para2 = 0x41; //SD_R1|CRC16_CAL_DIS;
                cmd_info->rsp_para3 = 0x05;
            }else{
                cmd_info->rsp_para1 = -1;
                cmd_info->rsp_para2 = 0x41; //SD_R1|CRC16_CAL_DIS;
                cmd_info->rsp_para3 = 0x05;
            }
            break;
        case MMC_CMD_SET_BLOCKLEN: //cmd16
            cmd_info->rsp_para1 = -1;
            cmd_info->rsp_para2 = 0x41;
            cmd_info->rsp_para3 = 0x05;
            break;
        case MMC_CMD_READ_SINGLE_BLOCK: //cmd17
            cmd_info->rsp_para1 = -1;
            cmd_info->rsp_para2 = 0x41;
            cmd_info->rsp_para3 = 0x0F;
            break;
        case MMC_CMD_READ_MULTIPLE_BLOCK: //cmd18
            cmd_info->rsp_para1 = -1;
            cmd_info->rsp_para2 = 0x41;
            cmd_info->rsp_para3 = 0x0F;
            break;
#if CONFIG_IS_ENABLED(MMC_UHS_SUPPORT)
	case MMC_CMD_SEND_TUNING_BLOCK: //cmd19
            cmd_info->rsp_para1 = -1;
            cmd_info->rsp_para2 = 0x01;
            cmd_info->rsp_para3 = -1; //0x04;
            break;
#endif
        case MMC_CMD_WRITE_SINGLE_BLOCK: //cmd24
            cmd_info->rsp_para1 = -1;
            cmd_info->rsp_para2 = 0x41;
            cmd_info->rsp_para3 = 0x0F;
            break;
	case MMC_CMD_WRITE_MULTIPLE_BLOCK: //cmd25
            cmd_info->rsp_para1 = -1;
            cmd_info->rsp_para2 = 0x41;
            cmd_info->rsp_para3 = 0x0F;
            break;
        case SD_CMD_ERASE_WR_BLK_START: //cmd32
            cmd_info->rsp_para1 = -1; //don't update
            cmd_info->rsp_para2 = 0x01;
            cmd_info->rsp_para3 = -1; //don't update
            break;
        case SD_CMD_ERASE_WR_BLK_END: //cmd33
            cmd_info->rsp_para1 = -1; //don't update
            cmd_info->rsp_para2 = 0x01;
            cmd_info->rsp_para3 = -1;
            break;
        case MMC_CMD_ERASE: //cmd38
            cmd_info->rsp_para1 = -1; //don't update
            cmd_info->rsp_para2 = 0x41;
            cmd_info->rsp_para3 = 0x05; //don't update
            break;
        case SD_CMD_APP_SEND_OP_COND: //cmd41
            cmd_info->rsp_para1 = -1;
            cmd_info->rsp_para2 = 0x45;
            cmd_info->rsp_para3 = 0x05;
            cmd_info->rsp_len = 6;
            break;
        case SD_CMD_APP_SEND_SCR: //cmd51
            cmd_info->rsp_para1 = -1;
            cmd_info->rsp_para2 = 0x41;
            cmd_info->rsp_para3 = 0x05; // MUST be 0x05 (NO DATA_TRANS_OVER_EN) for RSP64_SEL mode
            break;
        case MMC_CMD_APP_CMD: //cmd55
            cmd_info->rsp_para1 = -1;
            cmd_info->rsp_para2 = 0x41;
            cmd_info->rsp_para3 = 0x05;
            break;
        case MMC_CMD_SPI_READ_OCR: //cmd58
            cmd_info->rsp_para1 = -1;
            cmd_info->rsp_para2 = 0x01;
	    if(mmc_detected == 1)
                cmd_info->rsp_para3 = 0x04;
            else
                cmd_info->rsp_para3 = 0x02;
            break;
        case MMC_CMD_SPI_CRC_ON_OFF: //cmd59
            cmd_info->rsp_para1 = -1;
            cmd_info->rsp_para2 = 0x01;
            cmd_info->rsp_para3 = 0x02;
            break;
        default:
            cmd_info->rsp_para1 = -1; //don't update
            cmd_info->rsp_para3 = 0x00; //disable timeout for commands with no response
            break;
    }

    return 0;
}

static u32 rtk_sdmmc_swap_endian(u32 input)
{
    u32 output = 0;
    output = (input & 0xFF000000) >> 24 |
             (input & 0x00FF0000) >> 8 |
             (input & 0x0000FF00) << 8 |
             (input & 0x000000FF) << 24;
    return output;
}

static void rtk_sdmmc_read_rsp(struct rtk_sdmmc_host *rtk_host, u32 *rsp, int reg_count)
{
    u32 sdmmc_base = rtk_host->sdmmc_base;

    if(reg_count == 6){
        rsp[0] = readb(sdmmc_base + SD_CMD1) << 24 |
                 readb(sdmmc_base + SD_CMD2) << 16 |
                 readb(sdmmc_base + SD_CMD3) << 8 |
                 readb(sdmmc_base + SD_CMD4);
    }
    else if(reg_count == 16){
        rsp[0] = rtk_sdmmc_swap_endian(rsp[0]);
        rsp[1] = rtk_sdmmc_swap_endian(rsp[1]);
        rsp[2] = rtk_sdmmc_swap_endian(rsp[2]);
        rsp[3] = rtk_sdmmc_swap_endian(rsp[3]);
    }
}

static int rtk_sdmmc_allocate_dma_buf(void)
{
    if(!dma_virt_addr){
#if 1
        dma_virt_addr = dma_alloc_coherent(SD_ALLOC_LENGTH, (unsigned long *)(&dma_phy_addr));
#else /* porting issue */
		dma_virt_addr = dma_alloc_coherent(SD_ALLOC_LENGTH, (unsigned long *)(dma_phy_addr));
#endif
        //dma_phy_addr = (u32 *)rtk_host->paddr;
        memset( dma_virt_addr, 0, SD_ALLOC_LENGTH);
    }

    if(!dma_virt_addr){
        printf("%s: allocate rtk sd dma buf FAIL !\n", __func__);
        return 0;
    }
    
    memset( dma_virt_addr, 0, SD_ALLOC_LENGTH);

    return 1;
}

/*static int rtk_sdmmc_free_dma_buf(struct rtk_sdmmc_host *rtk_host)
{
    if (dma_virt_addr)
        dma_free_coherent(NULL, SD_ALLOC_LENGTH, dma_virt_addr ,rtk_host->paddr);
    else
        return 0;

    return 1;
}*/

static void rtk_sdmmc_swap_data(u8 *buffer, u32 sdmmc_base)
{
    buffer[3] = buffer[2];
    buffer[2] = buffer[1];
    buffer[1] = buffer[0];
    buffer[0] = buffer[3+4];
    buffer[3+4] = buffer[3+3];
    buffer[3+3] = buffer[3+2];
    buffer[3+2] = buffer[3+1];
    buffer[3+1] = buffer[7+4];
    buffer[7+4] = buffer[7+3];
    buffer[7+3] = buffer[7+2];
    buffer[7+2] = buffer[7+1];
    buffer[7+1] = buffer[11+4];
    buffer[11+4] = buffer[11+3];
    buffer[11+3] = buffer[11+2];
    buffer[11+2] = buffer[11+1];
    buffer[11+1] = readb(sdmmc_base + SD_CMD5);
}

static int rtk_sdmmc_send_cmd_get_rsp(struct sdmmc_cmd_pkt *cmd_info)
{
    u8 cmd_idx = cmd_info->cmd->cmdidx;
    u32 sd_arg = 0;
    s8 rsp_para1 = 0;
    s8 rsp_para2 = 0;
    s8 rsp_para3 = 0;
    u8 rsp_len = cmd_info->rsp_len;
    u32 *rsp = (u32 *)&cmd_info->cmd->response;
    u32 dma_val = 0;
    u32 byte_count = 0x200;
    u32 block_count = 1;
    u64 sa = 0;
    u8 RESP17_buffer[16];
    int ret = 0;
    //int i=0;
    struct rtk_sdmmc_host *rtk_host = cmd_info->rtk_host;
    u32 sdmmc_base = rtk_host->sdmmc_base;

    rtk_sdmmc_set_rspparam(cmd_info);

    sd_arg = cmd_info->cmd->cmdarg;
    rsp_para1 = cmd_info->rsp_para1;
    rsp_para2 = cmd_info->rsp_para2;
    rsp_para3 = cmd_info->rsp_para3;

    if (rsp_para1 != -1) {
        u8 cfg1 = readb(sdmmc_base + SD_CONFIGURE1);
        cfg1 = (cfg1 & 0xC0) | (rsp_para1 & 0x3F); // Preserve bits 7:6 (clock divider)
        writeb(cfg1, sdmmc_base + SD_CONFIGURE1);
    }

    writeb(rsp_para2, sdmmc_base + SD_CONFIGURE2);

    if (rsp_para3 != -1)
        writeb(rsp_para3, sdmmc_base + SD_CONFIGURE3);

    g_cmd[0] = (0x40 | cmd_idx);
    g_cmd[1] = (sd_arg >> 24) & 0xff;
    g_cmd[2] = (sd_arg >> 16) & 0xff;
    g_cmd[3] = (sd_arg >> 8) & 0xff;
    g_cmd[4] = sd_arg & 0x000000FF;
    g_cmd[5] = 0x00000000;

    writeb(g_cmd[0], sdmmc_base + SD_CMD0);
    writeb(g_cmd[1], sdmmc_base + SD_CMD1);
    writeb(g_cmd[2], sdmmc_base + SD_CMD2);
    writeb(g_cmd[3], sdmmc_base + SD_CMD3);
    writeb(g_cmd[4], sdmmc_base + SD_CMD4);
    writeb(g_cmd[5], sdmmc_base + SD_CMD5);

    rtk_host->cmd_opcode = cmd_idx;
    
    if(RESP_TYPE_17B & rsp_para2){
        /*remap the resp dst buffer to un-cache*/
        sa = (u64)((void *)dma_phy_addr);
        sa = sa / 8;
        dma_val = RSP17_SEL | DDR_WR | DMA_XFER;
        writeb(byte_count, sdmmc_base + SD_BYTE_CNT_L); //0x24
        writeb(byte_count >> 8, sdmmc_base + SD_BYTE_CNT_H); //0x28
        writeb(block_count, sdmmc_base + SD_BLOCK_CNT_L); //0x2C
        writeb(block_count >> 8, sdmmc_base + SD_BLOCK_CNT_H); //0x30

        writel(sa, sdmmc_base + CR_SD_DMA_CTL1); //espeical for R2
        writel(0x00000001, sdmmc_base + CR_SD_DMA_CTL2); //espeical for R2
        writel(dma_val, sdmmc_base + CR_SD_DMA_CTL3); //espeical for R2
		flush_cache((uintptr_t)dma_virt_addr, SD_ALLOC_LENGTH);
    }
    else if(RESP_TYPE_6B & rsp_para2){
        //do nothing
    }

    ret = rtk_sdmmc_cpu_wait(rtk_host, SD_SENDCMDGETRSP);

	if(ret == 0){
		rtk_sdmmc_read_rsp(rtk_host, (void *)dma_virt_addr, rsp_len);

		if(rsp_len == 16){
			memcpy(RESP17_buffer, (void *)dma_virt_addr, 16);
			rtk_sdmmc_swap_data(RESP17_buffer, sdmmc_base);
			memcpy(rsp, (void *)RESP17_buffer, 16);
		}
		else{
			memcpy(rsp, (void *)dma_virt_addr, 16);
		}
	}
	else {
		rtk_sdmmc_read_rsp(rtk_host, rsp, rsp_len);
	}

	rtk_sdmmc_sync(rtk_host);

	/*if (cmd_idx == SD_CMD_SEND_RELATIVE_ADDR){
		#ifdef RTK_SD_DEBUG
		printf("%s: SD/MMC card init done.\n", __func__);
		#endif
	}*/
	//memset(dma_virt_addr, 0x00, SD_ALLOC_LENGTH);

    return ret;
}

int rtk_sdmmc_request(struct mmc *mmc, struct mmc_cmd *cmd, struct mmc_data *data)
{
	struct rtk_sdmmc_host *rtk_host = (struct rtk_sdmmc_host *)mmc->priv;
	struct sdmmc_cmd_pkt cmd_info;
	u32 sdmmc_base = rtk_host->sdmmc_base;
	int ret = 0;



	#ifdef RTK_SD_DEBUG
	printf("DEBUG_SD: Sending CMD%d (arg=0x%08x) rsp_len=",
	       cmd->cmdidx, cmd->cmdarg);
	#endif

	memset(&cmd_info, 0, sizeof(struct sdmmc_cmd_pkt));
	cmd_info.rsp_para1 = -1;
	cmd_info.rsp_para3 = -1;

	cmd_info.cmd = cmd;
	cmd_info.rtk_host = rtk_host;
	cmd_info.rsp_para2 = rtk_sdmmc_get_rsp_type(cmd_info.cmd);
	cmd_info.rsp_len = rtk_sdmmc_get_rsp_len(cmd_info.rsp_para2);

	#ifdef RTK_SD_DEBUG
	printf("%d\n", cmd_info.rsp_len);
	#endif



	if(cmd_info.cmd->cmdidx == MMC_CMD_SEND_OP_COND) {
		mmc_detected = 1;
	}
#if CONFIG_IS_ENABLED(MMC_UHS_SUPPORT)
	else if(cmd_info.cmd->cmdidx == SD_CMD_SWITCH_UHS18V) {
        	writeb(0x40, sdmmc_base + SD_BUS_STATUS);
	}
#endif

	if(data){
		cmd_info.data = data;
		ret = rtk_sdmmc_stream(&cmd_info);
	}
	else{
		cmd_info.data = NULL;
		rtk_sdmmc_allocate_dma_buf();
		ret = rtk_sdmmc_send_cmd_get_rsp(&cmd_info);

		/* CMD16 (SET_BLOCKLEN) often times out after CMD12 (STOP)
		 * because the SD card is still busy. Retry once with a
		 * small delay and controller reset to recover. Without
		 * this, fatwrite fails because mmc_set_blocklen() returns
		 * an error before the write command is ever sent. */
		if (ret && cmd->cmdidx == MMC_CMD_SET_BLOCKLEN) {
			#ifdef RTK_SD_DEBUG
			printf("DEBUG_SD: CMD16 failed, retrying after reset...\n");
			#endif
			udelay(200);
			rtk_sdmmc_reset(rtk_host);
			memset(&cmd_info, 0, sizeof(cmd_info));
			cmd_info.rsp_para1 = -1;
			cmd_info.rsp_para3 = -1;
			cmd_info.cmd = cmd;
			cmd_info.rtk_host = rtk_host;
			cmd_info.rsp_para2 = rtk_sdmmc_get_rsp_type(cmd);
			cmd_info.rsp_len = rtk_sdmmc_get_rsp_len(cmd_info.rsp_para2);
			rtk_sdmmc_allocate_dma_buf();
			ret = rtk_sdmmc_send_cmd_get_rsp(&cmd_info);
		}
#if CONFIG_IS_ENABLED(MMC_UHS_SUPPORT)
		if(cmd_info.cmd->cmdidx == SD_CMD_SEND_RELATIVE_ADDR)	
			 sdmmc_rca = ((cmd->response[0]) >> RCA_SHIFTER);
#endif /* CONFIG_SD30 */
	}

	if (ret) {
		#ifdef RTK_SD_DEBUG
		printf("DEBUG_SD: CMD%d FAILED (ret=%d)! Resp: %08x %08x %08x %08x SD_BUS=0x%02x\n",
		       cmd->cmdidx, ret,
		       cmd->response[0], cmd->response[1],
		       cmd->response[2], cmd->response[3],
		       readb(rtk_host->sdmmc_base + 0x0120));
		#endif
	}
	else {
		#ifdef RTK_SD_DEBUG
		printf("DEBUG_SD: CMD%d SUCCESS! Resp: %08x %08x %08x %08x SD_BUS=0x%02x\n",
		       cmd->cmdidx,
		       cmd->response[0], cmd->response[1],
		       cmd->response[2], cmd->response[3],
		       readb(rtk_host->sdmmc_base + 0x0120));
		#endif
	}

    /* VERY IMPORTANT: Clear DMA control state after every request!
     * The vendor driver does this. Without this, previous DMA states
     * (like from CMD13) will corrupt the next DMA transfer (CMD17).
     */
    writel(0x00000000, sdmmc_base + CR_SD_DMA_CTL3);

	return ret;
}

static void rtk_sdmmc_set_access_mode(struct rtk_sdmmc_host *rtk_host,u8 level)
{
    u32 sdmmc_base = rtk_host->sdmmc_base;
    u32 tmp_bits = 0;

    tmp_bits = readb(sdmmc_base + SD_CONFIGURE1) & ~MODE_SEL_MASK;

    if(level == ACCESS_MODE_SD20)
        tmp_bits |= MODE_SEL_SD20;
    else if(level == ACCESS_MODE_DDR)
        tmp_bits |= MODE_SEL_DDR;
    else if(level == ACCESS_MODE_SD30)
        tmp_bits |= (MODE_SEL_SD30 | SD30_ASYNC_FIFO_RST);
    else
        tmp_bits |= MODE_SEL_SD20;

    writeb(tmp_bits, sdmmc_base + SD_CONFIGURE1);
}

static void rtk_sdmmc_set_bits(struct rtk_sdmmc_host *rtk_host, unsigned int set_bit)
{
    u32 sdmmc_base = rtk_host->sdmmc_base;
    u32 tmp_bits = 0;

    tmp_bits = readb(sdmmc_base + SD_CONFIGURE1);
    if((tmp_bits & MASK_BUS_WIDTH) != set_bit){
        tmp_bits &= ~MASK_BUS_WIDTH;
        writeb(tmp_bits | set_bit, sdmmc_base + SD_CONFIGURE1);
    }

}

void rtk_sdmmc_set_ios(struct mmc *mmc, unsigned int caps)
{
	struct rtk_sdmmc_host *rtk_host = (struct rtk_sdmmc_host *)mmc->priv;

	if ( caps & MMC_IOS_BUSWIDTH/*bit2*/ ) {
		if (mmc->bus_width == 4){
			rtk_sdmmc_set_bits(rtk_host, BUS_WIDTH_4);
		}
		else{
			rtk_sdmmc_set_bits(rtk_host, BUS_WIDTH_1);
		}
	}

	if( caps & MMC_IOS_CLK/*bit1*/ ) {
#if CONFIG_IS_ENABLED(MMC_UHS_SUPPORT)
		if(mmc->clock >= 208000000) {
			rtk_sdmmc_set_access_mode(rtk_host, ACCESS_MODE_SD30);
			rtk_sdmmc_speed(rtk_host, SDMMC_CLOCK_208000KHZ);
		}
		else if(mmc->clock>=100000000) {
			rtk_sdmmc_set_access_mode(rtk_host, ACCESS_MODE_SD30);
			rtk_sdmmc_speed(rtk_host, SDMMC_CLOCK_100000KHZ);
		}
		else if(mmc->clock >= 50000000) {
#else
		if(mmc->clock >= 50000000) {
#endif
			rtk_sdmmc_set_access_mode(rtk_host, ACCESS_MODE_SD20);
			rtk_sdmmc_speed(rtk_host, SDMMC_CLOCK_50000KHZ);
		}
		else if(mmc->clock >= 25000000) {
			rtk_sdmmc_set_access_mode(rtk_host, ACCESS_MODE_SD20);
			rtk_sdmmc_speed(rtk_host, SDMMC_CLOCK_25000KHZ);
            rtk_sdmmc_set_bits(rtk_host, BUS_WIDTH_4);
		}
		else if(mmc->clock >= 6200000) {
			rtk_sdmmc_speed(rtk_host, SDMMC_CLOCK_6200KHZ);
		}
		else if(mmc->clock == 0) {
			/* When clock is 0, U-Boot MMC core is starting initialization
			 * (e.g. 'mmc dev 2' after a hotplug). Reset the SD card module
			 * to clear any stale state (like 4-bit mode) from previous cards. */
			writeb(0xFF, rtk_host->sdmmc_base + CR_CARD_STOP); // CR_CARD_STOP
			writeb(0x00, rtk_host->sdmmc_base + CR_CARD_STOP);
			rtk_sdmmc_speed(rtk_host, SDMMC_CLOCK_400KHZ);
		}
		else {
			rtk_sdmmc_speed(rtk_host, SDMMC_CLOCK_400KHZ);
		}
	}
}

static __maybe_unused void rtk_sdmmc_init_setup_lk(void);

void rtk_sdmmc_init_setup(struct mmc *mmc)
{
    struct rtk_sdmmc_host *rtk_host;
    if(mmc == NULL){
        printf("SD mmc not initialized\n");
        return;
    }
    
    rtk_host = (struct rtk_sdmmc_host *)mmc->priv;
    if(rtk_host == NULL){
        printf("SD host not initialized\n");
        return;
    }
    
    u32 sdmmc_base = rtk_host->sdmmc_base;
    u32 pll_base = rtk_host->crt_base;
    u32 isopad_base = 0x9804f000;

    u32 pmux_misc = 0x9804F000;
    u32 pmux_iso  = 0x9804E000;
    u32 iso_gpio_base = 0x98007100;
    u32 reg_dir = iso_gpio_base + 0x00;
    u32 reg_dato = iso_gpio_base + 0x04;
    u32 emmc_base = rtk_host->emmc_base;
    int success_method = -1;

    for (int method = 0; method < 6; method++) {
        #ifdef RTK_SD_DEBUG
        printf("\n--- Trying SD Init Method %d ---\n", method);
        #endif

        /* 1. Reset everything to LK defaults to ensure clean slate */
        writel(00000000, (void *)(uintptr_t)(pmux_misc + 0x04)); /* PMUX SD3 back to gpio */
        writel(00000000, (void *)(uintptr_t)(pmux_iso + 0x48));  /* PMUX sdio_loc back to gpio */
        writel(0x70030076, (void *)(uintptr_t)(isopad_base + 0x0C)); /* ISOPAD back to LK */
        writel(0x00100100, (void *)(uintptr_t)(isopad_base + 0x10)); 
        writel(0x00000001, (void *)(uintptr_t)(isopad_base + 0x14));
        writel(readl((void *)(uintptr_t)reg_dir) & ~(1 << 30), (void *)(uintptr_t)reg_dir); /* Power GPIO to input */
        mdelay(1);

        if (method == 0) {
            #ifdef RTK_SD_DEBUG
            printf("Method 0: Linux DTS (Active Low, Func 1, Pull-Ups, No PHY)\n");
            #endif
            writel(readl((void *)(uintptr_t)reg_dir) | (1 << 30), (void *)(uintptr_t)reg_dir);
            writel(readl((void *)(uintptr_t)reg_dato) & ~(1 << 30), (void *)(uintptr_t)reg_dato);
            
            u32 pmux = readl((void *)(uintptr_t)(pmux_misc + 0x04));
            pmux &= ~(0x000FFFF8);
            pmux |= 0x00029248;
            writel(pmux, (void *)(uintptr_t)(pmux_misc + 0x04));

            writel((0x3fc3fc3 << 4) | (readl((void *)(uintptr_t)(isopad_base + 0xc)) & 0xf), (void *)(uintptr_t)(isopad_base + 0xc));
            writel(0x00300300, (void *)(uintptr_t)(isopad_base + 0x10));
            writel((readl((void *)(uintptr_t)(isopad_base + 0x14)) & 0xfffff000) | 0x3, (void *)(uintptr_t)(isopad_base + 0x14));
        }
        else if (method == 1) {
            #ifdef RTK_SD_DEBUG
            printf("Method 1: Power Active High\n");
            #endif
            writel(readl((void *)(uintptr_t)reg_dir) | (1 << 30), (void *)(uintptr_t)reg_dir);
            writel(readl((void *)(uintptr_t)reg_dato) | (1 << 30), (void *)(uintptr_t)reg_dato);
            
            u32 pmux = readl((void *)(uintptr_t)(pmux_misc + 0x04));
            pmux &= ~(0x000FFFF8);
            pmux |= 0x00029248;
            writel(pmux, (void *)(uintptr_t)(pmux_misc + 0x04));

            writel((0x3fc3fc3 << 4) | (readl((void *)(uintptr_t)(isopad_base + 0xc)) & 0xf), (void *)(uintptr_t)(isopad_base + 0xc));
            writel(0x00300300, (void *)(uintptr_t)(isopad_base + 0x10));
            writel((readl((void *)(uintptr_t)(isopad_base + 0x14)) & 0xfffff000) | 0x3, (void *)(uintptr_t)(isopad_base + 0x14));
        }
        else if (method == 2) {
            #ifdef RTK_SD_DEBUG
            printf("Method 2: Linux DTS + Linux PHY Writes\n");
            #endif
            writel(readl((void *)(uintptr_t)reg_dir) | (1 << 30), (void *)(uintptr_t)reg_dir);
            writel(readl((void *)(uintptr_t)reg_dato) & ~(1 << 30), (void *)(uintptr_t)reg_dato);
            
            u32 pmux = readl((void *)(uintptr_t)(pmux_misc + 0x04));
            pmux &= ~(0x000FFFF8);
            pmux |= 0x00029248;
            writel(pmux, (void *)(uintptr_t)(pmux_misc + 0x04));

            writel((0x3fc3fc3 << 4) | (readl((void *)(uintptr_t)(isopad_base + 0xc)) & 0xf), (void *)(uintptr_t)(isopad_base + 0xc));
            writel(0x00300300, (void *)(uintptr_t)(isopad_base + 0x10));
            writel((readl((void *)(uintptr_t)(isopad_base + 0x14)) & 0xfffff000) | 0x3, (void *)(uintptr_t)(isopad_base + 0x14));
            
            writel(0x19A65CCB, (void *)(uintptr_t)(isopad_base + 0x34));
            writel(0x00267CCF, (void *)(uintptr_t)(isopad_base + 0x38));
            writel(0x00267CCF, (void *)(uintptr_t)(isopad_base + 0x3c));
        }
        else if (method == 3) {
            #ifdef RTK_SD_DEBUG
            printf("Method 3: PMUX sdio_loc0 (Func 2)\n");
            #endif
            writel(readl((void *)(uintptr_t)reg_dir) | (1 << 30), (void *)(uintptr_t)reg_dir);
            writel(readl((void *)(uintptr_t)reg_dato) & ~(1 << 30), (void *)(uintptr_t)reg_dato);
            
            u32 pmux = readl((void *)(uintptr_t)(pmux_iso + 0x48));
            pmux &= ~(0x30); /* clear bits 4,5 */
            pmux |= (0x2 << 4); /* set func 2 for sdio_loc */
            writel(pmux, (void *)(uintptr_t)(pmux_iso + 0x48));

            writel((0x3fc3fc3 << 4) | (readl((void *)(uintptr_t)(isopad_base + 0xc)) & 0xf), (void *)(uintptr_t)(isopad_base + 0xc));
            writel(0x00300300, (void *)(uintptr_t)(isopad_base + 0x10));
            writel((readl((void *)(uintptr_t)(isopad_base + 0x14)) & 0xfffff000) | 0x3, (void *)(uintptr_t)(isopad_base + 0x14));
        }
        else if (method == 4) {
            #ifdef RTK_SD_DEBUG
            printf("Method 4: LK Default + Power Low + Delay\n");
            #endif
            writel(readl((void *)(uintptr_t)reg_dir) | (1 << 30), (void *)(uintptr_t)reg_dir);
            writel(readl((void *)(uintptr_t)reg_dato) & ~(1 << 30), (void *)(uintptr_t)reg_dato);
            mdelay(1);
        }
        else if (method == 5) {
            #ifdef RTK_SD_DEBUG
            printf("Method 5: PMUX Func 1, NO ISOPAD config\n");
            #endif
            writel(readl((void *)(uintptr_t)reg_dir) | (1 << 30), (void *)(uintptr_t)reg_dir);
            writel(readl((void *)(uintptr_t)reg_dato) & ~(1 << 30), (void *)(uintptr_t)reg_dato);
            
            u32 pmux = readl((void *)(uintptr_t)(pmux_misc + 0x04));
            pmux &= ~(0x000FFFF8);
            pmux |= 0x00029248;
            writel(pmux, (void *)(uintptr_t)(pmux_misc + 0x04));
        }

        mdelay(1); /* Wait for power/pins to stabilize */

        /* Reset SD Controller */
        writel(0x00540000, pll_base + 0x04);
        writel(0x05400000, pll_base + 0x00);
        mdelay(1);
        writel(0x00540054, pll_base + 0x04);
        writel(0x05400540, pll_base + 0x00);

        /* Enable SD clocks safely */
        u32 clken2 = readl((void *)(uintptr_t)(pll_base + 0x54));
        clken2 |= 0x0000C000;
        writel(clken2, (void *)(uintptr_t)(pll_base + 0x54));
        
        udelay(500);

        u8 bus_status = readb(sdmmc_base + SD_BUS_STATUS); /* 0x00D9 */
        #ifdef RTK_SD_DEBUG
        printf("-> SD_BUS_STATUS = 0x%02x\n", bus_status);
        #endif

        if (bus_status == 0x1F) {
            #ifdef RTK_SD_DEBUG
            printf("-> SUCCESS! Method %d gives 0x1F bus status!\n", method);
            #endif
            success_method = method;
            break; /* Stop here and continue with this configuration! */
        }
    }

    if (success_method == -1) {
        #ifdef RTK_SD_DEBUG
        printf("-> ALL METHODS FAILED TO YIELD 0x1F. Falling back to Method 0.\n");
        #endif
        writel(readl((void *)(uintptr_t)reg_dir) | (1 << 30), (void *)(uintptr_t)reg_dir);
        writel(readl((void *)(uintptr_t)reg_dato) & ~(1 << 30), (void *)(uintptr_t)reg_dato);
        
        u32 pmux = readl((void *)(uintptr_t)(pmux_misc + 0x04));
        pmux &= ~(0x000FFFF8);
        pmux |= 0x00029248;
        writel(pmux, (void *)(uintptr_t)(pmux_misc + 0x04));

        writel((0x3fc3fc3 << 4) | (readl((void *)(uintptr_t)(isopad_base + 0xc)) & 0xf), (void *)(uintptr_t)(isopad_base + 0xc));
        writel(0x00300300, (void *)(uintptr_t)(isopad_base + 0x10));
        writel((readl((void *)(uintptr_t)(isopad_base + 0x14)) & 0xfffff000) | 0x3, (void *)(uintptr_t)(isopad_base + 0x14));
    }

    /* Restore combo PHY settings (from old U-Boot driver / JIM's patch) */
    emmc_base = rtk_host->emmc_base; // 0x98012000
    writel(0x03200332, emmc_base + 0x618);
    writel(0x55550555, emmc_base + 0x604);
    writel(0x33333323, emmc_base + 0x610);
    writel(0x00003333, emmc_base + 0x634); // Enlarge signal for SD 3.0
    writel(0x33333333, emmc_base + 0x638);

    /* Also disable L4 gate (if needed) */
    writel(readl(sdmmc_base + 0x20) | 0x02, sdmmc_base + 0x20);
    writel(readl(sdmmc_base + 0x20) & (~0x01), sdmmc_base + 0x20);
    writel(readl(sdmmc_base + 0x20) | 0x00000001, sdmmc_base + 0x20);
    mdelay(1);

    /* PLL Initialization sequence matching Linux/LK */
    writel(readl(pll_base + 0x01EC) | 0x00000004, pll_base + 0x01EC);
    writel(readl(pll_base + 0x01EC) | 0x00000007, pll_base + 0x01EC);

    writel(0x00000003, pll_base + 0x01E0);
    mdelay(1);
    writel(0x00002003, pll_base + 0x01E0);

    udelay(500);
    writel(0x00000006, pll_base + 0x01EC);
    writel(readl(sdmmc_base + 0x0078) | 0x00070000, sdmmc_base + 0x0078);
    udelay(200);
    writel(0x00000007, pll_base + 0x01EC);
    mdelay(1);

    writel(0x04515893, pll_base + 0x01E4);
    writel(0x00564388, pll_base + 0x01E8);
    udelay(200);

    /* Execute LK initialization sequence which turns on the PLLs */
    rtk_sdmmc_init_setup_lk();
    writel(0x00000007, pll_base + 0x01EC);
    mdelay(1);

    writeb(0x3, sdmmc_base + 0x008E);

    udelay(500);
    writel(0x00000006, pll_base + 0x01EC);
    writel(readl(sdmmc_base + 0x0078) & 0xFFF8FFFF, sdmmc_base + 0x0078);
    udelay(500);
    writel(0x00000007, pll_base + 0x01EC);
    mdelay(1);

    writeb(readb(sdmmc_base + SD_CONFIGURE1) & 0xEF, sdmmc_base + SD_CONFIGURE1);
    writel(0x00000007, pll_base + 0x01EC);
    udelay(500);
    writeb(0xD0, sdmmc_base + SD_CONFIGURE1);
    writeb(0xFF, sdmmc_base + SD_STATUS1);
    writeb(0xFF, sdmmc_base + SD_STATUS2);
    writeb(0x00, sdmmc_base + SD_CONFIGURE3);

    rtk_sdmmc_speed(rtk_host, SDMMC_CLOCK_400KHZ);

    writel(0x00000000, sdmmc_base + CR_SD_PAD_CTL); // change to 3.3v

    writel(0x00000016, sdmmc_base + CR_SD_ISR);     // enable interrupt
    writel(0x00000016, sdmmc_base + CR_SD_ISREN);   // disable all first
    writel(0x00000007, sdmmc_base + CR_SD_ISREN);   // then enable card end + error
    rtk_sdmmc_sync(rtk_host);

    /* Card module setup - CRITICAL for DMA data transfer! */
    writeb(0xFF, sdmmc_base + CR_CARD_STOP);        // SD Card module transfer stop
    writeb(0x00, sdmmc_base + CR_CARD_STOP);        // SD Card module transfer start
    writeb(0x02, sdmmc_base + CARD_SELECT);         // Select SD IP
    writeb(0x04, sdmmc_base + CR_CARD_OE);          // SD/MMC card output enable (bit 2)
    writeb(0x04, sdmmc_base + CARD_CLOCK_EN_CTL);   // SD Card Module Clock Enable (bit 2)
    writeb(0xD0, sdmmc_base + SD_CONFIGURE1);
    writeb(0x00, sdmmc_base + SD_STATUS2);          // Clear timeout error

    /* Sample/push point control */
    writeb(0x00, sdmmc_base + SD_SAMPLE_POINT_CTL); // sample point default
    writeb(0x00, sdmmc_base + SD_PUSH_POINT_CTL);   // push point default

    rtk_sdmmc_sync(rtk_host);
}

static __maybe_unused void rtk_sdmmc_init_setup_lk(void)
{
	struct rtk_sdmmc_host *rtk_host = sd_rtk_sdmmc_host;

	if( rtk_host == NULL ) {
		printf("SD host not initialized\n");
		return;	
	}

	u32 emmc_base = rtk_host->emmc_base;
    //printf("%s , rtk_host->sdmmc_base = %x\n", __func__, rtk_host->sdmmc_base);
    //printf("%s , rtk_host->crt_base = %x\n", __func__, rtk_host->crt_base);
    //printf("%s , rtk_host->emmc_base = %x\n", __func__, rtk_host->emmc_base);
    //printf("%s , rtk_host->sysbrdg = %x\n", __func__, rtk_host->sysbrdg);

    writel(0x03200332,0x98012618);
    writel(0x55550555,0x98012604);
    writel(0x33333323,0x98012610);
    /*SD PLL Initialization, jamestai20150721*/
    writel(readl(rtk_host->crt_base + CR_PLL_SD4) | 0x00000004, rtk_host->crt_base + CR_PLL_SD4);
    writel(readl(rtk_host->crt_base + CR_PLL_SD4) | 0x00000007, rtk_host->crt_base + CR_PLL_SD4);

    writel(0x00002003, rtk_host->crt_base + CR_PLL_SD1); //PLL_SD1

    if(readl(rtk_host->sysbrdg+0x204)!=0x0)
        writel(0x40000000,rtk_host->sdmmc_base+0x2c);
    udelay(500);
    writel(0x00000006, rtk_host->crt_base + 0x01EC);
    writel(readl(rtk_host->sdmmc_base + CR_SD_CKGEN_CTL) | 0x00070000, rtk_host->sdmmc_base + CR_SD_CKGEN_CTL); //Switch SD source clock to 4MHz by Hsin-yin
    udelay(200);
    writel(0x00000007, rtk_host->crt_base + 0x01EC);
    if(readl(rtk_host->sysbrdg+0x204)!=0x0)
        writel(0x00000000,rtk_host->sdmmc_base+0x2c);

    if(readl(rtk_host->sysbrdg+0x204)!=0x0)	//A01 version, we add dummy register
        writel(0x40000000,rtk_host->sdmmc_base+0x2c);
    udelay(500);
    writel(0x00000006, rtk_host->crt_base + 0x01EC);
    writel(0x04517893, rtk_host->crt_base + CR_PLL_SD2); //Reduce the impact of spectrum by Hsin-yin, jamestai20150302
    writel(0x00564388, rtk_host->crt_base + CR_PLL_SD3); //Set PLL clock rate, default clock 100MHz
    udelay(200);
    writel(0x00000007, rtk_host->crt_base + 0x01EC);
    if(readl(rtk_host->sysbrdg+0x204)!=0x0)
        writel(0x00000000,rtk_host->sdmmc_base+0x2c);

    writel(readl(rtk_host->crt_base + 0x04) | (0x1 << 10), rtk_host->crt_base + 0x04);
    writel(readl(rtk_host->crt_base + 0x0C) | (0x1 << 25) | (0x1 << 31), rtk_host->crt_base + 0x0C);
    //writel(readl(rtk_host->sdmmc_base + 0x20) | 0x00000003, rtk_host->sdmmc_base + 0x20);
    writel(readl(rtk_host->sdmmc_base + 0x20) |0x02, rtk_host->sdmmc_base + 0x20);    //Disable L4 gate

    writel(readl(rtk_host->sdmmc_base + 0x20) & (~0x01), rtk_host->sdmmc_base + 0x20);
    writel(readl(rtk_host->sdmmc_base + 0x20) | 0x00000001, rtk_host->sdmmc_base + 0x20);   //reset the DMA

    if(readl(rtk_host->sysbrdg+0x204)!=0x0)
        writel(0x40000000,rtk_host->sdmmc_base+0x2c);
    udelay(500);
	writel(0x00000006, rtk_host->crt_base + 0x01EC);
	writel(readl(rtk_host->sdmmc_base + CR_SD_CKGEN_CTL) & 0xFFF8FFFF, rtk_host->sdmmc_base + CR_SD_CKGEN_CTL); //Switch SD source clock to normal clock source by Hsin-yin
	udelay(500);
	writel(0x00000007, rtk_host->crt_base + 0x01EC);
    if(readl(rtk_host->sysbrdg+0x204)!=0x0)
        writel(0x00000000,rtk_host->sdmmc_base+0x2c);

    writeb(readb(rtk_host->sdmmc_base + SD_CONFIGURE1) & 0x000000EF, rtk_host->sdmmc_base + SD_CONFIGURE1); //Reset FIFO pointer by Hsin-yin
    writel(0x00000007, rtk_host->crt_base + CR_PLL_SD4); //PLL_SD4
	udelay(500);
	writeb(0xD0, rtk_host->sdmmc_base + SD_CONFIGURE1);
	rtk_sdmmc_speed(rtk_host, SDMMC_CLOCK_400KHZ);

	writel(0x00003333, emmc_base + 0x634);         //JIM modified this part from 3333 to 5555 to enlarge the signal to work around a issue that can not recognize some SD 3.0 card
    writel(0x33333333, emmc_base + 0x638);

	writel(0x00000000, rtk_host->sdmmc_base + CR_SD_PAD_CTL); //change to 3.3v

	writel(0x00000016, rtk_host->sdmmc_base + CR_SD_ISR); //enable interrupt
	writel(0x00000016, rtk_host->sdmmc_base + CR_SD_ISREN); // disable all first
	writel(0x00000007, rtk_host->sdmmc_base + CR_SD_ISREN); // then enable card end + error
	rtk_sdmmc_sync(rtk_host);

	/* Card module setup - CRITICAL for DMA data transfer! */
	writeb(0xFF, rtk_host->sdmmc_base + CR_CARD_STOP);        // SD Card module transfer stop
	writeb(0x00, rtk_host->sdmmc_base + CR_CARD_STOP);        // SD Card module transfer start
	writeb(0x02, rtk_host->sdmmc_base + CARD_SELECT);         // Select SD IP
	writeb(0x04, rtk_host->sdmmc_base + CR_CARD_OE);          // SD/MMC card output enable (bit 2)
	writeb(0x04, rtk_host->sdmmc_base + CARD_CLOCK_EN_CTL);   // SD Card Module Clock Enable (bit 2)
	writeb(0xD0, rtk_host->sdmmc_base + SD_CONFIGURE1);
	writeb(0x00, rtk_host->sdmmc_base + SD_STATUS2);          // Clear timeout error

	/* Sample/push point control */
	writeb(0x00, rtk_host->sdmmc_base + SD_SAMPLE_POINT_CTL); // sample point default
	writeb(0x00, rtk_host->sdmmc_base + SD_PUSH_POINT_CTL);   // push point default

	rtk_sdmmc_sync(rtk_host);
}

int rtk_sdmmc_getcd(struct mmc *mmc){

	struct rtk_sdmmc_host *rtk_host = (struct rtk_sdmmc_host *)mmc->priv;
	u32 sdmmc_base = rtk_host->sdmmc_base;
	u8 reginfo = 0;

	reginfo = readb(sdmmc_base + CARD_EXIST);
    
    #ifdef RTK_SD_DEBUG
    //printf("rtk_sdmmc_getcd: regCARD_EXIST=0x%02x (SD_EXISTENCE=0x%02x)\n", reginfo, SD_EXISTENCE);
    #endif

	/* 
     * Hardware CARD_EXIST is NOT connected to the physical slot on this board!
     * It always reads 0x04 whether the card is inserted or not.
     * We MUST force return 1 to bypass it.
     */
	return 1;
}

extern void sd_register(struct mmc *mmc);
int board_sd_init(struct bd_info *bis)
{
    struct mmc *mmc = NULL;
    struct rtk_sdmmc_host *rtk_host = NULL;

    mmc = malloc(sizeof(struct mmc));

    if (!mmc) {
		printf("%s %d: malloc failed\n", __FUNCTION__, __LINE__);
		return -ENOMEM;
    }

    rtk_host = malloc(sizeof(struct rtk_sdmmc_host));
	if (!rtk_host) {
		printf("%s %d: malloc failed\n", __FUNCTION__, __LINE__);
		return -ENOMEM;
	}
    
    sd_mmc = mmc;
    sd_rtk_sdmmc_host = rtk_host;

    rtk_host->sdmmc_base = 0x98010400;
    rtk_host->crt_base = 0x98000000;
    rtk_host->emmc_base = 0x98012000;
    rtk_host->sysbrdg = 0x9801A000;

    //printf("%s , rtk_host->sdmmc_base = %x\n", __func__, rtk_host->sdmmc_base);
    //printf("%s , rtk_host->crt_base = %x\n", __func__, rtk_host->crt_base);
    //printf("%s , rtk_host->emmc_base = %x\n", __func__, rtk_host->emmc_base);
    //printf("%s , rtk_host->sysbrdg = %x\n", __func__, rtk_host->sysbrdg);

	// DM_MMC: name is set by rtk_sd.c
	// DM_MMC: ops are in rtk_sd.c
	// DM_MMC: set_ios is in rtk_sd.c
	// DM_MMC: init is in rtk_sd.c
	// DM_MMC: getcd is in rtk_sd.c
#if CONFIG_IS_ENABLED(MMC_UHS_SUPPORT)
	// mmc->switch_voltage is handled by DM dm_mmc_ops in rtk_sd_fresh.c
#endif
	mmc->priv = rtk_host;

	// DM_MMC: voltages set via mmc_config in rtk_sd.c

	// DM_MMC: host_caps set via mmc_config in rtk_sd.c

    // DM_MMC: f_min set via mmc_config in rtk_sd.c
	// DM_MMC: f_max set via mmc_config in rtk_sd.c

    #ifdef RTK_SD_DEBUG
    printf("MMC:   === SD INIT DEBUG START ===\n");
    #endif
    #ifdef RTK_SD_DEBUG
    printf("sdmmc_base=0x%08x crt_base=0x%08x emmc_base=0x%08x sysbrdg=0x%08x\n",
           rtk_host->sdmmc_base, rtk_host->crt_base, rtk_host->emmc_base, rtk_host->sysbrdg);
    #endif

    u32 pre_dir = readl(0x98007100 + 0x00);
    u32 pre_dato = readl(0x98007100 + 0x04);
    u32 pre_dati = readl(0x98007100 + 0x08);
    (void)pre_dir;
    (void)pre_dato;
    (void)pre_dati;

    #ifdef RTK_SD_DEBUG
    printf("[PRE] soft_reset1(0x98000000)=0x%08x\n", readl(0x98000000));
    #endif
    #ifdef RTK_SD_DEBUG
    printf("[PRE] soft_reset2(0x98000004)=0x%08x\n", readl(0x98000004));
    #endif
    #ifdef RTK_SD_DEBUG
    printf("[PRE] soft_reset3(0x98000008)=0x%08x\n", readl(0x98000008));
    #endif
    #ifdef RTK_SD_DEBUG
    printf("[PRE] soft_reset4(0x9800000c)=0x%08x\n", readl(0x9800000c));
    #endif
    #ifdef RTK_SD_DEBUG
    printf("[PRE] clk_en_1(0x98000050)=0x%08x\n", readl(0x98000050));
    #endif
    #ifdef RTK_SD_DEBUG
    printf("[PRE] clk_en_2(0x98000054)=0x%08x\n", readl(0x98000054));
    #endif
    #ifdef RTK_SD_DEBUG
    printf("[PRE] CR_PLL_SD1(0x%08x)=0x%08x\n", rtk_host->crt_base + 0x01E0, readl(rtk_host->crt_base + 0x01E0));
    #endif
    #ifdef RTK_SD_DEBUG
    printf("[PRE] CR_PLL_SD2(0x%08x)=0x%08x\n", rtk_host->crt_base + 0x01E4, readl(rtk_host->crt_base + 0x01E4));
    #endif
    #ifdef RTK_SD_DEBUG
    printf("[PRE] CR_PLL_SD3(0x%08x)=0x%08x\n", rtk_host->crt_base + 0x01E8, readl(rtk_host->crt_base + 0x01E8));
    #endif
    #ifdef RTK_SD_DEBUG
    printf("[PRE] CR_PLL_SD4(0x%08x)=0x%08x\n", rtk_host->crt_base + 0x01EC, readl(rtk_host->crt_base + 0x01EC));
    #endif
    #ifdef RTK_SD_DEBUG
    printf("[PRE] sysbrdg+0x204=0x%08x\n", readl(rtk_host->sysbrdg + 0x204));
    #endif
    #ifdef RTK_SD_DEBUG
    printf("[PRE] SD_CONFIGURE1(0x%08x)=0x%02x\n", rtk_host->sdmmc_base + 0x180, readb(rtk_host->sdmmc_base + 0x180));
    #endif
    #ifdef RTK_SD_DEBUG
    printf("[PRE] SD_TRANSFER(0x%08x)=0x%02x\n", rtk_host->sdmmc_base + 0x193, readb(rtk_host->sdmmc_base + 0x193));
    #endif
    #ifdef RTK_SD_DEBUG
    printf("[PRE] CARD_EXIST(0x%08x)=0x%02x\n", rtk_host->sdmmc_base + 0x11f, readb(rtk_host->sdmmc_base + 0x11f));
    #endif
    #ifdef RTK_SD_DEBUG
    printf("[PRE] CARD_SELECT(0x%08x)=0x%02x\n", rtk_host->sdmmc_base + 0x10e, readb(rtk_host->sdmmc_base + 0x10e));
    #endif
    #ifdef RTK_SD_DEBUG
    printf("[PRE] CR_SD_CKGEN_CTL(0x%08x)=0x%08x\n", rtk_host->sdmmc_base + 0x078, readl(rtk_host->sdmmc_base + 0x078));
    #endif
    #ifdef RTK_SD_DEBUG
    printf("[PRE] SD_BUS_STATUS(0x%08x)=0x%02x\n", rtk_host->sdmmc_base + 0x185, readb(rtk_host->sdmmc_base + 0x185));
    #endif
    #ifdef RTK_SD_DEBUG
    printf("[GPIO] ISO_GPIO pre: GPDIR(+0x00)=0x%08x GPDATO(+0x04)=0x%08x GPDATI(+0x08)=0x%08x\n", pre_dir, pre_dato, pre_dati);
    #endif

    /* rtk_iso_gpio is located at 0x98007100 on RTD1619 (offset 0x100 from iso syscon 0x98007000) */
    
    u32 ISO_GPIO = 0x98007100;
    writel(readl((void *)(uintptr_t)(ISO_GPIO + 0x00)) | (1 << 30), (void *)(uintptr_t)(ISO_GPIO + 0x00)); // DIR OUT
    writel(readl((void *)(uintptr_t)(ISO_GPIO + 0x04)) & ~(1 << 30), (void *)(uintptr_t)(ISO_GPIO + 0x04)); // DATA LOW (ACTIVE LOW POWER ON)
    udelay(500);
    #ifdef RTK_SD_DEBUG
    printf("[GPIO] ISO_GPIO post: GPDIR(+0x00)=0x%08x GPDATO(+0x04)=0x%08x GPDATI(+0x08)=0x%08x\n", readl(0x98007100 + 0x00), readl(0x98007100 + 0x04), readl(0x98007100 + 0x08));
    #endif

    /* Initialize Hardware properly */
    {
        u32 sdmmc_base = rtk_host->sdmmc_base;
        u32 pll_base = rtk_host->crt_base;
        u32 isopad_base = 0x9804f000;

        /* ISOPAD configuration exactly like Linux */
        u32 tmp = (0x3fc3fc3 << 4) | (readl((void *)(uintptr_t)(isopad_base + 0xc)) & 0xf);
        writel(tmp, (void *)(uintptr_t)(isopad_base + 0xc));
        writel(0x00300300, (void *)(uintptr_t)(isopad_base + 0x10));
        tmp = (readl((void *)(uintptr_t)(isopad_base + 0x14)) & 0xfffff000) | 0x3;
        writel(tmp, (void *)(uintptr_t)(isopad_base + 0x14));

        /* Reset the SD Controller - RTD1619 soft_reset2 is at bit 2. Use WE masks. */
        writel(0x00540000, 0x98000004); // Pull into reset
        writel(0x05400000, 0x98000000); // Pull into reset
        mdelay(1);
        writel(0x00540054, 0x98000004); // Take out of reset
        writel(0x05400540, 0x98000000); // Take out of reset

        /* LK missing initialization for DMA and L4 gate */
        writel(readl(pll_base + 0x04) | (0x1 << 10), pll_base + 0x04);
        writel(readl(pll_base + 0x0C) | (0x1 << 25) | (0x1 << 31), pll_base + 0x0C);
        
        writel(readl(sdmmc_base + 0x20) | 0x02, sdmmc_base + 0x20);    //Disable L4 gate
        writel(readl(sdmmc_base + 0x20) & (~0x01), sdmmc_base + 0x20);
        writel(readl(sdmmc_base + 0x20) | 0x00000001, sdmmc_base + 0x20);   //reset the DMA

        /* PLL Initialization sequence matching Linux */
        writel(readl(pll_base + 0x01EC) | 0x00000004, pll_base + 0x01EC); // CR_PLL_SD4
        writel(readl(pll_base + 0x01EC) | 0x00000007, pll_base + 0x01EC);

        writel(0x00000003, pll_base + 0x01E0); // CR_PLL_SD1
        mdelay(1);
        writel(0x00002003, pll_base + 0x01E0);

        udelay(500);
        writel(0x00000006, pll_base + 0x01EC);   // Bypass
        writel(readl(sdmmc_base + 0x0078) | 0x00070000, sdmmc_base + 0x0078); // CR_SD_CKGEN_CTL switch to 4MHz
        udelay(200);
        writel(0x00000007, pll_base + 0x01EC);	// Re-lock
        mdelay(1);

        udelay(500);
        writel(0x00000006, pll_base + 0x01EC);
        writel(0x04515893, pll_base + 0x01E4); // CR_PLL_SD2
        writel(0x00564388, pll_base + 0x01E8); // CR_PLL_SD3
        udelay(200);
        writel(0x00000007, pll_base + 0x01EC);
        mdelay(1);

        writeb(0x3, sdmmc_base + 0x008E); // SD_BUS_TA_STATE

        udelay(500);
        writel(0x00000006, pll_base + 0x01EC);
        writel(readl(sdmmc_base + 0x0078) & 0xFFF8FFFF, sdmmc_base + 0x0078);
        udelay(500);
        writel(0x00000007, pll_base + 0x01EC);
        mdelay(1);

        writeb(readb(sdmmc_base + SD_CONFIGURE1) & 0x000000EF, sdmmc_base + SD_CONFIGURE1); // Reset FIFO pointer
        writel(0x00000007, pll_base + 0x01EC);
        udelay(500);
        writeb(0xD0, sdmmc_base + SD_CONFIGURE1); // SD_CONFIGURE1
        writeb(0xFF, sdmmc_base + SD_STATUS1); // Clear all status
        writeb(0xFF, sdmmc_base + SD_STATUS2); // Clear timeout error
        writeb(0x00, sdmmc_base + SD_CONFIGURE3); // Disable timeout error

        rtk_sdmmc_speed(rtk_host, SDMMC_CLOCK_400KHZ);

        writel(0x00000000, sdmmc_base + CR_SD_PAD_CTL); // change to 3.3v
        writel(0x00000016, sdmmc_base + CR_SD_ISR); // enable interrupt
        writel(0x00000017, sdmmc_base + CR_SD_ISREN); // CR_SD_ISREN
    }

	sd_register(mmc);

	return 0;
}



int rtk_sdmmc_test_mode = 1;

static int do_sdgpio(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
    u32 iso_dir = 0x98007100;
    u32 iso_dato = 0x98007104;
    u32 iso_dati = 0x98007108;
    u32 sd_bus = 0x98010585; /* sdmmc_base + 0x185 */
    int i;

    if (argc == 1 || strcmp(argv[1], "status") == 0 || strcmp(argv[1], "tree") == 0) {
        #ifdef RTK_SD_DEBUG
        printf("\n================ SD GPIO TREE =================\n");
        #endif
        #ifdef RTK_SD_DEBUG
        printf("SD_BUS_STATUS (0x98010585) = 0x%02x\n", readb(sd_bus));
        #endif
        #ifdef RTK_SD_DEBUG
        printf("\nISO GPIO Status (0-73):\n");
        #endif
        
        for (i = 0; i < 74; i++) {
            u32 reg_dir = iso_dir + (i / 32) * 0x14;
            u32 reg_dato = iso_dato + (i / 32) * 0x14;
            u32 reg_dati = iso_dati + (i / 32) * 0x14;
            
            if (i >= 32 && i < 64) {
                reg_dir = iso_dir + 0x14;
                reg_dato = iso_dato + 0x14;
                reg_dati = iso_dati + 0x14;
            } else if (i >= 64) {
                reg_dir = iso_dir + 0x28;
                reg_dato = iso_dato + 0x28;
                reg_dati = iso_dati + 0x28;
            }
            
            u32 bit = 1 << (i % 32);

            int dir = (readl((void *)(uintptr_t)reg_dir) & bit) ? 1 : 0;
            int out = (readl((void *)(uintptr_t)reg_dato) & bit) ? 1 : 0;
            int in  = (readl((void *)(uintptr_t)reg_dati) & bit) ? 1 : 0;
            
            if (dir == 1 || out == 1 || in == 1 || i == 30) {
                #ifdef RTK_SD_DEBUG
                printf("  |-- ISO GPIO %2d : DIR=%s  OUT=%d  IN=%d %s\n", 
                       i, dir ? "OUT" : "IN ", out, in, i == 30 ? "<-- SD Power?" : "");
                #endif
            }
        }
        #ifdef RTK_SD_DEBUG
        printf("===============================================\n");
        #endif
        return 0;
    }

    if (strcmp(argv[1], "set") == 0 && argc == 4) {
        int pin = simple_strtoul(argv[2], NULL, 10);
        int val = simple_strtoul(argv[3], NULL, 10);
        
        u32 reg_dir = iso_dir;
        u32 reg_dato = iso_dato;
        if (pin >= 32 && pin < 64) {
            reg_dir += 0x14;
            reg_dato += 0x14;
        } else if (pin >= 64) {
            reg_dir += 0x28;
            reg_dato += 0x28;
        }
        
        u32 bit = 1 << (pin % 32);
        u32 tmp;

        /* Set direction to OUTPUT */
        tmp = readl((void *)(uintptr_t)reg_dir);
        writel(tmp | bit, (void *)(uintptr_t)reg_dir);

        /* Set value */
        tmp = readl((void *)(uintptr_t)reg_dato);
        if (val)
            writel(tmp | bit, (void *)(uintptr_t)reg_dato);
        else
            writel(tmp & ~bit, (void *)(uintptr_t)reg_dato);

        printf("Set ISO GPIO %d to OUTPUT %d\n", pin, val);
        mdelay(1);
        printf("SD_BUS_STATUS is now: 0x%02x\n", readb(sd_bus));
        return 0;
    }

    printf("Usage:\n");
    printf("  sdgpio status       - Show SD bus and GPIO tree\n");
    printf("  sdgpio set <pin> <val> - Set ISO GPIO <pin> to <val> (0/1)\n");
    return 0;
}

U_BOOT_CMD(
    sdgpio, 4, 1, do_sdgpio,
    "SD Card GPIO Tree and Switch Utility",
    "status - show GPIO tree\n"
    "sdgpio set <pin> <val> - switch GPIO on/off"
);