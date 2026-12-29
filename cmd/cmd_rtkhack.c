#include <vsprintf.h>
#include <command.h>
#include <console.h>
#include <linux/ctype.h>
#include <linux/string.h>
#include <asm/io.h>

static void dump_hex(ulong addr, u8 *buf, int len) {
    int i;
    for (i = 0; i < len; i += 16) {
        printf("%08lx: ", addr + i);
        for (int j = 0; j < 16; j++) {
            if (i + j < len) printf("%02x ", buf[i+j]);
            else printf("   ");
        }
        printf(" | ");
        for (int j = 0; j < 16; j++) {
            if (i + j < len) {
                u8 c = buf[i+j];
                if (c >= 32 && c <= 126) printf("%c", c);
                else printf(".");
            }
        }
        printf("\n");
    }
}

static int do_rtkhack_fwtable(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
    if (argc < 2)
        return CMD_RET_USAGE;

    ulong addr = hextoul(argv[1], NULL);
    u8 *buf = (u8 *)addr;

    if (strncmp((char *)buf, "VERONA__", 8) != 0) {
        printf("Error: 'VERONA__' magic not found at 0x%08lx\n", addr);
        printf("Found: %02x %02x %02x %02x %02x %02x %02x %02x\n",
               buf[0], buf[1], buf[2], buf[3], buf[4], buf[5], buf[6], buf[7]);
        return CMD_RET_FAILURE;
    }

    printf("==========================================\n");
    printf(" Realtek VERONA__ Firmware Table Forensics\n");
    printf("==========================================\n");
    printf("Base Address: 0x%08lx\n\n", addr);

    /* Print Header (first 32 bytes) */
    printf("--- Header Metadata ---\n");
    dump_hex(addr, buf, 32);

    printf("\n--- Partition Entries (Scanning 2KB) ---\n");
    int i, j;
    for (i = 32; i < 2048; i += 32) {
        int is_empty = 1;
        for (j = 0; j < 32; j++) {
            if (buf[i+j] != 0x00 && buf[i+j] != 0xFF) {
                is_empty = 0;
                break;
            }
        }
        if (!is_empty) {
            printf("Entry at offset +0x%03x:\n", i);
            dump_hex(addr + i, buf + i, 32);
        }
    }

    return CMD_RET_SUCCESS;
}

static int do_rtkhack_tzc(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
    printf("==========================================\n");
    printf(" TZC-400 (TrustZone Controller) Forensics\n");
    printf("==========================================\n");
    
    ulong addr = 0;
    if (argc > 1) {
        addr = hextoul(argv[1], NULL);
    } else {
        printf("Usage: rtkhack tzc <base_address>\n");
        return CMD_RET_USAGE;
    }

    printf("Probing TZC-400 at 0x%08lx...\n", addr);
    printf("WARNING: If the system hangs now, this region is locked by Secure World!\n");

    u32 build_config = readl(addr + 0x000);
    u32 action = readl(addr + 0x004);
    u32 gate_keeper = readl(addr + 0x008);
    u32 spec_int = readl(addr + 0x00C);
    
    printf("Offset 0x000 (Build Config)   : 0x%08x\n", build_config);
    printf("Offset 0x004 (Action Config)  : 0x%08x\n", action);
    printf("Offset 0x008 (Gate Keeper)    : 0x%08x\n", gate_keeper);
    printf("Offset 0x00C (Speculation Int): 0x%08x\n", spec_int);

    int region;
    for (region = 0; region < 8; region++) {
        u32 reg_base = 0x100 + (region * 0x20);
        u32 base_low = readl(addr + reg_base + 0x00);
        u32 base_high = readl(addr + reg_base + 0x04);
        u32 top_low = readl(addr + reg_base + 0x08);
        u32 top_high = readl(addr + reg_base + 0x0C);
        u32 attrs = readl(addr + reg_base + 0x10);
        u32 id_access = readl(addr + reg_base + 0x14);

        if (base_low == 0 && top_low == 0 && attrs == 0)
            continue; 

        printf("\nRegion %d:\n", region);
        printf("  Base Addr : 0x%08x%08x\n", base_high, base_low);
        printf("  Top Addr  : 0x%08x%08x\n", top_high, top_low);
        printf("  Attributes: 0x%08x\n", attrs);
        printf("  ID Access : 0x%08x\n", id_access);
    }

    return CMD_RET_SUCCESS;
}

extern volatile int rtk_fuzz_active;
extern volatile int rtk_fuzz_faulted;

static int do_rtkhack_scantzc(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
    if (argc < 3) {
        printf("Usage: rtkhack scantzc <start_addr> <end_addr>\n");
        return CMD_RET_USAGE;
    }

    ulong start_addr = hextoul(argv[1], NULL);
    ulong end_addr = hextoul(argv[2], NULL);
    
    printf("==========================================\n");
    printf(" Anti-Crash Fuzzer for TZC-400\n");
    printf("==========================================\n");
    printf("Scanning from 0x%08lx to 0x%08lx (Step: 4KB)...\n", start_addr, end_addr);
    printf("Press CTRL+C to abort if it takes too long.\n\n");

    ulong addr;
    int found = 0;

    for (addr = start_addr; addr < end_addr; addr += 0x1000) {
        if (ctrlc()) {
            printf("\nAborted by user!\n");
            break;
        }
        
        // Print progress (overwrites the same line)
        printf("Probing: 0x%08lx\r", addr);

        // TZC-400 CoreSight PIDs are at offset 0xFE0
        ulong pid_addr = addr + 0xFE0;
        
        rtk_fuzz_faulted = 0;
        rtk_fuzz_active = 1;
        u32 pid0 = readl(pid_addr);
        u32 pid1 = readl(pid_addr + 4);
        u32 pid2 = readl(pid_addr + 8);
        u32 pid3 = readl(pid_addr + 12);
        rtk_fuzz_active = 0;

        if (rtk_fuzz_faulted) {
            // Memory read caused a synchronous abort! This means it's secure memory.
            continue;
        }

        // Check against TZC-400 PID signature: 0x60, 0xB4, 0x0B, 0x00
        if ((pid0 & 0xFF) == 0x60 && (pid1 & 0xFF) == 0xB4 &&
            (pid2 & 0xFF) == 0x0B && (pid3 & 0xFF) == 0x00) {
            
            printf(">>>>>>>>>>>>>>>> BINGO! <<<<<<<<<<<<<<<<\n");
            printf("TZC-400 FOUND AT: 0x%08lx\n", addr);
            printf("PID0: 0x%02x\n", pid0 & 0xFF);
            printf("PID1: 0x%02x\n", pid1 & 0xFF);
            printf("PID2: 0x%02x\n", pid2 & 0xFF);
            printf("PID3: 0x%02x\n", pid3 & 0xFF);
            printf(">>>>>>>>>>>>>>>> BINGO! <<<<<<<<<<<<<<<<\n\n");
            found++;
        }
    }

    printf("Scan complete. Found %d TZC-400 instances.\n", found);
    return CMD_RET_SUCCESS;
}

static int do_rtkhack(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
    if (argc < 2)
        return CMD_RET_USAGE;

    if (strcmp(argv[1], "fwtable") == 0) {
        return do_rtkhack_fwtable(cmdtp, flag, argc - 1, argv + 1);
    } else if (strcmp(argv[1], "tzc") == 0) {
        return do_rtkhack_tzc(cmdtp, flag, argc - 1, argv + 1);
    } else if (strcmp(argv[1], "scantzc") == 0) {
        return do_rtkhack_scantzc(cmdtp, flag, argc - 1, argv + 1);
    }

    return CMD_RET_USAGE;
}

U_BOOT_CMD(
    rtkhack, 4, 1, do_rtkhack,
    "Realtek RTD1619 Hardware Forensics Tool",
    "fwtable <addr>   - Parse VERONA__ firmware table at <addr>\n"
    "rtkhack tzc <addr>       - Probe TZC-400 registers at <addr>\n"
    "rtkhack scantzc <start> <end> - Fuzz memory to find TZC-400 base address"
);
