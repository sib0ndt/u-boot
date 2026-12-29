#include <command.h>
#include <vsprintf.h>
#include <linux/string.h>

// 1. Fungsi mesin untuk melakukan panggilan SMC ke ATF
static unsigned long smc_call(unsigned long function_id, unsigned long arg1, unsigned long arg2)
{
    register unsigned long x0 asm("x0") = function_id;
    register unsigned long x1 asm("x1") = arg1;
    register unsigned long x2 asm("x2") = arg2;

    asm volatile(
        "smc #0\n"
        : "+r" (x0)
        : "r" (x0), "r" (x1), "r" (x2)
        : "memory"
    );

    return x0;
}

// 2. Fungsi antarmuka perintah (Command Interface)
static int do_smc_test(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
    unsigned long function_id, arg1 = 0, arg2 = 0;
    unsigned long result;

    if (argc < 2) {
        return CMD_RET_USAGE;
    }

    if (!strcmp(argv[1], "scan")) {
        unsigned long start_id, end_id, i;
        if (argc < 4) {
            printf("Usage: smc_test scan <start_hex> <end_hex>\n");
            return CMD_RET_USAGE;
        }
        start_id = simple_strtoul(argv[2], NULL, 16);
        end_id = simple_strtoul(argv[3], NULL, 16);
        
        printf("==========================================\n");
        printf("  Memulai SMC Scanner (0x%08lx - 0x%08lx)\n", start_id, end_id);
        printf("  WARNING: Risiko CRASH / REBOOT sangat tinggi!\n");
        printf("==========================================\n");
        
        for (i = start_id; i <= end_id; i++) {
            result = smc_call(i, 0, 0);
            /* Jika kembalian bukan 0xFFFFFFFF (SMC_UNK), berarti valid/merespon */
            if (result != 0xFFFFFFFF) {
                printf("[+] DITEMUKAN! SMC ID: 0x%08lx -> Return: 0x%08lx\n", i, result);
            }
        }
        printf("Pemindaian Selesai.\n");
        return 0;
    }

    function_id = simple_strtoul(argv[1], NULL, 16);
    if (argc > 2) arg1 = simple_strtoul(argv[2], NULL, 16);
    if (argc > 3) arg2 = simple_strtoul(argv[3], NULL, 16);

    printf("Mengirim SMC Call ke ATF...\n");
    printf("ID: 0x%lx | Arg1: 0x%lx | Arg2: 0x%lx\n", function_id, arg1, arg2);

    result = smc_call(function_id, arg1, arg2);
    printf("Hasil (Return): 0x%lx\n", result);

    return 0;
}

// 3. Pendaftaran Perintah
U_BOOT_CMD(
    smc_test, 4, 1, do_smc_test,
    "Alat Riset Pengujian & Scanner SMC ke Secure World",
    "<function_id> [arg1] [arg2] - Kirim SMC manual\n"
    "smc_test scan <start_id> <end_id> - Brute-force SMC IDs\n"
    "Contoh:\n"
    "  smc_test 84000000 0 0\n"
    "  smc_test scan 84000000 8400FFFF\n"
    "Catatan: Semua input dalam Hexadecimal tanpa awalan 0x"
);
