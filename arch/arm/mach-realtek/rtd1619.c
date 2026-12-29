// SPDX-License-Identifier: GPL-2.0+

#include <cpu_func.h>
#include <init.h>
#include <asm/armv8/mmu.h>
#include <asm/global_data.h>
#include <asm/psci.h>
#include <asm/ptrace.h>
#include <asm/system.h>
#include <linux/sizes.h>
#include <linux/delay.h>
#include <fdtdec.h>

DECLARE_GLOBAL_DATA_PTR;

static struct mm_region rtd1619_mem_map[] = {
	{
		.virt = 0x00000000UL,
		.phys = 0x00000000UL,
		.size = 0x80000000UL,
		.attrs = PTE_BLOCK_MEMTYPE(MT_NORMAL) | PTE_BLOCK_INNER_SHARE,
	}, {
		.virt = 0x80000000UL,
		.phys = 0x80000000UL,
		.size = 0x80000000UL,
		.attrs = PTE_BLOCK_MEMTYPE(MT_DEVICE_NGNRNE) |
			 PTE_BLOCK_NON_SHARE | PTE_BLOCK_PXN | PTE_BLOCK_UXN,
	}, {
		/* List terminator */
		0,
	}
};

struct mm_region *mem_map = rtd1619_mem_map;

int dram_init(void)
{
	return fdtdec_setup_mem_size_base();
}

int dram_init_banksize(void)
{
	return fdtdec_setup_memory_banksize();
}

int print_cpuinfo(void)
{
	printf("CPU:   Realtek RTD1619 SoC (AArch64)\n");
	return 0;
}



/* 
 * U-Boot SMP Pen
 * CPUs 1-5 will jump here from LK.
 * We turn off the MMU and wait for Linux.
 */
asm(
"	.align 3\n"
"	.global u_boot_smp_pen\n"
"u_boot_smp_pen:\n"
"	/* Disable MMU and Caches to prevent Instruction Aborts when jumping to Linux */\n"
"	mrs	x0, CurrentEL\n"
"	cmp	x0, #0xC\n" /* EL3 */
"	b.eq	3f\n"
"	cmp	x0, #0x8\n" /* EL2 */
"	b.eq	2f\n"
"	/* EL1 */\n"
"	mrs	x0, sctlr_el1\n"
"	bic	x0, x0, #1\n" /* Clear M bit (MMU) */
"	bic	x0, x0, #(1 << 2)\n" /* Clear C bit (D-Cache) */
"	bic	x0, x0, #(1 << 12)\n" /* Clear I bit (I-Cache) */
"	msr	sctlr_el1, x0\n"
"	isb\n"
"	b	4f\n"
"2:	/* EL2 */\n"
"	mrs	x0, sctlr_el2\n"
"	bic	x0, x0, #1\n"
"	bic	x0, x0, #(1 << 2)\n"
"	bic	x0, x0, #(1 << 12)\n"
"	msr	sctlr_el2, x0\n"
"	isb\n"
"	b	4f\n"
"3:	/* EL3 */\n"
"	mrs	x0, sctlr_el3\n"
"	bic	x0, x0, #1\n"
"	bic	x0, x0, #(1 << 2)\n"
"	bic	x0, x0, #(1 << 12)\n"
"	msr	sctlr_el3, x0\n"
"	isb\n"
"	/* Disable coprocessor traps to EL3 and EL2 */\n"
"	msr	cptr_el3, xzr\n"
"	ldr	x0, =0x33ff\n"
"	msr	cptr_el2, x0\n"
"	/* Initialize GICv3 CPU interface for Non-Secure access */\n"
"	mrs	x0, S3_6_C12_C12_5\n" /* icc_sre_el3 */
"	orr	x0, x0, #0xf\n"       /* SRE, DIB, DFB, Enable */
"	msr	S3_6_C12_C12_5, x0\n"
"	isb\n"
"	mov	x0, #3\n"             /* EnableGrp1A | EnableGrp1 */
"	msr	S3_6_C12_C12_7, x0\n" /* icc_igrpen1_el3 */
"	isb\n"
"	/* Initialize SCTLR_EL2 with RES1 and MMU/Caches OFF */\n"
"	ldr	x0, =0x30c50830\n"
"	msr	sctlr_el2, x0\n"
"	/* Prepare drop to EL2 AArch64 (Non-Secure), Clear FIQ/IRQ Traps */\n"
"	ldr	x0, =0x5b1\n"
"	msr	scr_el3, x0\n"
"	/* Drop to EL2 */\n"
"	mov	x0, #0x3c9\n"       /* D, A, I, F masked, EL2h */
"	msr	spsr_el3, x0\n"
"	adr	x0, 4f\n"
"	msr	elr_el3, x0\n"
"	eret\n"
"4:\n"
"	/* Determine our own CPU release address in RAM */\n"
"	mrs	x0, mpidr_el1\n"
"	and	x0, x0, #0xff00\n" /* Affinity 1 (0x100 for CPU 1) */
"	lsr	x0, x0, #5\n"      /* 0x100 >> 5 = 8 bytes offset */
"	ldr	x1, =0x0f000000\n"
"	add	x1, x1, x0\n"      /* Unique address: 0x0f000008 for CPU 1 */
"	mov	x2, #0\n"
"	str	x2, [x1]\n"        /* ACK to CPU0: CPU is awake in AArch64 and ready for Linux */
"	dsb	sy\n"
"	sev\n"
"5:\n"
"	wfe\n"
"	ldr	x2, [x1]\n"
"	cbz	x2, 5b\n"
"	/* Linux wrote an address! Jump to it! */\n"
"	br	x2\n"
);
extern void u_boot_smp_pen(void);
extern void rtk_iso_power_on_silent(void);

static void lk_force_aarch64_secondary(void)
{
	unsigned long addr;
	unsigned long j2k_str_addr = 0;
	volatile unsigned int *spin = (volatile unsigned int *)0x00032c70;
	int patched_count = 0;
	
	printf("[LK] Analyzing LK slave_cpu_spin @ 0x00032c70...\n");
	
	/* 1. Dump full slave_cpu_spin (80 instructions: 0x32c70 - 0x32db0) */
	printf("[LK] slave_cpu_spin code dump (80 insns):\n");
	for (int j = 0; j < 80; j++) {
		printf("%08x%c", spin[j], (j % 8 == 7) ? '\n' : ' ');
	}
	
	/* 2. Find "Jump to kernel 32" string in LK memory */
	for (addr = 0x00030000; addr < 0x00250000; addr += 4) {
		if (memcmp((void *)addr, "Jump to kernel 32", 17) == 0) {
			j2k_str_addr = addr;
			printf("[LK] Found 'Jump to kernel 32' string at 0x%08lx\n", j2k_str_addr);
			break;
		}
	}
	
	/* 3. Search for reference to "Jump to kernel 32" in slave_cpu_spin */
	if (j2k_str_addr) {
		uint64_t last_adrp_target = 0;
		int last_adrp_idx = -1;
		
		for (int j = 0; j < 80; j++) {
			uint32_t insn = spin[j];
			uint64_t pc = 0x00032c70 + (j * 4);
			
			/* Decode ADRP */
			if ((insn & 0x9f000000) == 0x90000000) {
				int64_t immlo = (insn >> 29) & 0x3;
				int64_t immhi = (insn >> 5) & 0x7ffff;
				int64_t imm = (immhi << 2) | immlo;
				if (imm & (1 << 20)) imm |= ~((1ULL << 21) - 1);
				last_adrp_target = (pc & ~0xfffULL) + (imm << 12);
				last_adrp_idx = j;
			}
			/* Decode ADD (immediate) */
			else if ((insn & 0xffc00000) == 0x91000000) {
				uint32_t imm12 = (insn >> 10) & 0xfff;
				uint64_t str_ref = last_adrp_target + imm12;
				if (str_ref == j2k_str_addr && last_adrp_idx >= 0) {
					printf("[LK] Found 32-bit drop entry at 0x%08llx (insn %d)!\n", 
						(uint64_t)(0x00032c70 + last_adrp_idx * 4), last_adrp_idx);
					
					/* PATCH WITH `br x19` (0xd61f0260) 
					 * Forces secondary core to branch directly to x19 (0x00200000)
					 * in AArch64 mode, completely bypassing the 32-bit drop!
					 */
					spin[last_adrp_idx] = 0xd61f0260; /* br x19 */
					printf("[LK] Intercepted 32-bit drop with 'br x19' (0xd61f0260)!\n");
					patched_count++;
				}
			}
		}
	}
	
	/* 4. Patch line 0x32ce4 (insn 29): b.le 0x32cf4 -> b 0x32cf4 (0x14000004) */
	if (spin[29] == 0x5400008d) {
		printf("[LK] Patching 0x32ce4: b.le -> b 0x32cf4 (forces 64-bit path)\n");
		spin[29] = 0x14000004; /* b .+16 (0x32cf4) */
		patched_count++;
	}
	
	/* 5. Override "RTK_AARCH32" in sysparam if found */
	for (addr = 0x00030000; addr < 0x00250000; addr += 4) {
		if (memcmp((void *)addr, "RTK_AARCH32", 11) == 0) {
			for (int k = 0; k < 64; k++) {
				volatile unsigned char *p = (volatile unsigned char *)(addr + k);
				if (*p == '1') {
					*p = '0';
					patched_count++;
				}
			}
			flush_dcache_range(addr & ~0x3f, (addr + 64 + 0x3f) & ~0x3f);
		}
	}
	
	/* 6. Invalidate caches so all secondary cores see our patched instructions */
	flush_dcache_range(0x00032c70, 0x00032e00);
	asm volatile("ic iallu\n isb\n dsb sy\n");
	
	printf("[LK] Applied %d patches! Secondary CPUs locked to 64-bit mode.\n", patched_count);
}

void enable_caches(void)
{
	int i;
	int success_count = 0;
	volatile unsigned long *spin_table = (volatile unsigned long *)0x0f000000;
	volatile unsigned int *rtk_cpu_release = (volatile unsigned int *)0x98007f30;
	volatile unsigned int *tramp = (volatile unsigned int *)0x00200000;
	
	printf("U-Boot SMP: Core : %d (Master) | Rescuing CPUs 1-5...\n", success_count + 1);
	
	/* Nyalakan ISO Power (USB, LAN, VFD, dll) secara diam-diam */
	rtk_iso_power_on_silent();
	
	/* Force LK secondary CPU configuration into 64-bit mode in memory */
	lk_force_aarch64_secondary();
	
	/* Initialize the RAM spin-table release addresses with MAGIC to detect ACKs */
	for (i = 0; i < 8; i++) {
		spin_table[i] = 0xDEADBEEF;
	}
	flush_dcache_range((unsigned long)spin_table, (unsigned long)spin_table + 0x40);
	
	/* 
	 * DUAL-ARCHITECTURE TRAMPOLINE
	 * We do not know if LK booted the secondary CPUs in AArch32 or AArch64 mode.
	 * This trampoline executes safely in BOTH modes and routes the CPU to the correct pen.
	 */
	
	/* tramp[0] = 0xEA000000 
	 * In AArch32: B .+0 (Branch to tramp[2])
	 * In AArch64: ANDS X0, X0, X0 (Harmless NOP)
	 */
	tramp[0]  = 0xEA000000;
	
	/* tramp[1] = 0x14000019
	 * In AArch32: (Skipped by the branch above)
	 * In AArch64: B .+100 (Branch to tramp[26])
	 */
	tramp[1]  = 0x14000019;
	
	/* --- AArch32 (32-bit) SMP Pen --- */
	tramp[2]  = 0xee110f10; /* mrc p15, 0, r0, c1, c0, 0 (SCTLR) */
	tramp[3]  = 0xe3c00005; /* bic r0, r0, #5 */
	tramp[4]  = 0xe3c00a01; /* bic r0, r0, #0x1000 */
	tramp[5]  = 0xee010f10; /* mcr p15, 0, r0, c1, c0, 0 */
	tramp[6]  = 0xf57ff06f; /* isb */

	/* READ TRUE CPU ID FROM U-BOOT MAILBOX AT 0x002000F8 */
	tramp[7]  = 0xe59f1054; /* ldr r1, [pc, #84] -> loads tramp[30] (0x002000F8) */
	tramp[8]  = 0xe5910000; /* ldr r0, [r1]      -> r0 = True CPU ID */
	/* ACKNOWLEDGE MAILBOX (Write 0) */
	tramp[9]  = 0xe3a02000; /* mov r2, #0        */
	tramp[10] = 0xe5812000; /* str r2, [r1]      */

	/* Calculate spin table address: 0x0F000000 + CPU_ID * 8 */
	tramp[11] = 0xe1a00180; /* lsl r0, r0, #3          (CPU ID * 8) */
	tramp[12] = 0xe3a0140f; /* mov r1, #0x0f000000     (Base address) */
	tramp[13] = 0xe0811000; /* add r1, r1, r0          (r1 = 0x0f000000 + CPU*8) */

	/* <-- PING PEN RETURNS HERE (tramp[14]) */
	tramp[14] = 0xe3a02000; /* mov r2, #0              */
	tramp[15] = 0xe5812000; /* str r2, [r1]            (Clear spin table) */
	
	/* WFE Loop */
	tramp[16] = 0xe320f004; /* sev                     */
	tramp[17] = 0xe320f002; /* wfe                     (Wait) */
	tramp[18] = 0xe5912000; /* ldr r2, [r1]            (Read spin table) */
	tramp[19] = 0xe3520000; /* cmp r2, #0              */
	tramp[20] = 0x0afffffb; /* beq .-20                (Branch to tramp[16] if zero) */
	
	/* Jump to Kernel */
	tramp[21] = 0xee070f15; /* mcr p15, 0, r0, c7, c5, 0 (ICIALLU) */
	tramp[22] = 0xf57ff06f; /* isb */
	tramp[23] = 0xe12fff12; /* bx r2                   */
	tramp[24] = 0x00000000; /* Padding */
	tramp[25] = 0xd503201f; /* nop (AArch64 padding) */
	
	/* --- AArch64 (64-bit) Trampoline --- */
	tramp[26] = 0x58000040; /* ldr x0, tramp[28] */
	tramp[27] = 0xd61f0000; /* br x0 */
	((volatile unsigned long *)&tramp[28])[0] = (unsigned long)u_boot_smp_pen;
	tramp[30] = 0x002000F8; /* Literal for AArch32 mailbox address */
	
	/* Flush cache so secondary CPUs can see the trampoline */
	flush_dcache_range(0x00200000, 0x002000D0);
	
	/* Wake up CPUs 1 to 5 one by one */
	for (i = 1; i <= 5; i++) {
		int timeout = 20000; /* 20ms */
		/* PASS TRUE CPU ID TO AARCH32 PEN VIA MAILBOX */
		*(volatile unsigned int *)0x002000F8 = i;
		flush_dcache_range(0x002000F8, 0x00200100);
		
		/* LK expects (CPU_ID << 28) | (Address & 0xFFFFFF) 
         * MAGIC TRICK: Setting the lowest bit (0x1) tells Realtek LK's
         * slave_cpu_spin to call the ATF SMC and switch the CPU into 64-bit 
         * (AArch64) mode BEFORE jumping to our address!
         */
		*rtk_cpu_release = (i << 28) | 0x00200000;
		asm volatile("dsb sy\n sev\n");
		
		/* Tunggu CPU menulis 0 ke spin_table sebagai tanda ACK (Berlaku utk AArch32 & AArch64) */
		while (timeout > 0) {
			invalidate_dcache_range((unsigned long)&spin_table[i], (unsigned long)&spin_table[i] + 8);
			if (spin_table[i] == 0) {
				success_count++;
				break;
			}
			udelay(1);
			timeout--;
		}
	}
	
	for (i = 1; i <= 5; i++) {
		if (spin_table[i] == 0) {
			printf("CPU%d: ready in 64-bit spin-table pen (0x%08lx)\n",
			       i, 0x0f000000UL + i * 8);
		} else {
			printf("CPU%d: rescue failed (no ACK)\n", i);
		}
	}

	/* Bersihkan MAGIC value jika ada CPU yang gagal bangun (agar tidak mengacaukan Linux) */
	for (i = 0; i < 8; i++) {
		if (spin_table[i] == 0xDEADBEEF) {
			spin_table[i] = 0;
		}
	}
	flush_dcache_range((unsigned long)spin_table, (unsigned long)spin_table + 0x40);
	
	/* Total Core = CPU 0 (Master) + success_count (Secondary) */
	printf("Rescue Complete! Core : %d (1 Master + %d Secondary successfully)\n", success_count + 1, success_count);
}
