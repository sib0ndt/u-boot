/* SPDX-License-Identifier: GPL-2.0+ */
#ifndef __RTD1619_H
#define __RTD1619_H

#define CFG_SYS_SDRAM_BASE		0x0002e000
#define CFG_SYS_INIT_SP_ADDR		0x07f00000
#define CFG_SYS_BOOTM_LEN		0x04000000

#define CFG_EXTRA_ENV_SETTINGS \
	"script_list=boot.scr aml_autoscript boot.ini uEnv.txt\0" \
	"part=1\0" \
	"L1=if test -e ${devtype} ${devnum}:${part} ${script}; then echo Loading ${script} from ${devtype} ${devnum}:${part}...; fatload ${devtype} ${devnum}:${part} ${loadaddr} ${script}; run L2; fi\0" \
	"L2=if test \"${script}\" = \"uEnv.txt\" -o \"${script}\" = \"boot.ini\"; then env import -t ${loadaddr} ${filesize}; if test -n \"${uenvcmd}\"; then echo Running uenvcmd from ${script}...; run uenvcmd; else run L3; fi; else source ${loadaddr}; fi\0" \
	"L3=setenv bootargs ${APPEND}; fatload ${devtype} ${devnum}:${part} 0x07f00000 ${FDT}; fatload ${devtype} ${devnum}:${part} 0x08000000 ${LINUX}; fatload ${devtype} ${devnum}:${part} 0x04000000 ${INITRD}; booti 0x08000000 0x04000000:${filesize} 0x07f00000\0" \
	"L4=for script in ${script_list}; do run L1; done\0" \
	"L_sd_fallback=if fatload mmc 2:1 0x08000000 Image; then echo [Fallback] Direct SD boot...; if fatload mmc 2:1 0x07f00000 dtb/realtek/rtd1619-x1-prime-c.dtb; then true; else fatload mmc 2:1 0x07f00000 rtd1619-x1-prime-c.dtb; fi; fatload mmc 2:1 0x04000000 uInitrd; setenv bootargs 'console=ttyS0,115200 earlycon=uart8250,mmio32,0x98007800 net.ifnames=0 loglevel=7 rw root=/dev/mmcblk2p2 rootwait'; booti 0x08000000 0x04000000:${filesize} 0x07f00000; fi\0" \
	"boot_sd=if mmc dev 2; then echo [Boot] Checking MicroSD (mmc 2)...; setenv devtype mmc; setenv devnum 2; setenv part 1; run L4; run L_sd_fallback; fi\0" \
	"L_usb_fallback=if fatload usb ${devnum}:${part} 0x08000000 Image; then echo [Fallback] Direct USB boot...; if fatload usb ${devnum}:${part} 0x07f00000 dtb/realtek/rtd1619-x1-prime-c.dtb; then true; else fatload usb ${devnum}:${part} 0x07f00000 rtd1619-x1-prime-c.dtb; fi; fatload usb ${devnum}:${part} 0x04000000 uInitrd; setenv bootargs 'console=ttyS0,115200 earlycon=uart8250,mmio32,0x98007800 net.ifnames=0 loglevel=7 rw root=/dev/sda2 rootwait'; booti 0x08000000 0x04000000:${filesize} 0x07f00000; fi\0" \
	"boot_usb=usb start; echo [Boot] Checking USB...; if usb storage; then setenv devtype usb; setenv part 1; for devnum in 0 1; do run L4; run L_usb_fallback; done; fi\0" \
	"boot_emmc_direct=echo [Fallback] Direct eMMC boot (mmc 0:18)...; if fatload mmc 0:18 0x07f00000 dtb/realtek/rtd1619-x1-prime-c.dtb; then true; else fatload mmc 0:18 0x07f00000 rtd1619-x1-prime-c.dtb; fi; fatload mmc 0:18 0x08000000 Image; fatload mmc 0:18 0x04000000 uInitrd; setenv bootargs 'console=ttyS0,115200 earlycon=uart8250,mmio32,0x98007800 net.ifnames=0 loglevel=4 rw root=/dev/mmcblk0p25 rootwait'; booti 0x08000000 0x04000000:${filesize} 0x07f00000\0" \
	"boot_emmc_load=setenv devtype mmc; setenv devnum 0; setenv part 18; run L4; run boot_emmc_direct\0" \
	"boot_emmc=echo '[Boot] Checking eMMC (mmc 0:18, SDR boot)...'; if part start mmc 0 0x18 emmc_p24; then run boot_emmc_load; elif mmc dev 0 0 3 && part start mmc 0 0x18 emmc_p24; then run boot_emmc_load; else echo [Boot] eMMC unavailable after HS52 retry, skipping eMMC; fi\0" \
	"preboot=\0" \
	"usb_pgood_delay=0\0"

#define CONFIG_BOOTCOMMAND "run boot_sd; run boot_usb; run boot_emmc"

#endif
