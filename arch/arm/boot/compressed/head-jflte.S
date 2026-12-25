/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Samsung Galaxy S4 (APQ8064) specific start.  This is merged into head.S by
 * the linker and runs at the physical address with the MMU and caches off.
 */

#include <linux/linkage.h>

#define WDT0_BASE	0x0208a000	/* CPU0's KPSS timer block */
#define WDT_RST		0x38
#define WDT_EN		0x40
#define WDT_BARK_TIME	0x4c
#define WDT_BITE_TIME	0x5c
#define WDT_TICKS	(30 * 32768)	/* 30 s of the sleep clock */

#define RESTART_REASON	0x2a03f65c	/* read by the boot loader */
#define REASON_RECOVERY	0x77665502

#define RAMOOPS_DATA	0x8fd0000c	/* text of the RAM console */

		.arch	armv7-a
		.section	".start", "ax"

__jflte_start:

		@ Preserve r7, r8 and r9, i.e. the kernel entry values

		@ Same sequence as qcom_wdt_start()
		movw	r0, #:lower16:WDT0_BASE
		movt	r0, #:upper16:WDT0_BASE
		mov	r1, #0
		str	r1, [r0, #WDT_EN]
		mov	r1, #1
		str	r1, [r0, #WDT_RST]
		mov	r2, #WDT_TICKS
		str	r2, [r0, #WDT_BARK_TIME]
		str	r2, [r0, #WDT_BITE_TIME]
		str	r1, [r0, #WDT_EN]
		dsb

		@ Until the reboot-mode driver takes over: a reset goes to
		@ recovery, where adb works
		movw	r0, #:lower16:RESTART_REASON
		movt	r0, #:upper16:RESTART_REASON
		movw	r1, #:lower16:REASON_RECOVERY
		movt	r1, #:upper16:REASON_RECOVERY
		str	r1, [r0]

		@ Leave a mark at the start of the previous boot's log: after a
		@ hang before ramoops, recovery shows how far this boot came
		movw	r12, #:lower16:RAMOOPS_DATA
		movt	r12, #:upper16:RAMOOPS_DATA
		adr	r0, 1f
		ldmia	r0, {r0 - r3}
		stmia	r12, {r0 - r3}
		dsb
		b	2f

		.align	2
1:		.ascii	"JF:zImage start\n"
2:
