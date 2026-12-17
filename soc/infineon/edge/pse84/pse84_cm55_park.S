/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * What a Cortex-M55 fresh out of reset has to do to stop asking for power.
 * The CM33 copies this to memory the CM55 can execute and boots a core
 * that did not park by itself into it. Position independent, no stack.
 */

	.syntax unified
	.thumb
	.section .rodata.ifx_cm55_park_stub, "a"
	.balign 4
	.global ifx_cm55_park_stub
	.global ifx_cm55_park_stub_end

ifx_cm55_park_stub:
	cpsid	i

	/* External wake-up controller: enabled, no automatic power-up */
	ldr	r0, =0xE0047000
	movs	r1, #1
	str	r1, [r0]
	ldr	r1, [r0, #4]
	bic	r1, r1, #2
	str	r1, [r0, #4]

	/* Cache memories not needed */
	ldr	r0, =0xE001E000
	ldr	r1, [r0]
	bic	r1, r1, #0x3000
	str	r1, [r0]

	/* Floating point unit may lose its state */
	ldr	r0, =0xE000E00C
	ldr	r1, [r0]
	orr	r1, r1, #0x00F00000
	str	r1, [r0]

	/* Core, floating point and debug logic may be powered off */
	ldr	r0, =0xE001E300
	movw	r1, #0x333
	str	r1, [r0]

	/* Deep sleep */
	ldr	r0, =0xE000ED10
	ldr	r1, [r0]
	orr	r1, r1, #4
	str	r1, [r0]
	dsb
	isb
1:
	wfi
	b	1b

	.balign 4
	.ltorg
ifx_cm55_park_stub_end:
