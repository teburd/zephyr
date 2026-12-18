/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* A peripheral region that is opened to the non-secure world answers only
 * non-secure transfers. The secure CM33 makes one by using the region's
 * non-secure address, which is its secure address with bit 28 clear.
 *
 * This is for the clock blocks that images share: the peripheral clock
 * dividers of a PERI block, which are one region, and the peripheral
 * enables of a peripheral group. The protection driver records which of
 * them are open at the moment, and code of the secure image that accesses
 * them asks here for the address to use.
 */

#ifndef SOC_INFINEON_PSE84_ALIAS_H_
#define SOC_INFINEON_PSE84_ALIAS_H_

#include <stdbool.h>
#include <stdint.h>

#define IFX_PSE84_SECURE_ALIAS 0x10000000UL

/* Groups whose region is the whole group, by PERI block. The region of the
 * other groups is the two enable registers only.
 */
#define IFX_PSE84_WHOLE_GROUPS(inst) (((inst) == 0U) ? 0x2eU : 0x0aU)

#if defined(CONFIG_INFINEON_PSE84_PROTECTION) && !defined(_ASMLANGUAGE)

/* Bit i: the clock dividers of PERI block i are non-secure. */
extern uint8_t ifx_pse84_pclk_ns;
/* Bit g of element i: the enables of group g of PERI block i are non-secure. */
extern uint8_t ifx_pse84_group_ns[2];

static inline uintptr_t ifx_pse84_pclk_addr(uint32_t inst, uintptr_t addr)
{
	return ((ifx_pse84_pclk_ns >> inst) & 1U) ? (addr & ~IFX_PSE84_SECURE_ALIAS) : addr;
}

/* enable: addr is one of the group's two enable registers, or in its
 * structure when only they are accessed through it.
 */
static inline uintptr_t ifx_pse84_group_addr(uint32_t inst, uint32_t group, uintptr_t addr,
					     bool enable)
{
	bool open = ((ifx_pse84_group_ns[inst & 1U] >> group) & 1U) != 0U;
	bool whole = ((IFX_PSE84_WHOLE_GROUPS(inst) >> group) & 1U) != 0U;

	return (open && (enable || whole)) ? (addr & ~IFX_PSE84_SECURE_ALIAS) : addr;
}

#else

static inline uintptr_t ifx_pse84_pclk_addr(uint32_t inst, uintptr_t addr)
{
	(void)inst;
	return addr;
}

static inline uintptr_t ifx_pse84_group_addr(uint32_t inst, uint32_t group, uintptr_t addr,
					     bool enable)
{
	(void)inst;
	(void)group;
	(void)enable;
	return addr;
}

#endif

#endif /* SOC_INFINEON_PSE84_ALIAS_H_ */
