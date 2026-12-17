/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef SOC_INFINEON_PSE84_PERI_H_
#define SOC_INFINEON_PSE84_PERI_H_

#include <zephyr/sys/sys_io.h>

#include "infineon_pse84_alias.h"

/* Peripheral group registers of a PSOC Edge E84 peripheral interconnect:
 * one clock enable bit and one reset bit per slave of a group.
 */
#define IFX_PERI_GROUP(peri, group) ((peri) + 0x4000U + ((group) * 0x40U))
#define IFX_PERI_GROUP_SL_CTL       0x10U /* clock enables */
#define IFX_PERI_GROUP_SL_CTL2      0x14U /* resets */

/* The PERI block a base address is of: 0 is the system's, 1 the application
 * subsystem's.
 */
#define IFX_PERI_INSTANCE(peri) ((((peri) & 0x0f000000U) == 0x04000000U) ? 1U : 0U)

/** Takes a slave of a peripheral group out of reset and enables its clock. */
static inline void ifx_peri_slave_enable(uintptr_t peri, uint32_t group, uint32_t slave)
{
	/* A group that is opened to the other image is at another address. */
	uintptr_t regs = ifx_pse84_group_addr(IFX_PERI_INSTANCE(peri), group,
					      IFX_PERI_GROUP(peri, group), true);

	sys_clear_bit(regs + IFX_PERI_GROUP_SL_CTL2, slave);
	sys_set_bit(regs + IFX_PERI_GROUP_SL_CTL, slave);
}

#endif /* SOC_INFINEON_PSE84_PERI_H_ */
