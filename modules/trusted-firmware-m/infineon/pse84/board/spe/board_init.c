/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Board set-up of the secure image, in place of the code a ModusToolbox
 * design generates. The secure image sets up what the non-secure image
 * cannot reach: the clock tree, which cycfg_clocks.c takes from the
 * devicetree, and the peripheral groups. Pins, peripheral dividers and
 * peripherals are the non-secure image's own, through its Zephyr drivers.
 */

#include "cy_pdl.h"
#include "cycfg_clocks.h"

#include "ifx_zephyr_dt.h"

/* Every peripheral group is taken out of reset and enabled, as the secure
 * Zephyr image does. Which peripheral a core may use is a matter of the
 * protection settings, not of these.
 */
static void peripheral_groups_init(void)
{
	static const uint32_t groups[] = {PERI_0_GROUP_1, PERI_0_GROUP_2, PERI_1_GROUP_1,
					  PERI_1_GROUP_2};

	for (uint32_t i = 0U; i < ARRAY_SIZE(groups); i++) {
		(void)Cy_SysClk_PeriGroupSetSlaveCtl(groups[i], CY_SYSCLK_PERI_GROUP_SL_CTL2, 0U);
		(void)Cy_SysClk_PeriGroupSetSlaveCtl(groups[i], CY_SYSCLK_PERI_GROUP_SL_CTL,
						     0xFFFFFFFFU);
	}

	(void)Cy_SysClk_PeriGroupSetSlaveCtl(PERI_0_GROUP_3, CY_SYSCLK_PERI_GROUP_SL_CTL,
					     0xFFFFFFFFU);
	(void)Cy_SysClk_PeriGroupSetSlaveCtl(PERI_1_GROUP_0, CY_SYSCLK_PERI_GROUP_SL_CTL,
					     0xFFFFFFFFU);
}

/* The board support package calls this where it would run the generated
 * set-up of a ModusToolbox design.
 */
void init_cycfg_all(void)
{
	init_cycfg_clocks();
	peripheral_groups_init();
}
