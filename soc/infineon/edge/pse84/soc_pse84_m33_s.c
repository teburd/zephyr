/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @brief Infineon PSOC EDGE84 soc.
 */

#include <zephyr/device.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "soc.h"
#include <cy_sysint.h>
#include <system_edge.h>
#include <cy_pdl.h>

#include <pse84_boot.h>
#include <pse84_s_mpc.h>

LOG_MODULE_REGISTER(soc, CONFIG_SOC_LOG_LEVEL);

static void systeminit_enable_clocks(void)
{
	/* Void all return types to suppress compiler warnings about unused return values */

	/* For enabling SYS_MMIO_3, we need CLK_HF11 to be enabled first */
	(void)Cy_SysClk_ClkHfSetSource(11U, CY_SYSCLK_CLKHF_IN_CLKPATH0);
	(void)Cy_SysClk_ClkHfSetDivider(11U, CY_SYSCLK_CLKHF_NO_DIVIDE);
	(void)Cy_SysClk_ClkHfEnable(11U);

}

static void systeminit_enable_peri(void)
{
	/* Void all return types to suppress compiler warnings about unused return values */

	/* Release reset for all groups IP except group 0 */
	(void)Cy_SysClk_PeriGroupSetSlaveCtl((uint32_t)PERI_0_GROUP_1, CY_SYSCLK_PERI_GROUP_SL_CTL2,
					     0x0U);
	(void)Cy_SysClk_PeriGroupSetSlaveCtl((uint32_t)PERI_0_GROUP_2, CY_SYSCLK_PERI_GROUP_SL_CTL2,
					     0x0U);

	/* release reset of nnlite */
	(void)Cy_SysClk_PeriGroupSetSlaveCtl((uint32_t)PERI_0_GROUP_4, CY_SYSCLK_PERI_GROUP_SL_CTL2,
					     0x0U);

	(void)Cy_SysClk_PeriGroupSetSlaveCtl((uint32_t)PERI_0_GROUP_1, CY_SYSCLK_PERI_GROUP_SL_CTL,
					     0xFFFFFFFFU);
	(void)Cy_SysClk_PeriGroupSetSlaveCtl((uint32_t)PERI_0_GROUP_2, CY_SYSCLK_PERI_GROUP_SL_CTL,
					     0xFFFFFFFFU);

	/* enable nnlite */
	(void)Cy_SysClk_PeriGroupSetSlaveCtl((uint32_t)PERI_0_GROUP_4, CY_SYSCLK_PERI_GROUP_SL_CTL,
					     0x1U);

	(void)Cy_SysClk_PeriGroupSetSlaveCtl((uint32_t)PERI_0_GROUP_3, CY_SYSCLK_PERI_GROUP_SL_CTL,
					     0xFFFFFFFFU);

	/* Perform setup for CM33_NS and CM55 */
	(void)Cy_SysClk_PeriGroupSetSlaveCtl((uint32_t)PERI_1_GROUP_2, CY_SYSCLK_PERI_GROUP_SL_CTL,
					     0x3U);

	/* Release reset for all groups IP except group 0 */
	(void)Cy_SysClk_PeriGroupSetSlaveCtl((uint32_t)PERI_1_GROUP_1, CY_SYSCLK_PERI_GROUP_SL_CTL2,
					     0x0U);
	(void)Cy_SysClk_PeriGroupSetSlaveCtl((uint32_t)PERI_1_GROUP_2, CY_SYSCLK_PERI_GROUP_SL_CTL2,
					     0x0U);
	(void)Cy_SysClk_PeriGroupSetSlaveCtl((uint32_t)PERI_1_GROUP_0, CY_SYSCLK_PERI_GROUP_SL_CTL,
					     0xFFFFFFFFU);
	(void)Cy_SysClk_PeriGroupSetSlaveCtl((uint32_t)PERI_1_GROUP_1, CY_SYSCLK_PERI_GROUP_SL_CTL,
					     0xFFFFFFFFU);
	(void)Cy_SysClk_PeriGroupSetSlaveCtl((uint32_t)PERI_1_GROUP_2, CY_SYSCLK_PERI_GROUP_SL_CTL,
					     0xFFFFFFFFU);
}

void soc_early_init_hook(void)
{
	/* The image is entered with bus faults, hard faults and NMI routed to
	 * the non-secure world. This image handles them: with nothing in the
	 * non-secure world to take them, any fault would lock the core up.
	 */
	SCB->AIRCR = (SCB->AIRCR & ~(SCB_AIRCR_VECTKEY_Msk | SCB_AIRCR_BFHFNMINS_Msk)) |
		     (0x05FAUL << SCB_AIRCR_VECTKEY_Pos);

	systeminit_enable_clocks();
	systeminit_enable_peri();

#ifdef CONFIG_FLASH_INFINEON_SMIF_HW_INIT
	/* Initialize power domain and peripheral group slave for SMIF init */
	Cy_System_EnablePD1();
	Cy_SysClk_PeriGroupSlaveInit(CY_MMIO_SMIF0_PERI_NR, CY_MMIO_SMIF0_GROUP_NR,
				     CY_MMIO_SMIF0_SLAVE_NR, CY_MMIO_SMIF0_CLK_HF_NR);
#endif

	/* Initializes the system */
	SystemInit();

	/* The SAU decides whether this image's accesses to the non-secure
	 * aliases are non-secure transfers. Drivers and the memory protection
	 * set-up depend on that from the moment they initialise, so it is set
	 * before any of them.
	 *
	 * Skipped when running the MCUBoot as it would interfere with the RRAM
	 * configuration.
	 */
#if !defined(CONFIG_MCUBOOT)
	cy_sau_init();
#endif
}

void soc_late_init_hook(void)
{
/* Skip the RRAM set-up when running the MCUBoot as it would interfere with
 * the RRAM configuration, and when the protection of the devicetree is
 * applied, which has the RRAM entries in place of the fixed ones.
 */
#if !defined(CONFIG_MCUBOOT) && !defined(CONFIG_INFINEON_PSE84_PROTECTION)
	int err;

	err = mpc_rram_init();
	if (err != 0) {
		LOG_ERR("RRAM MPC configuration failed (%d)", err);
	}
#endif

#if defined(CONFIG_SOC_PSE84_M55_ENABLE)
	ifx_pse84_cm55_startup();
#endif
}
