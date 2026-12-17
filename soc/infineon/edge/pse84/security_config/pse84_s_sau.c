/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "pse84_s_sau.h"

#include <zephyr/devicetree.h>
#include <zephyr/toolchain.h>
#include <zephyr/sys/util.h>

#define PROTECTION DT_COMPAT_GET_ANY_STATUS_OKAY(infineon_pse84_protection)

#if DT_HAS_COMPAT_STATUS_OKAY(infineon_pse84_protection) &&                                        \
	DT_NODE_HAS_PROP(PROTECTION, infineon_sau_regions)

/* The non-secure address ranges are those the protection node lists. */
BUILD_ASSERT(CY_SAU_REGION_CNT == 3 && DT_PROP_LEN(PROTECTION, infineon_sau_regions) == 6,
	     "infineon,sau-regions: three <base size> pairs");

#define SAU_DT_BASE(n) DT_PROP_BY_IDX(PROTECTION, infineon_sau_regions, UTIL_X2(n))
#define SAU_DT_SIZE(n) DT_PROP_BY_IDX(PROTECTION, infineon_sau_regions, UTIL_INC(UTIL_X2(n)))

#define SAU_DT_CHECK(n, _)                                                                         \
	BUILD_ASSERT(SAU_DT_SIZE(n) != 0 && (SAU_DT_BASE(n) % 32) == 0 &&                          \
			     (SAU_DT_SIZE(n) % 32) == 0,                                           \
		     "infineon,sau-regions: a range is empty or not in units of 32 bytes")
LISTIFY(3, SAU_DT_CHECK, (;));

#define SAU_DT_RANGE(n, _)                                                                         \
	{                                                                                          \
		.reg_num = n,                                                                      \
		.base_addr = SAU_DT_BASE(n),                                                       \
		.size = SAU_DT_SIZE(n),                                                            \
		.end_addr = SAU_DT_BASE(n) + (SAU_DT_SIZE(n) - 1U),                                \
		.nsc = false,                                                                      \
	}

const cy_sau_config_t sau_config[CY_SAU_REGION_CNT] = {
	LISTIFY(3, SAU_DT_RANGE, (,)),
};

#else

const cy_sau_config_t sau_config[CY_SAU_REGION_CNT] = {
	{
		.reg_num = 0U,
		.base_addr = 0x00000000U,
		.size = 0x10000000U,
		.end_addr = 0x0FFFFFFFU,
		.nsc = false,
	},
	{
		.reg_num = 1U,
		.base_addr = 0x20000000U,
		.size = 0x10000000U,
		.end_addr = 0x2FFFFFFFU,
		.nsc = false,
	},
	{
		.reg_num = 2U,
		.base_addr = 0x40000000U,
		.size = 0xc0000000U,
		.end_addr = 0xFFFFFFFFU,
		.nsc = false,
	},
};

#endif

void cy_sau_init(void)
{
	SAU->CTRL |= SAU_CTRL_ENABLE_Msk;
	for (uint8_t i = 0U; i < CY_SAU_REGION_CNT; i++) {
		SAU->RNR = sau_config[i].reg_num;
		SAU->RBAR = (sau_config[i].base_addr & SAU_RBAR_BADDR_Msk);
		SAU->RLAR = ((sau_config[i].end_addr & SAU_RLAR_LADDR_Msk) |
			     (sau_config[i].nsc ? SAU_RLAR_NSC_Msk : 0U) | SAU_RLAR_ENABLE_Msk);
	}
}
