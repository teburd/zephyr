/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Where TF-M, the non-secure CM33 image and the CM55 image are, for TF-M's
 * build, in the names its memory layout header expects from a ModusToolbox
 * design. The values are the partitions and memory nodes of the Zephyr
 * devicetree.
 *
 * This is included in C, in assembly and in linker scripts, so it uses the
 * generated devicetree header as it is, which is definitions only, and not
 * the devicetree API, which brings Zephyr's utility headers with it.
 */

#ifndef CYMEM_ZEPHYR_H
#define CYMEM_ZEPHYR_H

#include <zephyr/devicetree_generated.h>

#include "cymem_memory_types.h"

#define ZDT_CAT_(a, b)  a##b
#define ZDT_CAT(a, b)   ZDT_CAT_(a, b)
#define ZDT_ADDR(label) ZDT_CAT(DT_N_NODELABEL_##label, _REG_IDX_0_VAL_ADDRESS)
#define ZDT_SIZE(label) ZDT_CAT(DT_N_NODELABEL_##label, _REG_IDX_0_VAL_SIZE)

/* The secure alias of an address */
#define ZDT_SECURE(addr) ((addr) | 0x10000000)

/* The external flash window is 64 MB; the other memories are within 16 MB. */
#define ZDT_IS_XIP(addr)                                                                           \
	((((addr) & 0xEC000000) == 0x08000000) || (((addr) & 0xE0000000) == 0x60000000))
#define ZDT_OFFSET(addr) (ZDT_IS_XIP(addr) ? ((addr) & 0x03FFFFFF) : ((addr) & 0x00FFFFFF))

#define ZDT_LOCATION(addr)                                                                         \
	(ZDT_IS_XIP(addr)                    ? IFX_MEMORY_TYPE_SMIF0MEM1                           \
	 : (((addr) & 0xEF000000) == 0x22000000) ? IFX_MEMORY_TYPE_RRAM                            \
	 : (((addr) & 0xEF000000) == 0x26000000) ? IFX_MEMORY_TYPE_SOCMEM_RAM                      \
						 : IFX_MEMORY_TYPE_SRAM)

#define CYMEM_CM33_0_S_TFM_ITS_S_START ZDT_SECURE(ZDT_ADDR(tfm_its))
#define CYMEM_CM33_0_S_TFM_ITS_OFFSET ZDT_OFFSET(ZDT_ADDR(tfm_its))
#define CYMEM_CM33_0_S_TFM_ITS_SIZE ZDT_SIZE(tfm_its)
#define CYMEM_CM33_0_S_TFM_ITS_LOCATION ZDT_LOCATION(ZDT_ADDR(tfm_its))

#define CYMEM_CM33_0_S_TFM_PS_S_START ZDT_SECURE(ZDT_ADDR(tfm_ps))
#define CYMEM_CM33_0_S_TFM_PS_OFFSET ZDT_OFFSET(ZDT_ADDR(tfm_ps))
#define CYMEM_CM33_0_S_TFM_PS_SIZE ZDT_SIZE(tfm_ps)
#define CYMEM_CM33_0_S_TFM_PS_LOCATION ZDT_LOCATION(ZDT_ADDR(tfm_ps))

#define CYMEM_CM33_0_S_TFM_NV_COUNTERS_S_START ZDT_SECURE(ZDT_ADDR(tfm_nv_counters))
#define CYMEM_CM33_0_S_TFM_NV_COUNTERS_OFFSET ZDT_OFFSET(ZDT_ADDR(tfm_nv_counters))
#define CYMEM_CM33_0_S_TFM_NV_COUNTERS_SIZE ZDT_SIZE(tfm_nv_counters)
#define CYMEM_CM33_0_S_TFM_NV_COUNTERS_LOCATION ZDT_LOCATION(ZDT_ADDR(tfm_nv_counters))

#define CYMEM_CM33_0_S_m33s_nvm_C_S_START ZDT_ADDR(m33s_xip)
#define CYMEM_CM33_0_S_m33s_nvm_OFFSET ZDT_OFFSET(ZDT_ADDR(m33s_xip))
#define CYMEM_CM33_0_S_m33s_nvm_SIZE ZDT_SIZE(m33s_xip)
#define CYMEM_CM33_0_S_m33s_nvm_LOCATION ZDT_LOCATION(ZDT_ADDR(m33s_xip))

#define CYMEM_CM33_0_S_m33s_data_S_START ZDT_ADDR(m33s_data)
#define CYMEM_CM33_0_S_m33s_data_OFFSET ZDT_OFFSET(ZDT_ADDR(m33s_data))
#define CYMEM_CM33_0_S_m33s_data_SIZE ZDT_SIZE(m33s_data)
#define CYMEM_CM33_0_S_m33s_data_LOCATION ZDT_LOCATION(ZDT_ADDR(m33s_data))

#define CYMEM_CM33_0_S_m33s_shared_S_START ZDT_ADDR(m33s_shared)
#define CYMEM_CM33_0_S_m33s_shared_OFFSET ZDT_OFFSET(ZDT_ADDR(m33s_shared))
#define CYMEM_CM33_0_S_m33s_shared_SIZE ZDT_SIZE(m33s_shared)
#define CYMEM_CM33_0_S_m33s_shared_LOCATION ZDT_LOCATION(ZDT_ADDR(m33s_shared))

#define CYMEM_CM33_0_m33_nvm_C_START ZDT_ADDR(m33_xip)
#define CYMEM_CM33_0_m33_nvm_OFFSET ZDT_OFFSET(ZDT_ADDR(m33_xip))
#define CYMEM_CM33_0_m33_nvm_SIZE ZDT_SIZE(m33_xip)
#define CYMEM_CM33_0_m33_nvm_LOCATION ZDT_LOCATION(ZDT_ADDR(m33_xip))

#define CYMEM_CM33_0_m33_data_START ZDT_ADDR(m33_data)
#define CYMEM_CM33_0_m33_data_OFFSET ZDT_OFFSET(ZDT_ADDR(m33_data))
#define CYMEM_CM33_0_m33_data_SIZE ZDT_SIZE(m33_data)
#define CYMEM_CM33_0_m33_data_LOCATION ZDT_LOCATION(ZDT_ADDR(m33_data))

#define CYMEM_CM33_0_m33_allocatable_shared_START ZDT_ADDR(m33_allocatable_shared)
#define CYMEM_CM33_0_m33_allocatable_shared_OFFSET ZDT_OFFSET(ZDT_ADDR(m33_allocatable_shared))
#define CYMEM_CM33_0_m33_allocatable_shared_SIZE ZDT_SIZE(m33_allocatable_shared)
#define CYMEM_CM33_0_m33_allocatable_shared_LOCATION ZDT_LOCATION(ZDT_ADDR(m33_allocatable_shared))

#define CYMEM_CM55_0_m55_nvm_START ZDT_ADDR(m55_xip)
#define CYMEM_CM55_0_m55_nvm_OFFSET ZDT_OFFSET(ZDT_ADDR(m55_xip))
#define CYMEM_CM55_0_m55_nvm_SIZE ZDT_SIZE(m55_xip)
#define CYMEM_CM55_0_m55_nvm_LOCATION ZDT_LOCATION(ZDT_ADDR(m55_xip))

#define CYMEM_CM55_0_m55_data_START ZDT_ADDR(m55_data)
#define CYMEM_CM55_0_m55_data_OFFSET ZDT_OFFSET(ZDT_ADDR(m55_data))
#define CYMEM_CM55_0_m55_data_SIZE ZDT_SIZE(m55_data)
#define CYMEM_CM55_0_m55_data_LOCATION ZDT_LOCATION(ZDT_ADDR(m55_data))

#define CYMEM_CM55_0_m55_allocatable_shared_START ZDT_ADDR(m55_allocatable_shared)
#define CYMEM_CM55_0_m55_allocatable_shared_OFFSET ZDT_OFFSET(ZDT_ADDR(m55_allocatable_shared))
#define CYMEM_CM55_0_m55_allocatable_shared_SIZE ZDT_SIZE(m55_allocatable_shared)
#define CYMEM_CM55_0_m55_allocatable_shared_LOCATION ZDT_LOCATION(ZDT_ADDR(m55_allocatable_shared))

/* Only read when the CM55's data is in its tightly coupled memory */
#define CYMEM_CM55_0_m55_data_INTERNAL_START  0x20000000
#define CYMEM_CM55_0_m55_data_INTERNAL_OFFSET 0

#endif /* CYMEM_ZEPHYR_H */
