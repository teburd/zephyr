/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_INCLUDE_DT_BINDINGS_MISC_INFINEON_PSE84_POWER_H_
#define ZEPHYR_INCLUDE_DT_BINDINGS_MISC_INFINEON_PSE84_POWER_H_

/* Arm PPU power modes, as written to the policy register */
#define IFX_PPU_MODE_OFF       0
#define IFX_PPU_MODE_MEM_RET   2
#define IFX_PPU_MODE_LOGIC_RET 4
#define IFX_PPU_MODE_FULL_RET  5
#define IFX_PPU_MODE_ON        8

/* Power domain ids in the dependency matrix */
#define IFX_PDCM_MAIN     0
#define IFX_PDCM_PD1      1
#define IFX_PDCM_SRAM0    2
#define IFX_PDCM_SRAM1    3
#define IFX_PDCM_SYSCPU   4
#define IFX_PDCM_APPCPUSS 5
#define IFX_PDCM_APPCPU   6
#define IFX_PDCM_SOCMEM   7
#define IFX_PDCM_U55      8

#endif
