/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_INCLUDE_DT_BINDINGS_MISC_INFINEON_PSE84_PROTECTION_H_
#define ZEPHYR_INCLUDE_DT_BINDINGS_MISC_INFINEON_PSE84_PROTECTION_H_

/* Roles. infineon,role-contexts maps each one to a protection context. */
#define IFX_ROLE_CM33_S    0 /* secure manager: Zephyr secure image or TF-M */
#define IFX_ROLE_CM33_AROT 1 /* TF-M application root of trust */
#define IFX_ROLE_CM33_NS   2
#define IFX_ROLE_CM55      3
#define IFX_ROLE_DEBUG     4
#define IFX_ROLE_FIXED_PC5 5 /* NNLite, Ethernet */
#define IFX_ROLE_COUNT     6

/* Memory access of one role. NS: the role reaches the memory with
 * non-secure transfers (through its non-secure alias).
 */
#define IFX_ACC_NS 0x1
#define IFX_ACC_R  0x2
#define IFX_ACC_W  0x4
#define IFX_ACC_RW (IFX_ACC_R | IFX_ACC_W)

#endif /* ZEPHYR_INCLUDE_DT_BINDINGS_MISC_INFINEON_PSE84_PROTECTION_H_ */
