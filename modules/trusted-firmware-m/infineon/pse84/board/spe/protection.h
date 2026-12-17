/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef IFX_ZEPHYR_PROTECTION_H_
#define IFX_ZEPHYR_PROTECTION_H_

#include <stdbool.h>
#include <stdint.h>

/* Applies the memory entries of the protection node again on the
 * controllers that are in the given power domain, named by the address of
 * its power policy unit as in devicetree. False when a controller did not
 * take them.
 */
bool ifx_zephyr_protection_domain_on(uint32_t domain);

#endif /* IFX_ZEPHYR_PROTECTION_H_ */
