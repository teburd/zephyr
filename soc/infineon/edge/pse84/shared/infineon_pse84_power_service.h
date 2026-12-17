/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef INFINEON_PSE84_POWER_SERVICE_H_
#define INFINEON_PSE84_POWER_SERVICE_H_

/* The power service of the secure image, as a non-secure image calls it:
 * one request of TF-M's platform service. The operations are fixed. The
 * domains, how each is turned on and off, and where the CM55 may be started
 * are built into the secure image from the devicetree; a caller only names
 * them.
 */

#include <stdint.h>

/* IFX_PLATFORM_IOCTL_APP_MIN, the one request TF-M passes on */
#define IFX_POWER_SERVICE_REQUEST 0x40000000

enum ifx_power_service_op {
	/* arg: address of the domain's power policy unit, as in devicetree */
	IFX_POWER_OP_DOMAIN_ON = 1,
	IFX_POWER_OP_DOMAIN_OFF,
	/* value: the power policy unit's status */
	IFX_POWER_OP_DOMAIN_STATUS,
	/* arg: address of the vector table */
	IFX_POWER_OP_CM55_BOOT,
	IFX_POWER_OP_CM55_HOLD,
	IFX_POWER_OP_CM55_RESET_HOLD,
	/* value: the sleep bits of the core's status */
	IFX_POWER_OP_CM55_SLEEP_STATE,
};

enum ifx_power_service_result {
	IFX_POWER_OK = 0,
	/* Not a domain, vector table or operation the secure image knows. */
	IFX_POWER_REFUSED,
	/* The secure image needs the domain: it stays as it is. */
	IFX_POWER_HELD,
	/* Off is requested and the domain is not off yet. */
	IFX_POWER_STILL_ON,
	IFX_POWER_FAILED,
};

struct ifx_power_service_request {
	uint32_t op;
	uint32_t arg;
};

struct ifx_power_service_reply {
	uint32_t result;
	uint32_t value;
};

/* For a non-secure image. Returns an ifx_power_service_result, or
 * IFX_POWER_FAILED when the service cannot be reached.
 */
uint32_t ifx_power_service_call(uint32_t op, uint32_t arg, uint32_t *value);

#endif /* INFINEON_PSE84_POWER_SERVICE_H_ */
