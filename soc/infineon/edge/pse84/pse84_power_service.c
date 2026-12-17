/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>

#include <tfm_platform_api.h>

#include <infineon_pse84_power_service.h>

uint32_t ifx_power_service_call(uint32_t op, uint32_t arg, uint32_t *value)
{
	struct ifx_power_service_request request = {.op = op, .arg = arg};
	struct ifx_power_service_reply reply = {.result = IFX_POWER_FAILED};
	psa_invec in = {.base = &request, .len = sizeof(request)};
	psa_outvec out = {.base = &reply, .len = sizeof(reply)};

	if (tfm_platform_ioctl(IFX_POWER_SERVICE_REQUEST, &in, &out) != TFM_PLATFORM_ERR_SUCCESS) {
		return IFX_POWER_FAILED;
	}

	if (value != NULL) {
		*value = reply.value;
	}

	return reply.result;
}
