/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * TF-M applies its protection tables once, at boot. A memory protection
 * controller in a power domain is at its reset state again when the domain
 * comes back on, so the rows of the memory table that are for it are applied
 * again then. The tables are in cycfg/cycfg_system.c; which controller is in
 * which power domain is in the devicetree of the Zephyr non-secure image.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "cmsis.h"
#include "cy_device.h"
#include "cy_mpc.h"
#include "cycfg_system.h"

#include "ifx_zephyr_dt.h"
#include "protection.h"

struct mpc_domain {
	uintptr_t mpc;
	/* The power policy unit of the controller's power domain */
	uint32_t domain;
};

#define MPC_DOMAIN(c)                                                                              \
	COND_CODE_1(DT_NODE_HAS_PROP(c, power_domains),                                            \
		    ({.mpc = DT_REG_ADDR(c),                                                       \
		      .domain = DT_REG_ADDR(DT_PHANDLE(c, power_domains))},),                      \
		    ())

/* The last one is never matched: an address of 0 is no controller. */
static const struct mpc_domain mpc_domains[] = {
	DT_FOREACH_STATUS_OKAY(infineon_pse84_mpc, MPC_DOMAIN) {0}};

static bool mpc_in_domain(const MPC_Type *mpc, uint32_t domain)
{
	for (uint32_t i = 0U; i < ARRAY_SIZE(mpc_domains); i++) {
		if ((mpc_domains[i].mpc == (uintptr_t)mpc) && (mpc_domains[i].mpc != 0U) &&
		    (mpc_domains[i].domain == domain)) {
			return true;
		}
	}

	return false;
}

bool ifx_zephyr_protection_domain_on(uint32_t domain)
{
	bool ok = true;

	for (uint32_t i = 0U; i < cy_response_mpcs_count; i++) {
		if (mpc_in_domain(cy_response_mpcs[i].base, domain)) {
			ok = (Cy_Mpc_SetViolationResponse(cy_response_mpcs[i].base,
							  cy_response_mpcs[i].response) ==
			      CY_MPC_SUCCESS) &&
			     ok;
		}
	}

	for (uint32_t d = 0U; d < unified_mpc_domains_count; d++) {
		const cy_stc_mpc_unified_t *rows = &unified_mpc_domains[d];

		for (uint32_t r = 0U; r < rows->region_count; r++) {
			const cy_stc_mpc_regions_t *region = &rows->regions[r];

			if (!mpc_in_domain(region->base, domain)) {
				continue;
			}

			for (uint32_t c = 0U; c < rows->cfg_count; c++) {
				ok = (Cy_Mpc_ConfigRotMpcStruct(region->base, region->offset,
								region->size, &rows->cfg[c]) ==
				      CY_MPC_SUCCESS) &&
				     ok;
			}
		}
	}

	__DSB();
	__ISB();

	return ok;
}
