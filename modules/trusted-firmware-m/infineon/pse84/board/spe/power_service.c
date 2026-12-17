/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Power service of the secure image for the Zephyr non-secure image, as the
 * application request of TF-M's platform service.
 *
 * The power mode block, the power policy units and the CM55's run control
 * stay secure. A caller names a domain or asks for the CM55 to be started or
 * stopped; which domains there are, how each is turned on and off and where
 * the CM55 may start are taken from the devicetree when the secure image is
 * built. The register sequences are the ones the Zephyr drivers run in a
 * secure image.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "cmsis.h"
#include "cy_syslib.h"
#include "ifx_platform_api.h"
#include "ifx_platform_private.h"

#include "ifx_zephyr_dt.h"
#include "protection.h"

#define IFX_SEQ_DELAY_US(us) Cy_SysLib_DelayUs((uint16_t)(us))
#include <infineon_pse84_power_seq.h>
#include <infineon_pse84_power_service.h>

/* The devicetree is the non-secure image's. The secure image uses the same
 * registers through their secure alias.
 */
#define SECURE_ALIAS 0x10000000U

/* The power policy units a domain node may name */
#define PPU_PD1    0x42413000U
#define PPU_APPSS  0x44100000U
#define PPU_CM55   0x44101000U
#define PPU_SOCMEM 0x44660000U

struct power_domain {
	struct ifx_ppu_seq seq;
	/* What a caller names the domain by */
	uint32_t name;
	bool held;
};

#define DOMAIN_SENSE(node) UTIL_CAT(sense_, node)
#define DOMAIN_CLEAR(node) UTIL_CAT(clear_, node)

#define DOMAIN_PAIRS(node, prop, name)                                                             \
	COND_CODE_1(DT_NODE_HAS_PROP(node, prop),                                                  \
		    (static const uint32_t name[] = DT_PROP(node, prop);                           \
		     _Static_assert((DT_PROP_LEN(node, prop) % 2) == 0,                            \
				    "power: dependencies are <host dest> pairs");),                \
		    ())

#define DOMAIN_PAIRS_PTR(node, prop, name) COND_CODE_1(DT_NODE_HAS_PROP(node, prop), (name), (NULL))

/* TF-M and the non-secure image execute from external flash, which is behind
 * the serial memory interface in the application subsystem, in PD1. Those
 * two stay as TF-M found them.
 */
#define DOMAIN_HELD(node) ((DT_REG_ADDR(node) == PPU_PD1) || (DT_REG_ADDR(node) == PPU_APPSS))

#define DOMAIN_DEFINE(node)                                                                        \
	_Static_assert(DT_PROP(node, infineon_power_up_delay_us) <= UINT16_MAX,                    \
		       "power: the delay function takes 16 bits");                                 \
	_Static_assert(DT_REG_ADDR(node) == PPU_PD1 || DT_REG_ADDR(node) == PPU_APPSS ||           \
			       DT_REG_ADDR(node) == PPU_CM55 || DT_REG_ADDR(node) == PPU_SOCMEM,   \
		       "power: not a power domain the secure image may switch");                   \
	DOMAIN_PAIRS(node, infineon_pdcm_sense, DOMAIN_SENSE(node))                                \
	DOMAIN_PAIRS(node, infineon_pdcm_clear, DOMAIN_CLEAR(node))

#define DOMAIN_ENTRY(node)                                                                         \
	{                                                                                          \
		.seq = IFX_PPU_SEQ_DT_INIT(                                                        \
			node, SECURE_ALIAS,                                                        \
			DOMAIN_PAIRS_PTR(node, infineon_pdcm_sense, DOMAIN_SENSE(node)),           \
			DOMAIN_PAIRS_PTR(node, infineon_pdcm_clear, DOMAIN_CLEAR(node))),          \
		.name = DT_REG_ADDR(node),                                                         \
		.held = DOMAIN_HELD(node),                                                         \
	},

#if DT_HAS_COMPAT_STATUS_OKAY(infineon_pse84_ppu)

DT_FOREACH_STATUS_OKAY(infineon_pse84_ppu, DOMAIN_DEFINE)

static const struct power_domain domains[] = {
	DT_FOREACH_STATUS_OKAY(infineon_pse84_ppu, DOMAIN_ENTRY)};
#define DOMAIN_COUNT ARRAY_SIZE(domains)

#else
static const struct power_domain domains[1];
#define DOMAIN_COUNT 0U
#endif

static const struct power_domain *domain_find(uint32_t name)
{
	for (uint32_t i = 0U; i < DOMAIN_COUNT; i++) {
		if (domains[i].name == name) {
			return &domains[i];
		}
	}

	return NULL;
}

static uint32_t domain_on(const struct power_domain *domain)
{
	if (domain->held) {
		return IFX_POWER_HELD;
	}

	if (ifx_ppu_seq_on(&domain->seq) != IFX_SEQ_OK) {
		return IFX_POWER_FAILED;
	}

	/* A memory protection controller in the domain is at its reset state
	 * again, which gives nobody access. Put back what the devicetree
	 * gives; what TF-M's own tables gave there is not put back.
	 */
	if (!ifx_zephyr_protection_domain_on(domain->name)) {
		/* Not left on with protection that did not take. */
		(void)ifx_ppu_seq_off(&domain->seq);
		return IFX_POWER_FAILED;
	}

	return IFX_POWER_OK;
}

static uint32_t domain_off(const struct power_domain *domain, uint32_t *status)
{
	enum ifx_seq_result result;

	if (domain->held) {
		*status = ifx_ppu_seq_status(&domain->seq);
		return IFX_POWER_HELD;
	}

	result = ifx_ppu_seq_off(&domain->seq);
	*status = ifx_ppu_seq_status(&domain->seq);

	if (result == IFX_SEQ_STILL_ON) {
		return IFX_POWER_STILL_ON;
	}

	return (result == IFX_SEQ_OK) ? IFX_POWER_OK : IFX_POWER_FAILED;
}

/*
 * CM55
 */

#define CM55 DT_COMPAT_GET_ANY_STATUS_OKAY(infineon_pse84_cm55)

#if DT_HAS_COMPAT_STATUS_OKAY(infineon_pse84_cm55)

#define CM55_CTL (DT_REG_ADDR_BY_NAME(CM55, ctl) | SECURE_ALIAS)

/* The core may be started in its image, and in the stub that parks it,
 * which the non-secure image puts behind the control block.
 */
#define CM55_VECTORS_IMAGE                                                                         \
	(DT_REG_ADDR(DT_PHANDLE(CM55, execution_memory)) + DT_PROP(CM55, infineon_vector_offset))
#define CM55_VECTORS_PARK                                                                          \
	(DT_REG_ADDR(DT_PHANDLE(CM55, infineon_control_region)) + IFX_CM55_STUB_OFFSET)

static uint32_t cm55_op(uint32_t op, uint32_t arg, uint32_t *value)
{
	uint32_t primask;
	enum ifx_seq_result result;

	switch (op) {
	case IFX_POWER_OP_CM55_BOOT:
		if ((arg != CM55_VECTORS_IMAGE) && (arg != CM55_VECTORS_PARK)) {
			return IFX_POWER_REFUSED;
		}

		primask = __get_PRIMASK();
		__disable_irq();
		result = ifx_cm55_seq_boot(CM55_CTL, arg);
		__set_PRIMASK(primask);

		return (result == IFX_SEQ_OK) ? IFX_POWER_OK : IFX_POWER_FAILED;
	case IFX_POWER_OP_CM55_HOLD:
		ifx_cm55_seq_hold(CM55_CTL);
		return IFX_POWER_OK;
	case IFX_POWER_OP_CM55_RESET_HOLD:
		ifx_cm55_seq_reset_hold(CM55_CTL);
		return IFX_POWER_OK;
	case IFX_POWER_OP_CM55_SLEEP_STATE:
		*value = ifx_cm55_seq_sleep_state(CM55_CTL);
		return IFX_POWER_OK;
	default:
		return IFX_POWER_REFUSED;
	}
}

#else

static uint32_t cm55_op(uint32_t op, uint32_t arg, uint32_t *value)
{
	(void)op;
	(void)arg;
	(void)value;

	return IFX_POWER_REFUSED;
}

#endif

/* TF-M's platform service passes its application request on to this. */
enum tfm_platform_err_t ifx_platform_hal_ioctl(tfm_platform_ioctl_req_t request, psa_invec *in_vec,
					       psa_outvec *out_vec)
{
	struct ifx_power_service_request req;
	struct ifx_power_service_reply reply = {.result = IFX_POWER_REFUSED};
	const struct power_domain *domain;

	if ((request != IFX_POWER_SERVICE_REQUEST) || (in_vec == NULL) || (out_vec == NULL) ||
	    (in_vec->len != sizeof(req)) || (out_vec->len < sizeof(reply))) {
		return TFM_PLATFORM_ERR_INVALID_PARAM;
	}

	/* The buffers are byte arrays of the platform service. */
	memcpy(&req, in_vec->base, sizeof(req));

	switch (req.op) {
	case IFX_POWER_OP_DOMAIN_ON:
	case IFX_POWER_OP_DOMAIN_OFF:
	case IFX_POWER_OP_DOMAIN_STATUS:
		domain = domain_find(req.arg);
		if (domain == NULL) {
			reply.result = IFX_POWER_REFUSED;
		} else if (req.op == IFX_POWER_OP_DOMAIN_ON) {
			reply.result = domain_on(domain);
		} else if (req.op == IFX_POWER_OP_DOMAIN_OFF) {
			reply.result = domain_off(domain, &reply.value);
		} else {
			reply.value = ifx_ppu_seq_status(&domain->seq);
			reply.result = IFX_POWER_OK;
		}
		break;
	default:
		reply.result = cm55_op(req.op, req.arg, &reply.value);
		break;
	}

	memcpy(out_vec->base, &reply, sizeof(reply));
	out_vec->len = sizeof(reply);

	return TFM_PLATFORM_ERR_SUCCESS;
}
