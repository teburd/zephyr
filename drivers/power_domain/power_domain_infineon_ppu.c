/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT infineon_pse84_ppu

#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/pm/device.h>
#include <zephyr/pm/device_runtime.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(pd_ifx_ppu, CONFIG_POWER_DOMAIN_LOG_LEVEL);

#define IFX_SEQ_DELAY_US(us) k_busy_wait(us)
#include <infineon_pse84_power_seq.h>
#include <infineon_pse84_power_service.h>

/* System resources power control, second register block of the power mode node */
#define PWR_CTL                   0x0U
#define PWR_CTL_DEBUG_SESSION     BIT(4)
#define PWR_CTL2                  0x4U
#define PWR_CTL2_FREEZE_DPSLP_PD1 BIT(31)

struct ppu_config {
	/* base and pwrmode are only used as registers by an image that holds
	 * them; otherwise base is the name the secure image knows the domain by.
	 */
	struct ifx_ppu_seq seq;
	uintptr_t pwr_ctl;
	const struct device *clock;
	bool release_io_freeze;
};

struct ppu_visitor_context {
	const struct device *domain;
	enum pm_device_action action;
};

static int ppu_on_domain_visitor(const struct device *dev, void *context)
{
	struct ppu_visitor_context *ctx = context;

	if (!dev->pm_base || (dev->pm_base->domain != ctx->domain)) {
		return 0;
	}

	(void)pm_device_action_run(dev, ctx->action);

	return 0;
}

static void ppu_notify_children(const struct device *dev, enum pm_device_action action)
{
	struct ppu_visitor_context ctx = {.domain = dev, .action = action};

	(void)device_supported_foreach(dev, ppu_on_domain_visitor, &ctx);
}

#ifdef CONFIG_INFINEON_PSE84_POWER_SERVICE

/* The secure image holds the registers and runs the sequences. */
static int ppu_turn_on(const struct device *dev)
{
	const struct ppu_config *cfg = dev->config;
	uint32_t result = ifx_power_service_call(IFX_POWER_OP_DOMAIN_ON, cfg->seq.base, NULL);

	if (result == IFX_POWER_HELD) {
		LOG_INF("%s is kept on by the secure image", dev->name);
		return 0;
	}

	if (result != IFX_POWER_OK) {
		LOG_ERR("%s: not on, the secure image says %u", dev->name, result);
		return (result == IFX_POWER_REFUSED) ? -EACCES : -EIO;
	}

	LOG_INF("%s on", dev->name);

	return 0;
}

static int ppu_turn_off(const struct device *dev)
{
	const struct ppu_config *cfg = dev->config;
	uint32_t status = 0U;
	uint32_t result = ifx_power_service_call(IFX_POWER_OP_DOMAIN_OFF, cfg->seq.base, &status);

	switch (result) {
	case IFX_POWER_OK:
		LOG_INF("%s off", dev->name);
		return 0;
	case IFX_POWER_HELD:
		LOG_INF("%s is kept on by the secure image", dev->name);
		return 0;
	case IFX_POWER_STILL_ON:
		LOG_WRN("%s: off requested, still in mode %u", dev->name, status);
		return 0;
	default:
		LOG_ERR("%s: not off, the secure image says %u", dev->name, result);
		return (result == IFX_POWER_REFUSED) ? -EACCES : -EIO;
	}
}

#else /* CONFIG_INFINEON_PSE84_POWER_SERVICE */

static int ppu_turn_on(const struct device *dev)
{
	const struct ppu_config *cfg = dev->config;
	enum ifx_seq_result result;

	/* The clock driver enables the clock when it initialises; the domain
	 * does not power up without it.
	 */
	if ((cfg->clock != NULL) && !device_is_ready(cfg->clock)) {
		LOG_ERR("%s: clock %s not ready", dev->name, cfg->clock->name);
		return -ENODEV;
	}

	result = ifx_ppu_seq_on(&cfg->seq);
	if (result == IFX_SEQ_POLICY) {
		LOG_ERR("%s: policy not taken", dev->name);
		return -ETIMEDOUT;
	}
	if (result != IFX_SEQ_OK) {
		LOG_ERR("%s: not on, status %u", dev->name, ifx_ppu_seq_status(&cfg->seq));
		return -ETIMEDOUT;
	}

	if (cfg->release_io_freeze && (cfg->pwr_ctl != 0U)) {
		sys_set_bits(cfg->pwr_ctl + PWR_CTL2, PWR_CTL2_FREEZE_DPSLP_PD1);
	}

	LOG_INF("%s on", dev->name);

	return 0;
}

static int ppu_turn_off(const struct device *dev)
{
	const struct ppu_config *cfg = dev->config;
	enum ifx_seq_result result = ifx_ppu_seq_off(&cfg->seq);

	if (result == IFX_SEQ_POLICY) {
		LOG_ERR("%s: off policy not taken", dev->name);
		return -ETIMEDOUT;
	}

	if (result == IFX_SEQ_STILL_ON) {
		LOG_WRN("%s: off requested, still in mode %u (PWPR 0x%08x DISR 0x%08x)", dev->name,
			ifx_ppu_seq_status(&cfg->seq),
			sys_read32(cfg->seq.base + IFX_PPU_PWPR),
			sys_read32(cfg->seq.base + IFX_PPU_DISR));
		/* The usual reason on a development board. */
		if ((cfg->pwr_ctl != 0U) &&
		    (sys_read32(cfg->pwr_ctl + PWR_CTL) & PWR_CTL_DEBUG_SESSION) != 0U) {
			LOG_WRN("%s: a debug session is active, which keeps domains on",
				dev->name);
		}
		return 0;
	}

	LOG_INF("%s off", dev->name);

	return 0;
}

#endif /* CONFIG_INFINEON_PSE84_POWER_SERVICE */

static int ppu_pm_action(const struct device *dev, enum pm_device_action action)
{
	int ret = 0;

	switch (action) {
	case PM_DEVICE_ACTION_RESUME:
		ret = ppu_turn_on(dev);
		if (ret == 0) {
			ppu_notify_children(dev, PM_DEVICE_ACTION_TURN_ON);
		}
		break;
	case PM_DEVICE_ACTION_SUSPEND:
		ppu_notify_children(dev, PM_DEVICE_ACTION_TURN_OFF);
		ret = ppu_turn_off(dev);
		break;
	case PM_DEVICE_ACTION_TURN_ON:
	case PM_DEVICE_ACTION_TURN_OFF:
		break;
	default:
		ret = -ENOTSUP;
		break;
	}

	return ret;
}

static int ppu_init(const struct device *dev)
{
	return pm_device_driver_init(dev, ppu_pm_action);
}

#define PPU_PAIRS(n, prop)                                                                         \
	COND_CODE_1(DT_INST_NODE_HAS_PROP(n, prop),                                                \
		    (static const uint32_t ppu_##n##_##prop[] = DT_INST_PROP(n, prop);             \
		     BUILD_ASSERT(ARRAY_SIZE(ppu_##n##_##prop) % 2 == 0,                           \
				  "dependencies are <host dest> pairs");),                         \
		    ())

#define PPU_PAIRS_PTR(n, prop)                                                                     \
	COND_CODE_1(DT_INST_NODE_HAS_PROP(n, prop), (ppu_##n##_##prop), (NULL))

#define PPU_DEFINE(n)                                                                              \
	PPU_PAIRS(n, infineon_pdcm_sense)                                                          \
	PPU_PAIRS(n, infineon_pdcm_clear)                                                          \
	static const struct ppu_config ppu_##n##_config = {                                        \
		.seq = IFX_PPU_SEQ_DT_INIT(DT_DRV_INST(n), 0U,                                     \
					   PPU_PAIRS_PTR(n, infineon_pdcm_sense),                  \
					   PPU_PAIRS_PTR(n, infineon_pdcm_clear)),                 \
		.pwr_ctl = DT_REG_ADDR_BY_NAME_OR(DT_INST_PHANDLE(n, infineon_pwrmode), pwrctl,    \
						  0),                                              \
		.clock = COND_CODE_1(DT_INST_NODE_HAS_PROP(n, clocks),                             \
				     (DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(n))), (NULL)),             \
		.release_io_freeze = DT_INST_PROP(n, infineon_release_io_freeze),                  \
	};                                                                                         \
	PM_DEVICE_DT_INST_DEFINE(n, ppu_pm_action);                                                \
	DEVICE_DT_INST_DEFINE(n, ppu_init, PM_DEVICE_DT_INST_GET(n), NULL, &ppu_##n##_config,      \
			      POST_KERNEL, CONFIG_POWER_DOMAIN_INFINEON_PPU_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(PPU_DEFINE)
