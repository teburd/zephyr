/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT infineon_pse84_socmem

#include <zephyr/device.h>
#include <zephyr/pm/device.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#include <infineon_pse84_peri.h>

/* System memory controller */
#define SOCMEM_CTL            0x00U
#define SOCMEM_GK_CTL         0x08U
#define SOCMEM_ARB_DYN_CTL(n) (0x10U + ((n) * 4U))

#define SOCMEM_CTL_WAIT_STATES     (GENMASK(1, 0) | GENMASK(5, 4))
#define SOCMEM_GK_CTL_OPEN_ALL     GENMASK(15, 0)
#define SOCMEM_ARB_DYN_CTL_LATENCY BIT(16)

/* The display controller and GPU port is latency sensitive */
#define SOCMEM_PORT_DISPLAY 2U

struct socmem_config {
	uintptr_t base;
	uintptr_t peri;
	uint8_t group;
	uint8_t slave;
};

static int socmem_pm_action(const struct device *dev, enum pm_device_action action)
{
	const struct socmem_config *cfg = dev->config;

	switch (action) {
	case PM_DEVICE_ACTION_TURN_ON:
		ifx_peri_slave_enable(cfg->peri, cfg->group, cfg->slave);
		sys_clear_bits(cfg->base + SOCMEM_CTL, SOCMEM_CTL_WAIT_STATES);
		sys_write32(SOCMEM_GK_CTL_OPEN_ALL, cfg->base + SOCMEM_GK_CTL);
		sys_write32(SOCMEM_ARB_DYN_CTL_LATENCY,
			    cfg->base + SOCMEM_ARB_DYN_CTL(SOCMEM_PORT_DISPLAY));
		return 0;
	case PM_DEVICE_ACTION_TURN_OFF:
	case PM_DEVICE_ACTION_RESUME:
	case PM_DEVICE_ACTION_SUSPEND:
		return 0;
	default:
		return -ENOTSUP;
	}
}

static int socmem_init(const struct device *dev)
{
	return pm_device_driver_init(dev, socmem_pm_action);
}

#define SOCMEM_DEFINE(n)                                                                           \
	static const struct socmem_config socmem_##n##_config = {                                  \
		.base = DT_INST_REG_ADDR(n),                                                       \
		.peri = DT_REG_ADDR(DT_INST_PHANDLE_BY_IDX(n, infineon_peri_slaves, 0)),           \
		.group = DT_INST_PHA_BY_IDX(n, infineon_peri_slaves, 0, group),                    \
		.slave = DT_INST_PHA_BY_IDX(n, infineon_peri_slaves, 0, slave),                    \
	};                                                                                         \
	PM_DEVICE_DT_INST_DEFINE(n, socmem_pm_action);                                             \
	DEVICE_DT_INST_DEFINE(n, socmem_init, PM_DEVICE_DT_INST_GET(n), NULL,                      \
			      &socmem_##n##_config, POST_KERNEL,                                   \
			      CONFIG_INFINEON_PSE84_SOCMEM_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(SOCMEM_DEFINE)
