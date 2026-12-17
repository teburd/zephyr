/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT infineon_pse84_cm55

#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/mbox.h>
#include <zephyr/init.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/pm/device.h>
#include <zephyr/pm/device_runtime.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#include <infineon_core.h>
#include <infineon_pse84_cm55.h>
#include <infineon_pse84_peri.h>

LOG_MODULE_REGISTER(ifx_cm55, LOG_LEVEL_INF);

#define IFX_SEQ_DELAY_US(us) k_busy_wait(us)
#include <infineon_pse84_power_seq.h>
#include <infineon_pse84_power_service.h>

/* Access port control: CM55 access port, invasive and non-invasive debug */
#define AP_CTL_CM55_ENABLE     BIT(0)
#define AP_CTL_CM55_DBG_ENABLE BIT(4)
#define AP_CTL_CM55_NID_ENABLE BIT(5)

/* The core reads its first vectors from here before the vector base applies */
#define CM55_DEFAULT_VECTORS 16U

#define CM55_STUB_TIMEOUT_US 100000U

extern const uint8_t ifx_cm55_park_stub[];
extern const uint8_t ifx_cm55_park_stub_end[];

struct cm55_slave {
	uintptr_t peri;
	uint8_t group;
	uint8_t slave;
};

struct cm55_config {
	const struct cm55_slave *slaves;
	uint8_t num_slaves;
	uintptr_t ctl;
	uintptr_t ap_ctl;
	uintptr_t default_vector;
	uint32_t vector_table;
	/* Size of the memory the image is in */
	uint32_t image_size;
	struct ifx_cm55_control *control;
	struct mbox_dt_spec request_rx;
	/* How long a graceful stop waits for the core to park */
	uint32_t stop_timeout_ms;
	bool debug;
};

struct cm55_data {
	sys_slist_t callbacks;
	/* One start or stop at a time */
	struct k_mutex lock;
	/* Boot count of the running instance. The copy in the control block
	 * is for the CM55 to read; the CM55 can write that memory.
	 */
	uint32_t boot;
	/* What the next stop is to do */
	uint32_t stop_timeout_ms;
	enum ifx_core_stop_mode stop_mode;
	/* How the last stop went */
	enum ifx_core_stopped stopped;
	bool started;
	bool stuck;
};

static void cm55_event(const struct device *dev, enum ifx_core_event event)
{
	struct cm55_data *data = dev->data;
	struct ifx_core_callback *cb, *next;

	SYS_SLIST_FOR_EACH_CONTAINER_SAFE(&data->callbacks, cb, next, node) {
		cb->handler(dev, cb, event);
	}
}

#ifdef CONFIG_INFINEON_PSE84_POWER_SERVICE

/* The secure image holds the core's run control. */
static uint32_t cm55_sleep_state(const struct cm55_config *cfg)
{
	uint32_t state = 0U;

	ARG_UNUSED(cfg);
	(void)ifx_power_service_call(IFX_POWER_OP_CM55_SLEEP_STATE, 0U, &state);

	return state;
}

static int cm55_hold(const struct cm55_config *cfg)
{
	ARG_UNUSED(cfg);

	return (ifx_power_service_call(IFX_POWER_OP_CM55_HOLD, 0U, NULL) == IFX_POWER_OK) ? 0
											  : -EIO;
}

static int cm55_reset_hold(const struct cm55_config *cfg)
{
	ARG_UNUSED(cfg);

	return (ifx_power_service_call(IFX_POWER_OP_CM55_RESET_HOLD, 0U, NULL) == IFX_POWER_OK)
		       ? 0
		       : -EIO;
}

static int cm55_run(const struct cm55_config *cfg, uint32_t vector_table)
{
	uint32_t result;

	ARG_UNUSED(cfg);
	result = ifx_power_service_call(IFX_POWER_OP_CM55_BOOT, vector_table, NULL);
	if (result == IFX_POWER_REFUSED) {
		return -EACCES;
	}

	return (result == IFX_POWER_OK) ? 0 : -ETIMEDOUT;
}

#else /* CONFIG_INFINEON_PSE84_POWER_SERVICE */

static uint32_t cm55_sleep_state(const struct cm55_config *cfg)
{
	return ifx_cm55_seq_sleep_state(cfg->ctl);
}

static int cm55_hold(const struct cm55_config *cfg)
{
	ifx_cm55_seq_hold(cfg->ctl);

	return 0;
}

static int cm55_reset_hold(const struct cm55_config *cfg)
{
	ifx_cm55_seq_reset_hold(cfg->ctl);

	return 0;
}

static int cm55_run(const struct cm55_config *cfg, uint32_t vector_table)
{
	unsigned int key = irq_lock();
	enum ifx_seq_result result = ifx_cm55_seq_boot(cfg->ctl, vector_table);

	irq_unlock(key);

	return (result == IFX_SEQ_OK) ? 0 : -ETIMEDOUT;
}

#endif /* CONFIG_INFINEON_PSE84_POWER_SERVICE */

/* Resets the core and lets it run from the given vector table. */
static int cm55_boot(const struct cm55_config *cfg, uint32_t vector_table)
{
	/* Out of reset the core loads a stack pointer and reset vector from the
	 * default location before its vector base is used. Leave nothing there
	 * for it to branch to.
	 */
	for (uint32_t i = 0U; i < CM55_DEFAULT_VECTORS; i++) {
		sys_write32(0U, cfg->default_vector + (i * sizeof(uint32_t)));
	}

	return cm55_run(cfg, vector_table);
}

/* The core is released into whatever its vector table says. An image that
 * is not there, or is not for this memory, would run nothing and only be
 * noticed when a stop times out. So the reset vector has to be code inside
 * the memory the image is in.
 */
static int cm55_image_check(const struct cm55_config *cfg)
{
	uint32_t reset = sys_read32(cfg->vector_table + sizeof(uint32_t));

	if (((reset & 1U) == 0U) || (reset < cfg->vector_table) ||
	    ((reset - cfg->vector_table) >= cfg->image_size)) {
		LOG_ERR("no cm55 image at 0x%08x: its reset vector is 0x%08x", cfg->vector_table,
			reset);
		return -ENOEXEC;
	}

	return 0;
}

static int cm55_start(const struct device *dev)
{
	const struct cm55_config *cfg = dev->config;
	struct cm55_data *data = dev->data;
	int ret;

	ret = cm55_image_check(cfg);
	if (ret < 0) {
		return ret;
	}

	/* A new instance: nothing said about earlier ones applies to it.
	 * What the earlier instance left in its own word carries its boot
	 * count and is ignored.
	 */
	data->boot++;
	cfg->control->boot = data->boot;
	cfg->control->owner = 0U;

	/* Debug on the CM55 is a policy of the image that owns it. With the
	 * enables off, debug state a probe left behind cannot keep the core's
	 * power domain on.
	 */
	if (cfg->ap_ctl == 0U) {
		/* Not this image's to decide. */
	} else if (cfg->debug) {
		sys_set_bits(cfg->ap_ctl, AP_CTL_CM55_ENABLE | AP_CTL_CM55_DBG_ENABLE |
						  AP_CTL_CM55_NID_ENABLE);
	} else {
		sys_clear_bits(cfg->ap_ctl, AP_CTL_CM55_ENABLE | AP_CTL_CM55_DBG_ENABLE |
						    AP_CTL_CM55_NID_ENABLE);
	}

	for (uint8_t i = 0U; i < cfg->num_slaves; i++) {
		ifx_peri_slave_enable(cfg->slaves[i].peri, cfg->slaves[i].group,
				      cfg->slaves[i].slave);
	}

	ret = cm55_boot(cfg, cfg->vector_table);
	if (ret < 0) {
		LOG_ERR("cm55 did not leave reset (%d), sleep state 0x%x", ret,
			cm55_sleep_state(cfg));
		return ret;
	}

	LOG_INF("cm55 released, boot %u, vectors at 0x%08x", data->boot, cfg->vector_table);

	return 0;
}

/* Boots the core into the park stub: a vector table and the stub, copied
 * behind the control block. For a core that did not park by itself.
 */
static int cm55_force_park(const struct cm55_config *cfg)
{
	uint32_t *table = (uint32_t *)((uintptr_t)cfg->control + IFX_CM55_STUB_OFFSET);
	uint8_t *code = (uint8_t *)&table[2];
	size_t size = ifx_cm55_park_stub_end - ifx_cm55_park_stub;
	int ret;

	/* The core can write this memory. Stop it before the stub goes in. */
	ret = cm55_reset_hold(cfg);
	if (ret < 0) {
		return ret;
	}

	table[0] = (uint32_t)(uintptr_t)table; /* stack pointer, not used */
	table[1] = (uint32_t)(uintptr_t)code | 1U;
	memcpy(code, ifx_cm55_park_stub, size);

	ret = cm55_boot(cfg, (uint32_t)(uintptr_t)table);
	if (ret < 0) {
		return ret;
	}

	if (!WAIT_FOR(cm55_sleep_state(cfg) == IFX_CM55_STATUS_SLEEP_MASK, CM55_STUB_TIMEOUT_US,
		      k_busy_wait(10))) {
		return -ETIMEDOUT;
	}

	return 0;
}

static bool cm55_parked(const struct cm55_config *cfg, uint32_t boot)
{
	return (cfg->control->core == IFX_CM55_WORD(boot, IFX_CM55_CORE_PARKED)) &&
	       (cm55_sleep_state(cfg) == IFX_CM55_STATUS_SLEEP_MASK);
}

/* The power domain only goes off once the core is in deep sleep, and deep
 * sleep alone does not say that the core will stay there. So the core is
 * told to stop, or told that the stop it asked for is agreed, and has to
 * answer that it parked. A core that does not answer is reset and booted
 * into the park stub.
 */
static int cm55_stop(const struct device *dev)
{
	const struct cm55_config *cfg = dev->config;
	struct cm55_data *data = dev->data;
	uint32_t boot = data->boot;
	bool asked = cfg->control->core == IFX_CM55_WORD(boot, IFX_CM55_CORE_REQUEST);
	bool graceful = data->stop_mode == IFX_CORE_STOP_GRACEFUL;
	int ret = 0;

	if (graceful) {
		cfg->control->owner = IFX_CM55_WORD(boot, asked ? IFX_CM55_OWNER_GRANTED
								 : IFX_CM55_OWNER_STOP);
	}

	if (graceful && WAIT_FOR(cm55_parked(cfg, boot), data->stop_timeout_ms * USEC_PER_MSEC,
				 k_msleep(1))) {
		LOG_INF("cm55 parked (%s)", asked ? "it asked" : "told to");
		data->stopped = asked ? IFX_CORE_STOPPED_ASKED : IFX_CORE_STOPPED_TOLD;
	} else {
		if (graceful) {
			LOG_WRN("cm55 did not park (control 0x%08x, sleep state 0x%x), "
				"parking it",
				cfg->control->core, cm55_sleep_state(cfg));
		}

		data->stopped = IFX_CORE_STOPPED_FORCED;
		ret = cm55_force_park(cfg);
		if (ret < 0) {
			LOG_ERR("cm55 could not be parked (%d), its domain stays on", ret);
			ret = -EIO;
		}
	}

	/* Hold the core, so that it does not run from stale state the moment
	 * its domain is powered again.
	 */
	if (cm55_hold(cfg) < 0) {
		LOG_ERR("cm55 could not be held");
		ret = -EIO;
	}

	return ret;
}

static void cm55_request(const struct device *mbox, mbox_channel_id_t channel, void *user_data,
			 struct mbox_msg *msg)
{
	const struct device *dev = user_data;
	const struct cm55_config *cfg = dev->config;
	struct cm55_data *data = dev->data;

	ARG_UNUSED(mbox);
	ARG_UNUSED(channel);
	ARG_UNUSED(msg);

	/* Only a request of the instance that is running counts. */
	if (cfg->control->core == IFX_CM55_WORD(data->boot, IFX_CM55_CORE_REQUEST)) {
		cm55_event(dev, IFX_CORE_EVENT_STOP_REQUESTED);
	}
}

static int cm55_pm_action(const struct device *dev, enum pm_device_action action)
{
	switch (action) {
	case PM_DEVICE_ACTION_RESUME:
		return cm55_start(dev);
	case PM_DEVICE_ACTION_SUSPEND:
		return cm55_stop(dev);
	case PM_DEVICE_ACTION_TURN_ON:
	case PM_DEVICE_ACTION_TURN_OFF:
		return 0;
	default:
		return -ENOTSUP;
	}
}

/* The device is taken into use and let go of through its power management,
 * which is what turns the power domains it is in on before the core is
 * released and lets them go off after it is parked.
 */
static int cm55_use(const struct device *dev, bool use)
{
	if (IS_ENABLED(CONFIG_PM_DEVICE_RUNTIME) && pm_device_runtime_is_enabled(dev)) {
		return use ? pm_device_runtime_get(dev) : pm_device_runtime_put(dev);
	}

	return pm_device_action_run(dev,
				    use ? PM_DEVICE_ACTION_RESUME : PM_DEVICE_ACTION_SUSPEND);
}

static int cm55_api_start(const struct device *dev)
{
	struct cm55_data *data = dev->data;
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);

	if (data->started) {
		k_mutex_unlock(&data->lock);
		return -EALREADY;
	}

	ret = cm55_use(dev, true);
	if (ret == 0) {
		data->started = true;
	}

	k_mutex_unlock(&data->lock);

	if (ret == 0) {
		cm55_event(dev, IFX_CORE_EVENT_STARTED);
	}

	return ret;
}

static int cm55_api_stop(const struct device *dev, enum ifx_core_stop_mode mode,
			 int32_t timeout_ms)
{
	const struct cm55_config *cfg = dev->config;
	struct cm55_data *data = dev->data;
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);

	if (!data->started) {
		k_mutex_unlock(&data->lock);
		return -EALREADY;
	}

	data->stop_mode = mode;
	data->stop_timeout_ms = (timeout_ms < 0) ? cfg->stop_timeout_ms : (uint32_t)timeout_ms;

	ret = cm55_use(dev, false);
	if (ret == 0) {
		data->started = false;
		data->stuck = false;
		ret = (int)data->stopped;
	} else {
		data->stuck = true;
		ret = -EIO;
	}

	/* What a stop through power management alone does */
	data->stop_mode = IFX_CORE_STOP_GRACEFUL;
	data->stop_timeout_ms = cfg->stop_timeout_ms;

	k_mutex_unlock(&data->lock);

	if (ret >= 0) {
		cm55_event(dev, IFX_CORE_EVENT_STOPPED);
	}

	return ret;
}

static enum ifx_core_state cm55_api_state_get(const struct device *dev)
{
	const struct cm55_config *cfg = dev->config;
	struct cm55_data *data = dev->data;

	if (data->stuck) {
		return IFX_CORE_STATE_STUCK;
	}

	if (!data->started) {
		return IFX_CORE_STATE_OFF;
	}

	if (cfg->control->core == IFX_CM55_WORD(data->boot, IFX_CM55_CORE_REQUEST)) {
		return IFX_CORE_STATE_STOP_REQUESTED;
	}

	return IFX_CORE_STATE_RUNNING;
}

static void cm55_api_manage_callback(const struct device *dev, struct ifx_core_callback *cb,
				     bool add)
{
	struct cm55_data *data = dev->data;
	unsigned int key = irq_lock();

	if (add) {
		sys_slist_prepend(&data->callbacks, &cb->node);
	} else {
		(void)sys_slist_find_and_remove(&data->callbacks, &cb->node);
	}

	irq_unlock(key);
}

static const struct ifx_core_driver_api cm55_api = {
	.start = cm55_api_start,
	.stop = cm55_api_stop,
	.state_get = cm55_api_state_get,
	.manage_callback = cm55_api_manage_callback,
};

static int cm55_init(const struct device *dev)
{
	const struct cm55_config *cfg = dev->config;
	struct cm55_data *data = dev->data;
	int ret;

	sys_slist_init(&data->callbacks);
	k_mutex_init(&data->lock);
	data->stop_mode = IFX_CORE_STOP_GRACEFUL;
	data->stop_timeout_ms = cfg->stop_timeout_ms;

	/* SRAM is not cleared by a reset. The CM55 is not running yet, so
	 * its word can be cleared for it this once.
	 */
	*cfg->control = (struct ifx_cm55_control){0};

	ret = mbox_register_callback_dt(&cfg->request_rx, cm55_request, (void *)dev);
	if (ret == 0) {
		ret = mbox_set_enabled_dt(&cfg->request_rx, true);
	}
	if (ret < 0) {
		LOG_ERR("request channel not ready (%d)", ret);
		return ret;
	}

	return pm_device_driver_init(dev, cm55_pm_action);
}

#define CM55_SLAVE(node, prop, idx)                                                                \
	{                                                                                          \
		.peri = DT_REG_ADDR(DT_PHANDLE_BY_IDX(node, prop, idx)),                           \
		.group = DT_PHA_BY_IDX(node, prop, idx, group),                                    \
		.slave = DT_PHA_BY_IDX(node, prop, idx, slave),                                    \
	},

#define CM55_DEFINE(n)                                                                             \
	static const struct cm55_slave cm55_##n##_slaves[] = {COND_CODE_1(                         \
		DT_INST_NODE_HAS_PROP(n, infineon_peri_slaves),                                    \
		(DT_INST_FOREACH_PROP_ELEM(n, infineon_peri_slaves, CM55_SLAVE)), ())};            \
	static const struct cm55_config cm55_##n##_config = {                                      \
		.slaves = cm55_##n##_slaves,                                                       \
		.num_slaves = ARRAY_SIZE(cm55_##n##_slaves),                                       \
		.ctl = DT_INST_REG_ADDR_BY_NAME(n, ctl),                                           \
		.ap_ctl = DT_INST_REG_ADDR_BY_NAME_OR(n, apctl, 0),                                \
		.default_vector = DT_INST_REG_ADDR_BY_NAME(n, vectors),                            \
		.vector_table = DT_REG_ADDR(DT_INST_PHANDLE(n, execution_memory)) +                \
				DT_INST_PROP(n, infineon_vector_offset),                           \
		.image_size = DT_REG_SIZE(DT_INST_PHANDLE(n, execution_memory)) -                  \
			      DT_INST_PROP(n, infineon_vector_offset),                             \
		.debug = DT_INST_PROP(n, infineon_debug_enable),                                   \
		.stop_timeout_ms = DT_INST_PROP(n, infineon_stop_timeout_ms),                      \
		.control = (struct ifx_cm55_control *)DT_REG_ADDR(                                 \
			DT_INST_PHANDLE(n, infineon_control_region)),                              \
		.request_rx = MBOX_DT_SPEC_INST_GET(n, request),                                   \
	};                                                                                         \
	static struct cm55_data cm55_##n##_data;                                                   \
	PM_DEVICE_DT_INST_DEFINE(n, cm55_pm_action);                                               \
	DEVICE_DT_INST_DEFINE(n, cm55_init, PM_DEVICE_DT_INST_GET(n), &cm55_##n##_data,            \
			      &cm55_##n##_config,                                                  \
			      POST_KERNEL, CONFIG_INFINEON_PSE84_CM55_INIT_PRIORITY, &cm55_api);

DT_INST_FOREACH_STATUS_OKAY(CM55_DEFINE)

#ifdef CONFIG_INFINEON_PSE84_CM55_AUTOSTART
/* For an image that does not manage the CM55 itself: the CM55 is started
 * once everything else has initialised, and never stopped.
 */
#define CM55_AUTOSTART(n)                                                                          \
	do {                                                                                       \
		int ret = ifx_core_start(DEVICE_DT_INST_GET(n));                                   \
                                                                                                   \
		if (ret < 0) {                                                                     \
			LOG_ERR("cm55 not started (%d)", ret);                                     \
		}                                                                                  \
	} while (false);

static int cm55_autostart(void)
{
	DT_INST_FOREACH_STATUS_OKAY(CM55_AUTOSTART)

	return 0;
}

SYS_INIT(cm55_autostart, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);
#endif
