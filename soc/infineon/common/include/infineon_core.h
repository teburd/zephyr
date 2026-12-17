/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef SOC_INFINEON_COMMON_INFINEON_CORE_H_
#define SOC_INFINEON_COMMON_INFINEON_CORE_H_

/**
 * A core of an Infineon SoC that another core starts and stops, as a device
 * of the image that owns it. The calls are the same for every such core; the
 * device is the SoC's, and so is how it starts and parks the core.
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/sys/slist.h>

/** What the core is doing, as far as its owner knows. */
enum ifx_core_state {
	/** Not started, or stopped: parked and held. Its power domain may be off. */
	IFX_CORE_STATE_OFF,
	/** Started and not stopped since. */
	IFX_CORE_STATE_RUNNING,
	/** Running, and it has asked to be stopped. */
	IFX_CORE_STATE_STOP_REQUESTED,
	/** A stop failed: the core could not be parked and its power domain is on. */
	IFX_CORE_STATE_STUCK,
};

/** How a stop goes about it. */
enum ifx_core_stop_mode {
	/**
	 * The core is told to stop, or told that the stop it asked for is
	 * agreed, and parks itself. If it has not within the timeout it is
	 * reset and parked.
	 */
	IFX_CORE_STOP_GRACEFUL,
	/** The core is reset and parked without being told. */
	IFX_CORE_STOP_FORCED,
};

/** How a stop went, as ifx_core_stop() returns it. */
enum ifx_core_stopped {
	/** The core had asked, and parked when the stop was agreed. */
	IFX_CORE_STOPPED_ASKED,
	/** The core parked when it was told to. */
	IFX_CORE_STOPPED_TOLD,
	/** The core was reset and parked. */
	IFX_CORE_STOPPED_FORCED,
};

/** What a callback is called for. */
enum ifx_core_event {
	/** The core was released. Thread context. */
	IFX_CORE_EVENT_STARTED,
	/** The core asks to be stopped. Interrupt context. */
	IFX_CORE_EVENT_STOP_REQUESTED,
	/** The core is parked and held. Thread context. */
	IFX_CORE_EVENT_STOPPED,
};

struct ifx_core_callback;

typedef void (*ifx_core_callback_handler_t)(const struct device *dev,
					    struct ifx_core_callback *cb,
					    enum ifx_core_event event);

/** A callback of the device of the core. The owner of the structure keeps it. */
struct ifx_core_callback {
	sys_snode_t node;
	ifx_core_callback_handler_t handler;
};

/** Use the stop timeout the devicetree gives the core. */
#define IFX_CORE_STOP_TIMEOUT_DEFAULT (-1)

/** What the device of a core implements. A call may be left out. */
struct ifx_core_driver_api {
	int (*start)(const struct device *dev);
	int (*stop)(const struct device *dev, enum ifx_core_stop_mode mode, int32_t timeout_ms);
	enum ifx_core_state (*state_get)(const struct device *dev);
	void (*manage_callback)(const struct device *dev, struct ifx_core_callback *cb, bool add);
};

/**
 * Starts the core: turns what it needs on, in order, and releases it into
 * the image the devicetree node of the device names.
 *
 * @param dev the device of the core.
 *
 * @retval 0 the core was released.
 * @retval -EALREADY it is not off.
 * @retval -EACCES the secure image refused to start it there.
 * @retval -ENOSYS this core cannot be started by its owner.
 * @retval -errno a power domain or the core did not come up.
 */
static inline int ifx_core_start(const struct device *dev)
{
	const struct ifx_core_driver_api *api = dev->api;

	if (api->start == NULL) {
		return -ENOSYS;
	}

	return api->start(dev);
}

/**
 * Stops the core and lets go of what it needed. The core is parked and held
 * before its power can go off.
 *
 * @param dev the device of the core.
 * @param mode how to stop it.
 * @param timeout_ms how long a graceful stop waits for the core to park
 *                   before it is forced, or IFX_CORE_STOP_TIMEOUT_DEFAULT.
 *
 * @retval enum ifx_core_stopped how it went, zero or more.
 * @retval -EALREADY it is off.
 * @retval -EIO the core could not be parked. Its power stays on.
 * @retval -ENOSYS this core cannot be stopped once it runs.
 */
static inline int ifx_core_stop(const struct device *dev, enum ifx_core_stop_mode mode,
				int32_t timeout_ms)
{
	const struct ifx_core_driver_api *api = dev->api;

	if (api->stop == NULL) {
		return -ENOSYS;
	}

	return api->stop(dev, mode, timeout_ms);
}

/** What the core is doing. */
static inline enum ifx_core_state ifx_core_state_get(const struct device *dev)
{
	const struct ifx_core_driver_api *api = dev->api;

	return api->state_get(dev);
}

/** Adds a callback. It is called for every event. */
static inline void ifx_core_add_callback(const struct device *dev, struct ifx_core_callback *cb)
{
	const struct ifx_core_driver_api *api = dev->api;

	if (api->manage_callback != NULL) {
		api->manage_callback(dev, cb, true);
	}
}

/** Removes a callback. */
static inline void ifx_core_remove_callback(const struct device *dev,
					    struct ifx_core_callback *cb)
{
	const struct ifx_core_driver_api *api = dev->api;

	if (api->manage_callback != NULL) {
		api->manage_callback(dev, cb, false);
	}
}

#endif /* SOC_INFINEON_COMMON_INFINEON_CORE_H_ */
