/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/pm/device_runtime.h>

#include <infineon_core.h>

LOG_MODULE_REGISTER(multicore, LOG_LEVEL_INF);

#define CM55_RESTART_DELAY K_SECONDS(3)
/* How long the cm55 may run before it is stopped without having asked */
#define CM55_RUN_LIMIT     K_SECONDS(6)

static const struct device *const cm55 = DEVICE_DT_GET(DT_NODELABEL(cm55));
static const struct device *const pd1 = DEVICE_DT_GET(DT_NODELABEL(pd1));

static K_SEM_DEFINE(stop_request, 0, 1);

/* An image that executes from external flash needs PD1 for as long as it
 * runs: the flash controller is in PD1. An image that extended boot loaded
 * into SRAM does not. With TF-M, TF-M executes from external flash as well.
 */
#define CODE_IN_PD1                                                                                \
	(IS_ENABLED(CONFIG_BUILD_WITH_TFM) ||                                                      \
	 (IS_ENABLED(CONFIG_XIP) &&                                                                \
	  DT_SAME_NODE(DT_GPARENT(DT_CHOSEN(zephyr_code_partition)), DT_NODELABEL(flash0_s))))

/* The only request the cm55 image makes of this image: stop me. */
static void cm55_event(const struct device *dev, struct ifx_core_callback *cb,
		       enum ifx_core_event event)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(cb);

	if (event == IFX_CORE_EVENT_STOP_REQUESTED) {
		k_sem_give(&stop_request);
	}
}

static struct ifx_core_callback cm55_callback = {.handler = cm55_event};

static const char *const stopped_how[] = {
	[IFX_CORE_STOPPED_ASKED] = "it asked",
	[IFX_CORE_STOPPED_TOLD] = "it was told to",
	[IFX_CORE_STOPPED_FORCED] = "it was reset",
};

int main(void)
{
	bool checked = false;
	int ret;

	LOG_INF("cm33 up (%s), board %s",
		IS_ENABLED(CONFIG_TRUSTED_EXECUTION_NONSECURE) ? "non-secure, TF-M" : "secure",
		CONFIG_BOARD_TARGET);

	if (CODE_IN_PD1) {
		ret = pm_device_runtime_get(pd1);
		LOG_INF("code runs from external flash, holding pd1 (%d)", ret);
	} else {
		LOG_INF("code does not run from external flash, pd1 is free to go off");
	}

	ifx_core_add_callback(cm55, &cm55_callback);

	while (true) {
		k_sem_reset(&stop_request);

		ret = ifx_core_start(cm55);
		if (ret < 0) {
			LOG_ERR("cm55 start failed (%d)", ret);
			return 0;
		}

		/* Once: what the device says while the cm55 runs. */
		if (!checked) {
			checked = true;
			LOG_INF("cm55 state %d, a second start gives %d",
				ifx_core_state_get(cm55),
				ifx_core_start(cm55));
		}

		if (k_sem_take(&stop_request, CM55_RUN_LIMIT) == 0) {
			LOG_INF("cm55 asked to be stopped");
		} else {
			LOG_INF("cm55 has run long enough, stopping it");
		}

		ret = ifx_core_stop(cm55, IFX_CORE_STOP_GRACEFUL, IFX_CORE_STOP_TIMEOUT_DEFAULT);
		if (ret < 0) {
			LOG_ERR("cm55 stop failed (%d)", ret);
			return 0;
		}

		LOG_INF("cm55 is off (%s), state %d, starting it again in 3 s", stopped_how[ret],
			ifx_core_state_get(cm55));
		k_sleep(CM55_RESTART_DELAY);
	}

	return 0;
}
