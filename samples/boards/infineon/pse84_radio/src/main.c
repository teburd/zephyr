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

LOG_MODULE_REGISTER(radio, LOG_LEVEL_INF);

static const struct device *const cm55 = DEVICE_DT_GET(DT_NODELABEL(cm55));
static const struct device *const pd1 = DEVICE_DT_GET(DT_NODELABEL(pd1));

/* An image that executes from external flash needs PD1 for as long as it
 * runs. With TF-M, TF-M executes from external flash as well.
 */
#define CODE_IN_PD1                                                                                \
	(IS_ENABLED(CONFIG_BUILD_WITH_TFM) ||                                                      \
	 (IS_ENABLED(CONFIG_XIP) &&                                                                \
	  DT_SAME_NODE(DT_GPARENT(DT_CHOSEN(zephyr_code_partition)), DT_NODELABEL(flash0_s))))

/* Where a radio is: in this image, in the CM55 image, or in neither */
#define WHERE(here, there) (IS_ENABLED(here) ? "cm33" : IS_ENABLED(there) ? "cm55" : "off")

int main(void)
{
	int ret;

	LOG_INF("cm33 up (%s), board %s",
		IS_ENABLED(CONFIG_TRUSTED_EXECUTION_NONSECURE) ? "non-secure, TF-M" : "secure",
		CONFIG_BOARD_TARGET);
	LOG_INF("bluetooth: %s, wifi: %s", WHERE(CONFIG_BT, CONFIG_RADIO_FWD_BT),
		WHERE(CONFIG_WIFI, CONFIG_RADIO_FWD_WIFI));

	if (CODE_IN_PD1) {
		ret = pm_device_runtime_get(pd1);
		LOG_INF("code runs from external flash, holding pd1 (%d)", ret);
	}

	ret = ifx_core_start(cm55);
	LOG_INF("cm55 start: %d", ret);

	return 0;
}
