/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <infineon_pse84_cm55.h>

LOG_MODULE_REGISTER(radio, LOG_LEVEL_INF);

int main(void)
{
	LOG_INF("cm55 up, boot %u, board %s", ifx_cm55_agent_boot_count(), CONFIG_BOARD_TARGET);
	LOG_INF("bluetooth: %s, wifi: %s", IS_ENABLED(CONFIG_BT) ? "here" : "not here",
		IS_ENABLED(CONFIG_WIFI) ? "here" : "not here");

	return 0;
}
