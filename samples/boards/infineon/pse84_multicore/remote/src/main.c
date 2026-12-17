/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/drivers/gpio.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/logging/log_ctrl.h>

#include <infineon_pse84_cm55.h>

LOG_MODULE_REGISTER(multicore, LOG_LEVEL_INF);

#define RUN_COUNT 3

/* A peripheral of this image's own: the CM33 image hands its GPIO port over. */
static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(DT_ALIAS(remote_led), gpios);

/* Let the log reach the cm33 before the core goes away. */
static void flush_log(void)
{
	for (int i = 0; log_data_pending() && (i < 20); i++) {
		k_sleep(K_MSEC(10));
	}
	k_sleep(K_MSEC(100));
}

int main(void)
{
	uint32_t boot = ifx_cm55_agent_boot_count();

	LOG_INF("cm55 up, boot %u, board %s", boot, CONFIG_BOARD_TARGET);
	ifx_cm55_agent_set_quiesce_cb(flush_log);

	if (!gpio_is_ready_dt(&led) ||
	    (gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE | GPIO_INPUT) < 0)) {
		LOG_ERR("led not usable");
	}

	for (uint32_t n = 0; n < RUN_COUNT; n++) {
		k_sleep(K_SECONDS(1));
		(void)gpio_pin_toggle_dt(&led);
		LOG_INF("cm55 alive %u, led %d", n, gpio_pin_get_dt(&led));
	}

	/* Three ways for this core to end, in turn, to show each path of the
	 * CM33 image.
	 */
	switch (boot % 3U) {
	case 1U:
		LOG_INF("work done, asking to be stopped");
		(void)ifx_cm55_agent_request_stop();
		LOG_ERR("the owner did not agree to the stop");
		break;
	case 2U:
		LOG_INF("carrying on until told to stop");
		break;
	default:
		LOG_INF("hanging with interrupts off");
		flush_log();
		(void)irq_lock();
		for (;;) {
		}
	}

	for (;;) {
		k_sleep(K_SECONDS(1));
		LOG_INF("cm55 still working");
	}
}
