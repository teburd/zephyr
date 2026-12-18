/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* Shell commands of the CM55 image, typed on this image's console. A line is
 * sent to the CM55 image's shell over an endpoint of the link between the
 * two, and what that shell prints comes back the same way.
 */

#include <string.h>

#include <zephyr/device.h>
#include <zephyr/ipc/ipc_service.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include <zephyr/shell/shell_uart.h>
#include <zephyr/sys/ring_buffer.h>

#define LINE_MAX_LEN 192

RING_BUF_DECLARE(out_ring, 2048);

static struct ipc_ept ept;
static bool bound;

static void print_out(struct k_work *work)
{
	static char line[LINE_MAX_LEN];
	static size_t len;
	const struct shell *sh = shell_backend_uart_get_ptr();
	uint8_t c;

	ARG_UNUSED(work);

	while (ring_buf_get(&out_ring, &c, 1) == 1) {
		if (c == '\r') {
			continue;
		}

		if ((c == '\n') || (len == (sizeof(line) - 1))) {
			line[len] = '\0';
			len = 0;
			shell_fprintf(sh, SHELL_NORMAL, "[cm55] %s\n", line);
			if (c == '\n') {
				continue;
			}
		}

		line[len++] = c;
	}
}

static K_WORK_DEFINE(out_work, print_out);

static void ept_bound(void *priv)
{
	ARG_UNUSED(priv);
	bound = true;
}

static void ept_recv(const void *data, size_t len, void *priv)
{
	ARG_UNUSED(priv);
	(void)ring_buf_put(&out_ring, data, len);
	(void)k_work_submit(&out_work);
}

static struct ipc_ept_cfg ept_cfg = {
	.name = "shell",
	.cb = {
		.bound = ept_bound,
		.received = ept_recv,
	},
};

/* Send the command line, the forwarded command's own name included when
 * skip is 0.
 */
static int forward(const struct shell *sh, size_t argc, char **argv, size_t skip)
{
	char line[LINE_MAX_LEN];
	size_t len = 0;
	int ret;

	if (!bound) {
		shell_error(sh, "the cm55 shell is not there");
		return -ENOTCONN;
	}

	for (size_t i = skip; i < argc; i++) {
		size_t n = strlen(argv[i]);

		if ((len + n + 2) > sizeof(line)) {
			shell_error(sh, "line too long");
			return -ENOSPC;
		}

		memcpy(&line[len], argv[i], n);
		len += n;
		line[len++] = (i == (argc - 1)) ? '\r' : ' ';
	}

	ret = ipc_service_send(&ept, line, len);

	return (ret < 0) ? ret : 0;
}

static int cmd_named(const struct shell *sh, size_t argc, char **argv)
{
	return forward(sh, argc, argv, 0);
}

static int cmd_cm55(const struct shell *sh, size_t argc, char **argv)
{
	return forward(sh, argc, argv, 1);
}

SHELL_CMD_ARG_REGISTER(cm55, NULL, "Run a shell command on the cm55: cm55 <command...>", cmd_cm55,
		       2, 24);

#ifdef CONFIG_RADIO_FWD_BT
SHELL_CMD_ARG_REGISTER(bt, NULL, "Bluetooth commands, run on the cm55", cmd_named, 1, 24);
#endif

#ifdef CONFIG_RADIO_FWD_WIFI
SHELL_CMD_ARG_REGISTER(wifi, NULL, "Wi-Fi commands, run on the cm55", cmd_named, 1, 24);
#endif

static int shell_fwd_init(void)
{
	const struct device *ipc = DEVICE_DT_GET(DT_NODELABEL(ipc0));
	int ret;

	ret = ipc_service_open_instance(ipc);
	if ((ret < 0) && (ret != -EALREADY)) {
		return ret;
	}

	return ipc_service_register_endpoint(ipc, &ept, &ept_cfg);
}

SYS_INIT(shell_fwd_init, APPLICATION, 90);
