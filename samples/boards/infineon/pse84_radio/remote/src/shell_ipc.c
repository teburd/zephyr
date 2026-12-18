/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* A shell of this image with no terminal of its own: its input and output
 * are an endpoint of the link to the CM33 image, which has the console.
 */

#include <zephyr/device.h>
#include <zephyr/init.h>
#include <zephyr/ipc/ipc_service.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/ring_buffer.h>

/* Less than a block of the link, so that a write is one message */
#define TX_CHUNK 128

RING_BUF_DECLARE(in_ring, 256);

static struct ipc_ept ept;
static bool bound;
static shell_transport_handler_t handler;
static void *handler_ctx;

static void ept_bound(void *priv)
{
	ARG_UNUSED(priv);
	bound = true;
}

static void ept_recv(const void *data, size_t len, void *priv)
{
	ARG_UNUSED(priv);
	(void)ring_buf_put(&in_ring, data, len);

	if (handler != NULL) {
		handler(SHELL_TRANSPORT_EVT_RX_RDY, handler_ctx);
	}
}

static struct ipc_ept_cfg ept_cfg = {
	.name = "shell",
	.cb = {
		.bound = ept_bound,
		.received = ept_recv,
	},
};

static int transport_init(const struct shell_transport *transport, const void *config,
			  shell_transport_handler_t evt_handler, void *context)
{
	ARG_UNUSED(transport);
	ARG_UNUSED(config);
	handler = evt_handler;
	handler_ctx = context;

	return 0;
}

static int transport_uninit(const struct shell_transport *transport)
{
	ARG_UNUSED(transport);

	return 0;
}

static int transport_enable(const struct shell_transport *transport, bool blocking)
{
	ARG_UNUSED(transport);
	ARG_UNUSED(blocking);

	return 0;
}

static int transport_write(const struct shell_transport *transport, const void *data,
			   size_t length, size_t *cnt)
{
	size_t n = MIN(length, TX_CHUNK);

	ARG_UNUSED(transport);

	/* What is printed before the CM33 image listens is lost. A full link
	 * is waited for, briefly.
	 */
	if (bound) {
		for (int i = 0; i < 50; i++) {
			if (ipc_service_send(&ept, data, n) >= 0) {
				break;
			}
			k_msleep(2);
		}
	}

	*cnt = n;
	handler(SHELL_TRANSPORT_EVT_TX_RDY, handler_ctx);

	return 0;
}

static int transport_read(const struct shell_transport *transport, void *data, size_t length,
			  size_t *cnt)
{
	ARG_UNUSED(transport);
	*cnt = ring_buf_get(&in_ring, data, length);

	return 0;
}

static const struct shell_transport_api transport_api = {
	.init = transport_init,
	.uninit = transport_uninit,
	.enable = transport_enable,
	.write = transport_write,
	.read = transport_read,
};

static struct shell_transport shell_transport_ipc = {
	.api = &transport_api,
};

SHELL_DEFINE(shell_ipc, "", &shell_transport_ipc, 0, 0, SHELL_FLAG_OLF_CRLF);

static int shell_ipc_init(void)
{
	const struct device *ipc = DEVICE_DT_GET(DT_NODELABEL(ipc0));
	struct shell_backend_config_flags flags = SHELL_DEFAULT_BACKEND_CONFIG_FLAGS;
	int ret;

	ret = ipc_service_open_instance(ipc);
	if ((ret < 0) && (ret != -EALREADY)) {
		return ret;
	}

	ret = ipc_service_register_endpoint(ipc, &ept, &ept_cfg);
	if (ret < 0) {
		return ret;
	}

	/* The CM33 image's shell is the terminal: no echo, no escape codes. */
	flags.echo = 0;
	flags.use_vt100 = 0;
	flags.use_colors = 0;

	return shell_init(&shell_ipc, NULL, flags, false, 0);
}

SYS_INIT(shell_ipc_init, APPLICATION, 90);
