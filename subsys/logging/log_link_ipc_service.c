/*
 * Copyright (c) 2021 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/ipc/ipc_service.h>
#include <zephyr/logging/log_link.h>
#include <zephyr/logging/log_multidomain_helper.h>
#include <zephyr/logging/log_core.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(link_ipc);

#if DT_HAS_CHOSEN(zephyr_log_ipc)
#define IPC_NODE DT_CHOSEN(zephyr_log_ipc)
#elif DT_NUM_INST_STATUS_OKAY(zephyr_ipc_icbmsg) == 1
#define IPC_NODE DT_COMPAT_GET_ANY_STATUS_OKAY(zephyr_ipc_icbmsg)
#elif DT_NUM_INST_STATUS_OKAY(zephyr_ipc_icmsg) == 1
#define IPC_NODE DT_COMPAT_GET_ANY_STATUS_OKAY(zephyr_ipc_icmsg)
#elif DT_NUM_INST_STATUS_OKAY(zephyr_ipc_openamp_static_vrings) == 1
#define IPC_NODE DT_COMPAT_GET_ANY_STATUS_OKAY(zephyr_ipc_openamp_static_vrings)
#else
#error "No IPC node found"
#endif

struct log_link_ipc_service {
	struct ipc_ept ept;
	struct log_multidomain_link link_remote;
	struct k_work rebind_work;
	struct k_work restarted_work;
	bool started;
};

static struct ipc_ept_cfg ept_cfg;

/* The remote went away. Register the endpoint again so that it is bound
 * once the remote is back.
 */
static void rebind_work_handler(struct k_work *work)
{
	struct log_link_ipc_service *link_ipc_service =
		CONTAINER_OF(work, struct log_link_ipc_service, rebind_work);

	(void)ipc_service_register_endpoint(DEVICE_DT_GET(IPC_NODE), &link_ipc_service->ept,
					    &ept_cfg);
}

static void restarted_work_handler(struct k_work *work)
{
	struct log_link_ipc_service *link_ipc_service =
		CONTAINER_OF(work, struct log_link_ipc_service, restarted_work);

	(void)log_multidomain_link_on_restarted(&link_ipc_service->link_remote);
}

static void bound_cb(void *priv)
{
	struct log_multidomain_link *link_remote = priv;
	struct log_link_ipc_service *link_ipc_service =
		CONTAINER_OF(link_remote, struct log_link_ipc_service, link_remote);

	if (link_ipc_service->started) {
		k_work_submit(&link_ipc_service->restarted_work);
		return;
	}

	link_ipc_service->started = true;
	log_multidomain_link_on_started(link_remote, 0);
}

static void unbound_cb(void *priv)
{
	struct log_multidomain_link *link_remote = priv;
	struct log_link_ipc_service *link_ipc_service =
		CONTAINER_OF(link_remote, struct log_link_ipc_service, link_remote);

	k_work_submit(&link_ipc_service->rebind_work);
}

static void error_cb(const char *message, void *priv)
{
	struct log_multidomain_link *link_remote = priv;

	log_multidomain_link_on_error(link_remote, -EIO);
}

static void recv_cb(const void *data, size_t len, void *priv)
{
	struct log_multidomain_link *link_remote = priv;

	log_multidomain_link_on_recv_cb(link_remote, data, len);
}

static int link_ipc_service_send(struct log_multidomain_link *link_remote,
				 void *data, size_t len)
{
	struct log_link_ipc_service *link_ipc_service =
		CONTAINER_OF(link_remote, struct log_link_ipc_service, link_remote);

	return ipc_service_send(&link_ipc_service->ept, data, len);
}

static int link_ipc_service_init(struct log_multidomain_link *link_remote)
{
	struct log_link_ipc_service *link_ipc_service =
		CONTAINER_OF(link_remote, struct log_link_ipc_service, link_remote);
	const struct device *ipc_instance = DEVICE_DT_GET(IPC_NODE);
	int err;

	ept_cfg.name = "logging";
	ept_cfg.prio = 0;
	ept_cfg.cb.bound = bound_cb;
	ept_cfg.cb.unbound = unbound_cb;
	ept_cfg.cb.received = recv_cb;
	ept_cfg.cb.error = error_cb;
	ept_cfg.priv = (void *)link_remote;

	k_work_init(&link_ipc_service->rebind_work, rebind_work_handler);
	k_work_init(&link_ipc_service->restarted_work, restarted_work_handler);
	err = ipc_service_open_instance(ipc_instance);
	if (err < 0 && err != -EALREADY) {
		__ASSERT(0, "ipc_service_open_instance() failure (err:%d)\n", err);
		return err;
	}

	err = ipc_service_register_endpoint(ipc_instance, &link_ipc_service->ept, &ept_cfg);

	return err;
}

struct log_multidomain_link_transport_api log_link_ipc_service_transport_api = {
	.init = link_ipc_service_init,
	.send = link_ipc_service_send
};

static struct log_link_ipc_service link_ipc_service_data = {
	.link_remote = {
		.transport_api = &log_link_ipc_service_transport_api
	}
};

LOG_LINK_DEF(link_ipc_service, log_multidomain_link_api,
	     CONFIG_LOG_LINK_IPC_SERVICE_BUFFER_SIZE,
	     &link_ipc_service_data.link_remote);

const struct log_link *log_link_ipc_get_link(void)
{
	return &link_ipc_service;
}
