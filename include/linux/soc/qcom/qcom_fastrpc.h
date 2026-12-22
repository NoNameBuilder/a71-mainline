/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_SOC_QCOM_FASTRPC_H
#define _LINUX_SOC_QCOM_FASTRPC_H

#include <linux/types.h>
#include <uapi/misc/fastrpc.h>

struct device;
struct qcom_fastrpc_client;

/*
 * Kernel FastRPC client (GAP-1): driver-lifetime handle over one
 * session from the FASTRPC_MAX_SESSIONS pool in drivers/misc/fastrpc.c.
 * @dev for alloc must be a child device of the FastRPC rpmsg device
 * (e.g. the qcom,adsp-sensors platform device): its parent drvdata
 * holds the channel ctx, same lookup as fastrpc_cb_probe.
 *
 * No SNS handle/method constants live here (GAP-2): invoke() takes a
 * caller-supplied handle/sc/args and always sends kernel=true.
 */
struct qcom_fastrpc_client *qcom_fastrpc_client_alloc(struct device *dev);
void qcom_fastrpc_client_free(struct qcom_fastrpc_client *client);
int qcom_fastrpc_client_attach_sns(struct qcom_fastrpc_client *client);
int qcom_fastrpc_client_detach(struct qcom_fastrpc_client *client);
int qcom_fastrpc_client_invoke(struct qcom_fastrpc_client *client, u32 handle,
			       u32 sc, struct fastrpc_invoke_args *args);

#endif /* _LINUX_SOC_QCOM_FASTRPC_H */
