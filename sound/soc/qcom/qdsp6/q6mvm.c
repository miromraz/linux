// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold
//
// Multimode Voice Manager (MVM) APR service.

#include <linux/completion.h>
#include <linux/ctype.h>
#include <linux/device.h>
#include <linux/jiffies.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include "q6voice.h"

#define VSS_IMVM_CMD_CREATE_PASSIVE_CONTROL_SESSION	0x000110FF
#define VSS_IMVM_CMD_SET_POLICY_DUAL_CONTROL		0x00011327
#define VSS_IMVM_CMD_ATTACH_VOCPROC			0x0001123E
#define VSS_IMVM_CMD_DETACH_VOCPROC			0x0001123F
#define VSS_IMVM_CMD_START_VOICE			0x00011190
#define VSS_IMVM_CMD_STOP_VOICE				0x00011192
#define VSS_IVERSION_CMD_GET				0x00011378
#define VSS_IVERSION_RSP_GET				0x00011379

#define CVD_VERSION_MAX		31
#define CVD_TIMEOUT_MS		300

struct vss_imvm_cmd_create_control_session {
	struct apr_hdr hdr;
	char name[20];
} __packed;

struct vss_imvm_cmd_set_policy_dual_control {
	struct apr_hdr hdr;
	u8 enable;
} __packed;

struct vss_imvm_cmd_attach_vocproc {
	struct apr_hdr hdr;
	u16 handle;
} __packed;

/* One version query at a time: q6voice_service_query() serializes them. */
static DEFINE_SPINLOCK(version_lock);
static DECLARE_COMPLETION(version_reply);
static u32 version_token;
static bool version_pending;
static int version_status;
static char version[CVD_VERSION_MAX + 1];

static void q6mvm_version_callback(const struct apr_resp_pkt *data)
{
	const struct apr_hdr *hdr = &data->hdr;
	const char *payload = data->payload;
	size_t len = 0;
	int status;

	switch (hdr->opcode) {
	case APR_BASIC_RSP_RESULT:
		/* A version string comes in the dedicated reply, never here. */
		if (data->payload_size < (int)sizeof(struct aprv2_ibasic_rsp_result_t) ||
		    get_unaligned_le32(payload) != VSS_IVERSION_CMD_GET ||
		    !get_unaligned_le32(payload + sizeof(u32)))
			return;
		status = -EREMOTEIO;
		break;
	case VSS_IVERSION_RSP_GET:
		if (data->payload_size <= 0)
			return;
		len = strnlen(payload, min_t(size_t, data->payload_size, CVD_VERSION_MAX));
		status = len ? 0 : -EPROTO;
		for (size_t i = 0; i < len; i++) {
			if (!isprint(payload[i])) {
				status = -EPROTO;
				break;
			}
		}
		break;
	default:
		return;
	}

	spin_lock(&version_lock);
	if (version_pending && hdr->token == version_token) {
		if (!status) {
			memcpy(version, payload, len);
			version[len] = '\0';
		}
		version_status = status;
		version_pending = false;
		complete(&version_reply);
	}
	spin_unlock(&version_lock);
}

static int q6mvm_query_version(struct apr_device *adev, void *arg)
{
	struct apr_pkt pkt = {
		.hdr = {
			.hdr_field = APR_SEQ_CMD_HDR_FIELD,
			.pkt_size = APR_HDR_SIZE,
			.opcode = VSS_IVERSION_CMD_GET,
		},
	};
	char *buf = arg;
	int ret;

	reinit_completion(&version_reply);
	spin_lock(&version_lock);
	pkt.hdr.token = ++version_token;
	version_pending = true;
	spin_unlock(&version_lock);

	ret = apr_send_pkt(adev, &pkt);
	if (ret >= 0) {
		if (!wait_for_completion_timeout(&version_reply,
						 msecs_to_jiffies(CVD_TIMEOUT_MS)))
			ret = -ETIMEDOUT;
		else
			ret = version_status;
	}

	spin_lock(&version_lock);
	version_pending = false;
	if (!ret)
		strscpy(buf, version, CVD_VERSION_MAX + 1);
	spin_unlock(&version_lock);

	return ret;
}

/* Query the Common Voice Driver (CVD) version string, e.g. "2.3". */
int q6mvm_get_cvd_version(char *buf, size_t size)
{
	char v[CVD_VERSION_MAX + 1];
	int ret;

	ret = q6voice_service_query(Q6VOICE_SERVICE_MVM, q6mvm_query_version, v);
	if (!ret)
		strscpy(buf, v, size);

	return ret;
}

static ssize_t cvd_version_show(struct device *dev, struct device_attribute *attr,
				char *buf)
{
	char v[CVD_VERSION_MAX + 1];
	int ret;

	ret = q6mvm_get_cvd_version(v, sizeof(v));
	if (ret)
		return ret;

	return sysfs_emit(buf, "%s\n", v);
}
static DEVICE_ATTR_ADMIN_RO(cvd_version);

static struct attribute *q6mvm_attrs[] = {
	&dev_attr_cvd_version.attr,
	NULL,
};
ATTRIBUTE_GROUPS(q6mvm);

struct q6voice_session *q6mvm_session_create(enum q6voice_path_type path)
{
	struct vss_imvm_cmd_create_control_session cmd = {
		.hdr.pkt_size = sizeof(cmd),
		.hdr.opcode = VSS_IMVM_CMD_CREATE_PASSIVE_CONTROL_SESSION,
	};
	struct vss_imvm_cmd_set_policy_dual_control policy = {
		.hdr.pkt_size = sizeof(policy),
		.hdr.opcode = VSS_IMVM_CMD_SET_POLICY_DUAL_CONTROL,
		.enable = 1,
	};
	struct q6voice_session *mvm;
	int ret;

	strscpy(cmd.name, q6voice_session_name(path), sizeof(cmd.name));

	mvm = q6voice_session_create(Q6VOICE_SERVICE_MVM, path, (struct apr_pkt *)&cmd);
	if (IS_ERR(mvm))
		return mvm;

	/* Let the modem state machine start and stop the shared session. */
	ret = q6voice_session_send(mvm, (struct apr_pkt *)&policy);
	if (ret) {
		q6voice_session_release(mvm);
		return ERR_PTR(ret);
	}

	return mvm;
}

int q6mvm_attach(struct q6voice_session *mvm, struct q6voice_session *cvp, bool attach)
{
	struct vss_imvm_cmd_attach_vocproc cmd = {
		.hdr.pkt_size = sizeof(cmd),
		.hdr.opcode = attach ? VSS_IMVM_CMD_ATTACH_VOCPROC :
				       VSS_IMVM_CMD_DETACH_VOCPROC,
		.handle = cvp->handle,
	};

	return q6voice_session_send(mvm, (struct apr_pkt *)&cmd);
}

int q6mvm_start(struct q6voice_session *mvm, bool start)
{
	struct apr_pkt cmd = {
		.hdr.pkt_size = APR_HDR_SIZE,
		.hdr.opcode = start ? VSS_IMVM_CMD_START_VOICE : VSS_IMVM_CMD_STOP_VOICE,
	};

	return q6voice_session_send(mvm, &cmd);
}

static int q6mvm_callback(struct apr_device *adev, const struct apr_resp_pkt *data)
{
	/* Port 0 carries session-less queries. */
	if (!data->hdr.dest_port) {
		q6mvm_version_callback(data);
		return 0;
	}

	return q6voice_service_callback(adev, data);
}

static int q6mvm_probe(struct apr_device *adev)
{
	int ret;

	ret = q6voice_service_probe(adev, Q6VOICE_SERVICE_MVM);
	if (ret)
		return ret;

	/* The voice front end DAIs. */
	ret = devm_of_platform_populate(&adev->dev);
	if (ret)
		q6voice_service_remove(adev);

	return ret;
}

static const struct of_device_id q6mvm_match[] = {
	{ .compatible = "qcom,q6mvm" },
	{ }
};
MODULE_DEVICE_TABLE(of, q6mvm_match);

struct apr_driver q6mvm_driver = {
	.probe = q6mvm_probe,
	.remove = q6voice_service_remove,
	.callback = q6mvm_callback,
	.driver = {
		.name = "qcom-q6mvm",
		.of_match_table = q6mvm_match,
		.dev_groups = q6mvm_groups,
	},
};
