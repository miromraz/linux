// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold
//
// Core Voice Processor (CVP) APR service: the vocproc between the AFE ports
// and the modem voice stream.

#include <linux/of.h>
#include <linux/string.h>
#include "q6afe.h"
#include "q6dsp-common.h"
#include "q6voice.h"

#define VSS_IVOCPROC_DIRECTION_RX_TX			2
#define VSS_IVOCPROC_PORT_ID_NONE			0xFFFF
#define VSS_IVOCPROC_TOPOLOGY_ID_NONE			0x00010F70
#define VSS_IVOCPROC_TOPOLOGY_ID_RX_DEFAULT		0x00010F77
#define VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING		0x00010F7C
#define VSS_ICOMMON_CAL_NETWORK_ID_NONE			0x0001135E

#define VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V2	0x000112BF
#define VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V3	0x00013169
#define VSS_IVOCPROC_CMD_TOPOLOGY_COMMIT		0x00013198
#define VSS_IVOCPROC_CMD_ENABLE				0x000100C6
#define VSS_IVOCPROC_CMD_DISABLE			0x000110E1
#define VSS_ICOMMON_CMD_SET_PARAM_V2			0x0001133D

#define VSS_MODULE_CVD_GENERIC				0x0001316E
#define VSS_PARAM_VOCPROC_TX_CHANNEL_INFO		0x0001328E
#define VSS_PARAM_VOCPROC_RX_CHANNEL_INFO		0x0001328F
#define VSS_PARAM_VOCPROC_EC_REF_CHANNEL_INFO		0x00013290
#define VSS_PARAM_TX_PORT_ENDPOINT_MEDIA_INFO		0x00013253
#define VSS_PARAM_RX_PORT_ENDPOINT_MEDIA_INFO		0x00013254

#define VSS_NUM_CHANNELS_MAX		32

/* The board's AFE port format, as set by the sm8250 machine driver fixup. */
#define Q6CVP_CHANNELS			2
#define Q6CVP_BITS_PER_SAMPLE		16
#define Q6CVP_SAMPLE_RATE		48000

/* V2 and V3 share this layout; only the opcode differs. */
struct vss_ivocproc_cmd_create_full_control_session {
	struct apr_hdr hdr;
	u16 direction;
	u16 tx_port_id;
	u32 tx_topology_id;
	u16 rx_port_id;
	u32 rx_topology_id;
	u32 profile_id;
	u32 vocproc_mode;
	u16 ec_ref_port_id;
	char name[20];
} __packed;

struct vss_param_endpoint_media_format_info {
	u32 port_id;
	u16 num_channels;
	u16 bits_per_sample;
	u32 sample_rate;
	u8 channel_mapping[VSS_NUM_CHANNELS_MAX];
} __packed;

struct vss_param_vocproc_dev_channel_info {
	u32 num_channels;
	u32 bits_per_sample;
	u8 channel_mapping[VSS_NUM_CHANNELS_MAX];
} __packed;

struct vss_icommon_param_hdr {
	u32 module_id;
	u32 param_id;
	u16 param_size;
	u16 reserved;
} __packed;

struct vss_icommon_cmd_set_param_v2 {
	struct apr_hdr hdr;
	u32 mem_handle;
	u64 mem_address;
	u32 mem_size;
	struct vss_icommon_param_hdr param;
	union {
		struct vss_param_endpoint_media_format_info media_format;
		struct vss_param_vocproc_dev_channel_info channel_info;
	};
} __packed;

static int q6cvp_set_param(struct q6voice_session *cvp, struct vss_icommon_cmd_set_param_v2 *cmd,
			   u32 param_id, u16 param_size)
{
	cmd->hdr.pkt_size = offsetof(struct vss_icommon_cmd_set_param_v2, param) +
			    sizeof(cmd->param) + param_size;
	cmd->hdr.opcode = VSS_ICOMMON_CMD_SET_PARAM_V2;
	/* In-band parameter data: no memory map handle or address. */
	cmd->mem_size = sizeof(cmd->param) + param_size;
	cmd->param.module_id = VSS_MODULE_CVD_GENERIC;
	cmd->param.param_id = param_id;
	cmd->param.param_size = param_size;

	return q6voice_session_send(cvp, (struct apr_pkt *)cmd);
}

static int q6cvp_send_channel_info(struct q6voice_session *cvp, u32 param_id)
{
	struct vss_icommon_cmd_set_param_v2 cmd = {};
	struct vss_param_vocproc_dev_channel_info *info = &cmd.channel_info;
	int ret;

	info->num_channels = Q6CVP_CHANNELS;
	info->bits_per_sample = Q6CVP_BITS_PER_SAMPLE;
	ret = q6dsp_map_channels(info->channel_mapping, Q6CVP_CHANNELS);
	if (ret)
		return ret;

	return q6cvp_set_param(cvp, &cmd, param_id, sizeof(*info));
}

static int q6cvp_send_media_format(struct q6voice_session *cvp, u16 port_id, bool tx)
{
	struct vss_icommon_cmd_set_param_v2 cmd = {};
	struct vss_param_endpoint_media_format_info *info = &cmd.media_format;
	int ret;

	info->port_id = port_id;
	info->num_channels = Q6CVP_CHANNELS;
	info->bits_per_sample = Q6CVP_BITS_PER_SAMPLE;
	info->sample_rate = Q6CVP_SAMPLE_RATE;
	ret = q6dsp_map_channels(info->channel_mapping, Q6CVP_CHANNELS);
	if (ret)
		return ret;

	return q6cvp_set_param(cvp, &cmd, tx ? VSS_PARAM_TX_PORT_ENDPOINT_MEDIA_INFO :
					       VSS_PARAM_RX_PORT_ENDPOINT_MEDIA_INFO,
			       sizeof(*info));
}

static int q6cvp_topology_commit(struct q6voice_session *cvp)
{
	struct apr_pkt cmd = {
		.hdr.pkt_size = APR_HDR_SIZE,
		.hdr.opcode = VSS_IVOCPROC_CMD_TOPOLOGY_COMMIT,
	};

	return q6voice_session_send(cvp, &cmd);
}

/*
 * Create the vocproc on the AFE DAIs @tx_port and @rx_port. Without
 * calibration data the topologies are the vendor driver's defaults.
 */
struct q6voice_session *q6cvp_session_create(enum q6voice_path_type path,
					     unsigned int cvd, int tx_port, int rx_port)
{
	struct vss_ivocproc_cmd_create_full_control_session cmd = {
		.hdr.pkt_size = sizeof(cmd),
		.hdr.opcode = cvd >= Q6VOICE_CVD(2, 2) ?
			      VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V3 :
			      VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V2,
		.direction = VSS_IVOCPROC_DIRECTION_RX_TX,
		.tx_topology_id = VSS_IVOCPROC_TOPOLOGY_ID_NONE,
		.rx_topology_id = VSS_IVOCPROC_TOPOLOGY_ID_RX_DEFAULT,
		.profile_id = VSS_ICOMMON_CAL_NETWORK_ID_NONE,
		.vocproc_mode = VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING,
		.ec_ref_port_id = VSS_IVOCPROC_PORT_ID_NONE,
	};
	struct q6voice_session *cvp;
	int tx_id, rx_id, ret;

	tx_id = q6afe_get_port_id(tx_port);
	rx_id = q6afe_get_port_id(rx_port);
	if (tx_id < 0 || rx_id < 0)
		return ERR_PTR(-EINVAL);

	cmd.tx_port_id = tx_id;
	cmd.rx_port_id = rx_id;
	strscpy(cmd.name, q6voice_session_name(path), sizeof(cmd.name));

	cvp = q6voice_session_create(Q6VOICE_SERVICE_CVP, path, (struct apr_pkt *)&cmd);
	if (IS_ERR(cvp) || cvd < Q6VOICE_CVD(2, 2))
		return cvp;

	/*
	 * The V3 vocproc takes its device format before the topology commit;
	 * the echo reference has the RX device format.
	 */
	ret = q6cvp_send_channel_info(cvp, VSS_PARAM_VOCPROC_RX_CHANNEL_INFO);
	if (!ret)
		ret = q6cvp_send_channel_info(cvp, VSS_PARAM_VOCPROC_TX_CHANNEL_INFO);
	if (!ret)
		ret = q6cvp_send_channel_info(cvp, VSS_PARAM_VOCPROC_EC_REF_CHANNEL_INFO);
	if (!ret && cvd >= Q6VOICE_CVD(2, 3))
		ret = q6cvp_send_media_format(cvp, rx_id, false);
	if (!ret && cvd >= Q6VOICE_CVD(2, 3))
		ret = q6cvp_send_media_format(cvp, tx_id, true);
	if (!ret)
		ret = q6cvp_topology_commit(cvp);
	if (ret) {
		q6voice_session_release(cvp);
		return ERR_PTR(ret);
	}

	return cvp;
}

int q6cvp_enable(struct q6voice_session *cvp, bool enable)
{
	struct apr_pkt cmd = {
		.hdr.pkt_size = APR_HDR_SIZE,
		.hdr.opcode = enable ? VSS_IVOCPROC_CMD_ENABLE : VSS_IVOCPROC_CMD_DISABLE,
	};

	return q6voice_session_send(cvp, &cmd);
}

static int q6cvp_probe(struct apr_device *adev)
{
	return q6voice_service_probe(adev, Q6VOICE_SERVICE_CVP);
}

static const struct of_device_id q6cvp_match[] = {
	{ .compatible = "qcom,q6cvp" },
	{ }
};
MODULE_DEVICE_TABLE(of, q6cvp_match);

struct apr_driver q6cvp_driver = {
	.probe = q6cvp_probe,
	.remove = q6voice_service_remove,
	.callback = q6voice_service_callback,
	.driver = {
		.name = "qcom-q6cvp",
		.of_match_table = q6cvp_match,
	},
};
