/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MT6797 SCP firmware image helpers.  Shared by the driver and its KUnit
 * tests; this is not a userspace ABI header.
 */
#ifndef _MTK_MT6797_SCP_INTERNAL_H
#define _MTK_MT6797_SCP_INTERNAL_H

#include <linux/firmware.h>
#include <linux/types.h>

#define MT6797_SCP_FW_HEADER_SIZE	512
#define MT6797_SCP_FW_HEADER_NAME_SIZE	32
#define MT6797_SCP_FW_MAGIC		0x58881688

#define MT6797_SCP_LOADER_NAME		"tinysys-loader-CM4_A"
#define MT6797_SCP_FIRMWARE_NAME	"tinysys-scp-CM4_A"

struct mt6797_scp_fw_part {
	const u8 *data;
	u32 size;
};

struct mt6797_scp_fw_image {
	struct mt6797_scp_fw_part loader;
	struct mt6797_scp_fw_part firmware;
};

int mt6797_scp_fw_parse(const struct firmware *fw,
			struct mt6797_scp_fw_image *image);

#endif /* _MTK_MT6797_SCP_INTERNAL_H */
