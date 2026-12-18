// SPDX-License-Identifier: GPL-2.0
/* MT6797 two-section SCP partition-image parser. */

#include <linux/firmware.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "mtk_mt6797_scp.h"

int mt6797_scp_fw_parse(const struct firmware *fw,
			struct mt6797_scp_fw_image *image)
{
	static const char * const names[] = {
		MT6797_SCP_LOADER_NAME,
		MT6797_SCP_FIRMWARE_NAME,
	};
	struct mt6797_scp_fw_part *parts[2];
	size_t offset = 0;
	unsigned int i;

	if (!fw || !image)
		return -EINVAL;

	memset(image, 0, sizeof(*image));
	parts[0] = &image->loader;
	parts[1] = &image->firmware;

	for (i = 0; i < ARRAY_SIZE(names); i++) {
		const u8 *header;
		u32 magic, size;

		if (offset > fw->size || fw->size - offset < MT6797_SCP_FW_HEADER_SIZE)
			return -EINVAL;

		header = fw->data + offset;
		magic = get_unaligned_le32(header);
		size = get_unaligned_le32(header + 4);
		if (magic != MT6797_SCP_FW_MAGIC || !size)
			return -EINVAL;
		if (!memchr(header + 8, '\0', MT6797_SCP_FW_HEADER_NAME_SIZE) ||
		    strcmp((const char *)header + 8, names[i]))
			return -EINVAL;

		offset += MT6797_SCP_FW_HEADER_SIZE;
		if (offset > fw->size || size > fw->size - offset)
			return -EINVAL;
		/* The loader embeds a two-word boot descriptor immediately after
		 * the loader.  Reject an unaligned placement before touching TCM.
		 */
		if (i == 0 && !IS_ALIGNED(size, sizeof(u32)))
			return -EINVAL;

		parts[i]->data = fw->data + offset;
		parts[i]->size = size;
		offset = ALIGN(offset + size, MT6797_SCP_FW_HEADER_SIZE);
	}

	return 0;
}
