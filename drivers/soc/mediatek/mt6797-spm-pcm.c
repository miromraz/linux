// SPDX-License-Identifier: GPL-2.0-only
/*
 * Parser for the MT6797 SPM PCM firmware container. The layout follows the
 * vendor 3.18 loader (drivers/misc/mediatek/base/power/spm_v2/mt_spm.c:960-995)
 * and its struct pcm_desc (include/spm_v2/mt_spm_internal.h:138):
 *
 *   le16 code_words
 *   le32 code[code_words]          PCM program, at most 8 KiB (IM size)
 *   le16 size                      must equal code_words
 *   u8   session, replace
 *   le16 secondary, reserved       opaque, never used as offsets
 *   le32 vector[16]                PCM event vectors
 *   char version[]                 NUL terminated, at most 128 bytes
 *
 * All fields are decoded with explicit little-endian accessors; the
 * descriptor is never cast to a native structure.
 */
#include <linux/errno.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "mt6797-spm-pcm.h"

#define MT6797_PCM_COUNT_BYTES 2
#define MT6797_PCM_DESC_BYTES 72
#define MT6797_PCM_VECTOR_OFFSET 8

int mt6797_pcm_parse(const u8 *data, size_t size,
		     struct mt6797_pcm_image *image)
{
	struct mt6797_pcm_image parsed = {};
	const u8 *desc, *version, *end;
	size_t code_bytes, version_bytes;
	unsigned int i;

	if (!data || !image)
		return -EINVAL;
	if (size < MT6797_PCM_COUNT_BYTES)
		return -EINVAL;

	parsed.code_words = get_unaligned_le16(data);
	if (!parsed.code_words ||
	    parsed.code_words > MT6797_PCM_MAX_CODE_BYTES / sizeof(u32))
		return -EINVAL;

	/* The word-count bound above makes the multiplication nonoverflowing. */
	code_bytes = (size_t)parsed.code_words * sizeof(u32);
	if (size - MT6797_PCM_COUNT_BYTES < code_bytes)
		return -EINVAL;
	if (size - MT6797_PCM_COUNT_BYTES - code_bytes < MT6797_PCM_DESC_BYTES)
		return -EINVAL;

	parsed.code = data + MT6797_PCM_COUNT_BYTES;
	desc = parsed.code + code_bytes;
	if (get_unaligned_le16(desc) != parsed.code_words)
		return -EINVAL;

	parsed.session = desc[2];
	parsed.replace = desc[3];
	parsed.secondary = get_unaligned_le16(desc + 4);
	parsed.reserved = get_unaligned_le16(desc + 6);
	for (i = 0; i < MT6797_PCM_VECTOR_COUNT; i++)
		parsed.vectors[i] = get_unaligned_le32(desc +
						   MT6797_PCM_VECTOR_OFFSET +
						   i * sizeof(u32));

	version = desc + MT6797_PCM_DESC_BYTES;
	version_bytes = size - MT6797_PCM_COUNT_BYTES - code_bytes -
			MT6797_PCM_DESC_BYTES;
	if (version_bytes > MT6797_PCM_VERSION_BYTES)
		version_bytes = MT6797_PCM_VERSION_BYTES;
	end = memchr(version, '\0', version_bytes);
	if (!end)
		return -EINVAL;

	parsed.version = (const char *)version;
	parsed.version_len = end - version;
	*image = parsed;

	return 0;
}

int mt6797_pcm_code_word(const struct mt6797_pcm_image *image,
			 size_t index, u32 *word)
{
	if (!image || !image->code || !word || index >= image->code_words)
		return -EINVAL;

	*word = get_unaligned_le32(image->code + index * sizeof(u32));

	return 0;
}
