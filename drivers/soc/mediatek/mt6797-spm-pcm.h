/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MT6797_SPM_PCM_H
#define _MT6797_SPM_PCM_H

#include <linux/types.h>

#define MT6797_PCM_MAX_CODE_BYTES 0x2000
#define MT6797_PCM_VERSION_BYTES 128
#define MT6797_PCM_VECTOR_COUNT 16

/**
 * struct mt6797_pcm_image - decoded view of a stock MT6797 PCM container
 * @code: borrowed byte view; not guaranteed to be u32 aligned
 * @code_words: number of little-endian u32 program words
 * @session: hardware session field, preserved without semantic validation
 * @replace: hardware replace field, preserved without semantic validation
 * @secondary: opaque secondary metadata; never used as a host buffer offset
 * @reserved: opaque reserved metadata, preserved for inspection
 * @vectors: decoded hardware event-vector words
 * @version: borrowed bounded NUL-terminated version in the firmware buffer
 * @version_len: bytes preceding the version terminator
 *
 * The firmware owner must keep the entire source buffer allocated and immutable
 * while this view is used. This structure neither owns nor pins that buffer.
 * Parsing establishes container bounds, not safe execution of opaque firmware.
 */
struct mt6797_pcm_image {
	const u8 *code;
	u16 code_words;
	u8 session;
	u8 replace;
	u16 secondary;
	u16 reserved;
	u32 vectors[MT6797_PCM_VECTOR_COUNT];
	const char *version;
	size_t version_len;
};

/* Leaves @image unchanged on failure. */
int mt6797_pcm_parse(const u8 *data, size_t size,
		     struct mt6797_pcm_image *image);
int mt6797_pcm_code_word(const struct mt6797_pcm_image *image,
			 size_t index, u32 *word);

#endif
