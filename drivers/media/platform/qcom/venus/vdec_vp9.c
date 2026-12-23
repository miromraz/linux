// SPDX-License-Identifier: GPL-2.0-only
/*
 * Frame sizes from the uncompressed headers of a VP9 stream
 *
 * Section numbers refer to the "VP9 Bitstream & Decoding Process
 * Specification", version 0.6.
 */
#include <linux/array_size.h>
#include <linux/bits.h>
#include <linux/types.h>

#include "vdec_vp9.h"

#define VP9_FRAME_MARKER	2
#define VP9_SYNC_CODE		0x498342
#define VP9_CS_RGB		7

struct vp9_bits {
	const u8 *data;
	size_t size;
	size_t pos;
};

/* Bits after the end of the data read as 0 and leave pos behind the end. */
static u32 vp9_read(struct vp9_bits *b, unsigned int num)
{
	u32 val = 0;

	for (; num; num--, b->pos++) {
		val <<= 1;
		if (b->pos / 8 < b->size)
			val |= b->data[b->pos / 8] >> (7 - b->pos % 8) & 1;
	}

	return val;
}

static struct vdec_vp9_size vp9_read_size(struct vp9_bits *b)
{
	struct vdec_vp9_size size;

	size.width = vp9_read(b, 16) + 1;
	size.height = vp9_read(b, 16) + 1;

	return size;
}

/* color_config(), 6.2.2 */
static void vp9_skip_color_config(struct vp9_bits *b, unsigned int profile)
{
	if (profile >= 2)
		vp9_read(b, 1);		/* ten_or_twelve_bit */

	if (vp9_read(b, 3) != VP9_CS_RGB) {
		vp9_read(b, 1);		/* color_range */
		if (profile & 1)
			vp9_read(b, 3);	/* subsampling, reserved_zero */
	} else if (profile & 1) {
		vp9_read(b, 1);		/* reserved_zero */
	}
}

/*
 * uncompressed_header(), 6.2. Returns true for a shown inter frame that fits in
 * the sequence.
 */
static bool vp9_parse_frame(struct vdec_vp9 *vp9, const u8 *data, size_t size)
{
	struct vp9_bits b = { .data = data, .size = size };
	bool key, show, error_res, intra_only = false;
	struct vdec_vp9_size frame = {};
	unsigned int profile, i;
	u32 refresh = 0xff;
	u32 ref[3];

	if (vp9_read(&b, 2) != VP9_FRAME_MARKER)
		return false;

	profile = vp9_read(&b, 1);
	profile |= vp9_read(&b, 1) << 1;
	if (profile == 3)
		vp9_read(&b, 1);	/* reserved_zero */

	if (vp9_read(&b, 1))		/* show_existing_frame */
		return false;

	key = !vp9_read(&b, 1);
	show = vp9_read(&b, 1);
	error_res = vp9_read(&b, 1);

	if (!key) {
		if (!show)
			intra_only = vp9_read(&b, 1);
		if (!error_res)
			vp9_read(&b, 2);	/* reset_frame_context */
	}

	if (key || intra_only) {
		if (vp9_read(&b, 24) != VP9_SYNC_CODE)
			return false;
		if (key || profile > 0)
			vp9_skip_color_config(&b, profile);
		if (intra_only)
			refresh = vp9_read(&b, 8);
		frame = vp9_read_size(&b);
	} else {
		refresh = vp9_read(&b, 8);
		for (i = 0; i < ARRAY_SIZE(ref); i++) {
			ref[i] = vp9_read(&b, 3);
			vp9_read(&b, 1);	/* ref_frame_sign_bias */
		}

		/* frame_size_with_refs(), 6.2.5 */
		for (i = 0; i < ARRAY_SIZE(ref); i++) {
			if (vp9_read(&b, 1)) {
				frame = vp9->ref[ref[i]];
				break;
			}
		}
		if (i == ARRAY_SIZE(ref))
			frame = vp9_read_size(&b);
	}

	/* Truncated, or a reference that was never decoded */
	if (b.pos > size * 8 || !frame.width)
		return false;

	for (i = 0; i < VDEC_VP9_NUM_REFS; i++)
		if (refresh & BIT(i))
			vp9->ref[i] = frame;

	if (show)
		vp9->shown = frame;

	if (key || frame.width > vp9->seq.width ||
	    frame.height > vp9->seq.height) {
		vp9->seq = frame;
		return false;
	}

	return show;
}

/**
 * vdec_vp9_parse() - follow the frame sizes of a VP9 stream
 * @vp9: sizes so far, updated
 * @data: one frame or superframe
 * @size: number of bytes in @data
 *
 * Return: true if the size of the shown picture changes at an inter frame that
 * fits in the current sequence. The firmware does not report such a change.
 */
bool vdec_vp9_parse(struct vdec_vp9 *vp9, const u8 *data, size_t size)
{
	struct vdec_vp9_size prev = vp9->shown;
	unsigned int num, mag, i, j;
	bool fits = false;
	const u8 *index;
	size_t len;
	u8 marker;

	if (!size)
		return false;

	/* Superframe index, annex B */
	marker = data[size - 1];
	num = (marker & 7) + 1;
	mag = (marker >> 3 & 3) + 1;
	len = 2 + mag * num;

	if ((marker & 0xe0) == 0xc0 && size >= len &&
	    data[size - len] == marker) {
		index = data + size - len + 1;
		size -= len;

		for (i = 0; i < num; i++) {
			len = 0;
			for (j = 0; j < mag; j++)
				len |= (size_t)*index++ << (8 * j);
			if (len > size)
				break;
			if (len)
				fits = vp9_parse_frame(vp9, data, len);
			data += len;
			size -= len;
		}
	} else {
		fits = vp9_parse_frame(vp9, data, size);
	}

	return fits && prev.width && (prev.width != vp9->shown.width ||
				      prev.height != vp9->shown.height);
}
