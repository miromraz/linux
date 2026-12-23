/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __SOC_MEDIATEK_MTK_BTCVSD_H
#define __SOC_MEDIATEK_MTK_BTCVSD_H

#include <linux/types.h>

/*
 * @rx and @tx hold @len bytes as they are on the air: CVSD with the first bit
 * in the lowest bit, or transparent data. Bit n of @valid stands for the 30
 * bytes from @rx + 30 * n. @tx has to be filled.
 */
typedef void (*mtk_btcvsd_sco_fn)(void *data, const u8 *rx, u32 valid, u8 *tx,
				  unsigned int len);

int mtk_btcvsd_sco_start(mtk_btcvsd_sco_fn fn, void *data);
void mtk_btcvsd_sco_stop(void);

#endif
