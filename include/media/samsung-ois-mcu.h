/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MEDIA_SAMSUNG_OIS_MCU_H
#define _MEDIA_SAMSUNG_OIS_MCU_H

#include <linux/types.h>

struct i2c_client;

/* Forward an AK7374 focus code to the MCU's 8-bit AF position register. */
int samsung_ois_mcu_set_af_position(struct i2c_client *client, u16 position);

#endif
