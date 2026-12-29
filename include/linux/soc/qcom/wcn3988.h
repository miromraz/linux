/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __QCOM_WCN3988_H
#define __QCOM_WCN3988_H

#include <linux/types.h>

struct device;

/* Valid from component bind until both speech directions have stopped. */
struct wcn3988_audio {
	struct device *uart;
	struct device *codec;
	int (*hold)(struct device *uart, bool enable);
	void (*set_online)(struct device *codec, bool online);
};

#endif
