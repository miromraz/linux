// SPDX-License-Identifier: GPL-2.0-only
/*
 * rt5514-spi.c  --  RT5514 SPI driver
 *
 * Copyright 2015 Realtek Semiconductor Corp.
 * Author: Oder Chiou <oder_chiou@realtek.com>
 */

#include <linux/cleanup.h>
#include <linux/module.h>
#include <linux/input.h>
#include <linux/spi/spi.h>
#include <linux/device.h>
#include <linux/init.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/slab.h>
#include <linux/sched.h>
#include <linux/uaccess.h>
#include <linux/regulator/consumer.h>
#include <linux/pm_qos.h>
#include <linux/sysfs.h>
#include <linux/clk.h>
#include <linux/unaligned.h>
#include <sound/core.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>
#include <sound/initval.h>
#include <sound/tlv.h>

#include "rt5514-spi.h"

#define DRV_NAME "rt5514-spi"

static struct spi_device *rt5514_spi;

struct rt5514_spi_data {
	u32 base, limit, wp;	/* registers with the addresses of the buffer */
	u32 flag;		/* set by the DSP when it heard the hotword */
	u32 skip;		/* bytes at the start of the buffer to drop */
};

static const struct rt5514_spi_data rt5514_data = {
	.base = RT5514_BUFFER_VOICE_BASE,
	.limit = RT5514_BUFFER_VOICE_LIMIT,
	.wp = RT5514_BUFFER_VOICE_WP,
};

static const struct rt5514_spi_data rt5514p_data = {
	.base = RT5514P_BUFFER_VOICE_BASE,
	.limit = RT5514P_BUFFER_VOICE_LIMIT,
	.wp = RT5514P_BUFFER_VOICE_WP,
	.flag = RT5514P_HOTWORD_FLAG,
	.skip = 32000,	/* 1 s */
};

struct rt5514_dsp {
	struct device *dev;
	const struct rt5514_spi_data *data;
	struct delayed_work copy_work;
	struct mutex dma_lock;
	struct snd_pcm_substream *substream;
	unsigned int buf_base, buf_limit, buf_rp;
	size_t buf_size, get_size, dma_offset;
	bool streaming;
	bool sleeping;
	int irq;
};

static const struct snd_pcm_hardware rt5514_spi_pcm_hardware = {
	.info			= SNDRV_PCM_INFO_MMAP |
				  SNDRV_PCM_INFO_MMAP_VALID |
				  SNDRV_PCM_INFO_INTERLEAVED,
	.formats		= SNDRV_PCM_FMTBIT_S16_LE,
	.period_bytes_min	= PAGE_SIZE,
	.period_bytes_max	= 0x20000 / 8,
	.periods_min		= 8,
	.periods_max		= 8,
	.channels_min		= 1,
	.channels_max		= 1,
	.buffer_bytes_max	= 0x20000,
};

static struct snd_soc_dai_driver rt5514_spi_dai = {
	.name = "rt5514-dsp-cpu-dai",
	.id = 0,
	.capture = {
		.stream_name = "DSP Capture",
		.channels_min = 1,
		.channels_max = 1,
		.rates = SNDRV_PCM_RATE_16000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE,
	},
};

/*
 * The address area x1800XXXX is the register address, and it cannot
 * support spi burst read perfectly. So we use the spi burst read
 * individually to make sure the data correctly.
 */
static u32 rt5514_spi_read_reg(u32 reg)
{
	u8 buf[8] = { };

	/* One failed transfer must not cost the hotword, so try twice */
	if (!rt5514_spi_burst_read(reg, buf, sizeof(buf)) &&
	    !rt5514_spi_burst_read(reg, buf, sizeof(buf)))
		return 0;

	return get_unaligned_le32(buf);
}

static void rt5514_spi_copy_work(struct work_struct *work)
{
	struct rt5514_dsp *rt5514_dsp =
		container_of(work, struct rt5514_dsp, copy_work.work);
	struct snd_pcm_runtime *runtime;
	size_t period_bytes, truncated_bytes = 0;
	unsigned int cur_wp, remain_data;

	guard(mutex)(&rt5514_dsp->dma_lock);
	if (!rt5514_dsp->substream) {
		dev_err(rt5514_dsp->dev, "No pcm substream\n");
		return;
	}

	/* hw_params() was called again after the last hotword */
	if (!rt5514_dsp->streaming)
		return;

	runtime = rt5514_dsp->substream->runtime;
	period_bytes = snd_pcm_lib_period_bytes(rt5514_dsp->substream);
	if (!period_bytes)
		goto again;

	if (rt5514_dsp->buf_size % period_bytes)
		rt5514_dsp->buf_size = (rt5514_dsp->buf_size / period_bytes) *
			period_bytes;

	if (rt5514_dsp->get_size >= rt5514_dsp->buf_size) {
		cur_wp = rt5514_spi_read_reg(rt5514_dsp->data->wp);

		if (cur_wp >= rt5514_dsp->buf_rp)
			remain_data = (cur_wp - rt5514_dsp->buf_rp);
		else
			remain_data =
				(rt5514_dsp->buf_limit - rt5514_dsp->buf_rp) +
				(cur_wp - rt5514_dsp->buf_base);

		/* 0 is no address in the buffer but a failed read */
		if (!cur_wp || remain_data < period_bytes)
			goto again;
	}

	/* hw_params() may have changed the period since the last one */
	if (rt5514_dsp->dma_offset + period_bytes > runtime->dma_bytes)
		rt5514_dsp->dma_offset = 0;

	if (rt5514_dsp->buf_rp + period_bytes <= rt5514_dsp->buf_limit) {
		if (!rt5514_spi_burst_read(rt5514_dsp->buf_rp,
			runtime->dma_area + rt5514_dsp->dma_offset,
			period_bytes))
			goto again;

		if (rt5514_dsp->buf_rp + period_bytes == rt5514_dsp->buf_limit)
			rt5514_dsp->buf_rp = rt5514_dsp->buf_base;
		else
			rt5514_dsp->buf_rp += period_bytes;
	} else {
		truncated_bytes = rt5514_dsp->buf_limit - rt5514_dsp->buf_rp;
		if (!rt5514_spi_burst_read(rt5514_dsp->buf_rp,
			runtime->dma_area + rt5514_dsp->dma_offset,
			truncated_bytes))
			goto again;

		if (!rt5514_spi_burst_read(rt5514_dsp->buf_base,
			runtime->dma_area + rt5514_dsp->dma_offset +
			truncated_bytes, period_bytes - truncated_bytes))
			goto again;

		rt5514_dsp->buf_rp = rt5514_dsp->buf_base + period_bytes -
			truncated_bytes;
	}

	rt5514_dsp->get_size += period_bytes;
	rt5514_dsp->dma_offset += period_bytes;
	if (rt5514_dsp->dma_offset >= runtime->dma_bytes)
		rt5514_dsp->dma_offset = 0;

	snd_pcm_period_elapsed(rt5514_dsp->substream);

again:
	schedule_delayed_work(&rt5514_dsp->copy_work, 5);
}

static void rt5514_schedule_copy(struct rt5514_dsp *rt5514_dsp)
{
	const struct rt5514_spi_data *data = rt5514_dsp->data;

	/* The DSP goes on listening while the sound is read */
	if (!rt5514_dsp->substream || rt5514_dsp->streaming)
		return;

	rt5514_dsp->get_size = 0;

	rt5514_dsp->buf_base = rt5514_spi_read_reg(data->base);
	rt5514_dsp->buf_limit = round_up(rt5514_spi_read_reg(data->limit), 8);
	rt5514_dsp->buf_rp = round_down(rt5514_spi_read_reg(data->wp), 8);
	rt5514_dsp->buf_size = rt5514_dsp->buf_limit - rt5514_dsp->buf_base;

	/* 0 is no address in the buffer but a failed read */
	if (!rt5514_dsp->buf_base ||
	    rt5514_dsp->buf_base >= rt5514_dsp->buf_limit ||
	    rt5514_dsp->buf_rp < rt5514_dsp->buf_base ||
	    rt5514_dsp->buf_rp > rt5514_dsp->buf_limit)
		return;

	/* The oldest sound in the ring is still noise from the microphones */
	if (data->skip && data->skip < rt5514_dsp->buf_size) {
		rt5514_dsp->buf_rp += data->skip;
		if (rt5514_dsp->buf_rp >= rt5514_dsp->buf_limit)
			rt5514_dsp->buf_rp -= rt5514_dsp->buf_size;
		rt5514_dsp->buf_size -= data->skip;
	}

	rt5514_dsp->streaming = true;
	schedule_delayed_work(&rt5514_dsp->copy_work, 0);
}

/* Has the DSP heard the hotword since the last call? */
static bool rt5514_spi_triggered(struct rt5514_dsp *rt5514_dsp)
{
	u32 flag = rt5514_dsp->data->flag;
	u8 clear[8] = { };

	if (!flag)
		return rt5514_spi_read_reg(RT5514_IRQ_CTRL) &
		       RT5514_IRQ_STATUS_BIT;

	if (rt5514_spi_read_reg(flag) != 1)
		return false;

	rt5514_spi_burst_write(flag, clear, sizeof(clear));

	return true;
}

static irqreturn_t rt5514_spi_irq(int irq, void *data)
{
	struct rt5514_dsp *rt5514_dsp = data;

	/* Do not fall asleep over the hotword. The wake-up is armed late. */
	pm_wakeup_hard_event(rt5514_dsp->dev);

	guard(mutex)(&rt5514_dsp->dma_lock);

	/* rt5514_resume() looks at the flag, too */
	if (rt5514_dsp->sleeping)
		return IRQ_HANDLED;

	/* Without a reader leave the flag set, hw_params() looks at it. */
	if (!rt5514_dsp->data->flag ||
	    (rt5514_dsp->substream && rt5514_spi_triggered(rt5514_dsp)))
		rt5514_schedule_copy(rt5514_dsp);

	return IRQ_HANDLED;
}

/* PCM for streaming audio from the DSP buffer */
static int rt5514_spi_pcm_open(struct snd_soc_component *component,
			       struct snd_pcm_substream *substream)
{
	snd_soc_set_runtime_hwparams(substream, &rt5514_spi_pcm_hardware);

	/* The DSP sends words of 8 bytes */
	return snd_pcm_hw_constraint_step(substream->runtime, 0,
					  SNDRV_PCM_HW_PARAM_PERIOD_BYTES, 8);
}

static int rt5514_spi_hw_params(struct snd_soc_component *component,
				struct snd_pcm_substream *substream,
				struct snd_pcm_hw_params *hw_params)
{
	struct rt5514_dsp *rt5514_dsp =
		snd_soc_component_get_drvdata(component);

	guard(mutex)(&rt5514_dsp->dma_lock);
	rt5514_dsp->substream = substream;
	rt5514_dsp->dma_offset = 0;
	rt5514_dsp->streaming = false;

	/* Read IRQ status and schedule copy accordingly. */
	if (rt5514_spi_triggered(rt5514_dsp))
		rt5514_schedule_copy(rt5514_dsp);

	return 0;
}

static int rt5514_spi_hw_free(struct snd_soc_component *component,
			      struct snd_pcm_substream *substream)
{
	struct rt5514_dsp *rt5514_dsp =
		snd_soc_component_get_drvdata(component);

	scoped_guard(mutex, &rt5514_dsp->dma_lock)
		rt5514_dsp->substream = NULL;

	cancel_delayed_work_sync(&rt5514_dsp->copy_work);

	return 0;
}

static snd_pcm_uframes_t rt5514_spi_pcm_pointer(
		struct snd_soc_component *component,
		struct snd_pcm_substream *substream)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct rt5514_dsp *rt5514_dsp =
		snd_soc_component_get_drvdata(component);

	return bytes_to_frames(runtime, rt5514_dsp->dma_offset);
}


static int rt5514_spi_pcm_probe(struct snd_soc_component *component)
{
	struct rt5514_dsp *rt5514_dsp;
	int ret;

	rt5514_dsp = kzalloc_obj(*rt5514_dsp);
	if (!rt5514_dsp)
		return -ENOMEM;

	rt5514_dsp->dev = &rt5514_spi->dev;
	rt5514_dsp->data = spi_get_device_match_data(rt5514_spi) ?: &rt5514_data;
	mutex_init(&rt5514_dsp->dma_lock);
	INIT_DELAYED_WORK(&rt5514_dsp->copy_work, rt5514_spi_copy_work);
	snd_soc_component_set_drvdata(component, rt5514_dsp);

	if (rt5514_spi->irq) {
		ret = request_threaded_irq(rt5514_spi->irq, NULL,
					   rt5514_spi_irq,
					   IRQF_TRIGGER_RISING | IRQF_ONESHOT,
					   "rt5514-spi", rt5514_dsp);
		if (ret) {
			dev_err(&rt5514_spi->dev,
				"%s Failed to request IRQ: %d\n", __func__,
				ret);
		} else {
			rt5514_dsp->irq = rt5514_spi->irq;
			device_init_wakeup(rt5514_dsp->dev, true);
		}
	}

	return 0;
}

static void rt5514_spi_pcm_remove(struct snd_soc_component *component)
{
	struct rt5514_dsp *rt5514_dsp =
		snd_soc_component_get_drvdata(component);

	snd_soc_component_set_drvdata(component, NULL);

	if (rt5514_dsp->irq) {
		free_irq(rt5514_dsp->irq, rt5514_dsp);
		device_init_wakeup(rt5514_dsp->dev, false);
	}

	cancel_delayed_work_sync(&rt5514_dsp->copy_work);

	mutex_destroy(&rt5514_dsp->dma_lock);
	kfree(rt5514_dsp);
}

static int rt5514_spi_pcm_new(struct snd_soc_component *component,
			      struct snd_soc_pcm_runtime *rtd)
{
	/*
	 * The copying starts in hw_params(). A second hw_params() must not
	 * get another buffer while it goes on.
	 */
	return snd_pcm_set_fixed_buffer_all(rtd->pcm, SNDRV_DMA_TYPE_VMALLOC,
					    NULL,
					    rt5514_spi_pcm_hardware.buffer_bytes_max);
}

static const struct snd_soc_component_driver rt5514_spi_component = {
	.name			= DRV_NAME,
	.probe			= rt5514_spi_pcm_probe,
	.remove			= rt5514_spi_pcm_remove,
	.open			= rt5514_spi_pcm_open,
	.hw_params		= rt5514_spi_hw_params,
	.hw_free		= rt5514_spi_hw_free,
	.pointer		= rt5514_spi_pcm_pointer,
	.pcm_new		= rt5514_spi_pcm_new,
	.legacy_dai_naming	= 1,
};

/**
 * rt5514_spi_burst_read - Read data from SPI by rt5514 address.
 * @addr: Start address.
 * @rxbuf: Data Buffer for reading.
 * @len: Data length, it must be a multiple of 8.
 *
 *
 * Returns true for success.
 */
int rt5514_spi_burst_read(unsigned int addr, u8 *rxbuf, size_t len)
{
	u8 spi_cmd = RT5514_SPI_CMD_BURST_READ;
	int status;
	u8 write_buf[8];
	unsigned int i, end, offset = 0;

	struct spi_message message;
	struct spi_transfer x[3];

	while (offset < len) {
		if (offset + RT5514_SPI_BUF_LEN <= len)
			end = RT5514_SPI_BUF_LEN;
		else
			end = len % RT5514_SPI_BUF_LEN;

		write_buf[0] = spi_cmd;
		write_buf[1] = ((addr + offset) & 0xff000000) >> 24;
		write_buf[2] = ((addr + offset) & 0x00ff0000) >> 16;
		write_buf[3] = ((addr + offset) & 0x0000ff00) >> 8;
		write_buf[4] = ((addr + offset) & 0x000000ff) >> 0;

		spi_message_init(&message);
		memset(x, 0, sizeof(x));

		x[0].len = 5;
		x[0].tx_buf = write_buf;
		spi_message_add_tail(&x[0], &message);

		x[1].len = 4;
		x[1].tx_buf = write_buf;
		spi_message_add_tail(&x[1], &message);

		x[2].len = end;
		x[2].rx_buf = rxbuf + offset;
		spi_message_add_tail(&x[2], &message);

		status = spi_sync(rt5514_spi, &message);

		if (status)
			return false;

		offset += RT5514_SPI_BUF_LEN;
	}

	for (i = 0; i < len; i += 8) {
		write_buf[0] = rxbuf[i + 0];
		write_buf[1] = rxbuf[i + 1];
		write_buf[2] = rxbuf[i + 2];
		write_buf[3] = rxbuf[i + 3];
		write_buf[4] = rxbuf[i + 4];
		write_buf[5] = rxbuf[i + 5];
		write_buf[6] = rxbuf[i + 6];
		write_buf[7] = rxbuf[i + 7];

		rxbuf[i + 0] = write_buf[7];
		rxbuf[i + 1] = write_buf[6];
		rxbuf[i + 2] = write_buf[5];
		rxbuf[i + 3] = write_buf[4];
		rxbuf[i + 4] = write_buf[3];
		rxbuf[i + 5] = write_buf[2];
		rxbuf[i + 6] = write_buf[1];
		rxbuf[i + 7] = write_buf[0];
	}

	return true;
}
EXPORT_SYMBOL_GPL(rt5514_spi_burst_read);

/**
 * rt5514_spi_burst_write - Write data to SPI by rt5514 address.
 * @addr: Start address.
 * @txbuf: Data Buffer for writng.
 * @len: Data length, it must be a multiple of 8.
 *
 *
 * Returns 0 for success or a negative error code.
 */
int rt5514_spi_burst_write(u32 addr, const u8 *txbuf, size_t len)
{
	u8 spi_cmd = RT5514_SPI_CMD_BURST_WRITE;
	u8 *write_buf;
	unsigned int i, end, offset = 0;
	int ret = 0;

	write_buf = kmalloc(RT5514_SPI_BUF_LEN + 6, GFP_KERNEL);

	if (write_buf == NULL)
		return -ENOMEM;

	while (offset < len) {
		if (offset + RT5514_SPI_BUF_LEN <= len)
			end = RT5514_SPI_BUF_LEN;
		else
			end = len % RT5514_SPI_BUF_LEN;

		write_buf[0] = spi_cmd;
		write_buf[1] = ((addr + offset) & 0xff000000) >> 24;
		write_buf[2] = ((addr + offset) & 0x00ff0000) >> 16;
		write_buf[3] = ((addr + offset) & 0x0000ff00) >> 8;
		write_buf[4] = ((addr + offset) & 0x000000ff) >> 0;

		for (i = 0; i < end; i += 8) {
			write_buf[i + 12] = txbuf[offset + i + 0];
			write_buf[i + 11] = txbuf[offset + i + 1];
			write_buf[i + 10] = txbuf[offset + i + 2];
			write_buf[i +  9] = txbuf[offset + i + 3];
			write_buf[i +  8] = txbuf[offset + i + 4];
			write_buf[i +  7] = txbuf[offset + i + 5];
			write_buf[i +  6] = txbuf[offset + i + 6];
			write_buf[i +  5] = txbuf[offset + i + 7];
		}

		write_buf[end + 5] = spi_cmd;

		ret = spi_write(rt5514_spi, write_buf, end + 6);
		if (ret)
			break;

		offset += RT5514_SPI_BUF_LEN;
	}

	kfree(write_buf);

	return ret;
}
EXPORT_SYMBOL_GPL(rt5514_spi_burst_write);

static int rt5514_spi_probe(struct spi_device *spi)
{
	int ret;

	rt5514_spi = spi;

	ret = devm_snd_soc_register_component(&spi->dev,
					      &rt5514_spi_component,
					      &rt5514_spi_dai, 1);
	if (ret < 0) {
		dev_err(&spi->dev, "Failed to register component.\n");
		return ret;
	}

	return 0;
}

static int rt5514_suspend(struct device *dev)
{
	struct rt5514_dsp *rt5514_dsp = dev_get_drvdata(dev);
	int irq = to_spi_device(dev)->irq;

	if (rt5514_dsp) {
		scoped_guard(mutex, &rt5514_dsp->dma_lock)
			rt5514_dsp->sleeping = true;

		cancel_delayed_work_sync(&rt5514_dsp->copy_work);
	}

	if (device_may_wakeup(dev))
		enable_irq_wake(irq);

	return 0;
}

static int rt5514_resume(struct device *dev)
{
	struct rt5514_dsp *rt5514_dsp = dev_get_drvdata(dev);
	int irq = to_spi_device(dev)->irq;

	if (device_may_wakeup(dev))
		disable_irq_wake(irq);

	if (!rt5514_dsp)
		return 0;

	guard(mutex)(&rt5514_dsp->dma_lock);
	rt5514_dsp->sleeping = false;

	if (rt5514_dsp->substream) {
		if (rt5514_spi_triggered(rt5514_dsp))
			rt5514_schedule_copy(rt5514_dsp);

		/* Go on where rt5514_suspend() stopped */
		if (rt5514_dsp->streaming)
			schedule_delayed_work(&rt5514_dsp->copy_work, 0);
	}

	return 0;
}

static const struct dev_pm_ops rt5514_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(rt5514_suspend, rt5514_resume)
};

static const struct of_device_id rt5514_of_match[] = {
	{ .compatible = "realtek,rt5514", .data = &rt5514_data },
	{ .compatible = "realtek,rt5514p", .data = &rt5514p_data },
	{},
};
MODULE_DEVICE_TABLE(of, rt5514_of_match);

static const struct spi_device_id rt5514_spi_id[] = {
	{ "rt5514" },
	{ "rt5514p" },
	{ }
};
MODULE_DEVICE_TABLE(spi, rt5514_spi_id);

static struct spi_driver rt5514_spi_driver = {
	.driver = {
		.name = "rt5514",
		.pm = pm_ptr(&rt5514_pm_ops),
		.of_match_table = of_match_ptr(rt5514_of_match),
	},
	.probe = rt5514_spi_probe,
	.id_table = rt5514_spi_id,
};
module_spi_driver(rt5514_spi_driver);

MODULE_DESCRIPTION("RT5514 SPI driver");
MODULE_AUTHOR("Oder Chiou <oder_chiou@realtek.com>");
MODULE_LICENSE("GPL v2");
