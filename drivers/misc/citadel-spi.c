// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Google Titan M ("citadel") SPI transport
 *
 * One datagram is one chip select assertion: a big-endian command word, a
 * wait for the ready bit, then up to 2044 bytes of payload in one direction.
 * The application protocol on top of it is left to user space.
 *
 * Copyright (C) 2017 Fernando Lugo <flugo@google.com>
 */

#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/gpio/consumer.h>
#include <linux/iopoll.h>
#include <linux/miscdevice.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/uaccess.h>

#include <uapi/linux/citadel.h>

#define CITADEL_READ		BIT(31)
#define CITADEL_AWAKE		0xdfdfdfde
#define CITADEL_MAX_DATA	2044
#define CITADEL_READY_US	(10 * USEC_PER_MSEC)

struct citadel {
	struct spi_device *spi;
	struct miscdevice misc;
	unsigned long busy;
	void *buf;
};

static int citadel_xfer(struct citadel *citadel, const void *tx, void *rx,
			unsigned int len, bool hold_cs)
{
	struct spi_transfer xfer = {
		.tx_buf = tx,
		.rx_buf = rx,
		.len = len,
		.cs_change = hold_cs,
	};
	struct spi_message msg;

	spi_message_init_with_transfers(&msg, &xfer, 1);

	return spi_sync_locked(citadel->spi, &msg);
}

/*
 * The chip answers 0x00 while it prepares the transfer and sets bit 0 once it
 * is ready. Any other byte means that it is asleep or has just rebooted.
 */
static int citadel_wait_ready(struct citadel *citadel)
{
	u8 *val = citadel->buf;
	int err, ret;

	ret = read_poll_timeout(citadel_xfer, err, err || *val, 0,
				CITADEL_READY_US, false, citadel, NULL, val, 1,
				true);
	if (err)
		return err;
	if (ret)
		return -EBUSY;

	return *val & BIT(0) ? 0 : -EAGAIN;
}

static int citadel_datagram(struct citadel *citadel, u32 command, void *data,
			    u32 len)
{
	__be32 *word = citadel->buf;
	int ret;

	*word = cpu_to_be32(command);
	ret = citadel_xfer(citadel, word, word, sizeof(*word), true);
	if (!ret && be32_to_cpu(*word) != CITADEL_AWAKE)
		ret = -EAGAIN;
	if (!ret)
		ret = citadel_wait_ready(citadel);
	if (!ret && len)
		return citadel_xfer(citadel, command & CITADEL_READ ? NULL : data,
				    command & CITADEL_READ ? data : NULL, len,
				    false);

	/* Clock one byte to release the chip select. This also wakes the chip. */
	return citadel_xfer(citadel, NULL, citadel->buf, 1, false) ?: ret;
}

static long citadel_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct citadel *citadel = container_of(file->private_data,
					       struct citadel, misc);
	struct citadel_ioc_tpm_datagram dg;
	void *data __free(kfree) = NULL;
	int ret;

	if (cmd != CITADEL_IOC_TPM_DATAGRAM)
		return -ENOTTY;
	if (copy_from_user(&dg, (void __user *)arg, sizeof(dg)))
		return -EFAULT;
	if (dg.len > CITADEL_MAX_DATA)
		return -E2BIG;

	if (dg.command & CITADEL_READ)
		data = kzalloc(CITADEL_MAX_DATA, GFP_KERNEL);
	else
		data = memdup_user(u64_to_user_ptr(dg.buf), dg.len);
	if (!data)
		return -ENOMEM;
	if (IS_ERR(data))
		return PTR_ERR(data);

	spi_bus_lock(citadel->spi->controller);
	ret = citadel_datagram(citadel, dg.command, data, dg.len);
	spi_bus_unlock(citadel->spi->controller);
	if (ret)
		return ret;

	if (dg.command & CITADEL_READ &&
	    copy_to_user(u64_to_user_ptr(dg.buf), data, dg.len))
		return -EFAULT;

	return 0;
}

/* A call spans several datagrams, so only one caller may talk to the chip */
static int citadel_open(struct inode *inode, struct file *file)
{
	struct citadel *citadel = container_of(file->private_data,
					       struct citadel, misc);

	if (test_and_set_bit(0, &citadel->busy))
		return -EBUSY;

	return nonseekable_open(inode, file);
}

static int citadel_release(struct inode *inode, struct file *file)
{
	struct citadel *citadel = container_of(file->private_data,
					       struct citadel, misc);

	clear_bit(0, &citadel->busy);

	return 0;
}

static const struct file_operations citadel_fops = {
	.owner = THIS_MODULE,
	.open = citadel_open,
	.release = citadel_release,
	.unlocked_ioctl = citadel_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static int citadel_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct gpio_desc *reset;
	struct citadel *citadel;

	citadel = devm_kzalloc(dev, sizeof(*citadel), GFP_KERNEL);
	if (!citadel)
		return -ENOMEM;

	citadel->buf = devm_kzalloc(dev, sizeof(__be32), GFP_KERNEL);
	if (!citadel->buf)
		return -ENOMEM;

	/* Keep the chip running, a reset would drop the bootloader's state */
	reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(reset))
		return dev_err_probe(dev, PTR_ERR(reset), "no reset GPIO\n");

	citadel->spi = spi;
	citadel->misc.minor = MISC_DYNAMIC_MINOR;
	citadel->misc.name = "citadel0";
	citadel->misc.fops = &citadel_fops;
	citadel->misc.parent = dev;
	spi_set_drvdata(spi, citadel);

	return misc_register(&citadel->misc);
}

static void citadel_remove(struct spi_device *spi)
{
	struct citadel *citadel = spi_get_drvdata(spi);

	misc_deregister(&citadel->misc);
}

static const struct of_device_id citadel_of_match[] = {
	{ .compatible = "google,citadel" },
	{}
};
MODULE_DEVICE_TABLE(of, citadel_of_match);

static const struct spi_device_id citadel_id[] = {
	{ "citadel" },
	{}
};
MODULE_DEVICE_TABLE(spi, citadel_id);

static struct spi_driver citadel_driver = {
	.driver = {
		.name = "citadel",
		.of_match_table = citadel_of_match,
		.suppress_bind_attrs = true,
	},
	.probe = citadel_probe,
	.remove = citadel_remove,
	.id_table = citadel_id,
};
module_spi_driver(citadel_driver);

MODULE_AUTHOR("Fernando Lugo <flugo@google.com>");
MODULE_DESCRIPTION("Google Titan M SPI transport");
MODULE_LICENSE("GPL");
