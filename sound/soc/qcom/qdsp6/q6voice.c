// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold
//
// Modem voice call paths on the QDSP6: a passive MVM session shared with the
// modem plus a CVP vocproc on the board's AFE ports.

#define pr_fmt(fmt) "q6voice: " fmt

#include <linux/debugfs.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <dt-bindings/sound/qcom,q6afe.h>
#include "q6voice.h"

struct q6voice_path {
	/* Serializes start and stop of this path. */
	struct mutex lock;
	struct q6voice_session *mvm;
	struct q6voice_session *cvp;
};

static struct q6voice_path paths[Q6VOICE_PATH_COUNT];
static struct dentry *debugfs_dir;

/* The CVD firmware version selects the vocproc setup commands. */
static int q6voice_cvd_version(void)
{
	char version[32];
	unsigned int major, minor;
	int ret;

	ret = q6mvm_get_cvd_version(version, sizeof(version));
	if (ret)
		return ret;

	if (sscanf(version, "%u.%u", &major, &minor) != 2)
		return -EPROTO;

	if (minor >= 100)
		return -EPROTO;

	return Q6VOICE_CVD(major, minor);
}

static void q6voice_path_release(struct q6voice_path *p)
{
	if (p->cvp)
		q6voice_session_release(p->cvp);
	if (p->mvm)
		q6voice_session_release(p->mvm);
	p->cvp = NULL;
	p->mvm = NULL;
}

static int q6voice_path_start(enum q6voice_path_type path, int tx_port, int rx_port)
{
	struct q6voice_path *p = &paths[path];
	struct q6voice_session *s;
	int cvd, ret;

	guard(mutex)(&p->lock);
	if (p->mvm)
		return -EBUSY;

	cvd = q6voice_cvd_version();
	if (cvd < 0)
		return cvd;

	s = q6mvm_session_create(path);
	if (IS_ERR(s))
		return PTR_ERR(s);
	p->mvm = s;

	s = q6cvp_session_create(path, cvd, tx_port, rx_port);
	if (IS_ERR(s)) {
		ret = PTR_ERR(s);
		goto err_release;
	}
	p->cvp = s;

	ret = q6cvp_enable(p->cvp, true);
	if (ret)
		goto err_release;

	ret = q6mvm_attach(p->mvm, p->cvp, true);
	if (ret)
		goto err_disable;

	ret = q6mvm_start(p->mvm, true);
	if (ret)
		goto err_detach;

	pr_info("%s: started (CVD %d.%d, MVM %u, CVP %u)\n", q6voice_session_name(path),
		cvd / 100, cvd % 100, p->mvm->handle, p->cvp->handle);
	return 0;

err_detach:
	q6mvm_attach(p->mvm, p->cvp, false);
err_disable:
	q6cvp_enable(p->cvp, false);
err_release:
	q6voice_path_release(p);
	pr_err("%s: start failed: %d\n", q6voice_session_name(path), ret);
	return ret;
}

static int q6voice_path_stop(enum q6voice_path_type path)
{
	struct q6voice_path *p = &paths[path];
	int ret, err;

	guard(mutex)(&p->lock);
	if (!p->mvm)
		return 0;

	/*
	 * The vendor driver's call end: stop, detach, then destroy the vocproc.
	 * Tear down completely even if a step fails; report the first error.
	 */
	ret = q6mvm_start(p->mvm, false);
	err = q6mvm_attach(p->mvm, p->cvp, false);
	ret = ret ?: err;
	q6voice_path_release(p);

	pr_info("%s: stopped: %d\n", q6voice_session_name(path), ret);
	return ret;
}

/*
 * Bring-up interface until the voice DAI exists: writing 1 to
 * <debugfs>/q6voice/<path> starts the path on the handset ports, 0 stops it.
 */
static ssize_t q6voice_debugfs_write(struct file *file, const char __user *ubuf,
				     size_t count, loff_t *ppos)
{
	enum q6voice_path_type path = (uintptr_t)file->private_data;
	bool start;
	int ret;

	ret = kstrtobool_from_user(ubuf, count, &start);
	if (ret)
		return ret;

	if (start)
		ret = q6voice_path_start(path, TX_CODEC_DMA_TX_3, QUINARY_MI2S_RX);
	else
		ret = q6voice_path_stop(path);

	return ret ?: count;
}

static ssize_t q6voice_debugfs_read(struct file *file, char __user *ubuf,
				    size_t count, loff_t *ppos)
{
	struct q6voice_path *p = &paths[(uintptr_t)file->private_data];
	char buf[32];
	int len;

	scoped_guard(mutex, &p->lock) {
		if (p->mvm)
			len = scnprintf(buf, sizeof(buf), "started %u %u\n",
					p->mvm->handle, p->cvp->handle);
		else
			len = scnprintf(buf, sizeof(buf), "stopped\n");
	}

	return simple_read_from_buffer(ubuf, count, ppos, buf, len);
}

static const struct file_operations q6voice_debugfs_fops = {
	.open = simple_open,
	.read = q6voice_debugfs_read,
	.write = q6voice_debugfs_write,
	.llseek = default_llseek,
};

static const char * const path_files[Q6VOICE_PATH_COUNT] = {
	[Q6VOICE_PATH_VOICE] = "voice",
	[Q6VOICE_PATH_VOICEMMODE1] = "voicemmode1",
	[Q6VOICE_PATH_VOICEMMODE2] = "voicemmode2",
};

static int __init q6voice_init(void)
{
	enum q6voice_path_type path;
	int ret;

	for (path = 0; path < Q6VOICE_PATH_COUNT; path++)
		mutex_init(&paths[path].lock);

	ret = apr_driver_register(&q6mvm_driver);
	if (ret)
		return ret;

	ret = apr_driver_register(&q6cvp_driver);
	if (ret) {
		apr_driver_unregister(&q6mvm_driver);
		return ret;
	}

	debugfs_dir = debugfs_create_dir("q6voice", NULL);
	for (path = 0; path < Q6VOICE_PATH_COUNT; path++)
		debugfs_create_file(path_files[path], 0600, debugfs_dir,
				    (void *)(uintptr_t)path, &q6voice_debugfs_fops);

	return 0;
}
module_init(q6voice_init);

static void __exit q6voice_exit(void)
{
	enum q6voice_path_type path;

	debugfs_remove_recursive(debugfs_dir);
	for (path = 0; path < Q6VOICE_PATH_COUNT; path++)
		q6voice_path_stop(path);

	apr_driver_unregister(&q6cvp_driver);
	apr_driver_unregister(&q6mvm_driver);
}
module_exit(q6voice_exit);

MODULE_DESCRIPTION("Qualcomm QDSP6 modem voice call paths");
MODULE_LICENSE("GPL");
