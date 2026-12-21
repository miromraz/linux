/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT6797 camera: open and release of the capture drivers' nodes
 *
 * The v4l2_device of these nodes belongs to the sensor interface driver, and
 * so does its release callback, which the last close of a node can run. Hold
 * that driver's module while a node is open, like the V4L2 core does for the
 * sub-device nodes.
 *
 * Copyright (c) 2026 Gemini PDA Mainline Project
 */

#ifndef __MT6797_CAM_NODE_H
#define __MT6797_CAM_NODE_H

#include <linux/module.h>
#include <linux/mutex.h>

#include <media/v4l2-dev.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>
#include <media/videobuf2-v4l2.h>

/* Only while @v4l2_dev is registered: from a sub-device's .registered(). */
static inline struct module *
mt6797_cam_node_owner(const struct v4l2_device *v4l2_dev)
{
	return v4l2_dev->dev->driver->owner;
}

static inline int mt6797_cam_node_open(struct file *file, struct module *owner)
{
	struct video_device *vdev = video_devdata(file);
	int ret;

	/*
	 * The module can go once the node is unregistered, and
	 * vb2_video_unregister_device() takes this lock after that.
	 */
	mutex_lock(vdev->lock);
	ret = video_is_registered(vdev) && try_module_get(owner) ? 0 : -ENODEV;
	mutex_unlock(vdev->lock);
	if (ret)
		return ret;

	ret = v4l2_fh_open(file);
	if (ret)
		module_put(owner);
	return ret;
}

static inline int mt6797_cam_node_release(struct file *file,
					  struct module *owner)
{
	int ret = vb2_fop_release(file);

	module_put(owner);
	return ret;
}

#endif /* __MT6797_CAM_NODE_H */
