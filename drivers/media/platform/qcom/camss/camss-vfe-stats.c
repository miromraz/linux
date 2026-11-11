// SPDX-License-Identifier: GPL-2.0
/* Titan170 CPU-only statistics sink. PIX owns the hardware and DMA rings. */
#include <linux/module.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-vmalloc.h>
#include "camss.h"
#include "camss-vfe.h"

static struct vfe_line *stats_line(struct vb2_queue *q)
{
	return vb2_get_drv_priv(q);
}

static int stats_queue_setup(struct vb2_queue *q, unsigned int *buffers,
			     unsigned int *planes, unsigned int sizes[],
			     struct device *alloc_devs[])
{
	if (*planes)
		return *planes == 1 && sizes[0] >= vfe_stats_payload_size() ?
			0 : -EINVAL;
	*planes = 1;
	sizes[0] = vfe_stats_payload_size();
	return 0;
}

static int stats_prepare(struct vb2_buffer *vb)
{
	if (vb2_plane_size(vb, 0) < vfe_stats_payload_size())
		return -EINVAL;
	vb2_set_plane_payload(vb, 0, vfe_stats_payload_size());
	return 0;
}

static void stats_queue(struct vb2_buffer *vb)
{
	struct vfe_line *line = stats_line(vb->vb2_queue);
	struct vfe_device *vfe = to_vfe(line);
	struct camss_buffer *buf = container_of(to_vb2_v4l2_buffer(vb),
					      struct camss_buffer, vb);
	unsigned long flags;

	spin_lock_irqsave(&vfe->output_lock, flags);
	list_add_tail(&buf->queue, &line->stats.pending);
	spin_unlock_irqrestore(&vfe->output_lock, flags);
}

static void stats_flush(struct vfe_line *line, enum vb2_buffer_state state)
{
	struct vfe_device *vfe = to_vfe(line);
	struct camss_buffer *buf, *next;
	unsigned long flags;
	LIST_HEAD(pending);

	spin_lock_irqsave(&vfe->output_lock, flags);
	list_splice_init(&line->stats.pending, &pending);
	spin_unlock_irqrestore(&vfe->output_lock, flags);
	list_for_each_entry_safe(buf, next, &pending, queue) {
		list_del(&buf->queue);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
}

static int stats_start(struct vb2_queue *q, unsigned int count)
{
	struct vfe_line *line = stats_line(q);
	struct vfe_device *vfe = to_vfe(line);
	unsigned long flags;
	int ret = 0;

	spin_lock_irqsave(&vfe->output_lock, flags);
	if (vfe->wedged || (line->output.state == VFE_OUTPUT_ON &&
			   line->output.pix.faulted))
		ret = -EIO;
	else
		line->stats.streaming = true;
	spin_unlock_irqrestore(&vfe->output_lock, flags);
	if (ret)
		stats_flush(line, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void stats_stop(struct vb2_queue *q)
{
	struct vfe_line *line = stats_line(q);
	struct vfe_device *vfe = to_vfe(line);
	unsigned long flags;

	/* No more targets can be taken after this lock. Hardware keeps its ring. */
	spin_lock_irqsave(&vfe->output_lock, flags);
	line->stats.streaming = false;
	spin_unlock_irqrestore(&vfe->output_lock, flags);
	/* Join only copies owning a userspace target, not the live DMA producer. */
	wait_event(line->stats.idle, !atomic_read(&line->stats.copying));
	stats_flush(line, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops stats_queue_ops = {
	.queue_setup = stats_queue_setup,
	.buf_prepare = stats_prepare,
	.buf_queue = stats_queue,
	.start_streaming = stats_start,
	.stop_streaming = stats_stop,
};

static int stats_querycap(struct file *file, void *priv,
			  struct v4l2_capability *cap)
{
	strscpy(cap->driver, "qcom-camss", sizeof(cap->driver));
	strscpy(cap->card, "Titan170 statistics", sizeof(cap->card));
	return 0;
}

static int stats_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = VFE_STATS_FOURCC;
	strscpy(f->description, "Qualcomm ISP statistics", sizeof(f->description));
	return 0;
}

static int stats_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	memset(&f->fmt.meta, 0, sizeof(f->fmt.meta));
	f->fmt.meta.dataformat = VFE_STATS_FOURCC;
	f->fmt.meta.buffersize = vfe_stats_payload_size();
	return 0;
}

static const struct v4l2_ioctl_ops stats_ioctl_ops = {
	.vidioc_querycap = stats_querycap,
	.vidioc_enum_fmt_meta_cap = stats_enum_fmt,
	.vidioc_g_fmt_meta_cap = stats_fmt,
	.vidioc_s_fmt_meta_cap = stats_fmt,
	.vidioc_try_fmt_meta_cap = stats_fmt,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations stats_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.poll = vb2_fop_poll,
	.mmap = vb2_fop_mmap,
	.unlocked_ioctl = video_ioctl2,
};

void vfe_stats_error(struct vfe_line *line)
{
	struct vfe_device *vfe = to_vfe(line);
	unsigned long flags;

	if (!line->stats.registered)
		return;
	spin_lock_irqsave(&vfe->output_lock, flags);
	if (line->stats.streaming) {
		line->stats.streaming = false;
		vb2_queue_error(&line->stats.queue);
	}
	spin_unlock_irqrestore(&vfe->output_lock, flags);
}

int vfe_stats_register(struct vfe_line *line, struct v4l2_device *v4l2_dev)
{
	struct vfe_stats *stats = &line->stats;
	struct vfe_device *vfe = to_vfe(line);
	struct vb2_queue *q = &stats->queue;
	struct video_device *vdev = &stats->vdev;
	int ret;

	mutex_init(&stats->lock);
	INIT_LIST_HEAD(&stats->pending);
	init_waitqueue_head(&stats->idle);
	atomic_set(&stats->copying, 0);
	q->type = V4L2_BUF_TYPE_META_CAPTURE;
	q->io_modes = VB2_MMAP;
	q->drv_priv = line;
	q->buf_struct_size = sizeof(struct camss_buffer);
	q->ops = &stats_queue_ops;
	q->mem_ops = &vb2_vmalloc_memops;
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	q->lock = &stats->lock;
	q->dev = vfe->camss->dev;
	q->min_queued_buffers = 1;
	ret = vb2_queue_init(q);
	if (ret)
		goto error_mutex;
	snprintf(vdev->name, sizeof(vdev->name), "msm_vfe%u_stats", vfe->id);
	vdev->v4l2_dev = v4l2_dev;
	vdev->fops = &stats_fops;
	vdev->ioctl_ops = &stats_ioctl_ops;
	vdev->release = video_device_release_empty;
	vdev->lock = &stats->lock;
	vdev->queue = q;
	vdev->vfl_dir = VFL_DIR_RX;
	vdev->device_caps = V4L2_CAP_META_CAPTURE | V4L2_CAP_STREAMING;
	video_set_drvdata(vdev, line);
	stats->pad.flags = MEDIA_PAD_FL_SINK;
	ret = media_entity_pads_init(&vdev->entity, 1, &stats->pad);
	if (ret)
		goto error_queue;
	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto error_entity;
	ret = media_create_pad_link(&line->subdev.entity, MSM_VFE_PAD_STATS,
				    &vdev->entity, 0,
				    MEDIA_LNK_FL_ENABLED | MEDIA_LNK_FL_IMMUTABLE);
	if (ret) {
		video_unregister_device(vdev);
		goto error_entity;
	}
	stats->registered = true;
	return 0;

error_entity:
	media_entity_cleanup(&vdev->entity);
error_queue:
	vb2_queue_release(q);
error_mutex:
	mutex_destroy(&stats->lock);
	return ret;
}

void vfe_stats_unregister(struct vfe_line *line)
{
	struct vfe_stats *stats = &line->stats;

	if (!stats->registered)
		return;
	video_unregister_device(&stats->vdev);
	vb2_queue_release(&stats->queue);
	media_entity_cleanup(&stats->vdev.entity);
	stats->registered = false;
	mutex_destroy(&stats->lock);
}
