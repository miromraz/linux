.. SPDX-License-Identifier: GPL-2.0

.. _v4l2-meta-fmt-mt6797-isp-stats:
.. _v4l2-meta-fmt-mt6797-isp-params:

*********************************************************************************
V4L2_META_FMT_MT6797_ISP_STATS ('M67S'), V4L2_META_FMT_MT6797_ISP_PARAMS ('MP1P')
*********************************************************************************

3A Statistics
=============

The pass 1 path of the MediaTek MT6797 ISP (CAM_A) gathers statistics over
the raw Bayer frame from the sensor. Userspace reads them from the ``stats``
metadata capture video node of the ``mt6797-cam-p1`` driver. Each buffer holds
one :c:type:`mt6797_isp_stats_buffer`, defined in ``mt6797-isp-config.h``:

.. code-block:: C

	struct mt6797_isp_stats_buffer *stats =
		(struct mt6797_isp_stats_buffer *)buf;

The buffer has three parts:

- a 256-byte header the driver fills in: which statistics the hardware wrote
  for the frame (``flags``) and the geometry of the windows they cover;
- the AAO output at offset 256 (:c:type:`mt6797_isp_aao`): a grid of
  120 x 90 windows, each with the mean red, green and blue of its pixels
  (AWB), a luminance (AE) and a count of overexposed pixels, followed by
  four 128-bin histograms;
- the FLKO output at offset 93696: per line of each of the 3 x 3 flicker
  windows, the sum of the window's pixels on that line. Mains flicker shows
  as a 100 Hz or 120 Hz component along each window's sums.

The windows follow the input frame size, which is the size on the sink pad
of the ISP subdevice. The AE/AWB grid is centred in the frame; the flicker
windows start 20 lines down. The driver programs the vendor camera library's
defaults, with unit gains and no light source boxes, until the AWB and AE
parameter blocks replace them. The window geometry in the header is that of the
defaults.

Statistics a frame did not produce have their ``flags`` bit clear and hold
stale data.

ISP parameters
==============

Userspace configures the tuning blocks through the ``params`` metadata output
video node of the ``mt6797-cam-p1`` driver, with buffers in the
:ref:`V4L2 ISP generic parameters format <v4l2-isp>`: a
:c:type:`v4l2_isp_params_buffer` holding a list of blocks, at most one of each
:c:type:`mt6797_isp_block_type`. Fixed-size blocks are a
:c:type:`mt6797_isp_params_block`; the noise reduction and lens shading blocks,
:c:type:`mt6797_isp_bnr_block` and :c:type:`mt6797_isp_lsc_block`, carry their
table after the register words. The size of a block is a multiple of 8 bytes.

A block sent with ``V4L2_ISP_PARAMS_FL_BLOCK_DISABLE`` turns that block off
and carries only the header. Blocks a buffer does not carry keep their state.
A buffer applies to a later frame and is returned once the hardware no longer
reads it, so a buffer holding a shading or BPCI table stays with the driver
until another one replaces the table.

The ``params`` node does not support :ref:`VIDIOC_PREPARE_BUF`.

Stopping the ``params`` node while the hardware still reads one of its buffers
stops the capture: the capture video nodes then report errors and have to be
restarted.

MediaTek MT6797 ISP uAPI data types
===================================

.. kernel-doc:: include/uapi/linux/media/mediatek/mt6797-isp-config.h
