.. SPDX-License-Identifier: GPL-2.0

.. _v4l2-meta-fmt-mt6797-dip-params:

******************************************
V4L2_META_FMT_MT6797_DIP_PARAMS ('M67P')
******************************************

DIP parameters
==============

The DIP (ISP pass 2) of the MediaTek MT6797 turns a raw Bayer frame into
YUV. Userspace configures its processing blocks through the ``params``
metadata output video node of the ``mt6797-dip`` driver, with buffers in the
:ref:`V4L2 ISP generic parameters format <v4l2-isp>`: a
:c:type:`v4l2_isp_params_buffer` holding a list of blocks, each a
:c:type:`mt6797_dip_params_block`.

Each block carries the register words of one DIP processing block, in
register order from the block's first register, as listed in
:c:type:`mt6797_dip_block_type`. These are the register ranges the DIP
command queue loads for the block, and the words the stock camera's tuning
data holds for it, so a block can be filled from that data as it is. The
driver does not interpret the words beyond the few fields the tile
calculation depends on (shading and resizer geometry, noise reduction
modes).

A block sent with ``V4L2_ISP_PARAMS_FL_BLOCK_ENABLE``, or with no flag, loads
its words and turns the block on. A block sent with
``V4L2_ISP_PARAMS_FL_BLOCK_DISABLE`` turns it off; it may carry only the
header. Blocks a buffer does not carry keep their state; every block starts
off, except those that make YUV out of a raw frame. The demosaic (UDM), the
colour correction (G2G), the gamma (GGM) and the RGB to YUV conversion (G2C)
are always on. They start with a neutral setting (the unit matrix, a
linear gamma and full range BT.601) and return to it when disabled. A
parameters buffer applies from the next frame the DIP runs, and frames run
without one when none is queued.

The unpacker and the 4:4:4 to 4:2:2 converter are always on; the DMA and
resizer registers are the driver's.

MediaTek MT6797 DIP uAPI data types
===================================

.. kernel-doc:: include/uapi/linux/media/mediatek/mt6797-dip-config.h
