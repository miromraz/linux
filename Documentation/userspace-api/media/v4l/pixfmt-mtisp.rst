.. SPDX-License-Identifier: GFDL-1.1-no-invariants-or-later
.. c:namespace:: V4L

.. _V4L2-PIX-FMT-MTISP-SGRBG10:
.. _V4L2-PIX-FMT-MTISP-SRGGB10:
.. _V4L2-PIX-FMT-MTISP-SGRBG10F:
.. _V4L2-PIX-FMT-MTISP-SRGGB10F:

*****************************************************************************************************************************
V4L2_PIX_FMT_MTISP_SGRBG10 ('MBgA'), V4L2_PIX_FMT_MTISP_SRGGB10 ('MBRA'), V4L2_PIX_FMT_MTISP_SGRBG10F ('MFgA'), V4L2_PIX_FMT_MTISP_SRGGB10F ('MFRA')
*****************************************************************************************************************************

MediaTek packed 10-bit Bayer formats

Description
===========

These are the raw formats written by the MediaTek camera ISP. Samples are
10 bits wide and packed least significant bit first: four samples fill five
bytes, and sample ``n`` of a line occupies bits ``10 * n`` to ``10 * n + 9``
of the line read as a little-endian bit stream. Lines may be padded at the
end, ``bytesperline`` gives the distance between them.

**Byte Order.**
Four consecutive samples S\ :sub:`0` to S\ :sub:`3`:

.. flat-table::
    :header-rows:  1
    :stub-columns: 0

    * - Byte
      - Bits 7--0
    * - 0
      - S\ :sub:`0` bits 7--0
    * - 1
      - S\ :sub:`1` bits 5--0, S\ :sub:`0` bits 9--8
    * - 2
      - S\ :sub:`2` bits 3--0, S\ :sub:`1` bits 9--6
    * - 3
      - S\ :sub:`3` bits 1--0, S\ :sub:`2` bits 9--4
    * - 4
      - S\ :sub:`3` bits 9--2

In ``V4L2_PIX_FMT_MTISP_SGRBG10`` and ``V4L2_PIX_FMT_MTISP_SRGGB10`` there
is one sample per pixel, in the GRBG or RGGB Bayer order.

``V4L2_PIX_FMT_MTISP_SGRBG10F`` and ``V4L2_PIX_FMT_MTISP_SRGGB10F`` are
MediaTek's "full-G" layout, written by the resized raw output of the ISP: a
line holds three samples for every two pixels, keeping every green sample. The
order of the samples within a line is not documented yet.
