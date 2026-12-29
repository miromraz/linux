# SPDX-License-Identifier: GPL-2.0-only
# Makefile for Qualcomm CAMSS driver

# camss-vfe-17x-trace.h
CFLAGS_camss-vfe-17x.o := -I$(src)

qcom-camss-objs += \
		camss.o \
		camss-csid.o \
		camss-csid-4-1.o \
		camss-csid-4-7.o \
		camss-csid-340.o \
		camss-csid-680.o \
		camss-csid-gen2.o \
		camss-csid-gen3.o \
		camss-csiphy.o \
		camss-csiphy-2ph-1-0.o \
		camss-csiphy-3ph-1-0.o \
		camss-format.o \
		camss-ispif.o \
		camss-tpg.o \
		camss-tpg-gen1.o \
		camss-vfe.o \
		camss-vfe-stats.o \
	camss-vfe-params.o \
		camss-vfe-4-1.o \
		camss-vfe-4-7.o \
		camss-vfe-4-8.o \
		camss-vfe-17x.o \
		camss-vfe-340.o \
		camss-vfe-480.o \
		camss-vfe-680.o \
		camss-vfe-gen1.o \
		camss-vfe-gen3.o \
		camss-vfe-vbif.o \
		camss-video.o

qcom-camss-$(CONFIG_VIDEO_QCOM_CAMSS_IFE_KUNIT_TEST) += camss-vfe-ife-test.o camss-vfe-slot-test.o

obj-$(CONFIG_VIDEO_QCOM_CAMSS) += qcom-camss.o

obj-$(CONFIG_VIDEO_QCOM_CAMSS_STATS_KUNIT_TEST) += camss-vfe-stats-pack-test.o
