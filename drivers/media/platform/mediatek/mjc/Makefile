# SPDX-License-Identifier: GPL-2.0-only
# Standalone/in-tree object list for the MT6797 MJC execution core.
mtk-mjc-y := mtk-mjc-core.o mtk-mjc-program.o
mtk-mjc-$(CONFIG_MTK_MJC_DEBUG) += mtk-mjc-debug.o
obj-$(CONFIG_MTK_MJC) += mtk-mjc.o

obj-$(CONFIG_MTK_MJC_KUNIT_TEST) += tests/
