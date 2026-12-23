/* SPDX-License-Identifier: (GPL-2.0-only OR BSD-2-Clause) */
/*
 * Copyright (c) 2026 Miroslav Mraz
 */

#ifndef _DT_BINDINGS_RESET_MT6797_WDT_H
#define _DT_BINDINGS_RESET_MT6797_WDT_H

/*
 * TOPRGU (watchdog) software reset lines, indexed by WDT_SWSYSRST bit.
 * Only the lines with a user are described; the SoC reserves the other lines
 * for other subsystems. The controller exposes lines 0 to 12.
 */
#define MT6797_TOPRGU_PWRAP_SPICTL_RST	11
#define MT6797_TOPRGU_CONMCU_SW_RST	12

#define MT6797_TOPRGU_SW_RST_NUM	13

#endif /* _DT_BINDINGS_RESET_MT6797_WDT_H */
