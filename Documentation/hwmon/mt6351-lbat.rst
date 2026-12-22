.. SPDX-License-Identifier: GPL-2.0

Kernel driver mt6351-lbat
=========================

Supported chips:

  * MediaTek MT6351 PMIC

    Prefix: 'mt6351_lbat'

Description
-----------

The PMIC compares the battery voltage against two thresholds in hardware. When
the voltage falls below the low one, the driver limits every CPU to its lowest
frequency, until the voltage rises above the high one.

Sysfs entries
-------------

================= =============================================================
in0_input         Battery voltage (mV)
in0_min           Voltage below which the CPUs are throttled (mV), default 3250
in0_max           Voltage above which the limit is removed (mV), default 3400
in0_min_alarm     1 while the CPUs are throttled
================= =============================================================
