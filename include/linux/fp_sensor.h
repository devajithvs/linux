/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_FP_SENSOR_H
#define _LINUX_FP_SENSOR_H

#include <linux/kconfig.h>
#include <linux/types.h>

#if IS_REACHABLE(CONFIG_FP_SENSOR)
int fp_sensor_power_on(void);
int fp_sensor_reset(void);
int fp_sensor_power_reset(void);
int fp_sensor_power_off(void);
#else
static inline int fp_sensor_power_on(void) { return -ENODEV; }
static inline int fp_sensor_reset(void) { return -ENODEV; }
static inline int fp_sensor_power_reset(void) { return -ENODEV; }
static inline int fp_sensor_power_off(void) { return -ENODEV; }
#endif

#endif /* _LINUX_FP_SENSOR_H */
