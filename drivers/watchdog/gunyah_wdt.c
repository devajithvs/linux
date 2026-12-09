// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <linux/arm-smccc.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/init.h>
#include <linux/irqflags.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/processor.h>
#include <linux/reboot.h>
#include <linux/smp.h>
#include <linux/string.h>
#include <linux/timer.h>
#include <linux/watchdog.h>

#define GUNYAH_WDT_SMCCC_CALL_VAL(func_id) \
	ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL, ARM_SMCCC_SMC_32,\
			   ARM_SMCCC_OWNER_VENDOR_HYP, func_id)

/* SMCCC function IDs for watchdog operations */
#define GUNYAH_WDT_CONTROL   GUNYAH_WDT_SMCCC_CALL_VAL(0x0005)
#define GUNYAH_WDT_STATUS    GUNYAH_WDT_SMCCC_CALL_VAL(0x0006)
#define GUNYAH_WDT_PING      GUNYAH_WDT_SMCCC_CALL_VAL(0x0007)
#define GUNYAH_WDT_SET_TIME  GUNYAH_WDT_SMCCC_CALL_VAL(0x0008)

/*
 * Control values for GUNYAH_WDT_CONTROL.
 * Bit 0 is used to enable or disable the watchdog. If this bit is set,
 * then the watchdog is enabled and vice versa.
 * Bit 1 should always be set to 1 as this bit is reserved in Gunyah and
 * it's expected to be 1.
 */
#define WDT_CTRL_ENABLE  (BIT(1) | BIT(0))
#define WDT_CTRL_DISABLE BIT(1)

enum gunyah_error {
	GUNYAH_ERROR_OK				= 0,
	GUNYAH_ERROR_UNIMPLEMENTED		= -1,
	GUNYAH_ERROR_ARG_INVAL			= 1,
};

/**
 * gunyah_error_remap() - Remap Gunyah hypervisor errors into a Linux error code
 * @gunyah_error: Gunyah hypercall return value
 */
static inline int gunyah_error_remap(enum gunyah_error gunyah_error)
{
	switch (gunyah_error) {
	case GUNYAH_ERROR_OK:
		return 0;
	case GUNYAH_ERROR_UNIMPLEMENTED:
		return -EOPNOTSUPP;
	default:
		return -EINVAL;
	}
}

static int gunyah_wdt_call(unsigned long func_id, unsigned long arg1,
			   unsigned long arg2)
{
	struct arm_smccc_res res;

	arm_smccc_1_1_smc(func_id, arg1, arg2, &res);
	return gunyah_error_remap(res.a0);
}

static int gunyah_wdt_start(struct watchdog_device *wdd)
{
	unsigned int timeout_ms;
	struct device *dev = wdd->parent;
	int ret;

	ret = gunyah_wdt_call(GUNYAH_WDT_CONTROL, WDT_CTRL_DISABLE, 0);
	if (ret && watchdog_active(wdd)) {
		dev_err(dev, "%s: Failed to stop gunyah wdt %d\n", __func__, ret);
		return ret;
	}

	timeout_ms = wdd->timeout * 1000;
	ret = gunyah_wdt_call(GUNYAH_WDT_SET_TIME, timeout_ms, timeout_ms);
	if (ret) {
		dev_err(dev, "%s: Failed to set timeout for gunyah wdt %d\n",
			__func__, ret);
		return ret;
	}

	ret = gunyah_wdt_call(GUNYAH_WDT_CONTROL, WDT_CTRL_ENABLE, 0);
	if (ret)
		dev_err(dev, "%s: Failed to start gunyah wdt %d\n", __func__, ret);

	return ret;
}

static int gunyah_wdt_stop(struct watchdog_device *wdd)
{
	return gunyah_wdt_call(GUNYAH_WDT_CONTROL, WDT_CTRL_DISABLE, 0);
}

static int gunyah_wdt_ping(struct watchdog_device *wdd)
{
	return gunyah_wdt_call(GUNYAH_WDT_PING, 0, 0);
}

/*
 * Unattended-boot watchdog gate (F0338, ADR-0014). A RAM-booted test image
 * that hangs before userspace must come back to boot_b on its own. The Gunyah
 * watchdog is the only hardware watchdog this SoC exposes to Linux, and probe
 * stops the one the bootloader left armed (below). With nord4.wdt_arm on a
 * test cmdline, arm it here and feed it from a kernel timer: a hang that stops
 * timers, including one with interrupts disabled, stops the pings and the
 * hypervisor resets the phone.
 *
 * Both hooks are inert without their cmdline parameter, so no image that does
 * not ask for them changes behaviour. The feed is a timer rather than the
 * watchdog core's boot handler because that handler needs
 * CONFIG_WATCHDOG_HANDLE_BOOT_ENABLED and CONFIG_WATCHDOG_OPEN_TIMEOUT=0.
 */
static bool arm_at_boot;
static struct timer_list ping_timer;
static struct watchdog_device *ping_wdd;

static int __init nord4_wdt_arm_setup(char *str)
{
	return kstrtobool(str, &arm_at_boot);
}
early_param("nord4.wdt_arm", nord4_wdt_arm_setup);

static void gunyah_wdt_ping_timer(struct timer_list *t)
{
	int ret = gunyah_wdt_ping(ping_wdd);

	if (ret)
		pr_crit("gunyah-wdt: ping failed (%d), the phone will reset\n",
			ret);
	mod_timer(t, jiffies + msecs_to_jiffies(ping_wdd->timeout * 1000 / 3));
}

/*
 * nord4.hang=soft  spins with interrupts on (softlockup_panic makes it a
 *                  panic, panic=5 resets);
 * nord4.hang=irq   hangs every CPU with interrupts off, so only a hardware
 *                  watchdog can recover it.
 */
static char *hang_mode;

static int __init nord4_hang_setup(char *str)
{
	hang_mode = str;
	return 0;
}
early_param("nord4.hang", nord4_hang_setup);

static void nord4_hang_cpu(void *unused)
{
	local_irq_disable();
	for (;;)
		cpu_relax();
}

static int __init nord4_hang_init(void)
{
	if (!hang_mode)
		return 0;

	pr_emerg("nord4: deliberate test hang (%s); a watchdog reset must follow\n",
		 hang_mode);

	if (!strcmp(hang_mode, "soft")) {
		for (;;)
			cpu_relax();
	}

	smp_call_function(nord4_hang_cpu, NULL, 0);
	local_irq_disable();
	for (;;)
		cpu_relax();
}
late_initcall(nord4_hang_init);

/*
 * Unattended-reset dead-man (F0683). A userspace-detected wedge has no usable
 * reset on this phone: the armed Gunyah vWDT did not bite a live AP, and with
 * max_hw_heartbeat_ms unset the watchdog core does not ping either. This timer
 * lives only in the kernel: nord4.deadman=<seconds> arms it at boot, and when
 * the deadline passes it calls emergency_restart() from softirq, so no process
 * exec, systemd or D-Bus is involved.
 *
 * Writing deadman_secs re-arms from now (0 disarms), which lets a long test
 * extend its deadline instead of going bare. With no parameter and no write
 * the hook does nothing, so the daily image carries dead code only.
 *
 * Limit, stated: a CPU set with interrupts off on every core cannot run it;
 * that class needs a hardware watchdog.
 */
static unsigned int deadman_secs;
static bool deadman_on;
static bool deadman_ready;
static struct timer_list deadman_timer;

static void nord4_deadman_fire(struct timer_list *t)
{
	if (!READ_ONCE(deadman_on))
		return;

	pr_emerg("nord4-deadman: deadline passed (%us), emergency restart\n",
		 READ_ONCE(deadman_secs));
	emergency_restart();
}

static void nord4_deadman_rearm(unsigned int secs)
{
	WRITE_ONCE(deadman_secs, secs);

	if (!secs) {
		WRITE_ONCE(deadman_on, false);
		timer_delete_sync(&deadman_timer);
		pr_info("nord4-deadman: disarmed\n");
		return;
	}

	WRITE_ONCE(deadman_on, true);
	mod_timer(&deadman_timer, jiffies + (unsigned long)secs * HZ);
	pr_info("nord4-deadman: armed, restart in %us unless re-armed\n", secs);
}

static int nord4_deadman_set(const char *val, const struct kernel_param *kp)
{
	unsigned int secs;
	int ret;

	if (!READ_ONCE(deadman_ready))
		return -EAGAIN;

	ret = kstrtouint(val, 0, &secs);
	if (ret)
		return ret;

	nord4_deadman_rearm(secs);
	return 0;
}

static const struct kernel_param_ops nord4_deadman_ops = {
	.set = nord4_deadman_set,
	.get = param_get_uint,
};
module_param_cb(deadman_secs, &nord4_deadman_ops, &deadman_secs, 0644);
MODULE_PARM_DESC(deadman_secs,
		 "Seconds until emergency_restart; write to re-arm from now, 0 disarms");

static int __init nord4_deadman_setup(char *str)
{
	unsigned int secs;
	int ret;

	ret = kstrtouint(str, 0, &secs);
	if (ret)
		return ret;

	deadman_secs = secs;
	return 0;
}
early_param("nord4.deadman", nord4_deadman_setup);

static int __init nord4_deadman_init(void)
{
	timer_setup(&deadman_timer, nord4_deadman_fire, 0);
	WRITE_ONCE(deadman_ready, true);

	if (deadman_secs)
		nord4_deadman_rearm(deadman_secs);

	return 0;
}
late_initcall(nord4_deadman_init);

static int gunyah_wdt_set_timeout(struct watchdog_device *wdd,
				  unsigned int timeout_sec)
{
	wdd->timeout = timeout_sec;

	if (watchdog_active(wdd))
		return gunyah_wdt_start(wdd);

	return 0;
}

static int gunyah_wdt_get_time_since_last_ping(void)
{
	struct arm_smccc_res res;

	arm_smccc_1_1_smc(GUNYAH_WDT_STATUS, 0, 0, &res);
	if (res.a0)
		return gunyah_error_remap(res.a0);

	return res.a2 / 1000;
}

static unsigned int gunyah_wdt_get_timeleft(struct watchdog_device *wdd)
{
	int seconds_since_last_ping;

	seconds_since_last_ping = gunyah_wdt_get_time_since_last_ping();
	if (seconds_since_last_ping < 0 ||
	    seconds_since_last_ping > wdd->timeout)
		return 0;

	return wdd->timeout - seconds_since_last_ping;
}

static int gunyah_wdt_restart(struct watchdog_device *wdd,
			      unsigned long action, void *data)
{
	/* Set timeout to 1ms and send a ping */
	gunyah_wdt_call(GUNYAH_WDT_CONTROL, WDT_CTRL_DISABLE, 0);
	gunyah_wdt_call(GUNYAH_WDT_SET_TIME, 1, 1);
	gunyah_wdt_call(GUNYAH_WDT_CONTROL, WDT_CTRL_ENABLE, 0);
	gunyah_wdt_call(GUNYAH_WDT_PING, 0, 0);

	/* Wait to make sure reset occurs */
	mdelay(100);

	return 0;
}

static const struct watchdog_info gunyah_wdt_info = {
	.identity = "Gunyah Watchdog",
	.options = WDIOF_SETTIMEOUT
		 | WDIOF_KEEPALIVEPING
		 | WDIOF_MAGICCLOSE,
};

static const struct watchdog_ops gunyah_wdt_ops = {
	.owner = THIS_MODULE,
	.start = gunyah_wdt_start,
	.stop = gunyah_wdt_stop,
	.ping = gunyah_wdt_ping,
	.set_timeout = gunyah_wdt_set_timeout,
	.get_timeleft = gunyah_wdt_get_timeleft,
	.restart = gunyah_wdt_restart
};

static int gunyah_wdt_probe(struct platform_device *pdev)
{
	struct watchdog_device *wdd;
	struct device *dev = &pdev->dev;
	int ret;

	ret = gunyah_wdt_call(GUNYAH_WDT_STATUS, 0, 0);
	if (ret == -EOPNOTSUPP)
		return -ENODEV;

	if (ret)
		return dev_err_probe(dev, ret, "status check failed\n");

	wdd = devm_kzalloc(dev, sizeof(*wdd), GFP_KERNEL);
	if (!wdd)
		return -ENOMEM;

	wdd->info = &gunyah_wdt_info;
	wdd->ops = &gunyah_wdt_ops;
	wdd->parent = dev;

	/*
	 * Although Gunyah expects 16-bit unsigned int values as timeout values
	 * in milliseconds, values above 0x8000 are reserved. This limits the
	 * max timeout value to 32 seconds.
	 */
	wdd->max_timeout = 32; /* seconds */
	wdd->min_timeout = 1; /* seconds */
	wdd->timeout = wdd->max_timeout;

	gunyah_wdt_stop(wdd);

	if (arm_at_boot) {
		ret = gunyah_wdt_start(wdd);
		if (ret)
			dev_err(dev, "nord4.wdt_arm: start failed (%d)\n", ret);
		else {
			ping_wdd = wdd;
			timer_setup(&ping_timer, gunyah_wdt_ping_timer, 0);
			mod_timer(&ping_timer, jiffies +
				  msecs_to_jiffies(wdd->timeout * 1000 / 3));
			dev_info(dev, "armed at boot: %us timeout, ping every %us\n",
				 wdd->timeout, wdd->timeout / 3);
		}
	}

	platform_set_drvdata(pdev, wdd);
	watchdog_set_restart_priority(wdd, 0);

	return devm_watchdog_register_device(dev, wdd);
}

static void gunyah_wdt_remove(struct platform_device *pdev)
{
	struct watchdog_device *wdd = platform_get_drvdata(pdev);

	if (ping_wdd) {
		timer_delete_sync(&ping_timer);
		ping_wdd = NULL;
	}
	gunyah_wdt_stop(wdd);
}

static int gunyah_wdt_suspend(struct device *dev)
{
	struct watchdog_device *wdd = dev_get_drvdata(dev);

	if (watchdog_active(wdd))
		gunyah_wdt_stop(wdd);

	return 0;
}

static int gunyah_wdt_resume(struct device *dev)
{
	struct watchdog_device *wdd = dev_get_drvdata(dev);

	if (watchdog_active(wdd))
		gunyah_wdt_start(wdd);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(gunyah_wdt_pm_ops, gunyah_wdt_suspend, gunyah_wdt_resume);

/*
 * Gunyah watchdog is a vendor-specific hypervisor interface provided by the
 * Gunyah hypervisor. Using QCOM SCM driver to detect Gunyah watchdog SMCCC
 * hypervisor service and register platform device when the service is available
 * allows this driver to operate independently of the devicetree and avoids
 * adding the non-hardware nodes to the devicetree.
 */
static const struct platform_device_id gunyah_wdt_id[] = {
	{ .name = "gunyah-wdt" },
	{}
};
MODULE_DEVICE_TABLE(platform, gunyah_wdt_id);

static struct platform_driver gunyah_wdt_driver = {
	.driver = {
		.name = "gunyah-wdt",
		.pm = pm_sleep_ptr(&gunyah_wdt_pm_ops),
	},
	.id_table = gunyah_wdt_id,
	.probe = gunyah_wdt_probe,
	.remove = gunyah_wdt_remove,
};

module_platform_driver(gunyah_wdt_driver);

MODULE_DESCRIPTION("Gunyah Watchdog Driver");
MODULE_LICENSE("GPL");
