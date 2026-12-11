// SPDX-License-Identifier: GPL-2.0
#include <linux/bitops.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/property.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/watchdog.h>

#define PON_POFF_REASON1		0x0c
#define PON_POFF_REASON1_PMIC_WD	BIT(2)
#define PON_POFF_REASON2		0x0d
#define PON_POFF_REASON2_UVLO		BIT(5)
#define PON_POFF_REASON2_OTST3		BIT(6)

#define PON_INT_RT_STS			0x10
#define PMIC_WD_BARK_STS_BIT		BIT(6)

#define PON_PMIC_WD_RESET_S1_TIMER	0x54
#define PON_PMIC_WD_RESET_S2_TIMER	0x55

#define PON_PMIC_WD_RESET_S2_CTL	0x56
#define RESET_TYPE_WARM			0x01
#define RESET_TYPE_SHUTDOWN		0x04
#define RESET_TYPE_HARD			0x07

#define PON_PMIC_WD_RESET_S2_CTL2	0x57
#define S2_RESET_EN_BIT			BIT(7)

#define PON_PMIC_WD_RESET_PET		0x58
#define WATCHDOG_PET_BIT		BIT(0)

/*
 * Gen3 PON (the PMK8550 PBS block at 0x800). The register layout, the 7-bit
 * timers and the S1/S2 split are those of the released OPLUS pmicwd driver
 * (qcom_pmicwd.h: QPNP_PON_GEN3_WD_RST_S1_TIMER .. +0x4c, ..._RST_PET +0x50,
 * QPNP_PON_WD_S1/S2_TIMER_MASK 0x7F, QPNP_PON_S2_CNTL_TYPE_MASK 0xF,
 * QPNP_PON_WD_EN BIT(7); qcom_pmicwd.c: qpnp_pon_wd_timer()).
 */
#define PON_PERPH_SUBTYPE		0x05
#define PON_GEN3_PBS			0x08

#define PON_PMIC_WD_RESET_S1_TIMER_GEN3	0x4c
#define PON_PMIC_WD_RESET_S2_TIMER_GEN3	0x4d
#define PON_PMIC_WD_RESET_S2_CTL_GEN3	0x4e
#define PON_PMIC_WD_RESET_S2_CTL2_GEN3	0x4f
#define PON_PMIC_WD_RESET_PET_GEN3	0x50
#define PON_GEN3_TIMER_MASK		0x7f
#define PON_S2_CNTL_TYPE_MASK		0x0f

/*
 * Gen3 reason registers: downstream qpnp-power-on.c addresses PON_REASON1 at
 * PON_OFFSET(subtype, 0x8, 0xC0), the warm-reset reason at 0xC2 and the POFF
 * reason at 0xC5 for every non-gen1 subtype; RT_STS stays at 0x10.
 */
#define PON_PON_REASON1_GEN3		0xc0
#define PON_WARM_RESET_REASON1_GEN3	0xc2
#define PON_POFF_REASON1_GEN3		0xc5

#define PM8916_WDT_DEFAULT_TIMEOUT	32
#define PM8916_WDT_MIN_TIMEOUT		1
#define PM8916_WDT_MAX_TIMEOUT		127

struct pm8916_wdt_data {
	bool gen3;
};

static const struct pm8916_wdt_data pm8916_wdt_data = { };
static const struct pm8916_wdt_data pmk8550_pbs_wdt_data = { .gen3 = true };

struct pm8916_wdt {
	struct regmap *regmap;
	struct watchdog_device wdev;
	u32 baseaddr;
};

static int pm8916_wdt_start(struct watchdog_device *wdev)
{
	struct pm8916_wdt *wdt = watchdog_get_drvdata(wdev);

	return regmap_update_bits(wdt->regmap,
				  wdt->baseaddr + PON_PMIC_WD_RESET_S2_CTL2,
				  S2_RESET_EN_BIT, S2_RESET_EN_BIT);
}

static int pm8916_wdt_stop(struct watchdog_device *wdev)
{
	struct pm8916_wdt *wdt = watchdog_get_drvdata(wdev);

	return regmap_update_bits(wdt->regmap,
				  wdt->baseaddr + PON_PMIC_WD_RESET_S2_CTL2,
				  S2_RESET_EN_BIT, 0);
}

static int pm8916_wdt_ping(struct watchdog_device *wdev)
{
	struct pm8916_wdt *wdt = watchdog_get_drvdata(wdev);

	return regmap_write(wdt->regmap, wdt->baseaddr + PON_PMIC_WD_RESET_PET,
			    WATCHDOG_PET_BIT);
}

static int pm8916_wdt_configure_timers(struct watchdog_device *wdev)
{
	struct pm8916_wdt *wdt = watchdog_get_drvdata(wdev);
	int err;

	err = regmap_write(wdt->regmap,
			   wdt->baseaddr + PON_PMIC_WD_RESET_S1_TIMER,
			   wdev->timeout - wdev->pretimeout);
	if (err)
		return err;

	return regmap_write(wdt->regmap,
			    wdt->baseaddr + PON_PMIC_WD_RESET_S2_TIMER,
			    wdev->pretimeout);
}

static int pm8916_wdt_set_timeout(struct watchdog_device *wdev,
				  unsigned int timeout)
{
	wdev->timeout = timeout;

	return pm8916_wdt_configure_timers(wdev);
}

static int pm8916_wdt_set_pretimeout(struct watchdog_device *wdev,
				     unsigned int pretimeout)
{
	wdev->pretimeout = pretimeout;

	return pm8916_wdt_configure_timers(wdev);
}

static irqreturn_t pm8916_wdt_isr(int irq, void *arg)
{
	struct pm8916_wdt *wdt = arg;
	int err, sts;

	err = regmap_read(wdt->regmap, wdt->baseaddr + PON_INT_RT_STS, &sts);
	if (err)
		return IRQ_HANDLED;

	if (sts & PMIC_WD_BARK_STS_BIT)
		watchdog_notify_pretimeout(&wdt->wdev);

	return IRQ_HANDLED;
}

static const struct watchdog_info pm8916_wdt_ident = {
	.options = WDIOF_SETTIMEOUT | WDIOF_KEEPALIVEPING | WDIOF_MAGICCLOSE |
		   WDIOF_OVERHEAT | WDIOF_CARDRESET | WDIOF_POWERUNDER,
	.identity = "QCOM PM8916 PON WDT",
};

static const struct watchdog_info pm8916_wdt_pt_ident = {
	.options = WDIOF_SETTIMEOUT | WDIOF_KEEPALIVEPING | WDIOF_MAGICCLOSE |
		   WDIOF_OVERHEAT | WDIOF_CARDRESET | WDIOF_POWERUNDER |
		   WDIOF_PRETIMEOUT,
	.identity = "QCOM PM8916 PON WDT",
};

static const struct watchdog_ops pm8916_wdt_ops = {
	.owner = THIS_MODULE,
	.start = pm8916_wdt_start,
	.stop = pm8916_wdt_stop,
	.ping = pm8916_wdt_ping,
	.set_timeout = pm8916_wdt_set_timeout,
	.set_pretimeout = pm8916_wdt_set_pretimeout,
};

/*
 * Entry 90 first test (F0731): arm the PMIC PON S2 watchdog at probe and never
 * pet it again. nord4.pmicwd=<seconds> selects it; 0, the default and the
 * daily's value, leaves every timer register untouched. nord4.pmicwd=off
 * clears only the S2 enable bit and reads it back (F0733), the A/B against
 * the 127-unit arm. Nothing registers a watchdog device, so no userspace
 * writer can pet or disarm it: the probe is the only actor and the PMIC timer
 * is the only way out.
 */
static unsigned int nord4_pmicwd_secs;
static bool nord4_pmicwd_off;

#ifndef MODULE
static int __init nord4_pmicwd_setup(char *str)
{
	int ret;

	if (!strcmp(str, "off")) {
		nord4_pmicwd_off = true;
		return 0;
	}

	ret = kstrtouint(str, 0, &nord4_pmicwd_secs);
	if (ret)
		pr_err("nord4.pmicwd: bad value '%s'\n", str);

	return 0;
}
early_param("nord4.pmicwd", nord4_pmicwd_setup);
#endif

static int pm8916_wdt_arm_gen3(struct device *dev, struct pm8916_wdt *wdt,
			       struct device *parent)
{
	unsigned int subtype, s1, s2, ctl, ctl2;
	unsigned int rb_s1, rb_s2, rb_ctl, rb_ctl2;
	unsigned int pon_reason, warm_reason, poff_reason, rt_sts;
	unsigned int secs = READ_ONCE(nord4_pmicwd_secs);
	unsigned int exp_s1, exp_s2;
	u32 base;
	int err;

	err = of_property_read_u32_index(parent->of_node, "reg", 1, &base);
	if (err)
		return dev_err_probe(dev, err, "no pbs reg in the PON parent\n");

	err = regmap_read(wdt->regmap, base + PON_PERPH_SUBTYPE, &subtype);
	if (err)
		goto read_fail;
	dev_info(dev, "PON base %#x subtype %#x\n", base, subtype);
	if (subtype != PON_GEN3_PBS) {
		dev_err(dev, "subtype %#x is not gen3 PBS (%#x), timers untouched\n",
			subtype, PON_GEN3_PBS);
		return 0;
	}

	err = regmap_read(wdt->regmap, base + PON_PMIC_WD_RESET_S1_TIMER_GEN3, &s1);
	if (err)
		goto read_fail;
	err = regmap_read(wdt->regmap, base + PON_PMIC_WD_RESET_S2_TIMER_GEN3, &s2);
	if (err)
		goto read_fail;
	err = regmap_read(wdt->regmap, base + PON_PMIC_WD_RESET_S2_CTL_GEN3, &ctl);
	if (err)
		goto read_fail;
	err = regmap_read(wdt->regmap, base + PON_PMIC_WD_RESET_S2_CTL2_GEN3, &ctl2);
	if (err)
		goto read_fail;
	err = regmap_read(wdt->regmap, base + PON_PON_REASON1_GEN3, &pon_reason);
	if (err)
		goto read_fail;
	err = regmap_read(wdt->regmap, base + PON_WARM_RESET_REASON1_GEN3, &warm_reason);
	if (err)
		goto read_fail;
	err = regmap_read(wdt->regmap, base + PON_POFF_REASON1_GEN3, &poff_reason);
	if (err)
		goto read_fail;
	err = regmap_read(wdt->regmap, base + PON_INT_RT_STS, &rt_sts);
	if (err)
		goto read_fail;

	dev_info(dev, "before: S1=%#x S2=%#x S2_CTL=%#x S2_CTL2=%#x\n",
		 s1, s2, ctl, ctl2);
	dev_info(dev, "before: PON_REASON=%#x WARM_RESET_REASON=%#x POFF_REASON1=%#x RT_STS=%#x\n",
		 pon_reason, warm_reason, poff_reason, rt_sts);

	if (nord4_pmicwd_off) {
		err = regmap_update_bits(wdt->regmap,
					 base + PON_PMIC_WD_RESET_S2_CTL2_GEN3,
					 S2_RESET_EN_BIT, 0);
		if (err)
			goto write_fail;
		err = regmap_read(wdt->regmap,
				  base + PON_PMIC_WD_RESET_S2_CTL2_GEN3, &ctl2);
		if (err)
			goto read_fail;
		dev_info(dev, "disarmed: S2_CTL2=%#x\n", ctl2);
		return 0;
	}

	if (!secs) {
		dev_info(dev, "nord4.pmicwd=0: inert, timers untouched\n");
		return 0;
	}
	if (secs > 2 * PON_GEN3_TIMER_MASK) {
		dev_err(dev, "nord4.pmicwd=%u exceeds %u\n", secs,
			2 * PON_GEN3_TIMER_MASK);
		return -EINVAL;
	}

	/* The stock pmicwd split: S2 up to 127 s, then S1 for the rest. */
	exp_s2 = min(secs, (unsigned int)PON_GEN3_TIMER_MASK);
	exp_s1 = secs - exp_s2;

	err = regmap_update_bits(wdt->regmap,
				 base + PON_PMIC_WD_RESET_S2_TIMER_GEN3,
				 PON_GEN3_TIMER_MASK, exp_s2);
	if (err)
		goto write_fail;
	err = regmap_update_bits(wdt->regmap,
				 base + PON_PMIC_WD_RESET_S1_TIMER_GEN3,
				 PON_GEN3_TIMER_MASK, exp_s1);
	if (err)
		goto write_fail;
	/*
	 * RESET_TYPE_HARD = 0x07, never SHUTDOWN = 0x04: qcom_pmicwd.c passes
	 * PON_POWER_OFF_HARD_RESET, which is PON_POWER_OFF_TYPE_HARD_RESET =
	 * 0x07 in include/dt-bindings/input/qcom,qpnp-power-on.h.
	 */
	err = regmap_update_bits(wdt->regmap,
				 base + PON_PMIC_WD_RESET_S2_CTL_GEN3,
				 PON_S2_CNTL_TYPE_MASK, RESET_TYPE_HARD);
	if (err)
		goto write_fail;
	err = regmap_update_bits(wdt->regmap,
				 base + PON_PMIC_WD_RESET_S2_CTL2_GEN3,
				 S2_RESET_EN_BIT, S2_RESET_EN_BIT);
	if (err)
		goto write_fail;
	err = regmap_update_bits(wdt->regmap,
				 base + PON_PMIC_WD_RESET_PET_GEN3,
				 WATCHDOG_PET_BIT, WATCHDOG_PET_BIT);
	if (err)
		goto write_fail;

	err = regmap_read(wdt->regmap, base + PON_PMIC_WD_RESET_S1_TIMER_GEN3, &rb_s1);
	if (err)
		goto rb_fail;
	err = regmap_read(wdt->regmap, base + PON_PMIC_WD_RESET_S2_TIMER_GEN3, &rb_s2);
	if (err)
		goto rb_fail;
	err = regmap_read(wdt->regmap, base + PON_PMIC_WD_RESET_S2_CTL_GEN3, &rb_ctl);
	if (err)
		goto rb_fail;
	err = regmap_read(wdt->regmap, base + PON_PMIC_WD_RESET_S2_CTL2_GEN3, &rb_ctl2);
	if (err)
		goto rb_fail;

	if ((rb_s1 & PON_GEN3_TIMER_MASK) != exp_s1 ||
	    (rb_s2 & PON_GEN3_TIMER_MASK) != exp_s2 ||
	    (rb_ctl & PON_S2_CNTL_TYPE_MASK) != RESET_TYPE_HARD ||
	    (rb_ctl2 & S2_RESET_EN_BIT) != S2_RESET_EN_BIT) {
		dev_emerg(dev, "readback S1=%#x S2=%#x S2_CTL=%#x S2_CTL2=%#x, expected %#x %#x %#x %#x: disabling\n",
			  rb_s1, rb_s2, rb_ctl, rb_ctl2, exp_s1, exp_s2,
			  (unsigned int)RESET_TYPE_HARD,
			  (unsigned int)S2_RESET_EN_BIT);
		regmap_update_bits(wdt->regmap,
				   base + PON_PMIC_WD_RESET_S2_CTL2_GEN3,
				   S2_RESET_EN_BIT, 0);
		return -EIO;
	}

	dev_info(dev, "armed: S1=%u S2=%u S2_CTL=%#x S2_CTL2=%#x, reset in %us, PET once, no further pet\n",
		 exp_s1, exp_s2, rb_ctl, rb_ctl2, secs);
	return 0;

rb_fail:
	dev_emerg(dev, "readback failed (%d): disabling\n", err);
	regmap_update_bits(wdt->regmap, base + PON_PMIC_WD_RESET_S2_CTL2_GEN3,
			   S2_RESET_EN_BIT, 0);
	return err;

write_fail:
	dev_err(dev, "register write failed: %d\n", err);
	return err;

read_fail:
	dev_err(dev, "register read failed: %d\n", err);
	return err;
}

static int pm8916_wdt_probe(struct platform_device *pdev)
{
	const struct pm8916_wdt_data *data;
	struct device *dev = &pdev->dev;
	struct pm8916_wdt *wdt;
	struct device *parent;
	unsigned int val;
	int err, irq;
	u8 poff[2];

	wdt = devm_kzalloc(dev, sizeof(*wdt), GFP_KERNEL);
	if (!wdt)
		return -ENOMEM;

	parent = dev->parent;

	/*
	 * The pm8916-pon-wdt is a child of the pon device, which is a child
	 * of the pm8916 mfd device. We want access to the pm8916 registers.
	 * Retrieve regmap from pm8916 (parent->parent) and base address
	 * from pm8916-pon (pon).
	 */
	wdt->regmap = dev_get_regmap(parent->parent, NULL);
	if (!wdt->regmap) {
		dev_err(dev, "failed to locate regmap\n");
		return -ENODEV;
	}

	data = of_device_get_match_data(dev);
	if (data && data->gen3)
		return pm8916_wdt_arm_gen3(dev, wdt, parent);

	err = device_property_read_u32(parent, "reg", &wdt->baseaddr);
	if (err) {
		dev_err(dev, "failed to get pm8916-pon address\n");
		return err;
	}

	irq = platform_get_irq(pdev, 0);
	if (irq > 0) {
		err = devm_request_irq(dev, irq, pm8916_wdt_isr, 0,
				       "pm8916_wdt", wdt);
		if (err)
			return err;

		wdt->wdev.info = &pm8916_wdt_pt_ident;
	} else {
		if (irq == -EPROBE_DEFER)
			return -EPROBE_DEFER;

		wdt->wdev.info = &pm8916_wdt_ident;
	}

	err = regmap_bulk_read(wdt->regmap, wdt->baseaddr + PON_POFF_REASON1,
			       &poff, ARRAY_SIZE(poff));
	if (err) {
		dev_err(dev, "failed to read POFF reason: %d\n", err);
		return err;
	}

	dev_dbg(dev, "POFF reason: %#x %#x\n", poff[0], poff[1]);
	if (poff[0] & PON_POFF_REASON1_PMIC_WD)
		wdt->wdev.bootstatus |= WDIOF_CARDRESET;
	if (poff[1] & PON_POFF_REASON2_UVLO)
		wdt->wdev.bootstatus |= WDIOF_POWERUNDER;
	if (poff[1] & PON_POFF_REASON2_OTST3)
		wdt->wdev.bootstatus |= WDIOF_OVERHEAT;

	err = regmap_read(wdt->regmap, wdt->baseaddr + PON_PMIC_WD_RESET_S2_CTL2,
			  &val);
	if (err)  {
		dev_err(dev, "failed to check if watchdog is active: %d\n", err);
		return err;
	}
	if (val & S2_RESET_EN_BIT)
		set_bit(WDOG_HW_RUNNING, &wdt->wdev.status);

	/* Configure watchdog to hard-reset mode */
	err = regmap_write(wdt->regmap,
			   wdt->baseaddr + PON_PMIC_WD_RESET_S2_CTL,
			   RESET_TYPE_HARD);
	if (err) {
		dev_err(dev, "failed configure watchdog\n");
		return err;
	}

	wdt->wdev.ops = &pm8916_wdt_ops;
	wdt->wdev.parent = dev;
	wdt->wdev.min_timeout = PM8916_WDT_MIN_TIMEOUT;
	wdt->wdev.max_timeout = PM8916_WDT_MAX_TIMEOUT;
	wdt->wdev.timeout = PM8916_WDT_DEFAULT_TIMEOUT;
	wdt->wdev.pretimeout = 0;
	watchdog_set_drvdata(&wdt->wdev, wdt);
	platform_set_drvdata(pdev, wdt);

	watchdog_init_timeout(&wdt->wdev, 0, dev);
	pm8916_wdt_configure_timers(&wdt->wdev);

	return devm_watchdog_register_device(dev, &wdt->wdev);
}

static int __maybe_unused pm8916_wdt_suspend(struct device *dev)
{
	struct pm8916_wdt *wdt = dev_get_drvdata(dev);

	if (watchdog_active(&wdt->wdev))
		return pm8916_wdt_stop(&wdt->wdev);

	return 0;
}

static int __maybe_unused pm8916_wdt_resume(struct device *dev)
{
	struct pm8916_wdt *wdt = dev_get_drvdata(dev);

	if (watchdog_active(&wdt->wdev))
		return pm8916_wdt_start(&wdt->wdev);

	return 0;
}

static SIMPLE_DEV_PM_OPS(pm8916_wdt_pm_ops, pm8916_wdt_suspend,
			 pm8916_wdt_resume);

static const struct of_device_id pm8916_wdt_id_table[] = {
	{ .compatible = "qcom,pm8916-wdt", .data = &pm8916_wdt_data },
	{ .compatible = "qcom,pmk8550-pbs-wdt", .data = &pmk8550_pbs_wdt_data },
	{ }
};
MODULE_DEVICE_TABLE(of, pm8916_wdt_id_table);

static struct platform_driver pm8916_wdt_driver = {
	.probe = pm8916_wdt_probe,
	.driver = {
		.name = "pm8916-wdt",
		.of_match_table = pm8916_wdt_id_table,
		.pm = &pm8916_wdt_pm_ops,
	},
};
module_platform_driver(pm8916_wdt_driver);

MODULE_AUTHOR("Loic Poulain <loic.poulain@linaro.org>");
MODULE_DESCRIPTION("Qualcomm pm8916 watchdog driver");
MODULE_LICENSE("GPL v2");
