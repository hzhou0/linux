// SPDX-License-Identifier: GPL-2.0-only
/*
 * Charge used during suspend-to-idle
 *
 * TODO: sleep-current is a workaround, remove it.
 * It is a test for finding out why the phone uses more in sleep than Android.
 * An ammeter would replace it.
 *
 * Falling asleep and waking up draw far more than sleeping does. To leave them
 * out, this reads the battery's charge counter after nearly all devices have
 * suspended, and again before they resume. The results of the last sleep are in
 * /sys/module/sleep_current/parameters/.
 */

#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/power_supply.h>

static char *supply = "battery";
module_param(supply, charp, 0444);
MODULE_PARM_DESC(supply, "Power supply with the charge counter");

static unsigned int settle_ms = 3000;
module_param(settle_ms, uint, 0644);
MODULE_PARM_DESC(settle_ms, "Time for the counter to catch up before the first reading");

static unsigned int sleeps;
module_param(sleeps, uint, 0444);
MODULE_PARM_DESC(sleeps, "Number of sleeps measured");

static int error;
module_param(error, int, 0444);
MODULE_PARM_DESC(error, "Error of the last sleep's readings");

static int settle_uah;
module_param(settle_uah, int, 0444);
MODULE_PARM_DESC(settle_uah, "Charge used while settling");

static int charge_uah;
module_param(charge_uah, int, 0444);
MODULE_PARM_DESC(charge_uah, "Charge used in the last sleep");

static unsigned long long time_us;
module_param(time_us, ullong, 0444);
MODULE_PARM_DESC(time_us, "Length of the last sleep");

static int irqs[8];
static unsigned int nr_irqs;
module_param_array(irqs, int, &nr_irqs, 0644);
MODULE_PARM_DESC(irqs, "Interrupts to look at on waking up");

static int irq_states[ARRAY_SIZE(irqs)];
module_param_array(irq_states, int, NULL, 0444);
MODULE_PARM_DESC(irq_states, "Their states after the last sleep: 1 pending, 2 masked");

static struct platform_device *sleep_current_pdev;
static struct power_supply *battery;
static int start_uah;
static ktime_t start;

static int sleep_current_read(int *uah)
{
	union power_supply_propval val = {};
	int ret;

	ret = power_supply_get_property(battery, POWER_SUPPLY_PROP_CHARGE_NOW, &val);
	*uah = val.intval;

	return ret;
}

static int sleep_current_irq_state(unsigned int irq)
{
	bool pending, masked;
	int ret;

	ret = irq_get_irqchip_state(irq, IRQCHIP_STATE_PENDING, &pending);
	if (ret)
		return ret;
	ret = irq_get_irqchip_state(irq, IRQCHIP_STATE_MASKED, &masked);
	if (ret)
		return ret;

	return pending | masked << 1;
}

static int sleep_current_suspend(struct device *dev)
{
	int before;

	error = sleep_current_read(&before);
	msleep(settle_ms);
	error = error ?: sleep_current_read(&start_uah);
	start = ktime_get_boottime();
	settle_uah = before - start_uah;

	/* A failed reading shows up in the results, and doesn't stop the sleep. */
	return 0;
}

static int sleep_current_resume(struct device *dev)
{
	ktime_t end = ktime_get_boottime();
	unsigned int i;
	int uah;

	for (i = 0; i < nr_irqs; i++)
		irq_states[i] = sleep_current_irq_state(irqs[i]);

	error = error ?: sleep_current_read(&uah);
	charge_uah = error ? 0 : start_uah - uah;
	time_us = ktime_us_delta(end, start);
	sleeps++;

	return 0;
}

static const struct dev_pm_ops sleep_current_pm_ops = {
	NOIRQ_SYSTEM_SLEEP_PM_OPS(sleep_current_suspend, sleep_current_resume)
};

static struct platform_driver sleep_current_driver = {
	.driver = {
		.name = "sleep-current",
		.pm = pm_sleep_ptr(&sleep_current_pm_ops),
	},
};

static int __init sleep_current_init(void)
{
	int ret;

	battery = power_supply_get_by_name(supply);
	if (!battery)
		return -ENODEV;

	ret = platform_driver_register(&sleep_current_driver);
	if (ret)
		goto err_put;

	sleep_current_pdev = platform_device_register_simple("sleep-current",
							     PLATFORM_DEVID_NONE,
							     NULL, 0);
	if (IS_ERR(sleep_current_pdev)) {
		ret = PTR_ERR(sleep_current_pdev);
		goto err_driver;
	}

	/* Devices suspend in reverse order, so the front of the list is last. */
	ret = device_move(&sleep_current_pdev->dev, &platform_bus,
			  DPM_ORDER_DEV_AFTER_PARENT);
	if (ret)
		goto err_device;

	return 0;

err_device:
	platform_device_unregister(sleep_current_pdev);
err_driver:
	platform_driver_unregister(&sleep_current_driver);
err_put:
	power_supply_put(battery);
	return ret;
}
module_init(sleep_current_init);

static void __exit sleep_current_exit(void)
{
	platform_device_unregister(sleep_current_pdev);
	platform_driver_unregister(&sleep_current_driver);
	power_supply_put(battery);
}
module_exit(sleep_current_exit);

MODULE_DESCRIPTION("Charge used during suspend-to-idle");
MODULE_LICENSE("GPL");
