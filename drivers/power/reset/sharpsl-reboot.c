// SPDX-License-Identifier: GPL-2.0-only
/*
 * Restart and power off for the PXA25x Sharp SL series handhelds
 *
 * Copyright (c) 2004-2005 Richard Purdie
 * Copyright (c) 2005 Dirk Opfer
 *
 * Power off is a reset after which the Sharp boot loader is expected to
 * halt (inferred, not confirmed on a board). On some models the boot
 * loader tells a restart from a power off by a signal the kernel leaves
 * before the reset.
 */

#include <linux/err.h>
#include <linux/leds.h>
#include <linux/mod_devicetable.h>
#include <linux/notifier.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/reboot.h>
#include <linux/slab.h>
#include <linux/soc/pxa/smemc.h>

/* MSC0 upper half as the SL-6000 boot loader sets it, and its restart code */
#define SHARPSL_MSC0_BOOT	0x7ff00000
#define SHARPSL_MSC0_RESTART	0x7ee00000
#define SHARPSL_MSC0_HI		0xffff0000

struct sharpsl_reboot_data {
	bool led;
	bool msc0;
};

struct sharpsl_reboot {
	const struct sharpsl_reboot_data *data;
	struct led_classdev *led;
	bool powering_off;
};

/*
 * Interrupts are off by now, so a deferred brightness change or a
 * blink in progress would never be carried out. The driver's
 * non-sleeping operation sets the level directly.
 */
static void sharpsl_reboot_set_led(struct sharpsl_reboot *priv, bool on)
{
	if (priv->led)
		priv->led->brightness_set(priv->led,
					  on ? priv->led->max_brightness : LED_OFF);
}

static int sharpsl_reboot_restart(struct sys_off_data *data)
{
	struct sharpsl_reboot *priv = data->cb_data;
	u32 msc0;

	/* Power off runs the restart handlers too; leave the stay-off signal. */
	if (priv->powering_off)
		return NOTIFY_DONE;

	sharpsl_reboot_set_led(priv, true);

	if (priv->data->msc0) {
		msc0 = pxa_smemc_msc_read(0);
		if ((msc0 & SHARPSL_MSC0_HI) == SHARPSL_MSC0_BOOT)
			pxa_smemc_msc_write(0, (msc0 & ~SHARPSL_MSC0_HI) |
					    SHARPSL_MSC0_RESTART);
	}

	return NOTIFY_DONE;
}

static int sharpsl_reboot_power_off(struct sys_off_data *data)
{
	struct sharpsl_reboot *priv = data->cb_data;

	priv->powering_off = true;

	/*
	 * A trigger may have lit the LED again after leds-gpio switched it
	 * off at shutdown, or retain-state-shutdown kept it lit; the boot
	 * loader would read either as a restart request.
	 */
	sharpsl_reboot_set_led(priv, false);

	do_kernel_restart(NULL);

	return NOTIFY_DONE;
}

static int sharpsl_reboot_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sharpsl_reboot *priv;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->data = device_get_match_data(dev);
	if (!priv->data)
		return -ENODEV;

	if (priv->data->led) {
		if (!IS_ENABLED(CONFIG_LEDS_CLASS))
			return dev_err_probe(dev, -ENODEV,
					     "LED support is not built in\n");
		priv->led = devm_of_led_get(dev, 0);
		if (IS_ERR(priv->led))
			return dev_err_probe(dev, PTR_ERR(priv->led),
					     "failed to get LED\n");
		if (!priv->led->brightness_set)
			return dev_err_probe(dev, -EINVAL,
					     "LED cannot be set without sleeping\n");
	}

	/* Ahead of the handlers that do the reset. */
	if (priv->data->led || priv->data->msc0) {
		ret = devm_register_sys_off_handler(dev, SYS_OFF_MODE_RESTART,
						    SYS_OFF_PRIO_HIGH,
						    sharpsl_reboot_restart, priv);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to register restart handler\n");
	}

	ret = devm_register_sys_off_handler(dev, SYS_OFF_MODE_POWER_OFF,
					    SYS_OFF_PRIO_DEFAULT,
					    sharpsl_reboot_power_off, priv);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to register power-off handler\n");

	return 0;
}

static const struct sharpsl_reboot_data sharpsl_corgi_data = {
};

static const struct sharpsl_reboot_data sharpsl_shepherd_data = {
	.led = true,
};

static const struct sharpsl_reboot_data sharpsl_tosa_data = {
	.msc0 = true,
};

static const struct of_device_id sharpsl_reboot_of_match[] = {
	{ .compatible = "sharp,corgi-reboot", .data = &sharpsl_corgi_data },
	{ .compatible = "sharp,shepherd-reboot", .data = &sharpsl_shepherd_data },
	{ .compatible = "sharp,tosa-reboot", .data = &sharpsl_tosa_data },
	{ }
};

static struct platform_driver sharpsl_reboot_driver = {
	.driver = {
		.name = "sharpsl-reboot",
		.of_match_table = sharpsl_reboot_of_match,
		.suppress_bind_attrs = true,
	},
	.probe = sharpsl_reboot_probe,
};
builtin_platform_driver(sharpsl_reboot_driver);
