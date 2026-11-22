// SPDX-License-Identifier: GPL-2.0-only
/*
 * Charge control for the main cell of Sharp SL series handhelds
 *
 * Copyright (c) 2004-2005 Richard Purdie
 * Copyright (C) 2009 Thomas Kunze
 * Copyright (c) 2005 Dirk Opfer
 * Copyright (c) 2008 Dmitry Baryshkov
 *
 * The state machine follows the Sharp SL charge control in
 * arch/arm/mach-pxa/sharpsl_pm.c (Richard Purdie) and the SL-5500 and
 * SL-6000 battery drivers (Thomas Kunze, Dirk Opfer, Dmitry Baryshkov).
 */

#include <linux/delay.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/iio/consumer.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/reboot.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/suspend.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

/* Charger restart and settle time before charge-full is valid (vendor) */
#define SHARPSL_CHARGE_WAIT_MS		15
/* Restart interval while the charge-full line has no interrupt (vendor) */
#define SHARPSL_CHARGE_ON_INTERVAL_MS	(60 * 1000)
#define SHARPSL_DEFAULT_POLL_MS		15000
#define SHARPSL_SAMPLES			5
/* Settle time before each gate sample (vendor) */
#define SHARPSL_SAMPLE_WAIT_MS		10
#define SHARPSL_ADADJ_MAGIC		"BVAD"
#define SHARPSL_ADADJ_DIV		652

struct sharpsl_battery {
	struct device *dev;
	struct power_supply *psy;
	struct power_supply_battery_info *info;

	struct gpio_desc *charge_enable;
	struct gpio_desc *charge_full;
	struct gpio_desc *present;
	struct iio_channel *voltage;
	struct iio_channel *temperature;
	struct iio_channel *ac_voltage;
	int full_irq;

	u32 poll_ms;
	u32 full_debounce_ms;
	u32 charge_finish_ms;
	u32 charge_on_uv;
	u32 temp_limit_raw;
	u32 ac_range_raw[2];
	/* 0: no factory correction of the voltage channel */
	u32 adadj_mul;
	bool has_charge_on_uv;
	bool has_temp_limit;

	struct delayed_work work;
	struct work_struct critical_work;
	/* serialises queueing the work against teardown */
	spinlock_t kick_lock;
	bool active;
	/* protects the state below and the charger GPIO */
	struct mutex lock;
	int status;
	int full_uv;
	unsigned int full_count;
	unsigned long charge_start;
	bool low_battery;
	bool critical_requested;
	bool wake_armed;
};

static void sharpsl_set_charge(struct sharpsl_battery *bat, bool on)
{
	gpiod_set_value_cansleep(bat->charge_enable, on);
}

/*
 * Five samples, the largest and the smallest discarded, the rest
 * averaged, as the vendor code filters every gate reading.
 */
static int sharpsl_filter(int *v)
{
	int i, hi = 0, lo = 0, sum = 0;

	for (i = 1; i < SHARPSL_SAMPLES; i++) {
		if (v[i] > v[hi])
			hi = i;
		if (v[i] < v[lo])
			lo = i;
	}
	if (hi == lo)
		lo = (hi + 1) % SHARPSL_SAMPLES;

	for (i = 0; i < SHARPSL_SAMPLES; i++)
		if (i != hi && i != lo)
			sum += v[i];

	return sum / (SHARPSL_SAMPLES - 2);
}

static int sharpsl_adjust_uv(struct sharpsl_battery *bat, int uv)
{
	if (!bat->adadj_mul)
		return uv;

	return div_s64((s64)uv * bat->adadj_mul, SHARPSL_ADADJ_DIV);
}

static int sharpsl_read_uv(struct sharpsl_battery *bat, int *uv)
{
	int ret;

	ret = iio_read_channel_processed_scale(bat->voltage, uv, 1000);
	if (ret < 0)
		return ret;

	*uv = sharpsl_adjust_uv(bat, *uv);
	return ret;
}

static int sharpsl_read_filtered(struct sharpsl_battery *bat,
				 struct iio_channel *chan, bool raw, int *out)
{
	int v[SHARPSL_SAMPLES];
	int i, ret;

	for (i = 0; i < SHARPSL_SAMPLES; i++) {
		msleep(SHARPSL_SAMPLE_WAIT_MS);
		if (raw)
			ret = iio_read_channel_raw(chan, &v[i]);
		else
			ret = iio_read_channel_processed_scale(chan, &v[i], 1000);
		if (ret < 0)
			return ret;
		if (!raw && chan == bat->voltage)
			v[i] = sharpsl_adjust_uv(bat, v[i]);
	}

	*out = sharpsl_filter(v);
	return 0;
}

static bool sharpsl_is_present(struct sharpsl_battery *bat)
{
	return !bat->present || gpiod_get_value_cansleep(bat->present) > 0;
}

/*
 * Start-of-charge checks: 1 lets the charger run, 0 refuses the charge,
 * and a negative error means a reading failed and the checks are to be
 * repeated at the next poll.
 */
static int sharpsl_charge_allowed(struct sharpsl_battery *bat, bool new_cycle)
{
	int val, ret;

	if (bat->has_temp_limit) {
		ret = sharpsl_read_filtered(bat, bat->temperature, true, &val);
		if (ret < 0) {
			dev_warn(bat->dev, "temperature read failed: %d\n", ret);
			return ret;
		}
		if (val > bat->temp_limit_raw) {
			dev_warn(bat->dev, "not charging: temperature reading %d above %u\n",
				 val, bat->temp_limit_raw);
			return 0;
		}
	}

	if (bat->ac_voltage) {
		ret = sharpsl_read_filtered(bat, bat->ac_voltage, true, &val);
		if (ret < 0) {
			dev_warn(bat->dev, "AC voltage read failed: %d\n", ret);
			return ret;
		}
		if (val < bat->ac_range_raw[0] || val > bat->ac_range_raw[1]) {
			dev_warn(bat->dev, "not charging: AC voltage reading %d outside %u-%u\n",
				 val, bat->ac_range_raw[0], bat->ac_range_raw[1]);
			return 0;
		}
	}

	/*
	 * A running charge is restarted without the voltage gate, as the
	 * vendor code does; measuring then would read the cell right after
	 * the charge current stops.
	 */
	if (bat->has_charge_on_uv && new_cycle) {
		sharpsl_set_charge(bat, false);
		ret = sharpsl_read_filtered(bat, bat->voltage, false, &val);
		if (ret < 0) {
			dev_warn(bat->dev, "voltage read failed: %d\n", ret);
			return ret;
		}
		if (val < bat->charge_on_uv) {
			dev_warn(bat->dev, "not charging: cell at %d uV\n", val);
			return 0;
		}
	}

	return 1;
}

/*
 * The charger only starts a new cycle, and only reports charge-full
 * reliably, after its enable input has been low for a moment.
 */
static void sharpsl_restart_charger(struct sharpsl_battery *bat)
{
	sharpsl_set_charge(bat, false);
	msleep(SHARPSL_CHARGE_WAIT_MS);
	sharpsl_set_charge(bat, true);
	msleep(SHARPSL_CHARGE_WAIT_MS);
	bat->charge_start = jiffies;
}

/*
 * Returns the sharpsl_charge_allowed() result when the charge has to be
 * confirmed by a restart, 1 otherwise.
 */
static int sharpsl_handle_full(struct sharpsl_battery *bat)
{
	int uv, allowed;

	if (bat->charge_finish_ms) {
		bat->full_count++;
		if (bat->full_count < 2 ||
		    time_after(jiffies, bat->charge_start +
				msecs_to_jiffies(bat->charge_finish_ms))) {
			allowed = sharpsl_charge_allowed(bat, false);
			if (allowed > 0)
				sharpsl_restart_charger(bat);
			return allowed;
		}
	}

	sharpsl_set_charge(bat, false);
	if (!sharpsl_read_uv(bat, &uv))
		bat->full_uv = uv;
	bat->status = POWER_SUPPLY_STATUS_FULL;
	return 1;
}

static void sharpsl_check_low(struct sharpsl_battery *bat)
{
	int min_uv = bat->info->voltage_min_design_uv;
	int uv, ret;

	bat->low_battery = false;
	if (min_uv <= 0)
		return;

	ret = sharpsl_read_filtered(bat, bat->voltage, false, &uv);
	if (ret < 0)
		return;

	/* A zero reading is a failed conversion, not an empty cell. */
	if (uv <= 0 || uv >= min_uv)
		return;

	bat->low_battery = true;
	if (!bat->critical_requested) {
		bat->critical_requested = true;
		dev_crit(bat->dev, "battery critically low (%d uV)\n", uv);
		queue_work(system_unbound_wq, &bat->critical_work);
	}
}

/*
 * These handhelds have no way to cut their own power: a power-off request
 * ends in a halted CPU or, on the PXA models, a reset into the boot loader,
 * and neither is known to draw less than sleep. Suspending keeps the cell
 * drain lowest until AC returns. Runs outside the freezable battery work,
 * which suspend waits for.
 */
static void sharpsl_critical(struct work_struct *work)
{
	struct sharpsl_battery *bat =
		container_of(work, struct sharpsl_battery, critical_work);
	int ret;

	if (!IS_ENABLED(CONFIG_SUSPEND)) {
		orderly_poweroff(true);
		return;
	}

	ret = pm_suspend(PM_SUSPEND_MEM);
	if (ret) {
		dev_err(bat->dev, "critical battery suspend failed: %d\n", ret);
		mutex_lock(&bat->lock);
		bat->critical_requested = false;
		mutex_unlock(&bat->lock);
	}
}

static void sharpsl_update(struct sharpsl_battery *bat)
{
	int old = bat->status;
	int supplied, allowed;

	if (!sharpsl_is_present(bat)) {
		sharpsl_set_charge(bat, false);
		bat->status = POWER_SUPPLY_STATUS_UNKNOWN;
		bat->full_uv = -1;
		bat->low_battery = false;
		goto out;
	}

	supplied = power_supply_am_i_supplied(bat->psy);
	if (supplied <= 0) {
		sharpsl_set_charge(bat, false);
		bat->status = POWER_SUPPLY_STATUS_DISCHARGING;
		sharpsl_check_low(bat);
		goto out;
	}

	bat->low_battery = false;
	bat->critical_requested = false;

	switch (bat->status) {
	case POWER_SUPPLY_STATUS_NOT_CHARGING:
		/* Stays until the supply goes away, as the vendor code did. */
		goto out;
	case POWER_SUPPLY_STATUS_FULL:
		/*
		 * With the restart-and-confirm scheme a completed charge
		 * stays complete until the supply goes away; without it the
		 * charger resumes once it stops reporting the cell full.
		 */
		if (bat->charge_finish_ms ||
		    gpiod_get_value_cansleep(bat->charge_full) > 0)
			goto out;
		allowed = sharpsl_charge_allowed(bat, false);
		if (allowed <= 0)
			goto refused;
		sharpsl_set_charge(bat, true);
		bat->charge_start = jiffies;
		bat->status = POWER_SUPPLY_STATUS_CHARGING;
		goto out;
	case POWER_SUPPLY_STATUS_CHARGING:
		if (bat->full_irq <= 0 &&
		    time_after(jiffies, bat->charge_start +
				msecs_to_jiffies(SHARPSL_CHARGE_ON_INTERVAL_MS))) {
			allowed = sharpsl_charge_allowed(bat, false);
			if (allowed <= 0)
				goto refused;
			sharpsl_restart_charger(bat);
		}
		break;
	default:
		allowed = sharpsl_charge_allowed(bat, true);
		if (allowed <= 0)
			goto refused;
		bat->full_count = 0;
		sharpsl_restart_charger(bat);
		bat->status = POWER_SUPPLY_STATUS_CHARGING;
		break;
	}

	if (gpiod_get_value_cansleep(bat->charge_full) > 0) {
		allowed = sharpsl_handle_full(bat);
		if (allowed <= 0)
			goto refused;
	}
	goto out;

refused:
	sharpsl_set_charge(bat, false);
	/* A failed reading is no verdict on the cell: retry at the next poll. */
	bat->status = allowed < 0 ? POWER_SUPPLY_STATUS_UNKNOWN :
				    POWER_SUPPLY_STATUS_NOT_CHARGING;
out:
	if (old != bat->status)
		power_supply_changed(bat->psy);
}

static void sharpsl_kick(struct sharpsl_battery *bat, unsigned int delay_ms)
{
	unsigned long flags;

	spin_lock_irqsave(&bat->kick_lock, flags);
	if (bat->active)
		mod_delayed_work(system_freezable_wq, &bat->work,
				 msecs_to_jiffies(delay_ms));
	spin_unlock_irqrestore(&bat->kick_lock, flags);
}

static void sharpsl_work(struct work_struct *work)
{
	struct sharpsl_battery *bat =
		container_of(work, struct sharpsl_battery, work.work);

	mutex_lock(&bat->lock);
	sharpsl_update(bat);
	mutex_unlock(&bat->lock);

	sharpsl_kick(bat, bat->poll_ms);
}

/*
 * Runs before the interrupt and the power supply are released, so the
 * work never sees a power supply that is going away. The charger is left
 * off because nothing supervises it after this.
 */
static void sharpsl_stop(void *data)
{
	struct sharpsl_battery *bat = data;

	spin_lock_irq(&bat->kick_lock);
	bat->active = false;
	spin_unlock_irq(&bat->kick_lock);

	cancel_delayed_work_sync(&bat->work);
	cancel_work_sync(&bat->critical_work);

	mutex_lock(&bat->lock);
	sharpsl_set_charge(bat, false);
	mutex_unlock(&bat->lock);
}

static irqreturn_t sharpsl_full_irq(int irq, void *data)
{
	struct sharpsl_battery *bat = data;

	sharpsl_kick(bat, bat->full_debounce_ms);
	return IRQ_HANDLED;
}

static void sharpsl_external_power_changed(struct power_supply *psy)
{
	sharpsl_kick(power_supply_get_drvdata(psy), 0);
}

static int sharpsl_get_property(struct power_supply *psy,
				enum power_supply_property psp,
				union power_supply_propval *val)
{
	struct sharpsl_battery *bat = power_supply_get_drvdata(psy);
	bool present;
	int ret = 0;

	if (!bat->info)
		return -ENODATA;

	present = sharpsl_is_present(bat);
	if (!present && psp != POWER_SUPPLY_PROP_PRESENT)
		return -ENODATA;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		mutex_lock(&bat->lock);
		val->intval = bat->status;
		mutex_unlock(&bat->lock);
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = present;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = sharpsl_read_uv(bat, &val->intval);
		/* Keeps a failed ADC read from dropping the whole uevent. */
		if (ret < 0)
			ret = -ENODATA;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		mutex_lock(&bat->lock);
		val->intval = bat->full_uv > 0 ? bat->full_uv :
			      bat->info->voltage_max_design_uv;
		mutex_unlock(&bat->lock);
		if (val->intval <= 0)
			ret = -ENODATA;
		break;
	case POWER_SUPPLY_PROP_CAPACITY_LEVEL:
		mutex_lock(&bat->lock);
		if (bat->status == POWER_SUPPLY_STATUS_FULL)
			val->intval = POWER_SUPPLY_CAPACITY_LEVEL_FULL;
		else if (bat->low_battery)
			val->intval = POWER_SUPPLY_CAPACITY_LEVEL_CRITICAL;
		else
			val->intval = POWER_SUPPLY_CAPACITY_LEVEL_NORMAL;
		mutex_unlock(&bat->lock);
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		ret = sharpsl_read_uv(bat, &val->intval);
		if (ret < 0) {
			ret = -ENODATA;
			break;
		}
		val->intval = power_supply_batinfo_ocv2cap(bat->info,
							   val->intval, 20);
		if (val->intval < 0)
			ret = val->intval;
		break;
	default:
		ret = -EINVAL;
		break;
	}

	return ret;
}

static const enum power_supply_property sharpsl_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	/*
	 * The design values from monitored-battery are left to the core,
	 * which exposes only those the battery node sets.
	 */
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CAPACITY_LEVEL,
	/* Last, so that it can be left out without an OCV table. */
	POWER_SUPPLY_PROP_CAPACITY,
};

static bool sharpsl_has_ocv_table(struct device *dev)
{
	struct fwnode_handle *cell;
	bool ret;

	cell = fwnode_find_reference(dev_fwnode(dev), "monitored-battery", 0);
	if (IS_ERR(cell))
		return false;

	ret = fwnode_property_present(cell, "ocv-capacity-table-0");
	fwnode_handle_put(cell);
	return ret;
}

/*
 * The correction record sits in a boot loader parameter block that a
 * loader may not have left in place, so it is used only when its magic
 * matches. b >= 1304 would turn the scale factor zero or negative.
 */
static int sharpsl_read_adadj(struct sharpsl_battery *bat)
{
	struct device *dev = bat->dev;
	struct nvmem_cell *cell;
	size_t len;
	u8 *buf;
	u32 b;

	cell = devm_nvmem_cell_get(dev, "adadj");
	if (IS_ERR(cell)) {
		if (PTR_ERR(cell) == -ENOENT || PTR_ERR(cell) == -EOPNOTSUPP)
			return 0;
		return dev_err_probe(dev, PTR_ERR(cell),
				     "failed to get adadj cell\n");
	}

	buf = nvmem_cell_read(cell, &len);
	if (IS_ERR(buf))
		return dev_err_probe(dev, PTR_ERR(buf),
				     "failed to read adadj cell\n");

	if (len == 8 && !memcmp(buf, SHARPSL_ADADJ_MAGIC, 4)) {
		b = get_unaligned_le32(buf + 4);
		if (b < 2 * SHARPSL_ADADJ_DIV) {
			bat->adadj_mul = 2 * SHARPSL_ADADJ_DIV - b;
			dev_info(dev, "voltage correction %u/%u\n",
				 bat->adadj_mul, SHARPSL_ADADJ_DIV);
		} else {
			dev_warn(dev, "voltage correction value %u out of range\n",
				 b);
		}
	} else {
		dev_info(dev, "no voltage correction record\n");
	}

	kfree(buf);
	return 0;
}

static int sharpsl_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct power_supply_config cfg = {};
	struct power_supply_desc *desc;
	struct sharpsl_battery *bat;
	struct power_supply *psy;
	bool has_ac_range;
	int ret;

	bat = devm_kzalloc(dev, sizeof(*bat), GFP_KERNEL);
	if (!bat)
		return -ENOMEM;

	bat->dev = dev;
	bat->status = POWER_SUPPLY_STATUS_UNKNOWN;
	bat->full_uv = -1;

	ret = devm_mutex_init(dev, &bat->lock);
	if (ret)
		return ret;

	/* Off until the supply and the battery have been checked. */
	bat->charge_enable = devm_gpiod_get(dev, "charge-enable", GPIOD_OUT_LOW);
	if (IS_ERR(bat->charge_enable))
		return dev_err_probe(dev, PTR_ERR(bat->charge_enable),
				     "failed to get charge-enable GPIO\n");

	bat->charge_full = devm_gpiod_get(dev, "charge-full", GPIOD_IN);
	if (IS_ERR(bat->charge_full))
		return dev_err_probe(dev, PTR_ERR(bat->charge_full),
				     "failed to get charge-full GPIO\n");

	bat->present = devm_gpiod_get_optional(dev, "sharp,present", GPIOD_IN);
	if (IS_ERR(bat->present))
		return dev_err_probe(dev, PTR_ERR(bat->present),
				     "failed to get present GPIO\n");

	bat->voltage = devm_iio_channel_get(dev, "voltage");
	if (IS_ERR(bat->voltage))
		return dev_err_probe(dev, PTR_ERR(bat->voltage),
				     "failed to get voltage channel\n");

	ret = sharpsl_read_adadj(bat);
	if (ret)
		return ret;

	bat->temperature = devm_iio_channel_get(dev, "temperature");
	if (IS_ERR(bat->temperature)) {
		ret = PTR_ERR(bat->temperature);
		if (ret != -ENODEV)
			return dev_err_probe(dev, ret,
					     "failed to get temperature channel\n");
		bat->temperature = NULL;
	}

	bat->ac_voltage = devm_iio_channel_get(dev, "ac-voltage");
	if (IS_ERR(bat->ac_voltage)) {
		ret = PTR_ERR(bat->ac_voltage);
		if (ret != -ENODEV)
			return dev_err_probe(dev, ret,
					     "failed to get AC voltage channel\n");
		bat->ac_voltage = NULL;
	}

	bat->poll_ms = SHARPSL_DEFAULT_POLL_MS;
	device_property_read_u32(dev, "sharp,poll-interval-ms", &bat->poll_ms);
	device_property_read_u32(dev, "sharp,full-debounce-ms", &bat->full_debounce_ms);
	device_property_read_u32(dev, "sharp,charge-finish-ms", &bat->charge_finish_ms);
	bat->has_charge_on_uv = !device_property_read_u32(dev,
				"sharp,charge-on-voltage-microvolt", &bat->charge_on_uv);
	bat->has_temp_limit = !device_property_read_u32(dev,
				"sharp,charge-temperature-raw", &bat->temp_limit_raw);
	if (bat->has_temp_limit && !bat->temperature)
		return dev_err_probe(dev, -EINVAL,
				     "temperature limit without a temperature channel\n");
	has_ac_range = !device_property_read_u32_array(dev,
				"sharp,charge-ac-raw-range", bat->ac_range_raw,
				ARRAY_SIZE(bat->ac_range_raw));
	if (has_ac_range != !!bat->ac_voltage)
		return dev_err_probe(dev, -EINVAL,
				     "AC voltage channel and range go together\n");
	if (has_ac_range && bat->ac_range_raw[0] > bat->ac_range_raw[1])
		return dev_err_probe(dev, -EINVAL, "empty AC voltage range\n");
	if (!bat->poll_ms)
		return dev_err_probe(dev, -EINVAL, "poll interval must not be 0\n");

	INIT_DELAYED_WORK(&bat->work, sharpsl_work);
	INIT_WORK(&bat->critical_work, sharpsl_critical);
	spin_lock_init(&bat->kick_lock);

	desc = devm_kzalloc(dev, sizeof(*desc), GFP_KERNEL);
	if (!desc)
		return -ENOMEM;

	desc->name = dev_name(dev);
	desc->type = POWER_SUPPLY_TYPE_BATTERY;
	desc->properties = sharpsl_props;
	desc->num_properties = ARRAY_SIZE(sharpsl_props);
	if (!sharpsl_has_ocv_table(dev))
		desc->num_properties--;
	desc->get_property = sharpsl_get_property;
	desc->external_power_changed = sharpsl_external_power_changed;
	desc->use_for_apm = 1;

	cfg.drv_data = bat;
	cfg.fwnode = dev_fwnode(dev);

	psy = devm_power_supply_register(dev, desc, &cfg);
	if (IS_ERR(psy))
		return dev_err_probe(dev, PTR_ERR(psy),
				     "failed to register power supply\n");

	bat->info = psy->battery_info;
	if (!bat->info)
		return dev_err_probe(dev, -ENODEV, "no monitored-battery\n");

	bat->full_irq = platform_get_irq_optional(pdev, 0);
	if (bat->full_irq == -EPROBE_DEFER)
		return -EPROBE_DEFER;
	if (bat->full_irq > 0) {
		ret = devm_request_any_context_irq(dev, bat->full_irq,
						   sharpsl_full_irq,
						   IRQF_TRIGGER_RISING |
						   IRQF_TRIGGER_FALLING,
						   dev_name(dev), bat);
		if (ret < 0)
			return dev_err_probe(dev, ret, "failed to request IRQ\n");

		ret = devm_device_init_wakeup(dev);
		if (ret)
			return dev_err_probe(dev, ret, "failed to init wakeup\n");
	}

	platform_set_drvdata(pdev, bat);
	bat->psy = psy;

	ret = devm_add_action_or_reset(dev, sharpsl_stop, bat);
	if (ret)
		return ret;

	spin_lock_irq(&bat->kick_lock);
	bat->active = true;
	spin_unlock_irq(&bat->kick_lock);
	sharpsl_kick(bat, 0);

	return 0;
}

static int sharpsl_suspend(struct device *dev)
{
	struct sharpsl_battery *bat = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&bat->work);

	mutex_lock(&bat->lock);
	if (bat->status == POWER_SUPPLY_STATUS_CHARGING) {
		/*
		 * The charger keeps its enable level across suspend. A
		 * charge-full edge then has to wake the system so the charger
		 * can be stopped. Without that wakeup nothing would end the
		 * charge or apply the start checks again, so the charger is
		 * switched off and resume starts a new cycle.
		 */
		bat->wake_armed = bat->full_irq > 0 && device_may_wakeup(dev) &&
				  !enable_irq_wake(bat->full_irq);
		if (!bat->wake_armed) {
			sharpsl_set_charge(bat, false);
			bat->status = POWER_SUPPLY_STATUS_UNKNOWN;
		}
	}
	mutex_unlock(&bat->lock);

	return 0;
}

static int sharpsl_resume(struct device *dev)
{
	struct sharpsl_battery *bat = dev_get_drvdata(dev);

	if (bat->wake_armed) {
		disable_irq_wake(bat->full_irq);
		bat->wake_armed = false;
	}

	/* A cell still critical after wakeup suspends the system again. */
	mutex_lock(&bat->lock);
	bat->critical_requested = false;
	mutex_unlock(&bat->lock);

	sharpsl_kick(bat, 0);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(sharpsl_pm_ops, sharpsl_suspend, sharpsl_resume);

static const struct of_device_id sharpsl_of_match[] = {
	{ .compatible = "sharp,sharpsl-battery" },
	{ }
};
MODULE_DEVICE_TABLE(of, sharpsl_of_match);

static struct platform_driver sharpsl_driver = {
	.driver = {
		.name = "sharpsl-battery",
		.of_match_table = sharpsl_of_match,
		.pm = pm_sleep_ptr(&sharpsl_pm_ops),
	},
	.probe = sharpsl_probe,
};
module_platform_driver(sharpsl_driver);

MODULE_DESCRIPTION("Sharp SL series battery charge control");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("IIO_CONSUMER");
