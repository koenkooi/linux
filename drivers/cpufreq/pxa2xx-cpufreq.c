// SPDX-License-Identifier: GPL-2.0-or-later
/*
 *  Copyright (C) 2002,2003 Intrinsyc Software
 *
 * History:
 *   31-Jul-2002 : Initial version [FB]
 *   29-Jan-2003 : added PXA255 support [FB]
 *   20-Apr-2003 : ported to v2.5 (Dustin McIntire, Sensoria Corp.)
 *
 * Note:
 *   This driver may change the memory bus clock rate, but will not do any
 *   platform specific access timing changes... for example if you have flash
 *   memory connected to CS0, you will need to register a platform specific
 *   notifier which will adjust the memory access strobes to maintain a
 *   minimum strobe width.
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/sched.h>
#include <linux/init.h>
#include <linux/clk/pxa.h>
#include <linux/cpufreq.h>
#include <linux/err.h>
#include <linux/regulator/consumer.h>
#include <linux/soc/pxa/cpu.h>
#include <linux/io.h>
#include <linux/cpu.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>

#ifdef DEBUG
static unsigned int freq_debug;
module_param(freq_debug, uint, 0);
MODULE_PARM_DESC(freq_debug, "Set the debug messages to on=1/off=0");
#else
#define freq_debug  0
#endif

static struct regulator *vcc_core;

static unsigned int pxa27x_maxfreq;
module_param(pxa27x_maxfreq, uint, 0);
MODULE_PARM_DESC(pxa27x_maxfreq, "Set the pxa27x maxfreq in MHz"
		 "(typically 624=>pxa270, 416=>pxa271, 520=>pxa272)");

struct pxa_cpufreq_data {
	struct clk *clk_core;
};
static struct pxa_cpufreq_data  pxa_cpufreq_data;
static struct cpufreq_driver pxa_cpufreq_driver;

struct pxa_freqs {
	unsigned int khz;
	int vmin;
	int vmax;
	bool turbo;
};

/*
 * PXA25x definitions
 *
 * The frequencies are the rates of the rows of pxa25x_freqs in
 * drivers/clk/pxa/clk-pxa25x.c truncated to kHz, which is what the core clock
 * reports (pxa_cpufreq_get()): 99532.8, 199065.6, 298598.4 and 398131.2 kHz.
 * The clock driver has no other rows, so any other entry was only ever
 * rounded down to one of these. The memory clock is 99.5 MHz in all of them.
 */
static const struct pxa_freqs pxa255_run_freqs[] =
{
	/* CPU    run  turbo PXbus SDRAM */
	{ 99532, -1, -1},	/*  99,   99,   50,   50  */
	{199065, -1, -1},	/*  99,  199,   50,   99  */
	{298598, -1, -1},	/* 199,  298,   99,   99  */
	{398131, -1, -1},	/* 199,  398,   99,   99  */
};

/*
 * Selected by pxa255_turbo_table. Same rows as above: the clock driver does
 * not distinguish a run-mode from a turbo-mode setting of the same rate.
 */
static const struct pxa_freqs pxa255_turbo_freqs[] =
{
	/* CPU    run  turbo PXbus SDRAM */
	{ 99532, -1, -1},	/*  99,   99,   50,   50  */
	{199065, -1, -1},	/*  99,  199,   50,   99  */
	{298598, -1, -1},	/* 199,  298,   99,   99  */
	{398131, -1, -1},	/* 199,  398,   99,   99  */
};

#define PXA255_RUN398_KHZ	398131

#define NUM_PXA25x_RUN_FREQS ARRAY_SIZE(pxa255_run_freqs)
#define NUM_PXA25x_TURBO_FREQS ARRAY_SIZE(pxa255_turbo_freqs)

static struct cpufreq_frequency_table
	pxa255_run_freq_table[NUM_PXA25x_RUN_FREQS+1];
static struct cpufreq_frequency_table
	pxa255_turbo_freq_table[NUM_PXA25x_TURBO_FREQS+1];

static unsigned int pxa255_turbo_table;
module_param(pxa255_turbo_table, uint, 0);
MODULE_PARM_DESC(pxa255_turbo_table, "Selects the frequency table (0 = run table, !0 = turbo table)");

/*
 * The 398 MHz entry can be reached in two CCCR states on a PXA255: turbo
 * (run 199 MHz, peripheral bus 99.5 MHz) and run mode (everything at 398 MHz,
 * peripheral bus 199 MHz), the state the boot loader and the factory kernels
 * leave. Which one is faster depends on the load and has to be measured, and
 * it cannot be a fixed value until it has been: the parameter is read each
 * time the 398 MHz entry is selected, so it can be flipped at run time between
 * two measurements. Ignored on a PXA250, which has no run mode at that speed.
 */
static bool pxa255_run_mode_398 = true;
module_param(pxa255_run_mode_398, bool, 0644);
MODULE_PARM_DESC(pxa255_run_mode_398, "Enter the 398 MHz entry in PXA255 run mode (CCCR 0x161) instead of turbo mode (CCCR 0x241)");

static struct pxa_freqs pxa27x_freqs[] = {
	{104000,  900000, 1705000 },
	{156000, 1000000, 1705000 },
	{208000, 1180000, 1705000 },
	{312000, 1250000, 1705000 },
	{416000, 1350000, 1705000 },
	{520000, 1450000, 1705000 },
	{624000, 1550000, 1705000 }
};

#define NUM_PXA27x_FREQS ARRAY_SIZE(pxa27x_freqs)
static struct cpufreq_frequency_table
	pxa27x_freq_table[NUM_PXA27x_FREQS+1];

/*
 * Table setup never keeps a row that asks for a voltage without a regulator,
 * nor a row without a voltage next to one: the first would run at whatever
 * supply the boot loader left, the second would keep the voltage of the
 * previous, possibly slower, row.
 */
static int pxa_cpufreq_change_voltage(const struct pxa_freqs *pxa_freq)
{
	int ret;

	if (!cpu_is_pxa27x())
		return 0;

	if (pxa_freq->vmin < 0 || pxa_freq->vmax < 0) {
		if (WARN_ON_ONCE(vcc_core))
			return -EINVAL;
		return 0;
	}

	if (WARN_ON_ONCE(!vcc_core))
		return -EINVAL;

	ret = regulator_set_voltage(vcc_core, pxa_freq->vmin, pxa_freq->vmax);
	if (ret)
		pr_err("Failed to set vcc_core to %d..%d uV: %d\n",
		       pxa_freq->vmin, pxa_freq->vmax, ret);
	return ret;
}

/*
 * A supply that is described but not registered yet defers the probe instead
 * of being treated as absent, which would drop every row that needs it.
 */
static int pxa_cpufreq_init_voltages(void)
{
	struct device *cpu_dev = get_cpu_device(0);
	struct regulator *reg = ERR_PTR(-ENODEV);

	/*
	 * regulator_get() succeeds against the always-present dummy
	 * regulator when no real supply is registered, so use the optional
	 * variant to tell a genuine miss from the dummy.
	 */
	if (cpu_dev)
		reg = regulator_get_optional(cpu_dev, "cpu");
	if (PTR_ERR(reg) == -ENODEV)
		reg = regulator_get_optional(NULL, "vcc_core");

	vcc_core = NULL;
	if (PTR_ERR(reg) == -EPROBE_DEFER)
		return -EPROBE_DEFER;

	if (IS_ERR(reg)) {
		pr_info("Didn't find vcc_core regulator\n");
	} else {
		pr_info("Found vcc_core regulator\n");
		vcc_core = reg;
	}
	return 0;
}

static void find_freq_tables(struct cpufreq_frequency_table **freq_table,
			     const struct pxa_freqs **pxa_freqs)
{
	if (cpu_is_pxa25x()) {
		if (!pxa255_turbo_table) {
			*pxa_freqs = pxa255_run_freqs;
			*freq_table = pxa255_run_freq_table;
		} else {
			*pxa_freqs = pxa255_turbo_freqs;
			*freq_table = pxa255_turbo_freq_table;
		}
	} else if (cpu_is_pxa27x()) {
		*pxa_freqs = pxa27x_freqs;
		*freq_table = pxa27x_freq_table;
	} else {
		BUG();
	}
}

static unsigned int pxa27x_nr_freqs = NUM_PXA27x_FREQS;
static struct device *pxa27x_opp_dev;
static int pxa27x_grade_token;

#define PXA27x_NR_GRADES	4
#define PXA27x_UNGRADED_MAX_KHZ	416000

static bool pxa27x_table_has_supported_hw(struct device *dev)
{
	struct device_node *np = dev_pm_opp_of_get_opp_desc_node(dev);
	bool found = false;

	if (!np)
		return false;

	for_each_available_child_of_node_scoped(np, child) {
		if (of_property_present(child, "opp-supported-hw")) {
			found = true;
			break;
		}
	}
	of_node_put(np);
	return found;
}

/*
 * Parts of one board model come in several speed grades, so a table whose
 * rows carry opp-supported-hw needs the grade of the fitted part. Without a
 * usable grade only the rows of the slowest grade remain, and nothing above
 * the 416 MHz the legacy table assumes: a wrong guess upwards would run the
 * core past its rating.
 *
 * Returns the highest frequency the grade allows, in kHz.
 */
static unsigned int pxa27x_select_grade(struct device *dev)
{
	static u32 mask;
	unsigned int cap = UINT_MAX;
	u32 grade;
	int ret;

	if (!pxa27x_table_has_supported_hw(dev))
		return cap;

	if (of_property_read_u32(dev->of_node, "marvell,speed-grade", &grade) ||
	    grade >= PXA27x_NR_GRADES) {
		pr_warn("CPU speed grade unknown, keeping rows up to %u kHz\n",
			PXA27x_UNGRADED_MAX_KHZ);
		grade = 0;
		cap = PXA27x_UNGRADED_MAX_KHZ;
	}

	mask = BIT(grade);
	ret = dev_pm_opp_set_supported_hw(dev, &mask, 1);
	if (ret < 0) {
		pr_err("Failed to set the CPU speed grade: %d\n", ret);
		return PXA27x_UNGRADED_MAX_KHZ;
	}
	pxa27x_grade_token = ret;
	return cap;
}

static void pxa27x_put_grade(void)
{
	if (pxa27x_grade_token > 0)
		dev_pm_opp_put_supported_hw(pxa27x_grade_token);
	pxa27x_grade_token = 0;
}

/*
 * Narrow pxa27x_freqs[] down to the rows the board's operating-points-v2
 * table lists. With a vcc_core regulator only rows carrying opp-microvolt are
 * kept, and the voltage range comes from the table; without one only rows
 * without it are kept, which the board runs at its boot voltage. Rows marked
 * turbo-mode become boost frequencies. Rows above what the CPU speed grade
 * allows are dropped.
 *
 * Returns false when the cpu node has no table or it leaves nothing usable,
 * which keeps the legacy table and the 416 MHz default in charge.
 */
static bool pxa27x_apply_opp_table(void)
{
	struct device *dev = get_cpu_device(0);
	unsigned int i, n = 0, n_base = 0, grade_cap;

	if (!dev)
		return false;

	grade_cap = pxa27x_select_grade(dev);
	if (dev_pm_opp_of_add_table(dev)) {
		pxa27x_put_grade();
		return false;
	}

	for (i = 0; i < NUM_PXA27x_FREQS; i++) {
		struct pxa_freqs row = pxa27x_freqs[i];
		struct dev_pm_opp *opp;
		struct device_node *np;
		bool has_supply, bad_supply;
		u32 vmin = 0, vmax = 0;

		if (row.khz > grade_cap)
			continue;

		opp = dev_pm_opp_find_freq_exact(dev, row.khz * 1000UL, true);
		if (IS_ERR(opp))
			continue;

		/*
		 * The OPP core drops the voltages unless it was given the
		 * regulator names, so read the property itself.
		 */
		np = dev_pm_opp_get_of_node(opp);
		has_supply = np && of_property_present(np, "opp-microvolt");
		bad_supply = has_supply &&
			(of_property_read_u32_index(np, "opp-microvolt", 1, &vmin) ||
			 of_property_read_u32_index(np, "opp-microvolt", 2, &vmax) ||
			 vmin > INT_MAX || vmax > INT_MAX || vmin > vmax);
		of_node_put(np);
		row.turbo = dev_pm_opp_is_turbo(opp);
		dev_pm_opp_put(opp);

		if (has_supply != !!vcc_core || bad_supply) {
			pr_info("skipping %u kHz: %s\n", row.khz,
				bad_supply ? "bad opp-microvolt" :
				vcc_core ? "no opp-microvolt" : "no vcc_core");
			continue;
		}

		if (has_supply) {
			row.vmin = vmin;
			row.vmax = vmax;
		} else {
			row.vmin = -1;
			row.vmax = -1;
		}
		if (!row.turbo)
			n_base++;
		pxa27x_freqs[n++] = row;
	}

	/* boost frequencies are left out of cpuinfo, so one row must remain */
	if (!n_base) {
		dev_pm_opp_of_remove_table(dev);
		pxa27x_put_grade();
		return false;
	}

	pxa27x_nr_freqs = n;
	pxa27x_opp_dev = dev;
	return true;
}

/*
 * Returns the highest frequency the table may hold, in kHz. pxa27x_maxfreq
 * only ever caps the set of rows; it cannot bring back a row the OPP table
 * or the voltage rules removed.
 */
static unsigned int pxa27x_setup_freqs(void)
{
	unsigned int i, cap = pxa27x_maxfreq ? pxa27x_maxfreq * 1000 : UINT_MAX;

	if (pxa27x_apply_opp_table())
		return cap;

	if (!pxa27x_maxfreq) {
		cap = 416000;
		pr_info("PXA CPU 27x max frequency not defined (pxa27x_maxfreq), assuming pxa271 with %ukHz maxfreq\n",
			cap);
	} else if (cap > 416000 && !vcc_core) {
		pr_warn("pxa27x_maxfreq=%u without vcc_core: running above 416 MHz at the boot voltage\n",
			pxa27x_maxfreq);
	}

	/* without a regulator the legacy rows have always run unvolted */
	if (!vcc_core) {
		for (i = 0; i < NUM_PXA27x_FREQS; i++) {
			pxa27x_freqs[i].vmin = -1;
			pxa27x_freqs[i].vmax = -1;
		}
	}

	return cap;
}

static unsigned int pxa_cpufreq_get(unsigned int cpu)
{
	struct pxa_cpufreq_data *data = cpufreq_get_driver_data();

	return (unsigned int) clk_get_rate(data->clk_core) / 1000;
}

static bool pxa_enter_run_mode_398(unsigned int khz)
{
	return cpu_is_pxa25x() && pxa255_run_mode_398 &&
	       khz == PXA255_RUN398_KHZ && !pxa255_clk_enter_run_mode_398();
}

/*
 * The voltage goes up before the clock and down after it, and only once the
 * clock is confirmed at the new rate. Any failure leaves the core at the
 * higher of the two voltages and never raises the clock above what the
 * supply has been set for.
 */
static int pxa_set_target(struct cpufreq_policy *policy, unsigned int idx)
{
	struct cpufreq_frequency_table *pxa_freqs_table;
	const struct pxa_freqs *pxa_freq_settings, *new;
	struct pxa_cpufreq_data *data = cpufreq_get_driver_data();
	unsigned int old_khz = policy->cur, got_khz;
	int ret;

	find_freq_tables(&pxa_freqs_table, &pxa_freq_settings);
	new = &pxa_freq_settings[idx];

	if (freq_debug)
		pr_debug("Changing CPU frequency from %d Mhz to %d Mhz\n",
			 old_khz / 1000, new->khz / 1000);

	if (new->khz > old_khz) {
		ret = pxa_cpufreq_change_voltage(new);
		if (ret)
			return ret;
	}

	/*
	 * The table holds the clock rates truncated to kHz, and the clock driver
	 * rounds a request down to its closest row at or below it: asking for
	 * exactly 398131 kHz would land on the 298.6 MHz row below 398131.2.
	 * Ask for the end of the kHz instead.
	 */
	if (!pxa_enter_run_mode_398(new->khz)) {
		ret = clk_set_rate(data->clk_core, new->khz * 1000 + 999);
		if (ret) {
			pr_err("Failed to set the core clock to %u kHz: %d\n",
			       new->khz, ret);
			return ret;
		}
	}

	got_khz = pxa_cpufreq_get(policy->cpu);
	if (got_khz != new->khz) {
		pr_err("core clock at %u kHz after asking for %u kHz\n",
		       got_khz, new->khz);
		return -EIO;
	}

	if (new->khz < old_khz && pxa_cpufreq_change_voltage(new))
		pr_warn("vcc_core left at the %u kHz level\n", old_khz);

	return 0;
}

static unsigned int pxa27x_base_max_khz;

/*
 * With the PLL at a multiple of 208 MHz, switching between that rate and
 * 208 MHz only changes the turbo bit and does not stop the system bus. Every
 * other change is a frequency change, which does. A non-zero value of this
 * parameter leaves the governor only those two rows.
 */
#define PXA27x_RUN_KHZ	208000

static unsigned int pxa27x_turbo_only_khz;
static DEFINE_MUTEX(pxa27x_turbo_only_lock);
static bool pxa27x_registered;

/* Called with the policy locked for writing, or before there is a policy. */
static int pxa27x_limit_table(struct cpufreq_policy *policy, unsigned int khz)
{
	unsigned int i;
	bool found = false;

	for (i = 0; i < pxa27x_nr_freqs; i++) {
		if (pxa27x_freq_table[i].frequency == CPUFREQ_TABLE_END)
			break;
		if (pxa27x_freqs[i].khz == khz && khz > PXA27x_RUN_KHZ &&
		    khz <= policy->max)
			found = true;
	}
	if (khz && !found)
		return -EINVAL;

	/* The table length is that of the loop above: ends stay in place. */
	for (i = 0; pxa27x_freq_table[i].frequency != CPUFREQ_TABLE_END; i++) {
		unsigned int row = pxa27x_freqs[pxa27x_freq_table[i].driver_data].khz;

		pxa27x_freq_table[i].frequency =
			!khz || row == PXA27x_RUN_KHZ || row == khz ?
			row : CPUFREQ_ENTRY_INVALID;
	}

	return 0;
}

static int pxa27x_turbo_only_set(const char *val, const struct kernel_param *kp)
{
	struct cpufreq_policy *policy;
	unsigned int khz;
	int ret;

	ret = kstrtouint(val, 0, &khz);
	if (ret)
		return ret;

	guard(mutex)(&pxa27x_turbo_only_lock);

	/* On the command line the value is applied once the table exists. */
	if (!pxa27x_registered) {
		pxa27x_turbo_only_khz = khz;
		return 0;
	}

	policy = cpufreq_cpu_get(0);
	if (!policy)
		return -ENODEV;

	scoped_guard(cpufreq_policy_write, policy) {
		ret = pxa27x_limit_table(policy, khz);
		if (!ret)
			pxa27x_turbo_only_khz = khz;
	}
	cpufreq_cpu_put(policy);
	if (!ret)
		cpufreq_update_policy(0);

	return ret;
}

static const struct kernel_param_ops pxa27x_turbo_only_ops = {
	.set = pxa27x_turbo_only_set,
	.get = param_get_uint,
};
module_param_cb(pxa27x_turbo_only_khz, &pxa27x_turbo_only_ops,
		&pxa27x_turbo_only_khz, 0644);
MODULE_PARM_DESC(pxa27x_turbo_only_khz,
		 "Switch only between 208000 and this rate in kHz, without stopping the system bus (0 = all rates)");

static int pxa_cpufreq_init(struct cpufreq_policy *policy)
{
	struct cpufreq_frequency_table *freq_table;
	const struct pxa_freqs *freqs;

	/* set default policy and cpuinfo */
	policy->cpuinfo.transition_latency = 1000; /* FIXME: 1 us, assumed */

	find_freq_tables(&freq_table, &freqs);
	if (cpu_is_pxa25x())
		pr_info("using %s frequency table\n",
			pxa255_turbo_table ? "turbo" : "run");
	policy->freq_table = freq_table;

	/*
	 * Seed the scaling_max_freq request below the boost frequencies, so
	 * that enabling boost only makes them selectable.
	 */
	if (cpu_is_pxa27x() && pxa_cpufreq_driver.set_boost)
		policy->max = pxa27x_base_max_khz;

	pr_info("frequency change support initialized\n");

	return 0;
}

/* cpufreq_frequency_table_cpuinfo() only ever raises cpuinfo.max_freq */
static int pxa_cpufreq_set_boost(struct cpufreq_policy *policy, int state)
{
	policy->cpuinfo.max_freq = 0;
	return cpufreq_boost_set_sw(policy, state);
}

static void pxa_cpufreq_setup_tables(void)
{
	unsigned int i, n = 0, cap;
	bool boost = false;

	/* Generate pxa25x the run cpufreq_frequency_table struct */
	for (i = 0; i < NUM_PXA25x_RUN_FREQS; i++) {
		pxa255_run_freq_table[i].frequency = pxa255_run_freqs[i].khz;
		pxa255_run_freq_table[i].driver_data = i;
	}
	pxa255_run_freq_table[i].frequency = CPUFREQ_TABLE_END;

	/* Generate pxa25x the turbo cpufreq_frequency_table struct */
	for (i = 0; i < NUM_PXA25x_TURBO_FREQS; i++) {
		pxa255_turbo_freq_table[i].frequency =
			pxa255_turbo_freqs[i].khz;
		pxa255_turbo_freq_table[i].driver_data = i;
	}
	pxa255_turbo_freq_table[i].frequency = CPUFREQ_TABLE_END;

	pxa255_turbo_table = !!pxa255_turbo_table;

	if (!cpu_is_pxa27x())
		return;

	/* vcc_core decides which table entries the board can use */
	cap = pxa27x_setup_freqs();

	/* Generate the pxa27x cpufreq_frequency_table struct */
	for (i = 0; i < pxa27x_nr_freqs; i++) {
		if (pxa27x_freqs[i].khz > cap)
			break;
		pxa27x_freq_table[n].frequency = pxa27x_freqs[i].khz;
		pxa27x_freq_table[n].driver_data = i;
		if (pxa27x_freqs[i].turbo) {
			pxa27x_freq_table[n].flags = CPUFREQ_BOOST_FREQ;
			boost = true;
		} else {
			pxa27x_base_max_khz = pxa27x_freqs[i].khz;
		}
		n++;
	}
	pxa27x_freq_table[n].driver_data = n;
	pxa27x_freq_table[n].frequency = CPUFREQ_TABLE_END;

	if (boost && pxa27x_base_max_khz)
		pxa_cpufreq_driver.set_boost = pxa_cpufreq_set_boost;
}

static struct cpufreq_driver pxa_cpufreq_driver = {
	.flags	= CPUFREQ_NEED_INITIAL_FREQ_CHECK,
	.verify	= cpufreq_generic_frequency_table_verify,
	.target_index = pxa_set_target,
	.init	= pxa_cpufreq_init,
	.get	= pxa_cpufreq_get,
	.name	= "PXA2xx",
	.driver_data = &pxa_cpufreq_data,
};

static void pxa_cpufreq_release(void)
{
	if (pxa27x_opp_dev)
		dev_pm_opp_of_remove_table(pxa27x_opp_dev);
	pxa27x_opp_dev = NULL;
	pxa27x_put_grade();
	if (vcc_core)
		regulator_put(vcc_core);
	vcc_core = NULL;
}

/*
 * The tables are built in place from vcc_core and the OPP table, so they are
 * set up once: the supply lookup comes before anything that changes state,
 * and the device cannot be unbound and probed again.
 */
static int pxa_cpufreq_probe(struct platform_device *pdev)
{
	int ret;

	if (cpu_is_pxa27x()) {
		ret = pxa_cpufreq_init_voltages();
		if (ret)
			return dev_err_probe(&pdev->dev, ret,
					     "waiting for vcc_core\n");
	}

	pxa_cpufreq_data.clk_core = clk_get_sys(NULL, "core");
	if (IS_ERR(pxa_cpufreq_data.clk_core)) {
		pxa_cpufreq_release();
		return PTR_ERR(pxa_cpufreq_data.clk_core);
	}

	pxa_cpufreq_setup_tables();
	ret = cpufreq_register_driver(&pxa_cpufreq_driver);
	if (ret) {
		pxa_cpufreq_release();
		return ret;
	}

	if (cpu_is_pxa27x()) {
		unsigned int khz;

		scoped_guard(mutex, &pxa27x_turbo_only_lock) {
			pxa27x_registered = true;
			khz = pxa27x_turbo_only_khz;
			pxa27x_turbo_only_khz = 0;
		}
		if (khz) {
			char val[16];

			snprintf(val, sizeof(val), "%u", khz);
			if (pxa27x_turbo_only_set(val, NULL))
				pr_warn("cannot switch only to %u kHz\n", khz);
		}
	}
	return 0;
}

static void pxa_cpufreq_remove(struct platform_device *pdev)
{
	cpufreq_unregister_driver(&pxa_cpufreq_driver);
	pxa_cpufreq_release();
}

static struct platform_driver pxa_cpufreq_platdrv = {
	.driver = {
		.name = "pxa2xx-cpufreq",
		.suppress_bind_attrs = true,
	},
	.probe = pxa_cpufreq_probe,
	.remove = pxa_cpufreq_remove,
};

static struct platform_device *pxa_cpufreq_pdev;

static int __init pxa_cpu_init(void)
{
	int ret;

	if (!cpu_is_pxa25x() && !cpu_is_pxa27x())
		return -ENODEV;

	ret = platform_driver_register(&pxa_cpufreq_platdrv);
	if (ret)
		return ret;

	pxa_cpufreq_pdev = platform_device_register_simple("pxa2xx-cpufreq",
							   PLATFORM_DEVID_NONE,
							   NULL, 0);
	if (IS_ERR(pxa_cpufreq_pdev)) {
		platform_driver_unregister(&pxa_cpufreq_platdrv);
		return PTR_ERR(pxa_cpufreq_pdev);
	}
	return 0;
}

static void __exit pxa_cpu_exit(void)
{
	platform_device_unregister(pxa_cpufreq_pdev);
	platform_driver_unregister(&pxa_cpufreq_platdrv);
}


MODULE_AUTHOR("Intrinsyc Software Inc.");
MODULE_DESCRIPTION("CPU frequency changing driver for the PXA architecture");
MODULE_LICENSE("GPL");
module_init(pxa_cpu_init);
module_exit(pxa_cpu_exit);
