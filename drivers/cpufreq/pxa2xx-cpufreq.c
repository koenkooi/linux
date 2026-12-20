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
#include <linux/sched.h>
#include <linux/init.h>
#include <linux/clk/pxa.h>
#include <linux/cpufreq.h>
#include <linux/err.h>
#include <linux/regulator/consumer.h>
#include <linux/soc/pxa/cpu.h>
#include <linux/io.h>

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

struct pxa_freqs {
	unsigned int khz;
	int vmin;
	int vmax;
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

#ifdef CONFIG_REGULATOR

static int pxa_cpufreq_change_voltage(const struct pxa_freqs *pxa_freq)
{
	int ret = 0;
	int vmin, vmax;

	if (!cpu_is_pxa27x())
		return 0;

	vmin = pxa_freq->vmin;
	vmax = pxa_freq->vmax;
	if ((vmin == -1) || (vmax == -1))
		return 0;

	ret = regulator_set_voltage(vcc_core, vmin, vmax);
	if (ret)
		pr_err("Failed to set vcc_core to %d..%d uV: %d\n",
		       vmin, vmax, ret);
	return ret;
}

static void pxa_cpufreq_init_voltages(void)
{
	/*
	 * regulator_get() succeeds against the always-present dummy
	 * regulator when no real "vcc_core" supply is registered, so use
	 * the optional variant to tell a genuine miss from the dummy.
	 */
	vcc_core = regulator_get_optional(NULL, "vcc_core");
	if (IS_ERR(vcc_core)) {
		pr_info("Didn't find vcc_core regulator\n");
		vcc_core = NULL;
	} else {
		pr_info("Found vcc_core regulator\n");
	}
}
#else
static int pxa_cpufreq_change_voltage(const struct pxa_freqs *pxa_freq)
{
	return 0;
}

static void pxa_cpufreq_init_voltages(void) { }
#endif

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

static void pxa27x_guess_max_freq(void)
{
	if (!pxa27x_maxfreq) {
		pxa27x_maxfreq = 416000;
		pr_info("PXA CPU 27x max frequency not defined (pxa27x_maxfreq), assuming pxa271 with %dkHz maxfreq\n",
			pxa27x_maxfreq);
	} else {
		pxa27x_maxfreq *= 1000;
	}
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

	if (vcc_core && new->khz > old_khz) {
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

	if (vcc_core && new->khz < old_khz &&
	    pxa_cpufreq_change_voltage(new))
		pr_warn("vcc_core left at the %u kHz level\n", old_khz);

	return 0;
}

static int pxa_cpufreq_init(struct cpufreq_policy *policy)
{
	int i;
	unsigned int freq;
	struct cpufreq_frequency_table *pxa255_freq_table;
	const struct pxa_freqs *pxa255_freqs;

	/* try to guess pxa27x cpu */
	if (cpu_is_pxa27x())
		pxa27x_guess_max_freq();

	pxa_cpufreq_init_voltages();

	/* set default policy and cpuinfo */
	policy->cpuinfo.transition_latency = 1000; /* FIXME: 1 ms, assumed */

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

	/* Generate the pxa27x cpufreq_frequency_table struct */
	for (i = 0; i < NUM_PXA27x_FREQS; i++) {
		freq = pxa27x_freqs[i].khz;
		if (freq > pxa27x_maxfreq)
			break;
		pxa27x_freq_table[i].frequency = freq;
		pxa27x_freq_table[i].driver_data = i;
	}
	pxa27x_freq_table[i].driver_data = i;
	pxa27x_freq_table[i].frequency = CPUFREQ_TABLE_END;

	/*
	 * Set the policy's minimum and maximum frequencies from the tables
	 * just constructed.  This sets cpuinfo.mxx_freq, min and max.
	 */
	if (cpu_is_pxa25x()) {
		find_freq_tables(&pxa255_freq_table, &pxa255_freqs);
		pr_info("using %s frequency table\n",
			pxa255_turbo_table ? "turbo" : "run");

		policy->freq_table = pxa255_freq_table;
	}
	else if (cpu_is_pxa27x()) {
		policy->freq_table = pxa27x_freq_table;
	}

	pr_info("frequency change support initialized\n");

	return 0;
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

static int __init pxa_cpu_init(void)
{
	int ret = -ENODEV;

	pxa_cpufreq_data.clk_core = clk_get_sys(NULL, "core");
	if (IS_ERR(pxa_cpufreq_data.clk_core))
		return PTR_ERR(pxa_cpufreq_data.clk_core);

	if (cpu_is_pxa25x() || cpu_is_pxa27x())
		ret = cpufreq_register_driver(&pxa_cpufreq_driver);
	return ret;
}

static void __exit pxa_cpu_exit(void)
{
	cpufreq_unregister_driver(&pxa_cpufreq_driver);
}


MODULE_AUTHOR("Intrinsyc Software Inc.");
MODULE_DESCRIPTION("CPU frequency changing driver for the PXA architecture");
MODULE_LICENSE("GPL");
module_init(pxa_cpu_init);
module_exit(pxa_cpu_exit);
