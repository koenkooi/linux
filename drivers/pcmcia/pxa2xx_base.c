// SPDX-License-Identifier: GPL-2.0-only
/*======================================================================

  Device driver for the PCMCIA control functionality of PXA2xx
  microprocessors.


    (c) Ian Molton (spyro@f2s.com) 2003
    (c) Stefan Eletzhofer (stefan.eletzhofer@inquant.de) 2003,4

    derived from sa11xx_base.c

     Portions created by John G. Dorsey are
     Copyright (C) 1999 John G. Dorsey.

  ======================================================================*/

#include <linux/module.h>
#include <linux/slab.h>
#include <linux/init.h>
#include <linux/cpufreq.h>
#include <linux/ioport.h>
#include <linux/kernel.h>
#include <linux/spinlock.h>
#include <linux/platform_device.h>
#include <linux/soc/pxa/cpu.h>
#include <linux/soc/pxa/smemc.h>

#include <asm/io.h>
#include <asm/irq.h>
#include <asm/mach-types.h>

#include <pcmcia/ss.h>
#include <pcmcia/cistpl.h>

#include "soc_common.h"
#include "pxa2xx_base.h"

/*
 * Personal Computer Memory Card International Association (PCMCIA) sockets
 */

#define PCMCIAPrtSp	0x04000000	/* PCMCIA Partition Space [byte]   */
#define PCMCIASp	(4*PCMCIAPrtSp)	/* PCMCIA Space [byte]             */
#define PCMCIAIOSp	PCMCIAPrtSp	/* PCMCIA I/O Space [byte]         */
#define PCMCIAAttrSp	PCMCIAPrtSp	/* PCMCIA Attribute Space [byte]   */
#define PCMCIAMemSp	PCMCIAPrtSp	/* PCMCIA Memory Space [byte]      */

#define PCMCIA0Sp	PCMCIASp	/* PCMCIA 0 Space [byte]           */
#define PCMCIA0IOSp	PCMCIAIOSp	/* PCMCIA 0 I/O Space [byte]       */
#define PCMCIA0AttrSp	PCMCIAAttrSp	/* PCMCIA 0 Attribute Space [byte] */
#define PCMCIA0MemSp	PCMCIAMemSp	/* PCMCIA 0 Memory Space [byte]    */

#define PCMCIA1Sp	PCMCIASp	/* PCMCIA 1 Space [byte]           */
#define PCMCIA1IOSp	PCMCIAIOSp	/* PCMCIA 1 I/O Space [byte]       */
#define PCMCIA1AttrSp	PCMCIAAttrSp	/* PCMCIA 1 Attribute Space [byte] */
#define PCMCIA1MemSp	PCMCIAMemSp	/* PCMCIA 1 Memory Space [byte]    */

#define _PCMCIA(Nb)			/* PCMCIA [0..1]                   */ \
			(0x20000000 + (Nb) * PCMCIASp)
#define _PCMCIAIO(Nb)	_PCMCIA(Nb)	/* PCMCIA I/O [0..1]               */
#define _PCMCIAAttr(Nb)			/* PCMCIA Attribute [0..1]         */ \
			(_PCMCIA(Nb) + 2 * PCMCIAPrtSp)
#define _PCMCIAMem(Nb)			/* PCMCIA Memory [0..1]            */ \
			(_PCMCIA(Nb) + 3 * PCMCIAPrtSp)

#define _PCMCIA0	_PCMCIA(0)	/* PCMCIA 0                        */
#define _PCMCIA0IO	_PCMCIAIO(0)	/* PCMCIA 0 I/O                    */
#define _PCMCIA0Attr	_PCMCIAAttr(0)	/* PCMCIA 0 Attribute              */
#define _PCMCIA0Mem	_PCMCIAMem(0)	/* PCMCIA 0 Memory                 */

#define _PCMCIA1	_PCMCIA(1)	/* PCMCIA 1                        */
#define _PCMCIA1IO	_PCMCIAIO(1)	/* PCMCIA 1 I/O                    */
#define _PCMCIA1Attr	_PCMCIAAttr(1)	/* PCMCIA 1 Attribute              */
#define _PCMCIA1Mem	_PCMCIAMem(1)	/* PCMCIA 1 Memory                 */


#define MCXX_SETUP_MASK     (0x7f)
#define MCXX_ASST_MASK      (0x1f)
#define MCXX_HOLD_MASK      (0x3f)
#define MCXX_SETUP_SHIFT    (0)
#define MCXX_ASST_SHIFT     (7)
#define MCXX_HOLD_SHIFT     (14)

/*
 * A cycle time that needs more cycles than a field holds would wrap into a
 * short cycle through the mask, so the fields saturate at their longest
 * setting instead.
 */
static inline u_int pxa2xx_mcxx_hold(u_int pcmcia_cycle_ns,
				     u_int mem_clk_10khz)
{
	u_int code = pcmcia_cycle_ns * mem_clk_10khz;
	return min((code / 300000) + ((code % 300000) ? 1 : 0) - 1,
		   (u_int)MCXX_HOLD_MASK);
}

static inline u_int pxa2xx_mcxx_asst(u_int pcmcia_cycle_ns,
				     u_int mem_clk_10khz)
{
	u_int code = pcmcia_cycle_ns * mem_clk_10khz;
	return min((code / 300000) + ((code % 300000) ? 1 : 0) + 1,
		   (u_int)MCXX_ASST_MASK);
}

static inline u_int pxa2xx_mcxx_setup(u_int pcmcia_cycle_ns,
				      u_int mem_clk_10khz)
{
	u_int code = pcmcia_cycle_ns * mem_clk_10khz;
	return min((code / 100000) + ((code % 100000) ? 1 : 0) - 1,
		   (u_int)MCXX_SETUP_MASK);
}

/* This function returns the (approximate) command assertion period, in
 * nanoseconds, for a given CPU clock frequency and MCXX_ASST value:
 */
static inline u_int pxa2xx_pcmcia_cmd_time(u_int mem_clk_10khz,
					   u_int pcmcia_mcxx_asst)
{
	return (300000 * (pcmcia_mcxx_asst + 1) / mem_clk_10khz);
}

static uint32_t pxa2xx_pcmcia_mcmem(int sock, int speed, int clock)
{
	uint32_t val;

	val = ((pxa2xx_mcxx_setup(speed, clock)
		& MCXX_SETUP_MASK) << MCXX_SETUP_SHIFT)
		| ((pxa2xx_mcxx_asst(speed, clock)
		& MCXX_ASST_MASK) << MCXX_ASST_SHIFT)
		| ((pxa2xx_mcxx_hold(speed, clock)
		& MCXX_HOLD_MASK) << MCXX_HOLD_SHIFT);

	return val;
}

static int pxa2xx_pcmcia_mcio(int sock, int speed, int clock)
{
	uint32_t val;

	val = ((pxa2xx_mcxx_setup(speed, clock)
		& MCXX_SETUP_MASK) << MCXX_SETUP_SHIFT)
		| ((pxa2xx_mcxx_asst(speed, clock)
		& MCXX_ASST_MASK) << MCXX_ASST_SHIFT)
		| ((pxa2xx_mcxx_hold(speed, clock)
		& MCXX_HOLD_MASK) << MCXX_HOLD_SHIFT);


	return val;
}

static int pxa2xx_pcmcia_mcatt(int sock, int speed, int clock)
{
	uint32_t val;

	val = ((pxa2xx_mcxx_setup(speed, clock)
		& MCXX_SETUP_MASK) << MCXX_SETUP_SHIFT)
		| ((pxa2xx_mcxx_asst(speed, clock)
		& MCXX_ASST_MASK) << MCXX_ASST_SHIFT)
		| ((pxa2xx_mcxx_hold(speed, clock)
		& MCXX_HOLD_MASK) << MCXX_HOLD_SHIFT);


	return val;
}

/*
 * Floor for the programmed I/O cycle time, in nanoseconds, for cards that
 * never negotiate one. The SOC_PCMCIA_IO_ACCESS default of soc_common is
 * 165ns, the PC Card Release 7 figure, and is what gets programmed at probe.
 * A 16-bit Prism WLAN card reads back 0xffff at that setting and only works
 * once the cycle is stretched, so 600ns is an empirical floor for cards that
 * never ask for anything, not a specification figure. pccard_io_map.speed is
 * the command width (PC Card twIORD/twIOWR), and on that scale even ATA PIO
 * mode 0 is 165ns, see pcmcia_pio_t2_ns[] in drivers/ata/pata_pcmcia.c.
 *
 * It is much slower than the slowest PIO mode, so it must not be applied on
 * top of a figure a device asked for: pcmcia_fixup_iospeed() feeds libata's
 * negotiated PIO t2 through soc_common_pcmcia_set_io_map(), and flooring
 * that would discard the negotiation. Only timing.io is ever raised.
 */
static unsigned short io_access_ns = 600;
module_param(io_access_ns, ushort, 0444);
MODULE_PARM_DESC(io_access_ns,
		 "Minimum programmed PCMCIA I/O cycle time in ns for cards that do not negotiate one (default 600)");

static bool honour_negotiated = true;
module_param(honour_negotiated, bool, 0444);
MODULE_PARM_DESC(honour_negotiated,
		 "Program a negotiated I/O access time as-is instead of flooring it at io_access_ns (default Y)");

/*
 * Carry one SET, ASST or HOLD field from the memory clock it was chosen at
 * to the current one without shortening the time it stands for. That time
 * is taken as proportional to the field plus a fixed offset of -1 to 2;
 * the result is the larger of the two extremes, so it holds for any offset
 * in that range. Both extremes give the field itself at the same clock.
 */
static u32 pxa2xx_mcxx_scale(u32 field, unsigned long clk_hz,
			     unsigned long ref_hz)
{
	u64 lo = 0, hi;

	/* A zero field still stands for up to two cycles on the high side. */
	if (field)
		lo = DIV_ROUND_UP_ULL((u64)(field - 1) * clk_hz, ref_hz) + 1;
	hi = DIV_ROUND_UP_ULL((u64)(field + 2) * clk_hz, ref_hz);
	hi = hi > 2 ? hi - 2 : 0;

	return max(lo, hi);
}

static u32 pxa2xx_mcxx_raise(u32 val, u32 min, unsigned long clk_hz,
			     unsigned long ref_hz)
{
	static const struct {
		u32 shift;
		u32 mask;
	} fields[] = {
		{ MCXX_SETUP_SHIFT, MCXX_SETUP_MASK },
		{ MCXX_ASST_SHIFT, MCXX_ASST_MASK },
		{ MCXX_HOLD_SHIFT, MCXX_HOLD_MASK },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(fields); i++) {
		u32 shift = fields[i].shift, mask = fields[i].mask;
		u32 cur = (val >> shift) & mask;
		u32 floor = pxa2xx_mcxx_scale((min >> shift) & mask,
					      clk_hz, ref_hz);

		floor = min(floor, mask);
		if (cur < floor)
			val = (val & ~(mask << shift)) | (floor << shift);
	}

	return val;
}

/**
 * pxa2xx_pcmcia_set_timing_min - program a socket's timing with a floor
 * @skt: the socket
 * @floor: register values no field may end up below, or NULL for none
 * @floor_clk_hz: the memory clock @floor was chosen at
 *
 * Some boards ship firmware whose PC Card timing is the only one known to
 * work with their sockets and the cards sold for them. The timing computed
 * from the card's access speeds can be shorter, so each field is raised to
 * the time @floor gives it at @floor_clk_hz, re-derived for the current clock.
 */
int pxa2xx_pcmcia_set_timing_min(struct soc_pcmcia_socket *skt,
				 const struct pxa2xx_mcxx_timing *floor,
				 unsigned long floor_clk_hz)
{
	unsigned long rate = clk_get_rate(skt->clk);
	unsigned long clk = rate / 10000;
	struct soc_pcmcia_timing timing;
	int sock = skt->nr;
	u32 mcmem, mcatt, mcio;

	soc_common_pcmcia_get_timing(skt, &timing);

	if (!honour_negotiated || !soc_pcmcia_io_negotiated(skt))
		timing.io = max(timing.io, io_access_ns);

	mcmem = pxa2xx_pcmcia_mcmem(sock, timing.mem, clk);
	mcatt = pxa2xx_pcmcia_mcatt(sock, timing.attr, clk);
	mcio = pxa2xx_pcmcia_mcio(sock, timing.io, clk);

	if (floor && floor_clk_hz && rate) {
		mcmem = pxa2xx_mcxx_raise(mcmem, floor->mcmem, rate,
					  floor_clk_hz);
		mcatt = pxa2xx_mcxx_raise(mcatt, floor->mcatt, rate,
					  floor_clk_hz);
		mcio = pxa2xx_mcxx_raise(mcio, floor->mcio, rate, floor_clk_hz);
	}

	pxa_smemc_set_pcmcia_timing(sock, mcmem, mcatt, mcio);

	return 0;
}
EXPORT_SYMBOL(pxa2xx_pcmcia_set_timing_min);

static int pxa2xx_pcmcia_set_timing(struct soc_pcmcia_socket *skt)
{
	return pxa2xx_pcmcia_set_timing_min(skt, NULL, 0);
}

#ifdef CONFIG_CPU_FREQ

static int
pxa2xx_pcmcia_frequency_change(struct soc_pcmcia_socket *skt,
			       unsigned long val,
			       struct cpufreq_freqs *freqs)
{
	/*
	 * The cycle counts are derived from the memory clock, which only
	 * reads back as its new value once the transition is done. A call
	 * before a speed-up still sees the old rate and reprograms what is
	 * already there, so every transition is handled afterwards.
	 */
	if (val == CPUFREQ_POSTCHANGE) {
		debug(skt, 2, "new frequency %u.%uMHz, post-updating\n",
		      freqs->new / 1000, (freqs->new / 100) % 10);
		skt->ops->set_timing(skt);
	}
	return 0;
}
#endif

void pxa2xx_configure_sockets(struct device *dev, struct pcmcia_low_level *ops)
{
	/*
	 * MECR:NOS tells the controller a second socket exists. Without it
	 * socket 1 is never selected, so its windows read as an undriven bus.
	 */
	pxa_smemc_set_pcmcia_socket((ops->first + ops->nr) > 1 ? 2 : 1);
}
EXPORT_SYMBOL(pxa2xx_configure_sockets);

static const char *skt_names[] = {
	"PCMCIA socket 0",
	"PCMCIA socket 1",
};

#define SKT_DEV_INFO_SIZE(n) \
	(sizeof(struct skt_dev_info) + (n)*sizeof(struct soc_pcmcia_socket))

int pxa2xx_drv_pcmcia_add_one(struct soc_pcmcia_socket *skt)
{
	skt->res_skt.start = _PCMCIA(skt->nr);
	skt->res_skt.end = _PCMCIA(skt->nr) + PCMCIASp - 1;
	skt->res_skt.name = skt_names[skt->nr];
	skt->res_skt.flags = IORESOURCE_MEM;

	skt->res_io.start = _PCMCIAIO(skt->nr);
	skt->res_io.end = _PCMCIAIO(skt->nr) + PCMCIAIOSp - 1;
	skt->res_io.name = "io";
	skt->res_io.flags = IORESOURCE_MEM | IORESOURCE_BUSY;

	skt->res_mem.start = _PCMCIAMem(skt->nr);
	skt->res_mem.end = _PCMCIAMem(skt->nr) + PCMCIAMemSp - 1;
	skt->res_mem.name = "memory";
	skt->res_mem.flags = IORESOURCE_MEM;

	skt->res_attr.start = _PCMCIAAttr(skt->nr);
	skt->res_attr.end = _PCMCIAAttr(skt->nr) + PCMCIAAttrSp - 1;
	skt->res_attr.name = "attribute";
	skt->res_attr.flags = IORESOURCE_MEM;

	return soc_pcmcia_add_one(skt);
}
EXPORT_SYMBOL(pxa2xx_drv_pcmcia_add_one);

void pxa2xx_drv_pcmcia_ops(struct pcmcia_low_level *ops)
{
	/* Provide our PXA2xx specific timing routines. */
	ops->set_timing  = pxa2xx_pcmcia_set_timing;
#ifdef CONFIG_CPU_FREQ
	ops->frequency_change = pxa2xx_pcmcia_frequency_change;
#endif
}
EXPORT_SYMBOL(pxa2xx_drv_pcmcia_ops);

static int pxa2xx_drv_pcmcia_probe(struct platform_device *dev)
{
	int i, ret = 0;
	struct pcmcia_low_level *ops;
	struct skt_dev_info *sinfo;
	struct soc_pcmcia_socket *skt;
	struct clk *clk;

	ops = (struct pcmcia_low_level *)dev->dev.platform_data;
	if (!ops) {
		ret = -ENODEV;
		goto err0;
	}

	if (ops->first + ops->nr > ARRAY_SIZE(skt_names)) {
		dev_err(&dev->dev, "sockets %u to %u do not exist, the controller has %zu\n",
			ops->first, ops->first + ops->nr - 1,
			ARRAY_SIZE(skt_names));
		ret = -EINVAL;
		goto err0;
	}

	if (cpu_is_pxa320() && ops->nr > 1) {
		dev_err(&dev->dev, "pxa320 supports only one pcmcia slot");
		ret = -EINVAL;
		goto err0;
	}

	clk = devm_clk_get(&dev->dev, NULL);
	if (IS_ERR(clk))
		return -ENODEV;

	pxa2xx_drv_pcmcia_ops(ops);

	sinfo = devm_kzalloc(&dev->dev, SKT_DEV_INFO_SIZE(ops->nr),
			     GFP_KERNEL);
	if (!sinfo)
		return -ENOMEM;

	sinfo->nskt = ops->nr;

	/* Initialize processor specific parameters */
	for (i = 0; i < ops->nr; i++) {
		skt = &sinfo->skt[i];

		skt->nr = ops->first + i;
		skt->clk = clk;
		soc_pcmcia_init_one(skt, ops, &dev->dev);

		ret = pxa2xx_drv_pcmcia_add_one(skt);
		if (ret)
			goto err1;
	}

	pxa2xx_configure_sockets(&dev->dev, ops);
	dev_set_drvdata(&dev->dev, sinfo);

	return 0;

err1:
	while (--i >= 0)
		soc_pcmcia_remove_one(&sinfo->skt[i]);

err0:
	return ret;
}

static void pxa2xx_drv_pcmcia_remove(struct platform_device *dev)
{
	struct skt_dev_info *sinfo = platform_get_drvdata(dev);
	int i;

	for (i = 0; i < sinfo->nskt; i++)
		soc_pcmcia_remove_one(&sinfo->skt[i]);
}

static int pxa2xx_drv_pcmcia_resume(struct device *dev)
{
	struct pcmcia_low_level *ops = (struct pcmcia_low_level *)dev->platform_data;

	pxa2xx_configure_sockets(dev, ops);
	return 0;
}

static const struct dev_pm_ops pxa2xx_drv_pcmcia_pm_ops = {
	.resume		= pxa2xx_drv_pcmcia_resume,
};

static struct platform_driver pxa2xx_pcmcia_driver = {
	.probe		= pxa2xx_drv_pcmcia_probe,
	.remove		= pxa2xx_drv_pcmcia_remove,
	.driver		= {
		.name	= "pxa2xx-pcmcia",
		.pm	= &pxa2xx_drv_pcmcia_pm_ops,
	},
};

static int __init pxa2xx_pcmcia_init(void)
{
	return platform_driver_register(&pxa2xx_pcmcia_driver);
}

static void __exit pxa2xx_pcmcia_exit(void)
{
	platform_driver_unregister(&pxa2xx_pcmcia_driver);
}

fs_initcall(pxa2xx_pcmcia_init);
module_exit(pxa2xx_pcmcia_exit);

MODULE_AUTHOR("Stefan Eletzhofer <stefan.eletzhofer@inquant.de> and Ian Molton <spyro@f2s.com>");
MODULE_DESCRIPTION("Linux PCMCIA Card Services: PXA2xx core socket driver");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:pxa2xx-pcmcia");
