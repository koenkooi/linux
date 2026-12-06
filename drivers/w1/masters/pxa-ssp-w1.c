// SPDX-License-Identifier: GPL-2.0-only
/*
 * 1-Wire bus master on a PXA27x SSP port
 *
 * Every 1-Wire time slot is one 10-bit frame in TI synchronous serial
 * format, shifted out MSB first on TXD while RXD samples the bus. The
 * reset pulse and the read and write slots differ only in the frame
 * pattern and the bit clock, so the SSP times each slot by itself and
 * interrupts or preemption between slots only stretch the idle time.
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pxa2xx_ssp.h>
#include <linux/time.h>
#include <linux/w1.h>

/* 1354 and 106 periods of the 13 MHz SSP clock */
#define SSP_W1_RESET_BIT_NS	104154
#define SSP_W1_SLOT_BIT_NS	8154

#define SSP_W1_FRAME_BITS	10
#define SSP_W1_FRAME_MASK	GENMASK(SSP_W1_FRAME_BITS - 1, 0)

/* All bits high: the bus stays released. */
#define SSP_W1_FRAME_IDLE	0x3ff
/* Five bits low, then five bits high for the presence pulse. */
#define SSP_W1_FRAME_RESET	0x01f
/* One bit low, nine high: a write 1 slot, and a read slot. */
#define SSP_W1_FRAME_WRITE1	0x1ff
/* Nine bits low, one high. */
#define SSP_W1_FRAME_WRITE0	0x001

/*
 * The first received bit is the master's own low pulse. A read slot
 * returns 1 only when the slave left all of the remaining bits high.
 */
#define SSP_W1_READ1_MIN	0x1ff

#define SSP_W1_TIMEOUT_US	10000

struct ssp_w1 {
	struct device *dev;
	struct ssp_device *ssp;
	struct pinctrl *pinctrl;
	struct pinctrl_state *pins_default;
	struct pinctrl_state *pins_gpio;
	u32 sscr0_reset;
	u32 sscr0_slot;
	struct w1_bus_master master;
};

static void ssp_w1_drain(struct ssp_w1 *w)
{
	while (pxa_ssp_read_reg(w->ssp, SSSR) & SSSR_RNE)
		pxa_ssp_read_reg(w->ssp, SSDR);
}

static int ssp_w1_frame(struct ssp_w1 *w, u32 tx, u32 *rx,
			unsigned int poll_us)
{
	void __iomem *sssr = w->ssp->mmio_base + SSSR;
	u32 val;
	int ret;

	ret = readl_poll_timeout(sssr, val, val & SSSR_TNF, poll_us,
				 SSP_W1_TIMEOUT_US);
	if (ret)
		goto timeout;

	pxa_ssp_write_reg(w->ssp, SSDR, tx);

	ret = readl_poll_timeout(sssr, val, val & SSSR_RNE, poll_us,
				 SSP_W1_TIMEOUT_US);
	if (ret)
		goto timeout;

	*rx = pxa_ssp_read_reg(w->ssp, SSDR) & SSP_W1_FRAME_MASK;
	return 0;

timeout:
	dev_err_ratelimited(w->dev, "SSP frame timed out (SSSR %#x)\n", val);
	return ret;
}

/*
 * Reprogram the bit clock with TXD parked as a GPIO driven high, and
 * clock one all-ones frame through the freshly enabled port before
 * handing TXD back to it, so that the bus never sees the port's output
 * while it is disabled or restarting. The frame samples the idle bus,
 * which tells whether DQ is held low.
 */
static int ssp_w1_set_clock(struct ssp_w1 *w, u32 sscr0, u32 *idle)
{
	unsigned int poll_us = sscr0 == w->sscr0_reset ? 100 : 10;
	int ret;

	ret = pinctrl_select_state(w->pinctrl, w->pins_gpio);
	if (ret)
		return ret;

	/* SSCR0 may only change while the port is disabled. */
	pxa_ssp_disable(w->ssp);
	pxa_ssp_write_reg(w->ssp, SSCR0, sscr0);
	pxa_ssp_write_reg(w->ssp, SSCR1, 0);
	pxa_ssp_enable(w->ssp);
	ssp_w1_drain(w);

	ret = ssp_w1_frame(w, SSP_W1_FRAME_IDLE, idle, poll_us);

	if (pinctrl_select_state(w->pinctrl, w->pins_default) && !ret)
		ret = -EIO;

	usleep_range(1000, 1500);

	return ret;
}

static u8 ssp_w1_reset_bus(void *data)
{
	struct ssp_w1 *w = data;
	u32 idle, rx;

	if (ssp_w1_set_clock(w, w->sscr0_reset, &idle))
		return 1;

	if (ssp_w1_frame(w, SSP_W1_FRAME_RESET, &rx, 100))
		return 1;

	if (rx != SSP_W1_FRAME_RESET)
		dev_dbg(w->dev, "presence pulse sampled (%#x)\n", rx);

	usleep_range(2000, 2500);

	if (ssp_w1_set_clock(w, w->sscr0_slot, &rx))
		return 1;

	/*
	 * The vendor software does not check for a presence pulse, and the
	 * 104 us bit clock can miss a short one, so the reset only reports
	 * whether the bus idles high and leaves detection to the search.
	 */
	if (idle != SSP_W1_FRAME_IDLE) {
		dev_dbg(w->dev, "DQ not idle high (%#x)\n", idle);
		return 1;
	}

	return 0;
}

static u8 ssp_w1_touch_bit(void *data, u8 bit)
{
	struct ssp_w1 *w = data;
	u32 rx;

	ssp_w1_drain(w);

	if (ssp_w1_frame(w, bit ? SSP_W1_FRAME_WRITE1 : SSP_W1_FRAME_WRITE0,
			 &rx, 10))
		return 1;

	return bit && rx >= SSP_W1_READ1_MIN;
}

static void ssp_w1_write_byte(void *data, u8 byte)
{
	int i;

	for (i = 0; i < 8; i++)
		ssp_w1_touch_bit(data, byte & BIT(i));

	/*
	 * The vendor driver queues a byte's slots in the TX FIFO and then
	 * waits for the FIFO to drain, which leaves the bus idle for at
	 * least 1 ms after every byte. Each slot here has completed by now;
	 * the gap only keeps the bus timing the gauge sees from that driver.
	 */
	usleep_range(1000, 1500);
}

static u32 ssp_w1_sscr0(struct ssp_w1 *w, unsigned long rate, u32 bit_ns)
{
	u64 div = DIV_ROUND_CLOSEST_ULL((u64)rate * bit_ns, NSEC_PER_SEC);

	if (div < 1 || div > 4096) {
		dev_err(w->dev, "SSP clock %lu Hz out of range\n", rate);
		return 0;
	}

	return SSCR0_TI | SSCR0_DataSize(SSP_W1_FRAME_BITS) |
	       SSCR0_SCR((u32)div - 1);
}

static void ssp_w1_ssp_free(void *data)
{
	pxa_ssp_free(data);
}

static void ssp_w1_clk_disable(void *data)
{
	clk_disable_unprepare(data);
}

static void ssp_w1_ssp_disable(void *data)
{
	struct ssp_w1 *w = data;

	/* Park TXD on the GPIO before the port stops driving it. */
	pinctrl_select_state(w->pinctrl, w->pins_gpio);
	pxa_ssp_write_reg(w->ssp, SSCR0, 0);
}

static void ssp_w1_remove_master(void *data)
{
	w1_remove_master_device(data);
}

static int ssp_w1_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np;
	struct gpio_desc *txd;
	struct ssp_w1 *w;
	unsigned long rate;
	u32 idle;
	int ret;

	w = devm_kzalloc(dev, sizeof(*w), GFP_KERNEL);
	if (!w)
		return -ENOMEM;

	w->dev = dev;

	/*
	 * The "init" pin state, applied before probe, has already made TXD a
	 * GPIO. Set its latch high first, so that TXD holds the bus released
	 * through probe deferrals and failures too.
	 */
	txd = devm_gpiod_get(dev, "txd", GPIOD_OUT_HIGH);
	if (IS_ERR(txd))
		return dev_err_probe(dev, PTR_ERR(txd), "no TXD GPIO\n");

	w->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(w->pinctrl))
		return dev_err_probe(dev, PTR_ERR(w->pinctrl),
				     "no pin control\n");

	w->pins_default = pinctrl_lookup_state(w->pinctrl,
					       PINCTRL_STATE_DEFAULT);
	if (IS_ERR(w->pins_default))
		return dev_err_probe(dev, PTR_ERR(w->pins_default),
				     "no default pin state\n");

	w->pins_gpio = pinctrl_lookup_state(w->pinctrl, PINCTRL_STATE_INIT);
	if (IS_ERR(w->pins_gpio))
		return dev_err_probe(dev, PTR_ERR(w->pins_gpio),
				     "no init pin state\n");

	np = of_parse_phandle(dev->of_node, "marvell,ssp", 0);
	if (!np)
		return dev_err_probe(dev, -EINVAL, "no marvell,ssp phandle\n");

	w->ssp = pxa_ssp_request_of(np, dev_name(dev));
	of_node_put(np);
	if (!w->ssp)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "SSP port not available\n");

	ret = devm_add_action_or_reset(dev, ssp_w1_ssp_free, w->ssp);
	if (ret)
		return ret;

	if (!device_link_add(dev, w->ssp->dev, DL_FLAG_AUTOREMOVE_CONSUMER))
		return dev_err_probe(dev, -EINVAL,
				     "cannot link to the SSP port\n");

	ret = clk_prepare_enable(w->ssp->clk);
	if (ret)
		return dev_err_probe(dev, ret, "SSP clock enable failed\n");

	ret = devm_add_action_or_reset(dev, ssp_w1_clk_disable, w->ssp->clk);
	if (ret)
		return ret;

	rate = clk_get_rate(w->ssp->clk);
	w->sscr0_reset = ssp_w1_sscr0(w, rate, SSP_W1_RESET_BIT_NS);
	w->sscr0_slot = ssp_w1_sscr0(w, rate, SSP_W1_SLOT_BIT_NS);
	if (!w->sscr0_reset || !w->sscr0_slot)
		return -EINVAL;

	ret = devm_add_action_or_reset(dev, ssp_w1_ssp_disable, w);
	if (ret)
		return ret;

	ret = ssp_w1_set_clock(w, w->sscr0_slot, &idle);
	if (ret)
		return dev_err_probe(dev, ret, "SSP start failed\n");

	if (idle != SSP_W1_FRAME_IDLE)
		dev_warn(dev, "DQ not idle high (%#x)\n", idle);

	w->master.data = w;
	w->master.touch_bit = ssp_w1_touch_bit;
	w->master.write_byte = ssp_w1_write_byte;
	w->master.reset_bus = ssp_w1_reset_bus;
	w->master.dev_id = "pxa27x-ssp-w1";

	ret = w1_add_master_device(&w->master);
	if (ret)
		return dev_err_probe(dev, ret, "w1 master registration failed\n");

	return devm_add_action_or_reset(dev, ssp_w1_remove_master, &w->master);
}

static const struct of_device_id ssp_w1_of_match[] = {
	{ .compatible = "marvell,pxa27x-ssp-w1" },
	{ }
};
MODULE_DEVICE_TABLE(of, ssp_w1_of_match);

static struct platform_driver ssp_w1_driver = {
	.driver = {
		.name = "pxa27x-ssp-w1",
		.of_match_table = ssp_w1_of_match,
	},
	.probe = ssp_w1_probe,
};
module_platform_driver(ssp_w1_driver);

MODULE_DESCRIPTION("PXA27x SSP 1-Wire bus master");
MODULE_AUTHOR("Koen Kooi <koen@dominion.thruhere.net>");
MODULE_LICENSE("GPL");
