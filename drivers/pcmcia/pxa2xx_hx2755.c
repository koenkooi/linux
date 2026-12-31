// SPDX-License-Identifier: GPL-2.0-only
/*
 * HP iPAQ hx2755 CompactFlash sockets.
 *
 * Both PXA27x PC Card sockets are wired: socket 0 is the CompactFlash slot,
 * socket 1 is internal with no card detect. Each socket has its own ready
 * line, reset and switched supply. The power-up sequences and every delay
 * in them are the ones of the WinCE PC Card driver of this board.
 */

#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/container_of.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/regulator/consumer.h>
#include <linux/types.h>

#include "soc_common.h"
#include "pxa2xx_base.h"

#define HX2755_NR_SOCKETS	2

/* WinCE gives a card this long to report ready. */
#define HX2755_READY_TIMEOUT_MS	2000
#define HX2755_READY_POLL_MS	10

/*
 * WinCE programs these once at init and never recomputes them; they are
 * kept as a lower bound because the timing derived from a card's access
 * speed can be shorter (the default attribute speed gives a shorter
 * MCATT0 command phase). Eboot sets the memory clock to 104 MHz before
 * WinCE starts and nothing on that path changes it.
 */
#define HX2755_WINCE_MEMCLK_HZ	104000000

static const struct pxa2xx_mcxx_timing hx2755_wince_timing[HX2755_NR_SOCKETS] = {
	{ .mcmem = 0x1c391, .mcatt = 0x1c701, .mcio = 0x1c391 },
	{ .mcmem = 0x00384, .mcatt = 0x1c391, .mcio = 0x1c391 },
};

struct hx2755_pcmcia;

struct hx2755_socket {
	struct soc_pcmcia_socket skt;
	struct hx2755_pcmcia *priv;
	struct regulator *vcc;
	struct gpio_desc *detect;
	struct gpio_desc *ready;
	struct gpio_desc *reset;
	bool non_removable;
	bool wakeup;
	bool wake_armed;
	bool powered;
	bool in_reset;
};

struct hx2755_pcmcia {
	struct device *dev;
	struct pcmcia_low_level ops;
	struct pinctrl *pinctrl;
	struct pinctrl_state *pins_default;
	struct pinctrl_state *pins_gpio;
	struct gpio_desc *psktsel;
	/* Serialises power transitions: each socket's sequence reads the other. */
	struct mutex lock;
	struct hx2755_socket *sock[HX2755_NR_SOCKETS];
};

static struct hx2755_socket *to_hx2755_socket(struct soc_pcmcia_socket *skt)
{
	return container_of(skt, struct hx2755_socket, skt);
}

static void hx2755_pcmcia_socket_state(struct soc_pcmcia_socket *skt,
				       struct pcmcia_state *state)
{
	struct hx2755_socket *s = to_hx2755_socket(skt);

	if (s->non_removable)
		state->detect = 1;

	soc_common_cf_socket_state(skt, state);
}

static bool hx2755_card_present(struct hx2755_socket *s)
{
	if (!s)
		return false;
	if (s->non_removable)
		return true;

	return gpiod_get_value_cansleep(s->detect) > 0;
}

static void hx2755_wait_ready(struct hx2755_socket *s)
{
	unsigned int waited;

	for (waited = 0; waited < HX2755_READY_TIMEOUT_MS;
	     waited += HX2755_READY_POLL_MS) {
		if (gpiod_get_value_cansleep(s->ready) > 0)
			return;
		msleep(HX2755_READY_POLL_MS);
	}

	dev_dbg(s->priv->dev, "socket %u: card not ready\n", s->skt.nr);
}

/*
 * SS_RESET runs the card reset of WinCE, the only one known to work with
 * these sockets, instead of following the flag directly.
 */
static void hx2755_reset_assert(struct hx2755_socket *s)
{
	gpiod_set_value_cansleep(s->reset, 0);
	msleep(20);
	gpiod_set_value_cansleep(s->reset, 1);
	msleep(20);
	s->in_reset = true;
}

/* WinCE gives socket 1 10 ms longer than socket 0 before polling ready. */
static void hx2755_reset_release(struct hx2755_socket *s)
{
	gpiod_set_value_cansleep(s->reset, 0);
	s->in_reset = false;
	msleep(s->skt.nr == 0 ? 20 : 30);
	hx2755_wait_ready(s);
	msleep(300);
}

/*
 * With socket 1 powered, socket 0 is powered with PSKTSEL held low as a
 * GPIO for the first 50 ms; WinCE then also stretches every later step.
 */
static int hx2755_power_on_socket0(struct hx2755_socket *s)
{
	struct hx2755_pcmcia *priv = s->priv;
	struct hx2755_socket *other = priv->sock[1];
	unsigned int settle;
	int ret;

	msleep(310);

	if (other && other->powered) {
		/* System sleep can leave the latched level high: drive it again. */
		gpiod_set_value_cansleep(priv->psktsel, 0);
		ret = pinctrl_select_state(priv->pinctrl, priv->pins_gpio);
		if (ret)
			return ret;

		gpiod_set_value_cansleep(s->reset, 1);
		ret = regulator_enable(s->vcc);
		if (ret) {
			gpiod_set_value_cansleep(s->reset, 0);
			pinctrl_select_state(priv->pinctrl,
					     priv->pins_default);
			return ret;
		}
		/*
		 * WinCE busy-waits through this window only, so that nothing
		 * reaches socket 1 while PSKTSEL is taken from the controller.
		 */
		mdelay(50);

		ret = pinctrl_select_state(priv->pinctrl, priv->pins_default);
		if (ret)
			dev_warn(priv->dev,
				 "PSKTSEL not returned to the controller: %d\n",
				 ret);
		msleep(350);
		gpiod_set_value_cansleep(s->reset, 0);
		msleep(100);
		settle = 300;
	} else {
		gpiod_set_value_cansleep(s->reset, 1);
		ret = regulator_enable(s->vcc);
		if (ret) {
			gpiod_set_value_cansleep(s->reset, 0);
			return ret;
		}
		msleep(100);
		gpiod_set_value_cansleep(s->reset, 0);
		msleep(20);
		settle = 200;
	}

	s->powered = true;
	hx2755_wait_ready(s);
	msleep(settle);

	return 0;
}

/* A card in socket 0 makes WinCE wait longer for socket 1. */
static int hx2755_power_on_socket1(struct hx2755_socket *s)
{
	struct hx2755_socket *other = s->priv->sock[0];
	unsigned int settle;
	int ret;

	msleep(100);

	gpiod_set_value_cansleep(s->reset, 1);
	ret = regulator_enable(s->vcc);
	if (ret) {
		gpiod_set_value_cansleep(s->reset, 0);
		return ret;
	}
	msleep(100);
	gpiod_set_value_cansleep(s->reset, 0);

	if (hx2755_card_present(other)) {
		msleep(450);
		settle = 300;
	} else {
		msleep(30);
		settle = 200;
	}

	s->powered = true;
	hx2755_wait_ready(s);
	msleep(settle);

	return 0;
}

static int hx2755_pcmcia_configure_socket(struct soc_pcmcia_socket *skt,
					  const socket_state_t *state)
{
	struct hx2755_socket *s = to_hx2755_socket(skt);
	struct hx2755_pcmcia *priv = s->priv;
	bool on, reset;
	int ret;

	/*
	 * The board switches a single rail per socket and never samples
	 * VS1/VS2: every Vcc request a card can make powers the same supply.
	 */
	switch (state->Vcc) {
	case 0:
		on = false;
		break;
	case 33:
	case 50:
		on = true;
		break;
	default:
		dev_err(priv->dev, "socket %u: unsupported Vcc %u.%uV\n",
			skt->nr, state->Vcc / 10, state->Vcc % 10);
		return -EINVAL;
	}

	guard(mutex)(&priv->lock);

	/*
	 * The boot loader rewrites MECR with CIT clear on every wake, and
	 * the PC Card core powers the sockets in its noirq resume, before
	 * this driver's resume restores MECR; set it here, as WinCE does on
	 * every socket change.
	 */
	pxa2xx_configure_sockets(priv->dev, &priv->ops);

	if (on != s->powered) {
		if (on) {
			ret = skt->nr == 0 ? hx2755_power_on_socket0(s) :
					     hx2755_power_on_socket1(s);
			if (ret)
				return ret;
		} else {
			gpiod_set_value_cansleep(s->reset, 0);
			s->in_reset = false;
			ret = regulator_disable(s->vcc);
			if (ret)
				return ret;
			s->powered = false;
		}
	}

	if (!s->powered)
		return 0;

	reset = state->flags & SS_RESET;
	if (reset && !s->in_reset)
		hx2755_reset_assert(s);
	else if (!reset && s->in_reset)
		hx2755_reset_release(s);

	return 0;
}

/*
 * soc_common clears the card detect trigger on suspend, and the PXA27x
 * wake logic takes its edges from the trigger, so restore it first.
 */
static void hx2755_pcmcia_socket_suspend(struct soc_pcmcia_socket *skt)
{
	struct hx2755_socket *s = to_hx2755_socket(skt);
	unsigned int irq = skt->stat[SOC_STAT_CD].irq;
	int ret;

	if (!irq || !s->wakeup || !device_may_wakeup(s->priv->dev))
		return;

	irq_set_irq_type(irq, IRQ_TYPE_EDGE_BOTH);
	ret = enable_irq_wake(irq);
	if (ret)
		dev_warn(s->priv->dev,
			 "socket %u: card detect not armed for wakeup: %d\n",
			 skt->nr, ret);
	else
		s->wake_armed = true;
}

static void hx2755_pcmcia_socket_init(struct soc_pcmcia_socket *skt)
{
	struct hx2755_socket *s = to_hx2755_socket(skt);

	if (s->wake_armed) {
		disable_irq_wake(skt->stat[SOC_STAT_CD].irq);
		s->wake_armed = false;
	}
}

static int hx2755_pcmcia_set_timing(struct soc_pcmcia_socket *skt)
{
	struct pxa2xx_mcxx_timing floor = hx2755_wince_timing[skt->nr];

	/*
	 * A card driver that negotiated its I/O speed, as pata_pcmcia does
	 * for a CF card's PIO mode, gets that speed. The floor would hold it
	 * to less than half the transfer rate.
	 */
	if (soc_pcmcia_io_negotiated(skt))
		floor.mcio = 0;

	return pxa2xx_pcmcia_set_timing_min(skt, &floor,
					    HX2755_WINCE_MEMCLK_HZ);
}

static const struct pcmcia_low_level hx2755_pcmcia_ops = {
	.owner			= THIS_MODULE,
	.socket_state		= hx2755_pcmcia_socket_state,
	.configure_socket	= hx2755_pcmcia_configure_socket,
	.socket_init		= hx2755_pcmcia_socket_init,
	.socket_suspend		= hx2755_pcmcia_socket_suspend,
};

static int hx2755_pcmcia_get_socket(struct hx2755_pcmcia *priv,
				    struct device_node *np, struct clk *clk)
{
	struct device *dev = priv->dev;
	struct fwnode_handle *fw = of_fwnode_handle(np);
	struct hx2755_socket *s;
	u32 nr;
	int ret;

	ret = of_property_read_u32(np, "reg", &nr);
	if (ret)
		return dev_err_probe(dev, ret, "%pOF: no reg\n", np);
	if (nr >= HX2755_NR_SOCKETS)
		return dev_err_probe(dev, -EINVAL, "%pOF: bad socket %u\n",
				     np, nr);
	if (priv->sock[nr])
		return dev_err_probe(dev, -EINVAL, "%pOF: socket %u twice\n",
				     np, nr);

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;

	s->priv = priv;
	s->non_removable = of_property_read_bool(np, "non-removable");
	s->wakeup = of_property_read_bool(np, "wakeup-source");

	s->vcc = devm_of_regulator_get(dev, np, "vcc");
	if (IS_ERR(s->vcc))
		return dev_err_probe(dev, PTR_ERR(s->vcc),
				     "socket %u: no supply\n", nr);

	if (!s->non_removable) {
		s->detect = devm_fwnode_gpiod_get(dev, fw, "detect", GPIOD_IN,
						  "cf-detect");
		if (IS_ERR(s->detect))
			return dev_err_probe(dev, PTR_ERR(s->detect),
					     "socket %u: no card detect\n", nr);
		s->skt.stat[SOC_STAT_CD].desc = s->detect;
		s->skt.stat[SOC_STAT_CD].name = "detect";
	}

	s->ready = devm_fwnode_gpiod_get(dev, fw, "ready", GPIOD_IN,
					 "cf-ready");
	if (IS_ERR(s->ready))
		return dev_err_probe(dev, PTR_ERR(s->ready),
				     "socket %u: no ready line\n", nr);
	s->skt.stat[SOC_STAT_RDY].desc = s->ready;
	s->skt.stat[SOC_STAT_RDY].name = "ready";

	/*
	 * Not handed to soc_common as gpio_reset: it would follow SS_RESET
	 * at once, without the sequence configure_socket runs.
	 */
	s->reset = devm_fwnode_gpiod_get(dev, fw, "reset", GPIOD_OUT_LOW,
					 "cf-reset");
	if (IS_ERR(s->reset))
		return dev_err_probe(dev, PTR_ERR(s->reset),
				     "socket %u: no reset line\n", nr);

	s->skt.nr = nr;
	s->skt.clk = clk;
	priv->sock[nr] = s;

	return 0;
}

static void hx2755_pcmcia_remove_sockets(struct hx2755_pcmcia *priv,
					 unsigned int count)
{
	unsigned int i;

	for (i = 0; i < count; i++)
		if (priv->sock[i])
			soc_pcmcia_remove_one(&priv->sock[i]->skt);
}

static int hx2755_pcmcia_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct hx2755_pcmcia *priv;
	struct clk *clk;
	unsigned int i;
	bool wakeup = false;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	platform_set_drvdata(pdev, priv);
	priv->ops = hx2755_pcmcia_ops;
	priv->ops.first = 0;
	priv->ops.nr = HX2755_NR_SOCKETS;
	ret = devm_mutex_init(dev, &priv->lock);
	if (ret)
		return ret;

	clk = devm_clk_get(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "no clock\n");

	priv->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(priv->pinctrl))
		return dev_err_probe(dev, PTR_ERR(priv->pinctrl),
				     "no pin control\n");

	priv->pins_default = pinctrl_lookup_state(priv->pinctrl,
						  PINCTRL_STATE_DEFAULT);
	if (IS_ERR(priv->pins_default))
		return dev_err_probe(dev, PTR_ERR(priv->pins_default),
				     "no default pin state\n");

	priv->pins_gpio = pinctrl_lookup_state(priv->pinctrl, "gpio");
	if (IS_ERR(priv->pins_gpio))
		return dev_err_probe(dev, PTR_ERR(priv->pins_gpio),
				     "no gpio pin state\n");

	/*
	 * Only the output level is set here; the pin stays with the PC Card
	 * controller until the gpio pin state is selected.
	 */
	priv->psktsel = devm_gpiod_get(dev, "psktsel", GPIOD_OUT_LOW);
	if (IS_ERR(priv->psktsel))
		return dev_err_probe(dev, PTR_ERR(priv->psktsel),
				     "no PSKTSEL GPIO\n");

	for_each_available_child_of_node_scoped(dev->of_node, np) {
		if (!of_node_name_eq(np, "socket"))
			continue;
		ret = hx2755_pcmcia_get_socket(priv, np, clk);
		if (ret)
			return ret;
	}

	pxa2xx_drv_pcmcia_ops(&priv->ops);
	priv->ops.set_timing = hx2755_pcmcia_set_timing;
	pxa2xx_configure_sockets(dev, &priv->ops);

	for (i = 0; i < HX2755_NR_SOCKETS; i++) {
		struct hx2755_socket *s = priv->sock[i];

		if (!s)
			continue;

		soc_pcmcia_init_one(&s->skt, &priv->ops, dev);
		ret = pxa2xx_drv_pcmcia_add_one(&s->skt);
		if (ret) {
			hx2755_pcmcia_remove_sockets(priv, i);
			return dev_err_probe(dev, ret,
					     "socket %u not added\n", i);
		}
		wakeup |= s->wakeup;
	}

	device_init_wakeup(dev, wakeup);

	return 0;
}

static void hx2755_pcmcia_remove(struct platform_device *pdev)
{
	struct hx2755_pcmcia *priv = platform_get_drvdata(pdev);

	device_init_wakeup(&pdev->dev, false);
	hx2755_pcmcia_remove_sockets(priv, HX2755_NR_SOCKETS);
}

static int hx2755_pcmcia_resume(struct device *dev)
{
	struct hx2755_pcmcia *priv = dev_get_drvdata(dev);

	pxa2xx_configure_sockets(dev, &priv->ops);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(hx2755_pcmcia_pm_ops, NULL,
				hx2755_pcmcia_resume);

static const struct of_device_id hx2755_pcmcia_of_match[] = {
	{ .compatible = "hp,ipaq-hx2755-pcmcia" },
	{ }
};
MODULE_DEVICE_TABLE(of, hx2755_pcmcia_of_match);

static struct platform_driver hx2755_pcmcia_driver = {
	.probe		= hx2755_pcmcia_probe,
	.remove		= hx2755_pcmcia_remove,
	.driver		= {
		.name		= "hx2755-pcmcia",
		.of_match_table	= hx2755_pcmcia_of_match,
		.pm		= pm_sleep_ptr(&hx2755_pcmcia_pm_ops),
	},
};
module_platform_driver(hx2755_pcmcia_driver);

MODULE_AUTHOR("Koen Kooi <koen@dominion.thruhere.net>");
MODULE_DESCRIPTION("HP iPAQ hx2755 CompactFlash socket driver");
MODULE_LICENSE("GPL");
