// SPDX-License-Identifier: GPL-2.0-only
/*
 * SPI master of the Sharp LoCoMo companion chip
 *
 * Based on the locomo_spi driver by Thomas Kunze.
 *
 * The controller moves one byte at a time through a transmit and a
 * receive register and has a single chip select. Its bit clock is one of
 * three audio crystal rates divided by 1, 2, 4, 8 or 64.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/mfd/locomo.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/regmap.h>
#include <linux/spi/spi.h>

#define LOCOMO_SPIMD_MSB1ST	BIT(14)
#define LOCOMO_SPIMD_DOSTAT	BIT(13)
#define LOCOMO_SPIMD_TCPOL	BIT(11)
#define LOCOMO_SPIMD_RCPOL	BIT(10)
#define LOCOMO_SPIMD_XON	BIT(7)
#define LOCOMO_SPIMD_XEN	BIT(6)
#define LOCOMO_SPIMD_XSEL	GENMASK(4, 3)
#define LOCOMO_SPIMD_CLKSEL	GENMASK(2, 0)

#define LOCOMO_SPICT_CEN	BIT(7)
#define LOCOMO_SPICT_CS		BIT(6)
#define LOCOMO_SPICT_ALIGNEN	BIT(2)
#define LOCOMO_SPICT_RXUEN	BIT(0)

#define LOCOMO_SPIST_RFW	BIT(1)
#define LOCOMO_SPIST_RFR	BIT(0)

/* Settling time after the bit clock source or divider changes. */
#define LOCOMO_SPI_CLK_SETTLE_US	300

#define LOCOMO_SPI_POLL_TIMEOUT_US	1000

static const unsigned long locomo_spi_xtal[] = {
	18432000, 22579200, 24576000,
};

static const unsigned int locomo_spi_div[] = { 1, 2, 4, 8, 64 };

struct locomo_spi {
	struct regmap *regmap;
	unsigned int xsel;
	unsigned int clksel;
};

/*
 * Picks the fastest bit clock that does not exceed @hz, falling back to
 * the slowest one, which is what the original driver's table does.
 */
static void locomo_spi_pick_clock(u32 hz, unsigned int *xsel,
				  unsigned int *clksel)
{
	unsigned long best = 0;
	unsigned int x, d;

	*xsel = 0;
	*clksel = ARRAY_SIZE(locomo_spi_div) - 1;

	for (x = 0; x < ARRAY_SIZE(locomo_spi_xtal); x++) {
		for (d = 0; d < ARRAY_SIZE(locomo_spi_div); d++) {
			unsigned long rate = locomo_spi_xtal[x] / locomo_spi_div[d];

			if (rate <= hz && rate > best) {
				best = rate;
				*xsel = x;
				*clksel = d;
			}
		}
	}
}

static int locomo_spi_set_speed(struct locomo_spi *ls, u32 hz)
{
	unsigned int xsel, clksel, md;
	int ret;

	locomo_spi_pick_clock(hz, &xsel, &clksel);
	if (xsel == ls->xsel && clksel == ls->clksel)
		return 0;

	ret = regmap_read(ls->regmap, LOCOMO_SPIMD, &md);
	if (ret)
		return ret;

	/* The clock fields only take a new value with XEN dropped first. */
	md &= ~(LOCOMO_SPIMD_XSEL | LOCOMO_SPIMD_CLKSEL | LOCOMO_SPIMD_XEN);
	ret = regmap_write(ls->regmap, LOCOMO_SPIMD, md);
	if (ret)
		return ret;

	md |= FIELD_PREP(LOCOMO_SPIMD_XSEL, xsel) |
	      FIELD_PREP(LOCOMO_SPIMD_CLKSEL, clksel) | LOCOMO_SPIMD_XEN;
	ret = regmap_write(ls->regmap, LOCOMO_SPIMD, md);
	if (ret)
		return ret;

	fsleep(LOCOMO_SPI_CLK_SETTLE_US);

	ls->xsel = xsel;
	ls->clksel = clksel;

	return 0;
}

static void locomo_spi_set_cs(struct spi_device *spi, bool level)
{
	struct locomo_spi *ls = spi_controller_get_devdata(spi->controller);

	regmap_assign_bits(ls->regmap, LOCOMO_SPICT, LOCOMO_SPICT_CS, level);
}

static int locomo_spi_txrx_byte(struct locomo_spi *ls, u8 tx, u8 *rx)
{
	unsigned int st, val;
	int ret;

	ret = regmap_read_poll_timeout(ls->regmap, LOCOMO_SPIST, st,
				       st & LOCOMO_SPIST_RFW, 0,
				       LOCOMO_SPI_POLL_TIMEOUT_US);
	if (ret)
		return ret;

	ret = regmap_write(ls->regmap, LOCOMO_SPITD, tx);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(ls->regmap, LOCOMO_SPIST, st,
				       st & LOCOMO_SPIST_RFR, 0,
				       LOCOMO_SPI_POLL_TIMEOUT_US);
	if (ret)
		return ret;

	ret = regmap_read(ls->regmap, LOCOMO_SPIRD, &val);
	if (ret)
		return ret;

	if (rx)
		*rx = val;

	return 0;
}

static int locomo_spi_transfer_one(struct spi_controller *ctlr,
				   struct spi_device *spi,
				   struct spi_transfer *t)
{
	struct locomo_spi *ls = spi_controller_get_devdata(ctlr);
	const u8 *tx = t->tx_buf;
	u8 *rx = t->rx_buf;
	unsigned int i;
	int ret;

	ret = locomo_spi_set_speed(ls, t->speed_hz);
	if (ret)
		return ret;

	for (i = 0; i < t->len; i++) {
		ret = locomo_spi_txrx_byte(ls, tx ? tx[i] : 0xff,
					   rx ? &rx[i] : NULL);
		if (ret) {
			dev_err(&spi->dev, "transfer timed out at byte %u\n", i);
			return ret;
		}
	}

	return 0;
}

/* The bring-up sequence of the original driver. */
static int locomo_spi_hw_init(struct locomo_spi *ls)
{
	struct regmap *map = ls->regmap;
	unsigned int md;
	int ret;

	ls->xsel = 0;
	ls->clksel = ARRAY_SIZE(locomo_spi_div) - 1;
	md = LOCOMO_SPIMD_MSB1ST | LOCOMO_SPIMD_DOSTAT | LOCOMO_SPIMD_RCPOL |
	     LOCOMO_SPIMD_TCPOL | FIELD_PREP(LOCOMO_SPIMD_XSEL, ls->xsel) |
	     FIELD_PREP(LOCOMO_SPIMD_CLKSEL, ls->clksel);

	ret = regmap_write(map, LOCOMO_SPIMD, md);
	if (!ret)
		ret = regmap_set_bits(map, LOCOMO_SPIMD, LOCOMO_SPIMD_XON);
	if (!ret)
		ret = regmap_set_bits(map, LOCOMO_SPIMD, LOCOMO_SPIMD_XEN);
	if (!ret)
		ret = regmap_write(map, LOCOMO_SPICT, LOCOMO_SPICT_CS);
	if (!ret)
		ret = regmap_set_bits(map, LOCOMO_SPICT, LOCOMO_SPICT_CEN |
				      LOCOMO_SPICT_RXUEN | LOCOMO_SPICT_ALIGNEN);
	if (ret)
		return ret;

	fsleep(200);

	return 0;
}

static void locomo_spi_hw_exit(void *data)
{
	struct locomo_spi *ls = data;

	regmap_clear_bits(ls->regmap, LOCOMO_SPICT, LOCOMO_SPICT_CEN);
	regmap_clear_bits(ls->regmap, LOCOMO_SPIMD, LOCOMO_SPIMD_XEN);
	regmap_clear_bits(ls->regmap, LOCOMO_SPIMD, LOCOMO_SPIMD_XON);
}

static int locomo_spi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct spi_controller *ctlr;
	struct locomo_spi *ls;
	int ret;

	ctlr = devm_spi_alloc_host(dev, sizeof(*ls));
	if (!ctlr)
		return -ENOMEM;

	ls = spi_controller_get_devdata(ctlr);
	ls->regmap = dev_get_regmap(dev->parent, NULL);
	if (!ls->regmap)
		return dev_err_probe(dev, -ENODEV, "no parent register map\n");

	ret = locomo_spi_hw_init(ls);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, locomo_spi_hw_exit, ls);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, ctlr);

	/*
	 * The original driver programmed one fixed clock and data polarity
	 * and accepted any mode without changing it, so only mode 0, the
	 * one MMC over SPI asks for, is offered.
	 */
	ctlr->mode_bits = SPI_CS_HIGH;
	ctlr->bits_per_word_mask = SPI_BPW_MASK(8);
	ctlr->num_chipselect = 1;
	ctlr->bus_num = -1;
	ctlr->min_speed_hz = locomo_spi_xtal[0] / 64;
	ctlr->max_speed_hz = locomo_spi_xtal[ARRAY_SIZE(locomo_spi_xtal) - 1];
	ctlr->set_cs = locomo_spi_set_cs;
	ctlr->transfer_one = locomo_spi_transfer_one;
	ctlr->dev.of_node = dev->of_node;

	ret = devm_spi_register_controller(dev, ctlr);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register controller\n");

	return 0;
}

static int locomo_spi_suspend(struct device *dev)
{
	return spi_controller_suspend(dev_get_drvdata(dev));
}

static int locomo_spi_resume(struct device *dev)
{
	return spi_controller_resume(dev_get_drvdata(dev));
}

static DEFINE_SIMPLE_DEV_PM_OPS(locomo_spi_pm_ops, locomo_spi_suspend,
				locomo_spi_resume);

static const struct of_device_id locomo_spi_of_match[] = {
	{ .compatible = "sharp,locomo-spi" },
	{ }
};
MODULE_DEVICE_TABLE(of, locomo_spi_of_match);

static struct platform_driver locomo_spi_driver = {
	.probe = locomo_spi_probe,
	.driver = {
		.name = "locomo-spi",
		.of_match_table = locomo_spi_of_match,
		.pm = pm_sleep_ptr(&locomo_spi_pm_ops),
	},
};
module_platform_driver(locomo_spi_driver);

MODULE_AUTHOR("Thomas Kunze");
MODULE_DESCRIPTION("Sharp LoCoMo SPI master driver");
MODULE_LICENSE("GPL");
