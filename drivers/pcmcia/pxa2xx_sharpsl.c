// SPDX-License-Identifier: GPL-2.0-only
/*
 * Sharp SL-C7xx Series PCMCIA routines
 *
 * Copyright (c) 2004-2005 Richard Purdie
 *
 * Based on Sharp's 2.4 kernel patches and pxa2xx_mainstone.c
 */

#include <linux/module.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/errno.h>
#include <linux/interrupt.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>

#include <asm/mach-types.h>
#include <asm/irq.h>
#include <asm/hardware/scoop.h>

#include <pcmcia/soc_common.h>

#define	NO_KEEP_VS 0x0001
#define SHARPSL_MAX_SOCKETS 2
#define SCOOP_DEV sharpsl_cfg->devs

static struct scoop_pcmcia_config *sharpsl_cfg;

static void sharpsl_pcmcia_init_reset(struct soc_pcmcia_socket *skt)
{
	struct scoop_pcmcia_dev *scoopdev = &SCOOP_DEV[skt->nr];

	reset_scoop(scoopdev->dev);

	/* Shared power controls need to be handled carefully */
	if (sharpsl_cfg->power_ctrl)
		sharpsl_cfg->power_ctrl(scoopdev->dev, 0x0000, skt->nr);
	else
		write_scoop_reg(scoopdev->dev, SCOOP_CPR, 0x0000);

	scoopdev->keep_vs = NO_KEEP_VS;
	scoopdev->keep_rd = 0;
}

static int sharpsl_pcmcia_hw_init(struct soc_pcmcia_socket *skt)
{
	if (SCOOP_DEV[skt->nr].cd_irq >= 0) {
		skt->stat[SOC_STAT_CD].irq = SCOOP_DEV[skt->nr].cd_irq;
		skt->stat[SOC_STAT_CD].name = SCOOP_DEV[skt->nr].cd_irq_str;
	}

	skt->socket.pci_irq = SCOOP_DEV[skt->nr].irq;

	return 0;
}

static void sharpsl_pcmcia_socket_state(struct soc_pcmcia_socket *skt,
				    struct pcmcia_state *state)
{
	unsigned short cpr, csr;
	struct device *scoop = SCOOP_DEV[skt->nr].dev;

	cpr = read_scoop_reg(SCOOP_DEV[skt->nr].dev, SCOOP_CPR);

	write_scoop_reg(scoop, SCOOP_IRM, 0x00FF);
	write_scoop_reg(scoop, SCOOP_ISR, 0x0000);
	write_scoop_reg(scoop, SCOOP_IRM, 0x0000);
	csr = read_scoop_reg(scoop, SCOOP_CSR);
	if (csr & 0x0004) {
		/* card eject */
		write_scoop_reg(scoop, SCOOP_CDR, 0x0000);
		SCOOP_DEV[skt->nr].keep_vs = NO_KEEP_VS;
	}
	else if (!(SCOOP_DEV[skt->nr].keep_vs & NO_KEEP_VS)) {
		/* keep vs1,vs2 */
		write_scoop_reg(scoop, SCOOP_CDR, 0x0000);
		csr |= SCOOP_DEV[skt->nr].keep_vs;
	}
	else if (cpr & 0x0003) {
		/* power on */
		write_scoop_reg(scoop, SCOOP_CDR, 0x0000);
		SCOOP_DEV[skt->nr].keep_vs = (csr & 0x00C0);
	}
	else {
		/* card detect */
	        if ((machine_is_spitz() || machine_is_borzoi()) && skt->nr == 1) {
	                write_scoop_reg(scoop, SCOOP_CDR, 0x0000);
	        } else {
		        write_scoop_reg(scoop, SCOOP_CDR, 0x0002);
	        }
	}

	state->detect = (csr & 0x0004) ? 0 : 1;
	state->ready  = (csr & 0x0002) ? 1 : 0;
	state->bvd1   = (csr & 0x0010) ? 1 : 0;
	state->bvd2   = (csr & 0x0020) ? 1 : 0;
	state->wrprot = (csr & 0x0008) ? 1 : 0;
	state->vs_3v  = (csr & 0x0040) ? 0 : 1;
	state->vs_Xv  = (csr & 0x0080) ? 0 : 1;

	if ((cpr & 0x0080) && ((cpr & 0x8040) != 0x8040)) {
		printk(KERN_ERR "sharpsl_pcmcia_socket_state(): CPR=%04X, Low voltage!\n", cpr);
	}
}


static int sharpsl_pcmcia_configure_socket(struct soc_pcmcia_socket *skt,
				       const socket_state_t *state)
{
	unsigned long flags;
	struct device *scoop = SCOOP_DEV[skt->nr].dev;

	unsigned short cpr, ncpr, ccr, nccr, mcr, nmcr, imr, nimr;

	switch (state->Vcc) {
	case	0:  	break;
	case 	33: 	break;
	case	50: 	break;
	default:
		 printk(KERN_ERR "sharpsl_pcmcia_configure_socket(): bad Vcc %u\n", state->Vcc);
		 return -1;
	}

	if ((state->Vpp!=state->Vcc) && (state->Vpp!=0)) {
		printk(KERN_ERR "CF slot cannot support Vpp %u\n", state->Vpp);
		return -1;
	}

	local_irq_save(flags);

	nmcr = (mcr = read_scoop_reg(scoop, SCOOP_MCR)) & ~0x0010;
	ncpr = (cpr = read_scoop_reg(scoop, SCOOP_CPR)) & ~0x0083;
	nccr = (ccr = read_scoop_reg(scoop, SCOOP_CCR)) & ~0x0080;
	nimr = (imr = read_scoop_reg(scoop, SCOOP_IMR)) & ~0x003E;

	if ((machine_is_spitz() || machine_is_borzoi() || machine_is_akita()) && skt->nr == 0) {
	        ncpr |= (state->Vcc == 33) ? 0x0002 :
		        (state->Vcc == 50) ? 0x0002 : 0;
	} else {
	        ncpr |= (state->Vcc == 33) ? 0x0001 :
		        (state->Vcc == 50) ? 0x0002 : 0;
	}
	nmcr |= (state->flags&SS_IOCARD) ? 0x0010 : 0;
	ncpr |= (state->flags&SS_OUTPUT_ENA) ? 0x0080 : 0;
	nccr |= (state->flags&SS_RESET)? 0x0080: 0;
	nimr |=	((skt->status&SS_DETECT) ? 0x0004 : 0)|
			((skt->status&SS_READY)  ? 0x0002 : 0)|
			((skt->status&SS_BATDEAD)? 0x0010 : 0)|
			((skt->status&SS_BATWARN)? 0x0020 : 0)|
			((skt->status&SS_STSCHG) ? 0x0010 : 0)|
			((skt->status&SS_WRPROT) ? 0x0008 : 0);

	if (!(ncpr & 0x0003)) {
		SCOOP_DEV[skt->nr].keep_rd = 0;
	} else if (!SCOOP_DEV[skt->nr].keep_rd) {
		if (nccr & 0x0080)
			SCOOP_DEV[skt->nr].keep_rd = 1;
		else
			nccr |= 0x0080;
	}

	if (mcr != nmcr)
		write_scoop_reg(scoop, SCOOP_MCR, nmcr);
	if (cpr != ncpr) {
		if (sharpsl_cfg->power_ctrl)
			sharpsl_cfg->power_ctrl(scoop, ncpr, skt->nr);
		else
		        write_scoop_reg(scoop, SCOOP_CPR, ncpr);
	}
	if (ccr != nccr)
		write_scoop_reg(scoop, SCOOP_CCR, nccr);
	if (imr != nimr)
		write_scoop_reg(scoop, SCOOP_IMR, nimr);

	local_irq_restore(flags);

	return 0;
}

static void sharpsl_pcmcia_socket_init(struct soc_pcmcia_socket *skt)
{
	sharpsl_pcmcia_init_reset(skt);

	/* Enable interrupt */
	write_scoop_reg(SCOOP_DEV[skt->nr].dev, SCOOP_IMR, 0x00C0);
	write_scoop_reg(SCOOP_DEV[skt->nr].dev, SCOOP_MCR, 0x0101);
	SCOOP_DEV[skt->nr].keep_vs = NO_KEEP_VS;
}

static void sharpsl_pcmcia_socket_suspend(struct soc_pcmcia_socket *skt)
{
	sharpsl_pcmcia_init_reset(skt);
}

static struct pcmcia_low_level sharpsl_pcmcia_ops = {
	.owner                  = THIS_MODULE,
	.hw_init                = sharpsl_pcmcia_hw_init,
	.socket_state           = sharpsl_pcmcia_socket_state,
	.configure_socket       = sharpsl_pcmcia_configure_socket,
	.socket_init            = sharpsl_pcmcia_socket_init,
	.socket_suspend         = sharpsl_pcmcia_socket_suspend,
	.first                  = 0,
	.nr                     = 0,
};

static void sharpsl_pcmcia_put_device(void *data)
{
	put_device(data);
}

static void sharpsl_pcmcia_clear_cfg(void *data)
{
	sharpsl_cfg = NULL;
}

static int sharpsl_pcmcia_of_socket(struct device *dev,
				    struct device_node *np, unsigned int nr,
				    struct scoop_pcmcia_dev *sdev)
{
	struct platform_device *scoop;
	struct device_node *scoop_np;
	int ret;

	scoop_np = of_parse_phandle(np, "sharp,scoop", 0);
	if (!scoop_np)
		return dev_err_probe(dev, -EINVAL, "%pOF: no sharp,scoop\n", np);

	scoop = of_find_device_by_node(scoop_np);
	of_node_put(scoop_np);
	if (!scoop)
		return -EPROBE_DEFER;

	ret = devm_add_action_or_reset(dev, sharpsl_pcmcia_put_device,
				       &scoop->dev);
	if (ret)
		return ret;

	/* The socket operations use the SCOOP's driver data directly. */
	if (!platform_get_drvdata(scoop))
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "%pOF: SCOOP not ready\n", np);

	/* The SCOOP must resume before the socket is reinitialised. */
	if (!device_link_add(dev, &scoop->dev, DL_FLAG_AUTOREMOVE_CONSUMER))
		return dev_err_probe(dev, -EINVAL,
				     "%pOF: cannot link to the SCOOP\n", np);

	sdev->dev = &scoop->dev;

	sdev->irq = of_irq_get_byname(np, "ready");
	if (sdev->irq <= 0)
		return dev_err_probe(dev, sdev->irq ?: -EINVAL,
				     "%pOF: no ready interrupt\n", np);

	/* Without a card change interrupt the socket is only polled. */
	sdev->cd_irq = -1;
	if (of_property_match_string(np, "interrupt-names", "detect") >= 0) {
		sdev->cd_irq = of_irq_get_byname(np, "detect");
		if (sdev->cd_irq <= 0)
			return dev_err_probe(dev, sdev->cd_irq ?: -EINVAL,
					     "%pOF: bad detect interrupt\n", np);
		sdev->cd_irq_str = devm_kasprintf(dev, GFP_KERNEL,
						  "PCMCIA%u CD", nr);
		if (!sdev->cd_irq_str)
			return -ENOMEM;
	}

	return 0;
}

static int sharpsl_pcmcia_of_parse(struct device *dev)
{
	struct scoop_pcmcia_config *cfg;
	struct scoop_pcmcia_dev *devs;
	unsigned int found = 0;
	int ret;

	if (sharpsl_cfg)
		return -EBUSY;

	cfg = devm_kzalloc(dev, sizeof(*cfg), GFP_KERNEL);
	devs = devm_kcalloc(dev, SHARPSL_MAX_SOCKETS, sizeof(*devs),
			    GFP_KERNEL);
	if (!cfg || !devs)
		return -ENOMEM;

	for_each_available_child_of_node_scoped(dev->of_node, np) {
		u32 nr;

		if (!of_node_name_eq(np, "socket"))
			continue;

		if (of_property_read_u32(np, "reg", &nr) ||
		    nr >= SHARPSL_MAX_SOCKETS || found & BIT(nr))
			return dev_err_probe(dev, -EINVAL,
					     "%pOF: bad socket number\n", np);

		ret = sharpsl_pcmcia_of_socket(dev, np, nr, &devs[nr]);
		if (ret)
			return ret;

		found |= BIT(nr);
	}

	/* The SoC numbers its sockets from 0 without gaps. */
	if (!found || found & (found + 1))
		return dev_err_probe(dev, -EINVAL,
				     "sockets must be numbered from 0 up\n");

	cfg->devs = devs;
	cfg->num_devs = hweight32(found);

	sharpsl_cfg = cfg;

	return devm_add_action_or_reset(dev, sharpsl_pcmcia_clear_cfg, NULL);
}

#ifdef CONFIG_SA1100_COLLIE
#include "sa11xx_base.h"

int pcmcia_collie_init(struct device *dev)
{
	int ret = -ENODEV;

	if (machine_is_collie()) {
		sharpsl_cfg = platform_scoop_config;
		ret = sa11xx_drv_pcmcia_probe(dev, &sharpsl_pcmcia_ops, 0, 1);
	}

	return ret;
}

int pcmcia_sharpsl_of_init(struct device *dev)
{
	int ret;

	ret = sharpsl_pcmcia_of_parse(dev);
	if (ret)
		return ret;

	return sa11xx_drv_pcmcia_probe(dev, &sharpsl_pcmcia_ops, 0,
				       sharpsl_cfg->num_devs);
}

#else

static struct platform_device *sharpsl_pcmcia_device;

static void sharpsl_pcmcia_unregister(void *data)
{
	platform_device_unregister(data);
}

static int sharpsl_pcmcia_probe(struct platform_device *pdev)
{
	struct pcmcia_low_level ops = sharpsl_pcmcia_ops;
	struct device *dev = &pdev->dev;
	struct platform_device *socket;
	int ret;

	ret = sharpsl_pcmcia_of_parse(dev);
	if (ret)
		return ret;

	ops.nr = sharpsl_cfg->num_devs;

	/*
	 * The socket device is named and given its operations like the one
	 * board code registers, and has no node of its own, so it finds
	 * the PC Card clock by its device name and no other driver can
	 * match it.
	 */
	socket = platform_device_alloc("pxa2xx-pcmcia", PLATFORM_DEVID_NONE);
	if (!socket)
		return -ENOMEM;

	socket->dev.parent = dev;
	ret = platform_device_add_data(socket, &ops, sizeof(ops));
	if (!ret)
		ret = platform_device_add(socket);
	if (ret) {
		platform_device_put(socket);
		return ret;
	}

	return devm_add_action_or_reset(dev, sharpsl_pcmcia_unregister, socket);
}

static const struct of_device_id sharpsl_pcmcia_of_match[] = {
	{ .compatible = "sharp,scoop-pcmcia" },
	{ }
};
MODULE_DEVICE_TABLE(of, sharpsl_pcmcia_of_match);

static struct platform_driver sharpsl_pcmcia_driver = {
	.probe = sharpsl_pcmcia_probe,
	.driver = {
		.name = "sharpsl-pcmcia",
		.of_match_table = sharpsl_pcmcia_of_match,
	},
};

static bool sharpsl_pcmcia_driver_registered;

static int __init sharpsl_pcmcia_init(void)
{
	int ret;

	if (!platform_scoop_config) {
		ret = platform_driver_register(&sharpsl_pcmcia_driver);
		sharpsl_pcmcia_driver_registered = !ret;
		return ret;
	}

	sharpsl_cfg = platform_scoop_config;
	sharpsl_pcmcia_ops.nr = sharpsl_cfg->num_devs;
	sharpsl_pcmcia_device = platform_device_alloc("pxa2xx-pcmcia", -1);

	if (!sharpsl_pcmcia_device)
		return -ENOMEM;

	ret = platform_device_add_data(sharpsl_pcmcia_device,
			&sharpsl_pcmcia_ops, sizeof(sharpsl_pcmcia_ops));
	if (ret == 0) {
		sharpsl_pcmcia_device->dev.parent = sharpsl_cfg->devs[0].dev;
		ret = platform_device_add(sharpsl_pcmcia_device);
	}

	if (ret)
		platform_device_put(sharpsl_pcmcia_device);

	return ret;
}

static void __exit sharpsl_pcmcia_exit(void)
{
	if (sharpsl_pcmcia_driver_registered)
		platform_driver_unregister(&sharpsl_pcmcia_driver);
	else
		platform_device_unregister(sharpsl_pcmcia_device);
}

fs_initcall(sharpsl_pcmcia_init);
module_exit(sharpsl_pcmcia_exit);
#endif

MODULE_DESCRIPTION("Sharp SL Series PCMCIA Support");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:pxa2xx-pcmcia");
