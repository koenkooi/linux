/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Toshiba TC6393XB system configuration registers shared by the core and
 * its function drivers.
 *
 * Copyright(c) 2005-2006 Chris Humbert
 * Copyright(c) 2005 Dirk Opfer
 * Copyright(c) 2005 Ian Molton <spyro@f2s.com>
 * Copyright(c) 2007 Dmitry Baryshkov
 */

#ifndef MFD_TC6393XB_H
#define MFD_TC6393XB_H

#include <linux/bitfield.h>
#include <linux/bits.h>

/*
 * The system configuration block mixes 8- and 16-bit registers, so the
 * core registers one regmap of each width over the same window. The
 * function drivers look them up by these names.
 */
#define TC6393XB_REGMAP_8	"scr8"
#define TC6393XB_REGMAP_16	"scr16"

/* 8-bit registers */
#define TC6393XB_SCR_REVID		0x08
#define TC6393XB_SCR_ISR		0x50
#define TC6393XB_SCR_IMR		0x52
#define TC6393XB_SCR_IRR		0x54
#define TC6393XB_SCR_GPO_DSR(i)		(0x78 + (i))
#define TC6393XB_SCR_GPO_DOECR(i)	(0x7c + (i))
#define TC6393XB_SCR_GPI_BCR(i)		(0x88 + (i))
#define TC6393XB_SCR_FER		0xe0

/* 16-bit registers */
#define TC6393XB_SCR_GPER		0x60
#define TC6393XB_SCR_CCR		0x98
#define TC6393XB_SCR_PLL2CR		0x9a
#define TC6393XB_SCR_PLL1CR_L		0x9c
#define TC6393XB_SCR_PLL1CR_H		0x9e
#define TC6393XB_SCR_MCR		0xe4

#define TC6393XB_CCR_CK32K		BIT(0)
#define TC6393XB_CCR_USBCK		BIT(1)
#define TC6393XB_CCR_UNK1		BIT(4)
#define TC6393XB_CCR_MCLK_MASK		GENMASK(10, 8)
#define TC6393XB_CCR_MCLK_OFF		FIELD_PREP_CONST(TC6393XB_CCR_MCLK_MASK, 0)
#define TC6393XB_CCR_MCLK_48		FIELD_PREP_CONST(TC6393XB_CCR_MCLK_MASK, 3)
#define TC6393XB_CCR_HCLK_48		BIT(12)

#define TC6393XB_FER_USBEN		BIT(0)
#define TC6393XB_FER_LCDCVEN		BIT(1)
#define TC6393XB_FER_SLCDEN		BIT(2)

/* Function interrupts of the chip's own interrupt controller. */
#define TC6393XB_IRQ_NAND		0
#define TC6393XB_IRQ_MMC		1
#define TC6393XB_IRQ_OHCI		2
#define TC6393XB_IRQ_FB			4
#define TC6393XB_NR_IRQS		8

#endif
