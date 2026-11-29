/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Register map of the Sharp LoCoMo companion chip.
 *
 * Copyright (C) 2004 John Lenz
 */
#ifndef __LINUX_MFD_LOCOMO_H
#define __LINUX_MFD_LOCOMO_H

#include <linux/bits.h>

/* All registers are 16 bits wide on a 4 byte stride. */
#define LOCOMO_VER		0x00
#define LOCOMO_ST		0x04
#define LOCOMO_C32K		0x08
#define LOCOMO_ICR		0x0c
#define LOCOMO_MCSX0		0x10
#define LOCOMO_MCSX1		0x14
#define LOCOMO_MCSX2		0x18
#define LOCOMO_MCSX3		0x1c

/* Touch panel ADC timing */
#define LOCOMO_ASD		0x20
#define LOCOMO_HSD		0x28
#define LOCOMO_HSC		0x2c
#define LOCOMO_TADC		0x30
#define LOCOMO_TADC_XON		BIT(7)
#define LOCOMO_TADC_CLK9MEN	BIT(4)

/* TFT control signals */
#define LOCOMO_TC		0x38
#define LOCOMO_CPSD		0x3c

/* Keyboard scanner */
#define LOCOMO_KIB		0x40
#define LOCOMO_KSC		0x44
#define LOCOMO_KCMD		0x48
#define LOCOMO_KIC		0x4c

/* Audio clock */
#define LOCOMO_ACC		0x54

/* SPI master */
#define LOCOMO_SPIMD		0x60
#define LOCOMO_SPICT		0x64
#define LOCOMO_SPIST		0x68
#define LOCOMO_SPIIS		0x70
#define LOCOMO_SPIWE		0x74
#define LOCOMO_SPIIE		0x78
#define LOCOMO_SPIIR		0x7c
#define LOCOMO_SPITD		0x80
#define LOCOMO_SPIRD		0x84
#define LOCOMO_SPITS		0x88
#define LOCOMO_SPIRS		0x8c

/* GPIO */
#define LOCOMO_GPD		0x90
#define LOCOMO_GPE		0x94
#define LOCOMO_GPL		0x98
#define LOCOMO_GPO		0x9c
#define LOCOMO_GRIE		0xa0
#define LOCOMO_GFIE		0xa4
#define LOCOMO_GIS		0xa8
#define LOCOMO_GWE		0xac
#define LOCOMO_GIE		0xb0
#define LOCOMO_GIR		0xb4

/* Frontlight PWM */
#define LOCOMO_ALS		0xc8
#define LOCOMO_ALD		0xcc
#define LOCOMO_ALS_EN		BIT(15)

/* PCM audio interface */
#define LOCOMO_PAIF		0xd0

/* Long time timer */
#define LOCOMO_LTC		0xd8
#define LOCOMO_LTINT		0xdc

/* Bit-banged serial bus to the DAC */
#define LOCOMO_DAC		0xe0
#define LOCOMO_DAC_SCLOEB	BIT(3)
#define LOCOMO_DAC_TEST		BIT(2)
#define LOCOMO_DAC_SDA		BIT(1)
#define LOCOMO_DAC_SDAOEB	BIT(0)

/* LED blink controllers */
#define LOCOMO_LPT0		0xe8
#define LOCOMO_LPT1		0xec
#define LOCOMO_LPT_TOFH		BIT(7)
#define LOCOMO_LPT_TOH		GENMASK(6, 4)
#define LOCOMO_LPT_TOFL		BIT(3)
#define LOCOMO_LPT_TOL		GENMASK(2, 0)

#define LOCOMO_MAX_REGISTER	LOCOMO_LPT1

/* Interrupt sources demultiplexed from ICR, in ICR bit order. */
#define LOCOMO_IRQ_KEY		0
#define LOCOMO_IRQ_GPIO		1
#define LOCOMO_IRQ_LT		2
#define LOCOMO_IRQ_SPI		3
#define LOCOMO_NR_IRQS		4

#endif /* __LINUX_MFD_LOCOMO_H */
