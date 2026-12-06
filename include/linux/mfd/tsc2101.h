/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * TI TSC2101 touch screen controller, auxiliary ADC and audio codec
 */

#ifndef __LINUX_MFD_TSC2101_H
#define __LINUX_MFD_TSC2101_H

#include <linux/bits.h>
#include <linux/mutex.h>
#include <linux/types.h>

struct device;
struct regmap;

/*
 * Register address as sent in the SPI command word: page in bits 14:11,
 * register in bits 10:5. Bit 15 is the read flag.
 */
#define TSC2101_ADDR(page, reg)		(((page) << 11) | ((reg) << 5))

/* Page 0: conversion results */
#define TSC2101_REG_X			TSC2101_ADDR(0, 0x00)
#define TSC2101_REG_Y			TSC2101_ADDR(0, 0x01)
#define TSC2101_REG_Z1			TSC2101_ADDR(0, 0x02)
#define TSC2101_REG_Z2			TSC2101_ADDR(0, 0x03)
#define TSC2101_REG_BAT			TSC2101_ADDR(0, 0x05)
#define TSC2101_REG_AUX1		TSC2101_ADDR(0, 0x07)
#define TSC2101_REG_AUX2		TSC2101_ADDR(0, 0x08)
#define TSC2101_REG_TEMP1		TSC2101_ADDR(0, 0x09)
#define TSC2101_REG_TEMP2		TSC2101_ADDR(0, 0x0a)

/* Page 1: ADC control */
#define TSC2101_REG_ADC			TSC2101_ADDR(1, 0x00)
#define TSC2101_REG_STATUS		TSC2101_ADDR(1, 0x01)
#define TSC2101_REG_BUFFER_MODE		TSC2101_ADDR(1, 0x02)
#define TSC2101_REG_REF			TSC2101_ADDR(1, 0x03)
#define TSC2101_REG_RESET		TSC2101_ADDR(1, 0x04)
#define TSC2101_REG_CONFIG		TSC2101_ADDR(1, 0x05)
#define TSC2101_REG_MEAS_CONFIG		TSC2101_ADDR(1, 0x0c)
#define TSC2101_REG_DELAY		TSC2101_ADDR(1, 0x0d)

#define TSC2101_ADC_PSTCM		BIT(15)
#define TSC2101_ADC_ADST		BIT(14)
#define TSC2101_ADC_ADMODE		GENMASK(13, 10)
#define TSC2101_ADC_ADMODE_XYZ		2
#define TSC2101_ADC_ADMODE_BAT		6
#define TSC2101_ADC_ADMODE_AUX1		7
#define TSC2101_ADC_ADMODE_AUX2		8
#define TSC2101_ADC_ADMODE_TEMP1	10
#define TSC2101_ADC_ADMODE_TEMP2	12
/* PSTCM and ADST set, no conversion: the ADC is stopped, pen detect armed */
#define TSC2101_ADC_STOP		0xc3f7

#define TSC2101_STATUS_PINTDAV		GENMASK(15, 14)
#define TSC2101_STATUS_PINTDAV_PEN	0
#define TSC2101_STATUS_PINTDAV_DAV	1
#define TSC2101_STATUS_BSTAT		BIT(6)
#define TSC2101_STATUS_AX1STAT		BIT(4)
#define TSC2101_STATUS_AX2STAT		BIT(3)
#define TSC2101_STATUS_T1STAT		BIT(2)
#define TSC2101_STATUS_T2STAT		BIT(1)

#define TSC2101_REF_VREFM		BIT(4)
#define TSC2101_REF_RPWUDL		GENMASK(3, 2)
#define TSC2101_REF_RPWUDL_1000US	3

#define TSC2101_RESET_VALUE		0xbb00

/* Page 2: audio control */
#define TSC2101_REG_AUDIO_CTRL1		TSC2101_ADDR(2, 0x00)
#define TSC2101_REG_HEADSET_PGA		TSC2101_ADDR(2, 0x01)
#define TSC2101_REG_DAC_PGA		TSC2101_ADDR(2, 0x02)
#define TSC2101_REG_MIXER_PGA		TSC2101_ADDR(2, 0x03)
#define TSC2101_REG_AUDIO_CTRL2		TSC2101_ADDR(2, 0x04)
#define TSC2101_REG_POWER		TSC2101_ADDR(2, 0x05)
#define TSC2101_REG_AUDIO_CTRL3		TSC2101_ADDR(2, 0x06)
#define TSC2101_REG_PLL1		TSC2101_ADDR(2, 0x1b)
#define TSC2101_REG_PLL2		TSC2101_ADDR(2, 0x1c)
#define TSC2101_REG_AUDIO_CTRL4		TSC2101_ADDR(2, 0x1d)
#define TSC2101_REG_HANDSET_PGA		TSC2101_ADDR(2, 0x1e)
#define TSC2101_REG_BUZZER_PGA		TSC2101_ADDR(2, 0x1f)
#define TSC2101_REG_AUDIO_CTRL5		TSC2101_ADDR(2, 0x20)
#define TSC2101_REG_AUDIO_CTRL6		TSC2101_ADDR(2, 0x21)
#define TSC2101_REG_AUDIO_CTRL7		TSC2101_ADDR(2, 0x22)
#define TSC2101_REG_GPIO_CTRL		TSC2101_ADDR(2, 0x23)
#define TSC2101_REG_AGC_CTRL		TSC2101_ADDR(2, 0x24)
#define TSC2101_REG_POWER_STATUS	TSC2101_ADDR(2, 0x25)
#define TSC2101_REG_MIC_AGC		TSC2101_ADDR(2, 0x26)
#define TSC2101_REG_CELL_AGC		TSC2101_ADDR(2, 0x27)

#define TSC2101_MAX_REGISTER		TSC2101_REG_CELL_AGC

/**
 * struct tsc2101 - state shared by the TSC2101 MFD cells
 * @dev: the SPI device
 * @regmap: register map, addressed by the SPI command word
 * @adc_lock: serialises use of the ADC between the touch and ADC cells
 * @ts_scanning: the touch cell owns the ADC for a pen-down scan
 * @irq_pintdav: the PINTDAV interrupt
 * @irq_headset: the headset detect interrupt, or 0
 */
struct tsc2101 {
	struct device *dev;
	struct regmap *regmap;
	struct mutex adc_lock;	/* protects the ADC registers, ts_scanning */
	bool ts_scanning;
	int irq_pintdav;
	int irq_headset;
};

#endif /* __LINUX_MFD_TSC2101_H */
