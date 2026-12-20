// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2025 Griffin Kroah-Hartman <griffin.kroah@fairphone.com>
 *
 * Partially based on vendor driver:
 *	Copyright (c) 2021 AWINIC Technology CO., LTD
 *
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/fixp-arith.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/input.h>
#include <linux/module.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/types.h>
#include <linux/unaligned.h>

#define AW86927_RSTCFG_REG			0x00
#define AW86927_RSTCFG_SOFTRST			0xaa

#define AW86927_SYSINT_REG			0x02
#define AW86927_SYSINT_BST_SCPI			BIT(7)
#define AW86927_SYSINT_BST_OVPI			BIT(6)
#define AW86927_SYSINT_UVLI			BIT(5)
#define AW86927_SYSINT_FF_AEI			BIT(4)
#define AW86927_SYSINT_FF_AFI			BIT(3)
#define AW86927_SYSINT_OCDI			BIT(2)
#define AW86927_SYSINT_OTI			BIT(1)
#define AW86927_SYSINT_DONEI			BIT(0)

#define AW86927_SYSINTM_REG			0x03
#define AW86927_SYSINTM_BST_OVPM		BIT(6)
#define AW86927_SYSINTM_FF_AEM			BIT(4)
#define AW86927_SYSINTM_FF_AFM			BIT(3)
#define AW86927_SYSINTM_DONEM			BIT(0)

#define AW86927_PLAYCFG1_REG			0x06
#define AW86927_PLAYCFG1_BST_MODE_MASK		GENMASK(7, 7)
#define AW86927_PLAYCFG1_BST_MODE_BYPASS	0
#define AW86927_PLAYCFG1_BST_VOUT_VREFSET_MASK	GENMASK(6, 0)
#define AW86927_PLAYCFG1_BST_8500MV		0x50

#define AW86938_PLAYCFG1_REG			0x06
#define AW86938_PLAYCFG1_BST_MODE_MASK		GENMASK(5, 5)
#define AW86938_PLAYCFG1_BST_MODE_BYPASS	0
#define AW86938_PLAYCFG1_BST_MODE_BOOST		1
#define AW86938_PLAYCFG1_BST_VOUT_VREFSET_MASK	GENMASK(4, 0)
#define AW86938_PLAYCFG1_BST_7000MV		0x11
#define AW86938_BST_MIN_UV			6000000
#define AW86938_BST_MAX_UV			11000000
#define AW86938_BST_STEP_UV			250000
#define AW86938_BST_MIN_CODE			5

#define AW86927_PLAYCFG2_REG			0x07

#define AW86927_PLAYCFG3_REG			0x08
#define AW86927_PLAYCFG3_AUTO_BST_MASK		GENMASK(4, 4)
#define AW86927_PLAYCFG3_AUTO_BST_ENABLE	1
#define AW86927_PLAYCFG3_AUTO_BST_DISABLE	0
#define AW86927_PLAYCFG3_PLAY_MODE_MASK		GENMASK(1, 0)
#define AW86927_PLAYCFG3_PLAY_MODE_RAM		0

#define AW86927_PLAYCFG4_REG			0x09
#define AW86927_PLAYCFG4_STOP			BIT(1)
#define AW86927_PLAYCFG4_GO			BIT(0)

#define AW86927_WAVCFG1_REG			0x0a
#define AW86927_WAVCFG1_WAVSEQ1_MASK		GENMASK(6, 0)

#define AW86927_WAVCFG2_REG			0x0b
#define AW86927_WAVCFG2_WAVSEQ2_MASK		GENMASK(6, 0)

#define AW86927_WAVCFG9_REG			0x12
#define AW86927_WAVCFG9_SEQ1LOOP_MASK		GENMASK(7, 4)
#define AW86927_WAVCFG9_SEQ1LOOP_INFINITELY	0x0f

#define AW86927_CONTCFG1_REG			0x18
#define AW86927_CONTCFG1_BRK_BST_MD_MASK	GENMASK(6, 6)

#define AW86927_CONTCFG5_REG			0x1c
#define AW86927_CONTCFG5_BST_BRK_GAIN_MASK	GENMASK(7, 4)
#define AW86927_CONTCFG5_BRK_GAIN_MASK		GENMASK(3, 0)

#define AW86927_CONTCFG10_REG			0x21
#define AW86927_CONTCFG10_BRK_TIME_MASK		GENMASK(7, 0)
#define AW86927_CONTCFG10_BRK_TIME_DEFAULT	8

#define AW86927_CONTCFG13_REG			0x24
#define AW86927_CONTCFG13_TSET_MASK		GENMASK(7, 4)
#define AW86927_CONTCFG13_BEME_SET_MASK		GENMASK(3, 0)

#define AW86927_BASEADDRH_REG			0x2d
#define AW86927_BASEADDRL_REG			0x2e

#define AW86927_GLBRD5_REG			0x3f
#define AW86927_GLBRD5_STATE_MASK		GENMASK(3, 0)
#define AW86927_GLBRD5_STATE_STANDBY		0

#define AW86927_RAMADDRH_REG			0x40

#define AW86927_RAMADDRL_REG			0x41

#define AW86927_RAMDATA_REG			0x42

#define AW86927_SYSCTRL3_REG			0x45
#define AW86927_SYSCTRL3_STANDBY_MASK           GENMASK(5, 5)
#define AW86927_SYSCTRL3_STANDBY_ON             1
#define AW86927_SYSCTRL3_STANDBY_OFF            0
#define AW86927_SYSCTRL3_EN_RAMINIT_MASK        GENMASK(2, 2)
#define AW86927_SYSCTRL3_EN_RAMINIT_ON          1
#define AW86927_SYSCTRL3_EN_RAMINIT_OFF         0

#define AW86927_SYSCTRL4_REG			0x46
#define AW86927_SYSCTRL4_WAVDAT_MODE_MASK	GENMASK(6, 5)
#define AW86927_SYSCTRL4_WAVDAT_24K		0
#define AW86927_SYSCTRL4_INT_EDGE_MODE_MASK	GENMASK(4, 4)
#define AW86927_SYSCTRL4_INT_EDGE_MODE_POS	0
#define AW86927_SYSCTRL4_INT_MODE_MASK		GENMASK(3, 3)
#define AW86927_SYSCTRL4_INT_MODE_EDGE		1
#define AW86927_SYSCTRL4_GAIN_BYPASS_MASK	GENMASK(0, 0)

#define AW86927_PWMCFG1_REG			0x48
#define AW86927_PWMCFG1_PRC_EN_MASK		GENMASK(7, 7)
#define AW86927_PWMCFG1_PRC_DISABLE		0

#define AW86927_PWMCFG3_REG			0x4a
#define AW86927_PWMCFG3_PR_EN_MASK		GENMASK(7, 7)
#define AW86927_PWMCFG3_PRCTIME_MASK		GENMASK(6, 0)

#define AW86927_PWMCFG4_REG			0x4b
#define AW86927_PWMCFG4_PRTIME_MASK		GENMASK(7, 0)

#define AW86927_VBATCTRL_REG			0x4c
#define AW86927_VBATCTRL_VBAT_MODE_MASK		GENMASK(6, 6)
#define AW86927_VBATCTRL_VBAT_MODE_SW		0
#define AW86927_VBATCTRL_VBAT_MODE_HW		1

#define AW86927_PLAYCFG3_BRK_EN_MASK		GENMASK(2, 2)

/* AW86938: the LRA trim, an f0 calibration of the playback clock */
#define AW86938_TRIMCFG5_REG			0x5d
#define AW86938_TRIMCFG5_TRIM_LRA_MASK		GENMASK(6, 0)

#define AW86927_DETCFG1_REG			0x4d
#define AW86927_DETCFG1_DET_GO_MASK		GENMASK(1, 0)
#define AW86927_DETCFG1_DET_GO_DET_SEQ0		1
#define AW86927_DETCFG1_DET_GO_NA		0

#define AW86927_DETCFG2_REG			0x4e
#define AW86927_DETCFG2_DET_SEQ0_MASK		GENMASK(6, 3)
#define AW86927_DETCFG2_DET_SEQ0_VBAT		0
#define AW86927_DETCFG2_D2S_GAIN_MASK		GENMASK(2, 0)
#define AW86927_DETCFG2_D2S_GAIN_10		4

#define AW86927_CHIPIDH_REG			0x57
#define AW86927_CHIPIDL_REG			0x58
#define AW86927_CHIPID				0x9270
#define AW86938_CHIPID				0x9380

#define AW86927_TMCFG_REG			0x5b
#define AW86927_TMCFG_UNLOCK			0x7d
#define AW86927_TMCFG_LOCK			0x00

#define AW86927_ANACFG11_REG			0x70

#define AW86927_ANACFG12_REG			0x71
#define AW86927_ANACFG12_BST_SKIP_MASK		GENMASK(7, 7)
#define AW86927_ANACFG12_BST_SKIP_SHUTDOWN	1

#define AW86927_ANACFG13_REG			0x72
#define AW86927_ANACFG13_BST_PC_MASK		GENMASK(7, 4)
#define AW86927_ANACFG13_BST_PEAKCUR_3P45A	6

#define AW86927_ANACFG15_REG			0x74
#define AW86927_ANACFG15_BST_PEAK_MODE_MASK	GENMASK(7, 7)
#define AW86927_ANACFG15_BST_PEAK_BACK		1

#define AW86927_ANACFG16_REG			0x75
#define AW86927_ANACFG16_BST_SRC_MASK		GENMASK(4, 4)
#define AW86927_ANACFG16_BST_SRC_3NS		0

/* default value of base addr */
#define AW86927_RAM_BASE_ADDR			0x800
#define AW86927_BASEADDRH_VAL			0x08
#define AW86927_BASEADDRL_VAL			0x00

enum aw86927_work_mode {
	AW86927_STANDBY_MODE,
	AW86927_RAM_MODE,
};

enum aw86927_model {
	AW86927,
	AW86938,
};

struct aw86927_data {
	enum aw86927_model model;
	struct work_struct play_work;
	struct delayed_work stop_work;
	struct device *dev;
	struct input_dev *input_dev;
	struct i2c_client *client;
	struct regmap *regmap;
	struct gpio_desc *reset_gpio;
	u16 level;
	u8 boost;
	/* The rumble's length, for choosing a stock click */
	u16 length;
	/* SRAM wave played for long rumbles; the stock clicks are 1..clicks */
	u8 sine_index;
	u8 clicks;
	/* A click is playing out on its own: a stop does not cut it */
	bool oneshot;
	/* Retry counter if an I2C error prevents stopping an infinite loop */
	u8 stop_retries;
	/* The LRA's resonance in 0.1 Hz ("awinic,f0-decihertz", stock f0_pre) */
	u32 f0;
	/* The unit's f0 calibration ("awinic,trim-lra"), -1 for none */
	int trim;
};

static int trim_lra = -1;
module_param(trim_lra, int, 0444);
MODULE_PARM_DESC(trim_lra, "AW86938 LRA trim (f0 calibration), overriding the device tree");

static unsigned int f0_decihertz;
module_param(f0_decihertz, uint, 0444);
MODULE_PARM_DESC(f0_decihertz, "LRA resonance in 0.1 Hz, overriding the device tree");

static const struct regmap_config aw86927_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.cache_type = REGCACHE_NONE,
	.max_register = 0x80,
};

/*
 * Sine wave representing the magnitude of the drive to be used.
 * Data is encoded in two's complement.
 *   round(84 * sin(x / 16.25))
 */
static const u8 aw86927_waveform[] = {
	0x00, 0x05, 0x0a, 0x0f, 0x14, 0x1a, 0x1f, 0x23, 0x28, 0x2d, 0x31, 0x35,
	0x39, 0x3d, 0x41, 0x44, 0x47, 0x4a, 0x4c, 0x4f, 0x51, 0x52, 0x53, 0x54,
	0x55, 0x55, 0x55, 0x55, 0x55, 0x54, 0x52, 0x51, 0x4f, 0x4d, 0x4a, 0x47,
	0x44, 0x41, 0x3d, 0x3a, 0x36, 0x31, 0x2d, 0x28, 0x24, 0x1f, 0x1a, 0x15,
	0x10, 0x0a, 0x05, 0x00, 0xfc, 0xf6, 0xf1, 0xec, 0xe7, 0xe2, 0xdd, 0xd8,
	0xd4, 0xcf, 0xcb, 0xc7, 0xc3, 0xbf, 0xbc, 0xb9, 0xb6, 0xb4, 0xb1, 0xb0,
	0xae, 0xad, 0xac, 0xab, 0xab, 0xab, 0xab, 0xab, 0xac, 0xae, 0xaf, 0xb1,
	0xb3, 0xb6, 0xb8, 0xbc, 0xbf, 0xc2, 0xc6, 0xca, 0xce, 0xd3, 0xd7, 0xdc,
	0xe1, 0xe6, 0xeb, 0xf0, 0xf5, 0xfb
};

static int aw86927_wait_enter_standby(struct aw86927_data *haptics)
{
	unsigned int reg_val;
	int err;

	err = regmap_read_poll_timeout(haptics->regmap, AW86927_GLBRD5_REG, reg_val,
				       (FIELD_GET(AW86927_GLBRD5_STATE_MASK, reg_val) ==
						AW86927_GLBRD5_STATE_STANDBY),
				       2500, 2500 * 100);

	if (err) {
		dev_err(haptics->dev, "did not enter standby: %d\n", err);
		return err;
	}
	return 0;
}

static int aw86927_play_mode(struct aw86927_data *haptics, u8 play_mode)
{
	int err;

	switch (play_mode) {
	case AW86927_STANDBY_MODE:
		/* Briefly toggle standby, then toggle back to standby off */
		err = regmap_update_bits(haptics->regmap,
					 AW86927_SYSCTRL3_REG,
					 AW86927_SYSCTRL3_STANDBY_MASK,
					 FIELD_PREP(AW86927_SYSCTRL3_STANDBY_MASK,
						    AW86927_SYSCTRL3_STANDBY_ON));
		if (err)
			return err;

		err = regmap_update_bits(haptics->regmap,
					 AW86927_SYSCTRL3_REG,
					 AW86927_SYSCTRL3_STANDBY_MASK,
					 FIELD_PREP(AW86927_SYSCTRL3_STANDBY_MASK,
						    AW86927_SYSCTRL3_STANDBY_OFF));
		if (err)
			return err;

		break;

	case AW86927_RAM_MODE:
		err = regmap_update_bits(haptics->regmap,
					 AW86927_PLAYCFG3_REG,
					 AW86927_PLAYCFG3_PLAY_MODE_MASK,
					 FIELD_PREP(AW86927_PLAYCFG3_PLAY_MODE_MASK,
						    AW86927_PLAYCFG3_PLAY_MODE_RAM));
		if (err)
			return err;

		err = regmap_update_bits(haptics->regmap,
					 AW86927_PLAYCFG1_REG,
					 AW86927_PLAYCFG1_BST_MODE_MASK,
					 FIELD_PREP(AW86927_PLAYCFG1_BST_MODE_MASK,
						    AW86927_PLAYCFG1_BST_MODE_BYPASS));
		if (err)
			return err;

		err = regmap_update_bits(haptics->regmap,
					 AW86927_VBATCTRL_REG,
					 AW86927_VBATCTRL_VBAT_MODE_MASK,
					 FIELD_PREP(AW86927_VBATCTRL_VBAT_MODE_MASK,
						    AW86927_VBATCTRL_VBAT_MODE_SW));
		if (err)
			return err;

		break;
	}

	return 0;
}

static int aw86927_stop(struct aw86927_data *haptics)
{
	int err;

	err = regmap_write(haptics->regmap, AW86927_PLAYCFG4_REG, AW86927_PLAYCFG4_STOP);
	if (err) {
		dev_err(haptics->dev, "Failed to stop playback: %d\n", err);
		return err;
	}

	err = aw86927_wait_enter_standby(haptics);
	if (err) {
		dev_err(haptics->dev, "Failed to enter standby, trying to force it\n");
		err = aw86927_play_mode(haptics, AW86927_STANDBY_MODE);
		if (err)
			return err;
	}

	return 0;
}

/*
 * A force feedback device of its own rather than ff-memless: the memless
 * layer hands the driver a combined effect without its length, and the
 * length chooses the stock click.
 */
static int aw86927_ff_upload(struct input_dev *dev, struct ff_effect *effect,
			     struct ff_effect *old)
{
	return effect->type == FF_RUMBLE ? 0 : -EINVAL;
}

static int aw86927_ff_playback(struct input_dev *dev, int effect_id, int value)
{
	struct aw86927_data *haptics = input_get_drvdata(dev);
	struct ff_effect *effect = &dev->ff->effects[effect_id];
	int level = 0;

	if (value) {
		level = effect->u.rumble.strong_magnitude;
		if (!level)
			level = effect->u.rumble.weak_magnitude;
	}

	cancel_delayed_work(&haptics->stop_work);
	haptics->stop_retries = 0;
	haptics->level = level;
	haptics->length = level ? effect->replay.length : 0;
	schedule_work(&haptics->play_work);
	/* A rumble ends by itself after its length (0: until stopped) */
	if (level && effect->replay.length)
		schedule_delayed_work(&haptics->stop_work,
				      msecs_to_jiffies(effect->replay.length));

	return 0;
}

static void aw86927_stop_work(struct work_struct *work)
{
	struct aw86927_data *haptics =
		container_of(to_delayed_work(work), struct aw86927_data, stop_work);

	haptics->level = 0;
	schedule_work(&haptics->play_work);
}

/*
 * As the stock haptic_hv driver plays RAM waves on the AW8693x: the trim
 * first, no auto boost and no auto brake (the waves brake themselves);
 * a single wave through the boost converter with software battery
 * compensation, a loop from the battery with the hardware's.
 */
static int aw86938_play_config(struct aw86927_data *haptics, bool loop)
{
	int err;

	if (haptics->trim >= 0) {
		err = regmap_update_bits(haptics->regmap, AW86938_TRIMCFG5_REG,
					 AW86938_TRIMCFG5_TRIM_LRA_MASK,
					 FIELD_PREP(AW86938_TRIMCFG5_TRIM_LRA_MASK,
						    haptics->trim));
		if (err)
			return err;
	}

	err = regmap_update_bits(haptics->regmap, AW86927_PLAYCFG3_REG,
				 AW86927_PLAYCFG3_AUTO_BST_MASK |
					AW86927_PLAYCFG3_BRK_EN_MASK,
				 FIELD_PREP(AW86927_PLAYCFG3_AUTO_BST_MASK,
					    AW86927_PLAYCFG3_AUTO_BST_DISABLE));
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap, AW86938_PLAYCFG1_REG,
				 AW86938_PLAYCFG1_BST_MODE_MASK,
				 FIELD_PREP(AW86938_PLAYCFG1_BST_MODE_MASK,
					    loop ? AW86938_PLAYCFG1_BST_MODE_BYPASS :
						   AW86938_PLAYCFG1_BST_MODE_BOOST));
	if (err)
		return err;

	return regmap_update_bits(haptics->regmap, AW86927_VBATCTRL_REG,
				  AW86927_VBATCTRL_VBAT_MODE_MASK,
				  FIELD_PREP(AW86927_VBATCTRL_VBAT_MODE_MASK,
					     loop ? AW86927_VBATCTRL_VBAT_MODE_HW :
						    AW86927_VBATCTRL_VBAT_MODE_SW));
}

static int aw86927_play_wave(struct aw86927_data *haptics, u8 index, bool loop,
			     u8 gain)
{
	int err;

	err = aw86927_stop(haptics);
	if (err)
		return err;

	err = aw86927_play_mode(haptics, AW86927_RAM_MODE);
	if (err)
		return err;

	if (haptics->model == AW86938)
		err = aw86938_play_config(haptics, loop);
	else
		err = regmap_update_bits(haptics->regmap, AW86927_PLAYCFG3_REG,
					 AW86927_PLAYCFG3_AUTO_BST_MASK,
					 FIELD_PREP(AW86927_PLAYCFG3_AUTO_BST_MASK,
						    AW86927_PLAYCFG3_AUTO_BST_ENABLE));
	if (err)
		return err;

	/* Set waveseq 1 to the first wave */
	err = regmap_update_bits(haptics->regmap, AW86927_WAVCFG1_REG,
				 AW86927_WAVCFG1_WAVSEQ1_MASK,
				 FIELD_PREP(AW86927_WAVCFG1_WAVSEQ1_MASK, index));
	if (err)
		return err;

	/* set wavseq 2 to zero */
	err = regmap_update_bits(haptics->regmap, AW86927_WAVCFG2_REG,
				 AW86927_WAVCFG2_WAVSEQ2_MASK,
				 FIELD_PREP(AW86927_WAVCFG2_WAVSEQ2_MASK, 0));
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap,
				 AW86927_WAVCFG9_REG,
				 AW86927_WAVCFG9_SEQ1LOOP_MASK,
				 FIELD_PREP(AW86927_WAVCFG9_SEQ1LOOP_MASK,
					    loop ? AW86927_WAVCFG9_SEQ1LOOP_INFINITELY : 0));
	if (err)
		return err;

	err = regmap_write(haptics->regmap, AW86927_PLAYCFG2_REG, gain);
	if (err)
		return err;

	/* Start playback */
	err = regmap_write(haptics->regmap, AW86927_PLAYCFG4_REG, AW86927_PLAYCFG4_GO);
	if (err)
		return err;

	return 0;
}

static void aw86927_close(struct input_dev *input)
{
	struct aw86927_data *haptics = input_get_drvdata(input);
	struct device *dev = &haptics->client->dev;
	int err;

	cancel_delayed_work_sync(&haptics->stop_work);
	cancel_work_sync(&haptics->play_work);
	haptics->oneshot = false;

	err = aw86927_stop(haptics);
	if (err)
		dev_err(dev, "Failed to close the Driver: %d\n", err);
}

static void aw86927_haptics_play_work(struct work_struct *work)
{
	struct aw86927_data *haptics =
		container_of(work, struct aw86927_data, play_work);
	struct device *dev = &haptics->client->dev;
	int err;

	if (haptics->level && haptics->clicks && haptics->length < 60) {
		/*
		 * The stock driver's choice by length (aw8693x_duration_time
		 * 20, 30, 60 ms): the shortest click under 20 ms, the strongest
		 * up to 60 ms; it plays out whole and brakes itself.
		 */
		u8 index = haptics->length < 20 ? 3 : haptics->length < 30 ? 2 : 1;

		/*
		 * Full magnitude is the stock HAL's gain, 0x80; less plays the
		 * click softer, as Android scales primitives (drag textures).
		 */
		haptics->oneshot = true;
		err = aw86927_play_wave(haptics, min(index, haptics->clicks), false,
					max(1, haptics->level * 0x80 / 0xffff));
	} else if (haptics->level) {
		/* The stock loop is its wave 4, one cycle at f0; else the sine */
		haptics->oneshot = false;
		err = aw86927_play_wave(haptics,
					haptics->clicks >= 4 ? 4 : haptics->sine_index,
					true, haptics->level * 0x80 / 0xffff);
	} else if (haptics->oneshot) {
		err = 0;
	} else {
		err = aw86927_stop(haptics);
		if (err && haptics->stop_retries < 5) {
			haptics->stop_retries++;
			schedule_delayed_work(&haptics->stop_work, msecs_to_jiffies(50));
		} else if (!err) {
			haptics->stop_retries = 0;
		}
	}

	if (err)
		dev_err(dev, "Failed to execute work command: %d\n", err);
}

static void aw86927_hw_reset(struct aw86927_data *haptics)
{
	/* Assert reset */
	gpiod_set_value_cansleep(haptics->reset_gpio, 1);
	/* Wait ~1ms */
	usleep_range(1000, 2000);
	/* Deassert reset */
	gpiod_set_value_cansleep(haptics->reset_gpio, 0);
	/* Wait ~8ms until I2C is accessible */
	usleep_range(8000, 8500);
}

static int aw86927_haptic_init(struct aw86927_data *haptics)
{
	int err;

	err = regmap_update_bits(haptics->regmap,
				 AW86927_SYSCTRL4_REG,
				 AW86927_SYSCTRL4_WAVDAT_MODE_MASK,
				 FIELD_PREP(AW86927_SYSCTRL4_WAVDAT_MODE_MASK,
					    AW86927_SYSCTRL4_WAVDAT_24K));
	if (err)
		return err;

	/* enable gain bypass */
	err = regmap_update_bits(haptics->regmap,
				 AW86927_SYSCTRL4_REG,
				 AW86927_SYSCTRL4_GAIN_BYPASS_MASK,
				 FIELD_PREP(AW86927_SYSCTRL4_GAIN_BYPASS_MASK,
					    0x01));
	if (err)
		return err;

	err = regmap_write(haptics->regmap,
			   AW86927_TMCFG_REG, AW86927_TMCFG_UNLOCK);
	if (err)
		return err;

	err = regmap_write(haptics->regmap, AW86927_ANACFG11_REG, 0x0f);
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap,
				 AW86927_ANACFG12_REG,
				 AW86927_ANACFG12_BST_SKIP_MASK,
				 FIELD_PREP(AW86927_ANACFG12_BST_SKIP_MASK,
					    AW86927_ANACFG12_BST_SKIP_SHUTDOWN));
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap,
				 AW86927_ANACFG15_REG,
				 AW86927_ANACFG15_BST_PEAK_MODE_MASK,
				 FIELD_PREP(AW86927_ANACFG15_BST_PEAK_MODE_MASK,
					    AW86927_ANACFG15_BST_PEAK_BACK));
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap,
				 AW86927_ANACFG16_REG,
				 AW86927_ANACFG16_BST_SRC_MASK,
				 FIELD_PREP(AW86927_ANACFG16_BST_SRC_MASK,
					    AW86927_ANACFG16_BST_SRC_3NS));
	if (err)
		return err;

	err = regmap_write(haptics->regmap,
			   AW86927_TMCFG_REG, AW86927_TMCFG_LOCK);
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap,
				 AW86927_CONTCFG1_REG,
				 AW86927_CONTCFG1_BRK_BST_MD_MASK,
				 FIELD_PREP(AW86927_CONTCFG1_BRK_BST_MD_MASK, 0x00));
	if (err)
		return err;

	err = regmap_write(haptics->regmap,
			   AW86927_CONTCFG5_REG,
			   FIELD_PREP(AW86927_CONTCFG5_BST_BRK_GAIN_MASK, 0x05) |
				FIELD_PREP(AW86927_CONTCFG5_BRK_GAIN_MASK, 0x08));
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap, AW86927_CONTCFG10_REG,
				 AW86927_CONTCFG10_BRK_TIME_MASK,
				 FIELD_PREP(AW86927_CONTCFG10_BRK_TIME_MASK,
					    AW86927_CONTCFG10_BRK_TIME_DEFAULT));
	if (err)
		return err;

	err = regmap_write(haptics->regmap,
			   AW86927_CONTCFG13_REG,
			   FIELD_PREP(AW86927_CONTCFG13_TSET_MASK, 0x06) |
				FIELD_PREP(AW86927_CONTCFG13_BEME_SET_MASK, 0x02));
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap,
				 AW86927_DETCFG2_REG,
				 AW86927_DETCFG2_D2S_GAIN_MASK,
				 FIELD_PREP(AW86927_DETCFG2_D2S_GAIN_MASK,
					    AW86927_DETCFG2_D2S_GAIN_10));
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap,
				 AW86927_PWMCFG1_REG,
				 AW86927_PWMCFG1_PRC_EN_MASK,
				 FIELD_PREP(AW86927_PWMCFG1_PRC_EN_MASK,
					    AW86927_PWMCFG1_PRC_DISABLE));
	if (err)
		return err;

	err = regmap_write(haptics->regmap,
			   AW86927_PWMCFG3_REG,
			   FIELD_PREP(AW86927_PWMCFG3_PR_EN_MASK, 0x01) |
				FIELD_PREP(AW86927_PWMCFG3_PRCTIME_MASK, 0x3f));
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap,
				 AW86927_PWMCFG4_REG,
				 AW86927_PWMCFG4_PRTIME_MASK,
				 FIELD_PREP(AW86927_PWMCFG4_PRTIME_MASK, 0x32));
	if (err)
		return err;

	err = regmap_write(haptics->regmap,
			   AW86927_TMCFG_REG, AW86927_TMCFG_UNLOCK);
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap,
				 AW86927_ANACFG13_REG,
				 AW86927_ANACFG13_BST_PC_MASK,
				 FIELD_PREP(AW86927_ANACFG13_BST_PC_MASK,
					    AW86927_ANACFG13_BST_PEAKCUR_3P45A));
	if (err)
		return err;

	err = regmap_write(haptics->regmap,
			   AW86927_TMCFG_REG, AW86927_TMCFG_LOCK);
	if (err)
		return err;

	switch (haptics->model) {
	case AW86927:
		err = regmap_update_bits(haptics->regmap,
					 AW86927_PLAYCFG1_REG,
					 AW86927_PLAYCFG1_BST_VOUT_VREFSET_MASK,
					 FIELD_PREP(AW86927_PLAYCFG1_BST_VOUT_VREFSET_MASK,
						    AW86927_PLAYCFG1_BST_8500MV));
		if (err)
			return err;
		break;
	case AW86938:
		err = regmap_update_bits(haptics->regmap,
					 AW86938_PLAYCFG1_REG,
					 AW86938_PLAYCFG1_BST_VOUT_VREFSET_MASK,
					 FIELD_PREP(AW86938_PLAYCFG1_BST_VOUT_VREFSET_MASK,
						    haptics->boost));
		if (err)
			return err;
		break;
	}

	err = regmap_update_bits(haptics->regmap,
				 AW86927_PLAYCFG3_REG,
				 AW86927_PLAYCFG3_AUTO_BST_MASK,
				 FIELD_PREP(AW86927_PLAYCFG3_AUTO_BST_MASK,
					    AW86927_PLAYCFG3_AUTO_BST_DISABLE));
	if (err)
		return err;

	return 0;
}

/*
 * The stock wave library (haptic_ram.bin from the vendor firmware): a
 * big-endian sum of the bytes after it, the SRAM base address, then the
 * SRAM image itself (version, a start/end address pair per wave, the
 * waves). Returns the number of waves, or 0 if it is unusable.
 */
static unsigned int aw86927_stock_waves(const struct firmware *fw)
{
	unsigned int sum = 0, first;
	size_t i;

	if (!fw || fw->size < 9)
		return 0;
	for (i = 2; i < fw->size; i++)
		sum += fw->data[i];
	if ((sum & 0xffff) != get_unaligned_be16(fw->data) ||
	    get_unaligned_be16(fw->data + 2) != AW86927_RAM_BASE_ADDR)
		return 0;
	first = get_unaligned_be16(fw->data + 5);
	if (first <= AW86927_RAM_BASE_ADDR + 1 ||
	    first - AW86927_RAM_BASE_ADDR + 4 > fw->size)
		return 0;
	return (first - AW86927_RAM_BASE_ADDR - 1) / 4;
}

/*
 * SRAM: the stock clicks, if the library loads, then one cycle of a full
 * scale sine at the LRA's resonance for rumbles of any length. Without
 * the library only the sine, at the Fairphone's table when no resonance is
 * known.
 */
static int aw86927_write_waves(struct aw86927_data *haptics)
{
	const struct firmware *fw = NULL;
	const char *name = "haptic_ram.bin";
	unsigned int clicks, period, i, header, addr;
	u8 *image, *wave;
	size_t stock_bytes = 0, size;
	int err;

	device_property_read_string(haptics->dev, "firmware-name", &name);
	if (request_firmware(&fw, name, haptics->dev))
		fw = NULL;
	clicks = aw86927_stock_waves(fw);
	if (fw && !clicks)
		dev_warn(haptics->dev, "%s unusable, sine only\n", name);

	/* One cycle at 24 kHz; 141 samples for 170 Hz */
	period = haptics->f0 ? DIV_ROUND_CLOSEST(240000, haptics->f0) :
		 ARRAY_SIZE(aw86927_waveform);
	if (period < 32 || period > 480)
		period = ARRAY_SIZE(aw86927_waveform);

	header = 1 + 4 * (clicks + 1);
	if (clicks) {
		unsigned int first = get_unaligned_be16(fw->data + 5);
		unsigned int last = get_unaligned_be16(fw->data + 5 + 4 * clicks - 2);

		stock_bytes = last - first + 1;
		if (first - AW86927_RAM_BASE_ADDR + 4 + stock_bytes > fw->size) {
			clicks = 0;
			stock_bytes = 0;
			header = 5;
		}
	}
	size = header + stock_bytes + period;
	image = kzalloc(size, GFP_KERNEL);
	if (!image) {
		release_firmware(fw);
		return -ENOMEM;
	}

	image[0] = 0x01;
	addr = AW86927_RAM_BASE_ADDR + header;
	for (i = 0; i < clicks; i++) {
		unsigned int start = get_unaligned_be16(fw->data + 5 + 4 * i);
		unsigned int end = get_unaligned_be16(fw->data + 7 + 4 * i);
		unsigned int first = get_unaligned_be16(fw->data + 5);

		put_unaligned_be16(addr + start - first, image + 1 + 4 * i);
		put_unaligned_be16(addr + end - first, image + 3 + 4 * i);
	}
	if (clicks)
		memcpy(image + header,
		       fw->data + 4 + get_unaligned_be16(fw->data + 5) - AW86927_RAM_BASE_ADDR,
		       stock_bytes);
	release_firmware(fw);

	wave = image + header + stock_bytes;
	if (period == ARRAY_SIZE(aw86927_waveform)) {
		memcpy(wave, aw86927_waveform, period);
	} else {
		/* 127 * sin(2 pi i / period), two's complement */
		for (i = 0; i < period; i++)
			wave[i] = (u8)(s8)(fixp_sin32_rad(i, period) / (1 << 24));
	}
	addr += stock_bytes;
	put_unaligned_be16(addr, image + 1 + 4 * clicks);
	put_unaligned_be16(addr + period - 1, image + 3 + 4 * clicks);

	err = regmap_noinc_write(haptics->regmap, AW86927_RAMDATA_REG, image, size);
	kfree(image);
	if (err)
		return err;

	haptics->clicks = clicks;
	haptics->sine_index = clicks + 1;
	dev_info(haptics->dev, "%u stock clicks, sine %u samples (%u.%u Hz)\n",
		 clicks, period, 240000 / period / 10, 240000 / period % 10);
	return 0;
}

static int aw86927_ram_init(struct aw86927_data *haptics)
{
	int err;

	err = aw86927_wait_enter_standby(haptics);
	if (err)
		return err;

	/* Enable SRAM init */
	err = regmap_update_bits(haptics->regmap,
				 AW86927_SYSCTRL3_REG,
				 AW86927_SYSCTRL3_EN_RAMINIT_MASK,
				 FIELD_PREP(AW86927_SYSCTRL3_EN_RAMINIT_MASK,
					    AW86927_SYSCTRL3_EN_RAMINIT_ON));

	/* AW86938 wants a 1ms delay here */
	usleep_range(1000, 1500);

	/* Set base address for the start of the SRAM waveforms */
	err = regmap_write(haptics->regmap,
			   AW86927_BASEADDRH_REG, AW86927_BASEADDRH_VAL);
	if (err)
		return err;

	err = regmap_write(haptics->regmap,
			   AW86927_BASEADDRL_REG, AW86927_BASEADDRL_VAL);
	if (err)
		return err;

	/* Set start of SRAM, before the data is written it will be the same as the base */
	err = regmap_write(haptics->regmap,
			   AW86927_RAMADDRH_REG, AW86927_BASEADDRH_VAL);
	if (err)
		return err;

	err = regmap_write(haptics->regmap,
			   AW86927_RAMADDRL_REG, AW86927_BASEADDRL_VAL);
	if (err)
		return err;

	err = aw86927_write_waves(haptics);
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap,
				 AW86927_DETCFG2_REG,
				 AW86927_DETCFG2_DET_SEQ0_MASK,
				 FIELD_PREP(AW86927_DETCFG2_DET_SEQ0_MASK,
					    AW86927_DETCFG2_DET_SEQ0_VBAT));
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap,
				 AW86927_DETCFG1_REG,
				 AW86927_DETCFG1_DET_GO_MASK,
				 FIELD_PREP(AW86927_DETCFG1_DET_GO_MASK,
					    AW86927_DETCFG1_DET_GO_DET_SEQ0));
	if (err)
		return err;

	usleep_range(3000, 3500);

	err = regmap_update_bits(haptics->regmap,
				 AW86927_DETCFG1_REG,
				 AW86927_DETCFG1_DET_GO_MASK,
				 FIELD_PREP(AW86927_DETCFG1_DET_GO_MASK,
					    AW86927_DETCFG1_DET_GO_NA));
	if (err)
		return err;

	/* Disable SRAM init */
	err = regmap_update_bits(haptics->regmap,
				 AW86927_SYSCTRL3_REG,
				 AW86927_SYSCTRL3_EN_RAMINIT_MASK,
				 FIELD_PREP(AW86927_SYSCTRL3_EN_RAMINIT_MASK,
					    AW86927_SYSCTRL3_EN_RAMINIT_OFF));
	if (err)
		return err;

	return 0;
}

static irqreturn_t aw86927_irq(int irq, void *data)
{
	struct aw86927_data *haptics = data;
	struct device *dev = &haptics->client->dev;
	unsigned int reg_val;
	int err;

	err = regmap_read(haptics->regmap, AW86927_SYSINT_REG, &reg_val);
	if (err) {
		dev_err(dev, "Failed to read SYSINT register: %d\n", err);
		return IRQ_NONE;
	}

	if (reg_val & AW86927_SYSINT_BST_SCPI)
		dev_err(dev, "Received a Short Circuit Protection interrupt\n");
	if (reg_val & AW86927_SYSINT_BST_OVPI)
		dev_err(dev, "Received an Over Voltage Protection interrupt\n");
	if (reg_val & AW86927_SYSINT_UVLI)
		dev_err(dev, "Received an Under Voltage Lock Out interrupt\n");
	if (reg_val & AW86927_SYSINT_OCDI)
		dev_err(dev, "Received an Over Current interrupt\n");
	if (reg_val & AW86927_SYSINT_OTI)
		dev_err(dev, "Received an Over Temperature interrupt\n");

	if (reg_val & AW86927_SYSINT_DONEI)
		dev_dbg(dev, "Chip playback done!\n");
	if (reg_val & AW86927_SYSINT_FF_AFI)
		dev_dbg(dev, "The RTP mode FIFO is almost full!\n");
	if (reg_val & AW86927_SYSINT_FF_AEI)
		dev_dbg(dev, "The RTP mode FIFO is almost empty!\n");

	return IRQ_HANDLED;
}

static int aw86927_detect(struct aw86927_data *haptics)
{
	__be16 read_buf;
	u16 chip_id;
	int err;

	err = regmap_bulk_read(haptics->regmap, AW86927_CHIPIDH_REG, &read_buf, 2);
	if (err)
		return dev_err_probe(haptics->dev, err, "Failed to read CHIPID registers\n");

	chip_id = be16_to_cpu(read_buf);

	switch (chip_id) {
	case AW86927_CHIPID:
		haptics->model = AW86927;
		break;
	case AW86938_CHIPID:
		haptics->model = AW86938;
		break;
	default:
		dev_err(haptics->dev, "Unexpected CHIPID value 0x%x\n", chip_id);
		return -ENODEV;
	}

	return 0;
}

/*
 * The boost voltage drives the LRA. A board names its own in
 * "awinic,boost-microvolt"; the AW86938 step size is Awinic's.
 */
static int aw86927_read_boost(struct aw86927_data *haptics)
{
	u32 uv;

	haptics->boost = AW86938_PLAYCFG1_BST_7000MV;

	if (device_property_read_u32(haptics->dev, "awinic,boost-microvolt", &uv))
		return 0;

	if (haptics->model != AW86938)
		return dev_err_probe(haptics->dev, -EINVAL,
				     "awinic,boost-microvolt is only known for the AW86938\n");

	if (uv < AW86938_BST_MIN_UV || uv > AW86938_BST_MAX_UV ||
	    (uv - AW86938_BST_MIN_UV) % AW86938_BST_STEP_UV)
		return dev_err_probe(haptics->dev, -EINVAL,
				     "Unsupported boost voltage %u uV\n", uv);

	haptics->boost = (uv - AW86938_BST_MIN_UV) / AW86938_BST_STEP_UV +
			 AW86938_BST_MIN_CODE;

	return 0;
}

static int aw86927_probe(struct i2c_client *client)
{
	struct aw86927_data *haptics;
	int err;

	haptics = devm_kzalloc_obj(&client->dev, struct aw86927_data);
	if (!haptics)
		return -ENOMEM;

	haptics->dev = &client->dev;
	haptics->client = client;

	i2c_set_clientdata(client, haptics);

	haptics->regmap = devm_regmap_init_i2c(client, &aw86927_regmap_config);
	if (IS_ERR(haptics->regmap))
		return dev_err_probe(haptics->dev, PTR_ERR(haptics->regmap),
					"Failed to allocate register map\n");

	haptics->input_dev = devm_input_allocate_device(haptics->dev);
	if (!haptics->input_dev)
		return -ENOMEM;

	haptics->reset_gpio = devm_gpiod_get(haptics->dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(haptics->reset_gpio))
		return dev_err_probe(haptics->dev, PTR_ERR(haptics->reset_gpio),
				     "Failed to get reset gpio\n");

	/* Hardware reset */
	aw86927_hw_reset(haptics);

	/* Software reset */
	err = regmap_write(haptics->regmap, AW86927_RSTCFG_REG, AW86927_RSTCFG_SOFTRST);
	if (err)
		return dev_err_probe(haptics->dev, err,	"Failed Software reset\n");

	/* Wait ~3ms until I2C is accessible */
	usleep_range(3000, 3500);

	err = aw86927_detect(haptics);
	if (err)
		return dev_err_probe(haptics->dev, err, "Failed to find chip\n");

	err = aw86927_read_boost(haptics);
	if (err)
		return err;

	device_property_read_u32(haptics->dev, "awinic,f0-decihertz", &haptics->f0);
	{
		u32 trim;

		haptics->trim = device_property_read_u32(haptics->dev, "awinic,trim-lra",
							 &trim) ? -1 : trim & 0x7f;
		if (trim_lra >= 0)
			haptics->trim = trim_lra & 0x7f;
	}
	if (f0_decihertz)
		haptics->f0 = f0_decihertz;

	/* IRQ config */
	err = regmap_write(haptics->regmap, AW86927_SYSCTRL4_REG,
			   FIELD_PREP(AW86927_SYSCTRL4_INT_MODE_MASK,
				      AW86927_SYSCTRL4_INT_MODE_EDGE) |
				FIELD_PREP(AW86927_SYSCTRL4_INT_EDGE_MODE_MASK,
					   AW86927_SYSCTRL4_INT_EDGE_MODE_POS));
	if (err)
		return dev_err_probe(haptics->dev, err, "Failed to configure interrupt modes\n");

	err = regmap_write(haptics->regmap, AW86927_SYSINTM_REG,
			   AW86927_SYSINTM_BST_OVPM |
				AW86927_SYSINTM_FF_AEM |
				AW86927_SYSINTM_FF_AFM |
				AW86927_SYSINTM_DONEM);
	if (err)
		return dev_err_probe(haptics->dev, err, "Failed to configure interrupt masks\n");

	err = devm_request_threaded_irq(haptics->dev, client->irq, NULL,
					aw86927_irq, IRQF_ONESHOT, NULL, haptics);
	if (err)
		return dev_err_probe(haptics->dev, err, "Failed to request threaded irq\n");

	INIT_WORK(&haptics->play_work, aw86927_haptics_play_work);
	INIT_DELAYED_WORK(&haptics->stop_work, aw86927_stop_work);

	haptics->input_dev->name = "aw86927-haptics";
	haptics->input_dev->close = aw86927_close;

	input_set_drvdata(haptics->input_dev, haptics);
	input_set_capability(haptics->input_dev, EV_FF, FF_RUMBLE);

	err = input_ff_create(haptics->input_dev, 16);
	if (err)
		return dev_err_probe(haptics->dev, err, "Failed to create FF dev\n");
	haptics->input_dev->ff->upload = aw86927_ff_upload;
	haptics->input_dev->ff->playback = aw86927_ff_playback;

	/* Set up registers */
	err = aw86927_play_mode(haptics, AW86927_STANDBY_MODE);
	if (err)
		return dev_err_probe(haptics->dev, err,
				     "Failed to enter standby for Haptic init\n");

	err = aw86927_haptic_init(haptics);
	if (err)
		return dev_err_probe(haptics->dev, err, "Haptic init failed\n");

	/* RAM init, upload the waveform for playback */
	err = aw86927_ram_init(haptics);
	if (err)
		return dev_err_probe(haptics->dev, err, "Failed to init aw86927 sram\n");

	err = input_register_device(haptics->input_dev);
	if (err)
		return dev_err_probe(haptics->dev, err, "Failed to register input device\n");

	return 0;
}

static int aw86927_suspend(struct device *dev)
{
	struct aw86927_data *haptics = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&haptics->stop_work);
	cancel_work_sync(&haptics->play_work);
	haptics->level = 0;
	haptics->oneshot = false;
	haptics->stop_retries = 0;

	/* Stop any in-flight looped vibration before the parent I2C bus suspends */
	aw86927_stop(haptics);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(aw86927_pm_ops, aw86927_suspend, NULL);

static const struct of_device_id aw86927_of_id[] = {
	{ .compatible = "awinic,aw86927" },
	{ /* sentinel */ }
};

MODULE_DEVICE_TABLE(of, aw86927_of_id);

static struct i2c_driver aw86927_driver = {
	.driver = {
		.name = "aw86927-haptics",
		.of_match_table = aw86927_of_id,
		.pm = pm_sleep_ptr(&aw86927_pm_ops),
	},
	.probe = aw86927_probe,
};

module_i2c_driver(aw86927_driver);

MODULE_AUTHOR("Griffin Kroah-Hartman <griffin.kroah@fairphone.com>");
MODULE_DESCRIPTION("AWINIC AW86927 LRA Haptic Driver");
MODULE_FIRMWARE("haptic_ram.bin");
MODULE_LICENSE("GPL");
