// SPDX-License-Identifier: GPL-2.0
/*
 * Rockchip RK3128 internal audio codec driver
 *
 * Copyright (c) 2013 Rockchip Electronics Co., Ltd.
 * Copyright (c) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 *
 * Based on the rk312x_codec driver of the Rockchip vendor kernel, which is
 * the only description of this codec: the register values and the power
 * sequences come from there.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device-id/of.h>
#include <linux/interrupt.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>
#include <sound/jack.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/tlv.h>

/* Headphone detection: its interrupt and its level are in the GRF */
#define RK3128_GRF_ACODEC_CON		0x13c
#define RK3128_GRF_HPDET_RISE_IRQ	BIT(0)
#define RK3128_GRF_HPDET_FALL_IRQ	BIT(1)
#define RK3128_GRF_HPDET_IRQ		GENMASK(1, 0)
#define RK3128_GRF_HPDET_IRQ_EN		GENMASK(3, 2)
/* Not documented: the vendor kernel sets it and never clears it */
#define RK3128_GRF_HPDET_BIT4		BIT(4)
#define RK3128_GRF_ACODEC_CON_MASK	GENMASK(4, 0)

#define RK3128_GRF_SOC_STATUS0		0x14c
#define RK3128_GRF_HPDET_UNPLUGGED	BIT(31)

#define RK3128_HPDET_DEBOUNCE_MS	20

#define RK3128_CODEC_RESET		0x00
#define RK3128_CODEC_RESET_ASSERT	0x00
#define RK3128_CODEC_RESET_RELEASE	0x43

#define RK3128_ADC_INT_CTL1		0x08
#define RK3128_ADC_LRCK_POL		BIT(7)
#define RK3128_ADC_VWL			GENMASK(6, 5)
#define RK3128_ADC_DF			GENMASK(4, 3)
#define RK3128_ADC_SWAP			BIT(1)
#define RK3128_ADC_MONO			BIT(0)

#define RK3128_ADC_INT_CTL2		0x0c
#define RK3128_I2S_PROVIDER		BIT(4)
#define RK3128_ADC_WL			GENMASK(3, 2)
#define RK3128_ADC_NRST			BIT(1)
#define RK3128_ADC_BCLK_POL		BIT(0)

#define RK3128_DAC_INT_CTL1		0x10
#define RK3128_DAC_LRCK_POL		BIT(7)
#define RK3128_DAC_VWL			GENMASK(6, 5)
#define RK3128_DAC_DF			GENMASK(4, 3)
#define RK3128_DAC_SWAP			BIT(2)

#define RK3128_DAC_INT_CTL2		0x14
#define RK3128_DAC_WL			GENMASK(3, 2)
#define RK3128_DAC_NRST			BIT(1)
#define RK3128_DAC_BCLK_POL		BIT(0)

/* Valid word length, for RK3128_ADC_VWL and RK3128_DAC_VWL */
#define RK3128_VWL_16			0
#define RK3128_VWL_20			1
#define RK3128_VWL_24			2
#define RK3128_VWL_32			3

/* Data format, for RK3128_ADC_DF and RK3128_DAC_DF */
#define RK3128_DF_RJ			0
#define RK3128_DF_LJ			1
#define RK3128_DF_I2S			2
#define RK3128_DF_PCM			3

/* Half frame length, for RK3128_ADC_WL and RK3128_DAC_WL */
#define RK3128_WL_32			3

#define RK3128_DAC_INT_CTL3		0x18
#define RK3128_DAC_INT_CTL3_OFF		0x22
#define RK3128_DAC_INT_CTL3_ON		0x32

#define RK3128_ALC_CTL			0x28
#define RK3128_ALC_CTL_OFF		0x0c
#define RK3128_ALC_CTL_ON		0x3c

#define RK3128_ADC_MIC_CTL		0x88
#define RK3128_ADC_CURRENT_EN		BIT(7)
#define RK3128_MICBIAS_EN_SHIFT		6
#define RK3128_ADCL_ZERO_DET_EN		BIT(5)
#define RK3128_ADCR_ZERO_DET_EN		BIT(4)
#define RK3128_MICBIAS_VOL		GENMASK(2, 0)

#define RK3128_BST_CTL			0x8c
#define RK3128_BSTL_EN_SHIFT		6
#define RK3128_BSTL_GAIN_SHIFT		5
#define RK3128_BSTL_UNMUTE		BIT(4)
#define RK3128_BSTR_EN_SHIFT		2
#define RK3128_BSTR_GAIN_SHIFT		1
#define RK3128_BSTR_UNMUTE		BIT(0)

#define RK3128_ALC_MUNIN_CTL		0x90
#define RK3128_MUXINL_SHIFT		6
#define RK3128_ALCL_EN			BIT(5)
#define RK3128_ALCL_UNMUTE		BIT(4)
#define RK3128_MUXINR_SHIFT		2
#define RK3128_ALCR_EN			BIT(1)
#define RK3128_ALCR_UNMUTE		BIT(0)
#define RK3128_MUXIN_MASK		0x3
#define RK3128_MUXIN_BST		1
#define RK3128_MUXIN_LINE		2

#define RK3128_BSTL_ALCL_CTL		0x94
#define RK3128_BSTL_MODE_SHIFT		5
#define RK3128_ALCR_GAIN_CTL		0x98
#define RK3128_ALC_GAIN			GENMASK(4, 0)

#define RK3128_ADC_ENABLE		0x9c
#define RK3128_ADCL_REF_EN		BIT(7)
#define RK3128_ADCL_CLK_EN		BIT(6)
#define RK3128_ADCL_AMP_EN		BIT(5)
#define RK3128_ADCR_REF_EN		BIT(3)
#define RK3128_ADCR_CLK_EN		BIT(2)
#define RK3128_ADCR_AMP_EN		BIT(1)

#define RK3128_DAC_CTL			0xa0
#define RK3128_DAC_CURRENT_EN		BIT(6)
#define RK3128_DACL_REF_EN		BIT(5)
#define RK3128_VOUTL_ZERO_DET_EN	BIT(4)
#define RK3128_HPDET_EN			BIT(3)
#define RK3128_DACR_REF_EN		BIT(1)
#define RK3128_VOUTR_ZERO_DET_EN	BIT(0)

#define RK3128_DAC_ENABLE		0xa4
#define RK3128_DACL_VREF_EN		BIT(7)
#define RK3128_DACL_CLK_EN		BIT(6)
#define RK3128_DACL_EN			BIT(5)
#define RK3128_DACL_WORK		BIT(4)
#define RK3128_DACR_VREF_EN		BIT(3)
#define RK3128_DACR_CLK_EN		BIT(2)
#define RK3128_DACR_EN			BIT(1)
#define RK3128_DACR_WORK		BIT(0)

#define RK3128_HPMIX_CTL		0xa8
#define RK3128_HPMIXL_EN		BIT(6)
#define RK3128_HPMIXL_WORK1		BIT(5)
#define RK3128_HPMIXL_WORK2		BIT(4)
#define RK3128_HPMIXR_EN		BIT(2)
#define RK3128_HPMIXR_WORK1		BIT(1)
#define RK3128_HPMIXR_WORK2		BIT(0)

#define RK3128_HPMIX_SEL		0xac
#define RK3128_HPMIXL_SEL_DACL		BIT(4)
#define RK3128_HPMIXR_SEL_DACR		BIT(0)

#define RK3128_HPOUT_CTL		0xb0
#define RK3128_HPOUTL_EN		BIT(7)
#define RK3128_HPOUTL_WORK		BIT(6)
#define RK3128_HPOUTL_UNMUTE		BIT(5)
#define RK3128_HPOUTR_EN		BIT(4)
#define RK3128_HPOUTR_WORK		BIT(3)
#define RK3128_HPOUTR_UNMUTE		BIT(2)
#define RK3128_HPVREF_EN		BIT(1)
#define RK3128_HPVREF_WORK		BIT(0)

#define RK3128_HPOUTL_GAIN		0xb4
#define RK3128_HPOUTR_GAIN		0xb8
#define RK3128_HPOUT_GAIN		GENMASK(4, 0)
/* Written by the vendor kernel while the outputs power up */
#define RK3128_HPOUT_GAIN_POWER_UP	0x80

#define RK3128_SELECT_CURRENT		0xbc
#define RK3128_HPOUT_PRECHARGE		BIT(5)

#define RK3128_PGAL_AGC_CTL4		0x10c
#define RK3128_PGAR_AGC_CTL4		0x14c
#define RK3128_PGA_AGC_VOL		GENMASK(4, 0)

#define RK3128_MAX_REGISTER		0x164

/* 0 dB for the outputs, 21 dB plus the 20 dB boost for the inputs */
#define RK3128_DEFAULT_OUT_GAIN		26
#define RK3128_DEFAULT_PGA_GAIN		26

struct rk3128_codec {
	struct regmap *regmap;
	struct regmap *grf;
	int irq;
	struct snd_soc_jack jack;
	struct delayed_work hpdet_work;
};

struct rk3128_codec_step {
	unsigned int reg;
	unsigned int mask;
	unsigned int val;
};

#define RK3128_STEP_SET(_reg, _bits)	{ (_reg), (_bits), (_bits) }
#define RK3128_STEP_CLEAR(_reg, _bits)	{ (_reg), (_bits), 0 }
#define RK3128_STEP_WRITE(_reg, _val)	{ (_reg), 0xff, (_val) }

static const struct rk3128_codec_step rk3128_playback_on[] = {
	RK3128_STEP_WRITE(RK3128_DAC_INT_CTL3, RK3128_DAC_INT_CTL3_ON),
	RK3128_STEP_SET(RK3128_DAC_CTL, RK3128_DAC_CURRENT_EN),
	RK3128_STEP_SET(RK3128_DAC_CTL,
			RK3128_DACL_REF_EN | RK3128_DACR_REF_EN),
	RK3128_STEP_WRITE(RK3128_HPOUTL_GAIN, RK3128_HPOUT_GAIN_POWER_UP),
	RK3128_STEP_WRITE(RK3128_HPOUTR_GAIN, RK3128_HPOUT_GAIN_POWER_UP),
	RK3128_STEP_SET(RK3128_HPMIX_CTL,
			RK3128_HPMIXL_EN | RK3128_HPMIXR_EN),
	RK3128_STEP_SET(RK3128_HPMIX_CTL,
			RK3128_HPMIXL_WORK2 | RK3128_HPMIXR_WORK2),
	RK3128_STEP_SET(RK3128_HPOUT_CTL,
			RK3128_HPOUTL_EN | RK3128_HPOUTR_EN),
	RK3128_STEP_SET(RK3128_HPOUT_CTL,
			RK3128_HPOUTL_WORK | RK3128_HPOUTR_WORK),
	RK3128_STEP_SET(RK3128_DAC_ENABLE,
			RK3128_DACL_VREF_EN | RK3128_DACR_VREF_EN),
	RK3128_STEP_SET(RK3128_DAC_ENABLE,
			RK3128_DACL_CLK_EN | RK3128_DACR_CLK_EN),
	RK3128_STEP_SET(RK3128_DAC_ENABLE, RK3128_DACL_EN | RK3128_DACR_EN),
	RK3128_STEP_SET(RK3128_DAC_ENABLE,
			RK3128_DACL_WORK | RK3128_DACR_WORK),
	RK3128_STEP_WRITE(RK3128_HPMIX_SEL,
			  RK3128_HPMIXL_SEL_DACL | RK3128_HPMIXR_SEL_DACR),
	RK3128_STEP_SET(RK3128_HPMIX_CTL,
			RK3128_HPMIXL_WORK1 | RK3128_HPMIXR_WORK1),
	RK3128_STEP_SET(RK3128_HPOUT_CTL,
			RK3128_HPOUTL_UNMUTE | RK3128_HPOUTR_UNMUTE),
};

/* Once the gains are back to what the user set */
static const struct rk3128_codec_step rk3128_playback_on_end[] = {
	RK3128_STEP_SET(RK3128_HPOUT_CTL,
			RK3128_HPVREF_EN | RK3128_HPVREF_WORK),
	RK3128_STEP_SET(RK3128_DAC_CTL,
			RK3128_VOUTL_ZERO_DET_EN | RK3128_VOUTR_ZERO_DET_EN),
};

static const struct rk3128_codec_step rk3128_playback_off[] = {
	RK3128_STEP_CLEAR(RK3128_HPOUT_CTL,
			  RK3128_HPOUTL_UNMUTE | RK3128_HPOUTR_UNMUTE),
	RK3128_STEP_CLEAR(RK3128_HPMIX_CTL,
			  RK3128_HPMIXL_WORK1 | RK3128_HPMIXL_WORK2 |
			  RK3128_HPMIXR_WORK1 | RK3128_HPMIXR_WORK2),
	RK3128_STEP_WRITE(RK3128_HPMIX_SEL, 0),
	RK3128_STEP_CLEAR(RK3128_HPOUT_CTL,
			  RK3128_HPOUTL_WORK | RK3128_HPOUTR_WORK |
			  RK3128_HPVREF_WORK),
	RK3128_STEP_CLEAR(RK3128_DAC_CTL,
			  RK3128_DAC_CURRENT_EN | RK3128_VOUTL_ZERO_DET_EN |
			  RK3128_VOUTR_ZERO_DET_EN),
	RK3128_STEP_WRITE(RK3128_HPOUT_CTL, 0),
	RK3128_STEP_WRITE(RK3128_HPMIX_CTL, 0),
	RK3128_STEP_WRITE(RK3128_DAC_ENABLE, 0),
	RK3128_STEP_CLEAR(RK3128_DAC_CTL,
			  RK3128_DACL_REF_EN | RK3128_DACR_REF_EN),
	RK3128_STEP_WRITE(RK3128_DAC_INT_CTL3, RK3128_DAC_INT_CTL3_OFF),
};

/* The microphone boosts and the microphone bias are DAPM widgets */
static const struct rk3128_codec_step rk3128_capture_on[] = {
	RK3128_STEP_SET(RK3128_ADC_MIC_CTL, RK3128_ADC_CURRENT_EN),
	RK3128_STEP_SET(RK3128_ADC_ENABLE,
			RK3128_ADCL_REF_EN | RK3128_ADCR_REF_EN),
	RK3128_STEP_SET(RK3128_ALC_MUNIN_CTL,
			RK3128_ALCL_EN | RK3128_ALCR_EN),
	RK3128_STEP_SET(RK3128_ADC_ENABLE,
			RK3128_ADCL_CLK_EN | RK3128_ADCR_CLK_EN),
	RK3128_STEP_SET(RK3128_ADC_ENABLE,
			RK3128_ADCL_AMP_EN | RK3128_ADCR_AMP_EN),
	RK3128_STEP_SET(RK3128_BST_CTL,
			RK3128_BSTL_UNMUTE | RK3128_BSTR_UNMUTE),
	RK3128_STEP_SET(RK3128_ALC_MUNIN_CTL,
			RK3128_ALCL_UNMUTE | RK3128_ALCR_UNMUTE),
	RK3128_STEP_SET(RK3128_ADC_MIC_CTL,
			RK3128_ADCL_ZERO_DET_EN | RK3128_ADCR_ZERO_DET_EN),
	RK3128_STEP_WRITE(RK3128_ALC_CTL, RK3128_ALC_CTL_ON),
};

static const struct rk3128_codec_step rk3128_capture_off[] = {
	RK3128_STEP_CLEAR(RK3128_ADC_ENABLE,
			  RK3128_ADCL_AMP_EN | RK3128_ADCR_AMP_EN),
	RK3128_STEP_CLEAR(RK3128_ALC_MUNIN_CTL,
			  RK3128_ALCL_UNMUTE | RK3128_ALCR_UNMUTE),
	RK3128_STEP_CLEAR(RK3128_BST_CTL,
			  RK3128_BSTL_UNMUTE | RK3128_BSTR_UNMUTE),
	RK3128_STEP_CLEAR(RK3128_ADC_ENABLE,
			  RK3128_ADCL_CLK_EN | RK3128_ADCR_CLK_EN),
	RK3128_STEP_CLEAR(RK3128_ADC_MIC_CTL,
			  RK3128_ADCL_ZERO_DET_EN | RK3128_ADCR_ZERO_DET_EN),
	RK3128_STEP_CLEAR(RK3128_ADC_ENABLE,
			  RK3128_ADCL_REF_EN | RK3128_ADCR_REF_EN),
	RK3128_STEP_CLEAR(RK3128_ADC_MIC_CTL, RK3128_ADC_CURRENT_EN),
	RK3128_STEP_CLEAR(RK3128_ALC_MUNIN_CTL,
			  RK3128_ALCL_EN | RK3128_ALCR_EN),
	RK3128_STEP_WRITE(RK3128_ALC_CTL, RK3128_ALC_CTL_OFF),
};

static void rk3128_codec_run(struct rk3128_codec *rk3128,
			     const struct rk3128_codec_step *steps,
			     unsigned int count)
{
	unsigned int i;

	for (i = 0; i < count; i++) {
		regmap_update_bits(rk3128->regmap, steps[i].reg,
				   steps[i].mask, steps[i].val);
		usleep_range(1000, 2000);
	}
}

static int rk3128_codec_dac_event(struct snd_soc_dapm_widget *w,
				  struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component =
		snd_soc_dapm_to_component(w->dapm);
	struct rk3128_codec *rk3128 = snd_soc_component_get_drvdata(component);
	unsigned int gain_l, gain_r;

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		/* The outputs power up at the lowest gain to avoid a pop */
		regmap_read(rk3128->regmap, RK3128_HPOUTL_GAIN, &gain_l);
		regmap_read(rk3128->regmap, RK3128_HPOUTR_GAIN, &gain_r);

		rk3128_codec_run(rk3128, rk3128_playback_on,
				 ARRAY_SIZE(rk3128_playback_on));

		regmap_write(rk3128->regmap, RK3128_HPOUTL_GAIN,
			     gain_l & RK3128_HPOUT_GAIN);
		regmap_write(rk3128->regmap, RK3128_HPOUTR_GAIN,
			     gain_r & RK3128_HPOUT_GAIN);

		rk3128_codec_run(rk3128, rk3128_playback_on_end,
				 ARRAY_SIZE(rk3128_playback_on_end));
		break;
	case SND_SOC_DAPM_PRE_PMD:
		rk3128_codec_run(rk3128, rk3128_playback_off,
				 ARRAY_SIZE(rk3128_playback_off));
		break;
	}

	return 0;
}

static int rk3128_codec_adc_event(struct snd_soc_dapm_widget *w,
				  struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component =
		snd_soc_dapm_to_component(w->dapm);
	struct rk3128_codec *rk3128 = snd_soc_component_get_drvdata(component);

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		rk3128_codec_run(rk3128, rk3128_capture_on,
				 ARRAY_SIZE(rk3128_capture_on));
		break;
	case SND_SOC_DAPM_PRE_PMD:
		rk3128_codec_run(rk3128, rk3128_capture_off,
				 ARRAY_SIZE(rk3128_capture_off));
		break;
	}

	return 0;
}

/*
 * The vendor kernel writes the capture gain to the PGA registers and to the
 * AGC ones, without saying which one applies: keep both the same.
 */
static void rk3128_codec_sync_capture_gain(struct rk3128_codec *rk3128)
{
	unsigned int val;

	regmap_read(rk3128->regmap, RK3128_BSTL_ALCL_CTL, &val);
	regmap_update_bits(rk3128->regmap, RK3128_PGAL_AGC_CTL4,
			   RK3128_PGA_AGC_VOL,
			   FIELD_GET(RK3128_ALC_GAIN, val));

	regmap_read(rk3128->regmap, RK3128_ALCR_GAIN_CTL, &val);
	regmap_update_bits(rk3128->regmap, RK3128_PGAR_AGC_CTL4,
			   RK3128_PGA_AGC_VOL,
			   FIELD_GET(RK3128_ALC_GAIN, val));
}

static int rk3128_codec_capture_gain_put(struct snd_kcontrol *kcontrol,
					 struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct rk3128_codec *rk3128 = snd_soc_component_get_drvdata(component);
	int ret;

	ret = snd_soc_put_volsw(kcontrol, ucontrol);
	if (ret < 0)
		return ret;

	rk3128_codec_sync_capture_gain(rk3128);

	return ret;
}

static const DECLARE_TLV_DB_SCALE(rk3128_out_tlv, -3900, 150, 0);
static const DECLARE_TLV_DB_SCALE(rk3128_pga_tlv, -1800, 150, 0);
static const DECLARE_TLV_DB_SCALE(rk3128_boost_tlv, 0, 2000, 0);

static const char * const rk3128_mic_mode_texts[] = {
	"Differential", "Single-Ended",
};

static SOC_ENUM_SINGLE_DECL(rk3128_micl_mode_enum, RK3128_BSTL_ALCL_CTL,
			    RK3128_BSTL_MODE_SHIFT, rk3128_mic_mode_texts);

static const struct snd_kcontrol_new rk3128_codec_controls[] = {
	SOC_DOUBLE_R_TLV("Master Playback Volume", RK3128_HPOUTL_GAIN,
			 RK3128_HPOUTR_GAIN, 0, 31, 0, rk3128_out_tlv),
	SOC_DOUBLE_R_EXT_TLV("Capture Volume", RK3128_BSTL_ALCL_CTL,
			     RK3128_ALCR_GAIN_CTL, 0, 31, 0,
			     snd_soc_get_volsw, rk3128_codec_capture_gain_put,
			     rk3128_pga_tlv),
	SOC_DOUBLE_TLV("Mic Boost Volume", RK3128_BST_CTL,
		       RK3128_BSTL_GAIN_SHIFT, RK3128_BSTR_GAIN_SHIFT, 1, 0,
		       rk3128_boost_tlv),
	SOC_ENUM("Left Mic Mode", rk3128_micl_mode_enum),
};

static const char * const rk3128_capture_mux_texts[] = { "Mic", "Line" };
static const unsigned int rk3128_capture_mux_values[] = {
	RK3128_MUXIN_BST, RK3128_MUXIN_LINE,
};

static SOC_VALUE_ENUM_SINGLE_DECL(rk3128_capture_mux_l_enum,
				  RK3128_ALC_MUNIN_CTL, RK3128_MUXINL_SHIFT,
				  RK3128_MUXIN_MASK, rk3128_capture_mux_texts,
				  rk3128_capture_mux_values);
static SOC_VALUE_ENUM_SINGLE_DECL(rk3128_capture_mux_r_enum,
				  RK3128_ALC_MUNIN_CTL, RK3128_MUXINR_SHIFT,
				  RK3128_MUXIN_MASK, rk3128_capture_mux_texts,
				  rk3128_capture_mux_values);

static const struct snd_kcontrol_new rk3128_capture_mux_l =
	SOC_DAPM_ENUM("Route", rk3128_capture_mux_l_enum);
static const struct snd_kcontrol_new rk3128_capture_mux_r =
	SOC_DAPM_ENUM("Route", rk3128_capture_mux_r_enum);

static const struct snd_soc_dapm_widget rk3128_codec_dapm_widgets[] = {
	SND_SOC_DAPM_INPUT("MICL"),
	SND_SOC_DAPM_INPUT("MICR"),
	SND_SOC_DAPM_INPUT("AIL"),
	SND_SOC_DAPM_INPUT("AIR"),

	SND_SOC_DAPM_SUPPLY("MICBIAS", RK3128_ADC_MIC_CTL,
			    RK3128_MICBIAS_EN_SHIFT, 0, NULL, 0),

	SND_SOC_DAPM_PGA("Left Boost", RK3128_BST_CTL, RK3128_BSTL_EN_SHIFT, 0,
			 NULL, 0),
	SND_SOC_DAPM_PGA("Right Boost", RK3128_BST_CTL, RK3128_BSTR_EN_SHIFT,
			 0, NULL, 0),

	SND_SOC_DAPM_MUX("Left Capture Mux", SND_SOC_NOPM, 0, 0,
			 &rk3128_capture_mux_l),
	SND_SOC_DAPM_MUX("Right Capture Mux", SND_SOC_NOPM, 0, 0,
			 &rk3128_capture_mux_r),

	SND_SOC_DAPM_ADC_E("ADC", "Capture", SND_SOC_NOPM, 0, 0,
			   rk3128_codec_adc_event,
			   SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_DAC_E("DAC", "Playback", SND_SOC_NOPM, 0, 0,
			   rk3128_codec_dac_event,
			   SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),

	SND_SOC_DAPM_OUTPUT("AOL"),
	SND_SOC_DAPM_OUTPUT("AOR"),
};

static const struct snd_soc_dapm_route rk3128_codec_dapm_routes[] = {
	{ "Left Boost", NULL, "MICL" },
	{ "Right Boost", NULL, "MICR" },

	{ "Left Capture Mux", "Mic", "Left Boost" },
	{ "Left Capture Mux", "Line", "AIL" },
	{ "Right Capture Mux", "Mic", "Right Boost" },
	{ "Right Capture Mux", "Line", "AIR" },

	{ "ADC", NULL, "Left Capture Mux" },
	{ "ADC", NULL, "Right Capture Mux" },

	{ "AOL", NULL, "DAC" },
	{ "AOR", NULL, "DAC" },
};

static int rk3128_codec_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	struct rk3128_codec *rk3128 =
		snd_soc_component_get_drvdata(dai->component);
	unsigned int provider, df, lrck_pol, bclk_pol;

	switch (fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) {
	case SND_SOC_DAIFMT_CBC_CFC:
		provider = 0;
		break;
	case SND_SOC_DAIFMT_CBP_CFP:
		provider = RK3128_I2S_PROVIDER;
		break;
	default:
		return -EINVAL;
	}

	switch (fmt & SND_SOC_DAIFMT_FORMAT_MASK) {
	case SND_SOC_DAIFMT_I2S:
		df = RK3128_DF_I2S;
		break;
	case SND_SOC_DAIFMT_LEFT_J:
		df = RK3128_DF_LJ;
		break;
	case SND_SOC_DAIFMT_RIGHT_J:
		df = RK3128_DF_RJ;
		break;
	case SND_SOC_DAIFMT_DSP_A:
		df = RK3128_DF_PCM;
		break;
	default:
		return -EINVAL;
	}

	switch (fmt & SND_SOC_DAIFMT_INV_MASK) {
	case SND_SOC_DAIFMT_NB_NF:
		lrck_pol = 0;
		bclk_pol = 0;
		break;
	case SND_SOC_DAIFMT_IB_IF:
		lrck_pol = 1;
		bclk_pol = 1;
		break;
	case SND_SOC_DAIFMT_IB_NF:
		lrck_pol = 0;
		bclk_pol = 1;
		break;
	case SND_SOC_DAIFMT_NB_IF:
		lrck_pol = 1;
		bclk_pol = 0;
		break;
	default:
		return -EINVAL;
	}

	regmap_update_bits(rk3128->regmap, RK3128_ADC_INT_CTL1,
			   RK3128_ADC_LRCK_POL | RK3128_ADC_DF,
			   FIELD_PREP(RK3128_ADC_LRCK_POL, lrck_pol) |
			   FIELD_PREP(RK3128_ADC_DF, df));
	regmap_update_bits(rk3128->regmap, RK3128_ADC_INT_CTL2,
			   RK3128_I2S_PROVIDER | RK3128_ADC_BCLK_POL,
			   provider |
			   FIELD_PREP(RK3128_ADC_BCLK_POL, bclk_pol));
	regmap_update_bits(rk3128->regmap, RK3128_DAC_INT_CTL1,
			   RK3128_DAC_LRCK_POL | RK3128_DAC_DF,
			   FIELD_PREP(RK3128_DAC_LRCK_POL, lrck_pol) |
			   FIELD_PREP(RK3128_DAC_DF, df));
	regmap_update_bits(rk3128->regmap, RK3128_DAC_INT_CTL2,
			   RK3128_DAC_BCLK_POL,
			   FIELD_PREP(RK3128_DAC_BCLK_POL, bclk_pol));

	return 0;
}

static int rk3128_codec_hw_params(struct snd_pcm_substream *substream,
				  struct snd_pcm_hw_params *params,
				  struct snd_soc_dai *dai)
{
	struct rk3128_codec *rk3128 =
		snd_soc_component_get_drvdata(dai->component);
	unsigned int vwl;

	switch (params_width(params)) {
	case 16:
		vwl = RK3128_VWL_16;
		break;
	case 20:
		vwl = RK3128_VWL_20;
		break;
	case 24:
		vwl = RK3128_VWL_24;
		break;
	case 32:
		vwl = RK3128_VWL_32;
		break;
	default:
		return -EINVAL;
	}

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
		regmap_update_bits(rk3128->regmap, RK3128_DAC_INT_CTL1,
				   RK3128_DAC_VWL | RK3128_DAC_SWAP,
				   FIELD_PREP(RK3128_DAC_VWL, vwl));
	else
		regmap_update_bits(rk3128->regmap, RK3128_ADC_INT_CTL1,
				   RK3128_ADC_VWL | RK3128_ADC_SWAP |
				   RK3128_ADC_MONO,
				   FIELD_PREP(RK3128_ADC_VWL, vwl));

	/* The I2S controller sends 32 bit clocks for each channel */
	regmap_update_bits(rk3128->regmap, RK3128_ADC_INT_CTL2,
			   RK3128_ADC_WL | RK3128_ADC_NRST,
			   FIELD_PREP(RK3128_ADC_WL, RK3128_WL_32) |
			   RK3128_ADC_NRST);
	regmap_update_bits(rk3128->regmap, RK3128_DAC_INT_CTL2,
			   RK3128_DAC_WL | RK3128_DAC_NRST,
			   FIELD_PREP(RK3128_DAC_WL, RK3128_WL_32) |
			   RK3128_DAC_NRST);

	return 0;
}

static int rk3128_codec_mute_stream(struct snd_soc_dai *dai, int mute,
				    int direction)
{
	struct rk3128_codec *rk3128 =
		snd_soc_component_get_drvdata(dai->component);
	unsigned int bits = RK3128_HPOUTL_UNMUTE | RK3128_HPOUTR_UNMUTE;

	regmap_update_bits(rk3128->regmap, RK3128_HPOUT_CTL, bits,
			   mute ? 0 : bits);

	return 0;
}

static const struct snd_soc_dai_ops rk3128_codec_dai_ops = {
	.set_fmt = rk3128_codec_set_fmt,
	.hw_params = rk3128_codec_hw_params,
	.mute_stream = rk3128_codec_mute_stream,
	.no_capture_mute = 1,
};

#define RK3128_CODEC_FORMATS	(SNDRV_PCM_FMTBIT_S16_LE | \
				 SNDRV_PCM_FMTBIT_S20_3LE | \
				 SNDRV_PCM_FMTBIT_S24_LE | \
				 SNDRV_PCM_FMTBIT_S32_LE)

static struct snd_soc_dai_driver rk3128_codec_dai = {
	.name = "rk3128-codec",
	.playback = {
		.stream_name = "Playback",
		.channels_min = 2,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_8000_96000,
		.formats = RK3128_CODEC_FORMATS,
	},
	.capture = {
		.stream_name = "Capture",
		.channels_min = 2,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_8000_96000,
		.formats = RK3128_CODEC_FORMATS,
	},
	.ops = &rk3128_codec_dai_ops,
	.symmetric_rate = 1,
};

static void rk3128_codec_hpdet_work(struct work_struct *work)
{
	struct rk3128_codec *rk3128 = container_of(to_delayed_work(work),
						   struct rk3128_codec,
						   hpdet_work);
	unsigned int val;

	if (regmap_read(rk3128->grf, RK3128_GRF_SOC_STATUS0, &val))
		return;

	snd_soc_jack_report(&rk3128->jack,
			    val & RK3128_GRF_HPDET_UNPLUGGED ?
			    0 : SND_JACK_HEADPHONE,
			    SND_JACK_HEADPHONE);
}

static irqreturn_t rk3128_codec_hpdet_irq(int irq, void *data)
{
	struct rk3128_codec *rk3128 = data;
	unsigned int val;

	if (regmap_read(rk3128->grf, RK3128_GRF_ACODEC_CON, &val))
		return IRQ_NONE;

	val &= RK3128_GRF_HPDET_IRQ;
	if (!val)
		return IRQ_NONE;

	/* Write 1 to clear, the upper half of the register is a write mask */
	regmap_write(rk3128->grf, RK3128_GRF_ACODEC_CON, val << 16 | val);

	/* Let the contact settle before reading its level */
	mod_delayed_work(system_dfl_wq, &rk3128->hpdet_work,
			 msecs_to_jiffies(RK3128_HPDET_DEBOUNCE_MS));

	return IRQ_HANDLED;
}

static void rk3128_codec_hpdet_enable(struct rk3128_codec *rk3128, bool enable)
{
	unsigned int val = RK3128_GRF_HPDET_IRQ | RK3128_GRF_HPDET_BIT4;

	if (enable)
		val |= RK3128_GRF_HPDET_IRQ_EN;

	/* This also clears a pending interrupt */
	regmap_write(rk3128->grf, RK3128_GRF_ACODEC_CON,
		     RK3128_GRF_ACODEC_CON_MASK << 16 | val);
}

static int rk3128_codec_probe(struct snd_soc_component *component)
{
	struct rk3128_codec *rk3128 = snd_soc_component_get_drvdata(component);
	int ret;

	regmap_write(rk3128->regmap, RK3128_CODEC_RESET,
		     RK3128_CODEC_RESET_ASSERT);
	usleep_range(10000, 11000);
	regmap_write(rk3128->regmap, RK3128_CODEC_RESET,
		     RK3128_CODEC_RESET_RELEASE);
	usleep_range(10000, 11000);

	/* Discharge, then precharge the output coupling capacitors */
	regmap_clear_bits(rk3128->regmap, RK3128_SELECT_CURRENT,
			  RK3128_HPOUT_PRECHARGE);
	regmap_set_bits(rk3128->regmap, RK3128_SELECT_CURRENT,
			RK3128_HPOUT_PRECHARGE);

	/* The highest microphone bias voltage, as the vendor kernel does */
	regmap_set_bits(rk3128->regmap, RK3128_ADC_MIC_CTL,
			RK3128_MICBIAS_VOL);

	/* The reset values are the lowest gains: -39 dB and -18 dB */
	regmap_write(rk3128->regmap, RK3128_HPOUTL_GAIN,
		     RK3128_DEFAULT_OUT_GAIN);
	regmap_write(rk3128->regmap, RK3128_HPOUTR_GAIN,
		     RK3128_DEFAULT_OUT_GAIN);
	regmap_update_bits(rk3128->regmap, RK3128_BSTL_ALCL_CTL,
			   RK3128_ALC_GAIN, RK3128_DEFAULT_PGA_GAIN);
	regmap_update_bits(rk3128->regmap, RK3128_ALCR_GAIN_CTL,
			   RK3128_ALC_GAIN, RK3128_DEFAULT_PGA_GAIN);
	regmap_set_bits(rk3128->regmap, RK3128_BST_CTL,
			BIT(RK3128_BSTL_GAIN_SHIFT) |
			BIT(RK3128_BSTR_GAIN_SHIFT));
	rk3128_codec_sync_capture_gain(rk3128);

	if (rk3128->irq > 0) {
		ret = snd_soc_card_jack_new(component->card, "Headphones",
					    SND_JACK_HEADPHONE, &rk3128->jack);
		if (ret)
			return ret;

		regmap_set_bits(rk3128->regmap, RK3128_DAC_CTL,
				RK3128_HPDET_EN);
		rk3128_codec_hpdet_enable(rk3128, true);
		enable_irq(rk3128->irq);

		/* Report what is plugged in now */
		mod_delayed_work(system_dfl_wq, &rk3128->hpdet_work,
				 msecs_to_jiffies(RK3128_HPDET_DEBOUNCE_MS));
	}

	return 0;
}

static void rk3128_codec_remove(struct snd_soc_component *component)
{
	struct rk3128_codec *rk3128 = snd_soc_component_get_drvdata(component);

	if (rk3128->irq > 0) {
		disable_irq(rk3128->irq);
		rk3128_codec_hpdet_enable(rk3128, false);
		cancel_delayed_work_sync(&rk3128->hpdet_work);
	}
}

static const struct snd_soc_component_driver rk3128_codec_component = {
	.probe = rk3128_codec_probe,
	.remove = rk3128_codec_remove,
	.controls = rk3128_codec_controls,
	.num_controls = ARRAY_SIZE(rk3128_codec_controls),
	.dapm_widgets = rk3128_codec_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(rk3128_codec_dapm_widgets),
	.dapm_routes = rk3128_codec_dapm_routes,
	.num_dapm_routes = ARRAY_SIZE(rk3128_codec_dapm_routes),
	.endianness = 1,
};

static const struct regmap_config rk3128_codec_regmap_config = {
	.reg_bits = 32,
	.reg_stride = 4,
	.val_bits = 32,
	.max_register = RK3128_MAX_REGISTER,
};

static int rk3128_codec_platform_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct rk3128_codec *rk3128;
	void __iomem *base;
	struct clk *clk;
	int ret;

	rk3128 = devm_kzalloc_obj(dev, *rk3128);
	if (!rk3128)
		return -ENOMEM;

	rk3128->grf = syscon_regmap_lookup_by_phandle(dev->of_node,
						      "rockchip,grf");
	if (IS_ERR(rk3128->grf))
		return dev_err_probe(dev, PTR_ERR(rk3128->grf),
				     "missing 'rockchip,grf'\n");

	clk = devm_clk_get_enabled(dev, "pclk");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk),
				     "failed to get the pclk clock\n");

	clk = devm_clk_get_enabled(dev, "mclk");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk),
				     "failed to get the mclk clock\n");

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);

	rk3128->regmap = devm_regmap_init_mmio(dev, base,
					       &rk3128_codec_regmap_config);
	if (IS_ERR(rk3128->regmap))
		return PTR_ERR(rk3128->regmap);

	INIT_DELAYED_WORK(&rk3128->hpdet_work, rk3128_codec_hpdet_work);

	/* The headphone detection is optional */
	rk3128->irq = platform_get_irq_optional(pdev, 0);
	if (rk3128->irq == -EPROBE_DEFER)
		return rk3128->irq;

	if (rk3128->irq > 0) {
		/* Enabled once the sound card has a jack to report to */
		ret = devm_request_threaded_irq(dev, rk3128->irq, NULL,
						rk3128_codec_hpdet_irq,
						IRQF_ONESHOT | IRQF_NO_AUTOEN,
						dev_name(dev), rk3128);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to request the interrupt\n");
	}

	platform_set_drvdata(pdev, rk3128);

	return devm_snd_soc_register_component(dev, &rk3128_codec_component,
					       &rk3128_codec_dai, 1);
}

static const struct of_device_id rk3128_codec_of_match[] = {
	{ .compatible = "rockchip,rk3128-codec" },
	{ }
};
MODULE_DEVICE_TABLE(of, rk3128_codec_of_match);

static struct platform_driver rk3128_codec_driver = {
	.driver = {
		.name = "rk3128-codec",
		.of_match_table = rk3128_codec_of_match,
	},
	.probe = rk3128_codec_platform_probe,
};
module_platform_driver(rk3128_codec_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("ASoC Rockchip RK3128 internal codec driver");
MODULE_LICENSE("GPL");
