// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6878 ALSA SoC AFE -- ETDM_OUT4 / I2S4 DAI (external speaker I2S)
 *
 * Copyright (c) 2026 Jan Benedikt <karagos01@gmail.com>
 *
 * ETDM_OUT4 is the SoC-side I2S output that feeds the external speaker
 * smart-amps. On MT6878 the I2S4 bus is a cowork pair: ETDM_OUT4 is the clock
 * master and drives the shared I2S4 BCK/LRCK pads, while ETDM_IN4 runs in sync
 * slave mode (matching stock oulu's etdm-in-sync = <1>) and receives the
 * amp's data out; ETDM_OUT4 sends the playback data in cowork with it. The
 * APLL2 audio PLL and the I2SIN1 master-clock divider provide the bus clock;
 * the aw87xxx smart-amps on the far side derive their internal PLL from
 * BCLK/LRCK.
 *
 * Register values and the enable sequence are reverse engineered from the
 * MT8196-generation sibling (sound/soc/mediatek/mt8196/mt8196-dai-i2s.c,
 * ETDM_OUT4 path) and cross-checked against the stock snd-soc-mt6878-afe.ko.
 */

#include <linux/bitops.h>
#include <linux/regmap.h>

#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "mt6878-afe-common.h"
#include "mt6878-afe-clk.h"
#include "mt6878-afe-gpio.h"

#define MT6878_ETDM_22M_CLOCK_THRES	11289600

enum {
	MT6878_ETDM_CLK_SOURCE_APLL = 1,
};

enum {
	SUPPLY_SEQ_I2S_CLK,
	SUPPLY_SEQ_I2S_EN,
};

static int mt6878_etdm_rate_code(unsigned int rate)
{
	switch (rate) {
	case 8000:
		return 0;
	case 12000:
		return 1;
	case 16000:
		return 2;
	case 24000:
		return 3;
	case 32000:
		return 4;
	case 48000:
		return 5;
	case 64000:
		return 6;
	case 96000:
		return 7;
	case 128000:
		return 8;
	case 192000:
		return 9;
	default:
		return -EINVAL;
	}
}

static int mt6878_etdm_conn_code(unsigned int rate)
{
	switch (rate) {
	case 8000:
		return 0;
	case 12000:
		return 2;
	case 16000:
		return 4;
	case 24000:
		return 6;
	case 32000:
		return 8;
	case 48000:
		return 10;
	case 96000:
		return 14;
	case 192000:
		return 18;
	default:
		return -EINVAL;
	}
}

/*
 * Enable the ETDM I2S4 clocks: APLL2 PLL and the AFE/topckgen APLL2 path,
 * the I2SIN4 master clock divider (I2SIN1 MCK) and the ETDM sub-block gates.
 */
static int mt6878_i2sout4_clk_enable(struct mtk_base_afe *afe,
				     unsigned int mclk_rate)
{
	int ret;

	ret = mt6878_apll2_enable(afe);
	if (ret) {
		dev_err(afe->dev, "APLL2 enable failed %d\n", ret);
		return ret;
	}

	ret = mt6878_i2s_mclk_enable(afe, mclk_rate);
	if (ret) {
		dev_err(afe->dev, "I2SIN1 MCK enable failed %d\n", ret);
		goto err_apll2;
	}

	/* ungate the ETDM_OUT4 and shared ETDM_IN4 sub-block clocks */
	regmap_update_bits(afe->regmap, AUDIO_TOP_CON2,
			   AUDIO_TOP_CON2_PDN_ETDM_OUT4 |
			   AUDIO_TOP_CON2_PDN_ETDM_IN4, 0);

	ret = mt6878_afe_gpio_request(afe, true, MT6878_DAI_I2S_OUT4, 0);
	if (ret) {
		dev_err(afe->dev, "I2S4 pinmux enable failed %d\n", ret);
		goto err_gpio;
	}

	return 0;

err_gpio:
	regmap_update_bits(afe->regmap, AUDIO_TOP_CON2,
			   AUDIO_TOP_CON2_PDN_ETDM_OUT4 |
			   AUDIO_TOP_CON2_PDN_ETDM_IN4,
			   AUDIO_TOP_CON2_PDN_ETDM_OUT4 |
			   AUDIO_TOP_CON2_PDN_ETDM_IN4);
	mt6878_i2s_mclk_disable(afe);
err_apll2:
	mt6878_apll2_disable(afe);
	return ret;
}

static void mt6878_i2sout4_clk_disable(struct mtk_base_afe *afe)
{
	/* disable the ETDM blocks before stopping their clocks */
	regmap_update_bits(afe->regmap, ETDM_IN4_CON0,
			   BIT(ETDM_IN_CON0_EN_SFT), 0);
	regmap_update_bits(afe->regmap, ETDM_OUT4_CON0,
			   BIT(ETDM_OUT_CON0_EN_SFT), 0);
	regmap_update_bits(afe->regmap, AUDIO_TOP_CON2,
			   AUDIO_TOP_CON2_PDN_ETDM_OUT4 |
			   AUDIO_TOP_CON2_PDN_ETDM_IN4,
			   AUDIO_TOP_CON2_PDN_ETDM_OUT4 |
			   AUDIO_TOP_CON2_PDN_ETDM_IN4);

	mt6878_afe_gpio_request(afe, false, MT6878_DAI_I2S_OUT4, 0);
	mt6878_i2s_mclk_disable(afe);
	mt6878_apll2_disable(afe);
}

static int mt6878_i2sout4_clk_event(struct snd_soc_dapm_widget *w,
				    struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(cmpnt);
	struct mt6878_afe_private *afe_priv = afe->platform_priv;
	struct mtk_afe_i2s_priv *i2s_priv = afe_priv->dai_priv[MT6878_DAI_I2S_OUT4];
	int ret;

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		if (!i2s_priv || !i2s_priv->mclk_rate) {
			dev_err(afe->dev, "I2S4 clocks enabled before hw_params\n");
			return -EINVAL;
		}
		ret = mt6878_i2sout4_clk_enable(afe, i2s_priv->mclk_rate);
		if (ret)
			return ret;
		dev_info(afe->dev,
			 "I2S4 speaker clocks on: rate %d MCLK %d Hz\n",
			 i2s_priv->rate, i2s_priv->mclk_rate);
		break;
	case SND_SOC_DAPM_POST_PMD:
		mt6878_i2sout4_clk_disable(afe);
		dev_info(afe->dev, "I2S4 speaker clocks off\n");
		break;
	default:
		break;
	}

	return 0;
}

/* connection-matrix mixers: route the DL1 memif into ETDM_OUT4 */
static const struct snd_kcontrol_new mtk_i2sout4_ch1_mix[] = {
	SOC_DAPM_SINGLE_AUTODISABLE("DL1_CH1", AFE_CONN_I2SOUT4_CH1,
				    I_DL1_CH1, 1, 0),
};

static const struct snd_kcontrol_new mtk_i2sout4_ch2_mix[] = {
	SOC_DAPM_SINGLE_AUTODISABLE("DL1_CH2", AFE_CONN_I2SOUT4_CH2,
				    I_DL1_CH2, 1, 0),
};

static const struct snd_soc_dapm_widget mtk_dai_i2sout4_widgets[] = {
	SND_SOC_DAPM_MIXER("I2SOUT4_CH1", SND_SOC_NOPM, 0, 0,
			   mtk_i2sout4_ch1_mix, ARRAY_SIZE(mtk_i2sout4_ch1_mix)),
	SND_SOC_DAPM_MIXER("I2SOUT4_CH2", SND_SOC_NOPM, 0, 0,
			   mtk_i2sout4_ch2_mix, ARRAY_SIZE(mtk_i2sout4_ch2_mix)),

	SND_SOC_DAPM_SUPPLY_S("I2SOUT4 CLK", SUPPLY_SEQ_I2S_CLK,
			      SND_SOC_NOPM, 0, 0, mt6878_i2sout4_clk_event,
			      SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),

	SND_SOC_DAPM_SUPPLY_S("I2SIN4 Enable", SUPPLY_SEQ_I2S_EN,
			      ETDM_IN4_CON0, ETDM_IN_CON0_EN_SFT, 0,
			      NULL, 0),

	SND_SOC_DAPM_SUPPLY_S("I2SOUT4 Enable", SUPPLY_SEQ_I2S_EN,
			      ETDM_OUT4_CON0, ETDM_OUT_CON0_EN_SFT, 0,
			      NULL, 0),
};

static const struct snd_soc_dapm_route mtk_dai_i2sout4_routes[] = {
	{"I2SOUT4_CH1", "DL1_CH1", "DL1"},
	{"I2SOUT4_CH2", "DL1_CH2", "DL1"},

	{"I2SOUT4", NULL, "I2SOUT4_CH1"},
	{"I2SOUT4", NULL, "I2SOUT4_CH2"},

	{"I2SOUT4", NULL, "I2SIN4 Enable"},
	{"I2SOUT4", NULL, "I2SOUT4 Enable"},
	{"I2SOUT4 Enable", NULL, "I2SOUT4 CLK"},
};

static void mt6878_etdm_in4_config(struct mtk_base_afe *afe,
				   unsigned int width, unsigned int channels,
				   int rate_code, int conn_code)
{
	struct regmap *map = afe->regmap;
	unsigned int bit_length = width - 1;
	unsigned int word_length = (width <= 16) ? 0x0f : 0x1f;

	/* CON1: initial count/point + LRCK reset, values from stock MT6878 */
	regmap_update_bits(map, ETDM_IN4_CON1,
			   ETDM_IN_CON1_INITIAL_COUNT_MASK <<
			   ETDM_IN_CON1_INITIAL_COUNT_SFT,
			   0x5 << ETDM_IN_CON1_INITIAL_COUNT_SFT);
	regmap_update_bits(map, ETDM_IN4_CON1,
			   ETDM_IN_CON1_INITIAL_POINT_MASK <<
			   ETDM_IN_CON1_INITIAL_POINT_SFT,
			   0x4 << ETDM_IN_CON1_INITIAL_POINT_SFT);
	regmap_update_bits(map, ETDM_IN4_CON1,
			   BIT(ETDM_IN_CON1_LRCK_RESET_SFT),
			   BIT(ETDM_IN_CON1_LRCK_RESET_SFT));

	/* CON2: APLL clock source, automatic clock enable and 0.5T delay */
	regmap_update_bits(map, ETDM_IN4_CON2,
			   ETDM_IN_CON2_CLOCK_SOURCE_SEL_MASK <<
			   ETDM_IN_CON2_CLOCK_SOURCE_SEL_SFT,
			   ETDM_CLK_SOURCE_APLL <<
			   ETDM_IN_CON2_CLOCK_SOURCE_SEL_SFT);
	regmap_update_bits(map, ETDM_IN4_CON2,
			   BIT(ETDM_IN_CON2_CK_EN_SEL_AUTO_SFT),
			   BIT(ETDM_IN_CON2_CK_EN_SEL_AUTO_SFT));
	regmap_update_bits(map, ETDM_IN4_CON2,
			   ETDM_IN_CON2_SDATA_DELAY_0P5T_EN,
			   ETDM_IN_CON2_SDATA_DELAY_0P5T_EN);

	regmap_update_bits(map, ETDM_IN4_CON2,
			   BIT(ETDM_IN_CON2_MULTI_IP_MODE_SFT), 0);

	/* CON3/CON4: FS timing and relatch enable codes */
	regmap_update_bits(map, ETDM_IN4_CON3,
			   ETDM_IN_CON3_FS_TIMING_MASK <<
			   ETDM_IN_CON3_FS_TIMING_SFT,
			   rate_code << ETDM_IN_CON3_FS_TIMING_SFT);
	regmap_update_bits(map, ETDM_IN4_CON4,
			   ETDM_IN_CON4_RELATCH_EN_MASK <<
			   ETDM_IN_CON4_RELATCH_EN_SFT,
			   conn_code << ETDM_IN_CON4_RELATCH_EN_SFT);

	/* CON8/CON9: no AFIFO, default almost-end counters, latch time 6 */
	regmap_update_bits(map, ETDM_IN4_CON8,
			   BIT(ETDM_IN_CON8_ETDM_USE_AFIFO_SFT), 0);
	regmap_update_bits(map, ETDM_IN4_CON8,
			   ETDM_IN_CON8_AFIFO_MODE_MASK <<
			   ETDM_IN_CON8_AFIFO_MODE_SFT, 0);
	regmap_update_bits(map, ETDM_IN4_CON9,
			   ETDM_IN_CON9_ALMOST_END_CH_COUNT_MASK <<
			   ETDM_IN_CON9_ALMOST_END_CH_COUNT_SFT, 0);
	regmap_update_bits(map, ETDM_IN4_CON9,
			   ETDM_IN_CON9_ALMOST_END_BIT_COUNT_MASK <<
			   ETDM_IN_CON9_ALMOST_END_BIT_COUNT_SFT, 0);
	regmap_update_bits(map, ETDM_IN4_CON9,
			   ETDM_IN_CON9_OUT2LATCH_TIME_MASK <<
			   ETDM_IN_CON9_OUT2LATCH_TIME_SFT,
			   0x6 << ETDM_IN_CON9_OUT2LATCH_TIME_SFT);

	/* CON0: I2S format, channels, sync slave mode, APLL relatch domain */
	regmap_update_bits(map, ETDM_IN4_CON0,
			   ETDM_IN_CON0_FMT_MASK << ETDM_IN_CON0_FMT_SFT, 0);
	regmap_update_bits(map, ETDM_IN4_CON0,
			   ETDM_IN_CON0_CH_NUM_MASK << ETDM_IN_CON0_CH_NUM_SFT,
			   (channels - 1) << ETDM_IN_CON0_CH_NUM_SFT);
	regmap_update_bits(map, ETDM_IN4_CON0,
			   BIT(ETDM_IN_CON0_SYNC_MODE_SFT),
			   BIT(ETDM_IN_CON0_SYNC_MODE_SFT));
	regmap_update_bits(map, ETDM_IN4_CON0,
			   ETDM_IN_CON0_RELATCH_DOMAIN_MASK <<
			   ETDM_IN_CON0_RELATCH_DOMAIN_SFT,
			   ETDM_RELATCH_SEL_APLL <<
			   ETDM_IN_CON0_RELATCH_DOMAIN_SFT);
	regmap_update_bits(map, ETDM_IN4_CON0,
			   ETDM_IN_CON0_BIT_LENGTH_MASK <<
			   ETDM_IN_CON0_BIT_LENGTH_SFT,
			   bit_length << ETDM_IN_CON0_BIT_LENGTH_SFT);
	regmap_update_bits(map, ETDM_IN4_CON0,
			   ETDM_IN_CON0_WORD_LENGTH_MASK <<
			   ETDM_IN_CON0_WORD_LENGTH_SFT,
			   word_length << ETDM_IN_CON0_WORD_LENGTH_SFT);

	/* cowork: I2SIN4 is the clock master of the I2S4 pair */
	regmap_update_bits(map, ETDM_4_7_COWORK_CON0,
			   ETDM_IN4_SLAVE_SEL_MASK << ETDM_IN4_SLAVE_SEL_SFT,
			   ETDM_SLAVE_SEL_ETDMOUT4_MASTER <<
			   ETDM_IN4_SLAVE_SEL_SFT);
}

static void mt6878_etdm_out4_config(struct mtk_base_afe *afe,
				    unsigned int rate, unsigned int width,
				    unsigned int channels,
				    int rate_code, int conn_code)
{
	struct regmap *map = afe->regmap;
	unsigned int bit_length = width - 1;
	unsigned int word_length = (width <= 16) ? 0x0f : 0x1f;
	unsigned int latch_time;

	/* CON1: initial count/point + LRCK reset (values from stock MT6878) */
	regmap_update_bits(map, ETDM_OUT4_CON1,
			   ETDM_OUT_CON1_INITIAL_COUNT_MASK <<
			   ETDM_OUT_CON1_INITIAL_COUNT_SFT,
			   0x5 << ETDM_OUT_CON1_INITIAL_COUNT_SFT);
	regmap_update_bits(map, ETDM_OUT4_CON1,
			   ETDM_OUT_CON1_INITIAL_POINT_MASK <<
			   ETDM_OUT_CON1_INITIAL_POINT_SFT,
			   0x6 << ETDM_OUT_CON1_INITIAL_POINT_SFT);
	regmap_update_bits(map, ETDM_OUT4_CON1,
			   BIT(ETDM_OUT_CON1_LRCK_RESET_SFT),
			   BIT(ETDM_OUT_CON1_LRCK_RESET_SFT));

	/*
	 * CON2: shorten the in-to-latch time when the bit clock exceeds
	 * 22 MHz so that relatch points are not duplicated.
	 */
	if (rate * channels * (word_length + 1) >= MT6878_ETDM_22M_CLOCK_THRES)
		latch_time = word_length - 2;
	else
		latch_time = 0x6;
	regmap_update_bits(map, ETDM_OUT4_CON2,
			   ETDM_OUT_CON2_IN2LATCH_TIME_MASK <<
			   ETDM_OUT_CON2_IN2LATCH_TIME_SFT,
			   latch_time << ETDM_OUT_CON2_IN2LATCH_TIME_SFT);

	/* CON4: FS timing, APLL clock source and relatch enable */
	regmap_update_bits(map, ETDM_OUT4_CON4,
			   ETDM_OUT_CON4_FS_TIMING_MASK <<
			   ETDM_OUT_CON4_FS_TIMING_SFT,
			   rate_code << ETDM_OUT_CON4_FS_TIMING_SFT);
	regmap_update_bits(map, ETDM_OUT4_CON4,
			   ETDM_OUT_CON4_CLOCK_SOURCE_MASK <<
			   ETDM_OUT_CON4_CLOCK_SOURCE_SFT,
			   MT6878_ETDM_CLK_SOURCE_APLL <<
			   ETDM_OUT_CON4_CLOCK_SOURCE_SFT);
	regmap_update_bits(map, ETDM_OUT4_CON4,
			   ETDM_OUT_CON4_RELATCH_EN_MASK <<
			   ETDM_OUT_CON4_RELATCH_EN_SFT,
			   conn_code << ETDM_OUT_CON4_RELATCH_EN_SFT);

	/* CON0: I2S format, channels, APLL relatch domain, word sizes */
	regmap_update_bits(map, ETDM_OUT4_CON0,
			   ETDM_OUT_CON0_FMT_MASK << ETDM_OUT_CON0_FMT_SFT, 0);
	regmap_update_bits(map, ETDM_OUT4_CON0,
			   ETDM_OUT_CON0_CH_NUM_MASK <<
			   ETDM_OUT_CON0_CH_NUM_SFT,
			   (channels - 1) << ETDM_OUT_CON0_CH_NUM_SFT);
	regmap_update_bits(map, ETDM_OUT4_CON0,
			   BIT(ETDM_OUT_CON0_SYNC_MODE_SFT), 0);
	regmap_update_bits(map, ETDM_OUT4_CON0,
			   ETDM_OUT_CON0_RELATCH_DOMAIN_MASK <<
			   ETDM_OUT_CON0_RELATCH_DOMAIN_SFT,
			   ETDM_RELATCH_SEL_APLL <<
			   ETDM_OUT_CON0_RELATCH_DOMAIN_SFT);
	regmap_update_bits(map, ETDM_OUT4_CON0,
			   ETDM_OUT_CON0_BIT_LENGTH_MASK <<
			   ETDM_OUT_CON0_BIT_LENGTH_SFT,
			   bit_length << ETDM_OUT_CON0_BIT_LENGTH_SFT);
	regmap_update_bits(map, ETDM_OUT4_CON0,
			   ETDM_OUT_CON0_WORD_LENGTH_MASK <<
			   ETDM_OUT_CON0_WORD_LENGTH_SFT,
			   word_length << ETDM_OUT_CON0_WORD_LENGTH_SFT);

	/* cowork: I2SOUT4 is the data slave of the I2SIN4 master */
	regmap_update_bits(map, ETDM_4_7_COWORK_CON0,
			   ETDM_OUT4_SLAVE_SEL_MASK <<
			   ETDM_OUT4_SLAVE_SEL_SFT,
			   ETDM_SLAVE_SEL_ETDMIN4_MASTER <<
			   ETDM_OUT4_SLAVE_SEL_SFT);

	/* I2S4 pad-top: enable the pad clock, park the output BCK latch edge */
	regmap_update_bits(map, AUD_TOP_CFG_VLP_RG,
			   BIT(RG_I2S4_PAD_TOP_CK_EN_SFT),
			   BIT(RG_I2S4_PAD_TOP_CK_EN_SFT));
	regmap_update_bits(map, AUD_TOP_CFG_VLP_RG,
			   BIT(RG_I2S4_OUT_BCK_NEG_EG_LATCH_SFT), 0);
}

/* dai ops */
static int mtk_dai_i2sout4_hw_params(struct snd_pcm_substream *substream,
				     struct snd_pcm_hw_params *params,
				     struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	struct mt6878_afe_private *afe_priv = afe->platform_priv;
	struct mtk_afe_i2s_priv *i2s_priv = afe_priv->dai_priv[dai->id];
	unsigned int rate = params_rate(params);
	snd_pcm_format_t format = params_format(params);
	unsigned int width = snd_pcm_format_physical_width(format);
	unsigned int channels = params_channels(params);
	unsigned int mclk_rate;
	int rate_code, conn_code;

	/* APLL2 only produces the 48 kHz family; APLL1 is not wired up yet */
	if (rate % 8000) {
		dev_err(afe->dev,
			"rate %u needs APLL1, which is not implemented\n",
			rate);
		return -EINVAL;
	}
	rate_code = mt6878_etdm_rate_code(rate);
	conn_code = mt6878_etdm_conn_code(rate);
	if (rate_code < 0 || conn_code < 0) {
		dev_err(afe->dev, "unsupported ETDM rate %u\n", rate);
		return -EINVAL;
	}

	/* The stock machine driver requests 128 fs from the CPU DAI. */
	mclk_rate = rate * 128;
	if (mclk_rate > MT6878_APLL2_RATE_HZ ||
	    MT6878_APLL2_RATE_HZ % mclk_rate) {
		dev_err(afe->dev, "MCLK %u Hz not divisible from APLL2\n",
			mclk_rate);
		return -EINVAL;
	}

	if (i2s_priv) {
		i2s_priv->rate = rate;
		i2s_priv->mclk_rate = mclk_rate;
	}

	dev_dbg(afe->dev, "%s(), rate %u, width %u, ch %u, mclk %u\n",
		__func__, rate, width, channels, mclk_rate);

	mt6878_etdm_in4_config(afe, width, channels, rate_code, conn_code);
	mt6878_etdm_out4_config(afe, rate, width, channels, rate_code,
				conn_code);

	return 0;
}

static const struct snd_soc_dai_ops mtk_dai_i2sout4_ops = {
	.hw_params = mtk_dai_i2sout4_hw_params,
};

#define MTK_I2SOUT4_RATES	(SNDRV_PCM_RATE_8000_48000 |\
				 SNDRV_PCM_RATE_88200 |\
				 SNDRV_PCM_RATE_96000 |\
				 SNDRV_PCM_RATE_176400 |\
				 SNDRV_PCM_RATE_192000)

#define MTK_I2SOUT4_FORMATS	(SNDRV_PCM_FMTBIT_S16_LE |\
				 SNDRV_PCM_FMTBIT_S24_LE |\
				 SNDRV_PCM_FMTBIT_S32_LE)

static struct snd_soc_dai_driver mtk_dai_i2sout4_driver[] = {
	{
		.name = "I2SOUT4",
		.id = MT6878_DAI_I2S_OUT4,
		.playback = {
			.stream_name = "I2SOUT4",
			.channels_min = 1,
			.channels_max = 2,
			.rates = MTK_I2SOUT4_RATES,
			.formats = MTK_I2SOUT4_FORMATS,
		},
		.ops = &mtk_dai_i2sout4_ops,
	},
};

static int mt6878_dai_i2s_set_priv(struct mtk_base_afe *afe)
{
	struct mt6878_afe_private *afe_priv = afe->platform_priv;
	struct mtk_afe_i2s_priv *priv;

	priv = devm_kzalloc(afe->dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	afe_priv->dai_priv[MT6878_DAI_I2S_OUT4] = priv;

	return 0;
}

int mt6878_dai_i2s_register(struct mtk_base_afe *afe)
{
	struct mtk_base_afe_dai *dai;

	dai = devm_kzalloc(afe->dev, sizeof(*dai), GFP_KERNEL);
	if (!dai)
		return -ENOMEM;

	list_add(&dai->list, &afe->sub_dais);

	dai->dai_drivers = mtk_dai_i2sout4_driver;
	dai->num_dai_drivers = ARRAY_SIZE(mtk_dai_i2sout4_driver);

	dai->dapm_widgets = mtk_dai_i2sout4_widgets;
	dai->num_dapm_widgets = ARRAY_SIZE(mtk_dai_i2sout4_widgets);
	dai->dapm_routes = mtk_dai_i2sout4_routes;
	dai->num_dapm_routes = ARRAY_SIZE(mtk_dai_i2sout4_routes);

	return mt6878_dai_i2s_set_priv(afe);
}
