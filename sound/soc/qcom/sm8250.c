// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2020, Linaro Limited

#include <dt-bindings/sound/qcom,q6afe.h>
#include <linux/gpio/consumer.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <linux/soundwire/sdw.h>
#include <sound/jack.h>
#include <sound/cs35l41.h>
#include <linux/input-event-codes.h>
#include "qdsp6/q6afe.h"
#include "common.h"
#include "usb_offload_utils.h"
#include "sdw.h"

#define MI2S_BCLK_RATE		1536000

struct sm8250_snd_data {
	bool stream_prepared[AFE_PORT_MAX];
	struct snd_soc_card *card;
	void __iomem *mic_iomux;
	void __iomem *quin_iomux;
	struct gpio_desc *speaker_pa_gpio;
	struct snd_soc_jack jack;
	struct snd_soc_jack usb_offload_jack;
	bool usb_offload_jack_setup;
	struct snd_soc_jack dp_jack;
	bool jack_setup;
};

static int sm8250_snd_init(struct snd_soc_pcm_runtime *rtd)
{
	struct sm8250_snd_data *data = snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct snd_soc_dai *codec_dai;
	int i, rval;

	switch (cpu_dai->id) {
	case DISPLAY_PORT_RX:
		return qcom_snd_dp_jack_setup(rtd, &data->dp_jack, 0);
	case USB_RX:
		return qcom_snd_usb_offload_jack_setup(rtd, &data->usb_offload_jack,
						       &data->usb_offload_jack_setup);
	default:
		rval = qcom_snd_wcd_jack_setup(rtd, &data->jack, &data->jack_setup);
		if (rval)
			return rval;

		/*
		 * Internal WCD codec on PRI/TERT MI2S (e.g. pm8953 in
		 * msm8953): qcom_snd_wcd_jack_setup() creates the jack
		 * pins but only connects the codec jack for
		 * LPI/TX-codec-DMA links, and nothing sets the digital
		 * codec mclk that msm8916-wcd-digital requires in
		 * startup (9.6 or 12.288 MHz). Mirror apq8016_sbc.c
		 * apq8016_dai_init() for these links. -ENOTSUPP is
		 * expected for the companion codec component (the
		 * analog codec has no set_sysclk, the digital codec
		 * has no set_jack) and is ignored.
		 */
		if (cpu_dai->id == PRIMARY_MI2S_RX ||
		    cpu_dai->id == TERTIARY_MI2S_TX) {
			for_each_rtd_codec_dais(rtd, i, codec_dai) {
				rval = snd_soc_component_set_jack(codec_dai->component,
								  &data->jack, NULL);
				if (rval && rval != -ENOTSUPP) {
					dev_warn(rtd->card->dev,
						 "Failed to set jack: %d\n", rval);
					return rval;
				}
				rval = snd_soc_component_set_sysclk(codec_dai->component,
								    0, 0, 9600000,
								    SND_SOC_CLOCK_IN);
				if (rval && rval != -ENOTSUPP) {
					dev_warn(rtd->card->dev,
						 "Failed to set mclk: %d\n", rval);
					return rval;
				}
			}
		}
		return 0;
	}
}

static void sm8250_snd_exit(struct snd_soc_pcm_runtime *rtd)
{
	struct sm8250_snd_data *data = snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);

	if (cpu_dai->id == USB_RX)
		qcom_snd_usb_offload_jack_remove(rtd,
						 &data->usb_offload_jack_setup);

}

static int sm8250_be_hw_params_fixup(struct snd_soc_pcm_runtime *rtd,
				     struct snd_pcm_hw_params *params)
{
	struct snd_interval *rate = hw_param_interval(params,
					SNDRV_PCM_HW_PARAM_RATE);
	struct snd_interval *channels = hw_param_interval(params,
					SNDRV_PCM_HW_PARAM_CHANNELS);
	struct snd_mask *fmt = hw_param_mask(params, SNDRV_PCM_HW_PARAM_FORMAT);
	struct qcom_snd_tdm_slot_cfg cpu_cfg;
	struct qcom_snd_tdm_slot_cfg codec_cfg;
	int ret;

	rate->min = rate->max = 48000;
	channels->min = channels->max = 2;

	ret = qcom_snd_get_dai_tdm_slots(rtd, &cpu_cfg, &codec_cfg);
	if (!ret && cpu_cfg.slot_width == 32)
		snd_mask_set_format(fmt, SNDRV_PCM_FORMAT_S32_LE);
	else
		snd_mask_set_format(fmt, SNDRV_PCM_FORMAT_S16_LE);

	return 0;
}

static int sm8250_snd_startup(struct snd_pcm_substream *substream)
{
	unsigned int fmt = SND_SOC_DAIFMT_BP_FP;
	unsigned int codec_dai_fmt = SND_SOC_DAIFMT_BC_FC;
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct snd_soc_dai *codec_dai = snd_soc_rtd_to_codec(rtd, 0);
	struct sm8250_snd_data *data = snd_soc_card_get_drvdata(rtd->card);

	switch (cpu_dai->id) {
	case PRIMARY_MI2S_RX:
		codec_dai_fmt |= SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_I2S;
		snd_soc_dai_set_sysclk(cpu_dai,
			Q6AFE_LPASS_CLK_ID_PRI_MI2S_IBIT,
			MI2S_BCLK_RATE, SNDRV_PCM_STREAM_PLAYBACK);
		snd_soc_dai_set_fmt(cpu_dai, fmt);
		snd_soc_dai_set_fmt(codec_dai, codec_dai_fmt);
		break;
	case SECONDARY_MI2S_RX:
		codec_dai_fmt |= SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_I2S;
		snd_soc_dai_set_sysclk(cpu_dai,
			Q6AFE_LPASS_CLK_ID_SEC_MI2S_IBIT,
			MI2S_BCLK_RATE, SNDRV_PCM_STREAM_PLAYBACK);
		snd_soc_dai_set_fmt(cpu_dai, fmt);
		snd_soc_dai_set_fmt(codec_dai, codec_dai_fmt);
		break;
	case TERTIARY_MI2S_RX:
		codec_dai_fmt |= SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_I2S;
		snd_soc_dai_set_sysclk(cpu_dai,
			Q6AFE_LPASS_CLK_ID_TER_MI2S_IBIT,
			MI2S_BCLK_RATE, SNDRV_PCM_STREAM_PLAYBACK);
		snd_soc_dai_set_fmt(cpu_dai, fmt);
		snd_soc_dai_set_fmt(codec_dai, codec_dai_fmt);
		break;
	case TERTIARY_MI2S_TX:
		/* Internal codec capture (msm8953 pm8953 WCD via TERT_MI2S_TX). */
		/*
		 * Route tertiary MI2S WS/SCLK: set TER WS slave select
		 * (BIT(21)) + TLMM SCLK enable (BIT(1)) in the mic iomux
		 * register, mirroring upstream apq8016_sbc.c
		 * apq8016_dai_init() MI2S_TERTIARY (the driver the
		 * msm8953-qdsp6-sndcard community port uses), which the
		 * sm8250 machine driver otherwise never programs -- only
		 * the quin iomux was wired up here. Without it the
		 * LPASS<->digital-codec WS/BCLK framing is wrong and
		 * capture is loud structured garbage on every ADC path.
		 * Bit is sticky: intentionally not cleared on shutdown.
		 */
		if (data->mic_iomux)
			writel(readl(data->mic_iomux) | BIT(21) | BIT(1),
			       data->mic_iomux);
		else
			dev_warn_once(rtd->card->dev,
				    "no mic-iomux reg on sound node, TERTIARY MI2S WS/SCLK not routed\n");
		codec_dai_fmt |= SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_I2S;
		snd_soc_dai_set_sysclk(cpu_dai,
			Q6AFE_LPASS_CLK_ID_TER_MI2S_IBIT,
			MI2S_BCLK_RATE, SNDRV_PCM_STREAM_CAPTURE);
		snd_soc_dai_set_fmt(cpu_dai, fmt);
		snd_soc_dai_set_fmt(codec_dai, codec_dai_fmt);
		break;
	case QUINARY_MI2S_RX:
		codec_dai_fmt |= SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_I2S;
		/*
		 * Route Quinary MI2S to TLMM (msm8953/tissot: GPIO88/91/92/93).
		 * Mirrors apq8016_dai_init() MI2S_QUINARY in apq8016_sbc.c
		 * (msm8953-mainline) and EVX msm_quin_mi2s_snd_startup().
		 * Bit is sticky: intentionally not cleared on shutdown.
		 */
		if (data->quin_iomux)
			writel(readl(data->quin_iomux) | BIT(0), data->quin_iomux);
		else
			dev_warn_once(rtd->card->dev,
				    "no quin-iomux reg on sound node, QUINARY MI2S not routed to TLMM\n");
		if (data->speaker_pa_gpio)
			gpiod_set_value_cansleep(data->speaker_pa_gpio, 1);
		snd_soc_dai_set_sysclk(cpu_dai,
			Q6AFE_LPASS_CLK_ID_QUI_MI2S_IBIT,
			MI2S_BCLK_RATE, SNDRV_PCM_STREAM_PLAYBACK);
		snd_soc_dai_set_fmt(cpu_dai, fmt);
		snd_soc_dai_set_fmt(codec_dai, codec_dai_fmt);
		break;
	case LPI_MI2S_RX_0:
		codec_dai_fmt |= SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_I2S;
		snd_soc_dai_set_sysclk(cpu_dai,
			Q6AFE_LPASS_CLK_ID_INT0_MI2S_IBIT,
			MI2S_BCLK_RATE, SNDRV_PCM_STREAM_PLAYBACK);
		snd_soc_dai_set_fmt(cpu_dai, fmt);
		snd_soc_dai_set_fmt(codec_dai, codec_dai_fmt);
		break;
	case LPI_MI2S_TX_3:
		codec_dai_fmt |= SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_I2S;
		snd_soc_dai_set_sysclk(cpu_dai,
			Q6AFE_LPASS_CLK_ID_INT3_MI2S_IBIT,
			MI2S_BCLK_RATE, SNDRV_PCM_STREAM_CAPTURE);
		snd_soc_dai_set_fmt(cpu_dai, fmt);
		snd_soc_dai_set_fmt(codec_dai, codec_dai_fmt);
		break;
	default:
		break;
	}

	return qcom_snd_sdw_startup(substream);
}

static void sm8250_snd_shutdown(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct sm8250_snd_data *data = snd_soc_card_get_drvdata(rtd->card);

	if (cpu_dai->id == QUINARY_MI2S_RX && data->speaker_pa_gpio)
		gpiod_set_value_cansleep(data->speaker_pa_gpio, 0);

	qcom_snd_sdw_shutdown(substream);
}

static int sm8250_snd_prepare(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct sm8250_snd_data *data = snd_soc_card_get_drvdata(rtd->card);

	return qcom_snd_sdw_prepare(substream, &data->stream_prepared[cpu_dai->id]);
}

static int sm8250_snd_hw_free(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct sm8250_snd_data *data = snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);

	return qcom_snd_sdw_hw_free(substream, &data->stream_prepared[cpu_dai->id]);
}

static int sm8250_tdm_clk_id(unsigned int dai_id)
{
	switch (dai_id) {
	case PRIMARY_TDM_RX_0 ... PRIMARY_TDM_TX_7:
		return Q6AFE_LPASS_CLK_ID_PRI_TDM_IBIT;
	case SECONDARY_TDM_RX_0 ... SECONDARY_TDM_TX_7:
		return Q6AFE_LPASS_CLK_ID_SEC_TDM_IBIT;
	case TERTIARY_TDM_RX_0 ... TERTIARY_TDM_TX_7:
		return Q6AFE_LPASS_CLK_ID_TER_TDM_IBIT;
	case QUATERNARY_TDM_RX_0 ... QUATERNARY_TDM_TX_7:
		return Q6AFE_LPASS_CLK_ID_QUAD_TDM_IBIT;
	case QUINARY_TDM_RX_0 ... QUINARY_TDM_TX_7:
		return Q6AFE_LPASS_CLK_ID_QUIN_TDM_IBIT;
	default:
		return -EINVAL;
	}
}

static int sm8250_tdm_hw_params(struct snd_pcm_substream *substream,
				struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct snd_soc_dai *codec_dai;
	struct qcom_snd_tdm_slot_cfg cpu_cfg;
	struct qcom_snd_tdm_slot_cfg codec_cfg;
	unsigned int slots[8];
	unsigned int channels;
	int clk_id, bclk_freq, ret, i;

	ret = qcom_snd_get_dai_tdm_slots(rtd, &cpu_cfg, &codec_cfg);
	if (ret)
		return ret == -ENOENT ? 0 : ret;

	if (!cpu_cfg.slots || cpu_cfg.slot_width < 16 || (cpu_cfg.slot_width % 8))
		return -EINVAL;

	bclk_freq = snd_soc_tdm_params_to_bclk(params, cpu_cfg.slot_width,
					       cpu_cfg.slots, 1);
	if (bclk_freq <= 0)
		return -EINVAL;

	clk_id = sm8250_tdm_clk_id(cpu_dai->id);
	if (clk_id < 0)
		return clk_id;

	ret = snd_soc_dai_set_sysclk(cpu_dai, clk_id, bclk_freq,
				     substream->stream);
	if (ret && ret != -ENOTSUPP)
		return ret;

	ret = snd_soc_dai_set_tdm_slot(cpu_dai, cpu_cfg.tx_mask, cpu_cfg.rx_mask,
				       cpu_cfg.slots, cpu_cfg.slot_width);
	if (ret)
		return ret;

	channels = params_channels(params);
	if (!channels || channels > ARRAY_SIZE(slots))
		return -EINVAL;

	for (i = 0; i < channels; i++)
		slots[i] = i * (cpu_cfg.slot_width / 8);

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
		ret = snd_soc_dai_set_channel_map(cpu_dai, 0, NULL,
						  channels, slots);
	else
		ret = snd_soc_dai_set_channel_map(cpu_dai, channels, slots,
						  0, NULL);
	if (ret && ret != -ENOTSUPP)
		return ret;

	for_each_rtd_codec_dais(rtd, i, codec_dai) {
		unsigned int codec_slot = i;

		ret = snd_soc_dai_set_fmt(codec_dai, SND_SOC_DAIFMT_BC_FC |
					  SND_SOC_DAIFMT_NB_NF |
					  SND_SOC_DAIFMT_DSP_A);
		if (ret && ret != -ENOTSUPP)
			return ret;

		ret = snd_soc_dai_set_tdm_slot(codec_dai, codec_cfg.tx_mask,
					       codec_cfg.rx_mask,
					       codec_cfg.slots,
					       codec_cfg.slot_width);
		if (ret && ret != -ENOTSUPP)
			return ret;

		if (codec_dai->component && codec_dai->component->driver &&
		    codec_dai->component->driver->name &&
		    !strcmp(codec_dai->component->driver->name,
			    "cs35l41-codec") &&
		    codec_dai->component->driver->set_sysclk) {
			ret = snd_soc_component_set_sysclk(codec_dai->component,
							   CS35L41_CLKID_SCLK,
							   0, bclk_freq,
							   SND_SOC_CLOCK_IN);
			if (ret && ret != -ENOTSUPP)
				return ret;
		}

		ret = snd_soc_dai_set_sysclk(codec_dai, 0, bclk_freq,
					     SND_SOC_CLOCK_IN);
		if (ret && ret != -ENOTSUPP)
			return ret;

		if (codec_dai->component && codec_dai->component->name_prefix) {
			if (!strcmp(codec_dai->component->name_prefix, "Right"))
				codec_slot = 1;
			else if (!strcmp(codec_dai->component->name_prefix, "Left"))
				codec_slot = 0;
		}

		if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
			ret = snd_soc_dai_set_channel_map(codec_dai, 0, NULL,
							  1, &codec_slot);
		else
			ret = snd_soc_dai_set_channel_map(codec_dai, 1,
							  &codec_slot, 0, NULL);
		if (ret && ret != -ENOTSUPP)
			return ret;
	}

	return 0;
}

static int sm8250_snd_hw_params(struct snd_pcm_substream *substream,
				struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);

	switch (cpu_dai->id) {
	case PRIMARY_TDM_RX_0 ... QUINARY_TDM_TX_7:
		return sm8250_tdm_hw_params(substream, params);
	default:
		return 0;
	}
}

static const struct snd_soc_ops sm8250_be_ops = {
	.startup = sm8250_snd_startup,
	.shutdown = sm8250_snd_shutdown,
	.hw_params = sm8250_snd_hw_params,
	.hw_free = sm8250_snd_hw_free,
	.prepare = sm8250_snd_prepare,
};

static void sm8250_add_be_ops(struct snd_soc_card *card)
{
	struct snd_soc_dai_link *link;
	int i;

	for_each_card_prelinks(card, i, link) {
		if (link->no_pcm == 1) {
			link->init = sm8250_snd_init;
			link->exit = sm8250_snd_exit;
			link->be_hw_params_fixup = sm8250_be_hw_params_fixup;
			link->ops = &sm8250_be_ops;
		}
	}
}

static int sm8250_platform_probe(struct platform_device *pdev)
{
	struct snd_soc_card *card;
	struct sm8250_snd_data *data;
	struct device *dev = &pdev->dev;
	struct resource *res;
	int ret;

	card = devm_kzalloc(dev, sizeof(*card), GFP_KERNEL);
	if (!card)
		return -ENOMEM;

	card->owner = THIS_MODULE;
	/* Allocate the private data */
	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	card->dev = dev;
	dev_set_drvdata(dev, card);
	snd_soc_card_set_drvdata(card, data);
	ret = qcom_snd_parse_of(card);
	if (ret)
		return ret;

	/*
	 * Optional microphone MI2S routing register (msm8953, LPASS
	 * csr_gp_io_mux_mic_ctl at 0xc051000, used for TERTIARY MI2S
	 * WS/SCLK routing; see the TERTIARY_MI2S_TX case in startup).
	 * Optional so other sm8250/sdm660 boards without the reg keep
	 * probing; a present-but-unmappable reg is fatal.
	 */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "mic-iomux");
	if (res) {
		data->mic_iomux = devm_ioremap_resource(dev, res);
		if (IS_ERR(data->mic_iomux))
			return PTR_ERR(data->mic_iomux);
	}

	/*
	 * Optional Quinary MI2S routing register (msm8953, LPASS
	 * csr_gp_io_mux_quin_ctl at 0xc052000, bit0 = route to TLMM).
	 * Optional so other sm8250/sdm660 boards without the reg keep
	 * probing; a present-but-unmappable reg is fatal.
	 */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "quin-iomux");
	if (res) {
		data->quin_iomux = devm_ioremap_resource(dev, res);
		if (IS_ERR(data->quin_iomux))
			return PTR_ERR(data->quin_iomux);
	}

	/* Optional external speaker PA enable (tissot GPIO141). */
	data->speaker_pa_gpio = devm_gpiod_get_optional(dev, "speaker-enable",
							GPIOD_OUT_LOW);
	if (IS_ERR(data->speaker_pa_gpio))
		return PTR_ERR(data->speaker_pa_gpio);

	card->driver_name = of_device_get_match_data(dev);
	sm8250_add_be_ops(card);
	return devm_snd_soc_register_card(dev, card);
}

static const struct of_device_id snd_sm8250_dt_match[] = {
	{ .compatible = "fairphone,fp4-sndcard", .data = "sm7225" },
	{ .compatible = "fairphone,fp5-sndcard", .data = "qcm6490" },
	{ .compatible = "qcom,qrb2210-sndcard", .data = "qcm2290" },
	{ .compatible = "qcom,qrb4210-rb2-sndcard", .data = "sm4250" },
	{ .compatible = "qcom,qrb5165-rb5-sndcard", .data = "sm8250" },
	{ .compatible = "qcom,sdm660-sndcard", .data = "sdm660" },
	{ .compatible = "qcom,sm8250-sndcard", .data = "sm8250" },
	{}
};

MODULE_DEVICE_TABLE(of, snd_sm8250_dt_match);

static struct platform_driver snd_sm8250_driver = {
	.probe  = sm8250_platform_probe,
	.driver = {
		.name = "snd-sm8250",
		.of_match_table = snd_sm8250_dt_match,
	},
};
module_platform_driver(snd_sm8250_driver);
MODULE_AUTHOR("Srinivas Kandagatla <srinivas.kandagatla@linaro.org");
MODULE_DESCRIPTION("SM8250 ASoC Machine Driver");
MODULE_LICENSE("GPL");
