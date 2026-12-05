// SPDX-License-Identifier: GPL-2.0
/*
 * mt6893-rp4pro.c -- Retroid Pocket 4 Pro (MT6893) sound card.
 *
 * Everything on this board is analog behind the MT6359 PMIC codec; the AFE
 * talks to the PMIC over MTKAIF only, no I2S amplifier is involved:
 *
 *   AFE DL1 -> ADDA (MTKAIF ch1/2) -> MT6359 DACL/DACR -> HP Mux -> HPL/HPR
 *     HPL/HPR -> 3.5 mm jack
 *     HPL/HPR -> 2x Awinic AW87390 (analog in, I2C control) -> speakers
 *
 * The stock HAL is built with MTK_AUDIO_SPEAKER_PATH = int_hp_buf
 * (SPK_PATH_HP): the speakers are fed from the headphone buffer, not from
 * LINEOUT L ("speaker_output" in audio_device.xml is unused on this board).
 * The AW87390s are only switched and tuned over I2C (aw87390 driver + ACF
 * profile), so they hang off the card as aux devices and are powered by
 * DAPM through the "Headphone L/R Ext Spk Amp" routes given in the device
 * tree.  The ADDA_CH34 link (MTKAIF ch3 -> DAC_3RD -> LINEOUT L) is kept
 * for completeness but drives nothing on this board.
 *
 * Capture (one analog mic, stock "builtin_Mic_SingleMic"; headset mic on AIN1):
 *
 *   AIN0 (MICBIAS0) / AIN1 (MICBIAS1) -> PGA_L -> ADC_L -> UL_SRC -> MISO0/1
 *     -> MTKAIF -> AFE ADDA UL -> UL1 memif -> Capture_1
 *
 * Headset detection is the MT6359 ACCDET block (mediatek,accdet).
 *
 * The AFE connection matrix (e.g. "ADDA_DL_CH1 DL1_CH1") and the codec muxes
 * are left to user space (amixer/UCM), as on other MediaTek boards.
 */

#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include <sound/jack.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "../../codecs/mt6359.h"
#include "../../codecs/mt6359-accdet.h"
#include "../common/mtk-afe-platform-driver.h"
#include "../common/mtk-soc-card.h"
#include "../common/mtk-soundcard-driver.h"
#include "mt8192-afe-common.h"
#include "mt8192-afe-gpio.h"
#include "mt8192-reg.h"

#define DRIVER_NAME	"mt6893_rp4pro"
#define CARD_NAME	"rp4pro"

enum {
	RP4PRO_JACK_HEADSET,
	RP4PRO_JACK_MAX,
};

/* Unplugging the headset brings the speakers back, plugging mutes them. */
static struct snd_soc_jack_pin rp4pro_jack_pins[] = {
	{
		.pin = "Headphones",
		.mask = SND_JACK_HEADPHONE,
	},
	{
		.pin = "Speakers",
		.mask = SND_JACK_HEADPHONE,
		.invert = 1,
	},
};

static const struct snd_soc_dapm_widget rp4pro_widgets[] = {
	SND_SOC_DAPM_HP("Headphones", NULL),
	SND_SOC_DAPM_SPK("Speakers", NULL),
};

static const struct snd_kcontrol_new rp4pro_controls[] = {
	SOC_DAPM_PIN_SWITCH("Headphones"),
	SOC_DAPM_PIN_SWITCH("Speakers"),
};

static int rp4pro_accdet_init(struct snd_soc_pcm_runtime *rtd)
{
	struct mtk_soc_card_data *soc_card_data =
		snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_jack *jack =
		&soc_card_data->card_data->jacks[RP4PRO_JACK_HEADSET];
	int ret;

	if (!soc_card_data->accdet)
		return 0;

	ret = snd_soc_card_jack_new_pins(rtd->card, "Headset Jack",
					 SND_JACK_HEADSET | SND_JACK_BTN_0 |
					 SND_JACK_BTN_1 | SND_JACK_BTN_2 |
					 SND_JACK_BTN_3,
					 jack, rp4pro_jack_pins,
					 ARRAY_SIZE(rp4pro_jack_pins));
	if (ret)
		return dev_err_probe(rtd->dev, ret, "Headset Jack create failed\n");

	ret = mt6359_accdet_enable_jack_detect(soc_card_data->accdet, jack);
	if (ret)
		return dev_err_probe(rtd->dev, ret, "Headset Jack enable failed\n");

	return 0;
}

static int rp4pro_mt6359_init(struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_component *cmpnt_afe =
		snd_soc_rtdcom_lookup(rtd, AFE_PCM_NAME);
	struct snd_soc_component *cmpnt_codec =
		snd_soc_rtd_to_codec(rtd, 0)->component;
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(cmpnt_afe);
	struct mt8192_afe_private *afe_priv = afe->platform_priv;

	/*
	 * Same MTKAIF protocol as mt8192/mt8195 with MT6359.  No MTKAIF
	 * calibration: it only aligns the PMIC->AP (MISO, capture) phase, and
	 * this card has no capture link yet.
	 */
	mt6359_set_mtkaif_protocol(cmpnt_codec,
				   MT6359_MTKAIF_PROTOCOL_2_CLK_P2);
	afe_priv->mtkaif_protocol = MTKAIF_PROTOCOL_2_CLK_P2;

	return rp4pro_accdet_init(rtd);
}

/*
 * chopin (same SoC, same AFE driver) found the aud_afe gate (AUDIO_TOP_CON0
 * bit 2, active-high power-down) left closed when the clock framework wrote
 * it while the shared audsys regmap was cache-only; with it closed the DL
 * memif never fetches and no period IRQ arrives (MT6891-Mainline docs,
 * chopin/linux/archive/AUDIO-HANDOFF.md).  The AFE runtime resume has been
 * fixed since; keep a check here so a regression shows up in the log instead
 * of as silence.  The register is volatile, so this reads the hardware.
 */
static int rp4pro_adda_hw_params(struct snd_pcm_substream *substream,
				 struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_component *cmpnt_afe =
		snd_soc_rtdcom_lookup(rtd, AFE_PCM_NAME);
	struct mtk_base_afe *afe;
	unsigned int val;

	if (!cmpnt_afe)
		return 0;

	afe = snd_soc_component_get_drvdata(cmpnt_afe);
	if (!regmap_read(afe->regmap, AUDIO_TOP_CON0, &val) && (val & BIT(2))) {
		dev_warn_once(rtd->dev,
			      "aud_afe gate closed (AUDIO_TOP_CON0 %#x), opening\n",
			      val);
		regmap_write_bits(afe->regmap, AUDIO_TOP_CON0, BIT(2), 0);
	}

	return 0;
}

static const struct snd_soc_ops rp4pro_adda_ops = {
	.hw_params = rp4pro_adda_hw_params,
};

/* FE */
SND_SOC_DAILINK_DEFS(playback1,
		     DAILINK_COMP_ARRAY(COMP_CPU("DL1")),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(capture1,
		     DAILINK_COMP_ARRAY(COMP_CPU("UL1")),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

/* BE: codecs come from the device tree (link-name + codec { sound-dai }) */
SND_SOC_DAILINK_DEFS(adda,
		     DAILINK_COMP_ARRAY(COMP_CPU("ADDA")),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(adda_ch34,
		     DAILINK_COMP_ARRAY(COMP_CPU("ADDA_CH34")),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

static struct snd_soc_dai_link rp4pro_dai_links[] = {
	/* Front end */
	{
		.name = "Playback_1",
		.stream_name = "Playback_1",
		.trigger = { SND_SOC_DPCM_TRIGGER_PRE,
			     SND_SOC_DPCM_TRIGGER_PRE },
		.dynamic = 1,
		.playback_only = 1,
		.ops = &mtk_soundcard_common_playback_ops,
		SND_SOC_DAILINK_REG(playback1),
	},
	{
		/* UL1 memif <- ADDA UL (MTKAIF MISO0/1 <- MT6359 ADC_L) */
		.name = "Capture_1",
		.stream_name = "Capture_1",
		.trigger = { SND_SOC_DPCM_TRIGGER_PRE,
			     SND_SOC_DPCM_TRIGGER_PRE },
		.dynamic = 1,
		.capture_only = 1,
		.ops = &mtk_soundcard_common_capture_ops,
		SND_SOC_DAILINK_REG(capture1),
	},
	/* Back ends */
	{
		/*
		 * Playback: MTKAIF ch1/2 -> AIF1 -> DACL/DACR -> HPL/HPR
		 * (jack + amps).  Capture: MT6359 AIF1 Capture (ADC_L via
		 * MISO0/1) -> MTKAIF -> ADDA UL.
		 */
		.name = "ADDA_BE",
		.no_pcm = 1,
		.ignore_suspend = 1,
		.init = rp4pro_mt6359_init,
		.ops = &rp4pro_adda_ops,
		SND_SOC_DAILINK_REG(adda),
	},
	{
		/* MTKAIF ch3/4 -> AIF2 -> DAC_3RD -> LINEOUT L (unused) */
		.name = "ADDA_CH34_BE",
		.no_pcm = 1,
		.playback_only = 1,
		.ignore_suspend = 1,
		.ops = &rp4pro_adda_ops,
		SND_SOC_DAILINK_REG(adda_ch34),
	},
};

static struct snd_soc_card rp4pro_card = {
	.name = CARD_NAME,
	.owner = THIS_MODULE,
	.dai_link = rp4pro_dai_links,
	.num_links = ARRAY_SIZE(rp4pro_dai_links),
	.dapm_widgets = rp4pro_widgets,
	.num_dapm_widgets = ARRAY_SIZE(rp4pro_widgets),
	.controls = rp4pro_controls,
	.num_controls = ARRAY_SIZE(rp4pro_controls),
};

static void rp4pro_put_aux_nodes(void *data)
{
	struct snd_soc_card *card = data;
	int i;

	for (i = 0; i < card->num_aux_devs; i++)
		of_node_put(card->aux_dev[i].dlc.of_node);
}

/* The speaker amplifiers: "aux-devs" phandles in the sound node. */
static int rp4pro_parse_aux_devs(struct snd_soc_card *card)
{
	struct device *dev = card->dev;
	struct snd_soc_aux_dev *aux;
	int i, num;

	num = of_count_phandle_with_args(dev->of_node, "aux-devs", NULL);
	if (num == -ENOENT) {
		card->num_aux_devs = 0;
		return 0;
	}
	if (num < 0)
		return dev_err_probe(dev, num, "invalid aux-devs\n");

	aux = devm_kcalloc(dev, num, sizeof(*aux), GFP_KERNEL);
	if (!aux)
		return -ENOMEM;

	for (i = 0; i < num; i++) {
		aux[i].dlc.of_node = of_parse_phandle(dev->of_node,
						      "aux-devs", i);
		if (!aux[i].dlc.of_node) {
			int bad = i;

			while (--i >= 0)
				of_node_put(aux[i].dlc.of_node);
			return dev_err_probe(dev, -EINVAL,
					     "aux-devs entry %d invalid\n", bad);
		}
	}

	card->aux_dev = aux;
	card->num_aux_devs = num;

	return devm_add_action_or_reset(dev, rp4pro_put_aux_nodes, card);
}

static int rp4pro_soc_card_probe(struct mtk_soc_card_data *soc_card_data,
				 bool legacy)
{
	struct snd_soc_card *card = soc_card_data->card_data->card;
	struct device *dev = card->dev;
	int ret;

	/* The routes (codec -> amps -> speakers) must come from DT. */
	if (legacy)
		return dev_err_probe(dev, -EINVAL,
				     "audio-routing and per-link codecs required\n");

	/*
	 * The ACCDET node is a PMIC child; its driver may bind after us.
	 * Wait for it instead of silently registering a card without a jack.
	 */
	if (of_property_present(dev->of_node, "mediatek,accdet") &&
	    !soc_card_data->accdet)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "waiting for the ACCDET component\n");

	ret = rp4pro_parse_aux_devs(card);
	if (ret)
		return ret;

	/*
	 * Named pin states for the MTKAIF pads (aud_clk_mosi_*,
	 * aud_dat_mosi_*, aud_dat_mosi_ch34_*, ...): the ADDA DAIs switch them
	 * at every stream start/stop through mt8192_afe_gpio_request().
	 */
	return mt8192_afe_gpio_init(dev);
}

static const unsigned int rp4pro_pcm_playback_channels[] = { 1, 2 };
static const unsigned int rp4pro_pcm_playback_rates[] = { 44100, 48000 };
/* One mic; 2 channels = the same mic twice (UL1_CH1/CH2 <- ADDA_UL_CH1). */
static const unsigned int rp4pro_pcm_capture_channels[] = { 1, 2 };
static const unsigned int rp4pro_pcm_capture_rates[] = { 48000 };

static const struct mtk_pcm_constraints_data rp4pro_pcm_constraints[] = {
	[MTK_CONSTRAINT_PLAYBACK] = {
		.channels = &(const struct snd_pcm_hw_constraint_list) {
			.list = rp4pro_pcm_playback_channels,
			.count = ARRAY_SIZE(rp4pro_pcm_playback_channels),
		},
		.rates = &(const struct snd_pcm_hw_constraint_list) {
			.list = rp4pro_pcm_playback_rates,
			.count = ARRAY_SIZE(rp4pro_pcm_playback_rates),
		},
	},
	[MTK_CONSTRAINT_CAPTURE] = {
		.channels = &(const struct snd_pcm_hw_constraint_list) {
			.list = rp4pro_pcm_capture_channels,
			.count = ARRAY_SIZE(rp4pro_pcm_capture_channels),
		},
		.rates = &(const struct snd_pcm_hw_constraint_list) {
			.list = rp4pro_pcm_capture_rates,
			.count = ARRAY_SIZE(rp4pro_pcm_capture_rates),
		},
	},
};

static const struct mtk_soundcard_pdata rp4pro_pdata = {
	.card_name = CARD_NAME,
	.card_data = &(struct mtk_platform_card_data) {
		.card = &rp4pro_card,
		.num_jacks = RP4PRO_JACK_MAX,
		.pcm_constraints = rp4pro_pcm_constraints,
		.num_pcm_constraints = ARRAY_SIZE(rp4pro_pcm_constraints),
	},
	.soc_probe = rp4pro_soc_card_probe,
};

static const struct of_device_id rp4pro_dt_match[] = {
	{ .compatible = "retroid,rp4pro-sound", .data = &rp4pro_pdata },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, rp4pro_dt_match);

static struct platform_driver rp4pro_driver = {
	.probe = mtk_soundcard_common_probe,
	.driver = {
		.name = DRIVER_NAME,
		.of_match_table = rp4pro_dt_match,
		/* suspend/resume open PCMs and DAPM with the system, as mt8192-mt6359 */
		.pm = &snd_soc_pm_ops,
	},
};
module_platform_driver(rp4pro_driver);

MODULE_DESCRIPTION("Retroid Pocket 4 Pro (MT6893, MT6359, AW87390) ASoC machine driver");
MODULE_LICENSE("GPL");
