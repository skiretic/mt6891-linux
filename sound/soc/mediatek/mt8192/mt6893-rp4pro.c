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
 * DisplayPort over USB-C (SoC-internal, no pins):
 *
 *   AFE HDMI memif (Playback_HDMI, PCM device 2) -> TDM_DPTX -> DPTX codec
 *     ("mediatek,dptx-codec" = the dp_tx node, an hdmi-codec child device of
 *     the DRM DisplayPort driver), with the "DP Jack".
 *
 * This part is optional: without the property, or while that codec is not
 * registered, the card comes up without the two DisplayPort links rather
 * than deferring, so the speakers never wait for the display side.
 *
 * The AFE connection matrix (e.g. "ADDA_DL_CH1 DL1_CH1") and the codec muxes
 * are left to user space (amixer/UCM), as on other MediaTek boards.
 */

#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>

#include <sound/jack.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "../../codecs/mt6359.h"
#include "../../codecs/mt6359-accdet.h"
#include "../common/mtk-afe-platform-driver.h"
#include "../common/mtk-soc-card.h"
#include "../common/mtk-soundcard-driver.h"
#include "mt8192-afe-clk.h"
#include "mt8192-afe-common.h"
#include "mt8192-afe-gpio.h"
#include "mt8192-reg.h"

#define DRIVER_NAME	"mt6893_rp4pro"
#define CARD_NAME	"rp4pro"

enum {
	RP4PRO_JACK_HEADSET,
	RP4PRO_JACK_DP,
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

/* MT6359 MTKAIF RX phases 0..42 (as mt8192 and the vendor mt6885 card) */
#define RP4PRO_MTKAIF_NUM_PHASE		42
#define RP4PRO_MTKAIF_POLL_MAX		10000

/*
 * MTKAIF calibration, ported from mt8192_mt6359_mtkaif_calibration()
 * (mt8192-mt6359-rt1015-rt5682.c).  The vendor mt6885 card (same AFE
 * generation as MT6893) runs the same sequence with the same registers:
 * AFE_AUD_PAD_TOP 0x38/0x39, topckgen CKSYS_AUD_TOP_CFG 0x32c / _MON 0x330,
 * 0..42 phases, done bits 28-30, cycle nibbles 0-11.
 *
 * The MT6359 loops its MISO lanes back, the AP side measures the
 * synchronizer pulse for every PMIC phase, and the last phase before the
 * measured cycle count changes is kept per lane.  The ADDA capture path
 * (mtk_adda_mtkaif_cfg_event) then uses mtkaif_chosen_phase /
 * mtkaif_phase_cycle to set the RX clock inversion and lane delays;
 * without a result it warns and captures with an uncalibrated phase.
 *
 * Runs once at card bind; powers the AFE and the MTKAIF pads for a moment.
 */
static void rp4pro_mtkaif_calibration(struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_component *cmpnt_afe =
		snd_soc_rtdcom_lookup(rtd, AFE_PCM_NAME);
	struct snd_soc_component *cmpnt_codec =
		snd_soc_rtd_to_codec(rtd, 0)->component;
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(cmpnt_afe);
	struct mt8192_afe_private *afe_priv = afe->platform_priv;
	int cycle[3], prev_cycle[3] = { -1, -1, -1 };
	int chosen[3];
	unsigned int monitor = 0;
	bool calib_ok = true;
	int phase, counter, i, ret;
	int last_phase = -1;

	afe_priv->mtkaif_calibration_num_phase = RP4PRO_MTKAIF_NUM_PHASE;
	for (i = 0; i < 3; i++) {
		afe_priv->mtkaif_chosen_phase[i] = -1;
		afe_priv->mtkaif_phase_cycle[i] = 0;
	}

	ret = pm_runtime_resume_and_get(afe->dev);
	if (ret) {
		dev_warn(afe->dev,
			 "mtkaif calibration skipped: AFE resume failed (%d)\n",
			 ret);
		return;
	}

	mt8192_afe_gpio_request(afe->dev, true, MT8192_DAI_ADDA, 1);
	mt8192_afe_gpio_request(afe->dev, true, MT8192_DAI_ADDA, 0);
	mt8192_afe_gpio_request(afe->dev, true, MT8192_DAI_ADDA_CH34, 1);
	mt8192_afe_gpio_request(afe->dev, true, MT8192_DAI_ADDA_CH34, 0);

	mt6359_mtkaif_calibration_enable(cmpnt_codec);

	/* set clock protocol 2 */
	regmap_update_bits(afe->regmap, AFE_AUD_PAD_TOP, 0xff, 0x38);
	regmap_update_bits(afe->regmap, AFE_AUD_PAD_TOP, 0xff, 0x39);

	/* set test type to synchronizer pulse */
	regmap_update_bits(afe_priv->topckgen, CKSYS_AUD_TOP_CFG, 0xffff, 0x4);

	for (phase = 0; phase <= RP4PRO_MTKAIF_NUM_PHASE && calib_ok; phase++) {
		bool done[3] = { false, false, false };

		last_phase = phase;
		mt6359_set_mtkaif_calibration_phase(cmpnt_codec,
						    phase, phase, phase);

		regmap_update_bits(afe_priv->topckgen, CKSYS_AUD_TOP_CFG,
				   0x1, 0x1);

		for (i = 0; i < 3; i++)
			cycle[i] = -1;
		counter = 0;
		while (!done[0] || !done[1] || !done[2]) {
			regmap_read(afe_priv->topckgen, CKSYS_AUD_TOP_MON,
				    &monitor);
			for (i = 0; i < 3; i++) {
				done[i] = (monitor >> (28 + i)) & 0x1;
				if (done[i])
					cycle[i] = (monitor >> (4 * i)) & 0xf;
			}

			/* handle if never test done */
			if (++counter > RP4PRO_MTKAIF_POLL_MAX) {
				dev_err(afe->dev,
					"mtkaif calibration: no test done at phase %d, cycles %d/%d/%d, monitor %#x\n",
					phase, cycle[0], cycle[1], cycle[2],
					monitor);
				calib_ok = false;
				break;
			}
		}

		if (phase == 0) {
			for (i = 0; i < 3; i++)
				prev_cycle[i] = cycle[i];
		}

		for (i = 0; i < 3; i++) {
			if (cycle[i] != prev_cycle[i] &&
			    afe_priv->mtkaif_chosen_phase[i] < 0) {
				afe_priv->mtkaif_chosen_phase[i] = phase - 1;
				afe_priv->mtkaif_phase_cycle[i] = prev_cycle[i];
			}
		}

		regmap_update_bits(afe_priv->topckgen, CKSYS_AUD_TOP_CFG,
				   0x1, 0x0);

		if (afe_priv->mtkaif_chosen_phase[0] >= 0 &&
		    afe_priv->mtkaif_chosen_phase[1] >= 0 &&
		    afe_priv->mtkaif_chosen_phase[2] >= 0)
			break;
	}

	for (i = 0; i < 3; i++)
		chosen[i] = max(afe_priv->mtkaif_chosen_phase[i], 0);

	mt6359_set_mtkaif_calibration_phase(cmpnt_codec,
					    chosen[0], chosen[1], chosen[2]);

	/* disable rx fifo */
	regmap_update_bits(afe->regmap, AFE_AUD_PAD_TOP, 0xff, 0x38);

	mt6359_mtkaif_calibration_disable(cmpnt_codec);

	mt8192_afe_gpio_request(afe->dev, false, MT8192_DAI_ADDA, 1);
	mt8192_afe_gpio_request(afe->dev, false, MT8192_DAI_ADDA, 0);
	mt8192_afe_gpio_request(afe->dev, false, MT8192_DAI_ADDA_CH34, 1);
	mt8192_afe_gpio_request(afe->dev, false, MT8192_DAI_ADDA_CH34, 0);
	pm_runtime_put(afe->dev);

	/*
	 * Always logged (mt8192 uses dev_dbg): -1 = no phase found for that
	 * lane; capture then runs uncalibrated (ADDA_MTKAIF_CFG warns).
	 */
	dev_info(afe->dev,
		 "mtkaif calibration %s: chosen phase %d/%d/%d, cycle %d/%d/%d (swept 0..%d, last monitor %#x)\n",
		 calib_ok ? "done" : "FAILED",
		 afe_priv->mtkaif_chosen_phase[0],
		 afe_priv->mtkaif_chosen_phase[1],
		 afe_priv->mtkaif_chosen_phase[2],
		 afe_priv->mtkaif_phase_cycle[0],
		 afe_priv->mtkaif_phase_cycle[1],
		 afe_priv->mtkaif_phase_cycle[2],
		 last_phase, monitor);
}

static int rp4pro_mt6359_init(struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_component *cmpnt_afe =
		snd_soc_rtdcom_lookup(rtd, AFE_PCM_NAME);
	struct snd_soc_component *cmpnt_codec =
		snd_soc_rtd_to_codec(rtd, 0)->component;
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(cmpnt_afe);
	struct mt8192_afe_private *afe_priv = afe->platform_priv;

	/* Same MTKAIF protocol as mt8192/mt8195 with MT6359. */
	mt6359_set_mtkaif_protocol(cmpnt_codec,
				   MT6359_MTKAIF_PROTOCOL_2_CLK_P2);
	afe_priv->mtkaif_protocol = MTKAIF_PROTOCOL_2_CLK_P2;

	/* Aligns the PMIC->AP (MISO, capture) phase; playback is unaffected. */
	rp4pro_mtkaif_calibration(rtd);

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

/* DisplayPort: 256 fs master clock from the APLL of the rate's family */
static int rp4pro_dptx_hw_params(struct snd_pcm_substream *substream,
				 struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);

	return snd_soc_dai_set_sysclk(cpu_dai, 0, params_rate(params) * 256,
				      SND_SOC_CLOCK_OUT);
}

static const struct snd_soc_ops rp4pro_dptx_ops = {
	.hw_params = rp4pro_dptx_hw_params,
};

/* A card without the DP jack is still a card: never fail the bind here. */
static int rp4pro_dptx_codec_init(struct snd_soc_pcm_runtime *rtd)
{
	struct mtk_soc_card_data *soc_card_data =
		snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_jack *jack =
		&soc_card_data->card_data->jacks[RP4PRO_JACK_DP];
	struct snd_soc_component *cmpnt_codec =
		snd_soc_rtd_to_codec(rtd, 0)->component;
	int ret;

	ret = snd_soc_card_jack_new(rtd->card, "DP Jack", SND_JACK_AVOUT, jack);
	if (!ret)
		ret = snd_soc_component_set_jack(cmpnt_codec, jack, NULL);
	if (ret)
		dev_warn(rtd->dev, "no DP Jack (%d)\n", ret);

	return 0;
}

/*
 * Sample formats of the DisplayPort PCM, as ALSA format bits: 0x4 = S16_LE,
 * 0x40 = S24_LE, 0x400 = S32_LE.  Only S16_LE is proven on the handheld
 * (image 45); S32_LE played as static there before the HDMI memif change
 * in the AFE driver, and S24_LE has not been heard.  PipeWire opens the
 * widest format offered, so only proven formats are offered by default.
 * Read at every open; the test kit sets 0x444 to try all three.
 */
static unsigned int dp_formats = 0x4;
module_param(dp_formats, uint, 0644);
MODULE_PARM_DESC(dp_formats,
		 "DisplayPort PCM formats: 0x4 S16_LE, 0x40 S24_LE, 0x400 S32_LE (default 0x4)");

#define RP4PRO_DP_FORMATS (SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE | \
			   SNDRV_PCM_FMTBIT_S32_LE)

static int rp4pro_dp_playback_startup(struct snd_pcm_substream *substream)
{
	u64 formats = (u64)READ_ONCE(dp_formats) & RP4PRO_DP_FORMATS;
	int ret;

	ret = mtk_soundcard_startup(substream, MTK_CONSTRAINT_HDMIDP);
	if (ret)
		return ret;

	if (!formats)
		formats = SNDRV_PCM_FMTBIT_S16_LE;

	return snd_pcm_hw_constraint_mask64(substream->runtime,
					    SNDRV_PCM_HW_PARAM_FORMAT, formats);
}

static const struct snd_soc_ops rp4pro_dp_playback_ops = {
	.startup = rp4pro_dp_playback_startup,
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

SND_SOC_DAILINK_DEFS(playback_hdmi,
		     DAILINK_COMP_ARRAY(COMP_CPU("HDMI")),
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

/* BE: codec from "mediatek,dptx-codec", see rp4pro_dp_audio_setup() */
SND_SOC_DAILINK_DEFS(tdm_dptx,
		     DAILINK_COMP_ARRAY(COMP_CPU("TDM_DPTX")),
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
	{
		/*
		 * HDMI memif -> TDM_DPTX -> DisplayPort.  Third in the list
		 * so that it is PCM device 2; left out without the DP codec.
		 */
		.name = "Playback_HDMI",
		.stream_name = "Playback_HDMI",
		.trigger = { SND_SOC_DPCM_TRIGGER_PRE,
			     SND_SOC_DPCM_TRIGGER_PRE },
		.dynamic = 1,
		.playback_only = 1,
		.ops = &rp4pro_dp_playback_ops,
		SND_SOC_DAILINK_REG(playback_hdmi),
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
	{
		/* TDM transmitter -> AFE_DPTX_CON -> DPTX (SoC-internal) */
		.name = "TDM_DPTX_BE",
		.no_pcm = 1,
		.playback_only = 1,
		.init = rp4pro_dptx_codec_init,
		.ops = &rp4pro_dptx_ops,
		SND_SOC_DAILINK_REG(tdm_dptx),
	},
};

/* The same list without the two DisplayPort links */
static struct snd_soc_dai_link rp4pro_dai_links_nodp[ARRAY_SIZE(rp4pro_dai_links) - 2];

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

/*
 * DisplayPort audio is an extra, the speakers are not: decide here, before
 * the card is registered, whether its codec exists.
 *
 * The codec is a child device of the DRM DisplayPort driver, bound by
 * snd-soc-hdmi-codec.  It is named by a phandle property and not by a
 * dai-link-N node on purpose: the common code turns a missing codec of a
 * dai-link node into -EPROBE_DEFER for the whole card (no sound at all until
 * the display side is complete, which it may never be), and a link name it
 * does not know into -EINVAL.  Here a missing codec only costs the DP PCM;
 * rebinding the card (or reloading this module) once the codec is there
 * brings it back.
 */
static int rp4pro_dp_audio_setup(struct snd_soc_card *card)
{
	struct device *dev = card->dev;
	struct of_phandle_args args = { };
	struct snd_soc_dai_link *link;
	const char *why;
	int i, n = 0, ret;

	/*
	 * No card without the AFE (the registration would defer for DL1 just
	 * the same); waiting for it here gives the TDM_DPTX test a meaning.
	 */
	if (!snd_soc_find_dai_with_mutex(playback1_cpus))
		return dev_err_probe(dev, -EPROBE_DEFER, "waiting for the AFE\n");

	args.np = of_parse_phandle(dev->of_node, "mediatek,dptx-codec", 0);
	if (!args.np) {
		why = "no mediatek,dptx-codec property";
	} else if (!snd_soc_find_dai_with_mutex(tdm_dptx_cpus)) {
		/* an AFE module without it would defer the card for good */
		of_node_put(args.np);
		why = "the AFE driver has no TDM_DPTX DAI";
	} else {
		ret = snd_soc_get_dlc(&args, &tdm_dptx_codecs[0]);
		if (!ret)	/* node reference: clean_card_reference() */
			return 0;
		of_node_put(args.np);
		why = ret == -EPROBE_DEFER ?
		      "its codec is not registered (DP driver, snd-soc-hdmi-codec)" :
		      "codec lookup failed";
	}

	dev_warn(dev, "no DisplayPort PCM: %s\n", why);

	for_each_card_prelinks(card, i, link) {
		if (link->cpus == playback_hdmi_cpus ||
		    link->cpus == tdm_dptx_cpus)
			continue;
		if (n == ARRAY_SIZE(rp4pro_dai_links_nodp))
			return -EINVAL;
		rp4pro_dai_links_nodp[n++] = *link;
	}
	card->dai_link = rp4pro_dai_links_nodp;
	card->num_links = n;

	return 0;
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

	ret = rp4pro_dp_audio_setup(card);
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
/*
 * DisplayPort: stereo, 48 kHz family (APLL2); the sink's ELD narrows the
 * rates further.  Stock runs the link at 192 kHz.
 */
static const unsigned int rp4pro_pcm_dp_channels[] = { 2 };
static const unsigned int rp4pro_pcm_dp_rates[] = { 48000, 96000, 192000 };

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
	[MTK_CONSTRAINT_HDMIDP] = {
		.channels = &(const struct snd_pcm_hw_constraint_list) {
			.list = rp4pro_pcm_dp_channels,
			.count = ARRAY_SIZE(rp4pro_pcm_dp_channels),
		},
		.rates = &(const struct snd_pcm_hw_constraint_list) {
			.list = rp4pro_pcm_dp_rates,
			.count = ARRAY_SIZE(rp4pro_pcm_dp_rates),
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
/* the DisplayPort codec's driver; without it the card has no DP PCM */
MODULE_SOFTDEP("pre: snd-soc-hdmi-codec");

/*
 * The card is static: a bind that left DisplayPort out replaced its link
 * list.  Start every bind from the full list again.
 */
static int rp4pro_probe(struct platform_device *pdev)
{
	rp4pro_card.dai_link = rp4pro_dai_links;
	rp4pro_card.num_links = ARRAY_SIZE(rp4pro_dai_links);

	return mtk_soundcard_common_probe(pdev);
}

static struct platform_driver rp4pro_driver = {
	.probe = rp4pro_probe,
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
