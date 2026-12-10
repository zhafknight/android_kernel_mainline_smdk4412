// SPDX-License-Identifier: GPL-2.0
/*
 * ALSA SoC machine driver for Samsung Exynos4210 U1 / Q1 (GT-N7000)
 * with Yamaha MC1N2 (YMU823) audio codec.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "../codecs/mc1n2/mc1n2.h"

struct u1_mc1n2_priv {
	struct clk *mclk;
	bool mclk_enabled;
	struct mutex mclk_lock;
};

static struct u1_mc1n2_priv *g_u1_priv;

int mc1n2_set_mclk_source(bool on)
{
	struct u1_mc1n2_priv *priv = g_u1_priv;
	int ret = 0;

	if (!priv || !priv->mclk)
		return 0;

	mutex_lock(&priv->mclk_lock);
	if (on && !priv->mclk_enabled) {
		ret = clk_prepare_enable(priv->mclk);
		if (!ret)
			priv->mclk_enabled = true;
		msleep(10);
	} else if (!on && priv->mclk_enabled) {
		clk_disable_unprepare(priv->mclk);
		priv->mclk_enabled = false;
	}
	mutex_unlock(&priv->mclk_lock);

	return ret;
}
EXPORT_SYMBOL_GPL(mc1n2_set_mclk_source);

static int u1_hifi_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct snd_soc_dai *codec_dai = snd_soc_rtd_to_codec(rtd, 0);
	int ret;

	/* MC1N2 drives BCLK & LRCK (provider), Exynos I2S0 is consumer */
	ret = snd_soc_dai_set_fmt(codec_dai, SND_SOC_DAIFMT_I2S |
					     SND_SOC_DAIFMT_NB_NF |
					     SND_SOC_DAIFMT_CBP_CFP);
	if (ret < 0)
		return ret;

	ret = snd_soc_dai_set_fmt(cpu_dai, SND_SOC_DAIFMT_I2S |
					   SND_SOC_DAIFMT_NB_NF |
					   SND_SOC_DAIFMT_CBP_CFP);
	if (ret < 0)
		return ret;

	ret = snd_soc_dai_set_clkdiv(codec_dai, MC1N2_BCLK_MULT, MC1N2_LRCK_X32);
	if (ret < 0)
		return ret;

	return 0;
}

static const struct snd_soc_ops u1_hifi_ops = {
	.hw_params = u1_hifi_hw_params,
};

SND_SOC_DAILINK_DEFS(hifi,
	DAILINK_COMP_ARRAY(COMP_EMPTY()),
	DAILINK_COMP_ARRAY(COMP_CODEC(NULL, "mc1n2-da0i")),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

static struct snd_soc_dai_link u1_dai[] = {
	{
		.name = "MC1N2 AIF1",
		.stream_name = "hifiaudio",
		.ops = &u1_hifi_ops,
		SND_SOC_DAILINK_REG(hifi),
	},
};

static struct snd_soc_card u1_snd_card = {
	.name = "U1-YMU823",
	.owner = THIS_MODULE,
	.dai_link = u1_dai,
	.num_links = ARRAY_SIZE(u1_dai),
};

static int u1_mc1n2_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *cpu_np, *codec_np;
	struct u1_mc1n2_priv *priv;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	mutex_init(&priv->mclk_lock);

	priv->mclk = devm_clk_get_optional(dev, "mclk");
	if (IS_ERR(priv->mclk))
		return dev_err_probe(dev, PTR_ERR(priv->mclk),
				     "failed to get mclk\n");

	cpu_np = of_get_child_by_name(dev->of_node, "cpu");
	if (!cpu_np)
		return dev_err_probe(dev, -EINVAL, "missing 'cpu' subnode\n");

	codec_np = of_get_child_by_name(dev->of_node, "codec");
	if (!codec_np) {
		of_node_put(cpu_np);
		return dev_err_probe(dev, -EINVAL, "missing 'codec' subnode\n");
	}

	u1_dai[0].cpus->of_node = of_parse_phandle(cpu_np, "sound-dai", 0);
	u1_dai[0].platforms->of_node = u1_dai[0].cpus->of_node;
	u1_dai[0].codecs->of_node = of_parse_phandle(codec_np, "sound-dai", 0);

	of_node_put(cpu_np);
	of_node_put(codec_np);

	if (!u1_dai[0].cpus->of_node || !u1_dai[0].codecs->of_node) {
		ret = -EINVAL;
		goto err_put;
	}

	g_u1_priv = priv;
	mc1n2_set_mclk_source(true);

	u1_snd_card.dev = dev;
	ret = snd_soc_of_parse_card_name(&u1_snd_card, "model");
	if (ret < 0)
		goto err_mclk;

	ret = devm_snd_soc_register_card(dev, &u1_snd_card);
	if (ret < 0) {
		dev_err_probe(dev, ret, "failed to register U1-YMU823 card\n");
		goto err_mclk;
	}

	return 0;

err_mclk:
	mc1n2_set_mclk_source(false);
	g_u1_priv = NULL;
err_put:
	of_node_put(u1_dai[0].cpus->of_node);
	of_node_put(u1_dai[0].codecs->of_node);
	u1_dai[0].cpus->of_node = NULL;
	u1_dai[0].platforms->of_node = NULL;
	u1_dai[0].codecs->of_node = NULL;
	return ret;
}

static void u1_mc1n2_remove(struct platform_device *pdev)
{
	mc1n2_set_mclk_source(false);
	g_u1_priv = NULL;
	of_node_put(u1_dai[0].cpus->of_node);
	of_node_put(u1_dai[0].codecs->of_node);
	u1_dai[0].cpus->of_node = NULL;
	u1_dai[0].platforms->of_node = NULL;
	u1_dai[0].codecs->of_node = NULL;
}

static const struct of_device_id u1_mc1n2_of_match[] = {
	{ .compatible = "samsung,u1-mc1n2" },
	{ }
};
MODULE_DEVICE_TABLE(of, u1_mc1n2_of_match);

static struct platform_driver u1_mc1n2_driver = {
	.driver = {
		.name = "u1-mc1n2",
		.of_match_table = u1_mc1n2_of_match,
		.pm = &snd_soc_pm_ops,
	},
	.probe = u1_mc1n2_probe,
	.remove = u1_mc1n2_remove,
};
module_platform_driver(u1_mc1n2_driver);

MODULE_AUTHOR("Samsung Electronics / Mainline port");
MODULE_DESCRIPTION("ALSA SoC U1/N7000 Yamaha MC1N2 (YMU823)");
MODULE_LICENSE("GPL");
