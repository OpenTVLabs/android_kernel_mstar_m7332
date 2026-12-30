// SPDX-License-Identifier: GPL-2.0
/*
 * Experimental MT5870-family TV hardware RNG driver.
 *
 * The stock FG95 device tree identifies a dedicated 0x20-byte register
 * region. The stock ARM32 driver uses a word trigger at offset 0x0c
 * followed by a word read at offset 0x08. No ready bit, timeout protocol
 * or independently validated entropy estimate is available.
 *
 * Do not enable by default or claim hardware entropy qualification.
 */

#include <linux/device.h>
#include <linux/err.h>
#include <linux/hw_random.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/string.h>

#define MTK_AES_RNG_DATA	0x08
#define MTK_AES_RNG_TRIGGER	0x0c
#define MTK_AES_RNG_START	1

struct mtk_aes_rng {
	void __iomem *base;
	struct hwrng rng;
};

static int mtk_aes_rng_read(struct hwrng *rng, void *buf, size_t max,
			   bool wait)
{
	struct mtk_aes_rng *priv = container_of(rng, struct mtk_aes_rng, rng);
	size_t count = min_t(size_t, max, INT_MAX) & ~(sizeof(u32) - 1);
	size_t done;
	u8 *dst = buf;
	u32 word;

	if (!count)
		return wait ? -EIO : 0;

	/* The HWRNG core serializes reads. Use ordered MMIO accesses. */
	for (done = 0; done < count; done += sizeof(word)) {
		writel(MTK_AES_RNG_START, priv->base + MTK_AES_RNG_TRIGGER);
		word = readl(priv->base + MTK_AES_RNG_DATA);
		memcpy(dst + done, &word, sizeof(word));
	}

	return done;
}

static int mtk_aes_rng_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_aes_rng *priv;
	struct resource *res;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || resource_size(res) < MTK_AES_RNG_TRIGGER + sizeof(u32))
		return -EINVAL;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->base = devm_ioremap_resource(dev, res);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	priv->rng.name = dev_name(dev);
	priv->rng.read = mtk_aes_rng_read;
	/* Unlike the stock 900/1024 setting, do not claim entropy quality. */
	priv->rng.quality = 0;

	return devm_hwrng_register(dev, &priv->rng);
}

static const struct of_device_id mtk_aes_rng_match[] = {
	{ .compatible = "mediatek-aes,mt5870-rng" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_aes_rng_match);

static struct platform_driver mtk_aes_rng_driver = {
	.probe = mtk_aes_rng_probe,
	.driver = {
		.name = "mtk-aes-rng",
		.of_match_table = mtk_aes_rng_match,
	},
};
module_platform_driver(mtk_aes_rng_driver);

MODULE_DESCRIPTION("Experimental MediaTek MT5870 TV hardware RNG");
MODULE_LICENSE("GPL");
