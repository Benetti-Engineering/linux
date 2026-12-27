// SPDX-License-Identifier: GPL-2.0
/*
 * Bouffalo Lab BL808 AES accelerator driver
 *
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 *
 * The counter of the CTR mode has 32 bits only, so a request is split where
 * they wrap. The initialization vector is written again for every part.
 */

#include <crypto/aes.h>
#include <crypto/engine.h>
#include <crypto/internal/skcipher.h>
#include <crypto/scatterwalk.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/bottom_half.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#define BL808_AES_CTRL			0x00
#define  BL808_AES_LEN			GENMASK(31, 16)	/* in blocks */
#define  BL808_AES_BLOCK_MODE		GENMASK(13, 12)
#define   BL808_AES_ECB			0
#define   BL808_AES_CTR			1
#define   BL808_AES_CBC			2
#define  BL808_AES_INT_MASK		BIT(11)
#define  BL808_AES_INT_CLR		BIT(9)
#define  BL808_AES_DEC			BIT(5)
#define  BL808_AES_KEY_MODE		GENMASK(4, 3)
#define   BL808_AES_KEY_128		0
#define   BL808_AES_KEY_256		1
#define   BL808_AES_KEY_192		2
#define  BL808_AES_EN			BIT(2)
#define  BL808_AES_TRIG			BIT(1)
#define  BL808_AES_BUSY			BIT(0)
#define BL808_AES_SRC			0x04
#define BL808_AES_DST			0x08
#define BL808_AES_IV(n)			(0x10 + (n) * 4)
#define BL808_AES_KEY(n)		(0x20 + (n) * 4)
#define BL808_AES_ENDIAN		0x48
#define  BL808_AES_BIG_ENDIAN		GENMASK(4, 0)	/* all, 32-bit counter */

#define BL808_AES_MAX_LEN		SZ_64K
#define BL808_AES_TIMEOUT_US		100000

struct bl808_aes {
	struct device *dev;
	void __iomem *base;
	struct crypto_engine *engine;
	void *bounce;		/* a page, for what the DMA can't access */
};

struct bl808_aes_alg {
	struct bl808_aes *aes;
	u32 mode;
	struct skcipher_engine_alg alg;
};

struct bl808_aes_ctx {
	u32 key[AES_MAX_KEY_SIZE / 4];
	unsigned int keylen;
};

struct bl808_aes_reqctx {
	bool decrypt;
};

struct bl808_aes_pos {
	struct scatterlist *sg;
	unsigned int offset;
};

static struct bl808_aes_alg *bl808_aes_get_alg(struct crypto_skcipher *tfm)
{
	return container_of(crypto_skcipher_alg(tfm), struct bl808_aes_alg,
			    alg.base);
}

static void bl808_aes_write_key(struct bl808_aes *aes,
				const struct bl808_aes_ctx *ctx)
{
	unsigned int i;

	for (i = 0; i < ctx->keylen / 4; i++)
		writel(ctx->key[i], aes->base + BL808_AES_KEY(i));
}

static void bl808_aes_clear_key(struct bl808_aes *aes)
{
	unsigned int i;

	for (i = 0; i < AES_MAX_KEY_SIZE / 4; i++)
		writel(0, aes->base + BL808_AES_KEY(i));
}

static int bl808_aes_start(struct bl808_aes *aes, u32 ctrl, const u8 *iv,
			   dma_addr_t src, dma_addr_t dst, unsigned int len)
{
	unsigned int i;
	u32 val;
	int ret;

	ctrl |= FIELD_PREP(BL808_AES_LEN, len / AES_BLOCK_SIZE);

	writel(ctrl | BL808_AES_INT_CLR, aes->base + BL808_AES_CTRL);
	for (i = 0; i < AES_BLOCK_SIZE / 4; i++)
		writel(get_unaligned_le32(iv + i * 4), aes->base + BL808_AES_IV(i));
	writel(lower_32_bits(src), aes->base + BL808_AES_SRC);
	writel(lower_32_bits(dst), aes->base + BL808_AES_DST);
	writel(ctrl | BL808_AES_TRIG, aes->base + BL808_AES_CTRL);

	/* Busy is set one clock cycle after the trigger */
	udelay(1);

	ret = readl_poll_timeout(aes->base + BL808_AES_CTRL, val,
				 !(val & BL808_AES_BUSY), 5,
				 BL808_AES_TIMEOUT_US);
	if (ret) {
		dev_err(aes->dev, "timeout\n");
		writel(BL808_AES_INT_MASK, aes->base + BL808_AES_CTRL);
	}

	return ret;
}

static int bl808_aes_dma(struct bl808_aes *aes, u32 ctrl, const u8 *iv,
			 struct page *src_page, unsigned int src_offset,
			 struct page *dst_page, unsigned int dst_offset,
			 unsigned int len)
{
	bool in_place = src_page == dst_page && src_offset == dst_offset;
	enum dma_data_direction dir = in_place ? DMA_BIDIRECTIONAL : DMA_TO_DEVICE;
	dma_addr_t src, dst;
	int ret;

	src = dma_map_page(aes->dev, src_page, src_offset, len, dir);
	if (dma_mapping_error(aes->dev, src))
		return -ENOMEM;

	dst = src;
	if (!in_place) {
		dst = dma_map_page(aes->dev, dst_page, dst_offset, len,
				   DMA_FROM_DEVICE);
		if (dma_mapping_error(aes->dev, dst)) {
			ret = -ENOMEM;
			goto unmap_src;
		}
	}

	ret = bl808_aes_start(aes, ctrl, iv, src, dst, len);

	if (!in_place)
		dma_unmap_page(aes->dev, dst, len, DMA_FROM_DEVICE);
unmap_src:
	dma_unmap_page(aes->dev, src, len, dir);

	return ret;
}

/* Whether the DMA can access the buffers without sharing any cache line */
static bool bl808_aes_sg_aligned(struct scatterlist *sg, unsigned int len)
{
	unsigned int align = max(dma_get_cache_alignment(), AES_BLOCK_SIZE);

	for (; sg && len; sg = sg_next(sg)) {
		unsigned int n = min(len, sg->length);

		if (!IS_ALIGNED(sg->offset | n, align))
			return false;
		len -= n;
	}

	return !len;
}

static unsigned int bl808_aes_pos_left(struct bl808_aes_pos *pos)
{
	while (pos->offset == pos->sg->length) {
		pos->sg = sg_next(pos->sg);
		pos->offset = 0;
	}

	return pos->sg->length - pos->offset;
}

static void bl808_aes_ctr_add(u8 *iv, unsigned int blocks)
{
	u64 low = get_unaligned_be64(iv + 8) + blocks;

	put_unaligned_be64(low, iv + 8);
	if (low < blocks)
		put_unaligned_be64(get_unaligned_be64(iv) + 1, iv);
}

static int bl808_aes_crypt(struct bl808_aes *aes, struct skcipher_request *req)
{
	struct crypto_skcipher *tfm = crypto_skcipher_reqtfm(req);
	struct bl808_aes_reqctx *rctx = skcipher_request_ctx(req);
	struct bl808_aes_ctx *ctx = crypto_skcipher_ctx(tfm);
	struct bl808_aes_pos src = { .sg = req->src }, dst = { .sg = req->dst };
	u32 mode = bl808_aes_get_alg(tfm)->mode;
	u8 iv[AES_BLOCK_SIZE] = {}, last[AES_BLOCK_SIZE];
	unsigned int done, len, dma_len;
	bool direct;
	u32 ctrl;
	int ret;

	ctrl = BL808_AES_EN | BL808_AES_INT_MASK |
	       FIELD_PREP(BL808_AES_BLOCK_MODE, mode);
	if (ctx->keylen == AES_KEYSIZE_256)
		ctrl |= FIELD_PREP(BL808_AES_KEY_MODE, BL808_AES_KEY_256);
	else if (ctx->keylen == AES_KEYSIZE_192)
		ctrl |= FIELD_PREP(BL808_AES_KEY_MODE, BL808_AES_KEY_192);
	else
		ctrl |= FIELD_PREP(BL808_AES_KEY_MODE, BL808_AES_KEY_128);
	/* CTR always encrypts the counter */
	if (rctx->decrypt && mode != BL808_AES_CTR)
		ctrl |= BL808_AES_DEC;

	if (mode != BL808_AES_ECB)
		memcpy(iv, req->iv, AES_BLOCK_SIZE);

	direct = bl808_aes_sg_aligned(req->src, req->cryptlen) &&
		 bl808_aes_sg_aligned(req->dst, req->cryptlen);

	writel(BL808_AES_BIG_ENDIAN, aes->base + BL808_AES_ENDIAN);
	bl808_aes_write_key(aes, ctx);

	for (done = 0; done < req->cryptlen; done += len) {
		len = req->cryptlen - done;
		if (direct)
			len = min3(len, bl808_aes_pos_left(&src),
				   bl808_aes_pos_left(&dst));
		len = min(len, direct ? BL808_AES_MAX_LEN : PAGE_SIZE);
		if (mode == BL808_AES_CTR)
			len = min_t(u64, len, (BIT_ULL(32) -
				    get_unaligned_be32(iv + 12)) * AES_BLOCK_SIZE);
		dma_len = round_up(len, AES_BLOCK_SIZE);

		/* The source may be overwritten */
		if (mode == BL808_AES_CBC && rctx->decrypt)
			memcpy_from_sglist(last, req->src,
					   done + len - AES_BLOCK_SIZE,
					   AES_BLOCK_SIZE);

		if (direct) {
			ret = bl808_aes_dma(aes, ctrl, iv,
					    sg_page(src.sg),
					    src.sg->offset + src.offset,
					    sg_page(dst.sg),
					    dst.sg->offset + dst.offset, len);
			src.offset += len;
			dst.offset += len;
		} else {
			struct page *page = virt_to_page(aes->bounce);

			memcpy_from_sglist(aes->bounce, req->src, done, len);
			memset(aes->bounce + len, 0, dma_len - len);
			ret = bl808_aes_dma(aes, ctrl, iv, page, 0, page, 0,
					    dma_len);
			if (!ret)
				memcpy_to_sglist(req->dst, done, aes->bounce, len);
		}
		if (ret)
			break;

		if (mode == BL808_AES_CTR)
			bl808_aes_ctr_add(iv, dma_len / AES_BLOCK_SIZE);
		else if (mode == BL808_AES_CBC && rctx->decrypt)
			memcpy(iv, last, AES_BLOCK_SIZE);
		else if (mode == BL808_AES_CBC)
			memcpy_from_sglist(iv, req->dst,
					   done + len - AES_BLOCK_SIZE,
					   AES_BLOCK_SIZE);
	}

	bl808_aes_clear_key(aes);
	if (!direct)
		memzero_explicit(aes->bounce, PAGE_SIZE);
	if (!ret && mode != BL808_AES_ECB)
		memcpy(req->iv, iv, AES_BLOCK_SIZE);

	return ret;
}

static int bl808_aes_do_one(struct crypto_engine *engine, void *areq)
{
	struct skcipher_request *req = skcipher_request_cast(areq);
	struct crypto_skcipher *tfm = crypto_skcipher_reqtfm(req);
	int ret;

	ret = bl808_aes_crypt(bl808_aes_get_alg(tfm)->aes, req);

	local_bh_disable();
	crypto_finalize_skcipher_request(engine, req, ret);
	local_bh_enable();

	return 0;
}

static int bl808_aes_queue(struct skcipher_request *req, bool decrypt)
{
	struct crypto_skcipher *tfm = crypto_skcipher_reqtfm(req);
	struct bl808_aes_reqctx *rctx = skcipher_request_ctx(req);
	struct bl808_aes_alg *alg = bl808_aes_get_alg(tfm);

	if (!req->cryptlen)
		return 0;
	if (alg->mode != BL808_AES_CTR &&
	    !IS_ALIGNED(req->cryptlen, AES_BLOCK_SIZE))
		return -EINVAL;

	rctx->decrypt = decrypt;

	return crypto_transfer_skcipher_request_to_engine(alg->aes->engine, req);
}

static int bl808_aes_encrypt(struct skcipher_request *req)
{
	return bl808_aes_queue(req, false);
}

static int bl808_aes_decrypt(struct skcipher_request *req)
{
	return bl808_aes_queue(req, true);
}

static int bl808_aes_setkey(struct crypto_skcipher *tfm, const u8 *key,
			    unsigned int keylen)
{
	struct bl808_aes_ctx *ctx = crypto_skcipher_ctx(tfm);
	unsigned int i;
	int ret;

	ret = aes_check_keylen(keylen);
	if (ret)
		return ret;

	for (i = 0; i < keylen / 4; i++)
		ctx->key[i] = get_unaligned_le32(key + i * 4);
	ctx->keylen = keylen;

	return 0;
}

static int bl808_aes_init_tfm(struct crypto_skcipher *tfm)
{
	crypto_skcipher_set_reqsize(tfm, sizeof(struct bl808_aes_reqctx));

	return 0;
}

#define BL808_AES_ALG(_name, _mode, _blocksize, _ivsize) {		\
	.mode = _mode,							\
	.alg.base = {							\
		.base.cra_name = #_name "(aes)",			\
		.base.cra_driver_name = #_name "-aes-bl808",		\
		.base.cra_priority = 200,				\
		.base.cra_flags = CRYPTO_ALG_ASYNC |			\
				  CRYPTO_ALG_KERN_DRIVER_ONLY,		\
		.base.cra_blocksize = _blocksize,			\
		.base.cra_ctxsize = sizeof(struct bl808_aes_ctx),	\
		.base.cra_module = THIS_MODULE,				\
		.init = bl808_aes_init_tfm,				\
		.setkey = bl808_aes_setkey,				\
		.encrypt = bl808_aes_encrypt,				\
		.decrypt = bl808_aes_decrypt,				\
		.min_keysize = AES_MIN_KEY_SIZE,			\
		.max_keysize = AES_MAX_KEY_SIZE,			\
		.ivsize = _ivsize,					\
		.chunksize = AES_BLOCK_SIZE,				\
	},								\
	.alg.op.do_one_request = bl808_aes_do_one,			\
}

static const struct bl808_aes_alg bl808_aes_algs[] = {
	BL808_AES_ALG(ecb, BL808_AES_ECB, AES_BLOCK_SIZE, 0),
	BL808_AES_ALG(cbc, BL808_AES_CBC, AES_BLOCK_SIZE, AES_BLOCK_SIZE),
	BL808_AES_ALG(ctr, BL808_AES_CTR, 1, AES_BLOCK_SIZE),
};

static void bl808_aes_engine_exit(void *engine)
{
	crypto_engine_exit(engine);
}

static void bl808_aes_unregister(void *alg)
{
	crypto_engine_unregister_skcipher(alg);
}

static int bl808_aes_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct bl808_aes_alg *algs;
	struct bl808_aes *aes;
	struct clk *clk;
	unsigned int i;
	int ret;

	aes = devm_kzalloc(dev, sizeof(*aes), GFP_KERNEL);
	if (!aes)
		return -ENOMEM;

	aes->dev = dev;
	aes->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(aes->base))
		return PTR_ERR(aes->base);

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get clock\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return dev_err_probe(dev, ret, "failed to set the DMA mask\n");

	aes->bounce = (void *)devm_get_free_pages(dev, GFP_KERNEL, 0);
	if (!aes->bounce)
		return -ENOMEM;

	/* The algorithms are changed by the registration */
	algs = devm_kmemdup(dev, bl808_aes_algs, sizeof(bl808_aes_algs),
			    GFP_KERNEL);
	if (!algs)
		return -ENOMEM;

	aes->engine = crypto_engine_alloc_init(dev, false);
	if (!aes->engine)
		return -ENOMEM;

	ret = devm_add_action_or_reset(dev, bl808_aes_engine_exit, aes->engine);
	if (ret)
		return ret;

	ret = crypto_engine_start(aes->engine);
	if (ret)
		return dev_err_probe(dev, ret, "failed to start the engine\n");

	for (i = 0; i < ARRAY_SIZE(bl808_aes_algs); i++) {
		algs[i].aes = aes;
		ret = crypto_engine_register_skcipher(&algs[i].alg);
		if (ret)
			return dev_err_probe(dev, ret, "failed to register %s\n",
					     algs[i].alg.base.base.cra_name);

		ret = devm_add_action_or_reset(dev, bl808_aes_unregister,
					       &algs[i].alg);
		if (ret)
			return ret;
	}

	return 0;
}

static const struct of_device_id bl808_aes_of_match[] = {
	{ .compatible = "bflb,bl808-aes" },
	{ }
};
MODULE_DEVICE_TABLE(of, bl808_aes_of_match);

static struct platform_driver bl808_aes_driver = {
	.probe = bl808_aes_probe,
	.driver = {
		.name = "bl808-aes",
		.of_match_table = bl808_aes_of_match,
		/* The algorithms can't be removed while in use */
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(bl808_aes_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Bouffalo Lab BL808 AES accelerator driver");
MODULE_LICENSE("GPL");
