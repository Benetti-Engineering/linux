// SPDX-License-Identifier: GPL-2.0-only
/* DC8000 Nano and BT.1120 scanout on the D-Robotics X5. */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/reset.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_damage_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modeset_helper.h>
#include <drm/drm_panel.h>
#include <drm/drm_plane_helper.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>
#include <drm/drm_vblank_helper.h>

#define X5_CTRL			0x00
#define X5_RUN			BIT(0)
#define X5_INPUT_DPI		BIT(3)
#define X5_HSYNC_HIGH		BIT(5)
#define X5_VSYNC_HIGH		BIT(6)
#define X5_BURST		0x04
#define X5_LINE_OFFSET		0x08
#define X5_WORD_OFFSET		0x0c
#define X5_BASE			0x10
#define X5_WIDTH		0x18
#define X5_HEIGHT		0x1c
#define X5_STRIDE		0x20
#define X5_ORIGIN		0x24
#define X5_HSYNC		0x28
#define X5_VSYNC		0x2c
#define X5_HTOTAL		0x30
#define X5_VTOTAL		0x34
#define X5_HACTIVE		0x38
#define X5_VACTIVE		0x3c
#define X5_HFP			0x40
#define X5_PROGRESSIVE		0x44
#define X5_FIELD_OFFSET		0x48
#define X5_PACKING		0x4c
#define X5_Y_FIRST		BIT(1)
#define X5_IRQ_ENABLE		0x50
#define X5_IRQ_STATUS		0x54
#define X5_FRAME_START		BIT(0)

#define X5_CSC			0x58

#define DC_FB_CONFIG		0x2024
#define DC_FB_ENABLE		BIT(3)
#define DC_FB_RGB565		3
#define DC_FB_ARGB8888		4
#define DC_FB_SWAP_RB		BIT(18)
#define DC_FB_ADDRESS		0x2028
#define DC_FB_STRIDE		0x202c
#define DC_FB_TILE		0x2034
#define DC_FB_ORIGIN		0x2068
#define DC_FB_SIZE		0x206c
#define DC_FB_ALPHA		0x2070
#define DC_FB_BLEND		0x2078
#define DC_BLEND_OPAQUE		0x6589
#define DC_PANEL_CONFIG		0x20e8
#define DC_DE_ENABLE		BIT(0)
#define DC_CLOCK_ENABLE		BIT(8)
#define DC_PANEL_CONTROL	0x20ec
#define DC_VALID		BIT(0)
#define DC_PANEL_FUNCTION	0x20f0
#define DC_OUTPUT_ENABLE	BIT(0)
#define DC_PANEL_WORKING	0x20f4
#define DC_START		BIT(0)
#define DC_HDISPLAY		0x2100
#define DC_HSYNC		0x2104
#define DC_VDISPLAY		0x2110
#define DC_VSYNC		0x2114
#define DC_PULSE		BIT(30)
#define DC_IRQ_STATUS		0x2138
#define DC_IRQ_ENABLE		0x213c
#define DC_VBLANK		BIT(0)
#define DC_DBI_CONFIG		0x2140
#define DC_DPI_CONFIG		0x2154
#define DC_DPI_RGB888		5
#define DC_SOFT_RESET		0x2164
#define DC_ALIGNMENT		64

#define X5_MAX_WIDTH		1920
#define X5_MAX_HEIGHT		1080

struct x5_display {
	struct drm_device drm;
	struct drm_plane primary;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct clk *pixel;
	struct clk *dc_pixel;
	void __iomem *dc;
	void __iomem *route;
	bool online;
	void __iomem *regs;
	void *pixels;
	dma_addr_t dma;
};

static struct x5_display *to_x5(struct drm_device *drm)
{
	return container_of(drm, struct x5_display, drm);
}

/* Limited-range BT.601. Each pair of pixels shares one chroma sample. */
static u32 x5_pack_pair(u32 a, u32 b)
{
	int r = (a >> 16) & 255, g = (a >> 8) & 255, bl = a & 255;
	int s = (b >> 16) & 255, t = (b >> 8) & 255, c = b & 255;
	u32 y0 = 16 + ((66 * r + 129 * g + 25 * bl + 128) >> 8);
	u32 y1 = 16 + ((66 * s + 129 * t + 25 * c + 128) >> 8);
	u32 u, v;

	r += s;
	g += t;
	bl += c;
	u = 128 + ((112 * bl - 38 * r - 74 * g + 256) >> 9);
	v = 128 + ((112 * r - 94 * g - 18 * bl + 256) >> 9);

	return y0 | (u << 8) | (y1 << 16) | (v << 24);
}

static bool x5_rgb(const struct drm_plane_state *p)
{
	return p->fb && p->fb->format->format != DRM_FORMAT_YUYV;
}

static bool x5_direct(const struct drm_plane_state *p)
{
	return p->fb && (to_x5(p->plane->dev)->dc || !x5_rgb(p));
}

static int x5_begin_access(struct drm_plane *plane, struct drm_plane_state *p)
{
	if (x5_direct(p))
		return 0;

	return drm_gem_begin_shadow_fb_access(plane, p);
}

static void x5_end_access(struct drm_plane *plane, struct drm_plane_state *p)
{
	if (!x5_direct(p))
		drm_gem_end_shadow_fb_access(plane, p);
}

static int x5_plane_check(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct drm_plane_state *p = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *c;

	if (!p->crtc)
		return 0;

	c = drm_atomic_get_new_crtc_state(state, p->crtc);
	if (!p->fb || p->crtc_w > X5_MAX_WIDTH || p->crtc_h > X5_MAX_HEIGHT)
		return -EINVAL;
	if (p->src_x || p->src_y || p->fb->pitches[0] % 4)
		return -EINVAL;

	/* Both engines read one contiguous range in the 32-bit aperture. */
	if (x5_direct(p)) {
		struct drm_gem_dma_object *obj = drm_fb_dma_get_gem_obj(p->fb, 0);
		u64 start = (u64)obj->dma_addr + p->fb->offsets[0];
		u64 size = (u64)p->fb->pitches[0] * p->crtc_h;

		if (start + size > BIT_ULL(32))
			return -EINVAL;

		if (x5_rgb(p)) {
			if (!IS_ALIGNED(start, DC_ALIGNMENT) ||
			    !IS_ALIGNED(p->fb->pitches[0], DC_ALIGNMENT) ||
			    p->fb->pitches[0] >= BIT(17))
				return -EINVAL;
		} else if (!IS_ALIGNED(start, 8) || !IS_ALIGNED(p->crtc_w, 4) ||
			   p->fb->pitches[0] != p->crtc_w * 2) {
			return -EINVAL;
		}
	}

	return drm_atomic_helper_check_plane_state(p, c, DRM_PLANE_NO_SCALING,
						   DRM_PLANE_NO_SCALING, false, false);
}

static void x5_dc_update(void __iomem *dc, struct drm_plane_state *p, dma_addr_t addr)
{
	u32 format = p->fb->format->format;
	u32 cfg = format == DRM_FORMAT_RGB565 ? DC_FB_RGB565 : DC_FB_ARGB8888;

	if (format == DRM_FORMAT_XBGR8888 || format == DRM_FORMAT_ABGR8888)
		cfg |= DC_FB_SWAP_RB;

	/* Latch address, stride and format together at the next frame. */
	writel(0, dc + DC_PANEL_CONTROL);
	writel(lower_32_bits(addr), dc + DC_FB_ADDRESS);
	writel(p->fb->pitches[0], dc + DC_FB_STRIDE);
	writel(p->crtc_w | (p->crtc_h << 16), dc + DC_FB_SIZE);
	writel(0, dc + DC_FB_ORIGIN);
	writel(0, dc + DC_FB_TILE);
	writel(0xffff, dc + DC_FB_ALPHA);
	writel(DC_BLEND_OPAQUE, dc + DC_FB_BLEND);
	writel(DC_FB_ENABLE | cfg, dc + DC_FB_CONFIG);
	writel(DC_VALID, dc + DC_PANEL_CONTROL);
}

static void x5_plane_update(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct x5_display *x5 = to_x5(plane->dev);
	struct drm_plane_state *p = plane->state;
	struct drm_shadow_plane_state *shadow = to_drm_shadow_plane_state(p);
	struct drm_atomic_helper_damage_iter iter;
	struct drm_rect clip;
	int x, y;

	if (!p->visible)
		return;

	/*
	 * Atomic helpers wait for the producer fence before updating the
	 * plane and keep the old framebuffer pinned until vblank.
	 */
	if (x5_direct(p)) {
		dma_addr_t addr = drm_fb_dma_get_gem_addr(p->fb, p, 0);

		if (x5_rgb(p))
			x5_dc_update(x5->dc, p, addr);
		else
			writel(lower_32_bits(addr), x5->regs + X5_BASE);
		return;
	}

	if (drm_gem_fb_begin_cpu_access(p->fb, DMA_FROM_DEVICE)) {
		drm_err_ratelimited(plane->dev, "Cannot read RGB framebuffer\n");
		return;
	}

	drm_atomic_helper_damage_iter_init(&iter, drm_atomic_get_old_plane_state(state, plane), p);
	drm_atomic_for_each_plane_damage(&iter, &clip) {
		for (y = clip.y1; y < clip.y2; y++) {
			size_t off = (size_t)y * p->fb->pitches[0];
			__le32 *dst = x5->pixels + y * p->crtc_w * 2;

			for (x = round_down(clip.x1, 2); x < clip.x2; x += 2) {
				__le32 pair[2];

				iosys_map_memcpy_from(pair, shadow->data, off + x * 4,
						      sizeof(pair));
				dst[x / 2] = cpu_to_le32(x5_pack_pair(le32_to_cpu(pair[0]),
								      le32_to_cpu(pair[1])));
			}
		}
	}
	drm_gem_fb_end_cpu_access(p->fb, DMA_FROM_DEVICE);
	dma_wmb();
	writel(lower_32_bits(x5->dma), x5->regs + X5_BASE);
}

static const struct drm_plane_helper_funcs x5_plane_helpers = {
	.begin_fb_access = x5_begin_access,
	.end_fb_access = x5_end_access,
	.atomic_check = x5_plane_check,
	.atomic_update = x5_plane_update,
};

static const struct drm_plane_funcs x5_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	DRM_GEM_SHADOW_PLANE_FUNCS,
};

static enum drm_mode_status x5_mode_valid(struct drm_crtc *crtc,
					  const struct drm_display_mode *m)
{
	long target = m->clock * 1000L;
	long rate;

	if (m->flags & (DRM_MODE_FLAG_INTERLACE | DRM_MODE_FLAG_DBLSCAN))
		return MODE_BAD;
	if (m->hdisplay % 4 || m->hsync_start - m->hdisplay < 4)
		return MODE_BAD_HVALUE;
	if (m->htotal >= BIT(13) || m->vtotal >= BIT(12))
		return MODE_BAD;
	if (target < 27000000 || target > 148500000)
		return MODE_CLOCK_RANGE;

	rate = clk_round_rate(to_x5(crtc->dev)->pixel, target);
	if (rate <= 0 || abs(rate - target) > target / 200)
		return MODE_NOCLOCK;

	if (to_x5(crtc->dev)->dc &&
	    clk_round_rate(to_x5(crtc->dev)->dc_pixel, target) != rate)
		return MODE_NOCLOCK;

	return MODE_OK;
}

/* The active interval is one-based and inclusive. */
static u32 x5_window(u32 start, u32 length)
{
	return start | ((start + length - 1) << 16);
}

static void x5_dc_start(struct x5_display *x5, const struct drm_display_mode *m)
{
	/* BT.601 studio swing, signed Q10 multipliers and integer offsets. */
	static const s16 matrix[] = {
		 263,  516, 100,  16,
		-152, -298, 450, 128,
		 450, -377, -73, 128,
	};
	void __iomem *dc = x5->dc;
	unsigned int i;

	/* Positive internal sync pulses, independent of the HDMI timings. */
	writel(0, dc + DC_PANEL_CONTROL);
	writel(DC_DPI_RGB888, dc + DC_DPI_CONFIG);
	writel(0, dc + DC_DBI_CONFIG);
	writel(DC_OUTPUT_ENABLE, dc + DC_PANEL_FUNCTION);
	writel(m->hdisplay | (m->htotal << 16), dc + DC_HDISPLAY);
	writel(m->vdisplay | (m->vtotal << 16), dc + DC_VDISPLAY);
	writel(DC_PULSE | m->hsync_start | (m->hsync_end << 16), dc + DC_HSYNC);
	writel(DC_PULSE | m->vsync_start | (m->vsync_end << 16), dc + DC_VSYNC);
	writel(DC_DE_ENABLE | DC_CLOCK_ENABLE, dc + DC_PANEL_CONFIG);

	for (i = 0; i < ARRAY_SIZE(matrix); i++)
		writel((u16)matrix[i], x5->regs + X5_CSC + i * 4);

	writel(X5_RUN | X5_INPUT_DPI | X5_HSYNC_HIGH | X5_VSYNC_HIGH,
	       x5->regs + X5_CTRL);
	writel(DC_VALID, dc + DC_PANEL_CONTROL);
	writel(DC_START, dc + DC_PANEL_WORKING);
}

static void x5_enable(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct x5_display *x5 = to_x5(crtc->dev);
	const struct drm_display_mode *m = &crtc->state->adjusted_mode;
	void __iomem *r = x5->regs;
	int ret;

	ret = clk_set_rate(x5->pixel, m->clock * 1000UL);
	if (ret) {
		drm_err(crtc->dev, "pixel clock setup failed: %d\n", ret);
		return;
	}

	x5->online = x5->dc && x5_rgb(x5->primary.state);
	if (x5->online) {
		ret = clk_set_rate(x5->dc_pixel, m->clock * 1000UL);
		if (ret || clk_get_rate(x5->dc_pixel) != clk_get_rate(x5->pixel)) {
			drm_err(crtc->dev, "DC and BT.1120 pixel clocks must match\n");
			return;
		}
		writel(readl(x5->route) | BIT(0), x5->route);
	} else {
		writel(readl(x5->route) & ~BIT(0), x5->route);
	}

	writel(10, r + X5_BURST);
	writel(0, r + X5_LINE_OFFSET);
	writel(0, r + X5_WORD_OFFSET);
	writel(m->hdisplay, r + X5_WIDTH);
	writel(m->vdisplay, r + X5_HEIGHT);
	writel(m->hdisplay / 4, r + X5_STRIDE);
	writel(0, r + X5_ORIGIN);
	writel(x5_window(1, m->hsync_end - m->hsync_start + 1), r + X5_HSYNC);
	writel(x5_window(1, m->vsync_end - m->vsync_start + 1), r + X5_VSYNC);
	writel(m->htotal, r + X5_HTOTAL);
	writel(m->vtotal, r + X5_VTOTAL);
	writel(x5_window(1 + m->htotal - m->hsync_start, m->hdisplay), r + X5_HACTIVE);
	writel(x5_window(1 + m->vtotal - m->vsync_start, m->vdisplay), r + X5_VACTIVE);
	writel(1, r + X5_HFP);
	writel(1, r + X5_PROGRESSIVE);
	writel(0, r + X5_FIELD_OFFSET);
	writel(X5_Y_FIRST, r + X5_PACKING);
	if (x5->online) {
		/* External sync supplies the pulse widths in DPI mode. */
		writel(1, r + X5_HSYNC);
		writel(1, r + X5_VSYNC);
		x5_dc_start(x5, m);
	} else {
		writel(X5_RUN, r + X5_CTRL);
	}
	drm_crtc_vblank_on(crtc);
}

static void x5_disable(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct x5_display *x5 = to_x5(crtc->dev);

	drm_crtc_vblank_off(crtc);
	if (x5->online) {
		writel(0, x5->dc + DC_PANEL_CONFIG);
		writel(1, x5->dc + DC_SOFT_RESET);
	}
	writel(0, x5->regs + X5_CTRL);
	/* Allow the outstanding frame read to drain before changing timing. */
	msleep(80);
}

static int x5_crtc_check(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct drm_crtc_state *c = drm_atomic_get_new_crtc_state(state, crtc);

	return c->enable ? drm_atomic_helper_check_crtc_primary_plane(c) : 0;
}

static const struct drm_crtc_helper_funcs x5_crtc_helpers = {
	.mode_valid = x5_mode_valid,
	.atomic_check = x5_crtc_check,
	.atomic_enable = x5_enable,
	.atomic_disable = x5_disable,
	.atomic_flush = drm_crtc_vblank_atomic_flush,
};

static int x5_vblank_enable(struct drm_crtc *crtc)
{
	struct x5_display *x5 = to_x5(crtc->dev);

	if (x5->online) {
		readl(x5->dc + DC_IRQ_STATUS);
		writel(DC_VBLANK, x5->dc + DC_IRQ_ENABLE);
	} else {
		writel(X5_FRAME_START, x5->regs + X5_IRQ_STATUS);
		writel(X5_FRAME_START, x5->regs + X5_IRQ_ENABLE);
	}
	return 0;
}

static void x5_vblank_disable(struct drm_crtc *crtc)
{
	struct x5_display *x5 = to_x5(crtc->dev);

	if (x5->online)
		writel(0, x5->dc + DC_IRQ_ENABLE);
	else
		writel(0, x5->regs + X5_IRQ_ENABLE);
}

static irqreturn_t x5_dc_irq(int irq, void *data)
{
	struct x5_display *x5 = data;
	u32 status = readl(x5->dc + DC_IRQ_STATUS);

	if (status & DC_VBLANK)
		drm_crtc_handle_vblank(&x5->crtc);

	return status ? IRQ_HANDLED : IRQ_NONE;
}

static irqreturn_t x5_irq(int irq, void *data)
{
	struct x5_display *x5 = data;
	u32 status = readl(x5->regs + X5_IRQ_STATUS);

	if (!status)
		return IRQ_NONE;

	writel(status, x5->regs + X5_IRQ_STATUS);
	if (status & X5_FRAME_START)
		drm_crtc_handle_vblank(&x5->crtc);

	return IRQ_HANDLED;
}

static const struct drm_crtc_funcs x5_crtc_funcs = {
	.atomic_create_state = drm_atomic_helper_crtc_create_state,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.enable_vblank = x5_vblank_enable,
	.disable_vblank = x5_vblank_disable,
};

static int x5_atomic_check(struct drm_device *drm, struct drm_atomic_commit *state)
{
	struct x5_display *x5 = to_x5(drm);
	struct drm_plane_state *old, *new;
	struct drm_crtc_state *c;

	/* Changing the pixel source also changes the timing and vblank master. */
	old = drm_atomic_get_old_plane_state(state, &x5->primary);
	new = drm_atomic_get_new_plane_state(state, &x5->primary);
	if (x5->dc && old && new && old->fb && new->fb && x5_rgb(old) != x5_rgb(new)) {
		c = drm_atomic_get_crtc_state(state, &x5->crtc);
		if (IS_ERR(c))
			return PTR_ERR(c);
		c->mode_changed = true;
	}

	return drm_atomic_helper_check(drm, state);
}

static struct drm_framebuffer *
x5_fb_create(struct drm_device *drm, struct drm_file *file, const struct drm_format_info *info,
	     const struct drm_mode_fb_cmd2 *cmd)
{
	if (to_x5(drm)->dc)
		return drm_gem_fb_create(drm, file, info, cmd);

	return drm_gem_fb_create_with_dirty(drm, file, info, cmd);
}

static const struct drm_mode_config_funcs x5_mode_funcs = {
	.fb_create = x5_fb_create,
	.atomic_check = x5_atomic_check,
	.atomic_commit = drm_atomic_helper_commit,
};

static struct drm_gem_object *
x5_import(struct drm_device *drm, struct dma_buf_attachment *attach, struct sg_table *sgt)
{
	if (to_x5(drm)->dc)
		return drm_gem_dma_prime_import_sg_table(drm, attach, sgt);

	/* Old device trees still require the software RGB converter. */
	return drm_gem_dma_prime_import_sg_table_vmap(drm, attach, sgt);
}

static int x5_dumb_create(struct drm_file *file, struct drm_device *drm,
			  struct drm_mode_create_dumb *args)
{
	u64 pitch;

	if (!to_x5(drm)->dc)
		return drm_gem_dma_dumb_create(file, drm, args);

	pitch = ALIGN(DIV_ROUND_UP((u64)args->width * args->bpp, 8), DC_ALIGNMENT);
	if (!pitch || pitch >= BIT(17))
		return -EINVAL;
	args->pitch = pitch;
	args->size = pitch * args->height;

	return drm_gem_dma_dumb_create_internal(file, drm, args);
}

DEFINE_DRM_GEM_FOPS(x5_fops);

static const struct drm_driver x5_driver = {
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.fops = &x5_fops,
	.name = "x5-bt1120",
	.desc = "D-Robotics X5 BT.1120",
	.major = 1,
	.dumb_create = x5_dumb_create,
	.gem_prime_import_sg_table = x5_import,
	DRM_FBDEV_DMA_DRIVER_OPS,
};

static int x5_dc_init(struct platform_device *pdev, struct x5_display *x5)
{
	struct device *dev = &pdev->dev;
	struct reset_control *rst;
	struct clk *clk;
	int ret;

	x5->dc = devm_platform_ioremap_resource_byname(pdev, "dc8000");
	if (IS_ERR(x5->dc))
		return PTR_ERR(x5->dc);

	clk = devm_clk_get_enabled(dev, "dc-apb");
	if (IS_ERR(clk))
		return PTR_ERR(clk);
	x5->dc_pixel = devm_clk_get_enabled(dev, "dc-pixel");
	if (IS_ERR(x5->dc_pixel))
		return PTR_ERR(x5->dc_pixel);
	clk = devm_clk_get_enabled(dev, "dc-axi");
	if (IS_ERR(clk))
		return PTR_ERR(clk);
	rst = devm_reset_control_get_exclusive_by_index(dev, 1);
	if (IS_ERR(rst))
		return PTR_ERR(rst);
	ret = reset_control_assert(rst);
	if (ret)
		return ret;
	udelay(2);
	ret = reset_control_deassert(rst);
	if (ret)
		return ret;

	writel(0, x5->dc + DC_IRQ_ENABLE);
	readl(x5->dc + DC_IRQ_STATUS);

	return 0;
}

static int x5_probe(struct platform_device *pdev)
{
	static const u32 formats[] = {
		DRM_FORMAT_XRGB8888, DRM_FORMAT_YUYV,
		DRM_FORMAT_ARGB8888, DRM_FORMAT_XBGR8888, DRM_FORMAT_ABGR8888,
		DRM_FORMAT_RGB565,
	};
	static const u64 modifiers[] = { DRM_FORMAT_MOD_LINEAR, DRM_FORMAT_MOD_INVALID };
	static const struct drm_encoder_funcs encoder_funcs = { .destroy = drm_encoder_cleanup };
	struct device *dev = &pdev->dev;
	struct reset_control *rst;
	struct drm_bridge *bridge;
	struct x5_display *x5;
	struct drm_device *drm;
	struct clk *clk;
	unsigned int num_formats = 2;
	int ret, irq;

	bridge = devm_drm_of_get_bridge(dev, dev->of_node, 0, 0);
	if (IS_ERR(bridge))
		return dev_err_probe(dev, PTR_ERR(bridge), "no output bridge\n");

	x5 = devm_drm_dev_alloc(dev, &x5_driver, struct x5_display, drm);
	if (IS_ERR(x5))
		return PTR_ERR(x5);

	drm = &x5->drm;
	platform_set_drvdata(pdev, drm);
	x5->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(x5->regs))
		return PTR_ERR(x5->regs);
	x5->route = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(x5->route))
		return PTR_ERR(x5->route);
	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	if (platform_get_resource_byname(pdev, IORESOURCE_MEM, "dc8000")) {
		ret = x5_dc_init(pdev, x5);
		if (ret)
			return dev_err_probe(dev, ret, "DC8000 initialization failed\n");
		num_formats = ARRAY_SIZE(formats);
	} else {
		x5->pixels = dmam_alloc_attrs(dev, X5_MAX_WIDTH * X5_MAX_HEIGHT * 2,
					      &x5->dma, GFP_KERNEL, DMA_ATTR_WRITE_COMBINE);
		if (!x5->pixels)
			return -ENOMEM;
	}

	clk = devm_clk_get_enabled(dev, "apb");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "no APB clock\n");
	x5->pixel = devm_clk_get_enabled(dev, "pixel");
	if (IS_ERR(x5->pixel))
		return dev_err_probe(dev, PTR_ERR(x5->pixel), "no pixel clock\n");
	clk = devm_clk_get_enabled(dev, "axi");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "no AXI clock\n");
	rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst), "no reset\n");

	ret = reset_control_assert(rst);
	if (ret)
		return ret;
	udelay(2);
	ret = reset_control_deassert(rst);
	if (ret)
		return ret;
	writel(readl(x5->route) & ~BIT(0), x5->route);
	writel(0, x5->regs + X5_IRQ_ENABLE);
	writel(0xf, x5->regs + X5_IRQ_STATUS);

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;
	drm->mode_config.funcs = &x5_mode_funcs;
	drm->mode_config.max_width = X5_MAX_WIDTH;
	drm->mode_config.max_height = X5_MAX_HEIGHT;
	drm->mode_config.preferred_depth = 24;
	ret = drm_universal_plane_init(drm, &x5->primary, 1, &x5_plane_funcs,
				       formats, num_formats, modifiers,
				       DRM_PLANE_TYPE_PRIMARY, NULL);
	if (ret)
		return ret;
	drm_plane_helper_add(&x5->primary, &x5_plane_helpers);
	if (!x5->dc)
		drm_plane_enable_fb_damage_clips(&x5->primary);
	ret = drm_crtc_init_with_planes(drm, &x5->crtc, &x5->primary, NULL, &x5_crtc_funcs, NULL);
	if (ret)
		return ret;
	drm_crtc_helper_add(&x5->crtc, &x5_crtc_helpers);
	ret = drm_encoder_init(drm, &x5->encoder, &encoder_funcs, DRM_MODE_ENCODER_DPI, NULL);
	if (ret)
		return ret;
	x5->encoder.possible_crtcs = drm_crtc_mask(&x5->crtc);
	ret = drm_bridge_attach(&x5->encoder, bridge, NULL, 0);
	if (ret)
		return ret;
	ret = drm_vblank_init(drm, 1);
	if (ret)
		return ret;
	ret = devm_request_irq(dev, irq, x5_irq, 0, dev_name(dev), x5);
	if (ret)
		return ret;

	if (x5->dc) {
		irq = platform_get_irq(pdev, 1);
		if (irq < 0)
			return irq;
		ret = devm_request_irq(dev, irq, x5_dc_irq, 0, dev_name(dev), x5);
		if (ret)
			return ret;
	}

	drm_mode_config_reset(drm);
	drm_kms_helper_poll_init(drm);
	ret = drm_dev_register(drm, 0);
	if (ret) {
		drm_kms_helper_poll_fini(drm);
		return ret;
	}
	drm_client_setup(drm, NULL);
	return 0;
}

static void x5_shutdown(struct platform_device *pdev)
{
	drm_atomic_helper_shutdown(platform_get_drvdata(pdev));
}

static void x5_remove(struct platform_device *pdev)
{
	struct drm_device *drm = platform_get_drvdata(pdev);

	drm_dev_unplug(drm);
	drm_kms_helper_poll_fini(drm);
	x5_shutdown(pdev);
}

static const struct of_device_id x5_match[] = {
	{ .compatible = "d-robotics,x5-bt1120" },
	{ }
};
MODULE_DEVICE_TABLE(of, x5_match);

static struct platform_driver x5_display_driver = {
	.probe = x5_probe,
	.remove = x5_remove,
	.shutdown = x5_shutdown,
	.driver = {
		.name = "x5-bt1120",
		.of_match_table = x5_match,
	},
};
module_platform_driver(x5_display_driver);

MODULE_DESCRIPTION("D-Robotics X5 BT.1120 scanout");
MODULE_LICENSE("GPL");
