// SPDX-License-Identifier: GPL-2.0
/*
 * Espressif ESP32-S31 LCD_CAM controller, RGB panel output
 *
 * Copyright (C) 2026 Benetti Engineering sas
 *
 * Author: Giulio Benetti <giulio.benetti@benettiengineering.com>
 *
 * The LCD half of the LCD_CAM controller generates the timings of a parallel
 * RGB panel and shifts out the pixels that the AXI DMA feeds it. It has no
 * frame buffer address of its own: the DMA goes round the frame buffer again
 * and again, and the controller starts a new frame with whatever comes next.
 *
 * One plane, RGB565 on 16 data lines. The frame buffer lives in external RAM
 * behind the data cache, which the DMA does not see, so what is drawn is
 * written back to memory on every plane update.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/dmaengine.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/math.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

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
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>
#include <drm/drm_vblank.h>

#define ESP_LCD_CLOCK			0x00
#define ESP_LCD_CLKCNT_N		GENMASK(5, 0)
#define ESP_LCD_CLK_EQU_SYSCLK		BIT(6)
#define ESP_LCD_CK_IDLE_EDGE		BIT(7)
#define ESP_LCD_CK_OUT_EDGE		BIT(8)

#define ESP_LCD_RGB_YUV			0x10
#define ESP_LCD_CONV_MEM_CLK_OFF	BIT(16)
#define ESP_LCD_CONV_ENABLE		BIT(31)

#define ESP_LCD_USER			0x14
#define ESP_LCD_ALWAYS_OUT_EN		BIT(13)
#define ESP_LCD_BYTE_MODE		GENMASK(20, 19)
#define ESP_LCD_BYTE_MODE_16BIT		1
#define ESP_LCD_UPDATE_REG		BIT(21)
#define ESP_LCD_DOUT			BIT(24)
#define ESP_LCD_START			BIT(27)
#define ESP_LCD_RESET			BIT(28)

#define ESP_LCD_MISC			0x18
#define ESP_LCD_RGB_MODE_EN		BIT(3)
#define ESP_LCD_WIRE_MODE		GENMASK(5, 4)
#define ESP_LCD_WIRE_MODE_16BIT		1
#define ESP_LCD_NEXT_FRAME_EN		BIT(25)
#define ESP_LCD_BK_EN			BIT(26)
#define ESP_LCD_AFIFO_RESET		BIT(27)

#define ESP_LCD_RGB_VERTICAL		0x1c
#define ESP_LCD_VA_HEIGHT		GENMASK(15, 0)
#define ESP_LCD_VT_HEIGHT		GENMASK(31, 16)

#define ESP_LCD_RGB_HORIZONTAL		0x20
#define ESP_LCD_HA_WIDTH		GENMASK(15, 0)
#define ESP_LCD_HT_WIDTH		GENMASK(31, 16)

#define ESP_LCD_RGB_BLANK		0x24
#define ESP_LCD_HB_FRONT		GENMASK(15, 0)
#define ESP_LCD_VB_FRONT		GENMASK(31, 16)

#define ESP_LCD_RGB_CTRL		0x28
#define ESP_LCD_VSYNC_WIDTH		GENMASK(9, 0)
#define ESP_LCD_VSYNC_IDLE_POL		BIT(10)
#define ESP_LCD_DE_IDLE_POL		BIT(11)
#define ESP_LCD_HS_BLANK_EN		BIT(12)
#define ESP_LCD_HSYNC_WIDTH		GENMASK(22, 16)
#define ESP_LCD_HSYNC_IDLE_POL		BIT(23)

#define ESP_LCD_TRANS_BUFF_CFG		0x3c
#define ESP_LCD_TRANS_BUFFER_ENA	BIT(0)

#define ESP_LCD_INT_ENA			0x64
#define ESP_LCD_INT_ST			0x6c
#define ESP_LCD_INT_CLR			0x70
#define ESP_LCD_INT_VSYNC		BIT(0)
#define ESP_LCD_INT_UNDERRUN		BIT(4)
#define ESP_LCD_INT_ALL			GENMASK(5, 0)

/* HP_SYSTEM: low power control of the memory behind the transfer buffer */
#define ESP_HP_SYSTEM_LCDCAM_MEM_LP_CTRL	0x264
#define ESP_HP_SYSTEM_LCDCAM_MEM_LP_EN		BIT(2)
#define ESP_HP_SYSTEM_LCDCAM_MEM_LP_FORCE	BIT(3)

/*
 * The pixel clock is the module clock divided by 2 to 64. The module clock
 * itself has to be at most half of its source.
 */
#define ESP_LCD_PCLK_DIV_MIN		2
#define ESP_LCD_PCLK_DIV_MAX		64

#define ESP_LCD_BPP			2
#define ESP_LCD_CACHE_LINE		64

struct esp_lcd {
	struct drm_device drm;
	struct drm_plane plane;
	struct drm_crtc crtc;
	struct drm_encoder encoder;

	void __iomem *base;
	struct regmap *hp_system;
	struct clk *clk_lcd;
	struct dma_chan *chan;
	struct dma_interleaved_template *xt;

	/* The interrupt enable register, shared with the interrupt handler */
	spinlock_t irq_lock;

	/* Everything below and the hardware while the CRTC is on */
	struct mutex lock;
	struct work_struct underrun_work;
	bool enabled;
	bool starting;
	/* Start of the frame the DMA was last given and of the one it shall get */
	dma_addr_t scan_addr;
	dma_addr_t next_addr;
	size_t frame_size;

	/* Sent when the DMA leaves the previous frame; under drm.event_lock */
	struct drm_pending_vblank_event *event;
};

static struct esp_lcd *to_esp_lcd(struct drm_device *drm)
{
	return container_of(drm, struct esp_lcd, drm);
}

static void esp_lcd_set(struct esp_lcd *lcd, unsigned int reg, u32 bits)
{
	writel(readl(lcd->base + reg) | bits, lcd->base + reg);
}

static void esp_lcd_clear(struct esp_lcd *lcd, unsigned int reg, u32 bits)
{
	writel(readl(lcd->base + reg) & ~bits, lcd->base + reg);
}

static void esp_lcd_irq_enable(struct esp_lcd *lcd, u32 bits, bool enable)
{
	unsigned long flags;

	spin_lock_irqsave(&lcd->irq_lock, flags);
	if (enable) {
		writel(bits, lcd->base + ESP_LCD_INT_CLR);
		esp_lcd_set(lcd, ESP_LCD_INT_ENA, bits);
	} else {
		esp_lcd_clear(lcd, ESP_LCD_INT_ENA, bits);
	}
	spin_unlock_irqrestore(&lcd->irq_lock, flags);
}

/*
 * The best pixel clock for a mode, 0 if there is none, with the divider and
 * the module clock rate that give it. The module clock only has an integer
 * divider here and is never rounded up, so the choice is coarse and at or
 * below the request: from 160 MHz, 18 MHz becomes 17.78.
 */
static unsigned long esp_lcd_pclk(struct esp_lcd *lcd, unsigned long pclk,
				  unsigned int *div, unsigned long *clk_rate)
{
	unsigned long max = clk_get_rate(clk_get_parent(lcd->clk_lcd)) / 2;
	unsigned long best = 0;
	unsigned int i;

	for (i = ESP_LCD_PCLK_DIV_MIN; i <= ESP_LCD_PCLK_DIV_MAX; i++) {
		long rate;

		if (pclk > max / i)
			break;

		rate = clk_round_rate(lcd->clk_lcd, pclk * i);
		if (rate <= 0 || rate > max)
			continue;

		if (!best || abs_diff(rate / i, pclk) < abs_diff(best, pclk)) {
			best = rate / i;
			if (div)
				*div = i;
			if (clk_rate)
				*clk_rate = rate;
		}
	}

	return best;
}

/* The DMA has left the frame it was scanning for the next one. */
static void esp_lcd_flip_done(void *data)
{
	struct esp_lcd *lcd = data;
	unsigned long flags;

	spin_lock_irqsave(&lcd->drm.event_lock, flags);
	if (lcd->event) {
		drm_crtc_send_vblank_event(&lcd->crtc, lcd->event);
		drm_crtc_vblank_put(&lcd->crtc);
		lcd->event = NULL;
	}
	spin_unlock_irqrestore(&lcd->drm.event_lock, flags);
}

/*
 * Make the DMA scan the frame at lcd->next_addr. It moves to it when it
 * reaches the end of the frame it is in, if any, and then calls back.
 */
static int esp_lcd_scan(struct esp_lcd *lcd)
{
	struct dma_async_tx_descriptor *desc;
	struct dma_interleaved_template *xt = lcd->xt;
	int ret;

	xt->src_start = lcd->next_addr;
	xt->dir = DMA_MEM_TO_DEV;
	xt->src_inc = true;
	xt->numf = 1;
	xt->frame_size = 1;
	xt->sgl[0].size = lcd->frame_size;

	desc = dmaengine_prep_interleaved_dma(lcd->chan, xt,
					      DMA_PREP_REPEAT |
					      DMA_PREP_LOAD_EOT |
					      DMA_PREP_INTERRUPT);
	if (!desc)
		return -ENOMEM;

	desc->callback = esp_lcd_flip_done;
	desc->callback_param = lcd;

	ret = dma_submit_error(dmaengine_submit(desc));
	if (ret)
		return ret;

	lcd->scan_addr = lcd->next_addr;
	dma_async_issue_pending(lcd->chan);

	return 0;
}

static void esp_lcd_stop(struct esp_lcd *lcd)
{
	esp_lcd_irq_enable(lcd, ESP_LCD_INT_UNDERRUN, false);

	esp_lcd_clear(lcd, ESP_LCD_USER, ESP_LCD_START);
	esp_lcd_set(lcd, ESP_LCD_USER, ESP_LCD_UPDATE_REG);

	dmaengine_terminate_sync(lcd->chan);
	lcd->scan_addr = 0;
}

/* The order the vendor HAL uses: the DMA has to be ready before the start. */
static int esp_lcd_start(struct esp_lcd *lcd)
{
	int ret;

	esp_lcd_set(lcd, ESP_LCD_USER, ESP_LCD_RESET);
	esp_lcd_set(lcd, ESP_LCD_MISC, ESP_LCD_AFIFO_RESET);

	ret = esp_lcd_scan(lcd);
	if (ret)
		return ret;

	udelay(1);

	esp_lcd_set(lcd, ESP_LCD_USER, ESP_LCD_UPDATE_REG);
	esp_lcd_set(lcd, ESP_LCD_USER, ESP_LCD_START);

	esp_lcd_irq_enable(lcd, ESP_LCD_INT_UNDERRUN, true);

	return 0;
}

/*
 * The controller ran out of pixels: the DMA did not keep up, and from here
 * the picture is shifted. Start the frame again from its top.
 */
static void esp_lcd_underrun_work(struct work_struct *work)
{
	struct esp_lcd *lcd = container_of(work, struct esp_lcd, underrun_work);

	mutex_lock(&lcd->lock);
	if (lcd->enabled && !lcd->starting) {
		esp_lcd_stop(lcd);

		/* A frame the DMA was about to move to is where it starts. */
		esp_lcd_flip_done(lcd);

		if (esp_lcd_start(lcd)) {
			drm_err(&lcd->drm, "failed to restart the scanout\n");
			/* The next update starts it from scratch. */
			lcd->starting = true;
		}
	}
	mutex_unlock(&lcd->lock);
}

static irqreturn_t esp_lcd_irq(int irq, void *data)
{
	struct esp_lcd *lcd = data;
	u32 status;

	status = readl(lcd->base + ESP_LCD_INT_ST);
	if (!status)
		return IRQ_NONE;

	writel(status, lcd->base + ESP_LCD_INT_CLR);

	if (status & ESP_LCD_INT_VSYNC)
		drm_crtc_handle_vblank(&lcd->crtc);

	if (status & ESP_LCD_INT_UNDERRUN) {
		/* Enabled again once the scanout has been restarted. */
		esp_lcd_irq_enable(lcd, ESP_LCD_INT_UNDERRUN, false);
		drm_err_ratelimited(&lcd->drm, "underrun, restarting\n");
		schedule_work(&lcd->underrun_work);
	}

	return IRQ_HANDLED;
}

/*
 * Write the lines of a rectangle back from the data cache to memory. The
 * cache works on whole lines of its own.
 */
static void esp_lcd_sync(struct esp_lcd *lcd, struct drm_plane_state *state,
			 const struct drm_rect *rect)
{
	struct drm_framebuffer *fb = state->fb;
	struct drm_gem_dma_object *obj = drm_fb_dma_get_gem_obj(fb, 0);
	dma_addr_t start, end;

	start = obj->dma_addr + fb->offsets[0] + rect->y1 * fb->pitches[0];
	end = start + drm_rect_height(rect) * fb->pitches[0];

	start = ALIGN_DOWN(start, ESP_LCD_CACHE_LINE);
	end = ALIGN(end, ESP_LCD_CACHE_LINE);

	dma_sync_single_for_device(lcd->drm.dev, start, end - start,
				   DMA_TO_DEVICE);
}

static int esp_lcd_plane_atomic_check(struct drm_plane *plane,
				      struct drm_atomic_state *state)
{
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *crtc_state;
	int ret;

	if (!new_state->crtc)
		return 0;

	crtc_state = drm_atomic_get_new_crtc_state(state, new_state->crtc);

	ret = drm_atomic_helper_check_plane_state(new_state, crtc_state,
						  DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING,
						  false, false);
	if (ret || !new_state->visible)
		return ret;

	/* The DMA reads the frame in one piece: no gap between the lines. */
	if (new_state->fb->pitches[0] !=
	    crtc_state->mode.hdisplay * ESP_LCD_BPP)
		return -EINVAL;

	return 0;
}

static void esp_lcd_plane_atomic_update(struct drm_plane *plane,
					struct drm_atomic_state *state)
{
	struct esp_lcd *lcd = to_esp_lcd(plane->dev);
	struct drm_plane_state *old_state =
		drm_atomic_get_old_plane_state(state, plane);
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct drm_atomic_helper_damage_iter iter;
	struct drm_rect rect;

	if (!new_state->fb || !new_state->visible)
		return;

	/* Nothing is known about what the cache holds of another buffer. */
	if (old_state->fb != new_state->fb) {
		drm_rect_fp_to_int(&rect, &new_state->src);
		esp_lcd_sync(lcd, new_state, &rect);
	} else {
		drm_atomic_helper_damage_iter_init(&iter, old_state, new_state);
		drm_atomic_for_each_plane_damage(&iter, &rect)
			esp_lcd_sync(lcd, new_state, &rect);
	}

	mutex_lock(&lcd->lock);
	lcd->next_addr = drm_fb_dma_get_gem_addr(new_state->fb, new_state, 0);
	mutex_unlock(&lcd->lock);
}

static const struct drm_plane_helper_funcs esp_lcd_plane_helper_funcs = {
	.atomic_check = esp_lcd_plane_atomic_check,
	.atomic_update = esp_lcd_plane_atomic_update,
};

static const struct drm_plane_funcs esp_lcd_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.reset = drm_atomic_helper_plane_reset,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
};

static enum drm_mode_status
esp_lcd_crtc_mode_valid(struct drm_crtc *crtc,
			const struct drm_display_mode *mode)
{
	struct esp_lcd *lcd = to_esp_lcd(crtc->dev);

	if (mode->hsync_end - mode->hsync_start >
	    FIELD_MAX(ESP_LCD_HSYNC_WIDTH) + 1)
		return MODE_HSYNC_WIDE;

	if (mode->vsync_end - mode->vsync_start >
	    FIELD_MAX(ESP_LCD_VSYNC_WIDTH) + 1)
		return MODE_VSYNC_WIDE;

	if (mode->hsync_end == mode->hsync_start ||
	    mode->vsync_end == mode->vsync_start)
		return MODE_BAD;

	if (!esp_lcd_pclk(lcd, mode->clock * 1000, NULL, NULL))
		return MODE_NOCLOCK;

	return MODE_OK;
}

static bool esp_lcd_crtc_mode_fixup(struct drm_crtc *crtc,
				    const struct drm_display_mode *mode,
				    struct drm_display_mode *adjusted_mode)
{
	struct esp_lcd *lcd = to_esp_lcd(crtc->dev);
	unsigned long pclk;

	pclk = esp_lcd_pclk(lcd, mode->clock * 1000, NULL, NULL);
	if (!pclk)
		return false;

	adjusted_mode->crtc_clock = pclk / 1000;

	return true;
}

static int esp_lcd_crtc_atomic_check(struct drm_crtc *crtc,
				     struct drm_atomic_state *state)
{
	struct drm_crtc_state *crtc_state =
		drm_atomic_get_new_crtc_state(state, crtc);

	/* Without a frame the DMA has nothing to feed the controller. */
	if (!crtc_state->enable)
		return 0;

	return drm_atomic_helper_check_crtc_primary_plane(crtc_state);
}

static void esp_lcd_set_mode(struct esp_lcd *lcd,
			     const struct drm_display_mode *mode,
			     u32 bus_flags, unsigned int div)
{
	unsigned int hsw = mode->hsync_end - mode->hsync_start;
	unsigned int hbp = mode->htotal - mode->hsync_end;
	unsigned int vsw = mode->vsync_end - mode->vsync_start;
	unsigned int vbp = mode->vtotal - mode->vsync_end;
	u32 val;

	/*
	 * With CK_OUT_EDGE the clock is high in the first half of a pixel, so
	 * the data changes on its rising edge and is stable on the falling one.
	 */
	val = readl(lcd->base + ESP_LCD_CLOCK);
	val &= ~(ESP_LCD_CLKCNT_N | ESP_LCD_CLK_EQU_SYSCLK |
		 ESP_LCD_CK_IDLE_EDGE | ESP_LCD_CK_OUT_EDGE);
	val |= FIELD_PREP(ESP_LCD_CLKCNT_N, div - 1);
	if (bus_flags & DRM_BUS_FLAG_PIXDATA_DRIVE_POSEDGE)
		val |= ESP_LCD_CK_OUT_EDGE;
	writel(val, lcd->base + ESP_LCD_CLOCK);

	/* No colour conversion: the frame buffer goes out as it is. */
	val = readl(lcd->base + ESP_LCD_RGB_YUV);
	val &= ~ESP_LCD_CONV_ENABLE;
	val |= ESP_LCD_CONV_MEM_CLK_OFF;
	writel(val, lcd->base + ESP_LCD_RGB_YUV);

	/* Data phase only, two bytes from the DMA for each pixel. */
	writel(ESP_LCD_DOUT | ESP_LCD_ALWAYS_OUT_EN |
	       FIELD_PREP(ESP_LCD_BYTE_MODE, ESP_LCD_BYTE_MODE_16BIT),
	       lcd->base + ESP_LCD_USER);

	/* One frame after the other, with the shortest blank cycles. */
	writel(ESP_LCD_RGB_MODE_EN | ESP_LCD_NEXT_FRAME_EN | ESP_LCD_BK_EN |
	       FIELD_PREP(ESP_LCD_WIRE_MODE, ESP_LCD_WIRE_MODE_16BIT),
	       lcd->base + ESP_LCD_MISC);

	writel(FIELD_PREP(ESP_LCD_VA_HEIGHT, mode->vdisplay - 1) |
	       FIELD_PREP(ESP_LCD_VT_HEIGHT, mode->vtotal - 1),
	       lcd->base + ESP_LCD_RGB_VERTICAL);

	writel(FIELD_PREP(ESP_LCD_HA_WIDTH, mode->hdisplay - 1) |
	       FIELD_PREP(ESP_LCD_HT_WIDTH, mode->htotal - 1),
	       lcd->base + ESP_LCD_RGB_HORIZONTAL);

	/* Both count from the start of the sync pulse. */
	writel(FIELD_PREP(ESP_LCD_HB_FRONT, hbp + hsw - 1) |
	       FIELD_PREP(ESP_LCD_VB_FRONT, vbp + vsw - 1),
	       lcd->base + ESP_LCD_RGB_BLANK);

	/* The syncs idle at the opposite of their active level. */
	val = FIELD_PREP(ESP_LCD_VSYNC_WIDTH, vsw - 1) |
	      FIELD_PREP(ESP_LCD_HSYNC_WIDTH, hsw - 1) |
	      ESP_LCD_HS_BLANK_EN;
	if (!(mode->flags & DRM_MODE_FLAG_PHSYNC))
		val |= ESP_LCD_HSYNC_IDLE_POL;
	if (!(mode->flags & DRM_MODE_FLAG_PVSYNC))
		val |= ESP_LCD_VSYNC_IDLE_POL;
	if (bus_flags & DRM_BUS_FLAG_DE_LOW)
		val |= ESP_LCD_DE_IDLE_POL;
	writel(val, lcd->base + ESP_LCD_RGB_CTRL);
}

static void esp_lcd_crtc_atomic_enable(struct drm_crtc *crtc,
				       struct drm_atomic_state *state)
{
	struct esp_lcd *lcd = to_esp_lcd(crtc->dev);
	const struct drm_display_mode *mode = &crtc->state->adjusted_mode;
	struct drm_connector *connector;
	unsigned long rate = 0;
	unsigned int div = ESP_LCD_PCLK_DIV_MIN;
	u32 bus_flags = 0;
	int ret;

	connector = drm_atomic_get_new_connector_for_encoder(state,
							     &lcd->encoder);
	if (connector)
		bus_flags = connector->display_info.bus_flags;

	mutex_lock(&lcd->lock);

	esp_lcd_pclk(lcd, mode->clock * 1000, &div, &rate);

	ret = clk_set_rate(lcd->clk_lcd, rate);
	if (!ret)
		ret = clk_prepare_enable(lcd->clk_lcd);
	if (ret)
		drm_err(&lcd->drm, "failed to enable the LCD clock: %d\n", ret);

	esp_lcd_set_mode(lcd, mode, bus_flags, div);

	lcd->frame_size = mode->hdisplay * mode->vdisplay * ESP_LCD_BPP;
	lcd->starting = true;
	lcd->enabled = !ret;

	mutex_unlock(&lcd->lock);

	drm_crtc_vblank_on(crtc);
}

static void esp_lcd_crtc_atomic_disable(struct drm_crtc *crtc,
					struct drm_atomic_state *state)
{
	struct esp_lcd *lcd = to_esp_lcd(crtc->dev);

	mutex_lock(&lcd->lock);
	if (lcd->enabled) {
		esp_lcd_stop(lcd);
		clk_disable_unprepare(lcd->clk_lcd);
		lcd->enabled = false;
	}
	mutex_unlock(&lcd->lock);

	cancel_work_sync(&lcd->underrun_work);

	/* Nothing is left that could complete a flip. */
	esp_lcd_flip_done(lcd);

	drm_crtc_vblank_off(crtc);

	spin_lock_irq(&crtc->dev->event_lock);
	if (crtc->state->event) {
		drm_crtc_send_vblank_event(crtc, crtc->state->event);
		crtc->state->event = NULL;
	}
	spin_unlock_irq(&crtc->dev->event_lock);
}

static void esp_lcd_crtc_atomic_flush(struct drm_crtc *crtc,
				      struct drm_atomic_state *state)
{
	struct esp_lcd *lcd = to_esp_lcd(crtc->dev);
	struct drm_pending_vblank_event *event = crtc->state->event;
	bool running, flip;
	int ret;

	crtc->state->event = NULL;

	mutex_lock(&lcd->lock);

	if (lcd->enabled && lcd->starting) {
		ret = esp_lcd_start(lcd);
		if (ret)
			drm_err(&lcd->drm, "failed to start: %d\n", ret);
		lcd->starting = ret != 0;
	}

	running = lcd->enabled && !lcd->starting;

	/*
	 * A new frame is complete once the DMA has left the old one, which
	 * may then be freed. Anything else is complete at the next frame end.
	 */
	flip = running && lcd->next_addr != lcd->scan_addr;

	if (event) {
		spin_lock_irq(&crtc->dev->event_lock);
		if (flip && !drm_crtc_vblank_get(crtc))
			lcd->event = event;
		else if (running && !drm_crtc_vblank_get(crtc))
			drm_crtc_arm_vblank_event(crtc, event);
		else
			drm_crtc_send_vblank_event(crtc, event);
		spin_unlock_irq(&crtc->dev->event_lock);
	}

	if (flip) {
		ret = esp_lcd_scan(lcd);
		if (ret) {
			drm_err(&lcd->drm, "failed to flip: %d\n", ret);
			esp_lcd_flip_done(lcd);
		}
	}

	mutex_unlock(&lcd->lock);
}

static int esp_lcd_crtc_enable_vblank(struct drm_crtc *crtc)
{
	esp_lcd_irq_enable(to_esp_lcd(crtc->dev), ESP_LCD_INT_VSYNC, true);

	return 0;
}

static void esp_lcd_crtc_disable_vblank(struct drm_crtc *crtc)
{
	esp_lcd_irq_enable(to_esp_lcd(crtc->dev), ESP_LCD_INT_VSYNC, false);
}

static const struct drm_crtc_helper_funcs esp_lcd_crtc_helper_funcs = {
	.mode_valid = esp_lcd_crtc_mode_valid,
	.mode_fixup = esp_lcd_crtc_mode_fixup,
	.atomic_check = esp_lcd_crtc_atomic_check,
	.atomic_enable = esp_lcd_crtc_atomic_enable,
	.atomic_disable = esp_lcd_crtc_atomic_disable,
	.atomic_flush = esp_lcd_crtc_atomic_flush,
};

static const struct drm_crtc_funcs esp_lcd_crtc_funcs = {
	.reset = drm_atomic_helper_crtc_reset,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	.enable_vblank = esp_lcd_crtc_enable_vblank,
	.disable_vblank = esp_lcd_crtc_disable_vblank,
};

/*
 * The planes are only touched while the CRTC is on, and a frame buffer is
 * only let go once the DMA has stopped reading it.
 */
static void esp_lcd_commit_tail(struct drm_atomic_state *state)
{
	struct drm_device *drm = state->dev;

	drm_atomic_helper_commit_modeset_disables(drm, state);
	drm_atomic_helper_commit_modeset_enables(drm, state);
	drm_atomic_helper_commit_planes(drm, state,
					DRM_PLANE_COMMIT_ACTIVE_ONLY);
	drm_atomic_helper_commit_hw_done(state);
	drm_atomic_helper_wait_for_flip_done(drm, state);
	drm_atomic_helper_cleanup_planes(drm, state);
}

static const struct drm_mode_config_helper_funcs esp_lcd_mode_config_helpers = {
	.atomic_commit_tail = esp_lcd_commit_tail,
};

static const struct drm_mode_config_funcs esp_lcd_mode_config_funcs = {
	.fb_create = drm_gem_fb_create_with_dirty,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

DEFINE_DRM_GEM_DMA_FOPS(esp_lcd_fops);

static const struct drm_driver esp_lcd_drm_driver = {
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.fops = &esp_lcd_fops,
	DRM_GEM_DMA_DRIVER_OPS,
	DRM_FBDEV_DMA_DRIVER_OPS,
	.name = "esp32s31-lcd",
	.desc = "Espressif ESP32-S31 RGB LCD controller",
	.major = 1,
	.minor = 0,
};

static const u32 esp_lcd_formats[] = {
	DRM_FORMAT_RGB565,
};

static int esp_lcd_kms_init(struct esp_lcd *lcd)
{
	struct drm_device *drm = &lcd->drm;
	struct drm_bridge *bridge;
	int ret;

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;

	drm->mode_config.min_width = 1;
	drm->mode_config.min_height = 1;
	drm->mode_config.max_width = FIELD_MAX(ESP_LCD_HA_WIDTH) + 1;
	drm->mode_config.max_height = FIELD_MAX(ESP_LCD_VA_HEIGHT) + 1;
	drm->mode_config.preferred_depth = 16;
	drm->mode_config.funcs = &esp_lcd_mode_config_funcs;
	drm->mode_config.helper_private = &esp_lcd_mode_config_helpers;

	ret = drm_universal_plane_init(drm, &lcd->plane, 1,
				       &esp_lcd_plane_funcs, esp_lcd_formats,
				       ARRAY_SIZE(esp_lcd_formats), NULL,
				       DRM_PLANE_TYPE_PRIMARY, NULL);
	if (ret)
		return ret;

	drm_plane_helper_add(&lcd->plane, &esp_lcd_plane_helper_funcs);
	drm_plane_enable_fb_damage_clips(&lcd->plane);

	ret = drm_crtc_init_with_planes(drm, &lcd->crtc, &lcd->plane, NULL,
					&esp_lcd_crtc_funcs, NULL);
	if (ret)
		return ret;

	drm_crtc_helper_add(&lcd->crtc, &esp_lcd_crtc_helper_funcs);

	ret = drm_simple_encoder_init(drm, &lcd->encoder,
				      DRM_MODE_ENCODER_DPI);
	if (ret)
		return ret;

	lcd->encoder.possible_crtcs = drm_crtc_mask(&lcd->crtc);

	bridge = devm_drm_of_get_bridge(drm->dev, drm->dev->of_node, 0, 0);
	if (IS_ERR(bridge))
		return dev_err_probe(drm->dev, PTR_ERR(bridge),
				     "failed to get the panel\n");

	ret = drm_bridge_attach(&lcd->encoder, bridge, NULL, 0);
	if (ret)
		return ret;

	ret = drm_vblank_init(drm, 1);
	if (ret)
		return ret;

	drm_mode_config_reset(drm);

	return 0;
}

static void esp_lcd_reserved_mem_release(void *data)
{
	of_reserved_mem_device_release(data);
}

static int esp_lcd_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct reset_control *rst;
	struct esp_lcd *lcd;
	struct clk *clk;
	int irq, ret;

	lcd = devm_drm_dev_alloc(dev, &esp_lcd_drm_driver, struct esp_lcd, drm);
	if (IS_ERR(lcd))
		return PTR_ERR(lcd);

	spin_lock_init(&lcd->irq_lock);
	INIT_WORK(&lcd->underrun_work, esp_lcd_underrun_work);

	ret = devm_mutex_init(dev, &lcd->lock);
	if (ret)
		return ret;

	lcd->xt = devm_kzalloc(dev, struct_size(lcd->xt, sgl, 1), GFP_KERNEL);
	if (!lcd->xt)
		return -ENOMEM;

	lcd->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(lcd->base))
		return PTR_ERR(lcd->base);

	lcd->hp_system = syscon_regmap_lookup_by_phandle(dev->of_node,
							 "esp,hp-system");
	if (IS_ERR(lcd->hp_system))
		return dev_err_probe(dev, PTR_ERR(lcd->hp_system),
				     "failed to get the HP_SYSTEM syscon\n");

	/* The frame buffers come from a region of their own. */
	ret = of_reserved_mem_device_init(dev);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to get the frame buffer memory\n");

	ret = devm_add_action_or_reset(dev, esp_lcd_reserved_mem_release, dev);
	if (ret)
		return ret;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	clk = devm_clk_get_enabled(dev, "bus");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk),
				     "failed to get the bus clock\n");

	clk = devm_clk_get_enabled(dev, "core");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk),
				     "failed to get the core clock\n");

	lcd->clk_lcd = devm_clk_get(dev, "lcd");
	if (IS_ERR(lcd->clk_lcd))
		return dev_err_probe(dev, PTR_ERR(lcd->clk_lcd),
				     "failed to get the LCD clock\n");

	rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst),
				     "failed to get the reset\n");

	lcd->chan = devm_dma_request_chan(dev, "tx");
	if (IS_ERR(lcd->chan))
		return dev_err_probe(dev, PTR_ERR(lcd->chan),
				     "failed to get the DMA channel\n");

	ret = reset_control_assert(rst);
	if (!ret)
		ret = reset_control_deassert(rst);
	if (ret)
		return dev_err_probe(dev, ret, "failed to reset\n");

	writel(0, lcd->base + ESP_LCD_INT_ENA);
	writel(ESP_LCD_INT_ALL, lcd->base + ESP_LCD_INT_CLR);

	/*
	 * The transfer buffer sits between the DMA and the output. Its memory
	 * is left to the power management unit, as the vendor HAL does.
	 */
	ret = regmap_clear_bits(lcd->hp_system,
				ESP_HP_SYSTEM_LCDCAM_MEM_LP_CTRL,
				ESP_HP_SYSTEM_LCDCAM_MEM_LP_EN |
				ESP_HP_SYSTEM_LCDCAM_MEM_LP_FORCE);
	if (ret)
		return ret;

	writel(ESP_LCD_TRANS_BUFFER_ENA, lcd->base + ESP_LCD_TRANS_BUFF_CFG);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	ret = devm_request_irq(dev, irq, esp_lcd_irq, 0, dev_name(dev), lcd);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request the IRQ\n");

	ret = esp_lcd_kms_init(lcd);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, &lcd->drm);

	ret = drm_dev_register(&lcd->drm, 0);
	if (ret)
		return ret;

	drm_client_setup_with_fourcc(&lcd->drm, DRM_FORMAT_RGB565);

	return 0;
}

static void esp_lcd_remove(struct platform_device *pdev)
{
	struct drm_device *drm = platform_get_drvdata(pdev);

	drm_dev_unregister(drm);
	drm_atomic_helper_shutdown(drm);
}

static void esp_lcd_shutdown(struct platform_device *pdev)
{
	drm_atomic_helper_shutdown(platform_get_drvdata(pdev));
}

static const struct of_device_id esp_lcd_of_match[] = {
	{ .compatible = "esp,esp32s31-lcd-cam" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, esp_lcd_of_match);

static struct platform_driver esp_lcd_driver = {
	.probe = esp_lcd_probe,
	.remove = esp_lcd_remove,
	.shutdown = esp_lcd_shutdown,
	.driver = {
		.name = "esp32s31-lcd",
		.of_match_table = esp_lcd_of_match,
	},
};
module_platform_driver(esp_lcd_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Espressif ESP32-S31 RGB LCD controller DRM driver");
MODULE_LICENSE("GPL");
