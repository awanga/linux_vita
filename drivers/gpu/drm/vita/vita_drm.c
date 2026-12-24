// SPDX-License-Identifier: GPL-2.0-only
/*
 * PlayStation Vita display (IFTU planes on the DSI/HDMI output)
 *
 * The bootloader has already set up the panel or HDMI link, and this driver
 * adopts it running.  Across a system sleep, given its link's clocks and
 * resets, it takes the head down and brings it up cold.  Each plane has two shadow
 * configuration banks: a commit fills the inactive bank and selects it, and
 * the switch latches at the next vblank, so flips do not tear.
 *
 * Plane A is the primary plane; plane B is an overlay with YCbCr-to-RGB
 * conversion and scaling.  Framebuffers come from a reserved memory pool.
 *
 * Copyright (C) 2026 Zachary Powell
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include <drm/drm_aperture.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_bridge.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_drv.h>
#include <drm/drm_encoder.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_modes.h>
#include <drm/drm_of.h>
#include <drm/drm_panel.h>
#include <drm/drm_module.h>
#include <drm/drm_plane.h>
#include <drm/drm_prime.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>
#include <drm/drm_vblank.h>

#define VITA_CDRAM_BASE 0x20000000UL
#define VITA_CDRAM_SIZE 0x08000000UL

/* IFTU Plane registers (Bus 0: 0xE5020000, Bus 1: 0xE5030000; stride 0x1000) */
#define IFTU_PLANE_OFFSET(idx) ((idx) * 0x1000U)
#define IFTU_PLANE_STATUS 0x004U
#define IFTU_PLANE_INT_STATUS 0x040U
#define IFTU_PLANE_CSC_COMMIT 0x050U
#define IFTU_PLANE_DITHER_CTRL 0x058U
#define IFTU_PLANE_BG_Y 0x080U
#define IFTU_PLANE_BG_CB 0x084U
#define IFTU_PLANE_BG_CR 0x088U
#define IFTU_PLANE_ALPHA_VALUE 0x08CU
#define IFTU_PLANE_ALPHA_CTRL 0x0A0U
#define IFTU_PLANE_CSC_CTRL 0x100U
#define IFTU_PLANE_CSC0_BASE 0x104U
#define IFTU_PLANE_CSC1_BASE 0x130U
#define IFTU_PLANE_CSC_MODE 0x180U

/* Double-buffered shadow configuration banks: bank 0 at +0x200, bank 1 at +0x300 */
#define IFTU_CFG_BASE(cfg) (0x200U + (cfg) * 0x100U)
#define IFTU_CFG_FB_PADDR0 0x00U
#define IFTU_CFG_FB_PADDR1 0x04U
#define IFTU_CFG_FB_PADDR2 0x08U
#define IFTU_CFG_UNK20 0x20U
#define IFTU_CFG_SRC_X 0x24U
#define IFTU_CFG_SRC_Y 0x28U
#define IFTU_CFG_PIXELFMT 0x40U
#define IFTU_CFG_WIDTH 0x44U
#define IFTU_CFG_HEIGHT 0x48U
#define IFTU_CFG_CTRL 0x4CU /* 0 = enabled, 1 = disabled */
#define IFTU_CFG_LEFTOVER_STRIDE 0x54U
#define IFTU_CFG_LEFTOVER_ALIGN 0x58U
#define IFTU_CFG_VTOP_PAD 0x60U
#define IFTU_CFG_VBOT_PAD 0x64U
#define IFTU_CFG_HLEFT_PAD 0x68U
#define IFTU_CFG_HRIGHT_PAD 0x6CU
#define IFTU_CFG_DST_FMT 0xA0U
#define IFTU_CFG_MAX_DST_W 0xA4U
#define IFTU_CFG_MAX_DST_H 0xA8U
#define IFTU_CFG_SCALE_W 0xC0U
#define IFTU_CFG_SCALE_H 0xC4U
#define IFTU_CFG_DST_X 0xC8U
#define IFTU_CFG_DST_Y 0xCCU
#define IFTU_CFG_CLIP_X 0xD0U
#define IFTU_CFG_CLIP_Y 0xD4U

/* IFTU plane pixel-format codes */
#define IFTU_FMT_BGR565 0x000001U
#define IFTU_FMT_RGB565 0x000002U
#define IFTU_FMT_BGRX8888 0x000010U
#define IFTU_FMT_RGBX8888 0x000020U
#define IFTU_FMT_RGBX8888_MULT 0x001000U
#define IFTU_FMT_BGRX8888_MULT 0x002000U
#define IFTU_FMT_NV12 0x010000U
#define IFTU_FMT_YUV420 0x020000U


/* IFTU Bus Control registers (0xE5022000 Bus 0, 0xE5032000 Bus 1) */
#define IFTU_CREG_CTRL 0x00U
#define IFTU_CREG_CTRL2 0x04U
#define IFTU_CREG_CTRL2_ALPHA_EN BIT(0)
#define IFTU_CREG_CTRL2_P0_EN BIT(2)
#define IFTU_CREG_CTRL2_P1_EN BIT(4)
#define IFTU_CREG_CFG_SEL(idx) (0x10U + (idx) * 0x08U)
#define IFTU_CREG_PLANE_SYNC(idx) (0x14U + (idx) * 0x08U)
#define IFTU_CREG_ALPHA_BLEND 0x20U
#define IFTU_BLEND_PLANE_A_ONLY 0x00U
/*
 * The merge is B * fB + A * fA, Ba being plane B's alpha. Bits 1:0 select
 * fB (Ba, 1 - Ba, 0, 1) and bits 3:2 select fA (1 - Ba, Ba, 1); the field is
 * four bits wide. Measured on a PCH-1000's OLED head.
 */
#define IFTU_BLEND_COVERAGE 0x00U /* B * Ba + A * (1 - Ba) */
#define IFTU_BLEND_PREMULTI 0x03U /* B + A * (1 - Ba) */

/* DSI scanout & VBlank interrupt registers (0xE5050000 Bus 0, 0xE5060000 Bus 1) */
#define DSI_REG_START 0x000U
#define DSI_REG_BUSY 0x048U
#define DSI_REG_SCANLINE 0x4CU
#define DSI_REG_IRQ_STATUS 0x50U
#define DSI_REG_IRQ_ENABLE 0x54U
#define DSI_IRQ_VBLANK_BIT BIT(1)
#define DSI_REG_SEQ_STATUS 0x414U
#define DSI_SEQ_HS_DONE BIT(24)
#define DSI_REG_SEQ_FIFO 0x500U
#define DSI_REG_SEQ_MODE 0x504U
#define DSI_REG_SEQ_COMMIT 0x508U
#define DSI_REG_SEQ_ACK 0x50CU
#define DSI_REG_SEQ_CLEAR 0x514U
#define DSI_REG_SEQ_RESET 0x518U
#define DSI_REG_SEQ_RUN 0x51CU
#define DSI_REG_PHY_START 0x804U
#define DSI_REG_PHY_TABLE 0x810U /* 9 words */
#define DSI_REG_PHY_LANES 0x834U
#define DSI_REG_PHY_CLK_CONT 0x838U
#define DSI_REG_PHY_83C 0x83CU
#define DSI_REG_LANE_CFG(n) (0x900U + (n) * 4U)
#define DSI_REG_LANE(n) (0x940U + (n) * 4U)

/* Pervasive misc: the SoC revision, and a word per link, 0 while it runs */
#define PERV_MISC_SOC_REV 0x000U
#define PERV_MISC_SOC_REV_MASK 0x1ff00U
#define PERV_MISC_DSI(link) (0x140U + (link) * 8U)

enum vita_panel_kind {
	VITA_PANEL_OLED = 0,
	VITA_PANEL_LCD,
	VITA_PANEL_HDMI,
};

struct vita_drm_device {
	struct drm_device drm;
	struct drm_plane primary;
	struct drm_plane overlay;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_connector connector;
	struct mipi_dsi_host dsi_host;

	void __iomem *plane_regs;
	void __iomem *creg_regs;
	void __iomem *dsi_regs;

	/* Serialises the bank switch against the vblank enable bits. */
	spinlock_t hw_lock;
	enum vita_panel_kind panel;

	/*
	 * The panel on the DSI link, once it has attached to the host, and
	 * whether the CRTC shows anything: the panel is on exactly while
	 * both hold.  The lock orders the panel's attach against the CRTC's
	 * enable and disable, which a nonblocking commit runs without the
	 * modeset locks.
	 */
	struct mutex panel_lock;
	struct drm_panel *drm_panel;
	bool crtc_on;

	/*
	 * The link's PLL, gate and reset and the misc block, all or none: a
	 * head without them stays up across a system sleep.  After a cold
	 * start the link waits in LP-11 for the CRTC to start its video.
	 */
	const struct vita_head *head;
	struct clk *pll;
	struct clk *dsi_clk;
	struct reset_control *dsi_rst;
	struct regmap *misc;
	bool video_pending;

	/*
	 * An HDMI pipe with a bridge on its port (the DevKit's ADV7533)
	 * registers its DRM device only once the bridge has attached to the
	 * DSI host: until then, bound is false and nothing else runs.
	 */
	struct drm_bridge *bridge;
	struct work_struct bind_work;
	bool bound;
	u32 width;
	u32 height;
	u32 dst_x;
	u32 dst_y;
};

static inline struct vita_drm_device *drm_to_vita(struct drm_device *drm)
{
	return container_of(drm, struct vita_drm_device, drm);
}

static inline struct vita_drm_device *crtc_to_vita(struct drm_crtc *crtc)
{
	return container_of(crtc, struct vita_drm_device, crtc);
}

static inline struct vita_drm_device *conn_to_vita(struct drm_connector *conn)
{
	return container_of(conn, struct vita_drm_device, connector);
}

/* Primary Plane A RGB formats */
static const u32 vita_primary_formats[] = {
	DRM_FORMAT_XRGB8888, DRM_FORMAT_ARGB8888, DRM_FORMAT_XBGR8888,
	DRM_FORMAT_ABGR8888, DRM_FORMAT_RGB565,	  DRM_FORMAT_BGR565,
};

/* Overlay Plane B YUV + RGB formats (hardware CSC + bilinear scaling) */
static const u32 vita_overlay_formats[] = {
	DRM_FORMAT_NV12,     DRM_FORMAT_YUV420,	  DRM_FORMAT_YVU420,
	DRM_FORMAT_XRGB8888, DRM_FORMAT_ARGB8888, DRM_FORMAT_XBGR8888,
	DRM_FORMAT_ABGR8888, DRM_FORMAT_RGB565,	  DRM_FORMAT_BGR565,
};

/* BT.709 YCbCr limited-range to full-range RGB CSC matrix (as libbaremetal programs it) */
static const u32 vita_csc0_bt709_regs[] = {
	0x0040, /* +0x104: post_add_0 (Y - 16 in 10-bit) */
	0x0202, /* +0x108: post_add_1_2 (Cb/Cr - 128 in 10-bit) */
	0x0254, 0x0000, 0x0395, /* R row */
	0x0254, 0x0F93, 0x0EF0, /* G row */
	0x0254, 0x0439, 0x0000, /* B row */
};

static const u32 vita_csc1_studio_regs[] = {
	0x0040, 0x0040, 0x01B7, 0x0000, 0x0000, 0x0000, 0x01B7, 0x0000,
	0x0000, 0x0000, 0x01B7, 0x03AC, 0x0040, 0x03AC, 0x0040,
};

static u32 vita_drm_to_iftu_fmt(u32 fourcc)
{
	switch (fourcc) {
	case DRM_FORMAT_NV12:
		return IFTU_FMT_NV12;
	case DRM_FORMAT_YUV420:
	case DRM_FORMAT_YVU420:
		return IFTU_FMT_YUV420;
	case DRM_FORMAT_XRGB8888:
	case DRM_FORMAT_ARGB8888:
		return IFTU_FMT_RGBX8888;
	case DRM_FORMAT_XBGR8888:
	case DRM_FORMAT_ABGR8888:
		return IFTU_FMT_BGRX8888;
	case DRM_FORMAT_RGB565:
		return IFTU_FMT_RGB565;
	case DRM_FORMAT_BGR565:
		return IFTU_FMT_BGR565;
	default:
		return IFTU_FMT_RGBX8888;
	}
}

static void vita_iftu_init_overlay_csc(struct vita_drm_device *vdev)
{
	void __iomem *regs = vdev->plane_regs + IFTU_PLANE_OFFSET(1);
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(vita_csc0_bt709_regs); i++)
		writel(vita_csc0_bt709_regs[i],
		       regs + IFTU_PLANE_CSC0_BASE + i * 4U);

	for (i = 0; i < ARRAY_SIZE(vita_csc1_studio_regs); i++)
		writel(vita_csc1_studio_regs[i],
		       regs + IFTU_PLANE_CSC1_BASE + i * 4U);

	writel(0x108U, regs + IFTU_PLANE_DITHER_CTRL);
	writel(0U, regs + IFTU_PLANE_ALPHA_VALUE);
	writel(1U, regs + IFTU_PLANE_ALPHA_CTRL);
	writel(1U, regs + IFTU_PLANE_CSC_CTRL);
	writel(0U, regs + IFTU_PLANE_CSC_MODE);
	writel(3U, regs + IFTU_PLANE_CSC_COMMIT);

	/* Ensure Plane B starts disabled in both shadow banks */
	writel(1U, regs + IFTU_CFG_BASE(0) + IFTU_CFG_CTRL);
	writel(1U, regs + IFTU_CFG_BASE(1) + IFTU_CFG_CTRL);
	/* The overlay banks must be disabled before the plane is used. */
	wmb();
}

static void vita_iftu_disable_plane(struct vita_drm_device *vdev,
				    unsigned int idx)
{
	void __iomem *regs = vdev->plane_regs + IFTU_PLANE_OFFSET(idx);
	unsigned long flags;
	u32 stat, active_cfg, next_cfg, ctrl2;

	spin_lock_irqsave(&vdev->hw_lock, flags);

	stat = readl(regs + IFTU_PLANE_STATUS);
	active_cfg = (stat >> 1) & 1U;
	next_cfg = active_cfg ^ 1U;

	writel(1U, regs + IFTU_CFG_BASE(next_cfg) + IFTU_CFG_CTRL);
	writel(1U, regs + IFTU_CFG_BASE(active_cfg) + IFTU_CFG_CTRL);
	if (idx == 1U) {
		/* Never touch Plane A (P0) alpha; reset only Plane B (P1) to 0% alpha */
		writel(0U, regs + IFTU_PLANE_ALPHA_VALUE);
		writel(1U, regs + IFTU_PLANE_ALPHA_CTRL);
		writel(3U, regs + IFTU_PLANE_CSC_COMMIT);
	}
	/* The bank must be complete before it is selected or enabled. */
	wmb();

	writel(next_cfg, vdev->creg_regs + IFTU_CREG_CFG_SEL(idx));
	if (idx == 1U) {
		writel(IFTU_BLEND_PLANE_A_ONLY,
		       vdev->creg_regs + IFTU_CREG_ALPHA_BLEND);
		ctrl2 = (readl(vdev->creg_regs + IFTU_CREG_CTRL2) &
			 ~IFTU_CREG_CTRL2_P1_EN) |
			IFTU_CREG_CTRL2_ALPHA_EN;
		writel(ctrl2, vdev->creg_regs + IFTU_CREG_CTRL2);
	}
	(void)readl(vdev->creg_regs + IFTU_CREG_CFG_SEL(idx));

	spin_unlock_irqrestore(&vdev->hw_lock, flags);
}

/* Whether the overlay blends by its pixels' alpha rather than its own */
static bool vita_overlay_pixel_alpha(const struct drm_plane_state *pstate)
{
	return pstate->fb && pstate->fb->format->has_alpha &&
	       pstate->pixel_blend_mode != DRM_MODE_BLEND_PIXEL_NONE;
}

static void vita_iftu_commit_plane(struct vita_drm_device *vdev,
				   unsigned int idx,
				   struct drm_plane_state *pstate)
{
	void __iomem *regs = vdev->plane_regs + IFTU_PLANE_OFFSET(idx);
	struct drm_framebuffer *fb = pstate->fb;
	struct drm_gem_dma_object *gem0, *gem1, *gem2;
	u32 fourcc, iftu_fmt, stat, active_cfg, next_cfg, base, ctrl2;
	u32 crop_x, crop_y, crop_w, crop_h;
	u32 dst_x, dst_y, dst_w, dst_h;
	u32 aligned_w, aligned_h, vbot_pad, hright_pad;
	u32 scale_w, scale_h, leftover_stride = 0, leftover_align = 0;
	u32 paddr0 = 0, paddr1 = 0, paddr2 = 0;
	unsigned long flags;

	if (!fb || !pstate->visible) {
		vita_iftu_disable_plane(vdev, idx);
		return;
	}

	fourcc = fb->format->format;
	iftu_fmt = vita_drm_to_iftu_fmt(fourcc);

	crop_x = pstate->src.x1 >> 16;
	crop_y = pstate->src.y1 >> 16;
	crop_w = max_t(u32, 2U, drm_rect_width(&pstate->src) >> 16);
	crop_h = max_t(u32, 2U, drm_rect_height(&pstate->src) >> 16);

	dst_x = vdev->dst_x + max_t(int, 0, pstate->dst.x1);
	dst_y = vdev->dst_y + max_t(int, 0, pstate->dst.y1);
	dst_w = max_t(u32, 1U, drm_rect_width(&pstate->dst));
	dst_h = max_t(u32, 1U, drm_rect_height(&pstate->dst));

	gem0 = drm_fb_dma_get_gem_obj(fb, 0);
	if (!gem0)
		return;

	if (fourcc == DRM_FORMAT_NV12) {
		crop_x &= ~1U;
		crop_y &= ~1U;
		crop_w = max_t(u32, 2U, crop_w & ~1U);
		crop_h = max_t(u32, 2U, crop_h & ~1U);
		aligned_w = ALIGN(crop_w, 16U);
		aligned_h = ALIGN(crop_h, 8U);

		gem1 = drm_fb_dma_get_gem_obj(fb, 1);
		if (!gem1)
			gem1 = gem0;

		paddr0 = (u32)gem0->dma_addr + fb->offsets[0] +
			 crop_y * fb->pitches[0] + crop_x;
		paddr1 = (u32)gem1->dma_addr + fb->offsets[1] +
			 (crop_y / 2U) * fb->pitches[1] + crop_x;
		paddr2 = 0;
		leftover_stride = (fb->pitches[0] > aligned_w) ?
					  (fb->pitches[0] - aligned_w) :
					  0U;
		leftover_align = (aligned_w >> 1) & 0xFU;
	} else if (fourcc == DRM_FORMAT_YUV420 || fourcc == DRM_FORMAT_YVU420) {
		u32 u_addr, v_addr;

		crop_x &= ~1U;
		crop_y &= ~1U;
		crop_w = max_t(u32, 2U, crop_w & ~1U);
		crop_h = max_t(u32, 2U, crop_h & ~1U);
		aligned_w = ALIGN(crop_w, 16U);
		aligned_h = ALIGN(crop_h, 8U);

		gem1 = drm_fb_dma_get_gem_obj(fb, 1);
		gem2 = drm_fb_dma_get_gem_obj(fb, 2);
		if (!gem1)
			gem1 = gem0;
		if (!gem2)
			gem2 = gem0;

		paddr0 = (u32)gem0->dma_addr + fb->offsets[0] +
			 crop_y * fb->pitches[0] + crop_x;
		u_addr = (u32)gem1->dma_addr + fb->offsets[1] +
			 (crop_y / 2U) * fb->pitches[1] + (crop_x / 2U);
		v_addr = (u32)gem2->dma_addr + fb->offsets[2] +
			 (crop_y / 2U) * fb->pitches[2] + (crop_x / 2U);

		if (fourcc == DRM_FORMAT_YVU420) {
			paddr1 = v_addr;
			paddr2 = u_addr;
		} else {
			paddr1 = u_addr;
			paddr2 = v_addr;
		}
		leftover_stride = (fb->pitches[0] > aligned_w) ?
					  (fb->pitches[0] - aligned_w) :
					  0U;
		leftover_align = (aligned_w >> 1) & 0xFU;
	} else {
		u32 cpp = fb->format->cpp[0];
		u32 row_bytes;

		aligned_w = ALIGN(crop_w, 16U);
		aligned_h = ALIGN(crop_h, 8U);
		row_bytes = aligned_w * cpp;

		paddr0 = (u32)gem0->dma_addr + fb->offsets[0] +
			 crop_y * fb->pitches[0] + crop_x * cpp;
		paddr1 = 0;
		paddr2 = 0;
		leftover_stride = (fb->pitches[0] > row_bytes) ?
					  (fb->pitches[0] - row_bytes) :
					  0U;
		leftover_align = 0U;
	}

	vbot_pad = aligned_h - crop_h;
	hright_pad = aligned_w - crop_w;
	scale_w = DIV_ROUND_UP(crop_w << 16, dst_w);
	scale_h = DIV_ROUND_UP(crop_h << 16, dst_h);

	spin_lock_irqsave(&vdev->hw_lock, flags);

	stat = readl(regs + IFTU_PLANE_STATUS);
	active_cfg = (stat >> 1) & 1U;
	next_cfg = active_cfg ^ 1U;
	base = IFTU_CFG_BASE(next_cfg);

	writel(paddr0, regs + base + IFTU_CFG_FB_PADDR0);
	writel(paddr1, regs + base + IFTU_CFG_FB_PADDR1);
	writel(paddr2, regs + base + IFTU_CFG_FB_PADDR2);
	writel(0U, regs + base + IFTU_CFG_UNK20);
	writel(0U, regs + base + IFTU_CFG_SRC_X);
	writel(0U, regs + base + IFTU_CFG_SRC_Y);
	writel(iftu_fmt, regs + base + IFTU_CFG_PIXELFMT);
	writel(aligned_w, regs + base + IFTU_CFG_WIDTH);
	writel(aligned_h, regs + base + IFTU_CFG_HEIGHT);
	writel(leftover_stride, regs + base + IFTU_CFG_LEFTOVER_STRIDE);
	writel(leftover_align, regs + base + IFTU_CFG_LEFTOVER_ALIGN);
	writel(0U, regs + base + IFTU_CFG_VTOP_PAD);
	writel(vbot_pad, regs + base + IFTU_CFG_VBOT_PAD);
	writel(0U, regs + base + IFTU_CFG_HLEFT_PAD);
	writel(hright_pad, regs + base + IFTU_CFG_HRIGHT_PAD);
	writel(0x2000U, regs + base + IFTU_CFG_DST_FMT);
	writel(vdev->dst_x + vdev->width, regs + base + IFTU_CFG_MAX_DST_W);
	writel(vdev->dst_y + vdev->height, regs + base + IFTU_CFG_MAX_DST_H);
	writel(scale_w, regs + base + IFTU_CFG_SCALE_W);
	writel(scale_h, regs + base + IFTU_CFG_SCALE_H);
	writel(dst_x, regs + base + IFTU_CFG_DST_X);
	writel(dst_y, regs + base + IFTU_CFG_DST_Y);
	writel(0U, regs + base + IFTU_CFG_CLIP_X);
	writel(0U, regs + base + IFTU_CFG_CLIP_Y);
	writel(0U, regs + base + IFTU_CFG_CTRL);

	if (idx == 1U) {
		u32 alpha8 = pstate->alpha >> 8, blend = IFTU_BLEND_COVERAGE;
		bool is_yuv = (fourcc == DRM_FORMAT_NV12 ||
			       fourcc == DRM_FORMAT_YUV420 ||
			       fourcc == DRM_FORMAT_YVU420);
		bool pixel_alpha = vita_overlay_pixel_alpha(pstate);

		/*
		 * Plane B's alpha is the pixels' (+0xA0 = 1) or the plane's
		 * (+0x8C), never both (vita_overlay_atomic_check); plane A's
		 * alpha registers stay as they are. A constant alpha blends by
		 * coverage, which at 0xff shows plane B alone.
		 */
		if (pixel_alpha && pstate->pixel_blend_mode == DRM_MODE_BLEND_PREMULTI)
			blend = IFTU_BLEND_PREMULTI;
		writel(is_yuv ? 1U : 0U, regs + IFTU_PLANE_CSC_CTRL);
		writel(0U, regs + IFTU_PLANE_CSC_MODE);
		writel(pixel_alpha ? 0U : alpha8, regs + IFTU_PLANE_ALPHA_VALUE);
		writel(pixel_alpha ? 1U : 0U, regs + IFTU_PLANE_ALPHA_CTRL);
		writel(3U, regs + IFTU_PLANE_CSC_COMMIT);

		writel(blend, vdev->creg_regs + IFTU_CREG_ALPHA_BLEND);
		ctrl2 = readl(vdev->creg_regs + IFTU_CREG_CTRL2) |
			IFTU_CREG_CTRL2_ALPHA_EN;
		writel(ctrl2, vdev->creg_regs + IFTU_CREG_CTRL2);
	}

	/* The bank must be complete before it is selected or enabled. */
	wmb();
	writel(next_cfg, vdev->creg_regs + IFTU_CREG_CFG_SEL(idx));
	(void)readl(vdev->creg_regs + IFTU_CREG_CFG_SEL(idx));

	spin_unlock_irqrestore(&vdev->hw_lock, flags);
}

static int vita_primary_atomic_check(struct drm_plane *plane,
				     struct drm_atomic_state *state)
{
	struct drm_plane_state *new_pstate =
		drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *crtc_state;

	if (!new_pstate->crtc)
		return 0;

	crtc_state = drm_atomic_get_new_crtc_state(state, new_pstate->crtc);
	return drm_atomic_helper_check_plane_state(new_pstate, crtc_state,
						   DRM_PLANE_NO_SCALING,
						   DRM_PLANE_NO_SCALING, false,
						   true);
}

static void vita_primary_atomic_update(struct drm_plane *plane,
				       struct drm_atomic_state *state)
{
	struct vita_drm_device *vdev = drm_to_vita(plane->dev);
	struct drm_plane_state *new_pstate =
		drm_atomic_get_new_plane_state(state, plane);

	vita_iftu_commit_plane(vdev, 0U, new_pstate);
}

static void vita_primary_atomic_disable(struct drm_plane *plane,
					struct drm_atomic_state *state)
{
	struct vita_drm_device *vdev = drm_to_vita(plane->dev);

	vita_iftu_disable_plane(vdev, 0U);
}

static const struct drm_plane_helper_funcs vita_primary_helper_funcs = {
	.atomic_check = vita_primary_atomic_check,
	.atomic_update = vita_primary_atomic_update,
	.atomic_disable = vita_primary_atomic_disable,
};

static int vita_overlay_atomic_check(struct drm_plane *plane,
				     struct drm_atomic_state *state)
{
	struct drm_plane_state *new_pstate =
		drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *crtc_state;
	int ret;

	if (!new_pstate->crtc)
		return 0;

	/* The plane blends with its pixels' alpha or its own, not both. */
	if (vita_overlay_pixel_alpha(new_pstate) &&
	    new_pstate->alpha != DRM_BLEND_ALPHA_OPAQUE)
		return -EINVAL;

	crtc_state = drm_atomic_get_new_crtc_state(state, new_pstate->crtc);
	ret = drm_atomic_helper_check_plane_state(
		new_pstate, crtc_state, (1 << 16) / 8, (8 << 16), true, true);
	if (ret || !new_pstate->visible || vita_overlay_pixel_alpha(new_pstate))
		return ret;

	/*
	 * The plane's own alpha is also that of its background, which fills
	 * the screen around it: refuse it unless the plane covers the CRTC.
	 * Pixel alpha, which every scanned format carries (a format without
	 * alpha bits scans as transparent), leaves the background clear.
	 */
	if (new_pstate->dst.x1 != 0 || new_pstate->dst.y1 != 0 ||
	    drm_rect_width(&new_pstate->dst) != crtc_state->mode.hdisplay ||
	    drm_rect_height(&new_pstate->dst) != crtc_state->mode.vdisplay)
		return -EINVAL;
	return 0;
}

static void vita_overlay_atomic_update(struct drm_plane *plane,
				       struct drm_atomic_state *state)
{
	struct vita_drm_device *vdev = drm_to_vita(plane->dev);
	struct drm_plane_state *new_pstate =
		drm_atomic_get_new_plane_state(state, plane);

	vita_iftu_commit_plane(vdev, 1U, new_pstate);
}

static void vita_overlay_atomic_disable(struct drm_plane *plane,
					struct drm_atomic_state *state)
{
	struct vita_drm_device *vdev = drm_to_vita(plane->dev);

	vita_iftu_disable_plane(vdev, 1U);
}

static const struct drm_plane_helper_funcs vita_overlay_helper_funcs = {
	.atomic_check = vita_overlay_atomic_check,
	.atomic_update = vita_overlay_atomic_update,
	.atomic_disable = vita_overlay_atomic_disable,
};

static const struct drm_plane_funcs vita_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.reset = drm_atomic_helper_plane_reset,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
};

static irqreturn_t vita_drm_irq_handler(int irq, void *data)
{
	struct vita_drm_device *vdev = data;
	u32 stat = readl(vdev->dsi_regs + DSI_REG_IRQ_STATUS);

	if (!stat)
		return IRQ_NONE;

	writel(stat, vdev->dsi_regs + DSI_REG_IRQ_STATUS);
	(void)readl(vdev->dsi_regs + DSI_REG_IRQ_STATUS);

	if (stat & DSI_IRQ_VBLANK_BIT)
		drm_crtc_handle_vblank(&vdev->crtc);

	return IRQ_HANDLED;
}

static int vita_crtc_enable_vblank(struct drm_crtc *crtc)
{
	struct vita_drm_device *vdev = crtc_to_vita(crtc);
	unsigned long flags;
	u32 stale, en;

	spin_lock_irqsave(&vdev->hw_lock, flags);
	stale = readl(vdev->dsi_regs + DSI_REG_IRQ_STATUS);
	writel(stale, vdev->dsi_regs + DSI_REG_IRQ_STATUS);
	en = readl(vdev->dsi_regs + DSI_REG_IRQ_ENABLE);
	writel(en | DSI_IRQ_VBLANK_BIT, vdev->dsi_regs + DSI_REG_IRQ_ENABLE);
	(void)readl(vdev->dsi_regs + DSI_REG_IRQ_ENABLE);
	spin_unlock_irqrestore(&vdev->hw_lock, flags);

	return 0;
}

static void vita_crtc_disable_vblank(struct drm_crtc *crtc)
{
	struct vita_drm_device *vdev = crtc_to_vita(crtc);
	unsigned long flags;
	u32 en;

	spin_lock_irqsave(&vdev->hw_lock, flags);
	en = readl(vdev->dsi_regs + DSI_REG_IRQ_ENABLE);
	writel(en & ~DSI_IRQ_VBLANK_BIT, vdev->dsi_regs + DSI_REG_IRQ_ENABLE);
	(void)readl(vdev->dsi_regs + DSI_REG_IRQ_ENABLE);
	spin_unlock_irqrestore(&vdev->hw_lock, flags);
}

static enum drm_mode_status
vita_crtc_mode_valid(struct drm_crtc *crtc, const struct drm_display_mode *mode)
{
	struct vita_drm_device *vdev = crtc_to_vita(crtc);

	if (mode->hdisplay != vdev->width || mode->vdisplay != vdev->height)
		return MODE_BAD;

	return MODE_OK;
}

/*
 * The head's cold start and stop, as the PSVitaAOSP kernel's display driver
 * runs them: the link's PLL, gate and reset, the D-PHY table and the
 * sequencer program that bring the link up in LP-11, the planes blank, and
 * the video timing that starts the stream.  Each panel kind has its own.
 */
struct vita_dsi_reg {
	u16 reg;
	u32 val;
};

struct vita_head {
	unsigned int link; /* DSI0 or DSI1 */
	unsigned int lanes;
	unsigned long hs_rate;
	const u32 *phy[2]; /* by SoC revision: before and from 0x100 */
	const u32 *program;
	unsigned int program_len;
	const struct vita_dsi_reg *timing;
	unsigned int timing_len;
	bool clk_continuous;
	const u32 *csc0; /* plane A's two matrices, as vita_csc0_bt709_regs */
	const u32 *csc1;
};

static const u32 vita_oled_phy_rev0[9] = {
	0x2bcf, 0x0006, 0x0f05, 0x0001, 0x0806, 0x4906, 0x0016, 0x0003, 0x0020,
};

static const u32 vita_oled_phy_rev1[9] = {
	0x2bcf, 0x0006, 0x1007, 0x0001, 0x0808, 0x4906, 0x0016, 0x0003, 0x0020,
};

static const u32 vita_oled_program[] = {
	0x0407ffff, 0xa3000082, 0x28000004, 0x10000001, 0x400b4019,
	0x0402002c, 0x28000001, 0x10000021, 0x400b4019, 0x0403021f,
	0x28000001, 0x10000021, 0x40000219, 0x400b403e, 0x04020003,
	0x28000001, 0x10000021, 0x400b4019, 0x0c000000,
};

static const struct vita_dsi_reg vita_oled_timing[] = {
	{ 0x004, 0x00000000 }, { 0x008, 0x00000c4e }, { 0x00c, 0x00000252 },
	{ 0x010, 0x00010001 }, { 0x014, 0x00d20c13 }, { 0x01c, 0x002e024f },
	{ 0x024, 0x00c60001 }, { 0x02c, 0x00010001 }, { 0x030, 0x00040c4e },
	{ 0x03c, 0x00000001 }, { 0x040, 0x014f0026 }, { 0x05c, 0x00010001 },
	{ 0x060, 0x002e0001 }, { 0x06c, 0x41570001 }, { 0x070, 0x00000000 },
};

static const u32 vita_lcd_phy[9] = {
	0x2bcf, 0x0006, 0x1108, 0x0001, 0x0809, 0x4906, 0x0065, 0x0003, 0x0020,
};

static const u32 vita_lcd_program[] = {
	0x0407ffff, 0xa3000082, 0x28000004, 0x10000001, 0x400b7819,
	0x04020023, 0x28000001, 0x10000021, 0x400b7819, 0x0403021f,
	0x28000001, 0x10000021, 0x40003219, 0x400b403e, 0x04020003,
	0x28000001, 0x10000021, 0x400b7819, 0x0c000000,
};

static const struct vita_dsi_reg vita_lcd_timing[] = {
	{ 0x004, 0x00000000 }, { 0x008, 0x00000d20 }, { 0x00c, 0x00000249 },
	{ 0x010, 0x00010001 }, { 0x014, 0x00480b89 }, { 0x01c, 0x00250246 },
	{ 0x024, 0x000c0001 }, { 0x02c, 0x00010001 }, { 0x030, 0x00040d20 },
	{ 0x03c, 0x00000001 }, { 0x040, 0x0142001d }, { 0x05c, 0x00010001 },
	{ 0x060, 0x00250001 }, { 0x06c, 0x41490001 }, { 0x070, 0x00000000 },
};

static const u32 vita_hdmi_phy[9] = {
	0x39f5, 0x0007, 0x1507, 0x0005, 0x0507, 0x4871, 0x000b, 0x0000, 0x0020,
};

static const u32 vita_hdmi_program[] = {
	0x040dffff, 0xa30000a4, 0x28000004, 0x10000001, 0x28000002, 0x10000031,
	0x04030003, 0x28000001, 0x10000021, 0x28000002, 0x10000031, 0x28000008,
	0x10000011, 0x28000002, 0x10000031, 0x04030012, 0x28000001, 0x10000021,
	0x28000002, 0x10000031, 0x040502cf, 0x28000001, 0x10000021, 0x28000002,
	0x10000031, 0x28000010, 0x400f003e, 0x04030004, 0x28000001, 0x10000021,
	0x28000002, 0x10000031, 0x0c000000,
};

static const struct vita_dsi_reg vita_hdmi_timing[] = {
	{ 0x004, 0x00000000 }, { 0x008, 0x00000ce4 }, { 0x00c, 0x000002ee },
	{ 0x010, 0x00010001 }, { 0x014, 0x02080c09 }, { 0x01c, 0x001902ea },
	{ 0x024, 0x00500001 }, { 0x02c, 0x00010001 }, { 0x030, 0x00050ce4 },
	{ 0x03c, 0x00000001 }, { 0x040, 0x01880011 }, { 0x05c, 0x00010001 },
	{ 0x060, 0x00190001 }, { 0x06c, 0x41900001 }, { 0x070, 0x00000000 },
};

/* The panel's plane A: full-range RGB out, no offsets */
static const u32 vita_panel_csc0[] = {
	0x0000, 0x0202, 0x0200, 0x0000, 0x0326, 0x0200,
	0x0FA1, 0x0F11, 0x0200, 0x03B6, 0x0000,
};

static const u32 vita_panel_csc1[] = {
	0x0000, 0x0000, 0x0200, 0x0000, 0x0000, 0x0000, 0x0200, 0x0000,
	0x0000, 0x0000, 0x0200, 0x03FF, 0x0000, 0x03FF, 0x0000,
};

/* HDMI's plane A: scaled into 16-235, the offset left to plane B */
static const u32 vita_hdmi_csc1[] = {
	0x0000, 0x0000, 0x01B7, 0x0000, 0x0000, 0x0000, 0x01B7, 0x0000,
	0x0000, 0x0000, 0x01B7, 0x03AC, 0x0000, 0x03AC, 0x0000,
};

static const struct vita_head vita_heads[] = {
	[VITA_PANEL_OLED] = {
		.link = 0,
		.lanes = 2,
		.hs_rate = 224310000,
		.phy = { vita_oled_phy_rev0, vita_oled_phy_rev1 },
		.program = vita_oled_program,
		.program_len = ARRAY_SIZE(vita_oled_program),
		.timing = vita_oled_timing,
		.timing_len = ARRAY_SIZE(vita_oled_timing),
		.csc0 = vita_panel_csc0,
		.csc1 = vita_panel_csc1,
	},
	[VITA_PANEL_LCD] = {
		.link = 0,
		.lanes = 2,
		.hs_rate = 235640000,
		.phy = { vita_lcd_phy, vita_lcd_phy },
		.program = vita_lcd_program,
		.program_len = ARRAY_SIZE(vita_lcd_program),
		.timing = vita_lcd_timing,
		.timing_len = ARRAY_SIZE(vita_lcd_timing),
		.csc0 = vita_panel_csc0,
		.csc1 = vita_panel_csc1,
	},
	[VITA_PANEL_HDMI] = {
		.link = 1,
		.lanes = 3,
		.hs_rate = 296703000,
		.phy = { vita_hdmi_phy, vita_hdmi_phy },
		.program = vita_hdmi_program,
		.program_len = ARRAY_SIZE(vita_hdmi_program),
		.timing = vita_hdmi_timing,
		.timing_len = ARRAY_SIZE(vita_hdmi_timing),
		.clk_continuous = true,
		.csc0 = vita_csc0_bt709_regs,
		.csc1 = vita_hdmi_csc1,
	},
};

/* The link up in LP-11: its lanes, the D-PHY table, the sequencer program */
static void vita_dsi_link_up(struct vita_drm_device *vdev, u32 soc_rev)
{
	const struct vita_head *head = vdev->head;
	void __iomem *dsi = vdev->dsi_regs;
	const u32 *phy = head->phy[soc_rev > 0xff];
	unsigned int i;

	writel(0, dsi + DSI_REG_IRQ_ENABLE);
	writel(1, dsi + DSI_REG_SEQ_RESET);
	if (soc_rev)
		for (i = 0; i <= head->lanes; i++)
			writel((readl(dsi + DSI_REG_LANE_CFG(i)) & ~3U) | 2U,
			       dsi + DSI_REG_LANE_CFG(i));
	for (i = 0; i <= head->lanes; i++)
		writel(0x200, dsi + DSI_REG_LANE(i));
	for (i = 0; i < 9; i++)
		writel(phy[i], dsi + DSI_REG_PHY_TABLE + i * 4U);
	writel(phy[1] | phy[1] << 16, dsi + DSI_REG_PHY_83C);
	writel(GENMASK(head->lanes, 0), dsi + DSI_REG_PHY_LANES);
	writel(0, dsi + DSI_REG_PHY_CLK_CONT);
	writel(1, dsi + DSI_REG_PHY_START);
	writel(0xffffffff, dsi + DSI_REG_SEQ_CLEAR);
	for (i = 0; i < head->program_len; i++)
		writel(head->program[i], dsi + DSI_REG_SEQ_FIFO);
	writel(1, dsi + DSI_REG_SEQ_RUN);
}

/* The video stream; the vblank interrupt stays the CRTC's to enable. */
static void vita_dsi_video_on(struct vita_drm_device *vdev)
{
	const struct vita_head *head = vdev->head;
	void __iomem *dsi = vdev->dsi_regs;
	unsigned int i;

	for (i = 0; i < head->timing_len; i++)
		writel(head->timing[i].val, dsi + head->timing[i].reg);
	writel(readl(dsi + DSI_REG_IRQ_STATUS), dsi + DSI_REG_IRQ_STATUS);
	writel(head->clk_continuous, dsi + DSI_REG_PHY_CLK_CONT);
	writel(0xffffffff, dsi + DSI_REG_SEQ_COMMIT);
	writel(1, dsi + DSI_REG_START);
}

/* The video's end, a blanking packet, then the link down */
static void vita_dsi_link_down(struct vita_drm_device *vdev)
{
	unsigned int lanes = vdev->head->lanes, i;
	void __iomem *dsi = vdev->dsi_regs;
	u32 v;

	writel(0, dsi + DSI_REG_IRQ_ENABLE);
	writel(12, dsi + DSI_REG_SEQ_MODE);
	readl(dsi + DSI_REG_SEQ_MODE);
	writel(readl(dsi + DSI_REG_SEQ_STATUS), dsi + DSI_REG_SEQ_ACK);
	if (readl_poll_timeout(dsi + DSI_REG_SEQ_STATUS, v, !(v & DSI_SEQ_HS_DONE), 10, 50000))
		drm_warn(&vdev->drm, "DSI sequencer did not go idle (%#x)\n", v);
	writel(lanes == 3 ? 0xa30000a4 : 0xa30000a2, dsi + DSI_REG_SEQ_FIFO);
	writel(0x40000019, dsi + DSI_REG_SEQ_FIFO);
	writel(lanes == 3 ? 0x30000079 : 0x30000039, dsi + DSI_REG_SEQ_FIFO);
	writel(0xa6002000, dsi + DSI_REG_SEQ_FIFO);
	writel(0x18000001, dsi + DSI_REG_SEQ_FIFO);
	writel(0xffffffff, dsi + DSI_REG_SEQ_COMMIT);
	if (readl_poll_timeout(dsi + DSI_REG_SEQ_STATUS, v, v & DSI_SEQ_HS_DONE, 10, 50000))
		drm_warn(&vdev->drm, "DSI blanking packet not sent (%#x)\n", v);
	writel(0xffffffff, dsi + DSI_REG_SEQ_CLEAR);
	writel(DSI_SEQ_HS_DONE, dsi + DSI_REG_SEQ_ACK);
	writel(12, dsi + DSI_REG_SEQ_MODE);
	readl(dsi + DSI_REG_SEQ_MODE);
	writel(0, dsi + DSI_REG_START);
	readl(dsi + DSI_REG_START);

	msleep(42);

	if (readl_poll_timeout(dsi + DSI_REG_BUSY, v, !(v & 0xf), 10, 100000))
		drm_warn(&vdev->drm, "DSI still busy (%#x)\n", v);
	writel(0xffffffff, dsi + DSI_REG_SEQ_CLEAR);
	for (i = 0; i <= lanes; i++)
		writel(1, dsi + DSI_REG_LANE(i));
	writel(0, dsi + DSI_REG_PHY_LANES);
	writel(1, dsi + DSI_REG_PHY_START);
	readl(dsi + 0x410);
}

/* A plane blank in both banks at the head's size, with its matrices */
static void vita_iftu_plane_cold(struct vita_drm_device *vdev, unsigned int idx,
				 const u32 *csc0, const u32 *csc1)
{
	void __iomem *regs = vdev->plane_regs + IFTU_PLANE_OFFSET(idx);
	unsigned int b, i;

	writel(0x108, regs + IFTU_PLANE_DITHER_CTRL);
	writel(1, regs + IFTU_PLANE_CSC_MODE);
	for (i = 0; i < ARRAY_SIZE(vita_csc0_bt709_regs); i++)
		writel(csc0[i], regs + IFTU_PLANE_CSC0_BASE + i * 4U);
	for (i = 0; i < ARRAY_SIZE(vita_csc1_studio_regs); i++)
		writel(csc1[i], regs + IFTU_PLANE_CSC1_BASE + i * 4U);
	writel(0, regs + IFTU_PLANE_BG_Y);
	writel(0, regs + IFTU_PLANE_BG_CB);
	writel(0, regs + IFTU_PLANE_BG_CR);
	writel(0xff, regs + IFTU_PLANE_ALPHA_VALUE);
	writel(0, regs + IFTU_PLANE_ALPHA_CTRL);

	for (b = 0; b < 2; b++) {
		void __iomem *cfg = regs + IFTU_CFG_BASE(b);

		writel(IFTU_FMT_BGRX8888_MULT, cfg + IFTU_CFG_DST_FMT);
		writel(vdev->width, cfg + IFTU_CFG_MAX_DST_W);
		writel(vdev->height, cfg + IFTU_CFG_MAX_DST_H);
		writel(1, cfg + IFTU_CFG_CTRL);
		writel(IFTU_FMT_BGRX8888, cfg + IFTU_CFG_PIXELFMT);
		writel(vdev->width, cfg + IFTU_CFG_WIDTH);
		writel(vdev->height, cfg + IFTU_CFG_HEIGHT);
		writel(0, cfg + IFTU_CFG_VTOP_PAD);
		writel(0, cfg + IFTU_CFG_VBOT_PAD);
		writel(0, cfg + IFTU_CFG_HLEFT_PAD);
		writel(0, cfg + IFTU_CFG_HRIGHT_PAD);
		writel(0x10000, cfg + IFTU_CFG_SCALE_W);
		writel(0x10000, cfg + IFTU_CFG_SCALE_H);
	}
}

static void vita_iftu_plane_off(struct vita_drm_device *vdev, unsigned int idx)
{
	void __iomem *regs = vdev->plane_regs + IFTU_PLANE_OFFSET(idx);

	writel(1, regs + IFTU_CFG_BASE(0) + IFTU_CFG_CTRL);
	writel(1, regs + IFTU_CFG_BASE(1) + IFTU_CFG_CTRL);
	writel(0, regs + IFTU_PLANE_CSC_COMMIT);
	writel(0, regs + IFTU_PLANE_INT_STATUS);
	readl(regs + IFTU_PLANE_INT_STATUS);
}

static void vita_head_down(struct vita_drm_device *vdev)
{
	unsigned long flags;

	spin_lock_irqsave(&vdev->hw_lock, flags);
	vita_iftu_plane_off(vdev, 0);
	vita_iftu_plane_off(vdev, 1);
	spin_unlock_irqrestore(&vdev->hw_lock, flags);

	vita_dsi_link_down(vdev);
	regmap_write(vdev->misc, PERV_MISC_DSI(vdev->head->link), 1);
	clk_disable_unprepare(vdev->dsi_clk);
	reset_control_assert(vdev->dsi_rst);
	clk_disable_unprepare(vdev->pll);
	vdev->video_pending = false;
}

static int vita_head_up(struct vita_drm_device *vdev)
{
	unsigned long flags;
	u32 soc_rev;
	int ret;

	ret = regmap_read(vdev->misc, PERV_MISC_SOC_REV, &soc_rev);
	if (ret)
		return ret;
	soc_rev &= PERV_MISC_SOC_REV_MASK;

	ret = clk_set_rate(vdev->pll, vdev->head->hs_rate);
	if (ret)
		return ret;
	ret = clk_prepare_enable(vdev->pll);
	if (ret)
		return ret;
	ret = clk_prepare_enable(vdev->dsi_clk);
	if (ret)
		goto err_pll;
	ret = reset_control_deassert(vdev->dsi_rst);
	if (ret)
		goto err_clk;
	regmap_write(vdev->misc, PERV_MISC_DSI(vdev->head->link), 0);
	vita_dsi_link_up(vdev, soc_rev);

	spin_lock_irqsave(&vdev->hw_lock, flags);
	vita_iftu_plane_cold(vdev, 0, vdev->head->csc0, vdev->head->csc1);
	writel(0, vdev->creg_regs + IFTU_CREG_CFG_SEL(0));
	writel(0, vdev->creg_regs + IFTU_CREG_CTRL2);
	writel(1, vdev->creg_regs + IFTU_CREG_CTRL);
	/* Plane A's setup lands before plane B's. */
	mb();
	vita_iftu_plane_cold(vdev, 1, vita_csc0_bt709_regs, vita_csc1_studio_regs);
	writel(IFTU_BLEND_PLANE_A_ONLY, vdev->creg_regs + IFTU_CREG_ALPHA_BLEND);
	writel(0, vdev->creg_regs + IFTU_CREG_CFG_SEL(1));
	writel(IFTU_CREG_CTRL2_ALPHA_EN, vdev->creg_regs + IFTU_CREG_CTRL2);
	writel(1, vdev->creg_regs + IFTU_CREG_CTRL);
	readl(vdev->creg_regs + IFTU_CREG_CTRL);
	spin_unlock_irqrestore(&vdev->hw_lock, flags);
	vita_iftu_init_overlay_csc(vdev);

	vdev->video_pending = true;
	return 0;

err_clk:
	clk_disable_unprepare(vdev->dsi_clk);
err_pll:
	clk_disable_unprepare(vdev->pll);
	return ret;
}

/* A cold head's video starts between the panel's power-up and its display on. */
static void vita_panel_on(struct vita_drm_device *vdev)
{
	int ret = vdev->drm_panel ? drm_panel_prepare(vdev->drm_panel) : 0;

	if (vdev->video_pending) {
		vita_dsi_video_on(vdev);
		vdev->video_pending = false;
	}
	if (!ret && vdev->drm_panel)
		drm_panel_enable(vdev->drm_panel);
}

static void vita_panel_off(struct vita_drm_device *vdev)
{
	drm_panel_disable(vdev->drm_panel);
	drm_panel_unprepare(vdev->drm_panel);
}

static void vita_crtc_atomic_enable(struct drm_crtc *crtc,
				    struct drm_atomic_state *state)
{
	struct vita_drm_device *vdev = crtc_to_vita(crtc);

	drm_crtc_vblank_on(crtc);
	mutex_lock(&vdev->panel_lock);
	vdev->crtc_on = true;
	vita_panel_on(vdev);
	mutex_unlock(&vdev->panel_lock);
}

static void vita_crtc_atomic_disable(struct drm_crtc *crtc,
				     struct drm_atomic_state *state)
{
	struct vita_drm_device *vdev = crtc_to_vita(crtc);

	mutex_lock(&vdev->panel_lock);
	if (vdev->drm_panel)
		vita_panel_off(vdev);
	vdev->crtc_on = false;
	mutex_unlock(&vdev->panel_lock);

	drm_crtc_vblank_off(crtc);
	vita_iftu_disable_plane(vdev, 1U);
	vita_iftu_disable_plane(vdev, 0U);

	if (crtc->state->event && !crtc->state->active) {
		spin_lock_irq(&crtc->dev->event_lock);
		drm_crtc_send_vblank_event(crtc, crtc->state->event);
		crtc->state->event = NULL;
		spin_unlock_irq(&crtc->dev->event_lock);
	}
}

static void vita_crtc_atomic_flush(struct drm_crtc *crtc,
				   struct drm_atomic_state *state)
{
	struct drm_pending_vblank_event *event = crtc->state->event;

	if (event) {
		crtc->state->event = NULL;
		spin_lock_irq(&crtc->dev->event_lock);
		if (drm_crtc_vblank_get(crtc) == 0)
			drm_crtc_arm_vblank_event(crtc, event);
		else
			drm_crtc_send_vblank_event(crtc, event);
		spin_unlock_irq(&crtc->dev->event_lock);
	}
}

static const struct drm_crtc_helper_funcs vita_crtc_helper_funcs = {
	.mode_valid = vita_crtc_mode_valid,
	.atomic_flush = vita_crtc_atomic_flush,
	.atomic_enable = vita_crtc_atomic_enable,
	.atomic_disable = vita_crtc_atomic_disable,
};

static const struct drm_crtc_funcs vita_crtc_funcs = {
	.reset = drm_atomic_helper_crtc_reset,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	.enable_vblank = vita_crtc_enable_vblank,
	.disable_vblank = vita_crtc_disable_vblank,
};

static int vita_connector_get_modes(struct drm_connector *connector)
{
	struct vita_drm_device *vdev = conn_to_vita(connector);
	struct drm_display_mode *mode;

	mode = drm_mode_create(connector->dev);
	if (!mode)
		return 0;

	mode->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	mode->hdisplay = vdev->width;
	mode->vdisplay = vdev->height;

	switch (vdev->panel) {
	case VITA_PANEL_HDMI:
		/* PlayStation TV 1280x720p @ 60 Hz (VIC 4) */
		mode->clock = 74250;
		mode->hsync_start = 1280 + 110;
		mode->hsync_end = 1280 + 110 + 40;
		mode->htotal = 1650;
		mode->vsync_start = 720 + 5;
		mode->vsync_end = 720 + 5 + 5;
		mode->vtotal = 750;
		connector->display_info.width_mm = 0;
		connector->display_info.height_mm = 0;
		break;
	case VITA_PANEL_LCD:
		/* PS Vita 2000 Slim 5.0" LCD 960x544p */
		mode->clock = 46778;
		mode->hsync_start = 960 + 20;
		mode->hsync_end = 960 + 20 + 391;
		mode->htotal = 1375;
		mode->vsync_start = 544 + 4;
		mode->vsync_end = 544 + 4 + 4;
		mode->vtotal = 567;
		connector->display_info.width_mm = 110;
		connector->display_info.height_mm = 62;
		break;
	case VITA_PANEL_OLED:
	default:
		/* PS Vita 1000 5.0" OLED 960x544p */
		mode->clock = 37422;
		mode->hsync_start = 960 + 20;
		mode->hsync_end = 960 + 20 + 66;
		mode->htotal = 1050;
		mode->vsync_start = 544 + 4;
		mode->vsync_end = 544 + 4 + 4;
		mode->vtotal = 594;
		connector->display_info.width_mm = 110;
		connector->display_info.height_mm = 62;
		break;
	}

	drm_mode_set_name(mode);
	drm_mode_probed_add(connector, mode);

	return 1;
}

static const struct drm_connector_helper_funcs vita_connector_helper_funcs = {
	.get_modes = vita_connector_get_modes,
};

static const struct drm_connector_funcs vita_connector_funcs = {
	.reset = drm_atomic_helper_connector_reset,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static const struct drm_mode_config_funcs vita_mode_config_funcs = {
	.fb_create = drm_gem_fb_create,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};


/*
 * A pool outside the kernel's memory map (CDRAM) has no struct pages, which
 * the generic dma-buf export needs to build and map its scatterlist.  Export
 * such buffers as one DMA-address range instead, a peer-to-peer range: only
 * to importers that declare they use nothing but a scatterlist's DMA
 * addresses, and without an IOMMU the address is the physical one.  The
 * CPU's mapping is already write-combined, so there is no cache to maintain.
 */
static int vita_dmabuf_attach(struct dma_buf *dma_buf, struct dma_buf_attachment *attach)
{
	if (!attach->peer2peer)
		return -EOPNOTSUPP;
	return drm_gem_map_attach(dma_buf, attach);
}

static struct sg_table *vita_dmabuf_map(struct dma_buf_attachment *attach,
					enum dma_data_direction dir)
{
	struct drm_gem_dma_object *dma_obj = to_drm_gem_dma_obj(attach->dmabuf->priv);
	struct sg_table *sgt;
	int ret;

	sgt = kzalloc(sizeof(*sgt), GFP_KERNEL);
	if (!sgt)
		return ERR_PTR(-ENOMEM);

	ret = sg_alloc_table(sgt, 1, GFP_KERNEL);
	if (ret) {
		kfree(sgt);
		return ERR_PTR(ret);
	}

	sg_dma_address(sgt->sgl) = dma_obj->dma_addr;
	sg_dma_len(sgt->sgl) = dma_obj->base.size;

	return sgt;
}

static void vita_dmabuf_unmap(struct dma_buf_attachment *attach, struct sg_table *sgt,
			      enum dma_data_direction dir)
{
	sg_free_table(sgt);
	kfree(sgt);
}

static const struct dma_buf_ops vita_dmabuf_ops = {
	.attach = vita_dmabuf_attach,
	.detach = drm_gem_map_detach,
	.map_dma_buf = vita_dmabuf_map,
	.unmap_dma_buf = vita_dmabuf_unmap,
	.release = drm_gem_dmabuf_release,
	.mmap = drm_gem_dmabuf_mmap,
	.vmap = drm_gem_dmabuf_vmap,
	.vunmap = drm_gem_dmabuf_vunmap,
};

static struct dma_buf *vita_gem_prime_export(struct drm_gem_object *obj, int flags)
{
	struct drm_gem_dma_object *dma_obj = to_drm_gem_dma_obj(obj);
	struct dma_buf_export_info exp_info = {
		.exp_name = KBUILD_MODNAME,
		.owner = obj->dev->driver->fops->owner,
		.ops = &vita_dmabuf_ops,
		.size = obj->size,
		.flags = flags,
		.priv = obj,
		.resv = obj->resv,
	};

	if (pfn_valid(PHYS_PFN(dma_obj->dma_addr)))
		return drm_gem_prime_export(obj, flags);

	return drm_gem_dmabuf_export(obj->dev, &exp_info);
}

/*
 * A buffer of this device comes back as itself, as drm_gem_prime_import()
 * does for the generic export: an attachment would make it a new object,
 * one with no dumb-buffer mapping.
 */
static struct drm_gem_object *vita_gem_prime_import(struct drm_device *drm,
						    struct dma_buf *dma_buf)
{
	struct drm_gem_object *obj = dma_buf->priv;

	if (dma_buf->ops == &vita_dmabuf_ops && obj->dev == drm) {
		drm_gem_object_get(obj);
		return obj;
	}
	return drm_gem_prime_import(drm, dma_buf);
}

static const struct drm_gem_object_funcs vita_gem_funcs = {
	.free = drm_gem_dma_object_free,
	.print_info = drm_gem_dma_object_print_info,
	.get_sg_table = drm_gem_dma_object_get_sg_table,
	.vmap = drm_gem_dma_object_vmap,
	.mmap = drm_gem_dma_object_mmap,
	.export = vita_gem_prime_export,
	.vm_ops = &drm_gem_dma_vm_ops,
};

static struct drm_gem_object *vita_gem_create_object(struct drm_device *drm, size_t size)
{
	struct drm_gem_dma_object *dma_obj = kzalloc(sizeof(*dma_obj), GFP_KERNEL);

	if (!dma_obj)
		return ERR_PTR(-ENOMEM);
	dma_obj->base.funcs = &vita_gem_funcs;
	return &dma_obj->base;
}

static int vita_drm_dumb_create(struct drm_file *file_priv,
				struct drm_device *drm,
				struct drm_mode_create_dumb *args)
{
	/*
	 * 8-bpp planes (YCbCr luma and chroma) get a 32-byte pitch alignment
	 * so that the chroma pitch of the common widths is half the luma
	 * pitch, as the overlay expects; RGB gets 64 bytes.
	 */
	u32 align = (args->bpp == 8U) ? 32U : 64U;

	args->pitch = ALIGN(args->width * DIV_ROUND_UP(args->bpp, 8U), align);
	return drm_gem_dma_dumb_create_internal(file_priv, drm, args);
}

DEFINE_DRM_GEM_DMA_FOPS(vita_drm_fops);

static const struct drm_driver vita_drm_driver = {
	.driver_features = DRIVER_MODESET | DRIVER_GEM | DRIVER_ATOMIC,
	.fops = &vita_drm_fops,
	DRM_GEM_DMA_DRIVER_OPS_WITH_DUMB_CREATE(vita_drm_dumb_create),
	.gem_create_object = vita_gem_create_object,
	.gem_prime_import = vita_gem_prime_import,
	.name = "vita-drm",
	.desc = "PlayStation Vita display",
	.date = "20261213",
	.major = 1,
	.minor = 0,
};

static void vita_drm_release_rmem(void *dev)
{
	of_reserved_mem_device_release(dev);
}

/*
 * A panel attaches to the DSI link as a device of this host.  The boot
 * firmware has set the link up, and a panel's commands travel on a bus of its
 * own (the OLED's on SPI), so the host carries no transfers.
 *
 * The panel is the one the host's port leads to.  It attaches once its own
 * driver has probed, possibly after the CRTC was enabled; it is then on
 * already (the boot firmware left it so), and preparing and enabling it
 * brings the panel driver's state to that.
 */
static int vita_dsi_host_attach(struct mipi_dsi_host *host,
				struct mipi_dsi_device *dsi)
{
	struct vita_drm_device *vdev = container_of(host, struct vita_drm_device, dsi_host);
	struct drm_bridge *bridge;
	struct drm_panel *panel;
	int ret;

	ret = drm_of_find_panel_or_bridge(vdev->drm.dev->of_node, 0, 0, &panel, &bridge);
	if (ret)
		return ret;

	if (bridge) {
		if (vdev->bridge)
			return -EBUSY;
		vdev->bridge = bridge;
		schedule_work(&vdev->bind_work);
		return 0;
	}

	mutex_lock(&vdev->panel_lock);
	vdev->drm_panel = panel;
	if (vdev->crtc_on)
		vita_panel_on(vdev);
	mutex_unlock(&vdev->panel_lock);
	return 0;
}

static int vita_dsi_host_detach(struct mipi_dsi_host *host,
				struct mipi_dsi_device *dsi)
{
	struct vita_drm_device *vdev = container_of(host, struct vita_drm_device, dsi_host);

	/* The DRM device keeps a bridge until the device goes. */
	if (vdev->bridge) {
		dev_warn(host->dev, "the bridge detached from a bound display\n");
		return 0;
	}

	mutex_lock(&vdev->panel_lock);
	vdev->drm_panel = NULL;
	mutex_unlock(&vdev->panel_lock);
	return 0;
}

static ssize_t vita_dsi_host_transfer(struct mipi_dsi_host *host,
				      const struct mipi_dsi_msg *msg)
{
	return -EOPNOTSUPP;
}

static const struct mipi_dsi_host_ops vita_dsi_host_ops = {
	.attach = vita_dsi_host_attach,
	.detach = vita_dsi_host_detach,
	.transfer = vita_dsi_host_transfer,
};

static void vita_drm_unregister_dsi_host(void *host)
{
	mipi_dsi_host_unregister(host);
}

/* The KMS objects and the DRM device: at probe, or once the bridge is there */
static int vita_drm_kms_init(struct vita_drm_device *vdev, struct drm_bridge *bridge)
{
	struct drm_device *drm = &vdev->drm;
	int conn_type, enc_type, ret;

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;

	drm->mode_config.min_width = 16;
	drm->mode_config.max_width = 4096;
	drm->mode_config.min_height = 16;
	drm->mode_config.max_height = 4096;
	drm->mode_config.preferred_depth = 24;
	drm->mode_config.funcs = &vita_mode_config_funcs;

	ret = drm_universal_plane_init(drm, &vdev->primary, BIT(0), &vita_plane_funcs,
				       vita_primary_formats, ARRAY_SIZE(vita_primary_formats),
				       NULL, DRM_PLANE_TYPE_PRIMARY, "iftu-primary");
	if (ret)
		return ret;
	drm_plane_helper_add(&vdev->primary, &vita_primary_helper_funcs);
	drm_plane_create_zpos_immutable_property(&vdev->primary, 0);

	ret = drm_crtc_init_with_planes(drm, &vdev->crtc, &vdev->primary, NULL,
					&vita_crtc_funcs, "iftu-crtc");
	if (ret)
		return ret;
	drm_crtc_helper_add(&vdev->crtc, &vita_crtc_helper_funcs);

	ret = drm_universal_plane_init(drm, &vdev->overlay, drm_crtc_mask(&vdev->crtc),
				       &vita_plane_funcs, vita_overlay_formats,
				       ARRAY_SIZE(vita_overlay_formats), NULL,
				       DRM_PLANE_TYPE_OVERLAY, "iftu-overlay");
	if (ret)
		return ret;
	drm_plane_helper_add(&vdev->overlay, &vita_overlay_helper_funcs);
	drm_plane_create_alpha_property(&vdev->overlay);
	drm_plane_create_blend_mode_property(&vdev->overlay, BIT(DRM_MODE_BLEND_PIXEL_NONE) |
							     BIT(DRM_MODE_BLEND_PREMULTI) |
							     BIT(DRM_MODE_BLEND_COVERAGE));
	drm_plane_create_zpos_immutable_property(&vdev->overlay, 1);

	if (vdev->panel == VITA_PANEL_HDMI && !bridge) {
		enc_type = DRM_MODE_ENCODER_TMDS;
		conn_type = DRM_MODE_CONNECTOR_HDMIA;
	} else {
		enc_type = DRM_MODE_ENCODER_DSI;
		conn_type = DRM_MODE_CONNECTOR_DSI;
	}

	ret = drm_simple_encoder_init(drm, &vdev->encoder, enc_type);
	if (ret)
		return ret;
	vdev->encoder.possible_crtcs = drm_crtc_mask(&vdev->crtc);

	if (bridge) {
		ret = drm_bridge_attach(&vdev->encoder, bridge, NULL, 0);
		if (ret)
			return ret;
	} else {
		drm_connector_helper_add(&vdev->connector, &vita_connector_helper_funcs);
		ret = drm_connector_init(drm, &vdev->connector, &vita_connector_funcs,
					 conn_type);
		if (ret)
			return ret;

		ret = drm_connector_attach_encoder(&vdev->connector, &vdev->encoder);
		if (ret)
			return ret;
	}

	ret = drm_vblank_init(drm, 1);
	if (ret)
		return ret;

	drm_mode_config_reset(drm);
	drm_kms_helper_poll_init(drm);

	ret = drm_dev_register(drm, 0);
	if (ret) {
		drm_kms_helper_poll_fini(drm);
		return ret;
	}

	drm_fbdev_dma_setup(drm, 32);
	vdev->bound = true;

	return 0;
}

static void vita_drm_bind_work(struct work_struct *work)
{
	struct vita_drm_device *vdev = container_of(work, struct vita_drm_device, bind_work);
	int ret;

	ret = vita_drm_kms_init(vdev, vdev->bridge);
	if (ret)
		dev_err(vdev->drm.dev, "binding with the bridge failed: %d\n", ret);
}

/*
 * The link's clocks, reset and misc block, for a cold start.  The head runs
 * as the boot firmware left it, and enabling its clocks only counts that.
 */
static int vita_drm_get_head(struct vita_drm_device *vdev)
{
	struct device *dev = vdev->drm.dev;

	vdev->pll = devm_clk_get_optional_enabled(dev, "pll");
	if (IS_ERR(vdev->pll))
		return dev_err_probe(dev, PTR_ERR(vdev->pll), "no DSI PLL\n");
	vdev->dsi_clk = devm_clk_get_optional_enabled(dev, "dsi");
	if (IS_ERR(vdev->dsi_clk))
		return dev_err_probe(dev, PTR_ERR(vdev->dsi_clk), "no DSI clock\n");
	vdev->dsi_rst = devm_reset_control_get_optional_exclusive(dev, "dsi");
	if (IS_ERR(vdev->dsi_rst))
		return dev_err_probe(dev, PTR_ERR(vdev->dsi_rst), "no DSI reset\n");
	vdev->misc = syscon_regmap_lookup_by_phandle_optional(dev->of_node, "sony,pervasive-misc");
	if (IS_ERR(vdev->misc))
		return dev_err_probe(dev, PTR_ERR(vdev->misc), "no pervasive misc block\n");

	if (!vdev->pll || !vdev->dsi_clk || !vdev->dsi_rst || !vdev->misc) {
		dev_info(dev, "no link clocks: the head stays up across a system sleep\n");
		return 0;
	}

	vdev->head = &vita_heads[vdev->panel];
	return 0;
}

static int vita_drm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct vita_drm_device *vdev;
	const char *panel_str = NULL;
	int irq, ret;
	u32 stale;

	/* Take over from the boot framebuffer (simplefb or simpledrm) in CDRAM. */
	ret = drm_aperture_remove_conflicting_framebuffers(VITA_CDRAM_BASE, VITA_CDRAM_SIZE,
							   &vita_drm_driver);
	if (ret)
		return ret;

	vdev = devm_drm_dev_alloc(dev, &vita_drm_driver, struct vita_drm_device, drm);
	if (IS_ERR(vdev))
		return PTR_ERR(vdev);

	spin_lock_init(&vdev->hw_lock);
	ret = devm_mutex_init(dev, &vdev->panel_lock);
	if (ret)
		return ret;
	INIT_WORK(&vdev->bind_work, vita_drm_bind_work);
	platform_set_drvdata(pdev, vdev);

	vdev->plane_regs = devm_platform_ioremap_resource_byname(pdev, "plane");
	if (IS_ERR(vdev->plane_regs))
		return PTR_ERR(vdev->plane_regs);

	vdev->creg_regs = devm_platform_ioremap_resource_byname(pdev, "creg");
	if (IS_ERR(vdev->creg_regs))
		return PTR_ERR(vdev->creg_regs);

	vdev->dsi_regs = devm_platform_ioremap_resource_byname(pdev, "dsi");
	if (IS_ERR(vdev->dsi_regs))
		return PTR_ERR(vdev->dsi_regs);

	vdev->width = 960;
	vdev->height = 544;
	vdev->panel = VITA_PANEL_OLED;
	of_property_read_u32(np, "sony,width", &vdev->width);
	of_property_read_u32(np, "sony,height", &vdev->height);
	of_property_read_u32(np, "sony,dst-x", &vdev->dst_x);
	of_property_read_u32(np, "sony,dst-y", &vdev->dst_y);
	if (!of_property_read_string(np, "sony,panel-type", &panel_str)) {
		if (!strcmp(panel_str, "lcd"))
			vdev->panel = VITA_PANEL_LCD;
		else if (!strcmp(panel_str, "hdmi"))
			vdev->panel = VITA_PANEL_HDMI;
	}

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	/* The planes scan out physically contiguous memory: the reserved pool. */
	ret = of_reserved_mem_device_init(dev);
	if (ret)
		return dev_err_probe(dev, ret, "no scanout memory region\n");
	ret = devm_add_action_or_reset(dev, vita_drm_release_rmem, dev);
	if (ret)
		return ret;

	ret = vita_drm_get_head(vdev);
	if (ret)
		return ret;

	vdev->dsi_host.dev = dev;
	vdev->dsi_host.ops = &vita_dsi_host_ops;
	ret = mipi_dsi_host_register(&vdev->dsi_host);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, vita_drm_unregister_dsi_host,
				       &vdev->dsi_host);
	if (ret)
		return ret;

	vita_iftu_init_overlay_csc(vdev);

	writel(0U, vdev->dsi_regs + DSI_REG_IRQ_ENABLE);
	stale = readl(vdev->dsi_regs + DSI_REG_IRQ_STATUS);
	writel(stale, vdev->dsi_regs + DSI_REG_IRQ_STATUS);
	(void)readl(vdev->dsi_regs + DSI_REG_IRQ_STATUS);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	ret = devm_request_irq(dev, irq, vita_drm_irq_handler, 0, "vita-drm", vdev);
	if (ret)
		return dev_err_probe(dev, ret, "requesting the vblank interrupt failed\n");

	/* A pipe with a bridge binds when it attaches (vita_dsi_host_attach). */
	if (vdev->panel == VITA_PANEL_HDMI && of_graph_is_present(np))
		return 0;

	return vita_drm_kms_init(vdev, NULL);
}

static void vita_drm_remove(struct platform_device *pdev)
{
	struct vita_drm_device *vdev = platform_get_drvdata(pdev);

	cancel_work_sync(&vdev->bind_work);
	if (!vdev->bound)
		return;

	drm_dev_unregister(&vdev->drm);
	drm_kms_helper_poll_fini(&vdev->drm);
	drm_atomic_helper_shutdown(&vdev->drm);
}

static void vita_drm_shutdown(struct platform_device *pdev)
{
	struct vita_drm_device *vdev = platform_get_drvdata(pdev);

	if (vdev->bound)
		drm_atomic_helper_shutdown(&vdev->drm);
}

static int vita_drm_suspend(struct device *dev)
{
	struct vita_drm_device *vdev = dev_get_drvdata(dev);
	int ret;

	if (!vdev->bound)
		return 0;

	ret = drm_mode_config_helper_suspend(&vdev->drm);
	if (ret)
		return ret;

	if (vdev->head)
		vita_head_down(vdev);
	return 0;
}

static int vita_drm_resume(struct device *dev)
{
	struct vita_drm_device *vdev = dev_get_drvdata(dev);
	int ret;

	if (!vdev->bound)
		return 0;

	if (vdev->head) {
		ret = vita_head_up(vdev);
		if (ret)
			drm_err(&vdev->drm, "the head did not come up: %d\n", ret);
	}
	return drm_mode_config_helper_resume(&vdev->drm);
}

static DEFINE_SIMPLE_DEV_PM_OPS(vita_drm_pm_ops, vita_drm_suspend, vita_drm_resume);

static const struct of_device_id vita_drm_of_match[] = {
	{ .compatible = "sony,cxd5315-iftu" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, vita_drm_of_match);

static struct platform_driver vita_drm_platform_driver = {
	.probe = vita_drm_probe,
	.remove_new = vita_drm_remove,
	.shutdown = vita_drm_shutdown,
	.driver = {
		.name = "vita-drm",
		.of_match_table = vita_drm_of_match,
		.pm = pm_sleep_ptr(&vita_drm_pm_ops),
	},
};
drm_module_platform_driver(vita_drm_platform_driver);

MODULE_DESCRIPTION("PlayStation Vita display driver");
MODULE_LICENSE("GPL");
