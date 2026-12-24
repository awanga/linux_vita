// SPDX-License-Identifier: GPL-2.0-only
/*
 * PlayStation Vita display (IFTU planes on the DSI/HDMI output)
 *
 * The bootloader has already set up the panel or HDMI link; this driver only
 * points the IFTU planes at framebuffers.  Each plane has two shadow
 * configuration banks: a commit fills the inactive bank and selects it, and
 * the switch latches at the next vblank, so flips do not tear.
 *
 * Plane A is the primary plane; plane B is an overlay with YCbCr-to-RGB
 * conversion and scaling.  Framebuffers come from a reserved memory pool.
 *
 * Copyright (C) 2026 Zachary Powell
 */

#include <linux/dma-buf.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>

#include <drm/drm_aperture.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_blend.h>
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
#define IFTU_BLEND_PLANE_B_OVER_A 0x04U

/* DSI scanout & VBlank interrupt registers (0xE5050000 Bus 0, 0xE5060000 Bus 1) */
#define DSI_REG_SCANLINE 0x4CU
#define DSI_REG_IRQ_STATUS 0x50U
#define DSI_REG_IRQ_ENABLE 0x54U
#define DSI_IRQ_VBLANK_BIT BIT(1)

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
	/* The overlay blends a per-pixel alpha only in the premultiplied formats. */
	if (idx == 1U && fourcc == DRM_FORMAT_ARGB8888)
		iftu_fmt = IFTU_FMT_RGBX8888_MULT;
	else if (idx == 1U && fourcc == DRM_FORMAT_ABGR8888)
		iftu_fmt = IFTU_FMT_BGRX8888_MULT;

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
		u32 alpha8 = pstate->alpha >> 8;
		bool is_yuv = (fourcc == DRM_FORMAT_NV12 ||
			       fourcc == DRM_FORMAT_YUV420 ||
			       fourcc == DRM_FORMAT_YVU420);

		/*
		 * Keep Plane A (P0) alpha registers untouched (+0x8C=0, +0xA0=0
		 * for XRGB8888 scanout); configure Plane B constant/per-pixel
		 * alpha and CREG merge mode 0x04 (Plane B over Plane A).
		 */
		writel(is_yuv ? 1U : 0U, regs + IFTU_PLANE_CSC_CTRL);
		writel(0U, regs + IFTU_PLANE_CSC_MODE);
		writel(alpha8, regs + IFTU_PLANE_ALPHA_VALUE);
		writel(0U, regs + IFTU_PLANE_ALPHA_CTRL);
		writel(3U, regs + IFTU_PLANE_CSC_COMMIT);

		writel(IFTU_BLEND_PLANE_B_OVER_A, vdev->creg_regs + IFTU_CREG_ALPHA_BLEND);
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

	if (!new_pstate->crtc)
		return 0;

	crtc_state = drm_atomic_get_new_crtc_state(state, new_pstate->crtc);
	return drm_atomic_helper_check_plane_state(
		new_pstate, crtc_state, (1 << 16) / 8, (8 << 16), true, true);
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

static void vita_panel_on(struct vita_drm_device *vdev)
{
	if (drm_panel_prepare(vdev->drm_panel) == 0)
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
	if (vdev->drm_panel)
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
	struct drm_panel *panel;
	int ret;

	ret = drm_of_find_panel_or_bridge(vdev->drm.dev->of_node, 0, 0, &panel, NULL);
	if (ret)
		return ret;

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

static int vita_drm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct vita_drm_device *vdev;
	struct drm_device *drm;
	const char *panel_str = NULL;
	int irq, conn_type, enc_type, ret;
	u32 stale;

	/* Take over from the boot framebuffer (simplefb or simpledrm) in CDRAM. */
	ret = drm_aperture_remove_conflicting_framebuffers(VITA_CDRAM_BASE, VITA_CDRAM_SIZE,
							   &vita_drm_driver);
	if (ret)
		return ret;

	vdev = devm_drm_dev_alloc(dev, &vita_drm_driver, struct vita_drm_device, drm);
	if (IS_ERR(vdev))
		return PTR_ERR(vdev);

	drm = &vdev->drm;
	spin_lock_init(&vdev->hw_lock);
	ret = devm_mutex_init(dev, &vdev->panel_lock);
	if (ret)
		return ret;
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
	drm_plane_create_zpos_immutable_property(&vdev->overlay, 1);

	if (vdev->panel == VITA_PANEL_HDMI) {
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

	drm_connector_helper_add(&vdev->connector, &vita_connector_helper_funcs);
	ret = drm_connector_init(drm, &vdev->connector, &vita_connector_funcs, conn_type);
	if (ret)
		return ret;

	ret = drm_connector_attach_encoder(&vdev->connector, &vdev->encoder);
	if (ret)
		return ret;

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

	return 0;
}

static void vita_drm_remove(struct platform_device *pdev)
{
	struct vita_drm_device *vdev = platform_get_drvdata(pdev);

	drm_dev_unregister(&vdev->drm);
	drm_kms_helper_poll_fini(&vdev->drm);
	drm_atomic_helper_shutdown(&vdev->drm);
}

static void vita_drm_shutdown(struct platform_device *pdev)
{
	struct vita_drm_device *vdev = platform_get_drvdata(pdev);

	drm_atomic_helper_shutdown(&vdev->drm);
}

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
	},
};
drm_module_platform_driver(vita_drm_platform_driver);

MODULE_DESCRIPTION("PlayStation Vita display driver");
MODULE_LICENSE("GPL");
