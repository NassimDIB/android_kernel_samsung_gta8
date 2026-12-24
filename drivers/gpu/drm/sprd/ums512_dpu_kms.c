// SPDX-License-Identifier: GPL-2.0
/*
 * Unisoc UMS512 (sharkl5pro, DPU r4p0) KMS driver.
 *
 * The bootloader brings up the MIPI-DSI link and the panel (one of several
 * vendor panels, picked by panel ID) in video burst mode and leaves the DPU
 * free-running in DPI mode. Re-initialising DSI from Linux has never produced
 * a picture on this board, so this driver *adopts* the running pipeline:
 *
 *  - the panel mode (size + porches) is read back from the DPU itself, so
 *    every panel variant works without a panel driver;
 *  - the DSI host / D-PHY / panel are never reconfigured; the only traffic
 *    sent to the panel is the DCS brightness command (the LED driver is
 *    dimmed by the panel IC) and the display off / sleep in / sleep out /
 *    display on commands around a CRTC off period, pushed through the
 *    host's generic packet FIFO like the vendor driver does while the video
 *    stream runs;
 *  - the DPU layer engine is fully owned by DRM: 4 hardware layers exposed as
 *    one primary + 3 overlay planes, atomic commits latched with REG_UPDATE,
 *    vblank and page-flip events from the DPU interrupt;
 *  - buffers are physically contiguous DMA (CMA) memory and the display
 *    IOMMU is put in bypass, so DPU addresses are plain physical addresses.
 *
 * The simple-framebuffer the bootloader handed over is kicked out once this
 * driver takes over the scanout.
 */

#include <linux/aperture.h>
#include <linux/backlight.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/ums512_panel_notifier.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_crtc_helper.h>
#include <drm/drm_damage_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_encoder.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_plane.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>

#include <linux/soc/sprd/ddr_dfs.h>
#include <video/mipi_display.h>

#include "hx83102e_xy_hsd_cmds.h"

#define DRIVER_NAME	"ums512-dpu"
#define DRIVER_DESC	"Unisoc UMS512 DPU (bootloader-initialised DSI)"

/* ---- DPU r4p0 registers ------------------------------------------------ */
#define REG_DPU_VERSION		0x000
#define REG_DPU_CTRL		0x004
#define REG_DPU_CFG0		0x008
#define REG_DPU_CFG1		0x00c
#define REG_DPU_CFG2		0x010
#define REG_PANEL_SIZE		0x020
#define REG_BLEND_SIZE		0x024
#define REG_BG_COLOR		0x02c

#define REG_LAY_BASE_ADDR0	0x030
#define REG_LAY_CTRL		0x040
#define REG_LAY_SIZE		0x044
#define REG_LAY_PITCH		0x048
#define REG_LAY_POS		0x04c
#define REG_LAY_ALPHA		0x050
#define REG_LAY_CROP_START	0x05c
#define LAY_STRIDE		0x030
#define LAY_HW_MAX		8

#define REG_DPU_INT_EN		0x1e0
#define REG_DPU_INT_CLR		0x1e4
#define REG_DPU_INT_STS		0x1e8
#define REG_DPI_H_TIMING	0x1f4
#define REG_DPI_V_TIMING	0x1f8

#define DPU_CTRL_RUN		BIT(0)
#define DPU_CTRL_STOP		BIT(1)
#define DPU_CTRL_REG_UPDATE	BIT(2)
#define DPU_CFG0_IF_EDPI	BIT(0)

#define INT_DONE		BIT(0)
#define INT_TE			BIT(1)
#define INT_ERR			BIT(2)	/* layer FIFO underflow */
#define INT_UPDATE_DONE		BIT(4)
#define INT_VSYNC		BIT(5)

#define LAY_EN			BIT(0)
#define LAY_ALPHA_LAYER		(1 << 2)	/* use layer alpha only */
#define LAY_ALPHA_COMBO		(2 << 2)	/* pixel alpha * layer alpha */
#define LAY_FMT_ARGB8888	(3 << 4)
#define LAY_FMT_RGB565		(4 << 4)
#define LAY_ENDIAN_B3B2B1B0	(1 << 8)
#define LAY_RB_SWITCH		BIT(10)
#define LAY_BLEND_PREMULT	BIT(16)

/* ---- display IOMMU (VAU) at DPU + 0x800 ------------------------------- */
#define VAU_CFG			0x04
#define VAU_EN			BIT(0)
#define VAU_GATE_EN		BIT(1)

/* ---- DSI host (dsi-ctrl r1p0): generic packet interface only ---------- */
#define DSI_SOFT_RESET		0x04	/* 1: run, 0: core held in reset */
#define DSI_MODE_CFG		0x18	/* 1: command, 2: video */
#define DSI_VID_MODE_CFG	0x38
#define DSI_VID_LP_CMD_EN	BIT(15)
#define DSI_CMD_MODE_CFG	0x68
#define DSI_CMD_LP_ALL		(GENMASK(14, 8) | GENMASK(19, 16) | BIT(24))
#define DSI_GEN_HDR		0x6c
#define DSI_GEN_PLD_DATA	0x70
#define DSI_CMD_MODE_STATUS	0x98
#define DSI_RDATA_FIFO_EMPTY	BIT(1)
#define DSI_WDATA_FIFO_EMPTY	BIT(3)
#define DSI_CMD_FIFO_EMPTY	BIT(5)
#define DSI_RDCMD_DONE		BIT(7)
#define DSI_TA_EN		0xb8
#define DSI_PHY_CLK_LANE_LP	0x74	/* bit 0: HS clock request */
#define DSI_PHY_STATUS		0x9c
#define DSI_PHY_LOCK		BIT(1)

#define BL_NAME			"sprd_backlight"	/* name the vendor HALs open */
#define BL_MAX			255
#define BL_DEFAULT		128

/* Panel sleep timings (ms), common to the vendor HX83102E tables. */
#define PANEL_DISPLAY_OFF_MS	20
#define PANEL_SLEEP_IN_MS	120
#define PANEL_SLEEP_OUT_MS	120
#define PANEL_DISPLAY_ON_MS	20

#define NUM_PLANES		4

static bool dpu_backlight = true;
module_param_named(backlight, dpu_backlight, bool, 0444);
MODULE_PARM_DESC(backlight,
		 "Drive the panel backlight with DCS commands (0: never talk to the panel)");

static bool dpu_panel_sleep = true;
module_param_named(panel_sleep, dpu_panel_sleep, bool, 0644);
MODULE_PARM_DESC(panel_sleep,
		 "Send display off + sleep in when the screen is turned off (0: backlight only)");

static bool dpu_tp_follow = true;
module_param_named(tp_follow, dpu_tp_follow, bool, 0644);
MODULE_PARM_DESC(tp_follow,
		 "Notify the in-cell touch controller of screen off/on (0: leave it running)");

/*
 * 0: display off + sleep in, video stream kept running.
 * 1: DPU stopped, DSI host in command mode, vendor sleep-in sequence; the
 *    panel is reset and fully re-initialised when the screen comes back.
 * 2: 1 + deep standby, reset held low, AVEE/AVDD cut.
 */
#define OFF_LEVEL_MAX		2
static unsigned int dpu_off_level = OFF_LEVEL_MAX;
module_param_named(off_level, dpu_off_level, uint, 0644);
MODULE_PARM_DESC(off_level,
		 "Screen off depth (0: sleep in only, 1: DPU stop + panel re-init, 2: 1 + panel supplies off)");

static BLOCKING_NOTIFIER_HEAD(ums512_panel_notifier);

int ums512_panel_notifier_register(struct notifier_block *nb)
{
	return blocking_notifier_chain_register(&ums512_panel_notifier, nb);
}
EXPORT_SYMBOL_GPL(ums512_panel_notifier_register);

int ums512_panel_notifier_unregister(struct notifier_block *nb)
{
	return blocking_notifier_chain_unregister(&ums512_panel_notifier, nb);
}
EXPORT_SYMBOL_GPL(ums512_panel_notifier_unregister);

struct ums512_dpu {
	struct drm_device drm;
	void __iomem *base;
	void __iomem *mmu;
	int irq;

	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_connector connector;
	struct drm_display_mode mode;
	u32 width_mm, height_mm;

	spinlock_t lock;		/* protects event, int_en */
	struct drm_pending_vblank_event *event;
	u32 int_en;
	unsigned long underflows;

	void __iomem *dsi;
	struct backlight_device *bl;
	struct mutex bl_lock;		/* protects bl_*, panel_asleep, DSI FIFO */
	int bl_sent;			/* last level sent, < 0: bootloader's */
	bool bl_blanked;
	u32 bl_bits;
	bool panel_asleep;		/* sleep in sent, sleep out is owed */
	bool tp_off;			/* PRE_OFF notified, POST_ON is owed */
	bool screen_off;		/* went through atomic_disable */
	bool ddr_lcdon;			/* DDR scene "lcdon" entered */

	struct gpio_desc *reset, *avdd, *avee;	/* raw levels, as the vendor DT */
	struct completion stop_done;	/* DPU stop acknowledged (INT_DONE) */
	unsigned int off_level_max;	/* what the DT resources allow */
	unsigned int off_level_used;	/* level applied by the last screen off */
	u32 dsi_vid_saved;		/* DSI host state before command mode */
	u32 dsi_lane_saved;
	struct delayed_work status_work;	/* panel status read-back */
};

#define to_dpu(dev) container_of(dev, struct ums512_dpu, drm)

static const u32 dpu_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_XBGR8888,
	DRM_FORMAT_ABGR8888,
	DRM_FORMAT_RGB565,
	DRM_FORMAT_BGR565,
};

static inline void lay_wr(struct ums512_dpu *dpu, unsigned int idx,
			  u32 reg, u32 val)
{
	writel(val, dpu->base + reg + idx * LAY_STRIDE);
}

static void dpu_int_update(struct ums512_dpu *dpu, u32 set, u32 clr)
{
	unsigned long flags;

	spin_lock_irqsave(&dpu->lock, flags);
	dpu->int_en = (dpu->int_en & ~clr) | set;
	writel(dpu->int_en, dpu->base + REG_DPU_INT_EN);
	spin_unlock_irqrestore(&dpu->lock, flags);
}

/* ---- planes ------------------------------------------------------------ */

static u32 dpu_fmt_bits(u32 fourcc)
{
	switch (fourcc) {
	case DRM_FORMAT_XBGR8888:
	case DRM_FORMAT_ABGR8888:
		return LAY_FMT_ARGB8888 | LAY_RB_SWITCH;
	case DRM_FORMAT_RGB565:
		return LAY_FMT_RGB565;
	case DRM_FORMAT_BGR565:
		return LAY_FMT_RGB565 | LAY_RB_SWITCH;
	case DRM_FORMAT_XRGB8888:
	case DRM_FORMAT_ARGB8888:
	default:
		return LAY_FMT_ARGB8888;
	}
}

static int dpu_plane_atomic_check(struct drm_plane *plane,
				  struct drm_atomic_state *state)
{
	struct drm_plane_state *new = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *crtc_state = NULL;
	struct drm_framebuffer *fb = new->fb;
	bool primary = plane->type == DRM_PLANE_TYPE_PRIMARY;
	int ret;

	if (new->crtc)
		crtc_state = drm_atomic_get_new_crtc_state(state, new->crtc);

	/* No scaler in the layer path: src must equal dst. */
	ret = drm_atomic_helper_check_plane_state(new, crtc_state,
						  DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING,
						  !primary, true);
	if (ret || !new->visible)
		return ret;

	if (fb->pitches[0] % fb->format->cpp[0])
		return -EINVAL;
	if (fb->pitches[0] / fb->format->cpp[0] > 0xffff)
		return -EINVAL;

	return 0;
}

static void dpu_plane_atomic_update(struct drm_plane *plane,
				    struct drm_atomic_state *state)
{
	struct ums512_dpu *dpu = to_dpu(plane->dev);
	struct drm_plane_state *s = drm_atomic_get_new_plane_state(state, plane);
	struct drm_framebuffer *fb = s->fb;
	unsigned int idx = s->normalized_zpos;
	u32 w, h, x, y, ctrl;
	dma_addr_t addr;

	if (!s->visible) {
		lay_wr(dpu, idx, REG_LAY_CTRL, 0);
		return;
	}

	/* Clipped rectangles (visible part only). */
	x = s->dst.x1;
	y = s->dst.y1;
	w = drm_rect_width(&s->dst);
	h = drm_rect_height(&s->dst);

	/* Point the base at the first visible source pixel. */
	addr = drm_fb_dma_get_gem_addr(fb, s, 0);

	ctrl = LAY_EN | dpu_fmt_bits(fb->format->format);
	if (fb->format->has_alpha &&
	    s->pixel_blend_mode != DRM_MODE_BLEND_PIXEL_NONE) {
		ctrl |= LAY_ALPHA_COMBO;
		if (s->pixel_blend_mode == DRM_MODE_BLEND_PREMULTI)
			ctrl |= LAY_BLEND_PREMULT;
	} else {
		ctrl |= LAY_ALPHA_LAYER;
	}

	lay_wr(dpu, idx, REG_LAY_BASE_ADDR0, lower_32_bits(addr));
	lay_wr(dpu, idx, REG_LAY_POS, x | y << 16);
	lay_wr(dpu, idx, REG_LAY_SIZE, w | h << 16);
	lay_wr(dpu, idx, REG_LAY_CROP_START, 0);
	lay_wr(dpu, idx, REG_LAY_PITCH, fb->pitches[0] / fb->format->cpp[0]);
	lay_wr(dpu, idx, REG_LAY_ALPHA, s->alpha >> 8);
	lay_wr(dpu, idx, REG_LAY_CTRL, ctrl);
}

static void dpu_plane_atomic_disable(struct drm_plane *plane,
				     struct drm_atomic_state *state)
{
	struct ums512_dpu *dpu = to_dpu(plane->dev);
	struct drm_plane_state *old = drm_atomic_get_old_plane_state(state, plane);

	lay_wr(dpu, old->normalized_zpos, REG_LAY_CTRL, 0);
}

static const struct drm_plane_helper_funcs dpu_plane_helper_funcs = {
	.atomic_check	= dpu_plane_atomic_check,
	.atomic_update	= dpu_plane_atomic_update,
	.atomic_disable	= dpu_plane_atomic_disable,
};

static const struct drm_plane_funcs dpu_plane_funcs = {
	.update_plane		= drm_atomic_helper_update_plane,
	.disable_plane		= drm_atomic_helper_disable_plane,
	.reset			= drm_atomic_helper_plane_reset,
	.atomic_duplicate_state	= drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state	= drm_atomic_helper_plane_destroy_state,
};

/* ---- backlight ----------------------------------------------------------- */

static int dpu_dsi_wait(struct ums512_dpu *dpu, u32 bit)
{
	u32 v;

	return readl_poll_timeout(dpu->dsi + DSI_CMD_MODE_STATUS, v, v & bit,
				  50, 20000);
}

/* One DCS write (command + up to 3 parameters) on virtual channel 0. */
static int dpu_dsi_dcs_write(struct ums512_dpu *dpu, const u8 *buf, size_t len)
{
	u32 v, hdr;
	size_t i;
	int ret;

	if (!len || len > 4)
		return -EINVAL;

	/*
	 * As the vendor driver does once the video stream runs: commands are
	 * sent in low-power mode during blanking.
	 */
	v = readl(dpu->dsi + DSI_VID_MODE_CFG);
	if (!(v & DSI_VID_LP_CMD_EN))
		writel(v | DSI_VID_LP_CMD_EN, dpu->dsi + DSI_VID_MODE_CFG);
	v = readl(dpu->dsi + DSI_CMD_MODE_CFG);
	if ((v & DSI_CMD_LP_ALL) != DSI_CMD_LP_ALL)
		writel(v | DSI_CMD_LP_ALL, dpu->dsi + DSI_CMD_MODE_CFG);

	ret = dpu_dsi_wait(dpu, DSI_WDATA_FIFO_EMPTY);
	if (ret)
		return ret;
	ret = dpu_dsi_wait(dpu, DSI_CMD_FIFO_EMPTY);
	if (ret)
		return ret;

	if (len > 2) {
		for (i = 0, v = 0; i < len; i++)
			v |= buf[i] << (8 * i);
		writel(v, dpu->dsi + DSI_GEN_PLD_DATA);
		hdr = MIPI_DSI_DCS_LONG_WRITE | len << 8;
	} else if (len == 2) {
		hdr = MIPI_DSI_DCS_SHORT_WRITE_PARAM | buf[0] << 8 | buf[1] << 16;
	} else {
		hdr = MIPI_DSI_DCS_SHORT_WRITE | buf[0] << 8;
	}
	writel(hdr, dpu->dsi + DSI_GEN_HDR);

	return 0;
}

static int dpu_dsi_wait_all(struct ums512_dpu *dpu, u32 bits, unsigned long us);

/*
 * One DCS read on virtual channel 0. The answer comes back in low-power mode
 * after a bus turnaround; during video it is scheduled in the blanking.
 */
static int dpu_dsi_dcs_read(struct ums512_dpu *dpu, u8 reg, u8 *buf, size_t len)
{
	const u32 empty = DSI_WDATA_FIFO_EMPTY | DSI_CMD_FIFO_EMPTY;
	size_t n = 0;
	u32 v;
	int i, ret;

	if (!len || len > 8)
		return -EINVAL;

	v = readl(dpu->dsi + DSI_VID_MODE_CFG);
	if (!(v & DSI_VID_LP_CMD_EN))
		writel(v | DSI_VID_LP_CMD_EN, dpu->dsi + DSI_VID_MODE_CFG);
	v = readl(dpu->dsi + DSI_CMD_MODE_CFG);
	if ((v & DSI_CMD_LP_ALL) != DSI_CMD_LP_ALL)
		writel(v | DSI_CMD_LP_ALL, dpu->dsi + DSI_CMD_MODE_CFG);
	if (!(readl(dpu->dsi + DSI_TA_EN) & 1))
		writel(1, dpu->dsi + DSI_TA_EN);

	ret = dpu_dsi_wait_all(dpu, empty, 20000);
	if (ret)
		return ret;

	/* Leftovers of an earlier answer would be taken for this one. */
	for (i = 0; i < 16; i++) {
		if (readl(dpu->dsi + DSI_CMD_MODE_STATUS) & DSI_RDATA_FIFO_EMPTY)
			break;
		readl(dpu->dsi + DSI_GEN_PLD_DATA);
	}

	writel(MIPI_DSI_SET_MAXIMUM_RETURN_PACKET_SIZE | len << 8,
	       dpu->dsi + DSI_GEN_HDR);
	ret = dpu_dsi_wait_all(dpu, empty, 100000);
	if (ret)
		return ret;

	writel(MIPI_DSI_DCS_READ | reg << 8, dpu->dsi + DSI_GEN_HDR);
	ret = readl_poll_timeout(dpu->dsi + DSI_CMD_MODE_STATUS, v,
				 (v & DSI_RDCMD_DONE) &&
				 !(v & DSI_RDATA_FIFO_EMPTY), 100, 200000);
	if (ret)
		return ret;

	for (i = 0; i < 16; i++) {
		v = readl(dpu->dsi + DSI_GEN_PLD_DATA);
		for (ret = 0; ret < 4 && n < len; ret++)
			buf[n++] = v >> (8 * ret);
		if (readl(dpu->dsi + DSI_CMD_MODE_STATUS) & DSI_RDATA_FIFO_EMPTY)
			break;
	}

	return n;
}

/*
 * The registers of the vendor ESD check (sprd,esd-check-register), expected
 * 0x0a: 9d, 0x09: 80 73 06, 0x45: 07 while the panel displays.
 */
static void dpu_panel_status_work(struct work_struct *work)
{
	static const struct { u8 reg; u8 len; } rd[] = {
		{ MIPI_DCS_GET_POWER_MODE, 1 },
		{ MIPI_DCS_GET_DISPLAY_STATUS, 3 },
		{ MIPI_DCS_GET_SCANLINE, 1 },
	};
	struct ums512_dpu *dpu = container_of(to_delayed_work(work),
					      struct ums512_dpu, status_work);
	char line[96];
	unsigned int i, pos = 0;
	u8 buf[8];
	int ret;

	mutex_lock(&dpu->bl_lock);
	if (dpu->screen_off || dpu->panel_asleep) {
		mutex_unlock(&dpu->bl_lock);
		return;
	}
	for (i = 0; i < ARRAY_SIZE(rd); i++) {
		memset(buf, 0, sizeof(buf));
		ret = dpu_dsi_dcs_read(dpu, rd[i].reg, buf, rd[i].len);
		if (ret < 0)
			pos += scnprintf(line + pos, sizeof(line) - pos,
					 " %02x: error %d (status %08x)",
					 rd[i].reg, ret,
					 readl(dpu->dsi + DSI_CMD_MODE_STATUS));
		else
			pos += scnprintf(line + pos, sizeof(line) - pos,
					 " %02x: %*ph", rd[i].reg, ret, buf);
	}
	mutex_unlock(&dpu->bl_lock);

	drm_info(&dpu->drm, "panel status:%s\n", line);
}

static u32 dpu_bl_hw_level(struct ums512_dpu *dpu, u32 level)
{
	if (!level || dpu->bl_bits == 8)
		return level;
	/* The 12-bit curve shared by the vendor HX83102E/NT36523B tables. */
	return min(0xffeU, 16 * (level + 1) +
			   (level < 34 ? (level + 1) / 17 : level / 17));
}

static int dpu_bl_sync_locked(struct ums512_dpu *dpu, bool user)
{
	u8 cmd[3] = { MIPI_DCS_SET_DISPLAY_BRIGHTNESS };
	int level, ret;
	u32 hw;

	level = dpu->bl_blanked ? 0 : backlight_get_brightness(dpu->bl);

	/* Keep the bootloader's level until somebody asks for another one. */
	if (!user && !dpu->bl_blanked && dpu->bl_sent < 0)
		return 0;
	if (level == dpu->bl_sent)
		return 0;

	hw = dpu_bl_hw_level(dpu, level);
	if (dpu->bl_bits == 8) {
		cmd[1] = hw;
		ret = dpu_dsi_dcs_write(dpu, cmd, 2);
	} else {
		cmd[1] = hw >> 8;
		cmd[2] = hw & 0xff;
		ret = dpu_dsi_dcs_write(dpu, cmd, 3);
	}
	if (ret) {
		drm_err_ratelimited(&dpu->drm,
				    "backlight: DSI write failed (%d), status %08x\n",
				    ret, readl(dpu->dsi + DSI_CMD_MODE_STATUS));
		return ret;
	}

	drm_dbg_kms(&dpu->drm, "backlight: level %d (0x%03x)\n", level, hw);
	dpu->bl_sent = level;
	return 0;
}

static int dpu_bl_update_status(struct backlight_device *bd)
{
	struct ums512_dpu *dpu = bl_get_data(bd);
	int ret;

	mutex_lock(&dpu->bl_lock);
	ret = dpu_bl_sync_locked(dpu, true);
	mutex_unlock(&dpu->bl_lock);
	return ret;
}

static const struct backlight_ops dpu_bl_ops = {
	.update_status = dpu_bl_update_status,
};

/* ---- panel sleep --------------------------------------------------------- */

/* One parameterless DCS command, flushed to the link, then the panel delay. */
static int dpu_panel_dcs(struct ums512_dpu *dpu, u8 cmd, unsigned int delay_ms)
{
	const u32 empty = DSI_WDATA_FIFO_EMPTY | DSI_CMD_FIFO_EMPTY;
	u32 v;
	int ret;

	ret = dpu_dsi_dcs_write(dpu, &cmd, 1);
	if (!ret)
		/* Sent in the next blanking period: allow a few frames. */
		ret = readl_poll_timeout(dpu->dsi + DSI_CMD_MODE_STATUS, v,
					 (v & empty) == empty, 500, 100000);
	if (ret)
		drm_err(&dpu->drm,
			"panel: DCS 0x%02x not sent (%d), DSI status %08x\n",
			cmd, ret, readl(dpu->dsi + DSI_CMD_MODE_STATUS));

	msleep(delay_ms);
	return ret;
}

/*
 * Display off + sleep in. The video stream, the D-PHY and the panel supplies
 * and reset are left alone, so sleep out + display on is enough to come back.
 * Returns 1 if the panel was left awake on purpose.
 */
static int dpu_panel_sleep_in(struct ums512_dpu *dpu)
{
	int ret, ret2;

	if (!dpu->dsi || !dpu_panel_sleep)
		return 1;

	mutex_lock(&dpu->bl_lock);
	/* Owed even after a failure: waking an awake panel is harmless. */
	dpu->panel_asleep = true;
	ret = dpu_panel_dcs(dpu, MIPI_DCS_SET_DISPLAY_OFF, PANEL_DISPLAY_OFF_MS);
	ret2 = dpu_panel_dcs(dpu, MIPI_DCS_ENTER_SLEEP_MODE, PANEL_SLEEP_IN_MS);
	mutex_unlock(&dpu->bl_lock);

	return ret ? ret : ret2;
}

/* Returns 1 if the panel was not asleep (first enable after boot included). */
static int dpu_panel_sleep_out(struct ums512_dpu *dpu)
{
	int ret, ret2;

	if (!dpu->dsi)
		return 1;

	mutex_lock(&dpu->bl_lock);
	if (!dpu->panel_asleep) {
		mutex_unlock(&dpu->bl_lock);
		return 1;
	}
	ret = dpu_panel_dcs(dpu, MIPI_DCS_EXIT_SLEEP_MODE, PANEL_SLEEP_OUT_MS);
	ret2 = dpu_panel_dcs(dpu, MIPI_DCS_SET_DISPLAY_ON, PANEL_DISPLAY_ON_MS);
	dpu->panel_asleep = false;
	mutex_unlock(&dpu->bl_lock);

	return ret ? ret : ret2;
}

static const char *dpu_panel_result(int ret)
{
	return ret > 0 ? "skipped" : ret ? "FAILED" : "ok";
}

/* The panel keeps scanning out black when the CRTC is off: cut the light. */
static void dpu_bl_blank(struct ums512_dpu *dpu, bool blank)
{
	if (!dpu->bl)
		return;

	mutex_lock(&dpu->bl_lock);
	dpu->bl_blanked = blank;
	dpu_bl_sync_locked(dpu, false);
	mutex_unlock(&dpu->bl_lock);
}

static void dpu_bl_init(struct ums512_dpu *dpu, struct platform_device *pdev)
{
	struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		/* DCS 0x51 sets the LED PWM duty: linear in light output. */
		.scale = BACKLIGHT_SCALE_LINEAR,
		.max_brightness = BL_MAX,
		.brightness = BL_DEFAULT,
		.power = BACKLIGHT_POWER_ON,
	};
	struct device *dev = &pdev->dev;
	struct drm_device *drm = &dpu->drm;
	struct backlight_device *bl;
	struct resource *res;
	u32 val;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 2);
	if (!dpu_backlight || !res) {
		drm_info(drm, "backlight: left to the bootloader (%s)\n",
			 res ? "disabled by parameter" : "no DSI host reg");
		return;
	}

	/* Plain ioremap: the vendor "dsi" node describes this range too. */
	dpu->dsi = devm_ioremap(dev, res->start, resource_size(res));
	if (!dpu->dsi)
		return;

	dpu->bl_bits = 12;
	if (!of_property_read_u32(dev->of_node, "sprd,dcs-brightness-bits", &val) &&
	    val == 8)
		dpu->bl_bits = 8;
	if (!of_property_read_u32(dev->of_node, "default-brightness-level", &val) &&
	    val && val <= BL_MAX)
		props.brightness = val;

	mutex_init(&dpu->bl_lock);
	dpu->bl_sent = -1;

	/* Nothing is sent here: the bootloader's level stays until first use. */
	bl = devm_backlight_device_register(dev, BL_NAME, dev, dpu,
					    &dpu_bl_ops, &props);
	if (IS_ERR(bl)) {
		drm_warn(drm, "backlight: registration failed (%ld)\n",
			 PTR_ERR(bl));
		return;
	}
	dpu->bl = bl;

	drm_info(drm,
		 "backlight: %s, DCS %u-bit (DSI mode=%08x vid=%08x cmd=%08x status=%08x)\n",
		 BL_NAME, dpu->bl_bits,
		 readl(dpu->dsi + DSI_MODE_CFG),
		 readl(dpu->dsi + DSI_VID_MODE_CFG),
		 readl(dpu->dsi + DSI_CMD_MODE_CFG),
		 readl(dpu->dsi + DSI_CMD_MODE_STATUS));
}

/* ---- deep screen off: DPU stop, panel reset and re-initialisation ------- */

static void dpu_latch(struct ums512_dpu *dpu);

static int dpu_dsi_wait_all(struct ums512_dpu *dpu, u32 bits, unsigned long us)
{
	u32 v;

	return readl_poll_timeout(dpu->dsi + DSI_CMD_MODE_STATUS, v,
				  (v & bits) == bits, 20, us);
}

/*
 * One short (1 or 2 bytes) or long packet on virtual channel 0. The payload
 * goes in the FIFO first, by 32-bit words: writing the header launches the
 * packet.
 */
static int dpu_dsi_pkt_write(struct ums512_dpu *dpu, u8 type, const u8 *buf,
			     size_t len)
{
	const u32 empty = DSI_WDATA_FIFO_EMPTY | DSI_CMD_FIFO_EMPTY;
	u32 word, hdr;
	size_t i, j;
	int ret;

	if (!len || len > 64)
		return -EINVAL;

	ret = dpu_dsi_wait_all(dpu, empty, 20000);
	if (ret)
		return ret;

	if (len > 2) {
		for (i = 0; i < len; i += 4) {
			for (j = 0, word = 0; j < 4 && i + j < len; j++)
				word |= (u32)buf[i + j] << (8 * j);
			writel(word, dpu->dsi + DSI_GEN_PLD_DATA);
		}
		hdr = type | len << 8;
	} else {
		hdr = type | buf[0] << 8 | (len > 1 ? buf[1] : 0) << 16;
	}
	writel(hdr, dpu->dsi + DSI_GEN_HDR);

	/* Out of the FIFOs before the panel delay starts. */
	return dpu_dsi_wait_all(dpu, empty, 100000);
}

/* Stops at the first packet that cannot be sent. Returns the bytes sent. */
static int dpu_panel_send_seq(struct ums512_dpu *dpu, const char *name,
			      const struct ums512_panel_cmd *c, unsigned int n)
{
	unsigned int i, bytes = 0;
	int ret;

	for (i = 0; i < n; i++) {
		ret = dpu_dsi_pkt_write(dpu, c[i].type, c[i].data, c[i].len);
		if (ret) {
			drm_err(&dpu->drm,
				"panel: %s command %u/%u (0x%02x, %u bytes) not sent (%d), DSI status %08x, sequence aborted\n",
				name, i + 1, n, c[i].data[0], c[i].len, ret,
				readl(dpu->dsi + DSI_CMD_MODE_STATUS));
			return ret;
		}
		bytes += c[i].len;
		if (c[i].wait_ms)
			msleep(c[i].wait_ms);
	}
	usleep_range(1000, 2000);
	drm_info(&dpu->drm, "panel: %s: %u commands, %u bytes sent\n",
		 name, n, bytes);
	return 0;
}

static int dpu_hw_stop(struct ums512_dpu *dpu)
{
	int ret = 0;

	reinit_completion(&dpu->stop_done);
	writel(INT_DONE, dpu->base + REG_DPU_INT_CLR);
	dpu_int_update(dpu, INT_DONE, 0);
	writel(readl(dpu->base + REG_DPU_CTRL) | DPU_CTRL_STOP,
	       dpu->base + REG_DPU_CTRL);
	if (!wait_for_completion_timeout(&dpu->stop_done, msecs_to_jiffies(500)))
		ret = -ETIMEDOUT;
	dpu_int_update(dpu, 0, INT_DONE);
	return ret;
}

/* Command mode, every packet type in low power. */
static void dpu_dsi_cmd_mode(struct ums512_dpu *dpu)
{
	writel(1, dpu->dsi + DSI_MODE_CFG);
	writel(readl(dpu->dsi + DSI_CMD_MODE_CFG) | DSI_CMD_LP_ALL,
	       dpu->dsi + DSI_CMD_MODE_CFG);
}

/* Back to the video stream; the DPU is started by the caller afterwards. */
static int dpu_dsi_video_mode(struct ums512_dpu *dpu)
{
	u32 v;

	writel(2, dpu->dsi + DSI_MODE_CFG);
	writel(0, dpu->dsi + DSI_SOFT_RESET);
	udelay(100);
	writel(1, dpu->dsi + DSI_SOFT_RESET);
	writel(dpu->dsi_vid_saved | DSI_VID_LP_CMD_EN,
	       dpu->dsi + DSI_VID_MODE_CFG);
	writel(dpu->dsi_lane_saved | BIT(0), dpu->dsi + DSI_PHY_CLK_LANE_LP);

	return readl_poll_timeout(dpu->dsi + DSI_PHY_STATUS, v,
				  v & DSI_PHY_LOCK, 10, 150000);
}

static int dpu_panel_power_off(struct ums512_dpu *dpu)
{
	int ret;

	ret = gpiod_direction_output_raw(dpu->reset, 0);
	msleep(HX83102E_XY_HSD_RESET_DELAY_VSPN_MS);
	if (!ret)
		ret = gpiod_direction_output_raw(dpu->avee, 0);
	msleep(HX83102E_XY_HSD_POWER_VSN_OFF_DELAY);
	if (!ret)
		ret = gpiod_direction_output_raw(dpu->avdd, 0);
	msleep(HX83102E_XY_HSD_POWER_VSP_OFF_DELAY);
	return ret;
}

static int dpu_panel_power_on(struct ums512_dpu *dpu)
{
	int ret;

	ret = gpiod_direction_output_raw(dpu->avdd, 1);
	msleep(HX83102E_XY_HSD_POWER_VSP_ON_DELAY);
	if (!ret)
		ret = gpiod_direction_output_raw(dpu->avee, 1);
	msleep(HX83102E_XY_HSD_POWER_VSN_ON_DELAY);
	return ret;
}

static int dpu_panel_reset(struct ums512_dpu *dpu)
{
	unsigned int i, n = ARRAY_SIZE(hx83102e_xy_hsd_reset_on_sequence);
	int ret;

	for (i = 0; i < n; i++) {
		ret = gpiod_direction_output_raw(dpu->reset,
					hx83102e_xy_hsd_reset_on_sequence[i][0]);
		if (ret)
			return ret;
		/*
		 * The in-cell touch controller is reset with the panel: tell
		 * it as soon as the reset is released, like the vendor code.
		 */
		if (i == n - 1 && dpu->tp_off)
			blocking_notifier_call_chain(&ums512_panel_notifier,
						     UMS512_PANEL_RESET_DONE,
						     NULL);
		msleep(hx83102e_xy_hsd_reset_on_sequence[i][1]);
	}
	return 0;
}

static unsigned int dpu_off_level_get(struct ums512_dpu *dpu)
{
	unsigned int level = READ_ONCE(dpu_off_level);

	if (!level || !dpu_panel_sleep)
		return 0;
	if (level > OFF_LEVEL_MAX) {
		drm_warn_once(&dpu->drm, "off_level %u not implemented, using %u\n",
			      level, OFF_LEVEL_MAX);
		level = OFF_LEVEL_MAX;
	}
	if (level > dpu->off_level_max) {
		drm_warn_once(&dpu->drm,
			      "off_level %u not available on this board (panel GPIOs), using %u\n",
			      level, dpu->off_level_max);
		level = dpu->off_level_max;
	}
	return level;
}

/*
 * Returns the level actually applied; 0 if the DPU did not stop, in which
 * case nothing was sent and the caller falls back to the plain sleep in.
 */
static unsigned int dpu_panel_off_deep(struct ums512_dpu *dpu,
				       unsigned int level)
{
	const char *seq = level >= 2 ? "deep-sleep-in" : "sleep-in";
	u32 mode;
	unsigned int i;
	int ret, pwr = 0;

	/* Leave a black frame latched: it is what a restarted DPU scans out. */
	for (i = 0; i < LAY_HW_MAX; i++)
		lay_wr(dpu, i, REG_LAY_CTRL, 0);
	dpu_latch(dpu);
	msleep(40);

	ret = dpu_hw_stop(dpu);
	if (ret) {
		drm_err(&dpu->drm,
			"screen off: level %u: DPU stop not acknowledged (CTRL=%08x), using level 0 for this cycle\n",
			level, readl(dpu->base + REG_DPU_CTRL));
		return 0;
	}

	mutex_lock(&dpu->bl_lock);
	mode = readl(dpu->dsi + DSI_MODE_CFG);
	dpu->dsi_vid_saved = readl(dpu->dsi + DSI_VID_MODE_CFG);
	dpu->dsi_lane_saved = readl(dpu->dsi + DSI_PHY_CLK_LANE_LP);
	dpu_dsi_cmd_mode(dpu);

	if (level >= 2)
		ret = dpu_panel_send_seq(dpu, seq, hx83102e_xy_hsd_deep_sleep_in,
					 ARRAY_SIZE(hx83102e_xy_hsd_deep_sleep_in));
	else
		ret = dpu_panel_send_seq(dpu, seq, hx83102e_xy_hsd_sleep_in,
					 ARRAY_SIZE(hx83102e_xy_hsd_sleep_in));

	if (level >= 2)
		pwr = dpu_panel_power_off(dpu);
	mutex_unlock(&dpu->bl_lock);

	drm_info(&dpu->drm,
		 "screen off: level %u: backlight off, DPU stopped, DSI command mode (was mode=%08x vid=%08x lane=%08x), %s %s%s%s, touch %s\n",
		 level, mode, dpu->dsi_vid_saved, dpu->dsi_lane_saved, seq,
		 ret ? "FAILED" : "ok",
		 level >= 2 ? ", reset low + AVEE/AVDD off" : "",
		 level >= 2 && pwr ? " FAILED" : "",
		 dpu->tp_off ? "notified" : "not notified");
	return level;
}

static int dpu_panel_on_deep_once(struct ums512_dpu *dpu, unsigned int level,
				  bool power_cycle, const char **step)
{
	int ret;

	*step = "DSI command mode";
	dpu_dsi_cmd_mode(dpu);

	if (level >= 2) {
		*step = "panel supplies";
		if (power_cycle)
			dpu_panel_power_off(dpu);
		ret = dpu_panel_power_on(dpu);
		if (ret)
			return ret;
	}

	*step = "panel reset";
	ret = dpu_panel_reset(dpu);
	if (ret)
		return ret;

	*step = "panel init";
	ret = dpu_panel_send_seq(dpu, "init", hx83102e_xy_hsd_init,
				 ARRAY_SIZE(hx83102e_xy_hsd_init));
	if (ret)
		return ret;

	*step = "DSI video mode (PLL lock)";
	return dpu_dsi_video_mode(dpu);
}

/* Wake-up after a level >= 1 screen off, before the DPU is started again. */
static int dpu_panel_on_deep(struct ums512_dpu *dpu, unsigned int level,
			     const char **step)
{
	int ret;

	mutex_lock(&dpu->bl_lock);
	ret = dpu_panel_on_deep_once(dpu, level, false, step);
	if (ret) {
		drm_err(&dpu->drm,
			"screen on: level %u: first attempt failed at %s (%d), DSI status %08x, trying once more\n",
			level, *step, ret, readl(dpu->dsi + DSI_CMD_MODE_STATUS));
		ret = dpu_panel_on_deep_once(dpu, level, true, step);
		/* Whatever happened, the DPU needs a video mode host. */
		if (ret)
			dpu_dsi_video_mode(dpu);
		dpu_off_level = 0;
		drm_err(&dpu->drm,
			"screen on: second attempt %s, off_level lowered to 0\n",
			ret ? "failed too" : "worked");
	}
	/* The init sequence leaves the brightness at 0. */
	dpu->bl_sent = 0;
	mutex_unlock(&dpu->bl_lock);

	return ret;
}

/*
 * The panel is running: the lines are taken as they are and only driven
 * from the first deep screen off on. Missing lines only cap off_level.
 */
static void dpu_panel_gpio_init(struct ums512_dpu *dpu, struct device *dev)
{
	static const char * const names[] = { "reset", "avdd", "avee" };
	struct gpio_desc **descs[] = { &dpu->reset, &dpu->avdd, &dpu->avee };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(names); i++) {
		struct gpio_desc *d;

		d = devm_gpiod_get_optional(dev, names[i], GPIOD_ASIS);
		if (IS_ERR(d)) {
			drm_warn(&dpu->drm, "panel: %s GPIO unusable (%ld)\n",
				 names[i], PTR_ERR(d));
			d = NULL;
		}
		*descs[i] = d;
	}

	if (!dpu->dsi || !dpu->bl || !dpu->reset)
		dpu->off_level_max = 0;
	else if (!dpu->avdd || !dpu->avee)
		dpu->off_level_max = 1;
	else
		dpu->off_level_max = OFF_LEVEL_MAX;

	drm_info(&dpu->drm,
		 "panel: reset %s, AVDD %s, AVEE %s: off_level up to %u (current %u)\n",
		 dpu->reset ? "ok" : "missing", dpu->avdd ? "ok" : "missing",
		 dpu->avee ? "ok" : "missing", dpu->off_level_max, dpu_off_level);
}

/* ---- CRTC -------------------------------------------------------------- */

/*
 * The DDR must not scale below what the scanout needs: the display holds
 * the "lcdon" scene of the pm_sys firmware while it shows something.
 */
static void dpu_ddr_scene(struct ums512_dpu *dpu, bool on)
{
	int ret;

	if (dpu->ddr_lcdon == on)
		return;
	/* Not there yet: the next display on or off tries again. */
	ret = sprd_ddr_dfs_scene_request(on ? "lcdon" : "lcdoff");
	if (ret == -ENOENT || ret == -ENODEV)
		return;
	sprd_ddr_dfs_scene_exit(on ? "lcdoff" : "lcdon");
	dpu->ddr_lcdon = on;
}

static void dpu_latch(struct ums512_dpu *dpu)
{
	writel(readl(dpu->base + REG_DPU_CTRL) | DPU_CTRL_REG_UPDATE,
	       dpu->base + REG_DPU_CTRL);
}

static enum drm_mode_status dpu_crtc_mode_valid(struct drm_crtc *crtc,
						const struct drm_display_mode *m)
{
	struct ums512_dpu *dpu = to_dpu(crtc->dev);

	/* The link is fixed by the bootloader. */
	if (m->hdisplay != dpu->mode.hdisplay ||
	    m->vdisplay != dpu->mode.vdisplay)
		return MODE_BAD;
	return MODE_OK;
}

static int dpu_crtc_atomic_check(struct drm_crtc *crtc,
				 struct drm_atomic_state *state)
{
	struct drm_crtc_state *cs = drm_atomic_get_new_crtc_state(state, crtc);

	if (!cs->enable)
		return 0;
	/* A visible primary plane is required: the DPU has no "off" state. */
	return drm_atomic_helper_check_crtc_primary_plane(cs);
}

static void dpu_crtc_atomic_enable(struct drm_crtc *crtc,
				   struct drm_atomic_state *state)
{
	struct ums512_dpu *dpu = to_dpu(crtc->dev);
	unsigned int level = dpu->off_level_used;
	const char *step = "";
	bool tp;
	int ret = 0;

	dpu_ddr_scene(dpu, true);

	/* A reset panel is re-initialised before the stream restarts. */
	if (level) {
		ret = dpu_panel_on_deep(dpu, level, &step);
		dpu->off_level_used = 0;
	}

	/* Drop the bootloader logo, latched together with the first planes. */
	lay_wr(dpu, 0, REG_LAY_CTRL, 0);

	writel(readl(dpu->base + REG_DPU_CTRL) | DPU_CTRL_RUN,
	       dpu->base + REG_DPU_CTRL);
	dpu_int_update(dpu, INT_UPDATE_DONE | INT_ERR, 0);
	drm_crtc_vblank_on(crtc);

	/* Nothing is sent if we did not put the panel to sleep ourselves. */
	if (!level)
		ret = dpu_panel_sleep_out(dpu);
	dpu_bl_blank(dpu, false);

	/* The touch controller reloads its firmware from its own worker. */
	tp = dpu->tp_off;
	if (tp) {
		dpu->tp_off = false;
		blocking_notifier_call_chain(&ums512_panel_notifier,
					     UMS512_PANEL_POST_ON, NULL);
	}

	if (level && ret)
		drm_err(&dpu->drm,
			"screen on: level %u FAILED at %s (%d), DPU run, backlight restored, touch %s\n",
			level, step, ret, tp ? "notified" : "not notified");
	else if (level)
		drm_info(&dpu->drm,
			 "screen on: level %u ok, DPU run, backlight restored, touch %s\n",
			 level, tp ? "notified" : "not notified");
	else if (dpu->screen_off)
		drm_info(&dpu->drm,
			 "screen on: level 0: panel sleep out + display on %s, backlight restored, touch %s\n",
			 dpu_panel_result(ret), tp ? "notified" : "not notified");
	dpu->screen_off = false;
	schedule_delayed_work(&dpu->status_work, msecs_to_jiffies(500));
}

static void dpu_crtc_atomic_disable(struct drm_crtc *crtc,
				    struct drm_atomic_state *state)
{
	struct ums512_dpu *dpu = to_dpu(crtc->dev);
	unsigned int level = dpu_off_level_get(dpu);
	unsigned int i;
	int ret;

	cancel_delayed_work_sync(&dpu->status_work);

	/* The in-cell touch controller is quiesced before its panel. */
	if (dpu_tp_follow) {
		dpu->tp_off = true;
		blocking_notifier_call_chain(&ums512_panel_notifier,
					     UMS512_PANEL_PRE_OFF, NULL);
	}

	/*
	 * Stopping the DPU would break the bootloader-owned DSI video stream
	 * and we cannot restart the panel, so "off" means: backlight off,
	 * panel in sleep mode (it ignores the stream but keeps its registers),
	 * all layers blanked and the black background still scanned out.
	 */
	dpu_bl_blank(dpu, true);
	if (level)
		level = dpu_panel_off_deep(dpu, level);
	if (!level) {
		ret = dpu_panel_sleep_in(dpu);
		drm_info(&dpu->drm,
			 "screen off: level 0: backlight off, panel display off + sleep in %s, touch %s\n",
			 dpu_panel_result(ret),
			 dpu->tp_off ? "notified" : "not notified");
	}
	dpu->off_level_used = level;
	dpu->screen_off = true;
	dpu_ddr_scene(dpu, false);
	for (i = 0; i < LAY_HW_MAX; i++)
		lay_wr(dpu, i, REG_LAY_CTRL, 0);
	/* A stopped DPU already has its black frame latched. */
	if (!level)
		dpu_latch(dpu);

	drm_crtc_vblank_off(crtc);
	dpu_int_update(dpu, 0, INT_UPDATE_DONE | INT_ERR);

	spin_lock_irq(&crtc->dev->event_lock);
	if (crtc->state->event && !crtc->state->active) {
		drm_crtc_send_vblank_event(crtc, crtc->state->event);
		crtc->state->event = NULL;
	}
	spin_unlock_irq(&crtc->dev->event_lock);
}

static void dpu_crtc_atomic_flush(struct drm_crtc *crtc,
				  struct drm_atomic_state *state)
{
	struct ums512_dpu *dpu = to_dpu(crtc->dev);
	struct drm_pending_vblank_event *event = crtc->state->event;
	unsigned long flags;

	if (!crtc->state->active)
		return;

	if (event) {
		crtc->state->event = NULL;
		spin_lock_irqsave(&crtc->dev->event_lock, flags);
		if (drm_crtc_vblank_get(crtc) == 0)
			dpu->event = event;	/* completed by UPDATE_DONE irq */
		else
			drm_crtc_send_vblank_event(crtc, event);
		spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
	}

	/* All layer registers are shadowed; latch them at the next frame. */
	dpu_latch(dpu);
}

static int dpu_enable_vblank(struct drm_crtc *crtc)
{
	dpu_int_update(to_dpu(crtc->dev), INT_VSYNC, 0);
	return 0;
}

static void dpu_disable_vblank(struct drm_crtc *crtc)
{
	dpu_int_update(to_dpu(crtc->dev), 0, INT_VSYNC);
}

static const struct drm_crtc_helper_funcs dpu_crtc_helper_funcs = {
	.mode_valid	= dpu_crtc_mode_valid,
	.atomic_check	= dpu_crtc_atomic_check,
	.atomic_flush	= dpu_crtc_atomic_flush,
	.atomic_enable	= dpu_crtc_atomic_enable,
	.atomic_disable	= dpu_crtc_atomic_disable,
};

static const struct drm_crtc_funcs dpu_crtc_funcs = {
	.reset			= drm_atomic_helper_crtc_reset,
	.set_config		= drm_atomic_helper_set_config,
	.page_flip		= drm_atomic_helper_page_flip,
	.atomic_duplicate_state	= drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state	= drm_atomic_helper_crtc_destroy_state,
	.enable_vblank		= dpu_enable_vblank,
	.disable_vblank		= dpu_disable_vblank,
};

static irqreturn_t dpu_irq(int irq, void *data)
{
	struct ums512_dpu *dpu = data;
	struct drm_pending_vblank_event *event;
	u32 sts = readl(dpu->base + REG_DPU_INT_STS);

	if (!sts)
		return IRQ_NONE;
	writel(sts, dpu->base + REG_DPU_INT_CLR);

	if (sts & INT_VSYNC)
		drm_crtc_handle_vblank(&dpu->crtc);

	if (sts & INT_DONE)
		complete(&dpu->stop_done);

	if (sts & INT_UPDATE_DONE) {
		spin_lock(&dpu->drm.event_lock);
		event = dpu->event;
		dpu->event = NULL;
		if (event)
			drm_crtc_send_vblank_event(&dpu->crtc, event);
		spin_unlock(&dpu->drm.event_lock);
		if (event)
			drm_crtc_vblank_put(&dpu->crtc);
	}

	if (sts & INT_ERR) {
		dpu->underflows++;
		drm_err_ratelimited(&dpu->drm, "layer FIFO underflow (%lu)\n",
				     dpu->underflows);
	}

	return IRQ_HANDLED;
}

/* ---- connector ---------------------------------------------------------- */

static int dpu_conn_get_modes(struct drm_connector *connector)
{
	struct ums512_dpu *dpu = to_dpu(connector->dev);

	return drm_connector_helper_get_modes_fixed(connector, &dpu->mode);
}

static const struct drm_connector_helper_funcs dpu_conn_helper_funcs = {
	.get_modes = dpu_conn_get_modes,
};

static const struct drm_connector_funcs dpu_conn_funcs = {
	.reset			= drm_atomic_helper_connector_reset,
	.fill_modes		= drm_helper_probe_single_connector_modes,
	.atomic_duplicate_state	= drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state	= drm_atomic_helper_connector_destroy_state,
};

/* Enable the CRTC (vblank on) before planes are flushed. */
static const struct drm_mode_config_helper_funcs dpu_mode_config_helpers = {
	.atomic_commit_tail = drm_atomic_helper_commit_tail_rpm,
};

static const struct drm_mode_config_funcs dpu_mode_config_funcs = {
	.fb_create	= drm_gem_fb_create_with_dirty,
	.atomic_check	= drm_atomic_helper_check,
	.atomic_commit	= drm_atomic_helper_commit,
};

DEFINE_DRM_GEM_DMA_FOPS(dpu_fops);

/*
 * Dumb buffers are also the graphics buffers of Android here. Userspace asks
 * with this flag for a cached CPU mapping of the buffers it is going to read,
 * and then brackets its accesses with DMA_BUF_IOCTL_SYNC.
 */
#define DPU_DUMB_CPU_CACHED	BIT(0)

static int dpu_dumb_create(struct drm_file *file, struct drm_device *drm,
			   struct drm_mode_create_dumb *args)
{
	struct drm_gem_object *obj;
	int ret;

	if (args->flags & ~DPU_DUMB_CPU_CACHED)
		return -EINVAL;

	ret = drm_gem_dma_dumb_create(file, drm, args);
	if (ret || !(args->flags & DPU_DUMB_CPU_CACHED))
		return ret;

	obj = drm_gem_object_lookup(file, args->handle);
	if (obj) {
		to_drm_gem_dma_obj(obj)->map_cached = true;
		drm_gem_object_put(obj);
	}

	return 0;
}

static const struct drm_driver dpu_drm_driver = {
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.fops	= &dpu_fops,
	.name	= DRIVER_NAME,
	.desc	= DRIVER_DESC,
	.major	= 1,
	.minor	= 0,
	DRM_GEM_DMA_DRIVER_OPS_WITH_DUMB_CREATE(dpu_dumb_create),
	DRM_FBDEV_DMA_DRIVER_OPS,
};

/* ---- read-only register snapshot of the bootloader state ---------------- */

static unsigned int dpu_regdump;
module_param_named(regdump, dpu_regdump, uint, 0444);
MODULE_PARM_DESC(regdump,
		 "Log the bootloader DPU / DSI host registers at probe (1: plain MMIO reads)");

struct rd_reg {
	u16 off;
	const char *name;
	u32 expect;
	u32 mask;	/* 0: no expectation */
};

#define RD(o, n)		{ o, n, 0, 0 }
#define RDX(o, n, e)		{ o, n, e, 0xffffffff }
#define RDM(o, n, e, m)		{ o, n, e, m }

/*
 * Not read on purpose: FIFO and packet launch registers (0x6c, 0x70),
 * interrupt status and clear registers.
 */
static const struct rd_reg rd_dsi[] = {
	RD(0x00, "DSI_VERSION"),			/* 0x100/0x200/0x300 */
	RDX(0x04, "SOFT_RESET", 1),
	RDX(0x0c, "MASK_PROTOCOL_INT", 0xffffffff),
	RDX(0x14, "MASK_INTERNAL_INT", 0xffffffff),
	RDX(0x18, "DSI_MODE_CFG", 2),			/* seen: 2 */
	RDX(0x1c, "VIRTUAL_CHANNEL_ID", 0),
	RDM(0x20, "DPI_VIDEO_FORMAT", 5, 0x3f),
	RDX(0x24, "VIDEO_PKT_CONFIG", 0x4b0),
	RDX(0x28, "VIDEO_LINE_HBLK_TIME", 0x0009000c),
	RDX(0x2c, "VIDEO_LINE_TIME", 0x3b7),
	RDX(0x30, "VIDEO_VBLK_LINES", 0x00c070e0),
	RDX(0x34, "VIDEO_VACTIVE_LINES", 0x780),
	RDX(0x38, "VID_MODE_CFG", 0x8f02),		/* seen: 0x8f02 */
	RD(0x3c, "SDF_MODE_CONFIG"),
	RDX(0x40, "TIMEOUT_CNT_CLK_CONFIG", 6),
	RDX(0x44, "HTX_TO_CONFIG", 0x63101),
	RDX(0x48, "LRX_H_TO_CONFIG", 0x63101),
	RD(0x4c, "RD_PRESP_TO_CONFIG"),
	RD(0x50, "HSWR_PRESP_TO_CONFIG"),
	RD(0x54, "LPWR_PRESP_TO_CONFIG"),
	RD(0x58, "BTA_PRESP_TO_CONFIG"),
	RDX(0x5c, "TX_ESC_CLK_CONFIG", 7),
	RD(0x60, "VACT_CMD_TRANS_LIMIT"),
	RDX(0x64, "VBLK_CMD_TRANS_LIMIT", 0x80),
	RDX(0x68, "CMD_MODE_CFG", 0x010f7f00),		/* seen: 0x010f7f00 */
	RDX(0x74, "PHY_CLK_LANE_LP_CTRL", 1),
	RDM(0x78, "PHY_INTERFACE_CTRL", 0x07, 0xff),
	RD(0x7c, "PHY_TX_TRIGGERS"),
	RD(0x80, "DESKEW_START"), RD(0x84, "DESKEW_MODE"),
	RD(0x88, "DESKEW_TIME"), RD(0x8c, "DESKEW_PERIOD"),
	RD(0x90, "DESKEW_BUSY"), RD(0x94, "DESKEW_LANE_MASK"),
	RD(0x98, "CMD_MODE_STATUS"),			/* seen: 0x2a */
	RDM(0x9c, "PHY_STATUS", BIT(1) | GENMASK(12, 8), BIT(1) | GENMASK(12, 8)),
	RDX(0xa0, "PHY_MIN_STOP_TIME", 0x1c),
	RDX(0xa4, "PHY_LANE_NUM_CONFIG", 3),
	RDX(0xa8, "PHY_CLKLANE_TIME_CONFIG", 0x00010002),
	RDX(0xac, "PHY_DATALANE_TIME_CONFIG", 0x000f003f),
	RDX(0xb0, "MAX_READ_TIME", 0xff3),
	RDX(0xb4, "RX_PKT_CHECK_CONFIG", 3),
	RDX(0xb8, "TA_EN", 1),
	RDX(0xbc, "EOTP_EN", 0),
	RDX(0xc0, "VIDEO_NULLPKT_SIZE", 0),
	RD(0xc4, "DCS_WM_PKT_SIZE"),
	RDX(0xd0, "VIDEO_SIG_DELAY_CONFIG", 0x387),
	RD(0xf0, "PHY_TST_CTRL0"),
	RD(0xf4, "PHY_TST_CTRL1"),
	RD(0x200, "INT_PLL_STS"), RD(0x204, "INT_PLL_MSK"),
};

static const struct rd_reg rd_dpu[] = {
	RD(0x000, "DPU_VERSION"),			/* seen: 0x400 */
	RD(0x004, "DPU_CTRL"),
	RDM(0x008, "DPU_CFG0", 0, BIT(0)),
	RD(0x00c, "DPU_CFG1"),				/* stock kernel: 0x0044aadc */
	RD(0x010, "DPU_CFG2"),				/* stock kernel: 0x14002 */
	RD(0x014, "DPU_SECURE"),
	RDX(0x020, "PANEL_SIZE", 0x078004b0),
	RDX(0x024, "BLEND_SIZE", 0x078004b0),
	RD(0x02c, "BG_COLOR"),
	RD(0x030, "L0_ADDR0"), RD(0x040, "L0_CTRL"), RD(0x044, "L0_SIZE"),
	RD(0x048, "L0_PITCH"), RD(0x04c, "L0_POS"), RD(0x050, "L0_ALPHA"),
	RD(0x1b0, "WB_BASE_ADDR"), RD(0x1b4, "WB_CTRL"), RD(0x1b8, "WB_CFG"),
	RD(0x1e0, "DPU_INT_EN"),
	RD(0x1e8, "DPU_INT_STS"),
	RD(0x1ec, "DPU_INT_RAW"),
	RDM(0x1f0, "DPI_CTRL", BIT(16), BIT(16)),	/* halt enable in stock kernel */
	RDX(0x1f4, "DPI_H_TIMING", 0x0280100c),		/* seen */
	RDX(0x1f8, "DPI_V_TIMING", 0x0e001c0c),		/* seen */
	RD(0x200, "DPU_ENHANCE_CFG"),
	RD(0x360, "DPU_STS0"), RD(0x364, "DPU_STS1"), RD(0x368, "DPU_STS2"),
	RD(0x36c, "DPU_STS3"),
	RD(0x3b0, "FBC_CFG0"),
	RD(0x500, "CORNER_CONFIG"),
};

static void dpu_rd_line(struct device *dev, const char *blk,
			const struct rd_reg *r, u32 v)
{
	if (!r->mask)
		dev_info(dev, "regdump: %-5s %03x %-24s = %08x\n",
			 blk, r->off, r->name, v);
	else
		dev_info(dev, "regdump: %-5s %03x %-24s = %08x expect %08x/%08x %s\n",
			 blk, r->off, r->name, v, r->expect, r->mask,
			 (v & r->mask) == (r->expect & r->mask) ? "OK" : "DIFF");
}

/* Called before the driver writes anything. */
static void dpu_regdump_run(struct ums512_dpu *dpu, struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource *res;
	void __iomem *dsi;
	unsigned int i;

	if (!dpu_regdump)
		return;

	for (i = 0; i < ARRAY_SIZE(rd_dpu); i++)
		dpu_rd_line(dev, "DPU", &rd_dpu[i],
			    readl(dpu->base + rd_dpu[i].off));
	if (dpu->mmu)
		dev_info(dev, "regdump: IOMMU 004 %-24s = %08x\n", "VAU_CFG",
			 readl(dpu->mmu + VAU_CFG));

	res = platform_get_resource(pdev, IORESOURCE_MEM, 2);
	if (!res || resource_size(res) < 0x208)
		return;
	dsi = ioremap(res->start, resource_size(res));
	if (!dsi)
		return;
	for (i = 0; i < ARRAY_SIZE(rd_dsi); i++)
		dpu_rd_line(dev, "DSI", &rd_dsi[i], readl(dsi + rd_dsi[i].off));
	iounmap(dsi);
}

/* ---- probe -------------------------------------------------------------- */

static int dpu_read_mode(struct ums512_dpu *dpu, struct clk *dpi_clk)
{
	struct drm_device *drm = &dpu->drm;
	struct drm_display_mode *m = &dpu->mode;
	u32 size = readl(dpu->base + REG_PANEL_SIZE);
	u32 ht = readl(dpu->base + REG_DPI_H_TIMING);
	u32 vt = readl(dpu->base + REG_DPI_V_TIMING);
	u32 hact = size & 0xffff, vact = size >> 16;

	if (!hact || !vact) {
		drm_err(drm, "DPU not initialised by the bootloader (PANEL_SIZE=0)\n");
		return -ENODEV;
	}
	if (readl(dpu->base + REG_DPU_CFG0) & DPU_CFG0_IF_EDPI) {
		drm_err(drm, "DPU in command (EDPI) mode, unsupported\n");
		return -ENODEV;
	}

	m->hdisplay = hact;
	m->hsync_start = hact + ((ht >> 20) & 0xfff);	/* front porch */
	m->hsync_end = m->hsync_start + (ht & 0xff);	/* sync */
	m->htotal = m->hsync_end + ((ht >> 8) & 0xfff);	/* back porch */
	m->vdisplay = vact;
	m->vsync_start = vact + ((vt >> 20) & 0xfff);
	m->vsync_end = m->vsync_start + (vt & 0xff);
	m->vtotal = m->vsync_end + ((vt >> 8) & 0xfff);

	if (m->htotal == hact || m->vtotal == vact) {
		/* Timings unreadable: fall back to a nominal 60 Hz. */
		m->hsync_start = m->hsync_end = m->htotal = hact;
		m->vsync_start = m->vsync_end = m->vtotal = vact;
	}
	m->clock = DIV_ROUND_UP((unsigned long)m->htotal * m->vtotal * 60, 1000);
	m->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	m->width_mm = dpu->width_mm;
	m->height_mm = dpu->height_mm;
	drm_mode_set_name(m);

	drm_info(drm, "adopted mode " DRM_MODE_FMT " (H=%08x V=%08x)\n",
		 DRM_MODE_ARG(m), ht, vt);
	return 0;
}

/* Threshold above which the AHB fabric treats the DPU requests as urgent. */
static void dpu_init_qos_threshold(struct device *dev)
{
	unsigned int args[3], old;
	struct regmap *map;

	map = syscon_regmap_lookup_by_phandle_args(dev->of_node, "sprd,qos",
						   ARRAY_SIZE(args), args);
	if (IS_ERR(map))
		return;

	if (!regmap_read(map, args[0], &old))
		dev_info(dev, "bus QoS threshold 0x%x, was 0x%x\n",
			 (old & ~args[1]) | args[2], old);
	regmap_update_bits(map, args[0], args[1], args[2]);
}

static int dpu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ums512_dpu *dpu;
	struct drm_device *drm;
	struct drm_plane *primary = NULL;
	struct clk_bulk_data *clks;
	struct clk *dpi_clk;
	struct device_node *fb_np;
	struct resource fb_res;
	unsigned int i;
	int ret;

	dpu = devm_drm_dev_alloc(dev, &dpu_drm_driver, struct ums512_dpu, drm);
	if (IS_ERR(dpu))
		return PTR_ERR(dpu);
	drm = &dpu->drm;
	spin_lock_init(&dpu->lock);
	init_completion(&dpu->stop_done);
	INIT_DELAYED_WORK(&dpu->status_work, dpu_panel_status_work);
	platform_set_drvdata(pdev, drm);

	/* The DPU master port carries 32-bit addresses. */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	/* Plain ioremap: the vendor "dpu"/"iommu" nodes describe these too. */
	dpu->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dpu->base))
		return PTR_ERR(dpu->base);
	dpu->mmu = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(dpu->mmu))
		dpu->mmu = NULL;

	ret = devm_clk_bulk_get_all_enabled(dev, &clks);
	if (ret < 0)
		return dev_err_probe(dev, ret, "clocks\n");
	dpi_clk = devm_clk_get_optional(dev, "dpi");
	if (IS_ERR(dpi_clk))
		dpi_clk = NULL;

	dpu_regdump_run(dpu, pdev);
	schedule_delayed_work(&dpu->status_work, 3 * HZ);

	of_property_read_u32(dev->of_node, "width-mm", &dpu->width_mm);
	of_property_read_u32(dev->of_node, "height-mm", &dpu->height_mm);

	ret = dpu_read_mode(dpu, dpi_clk);
	if (ret)
		return ret;

	dpu->irq = platform_get_irq(pdev, 0);
	if (dpu->irq < 0)
		return dpu->irq;

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;
	drm->mode_config.min_width = 1;
	drm->mode_config.min_height = 1;
	drm->mode_config.max_width = 4096;
	drm->mode_config.max_height = 4096;
	drm->mode_config.preferred_depth = 24;
	drm->mode_config.funcs = &dpu_mode_config_funcs;
	drm->mode_config.helper_private = &dpu_mode_config_helpers;

	for (i = 0; i < NUM_PLANES; i++) {
		enum drm_plane_type type = i ? DRM_PLANE_TYPE_OVERLAY :
					       DRM_PLANE_TYPE_PRIMARY;
		struct drm_plane *plane;

		plane = drmm_universal_plane_alloc(drm, struct drm_plane, dev,
						   1, &dpu_plane_funcs,
						   dpu_formats,
						   ARRAY_SIZE(dpu_formats),
						   NULL, type, NULL);
		if (IS_ERR(plane))
			return PTR_ERR(plane);
		drm_plane_helper_add(plane, &dpu_plane_helper_funcs);
		/* HW blends layers strictly in index order. */
		drm_plane_create_zpos_immutable_property(plane, i);
		drm_plane_create_alpha_property(plane);
		drm_plane_create_blend_mode_property(plane,
				BIT(DRM_MODE_BLEND_PIXEL_NONE) |
				BIT(DRM_MODE_BLEND_PREMULTI) |
				BIT(DRM_MODE_BLEND_COVERAGE));
		if (!i)
			primary = plane;
	}

	ret = drmm_crtc_init_with_planes(drm, &dpu->crtc, primary, NULL,
					 &dpu_crtc_funcs, NULL);
	if (ret)
		return ret;
	drm_crtc_helper_add(&dpu->crtc, &dpu_crtc_helper_funcs);

	ret = drmm_encoder_init(drm, &dpu->encoder, NULL,
				DRM_MODE_ENCODER_DSI, NULL);
	if (ret)
		return ret;
	dpu->encoder.possible_crtcs = drm_crtc_mask(&dpu->crtc);

	ret = drmm_connector_init(drm, &dpu->connector, &dpu_conn_funcs,
				  DRM_MODE_CONNECTOR_DSI, NULL);
	if (ret)
		return ret;
	drm_connector_helper_add(&dpu->connector, &dpu_conn_helper_funcs);
	dpu->connector.status = connector_status_connected;
	ret = drm_connector_attach_encoder(&dpu->connector, &dpu->encoder);
	if (ret)
		return ret;

	ret = drm_vblank_init(drm, 1);
	if (ret)
		return ret;

	/* Quiesce interrupts before hooking the handler. */
	writel(0, dpu->base + REG_DPU_INT_EN);
	writel(0xffffffff, dpu->base + REG_DPU_INT_CLR);
	ret = devm_request_irq(dev, dpu->irq, dpu_irq, 0, DRIVER_NAME, dpu);
	if (ret)
		return ret;

	drm_mode_config_reset(drm);

	/* Take the scanout over from the boot framebuffer. */
	fb_np = of_parse_phandle(dev->of_node, "sprd,boot-framebuffer", 0);
	if (fb_np) {
		if (!of_address_to_resource(fb_np, 0, &fb_res))
			aperture_remove_conflicting_devices(fb_res.start,
							    resource_size(&fb_res),
							    DRIVER_NAME);
		of_node_put(fb_np);
	}

	/*
	 * Our buffers are physical addresses: blank stray layers, put the
	 * display IOMMU in bypass and latch, all before userspace commits.
	 */
	for (i = 1; i < LAY_HW_MAX; i++)
		lay_wr(dpu, i, REG_LAY_CTRL, 0);
	writel(0, dpu->base + REG_BG_COLOR);
	/* AXI QoS from the vendor r4p0 driver; avoids layer FIFO underflow. */
	writel((0xa << 12) | (0xa << 8) | (0xd << 4) | 0xc | BIT(18) | BIT(22),
	       dpu->base + REG_DPU_CFG1);
	writel(0x14002, dpu->base + REG_DPU_CFG2);
	dpu_init_qos_threshold(dev);
	if (dpu->mmu) {
		u32 cfg = readl(dpu->mmu + VAU_CFG);

		/*
		 * Layer 0 still shows the bootloader logo from reserved memory.
		 * Keep it until the first commit, unless its address needs the
		 * IOMMU that is about to be bypassed.
		 */
		if (cfg & VAU_EN) {
			drm_info(drm, "display IOMMU was enabled by bootloader, bypassing\n");
			lay_wr(dpu, 0, REG_LAY_CTRL, 0);
		}
		dpu_latch(dpu);
		writel(cfg & ~(VAU_EN | VAU_GATE_EN), dpu->mmu + VAU_CFG);
	}

	/* The bootloader leaves the panel on. */
	dpu_ddr_scene(dpu, true);

	drm_info(drm, "DPU version %08x\n", readl(dpu->base + REG_DPU_VERSION));

	dpu_bl_init(dpu, pdev);
	dpu_panel_gpio_init(dpu, dev);

	ret = drm_dev_register(drm, 0);
	if (ret)
		return ret;

	drm_client_setup(drm, NULL);
	return 0;
}

static void dpu_remove(struct platform_device *pdev)
{
	struct drm_device *drm = platform_get_drvdata(pdev);

	drm_dev_unplug(drm);
	drm_atomic_helper_shutdown(drm);
}

static void dpu_shutdown(struct platform_device *pdev)
{
	drm_atomic_helper_shutdown(platform_get_drvdata(pdev));
}

static const struct of_device_id dpu_of_match[] = {
	{ .compatible = "sprd,ums512-dpu-kms" },
	{ }
};
MODULE_DEVICE_TABLE(of, dpu_of_match);

static struct platform_driver dpu_platform_driver = {
	.probe		= dpu_probe,
	.remove		= dpu_remove,
	.shutdown	= dpu_shutdown,
	.driver = {
		.name		= DRIVER_NAME,
		.of_match_table	= dpu_of_match,
	},
};
module_platform_driver(dpu_platform_driver);

MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("GPL");
