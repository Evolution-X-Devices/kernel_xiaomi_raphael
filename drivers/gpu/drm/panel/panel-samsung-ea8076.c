// SPDX-License-Identifier: GPL-2.0-only
/*
 * DRM panel driver for the Samsung EA8076 AMOLED panel (1080x2340)
 * found on the Xiaomi Redmi K20 Pro (raphael), and for the Visionox R66456
 * that some of the phones have in its place.
 *
 * The panel is a command mode AMOLED driven over a 4-lane MIPI-DSI
 * link; the DPU paces transfers on the panel's TE signal in hardware.
 * The backlight brightness is a 16-bit DCS 0x51 write.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/kernfs.h>
#include <linux/kobject.h>
#include <linux/math.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>

#include <video/mipi_display.h>

#include <drm/drm_connector.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>
#include <drm/msm_dpu.h>
#include <drm/panel-samsung-ea8076.h>

/* Manufacturer Command Set */
#define MCS_PASSWD1		0xf0
#define MCS_PASSWD2		0xfc
#define MCS_ADDR_SHIFT		0xb0
#define MCS_UNKNOWN_B7		0xb7
#define MCS_BIAS_CURRENT_CTRL	0xd1
#define MCS_UNKNOWN_FF		0xff
#define MCS_OFC			0xe9
#define MCS_UNKNOWN_D9		0xd9
#define MCS_UNKNOWN_C0		0xc0
#define MCS_ERR_FG		0xe1
#define MCS_ERR_FG_MASK		0xe2

/* MIPI_DCS_WRITE_CONTROL_DISPLAY values */
#define EA8076_CTRL_NORMAL	0x20
#define EA8076_CTRL_DOZE_HIGH	0x22
#define EA8076_CTRL_DOZE_LOW	0x23
#define EA8076_CTRL_HBM		0xe0

/* Visionox R66456 */
#define R66456_PROTECT		0xb0
#define R66456_LOW_POWER	0x88

/* Below this level the panel dims with PWM, at and above it with ELVSS. */
#define EA8076_DC_LEVEL		420

/*
 * Stock raphael ships two EA8076 configurations that share every command but
 * the oscillator trim, and pulse VSYNC for a different number of lines. The
 * bootloader names the fitted one on the command line, or the Visionox panel,
 * which has commands of its own.
 */
struct ea8076_variant {
	const char *bootloader_name;
	const struct drm_display_mode *mode;
	u8 osc;
	bool visionox;
};

struct ea8076 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data *supplies;
	const struct ea8076_variant *variant;

	struct kobject *kobj;
	struct kernfs_node *fod_ui_kn;
	struct drm_connector *connector;
	struct work_struct dc_work;

	/* Protects panel commands after power on and the state below. */
	struct mutex lock;
	u16 brightness;
	u16 level;
	bool prepared;
	bool hbm;
	bool fod_hbm;
	bool fod_ui;
	bool dc_dim;
	bool dc_active;
	bool doze;
	bool doze_high;
	enum msm_dpu_panel_power_state state;
};

static BLOCKING_NOTIFIER_HEAD(ea8076_notifiers);

int ea8076_register_notifier(struct notifier_block *nb)
{
	return blocking_notifier_chain_register(&ea8076_notifiers, nb);
}
EXPORT_SYMBOL_GPL(ea8076_register_notifier);

int ea8076_unregister_notifier(struct notifier_block *nb)
{
	return blocking_notifier_chain_unregister(&ea8076_notifiers, nb);
}
EXPORT_SYMBOL_GPL(ea8076_unregister_notifier);

/* Brightness to opacity of the black layer that hides it, 255 is opaque. */
struct ea8076_dim {
	u16 level;
	u8 alpha;
};

/* Keeps the surroundings at the user's brightness while the panel is in HBM. */
static const struct ea8076_dim ea8076_fod_dim[] = {
	{ 1, 239 }, { 9, 233 }, { 21, 226 }, { 42, 216 }, { 63, 208 },
	{ 83, 202 }, { 104, 197 }, { 125, 191 }, { 145, 187 }, { 166, 184 },
	{ 187, 180 }, { 207, 175 }, { 228, 173 }, { 267, 166 }, { 356, 153 },
	{ 445, 143 }, { 534, 132 }, { 623, 126 }, { 712, 117 }, { 801, 110 },
	{ 890, 102 }, { 979, 95 }, { 1068, 89 }, { 1157, 83 }, { 1246, 77 },
	{ 1335, 72 }, { 1424, 66 }, { 1513, 61 }, { 1602, 55 }, { 1691, 50 },
	{ 1780, 45 }, { 1869, 41 }, { 1958, 35 }, { 2047, 31 },
};

static const struct ea8076_dim r66456_fod_dim[] = {
	{ 0, 255 }, { 4, 235 }, { 8, 234 }, { 12, 233 }, { 13, 232 },
	{ 20, 229 }, { 24, 227 }, { 30, 224 }, { 68, 208 }, { 133, 192 },
	{ 218, 176 }, { 328, 160 }, { 486, 144 }, { 642, 128 }, { 832, 112 },
	{ 1043, 96 }, { 1267, 80 }, { 1500, 64 }, { 1770, 48 }, { 2000, 36 },
	{ 2047, 33 },
};

/* The same for brightness levels shown at EA8076_DC_LEVEL. */
static const struct ea8076_dim ea8076_dc_dim[] = {
	{ 1, 205 }, { 23, 191 }, { 45, 164 }, { 67, 145 }, { 89, 130 },
	{ 111, 122 }, { 133, 109 }, { 155, 97 }, { 177, 85 }, { 199, 76 },
	{ 221, 67 }, { 243, 60 }, { 265, 51 }, { 287, 42 }, { 309, 34 },
	{ 331, 27 }, { 353, 22 }, { 375, 16 }, { 397, 7 }, { 420, 0 },
};

static const struct regulator_bulk_data ea8076_supplies[] = {
	{ .supply = "vddio" },
	{ .supply = "vcie" },
};

/* OFC setting */
static const u8 ea8076_ofc[] = {
	0xe9, 0x11, 0x55, 0xa6, 0x75, 0xa3, 0xa6, 0x37, 0xbe, 0x00, 0x1a,
	0xb8,
};

/* Panel timing setup */
static const u8 ea8076_d9[] = {
	0xd9, 0x14, 0x00, 0x00, 0x8f, 0x6e, 0x00, 0x00, 0x8f, 0x2e, 0x6e,
	0x34,
};

/* Panel driving mode setup */
static const u8 ea8076_c0[] = {
	0xc0, 0x31, 0x01, 0x03, 0x00, 0x06, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x50, 0x00, 0x00, 0x40,
	0x3d, 0x00, 0x5e, 0x00, 0x00, 0x00, 0x20, 0x07, 0x20, 0x30, 0x58,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xe0, 0x0b, 0x75, 0xd8, 0x00,
	0x00, 0x00, 0x00, 0xfc, 0x00, 0x00, 0x00, 0xf6, 0x97, 0x0f, 0x6d,
	0xe6, 0xcd, 0x05, 0x21, 0x8b, 0xec, 0xed, 0xed, 0xed, 0x0d, 0x3f,
	0x60, 0x00, 0x67, 0xfd, 0x6d, 0x51, 0xbc, 0xdd, 0xdd, 0x00, 0x00,
	0x07, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x70, 0x2f, 0x00, 0x00, 0x03, 0x2e,
	0x3c, 0x20, 0xe0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x06, 0x8c,
};

static inline struct ea8076 *to_ea8076(struct drm_panel *panel)
{
	return container_of(panel, struct ea8076, panel);
}

static bool ea8076_is_visionox(const struct ea8076 *ctx)
{
	return ctx->variant && ctx->variant->visionox;
}

static u8 ea8076_dim_alpha(const struct ea8076_dim *lut, int count, u16 level)
{
	int i;

	for (i = 0; i < count; i++)
		if (lut[i].level >= level)
			break;
	if (!i)
		return lut[0].alpha;
	if (i == count)
		return lut[count - 1].alpha;

	return lut[i - 1].alpha - (lut[i - 1].alpha - lut[i].alpha) *
	       (level - lut[i - 1].level) / (lut[i].level - lut[i - 1].level);
}

static void ea8076_reset(struct ea8076 *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
}

static int ea8076_on(struct ea8076 *ctx)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi };

	/* Delay 10ms for VCIE power */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_PASSWD1, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_PASSWD2, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_ADDR_SHIFT, 0x0c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_UNKNOWN_FF, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_ADDR_SHIFT, 0x2f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_BIAS_CURRENT_CTRL, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_PASSWD1, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_PASSWD2, 0xa5, 0xa5);

	/* Sleep Out */
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 10);

	/* TE OUT (Vsync On) */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_PASSWD1, 0x5a, 0x5a);

	mipi_dsi_dcs_set_tear_on_multi(&dsi_ctx, MIPI_DSI_DCS_TEAR_MODE_VBLANK);

	/* DBV Smooth Transition */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_UNKNOWN_B7, 0x01, 0x4b);

	/* Edge Dimming Speed Setting */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_ADDR_SHIFT, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_UNKNOWN_B7, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_PASSWD1, 0xa5, 0xa5);

	/* Page Address Set */
	mipi_dsi_dcs_set_page_address_multi(&dsi_ctx, 0x0000, 0x0923);

	/* Set DDIC internal HFP */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_PASSWD1, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_PASSWD2, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_ADDR_SHIFT, 0x23);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_BIAS_CURRENT_CTRL, 0x33);

	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, ea8076_ofc,
					sizeof(ea8076_ofc));
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, ea8076_d9,
					sizeof(ea8076_d9));
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, ea8076_c0,
					sizeof(ea8076_c0));
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_UNKNOWN_C0, 0x31);

	/* Err_FG Setting */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_ERR_FG, 0x00, 0x00, 0xc3, 0x00, 0x22, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_ERR_FG_MASK, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_PASSWD1, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_PASSWD2, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY,
				     0x20);

	/* Brightness Control */
	mipi_dsi_dcs_set_display_brightness_multi(&dsi_ctx, 0x0000);

	/* Adaptive Control */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_POWER_SAVE, 0x00);
	mipi_dsi_msleep(&dsi_ctx, 67);

	/* Display On */
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);

	return dsi_ctx.accum_err;
}

static void ea8076_off(struct ea8076 *ctx)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi };

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
}

static int ea8076_raphael_on(struct ea8076 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	/* Sleep Out */
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 10);

	/* TE OUT (Vsync On) and DBV Smooth Transition */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_PASSWD1, 0x5a, 0x5a);
	mipi_dsi_dcs_set_tear_on_multi(&dsi_ctx, MIPI_DSI_DCS_TEAR_MODE_VBLANK);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_UNKNOWN_B7, 0x01, 0x4b);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_PASSWD1, 0xa5, 0xa5);

	/* Page Address Set */
	mipi_dsi_dcs_set_page_address_multi(&dsi_ctx, 0x0000, 0x0923);

	/* Oscillator and OFC */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_PASSWD1, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_PASSWD2, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_ADDR_SHIFT, 0x23);
	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, MCS_BIAS_CURRENT_CTRL,
					 ctx->variant->osc);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_OFC, 0x11, 0x55, 0xa6,
				     0x75, 0xa3, 0xb9, 0xa1, 0x4a, 0x00, 0x1a,
				     0xb8);

	/* Err_FG Setting */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_ERR_FG, 0x00, 0x00, 0x02,
				     0x02, 0x42, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_ERR_FG_MASK, 0x00, 0x00,
				     0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_ADDR_SHIFT, 0x0c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_ERR_FG, 0x19);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_PASSWD1, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_PASSWD2, 0xa5, 0xa5);

	/* Brightness Control */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY,
				     0x20);
	mipi_dsi_dcs_set_display_brightness_multi(&dsi_ctx, 0x0000);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_POWER_SAVE, 0x00);
	mipi_dsi_msleep(&dsi_ctx, 67);

	/* Display On */
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);

	return dsi_ctx.accum_err;
}

static int r66456_on(struct ea8076 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, R66456_PROTECT, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbb, 0x59, 0xff, 0xff, 0xff,
				     0xef, 0xcf, 0xab, 0x87, 0x63, 0x3f, 0x4a,
				     0x48, 0x46, 0x44, 0x42, 0x40, 0x3e, 0x3c,
				     0x3a, 0x64, 0x00, 0xff, 0xff, 0xff, 0xff,
				     0xff, 0xff, 0xff, 0xff, 0xff, 0x00, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x02, 0x02, 0x42, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd4, 0x00, 0x8d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfa, 0x0f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, R66456_PROTECT, 0x80);

	/* NVM load control */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe6, 0x00);

	mipi_dsi_dcs_set_tear_on_multi(&dsi_ctx, MIPI_DSI_DCS_TEAR_MODE_VBLANK);
	mipi_dsi_dcs_set_column_address_multi(&dsi_ctx, 0x0000, 0x0437);
	mipi_dsi_dcs_set_page_address_multi(&dsi_ctx, 0x0000, 0x0923);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY,
				     EA8076_CTRL_NORMAL);
	mipi_dsi_dcs_set_display_brightness_multi(&dsi_ctx, 0x0000);

	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 110);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);

	return dsi_ctx.accum_err;
}

static int ea8076_write_level(struct ea8076 *ctx, u16 level)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	int ret;

	lockdep_assert_held(&ctx->lock);
	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	ret = mipi_dsi_dcs_set_display_brightness_large(dsi, level);
	dsi->mode_flags |= MIPI_DSI_MODE_LPM;
	if (!ret)
		ctx->level = level;
	return ret;
}

static int ea8076_write_hbm(struct ea8076 *ctx, bool enable)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	lockdep_assert_held(&ctx->lock);
	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	if (enable && ea8076_is_visionox(ctx)) {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, R66456_LOW_POWER, 0x00);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY,
					     EA8076_CTRL_HBM);
	} else if (enable) {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_PASSWD1, 0x5a, 0x5a);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_ADDR_SHIFT, 0x03);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_UNKNOWN_B7, 0xc9);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_PASSWD1, 0xa5, 0xa5);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY,
					     EA8076_CTRL_HBM);
	} else {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY,
					     EA8076_CTRL_NORMAL);
	}
	mipi_dsi_msleep(&dsi_ctx, 16);
	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	return dsi_ctx.accum_err;
}

static int ea8076_write_doze(struct ea8076 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	lockdep_assert_held(&ctx->lock);
	if (ea8076_is_visionox(ctx)) {
		if (ctx->doze_high)
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx,
						     MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
						     0x00, 0xff);
		else
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx,
						     MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
						     0x00, 0x00);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, R66456_LOW_POWER, 0x01);
		return dsi_ctx.accum_err;
	}
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_PASSWD1, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd4, 0x8b);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_ADDR_SHIFT, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc7, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_ADDR_SHIFT, 0x69);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb9, 0x08, 0x8f);
	if (ctx->doze_high)
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY,
					     EA8076_CTRL_DOZE_HIGH);
	else
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY,
					     EA8076_CTRL_DOZE_LOW);
	mipi_dsi_msleep(&dsi_ctx, 1);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MCS_PASSWD1, 0xa5, 0xa5);

	return dsi_ctx.accum_err;
}

static int ea8076_leave_doze(struct ea8076 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	lockdep_assert_held(&ctx->lock);
	if (ea8076_is_visionox(ctx)) {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, R66456_LOW_POWER, 0x00);
		/* Doze used the brightness register for its own level. */
		return dsi_ctx.accum_err ?: ea8076_write_level(ctx, ctx->brightness);
	}
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 16);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY,
				     EA8076_CTRL_NORMAL);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);

	return dsi_ctx.accum_err;
}

static int ea8076_set_doze(struct ea8076 *ctx, bool doze)
{
	int ret;

	lockdep_assert_held(&ctx->lock);
	if (!ctx->prepared || ctx->doze == doze)
		return 0;

	ret = doze ? ea8076_write_doze(ctx) : ea8076_leave_doze(ctx);
	/* Both overwrite HBM in the same register. */
	if (!ret && (ctx->fod_hbm || (ctx->hbm && !doze)))
		ret = ea8076_write_hbm(ctx, true);
	if (!ret)
		ctx->doze = doze;
	return ret;
}

static int ea8076_fod_alpha(void *data, enum msm_dpu_fingerprint_scene scene)
{
	struct ea8076 *ctx = data;

	guard(mutex)(&ctx->lock);
	if (ea8076_is_visionox(ctx))
		return ea8076_dim_alpha(r66456_fod_dim, ARRAY_SIZE(r66456_fod_dim),
					ctx->brightness);
	return ea8076_dim_alpha(ea8076_fod_dim, ARRAY_SIZE(ea8076_fod_dim),
				ctx->brightness);
}

static int ea8076_fod_hbm(void *data, enum msm_dpu_fingerprint_scene scene, bool enable)
{
	struct ea8076 *ctx = data;
	int ret = 0;

	guard(mutex)(&ctx->lock);
	if (!ctx->prepared) {
		ctx->fod_hbm = false;
		return enable ? -EPIPE : 0;
	}
	if (ctx->fod_hbm == enable)
		return 0;

	if (enable) {
		ret = ea8076_write_hbm(ctx, true);
	} else {
		/* DC dimming was off meanwhile. Come back at the real level. */
		if (ctx->level != ctx->brightness)
			ret = ea8076_write_level(ctx, ctx->brightness);
		if (!ret && !ctx->hbm)
			ret = ea8076_write_hbm(ctx, false);
		if (!ret && ctx->doze)
			ret = ea8076_write_doze(ctx);
	}
	if (ret)
		return ret;

	ctx->fod_hbm = enable;
	if (!enable && ctx->dc_dim)
		schedule_work(&ctx->dc_work);
	return 0;
}

static void ea8076_fod_ready(void *data, bool ready)
{
	struct ea8076 *ctx = data;

	guard(mutex)(&ctx->lock);
	if (ctx->fod_ui == ready)
		return;

	ctx->fod_ui = ready;
	if (ctx->fod_ui_kn)
		sysfs_notify_dirent(ctx->fod_ui_kn);
}

static const struct msm_dpu_fingerprint_panel_ops ea8076_fod_ops = {
	.follow_layer = true,
	.read_dim_alpha = ea8076_fod_alpha,
	.set_hbm = ea8076_fod_hbm,
	.report_ready = ea8076_fod_ready,
};

static bool ea8076_dc_wanted(struct ea8076 *ctx)
{
	lockdep_assert_held(&ctx->lock);
	/* The Visionox panel has no table for it. */
	if (ea8076_is_visionox(ctx))
		return false;
	return ctx->dc_dim && ctx->connector && ctx->prepared && !ctx->doze &&
	       !ctx->hbm && !ctx->fod_hbm && ctx->brightness &&
	       ctx->brightness < EA8076_DC_LEVEL;
}

static struct msm_dpu_dc_dimming
ea8076_dc_read(void *data, unsigned int vrefresh, enum msm_dpu_panel_power_state state)
{
	struct ea8076 *ctx = data;
	u16 scale;

	guard(mutex)(&ctx->lock);
	if (state != MSM_DPU_PANEL_ON || !ea8076_dc_wanted(ctx))
		return (struct msm_dpu_dc_dimming){};

	scale = mult_frac(MSM_DPU_PCC_IDENTITY,
			  255 - ea8076_dim_alpha(ea8076_dc_dim, ARRAY_SIZE(ea8076_dc_dim),
						 ctx->brightness), 255);
	return (struct msm_dpu_dc_dimming) {
		.enable = true,
		.r_pcc = scale,
		.g_pcc = scale,
		.b_pcc = scale,
	};
}

/* Change the level only when the darker of both frames is on the panel. */
static int ea8076_dc_prepare(void *data, struct msm_dpu_dc_dimming dimming)
{
	struct ea8076 *ctx = data;
	bool was_active;

	guard(mutex)(&ctx->lock);
	was_active = ctx->dc_active;
	ctx->dc_active = dimming.enable;
	if (!ctx->prepared || ctx->fod_hbm)
		return 0;

	if (dimming.enable) {
		if (ctx->level < EA8076_DC_LEVEL)
			return 1;
		return ctx->level == EA8076_DC_LEVEL ? 0 :
		       ea8076_write_level(ctx, EA8076_DC_LEVEL);
	}

	if (ctx->level == ctx->brightness)
		return 0;
	if (was_active && ctx->brightness && ctx->brightness < ctx->level)
		return 1;
	return ea8076_write_level(ctx, ctx->brightness);
}

static int ea8076_dc_finish(void *data, struct msm_dpu_dc_dimming dimming)
{
	struct ea8076 *ctx = data;

	guard(mutex)(&ctx->lock);
	if (!ctx->prepared || ctx->fod_hbm)
		return 0;
	if (dimming.enable && !ea8076_dc_wanted(ctx)) {
		/* Brightness changed during the transfer. */
		schedule_work(&ctx->dc_work);
		return 0;
	}
	return ea8076_write_level(ctx, dimming.enable ? EA8076_DC_LEVEL : ctx->brightness);
}

static const struct msm_dpu_dc_dimming_ops ea8076_dc_ops = {
	.read = ea8076_dc_read,
	.prepare = ea8076_dc_prepare,
	.finish = ea8076_dc_finish,
};

static void ea8076_dc_work(struct work_struct *work)
{
	struct ea8076 *ctx = container_of(work, struct ea8076, dc_work);
	struct drm_connector *connector = READ_ONCE(ctx->connector);
	int ret;

	if (!connector)
		return;
	ret = msm_dpu_update_dc_dimming(connector);
	if (ret)
		dev_warn_ratelimited(&ctx->dsi->dev, "failed to update DC dimming: %d\n", ret);
}

static void ea8076_lp_changed(void *data, enum msm_dpu_panel_power_state state)
{
	struct ea8076 *ctx = data;
	int ret;

	if (ctx->state != state) {
		ctx->state = state;
		blocking_notifier_call_chain(&ea8076_notifiers, state, NULL);
	}

	guard(mutex)(&ctx->lock);
	if (state == MSM_DPU_PANEL_OFF)
		return;

	ret = ea8076_set_doze(ctx, state != MSM_DPU_PANEL_ON);
	if (ret)
		dev_err_ratelimited(&ctx->dsi->dev, "failed to change doze: %d\n", ret);
}

static const struct msm_dpu_panel_ops ea8076_dpu_ops = {
	.lp_mode_changed = ea8076_lp_changed,
};

static void ea8076_attach_dpu(struct ea8076 *ctx, struct drm_connector *connector)
{
	if (ctx->connector)
		return;

	if (msm_dpu_register_panel_ops(connector, &ea8076_dpu_ops, ctx))
		return;
	if (msm_dpu_register_fingerprint_panel(connector, &ea8076_fod_ops, ctx))
		goto err_panel;
	if (msm_dpu_register_dc_dimming_panel(connector, &ea8076_dc_ops, ctx))
		goto err_fingerprint;

	drm_connector_get(connector);
	scoped_guard(mutex, &ctx->lock)
		WRITE_ONCE(ctx->connector, connector);
	return;

err_fingerprint:
	msm_dpu_unregister_fingerprint_panel(connector);
err_panel:
	msm_dpu_unregister_panel_ops(connector);
}

static void ea8076_detach_dpu(struct ea8076 *ctx)
{
	struct drm_connector *connector = ctx->connector;

	if (!connector)
		return;

	scoped_guard(mutex, &ctx->lock)
		WRITE_ONCE(ctx->connector, NULL);
	cancel_work_sync(&ctx->dc_work);
	msm_dpu_unregister_dc_dimming_panel(connector);
	msm_dpu_unregister_fingerprint_panel(connector);
	msm_dpu_unregister_panel_ops(connector);
	drm_connector_put(connector);
}

/* The sysfs directory has no device behind it, and there is one panel. */
static struct ea8076 *ea8076_primary;

static ssize_t fod_ui_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", READ_ONCE(ea8076_primary->fod_ui));
}

static ssize_t fod_dim_alpha_show(struct kobject *kobj, struct kobj_attribute *attr,
				  char *buf)
{
	return sysfs_emit(buf, "%d\n", ea8076_fod_alpha(ea8076_primary,
							MSM_DPU_FINGERPRINT_NORMAL));
}

static ssize_t dc_dim_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", READ_ONCE(ea8076_primary->dc_dim));
}

static ssize_t dc_dim_store(struct kobject *kobj, struct kobj_attribute *attr,
			    const char *buf, size_t count)
{
	struct ea8076 *ctx = ea8076_primary;
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	scoped_guard(mutex, &ctx->lock)
		ctx->dc_dim = enable;
	schedule_work(&ctx->dc_work);
	return count;
}

static ssize_t hbm_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", READ_ONCE(ea8076_primary->hbm));
}

static ssize_t hbm_store(struct kobject *kobj, struct kobj_attribute *attr,
			 const char *buf, size_t count)
{
	struct ea8076 *ctx = ea8076_primary;
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	scoped_guard(mutex, &ctx->lock) {
		if (ctx->hbm == enable)
			return count;
		/* The fingerprint scan owns HBM, and restores this one after it. */
		if (ctx->prepared && !ctx->fod_hbm && !ctx->doze) {
			ret = ea8076_write_hbm(ctx, enable);
			if (ret)
				return ret;
		}
		ctx->hbm = enable;
	}
	schedule_work(&ctx->dc_work);
	return count;
}

static ssize_t doze_mode_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", READ_ONCE(ea8076_primary->doze_high));
}

static ssize_t doze_mode_store(struct kobject *kobj, struct kobj_attribute *attr,
			       const char *buf, size_t count)
{
	struct ea8076 *ctx = ea8076_primary;
	unsigned int mode;
	int ret;

	ret = kstrtouint(buf, 10, &mode);
	if (ret)
		return ret;
	if (mode > 1)
		return -EINVAL;

	guard(mutex)(&ctx->lock);
	if (ctx->doze_high == mode)
		return count;
	ctx->doze_high = mode;
	if (ctx->prepared && ctx->doze && !ctx->fod_hbm)
		ret = ea8076_write_doze(ctx);
	return ret ?: count;
}

static ssize_t doze_status_show(struct kobject *kobj, struct kobj_attribute *attr,
				char *buf)
{
	return sysfs_emit(buf, "%u\n", READ_ONCE(ea8076_primary->doze));
}

static ssize_t doze_status_store(struct kobject *kobj, struct kobj_attribute *attr,
				 const char *buf, size_t count)
{
	struct ea8076 *ctx = ea8076_primary;
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	guard(mutex)(&ctx->lock);
	ret = ea8076_set_doze(ctx, enable);
	return ret ?: count;
}

static struct kobj_attribute ea8076_fod_ui_attr = __ATTR_RO(fod_ui);
static struct kobj_attribute ea8076_fod_dim_alpha_attr = __ATTR_RO(fod_dim_alpha);
static struct kobj_attribute ea8076_dc_dim_attr = __ATTR_RW(dc_dim);
static struct kobj_attribute ea8076_hbm_attr = __ATTR_RW(hbm);
static struct kobj_attribute ea8076_doze_mode_attr = __ATTR_RW(doze_mode);
static struct kobj_attribute ea8076_doze_status_attr = __ATTR_RW(doze_status);

static const struct attribute *ea8076_attrs[] = {
	&ea8076_fod_ui_attr.attr,
	&ea8076_fod_dim_alpha_attr.attr,
	&ea8076_dc_dim_attr.attr,
	&ea8076_hbm_attr.attr,
	&ea8076_doze_mode_attr.attr,
	&ea8076_doze_status_attr.attr,
	NULL,
};

static void ea8076_remove_sysfs(void *data)
{
	struct ea8076 *ctx = data;
	struct kernfs_node *kn;

	scoped_guard(mutex, &ctx->lock) {
		kn = ctx->fod_ui_kn;
		ctx->fod_ui_kn = NULL;
	}
	sysfs_put(kn);
	sysfs_remove_files(ctx->kobj, ea8076_attrs);
	kobject_put(ctx->kobj);
	ea8076_primary = NULL;
}

/* The vendor HALs use the path of the 4.14 display device. */
static int ea8076_add_sysfs(struct ea8076 *ctx)
{
	struct device_node *soc __free(device_node) = of_find_node_by_path("/soc");
	struct platform_device *pdev __free(platform_device_put) = NULL;
	int ret;

	if (soc)
		pdev = of_find_device_by_node(soc);
	if (!pdev || ea8076_primary)
		return 0;

	ctx->kobj = kobject_create_and_add("soc:qcom,dsi-display-primary", &pdev->dev.kobj);
	if (!ctx->kobj)
		return -ENOMEM;

	ea8076_primary = ctx;
	ret = sysfs_create_files(ctx->kobj, ea8076_attrs);
	if (ret) {
		kobject_put(ctx->kobj);
		ea8076_primary = NULL;
		return ret;
	}
	ctx->fod_ui_kn = sysfs_get_dirent(ctx->kobj->sd, "fod_ui");
	return devm_add_action_or_reset(&ctx->dsi->dev, ea8076_remove_sysfs, ctx);
}

static int ea8076_prepare(struct drm_panel *panel)
{
	struct ea8076 *ctx = to_ea8076(panel);
	int ret;

	guard(mutex)(&ctx->lock);
	ret = regulator_bulk_enable(ARRAY_SIZE(ea8076_supplies), ctx->supplies);
	if (ret < 0)
		return ret;

	ea8076_reset(ctx);

	if (ea8076_is_visionox(ctx))
		ret = r66456_on(ctx);
	else
		ret = ctx->variant ? ea8076_raphael_on(ctx) : ea8076_on(ctx);
	if (ret < 0) {
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		regulator_bulk_disable(ARRAY_SIZE(ea8076_supplies), ctx->supplies);
		return ret;
	}

	ctx->prepared = true;
	ctx->level = 0;
	ctx->dc_active = false;
	ctx->fod_hbm = false;
	ctx->doze = false;
	if (ctx->hbm && ea8076_write_hbm(ctx, true))
		ctx->hbm = false;

	return 0;
}

static int ea8076_unprepare(struct drm_panel *panel)
{
	struct ea8076 *ctx = to_ea8076(panel);

	guard(mutex)(&ctx->lock);
	ctx->prepared = false;
	ctx->fod_hbm = false;
	ctx->doze = false;
	ea8076_off(ctx);

	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	regulator_bulk_disable(ARRAY_SIZE(ea8076_supplies), ctx->supplies);

	return 0;
}

static const struct drm_display_mode ea8076_mode = {
	.clock = (1080 + 64 + 20 + 64) * (2340 + 64 + 20 + 64) * 60 / 1000,
	.hdisplay = 1080,
	.hsync_start = 1080 + 64,
	.hsync_end = 1080 + 64 + 20,
	.htotal = 1080 + 64 + 20 + 64,
	.vdisplay = 2340,
	.vsync_start = 2340 + 64,
	.vsync_end = 2340 + 64 + 20,
	.vtotal = 2340 + 64 + 20 + 64,
	.width_mm = 68,
	.height_mm = 147,
	.type = DRM_MODE_TYPE_DRIVER,
};

static const struct drm_display_mode ea8076_global_mode = {
	.clock = (1080 + 64 + 20 + 64) * (2340 + 64 + 27 + 64) * 60 / 1000,
	.hdisplay = 1080,
	.hsync_start = 1080 + 64,
	.hsync_end = 1080 + 64 + 20,
	.htotal = 1080 + 64 + 20 + 64,
	.vdisplay = 2340,
	.vsync_start = 2340 + 64,
	.vsync_end = 2340 + 64 + 27,
	.vtotal = 2340 + 64 + 27 + 64,
	.width_mm = 68,
	.height_mm = 147,
	.type = DRM_MODE_TYPE_DRIVER,
};

static const struct ea8076_variant ea8076_variants[] = {
	{ "dsi_ss_fhd_ea8076_global_cmd_display", &ea8076_global_mode, 0x11 },
	{ "dsi_ss_fhd_ea8076_cmd_display", &ea8076_mode, 0x0f },
	{ "dsi_visionox_fhd_r66456_f11_cmd_display", &ea8076_mode, .visionox = true },
};

static const struct ea8076_variant *ea8076_find_variant(void)
{
	const char *bootargs;
	int i;

	if (!of_chosen || of_property_read_string(of_chosen, "bootargs", &bootargs))
		return NULL;

	for (i = 0; i < ARRAY_SIZE(ea8076_variants); i++)
		if (strstr(bootargs, ea8076_variants[i].bootloader_name))
			return &ea8076_variants[i];

	return NULL;
}

static int ea8076_get_modes(struct drm_panel *panel,
			    struct drm_connector *connector)
{
	struct ea8076 *ctx = to_ea8076(panel);

	ea8076_attach_dpu(ctx, connector);

	return drm_connector_helper_get_modes_fixed(connector,
			ctx->variant ? ctx->variant->mode : &ea8076_mode);
}

static const struct drm_panel_funcs ea8076_panel_funcs = {
	.prepare = ea8076_prepare,
	.unprepare = ea8076_unprepare,
	.get_modes = ea8076_get_modes,
};

static int ea8076_bl_update_status(struct backlight_device *bl)
{
	struct ea8076 *ctx = bl_get_data(bl);

	guard(mutex)(&ctx->lock);
	ctx->brightness = backlight_get_brightness(bl);
	if (!ctx->prepared)
		return 0;
	/* Applied when it leaves doze. */
	if (ctx->doze && ea8076_is_visionox(ctx))
		return 0;

	if (ctx->dc_active || ea8076_dc_wanted(ctx))
		schedule_work(&ctx->dc_work);
	/* The frame that changes the pixels changes the level along with them. */
	if (ctx->dc_active && ctx->brightness)
		return 0;

	return ea8076_write_level(ctx, ctx->brightness);
}

static int ea8076_bl_get_brightness(struct backlight_device *bl)
{
	struct ea8076 *ctx = bl_get_data(bl);

	return READ_ONCE(ctx->brightness);
}

static const struct backlight_ops ea8076_bl_ops = {
	.update_status = ea8076_bl_update_status,
	.get_brightness = ea8076_bl_get_brightness,
};

static struct backlight_device *
ea8076_create_backlight(struct ea8076 *ctx)
{
	struct device *dev = &ctx->dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = 1023,
		.max_brightness = 2047,
	};

	ctx->brightness = props.brightness;
	/* Android's light HAL looks for this name. */
	return devm_backlight_device_register(dev, "panel0-backlight", dev, ctx,
					      &ea8076_bl_ops, &props);
}

static int ea8076_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct ea8076 *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct ea8076, panel,
				   &ea8076_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ret = devm_regulator_bulk_get_const(&dsi->dev,
					    ARRAY_SIZE(ea8076_supplies),
					    ea8076_supplies, &ctx->supplies);
	if (ret < 0)
		return dev_err_probe(dev, ret, "Failed to get regulators\n");

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset-gpios\n");

	ctx->variant = ea8076_find_variant();
	dev_info(dev, "panel variant: %s\n",
		 ctx->variant ? ctx->variant->bootloader_name : "default");

	ctx->dsi = dsi;
	mutex_init(&ctx->lock);
	INIT_WORK(&ctx->dc_work, ea8076_dc_work);
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO_BURST |
			  MIPI_DSI_CLOCK_NON_CONTINUOUS | MIPI_DSI_MODE_LPM;

	ctx->panel.prepare_prev_first = true;

	ret = ea8076_add_sysfs(ctx);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to add sysfs attributes\n");

	ctx->panel.backlight = ea8076_create_backlight(ctx);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "Failed to create backlight\n");

	drm_panel_add(&ctx->panel);

	ret = devm_mipi_dsi_attach(dev, dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "Failed to attach to DSI host\n");
	}

	return 0;
}

static void ea8076_remove(struct mipi_dsi_device *dsi)
{
	struct ea8076 *ctx = mipi_dsi_get_drvdata(dsi);

	ea8076_detach_dpu(ctx);
	cancel_work_sync(&ctx->dc_work);
	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id ea8076_of_match[] = {
	{ .compatible = "samsung,ea8076" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ea8076_of_match);

static struct mipi_dsi_driver ea8076_driver = {
	.probe = ea8076_probe,
	.remove = ea8076_remove,
	.driver = {
		.name = "panel-samsung-ea8076",
		.of_match_table = ea8076_of_match,
	},
};
module_mipi_dsi_driver(ea8076_driver);

MODULE_AUTHOR("GengWei1997 <gw19970326@gmail.com>");
MODULE_DESCRIPTION("DRM driver for the Samsung EA8076 FHD AMOLED DSI panel");
MODULE_LICENSE("GPL");
