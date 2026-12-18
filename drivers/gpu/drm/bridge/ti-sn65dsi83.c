// SPDX-License-Identifier: GPL-2.0
/*
 * SN65DSI83 DSI to LVDS bridge driver
 *
 * Copyright (C) 2022 Noccarc Robotics Pvt. Ltd.
 * Author: Deepak Kapure  <deepak.k@noccarc.com>
 *
 */
/* #define DEBUG */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>

#include <asm/unaligned.h>

#include <drm/drm_atomic_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_crtc_helper.h>
#include <drm/drm_dp_helper.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_of.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>


/* ID registers */
#define REG_ID(n)				                (0x00 + (n))
/* Reset and clock registers */
#define REG_RC_RESET				            0x09
#define  REG_RC_RESET_SOFT_RESET		        BIT(0)
#define REG_RC_LVDS_PLL				            0x0a
#define  REG_RC_LVDS_PLL_PLL_EN_STAT		    BIT(7)
#define  REG_RC_LVDS_PLL_LVDS_CLK_RANGE(n)	    (((n) & 0x7) << 1)
#define  REG_RC_LVDS_PLL_HS_CLK_SRC_DPHY	    BIT(0)
#define REG_RC_DSI_CLK				            0x0b
#define  REG_RC_DSI_CLK_DSI_CLK_DIVIDER(n)	    (((n) & 0x1f) << 3)
#define  REG_RC_DSI_CLK_REFCLK_MULTIPLIER(n)	((n) & 0x3)
#define REG_RC_PLL_EN				            0x0d
#define  REG_RC_PLL_EN_PLL_EN			        BIT(0)
/* DSI registers */
#define REG_DSI_LANE				            0x10
#define  REG_DSI_LANE_LEFT_RIGHT_PIXELS		    BIT(7)	      /* DSI85-only */
#define  REG_DSI_LANE_DSI_CHANNEL_MODE_DUAL	    0	          /* DSI85-only */
#define  REG_DSI_LANE_DSI_CHANNEL_MODE_2SINGLE	BIT(6)	      /* DSI85-only */
#define  REG_DSI_LANE_DSI_CHANNEL_MODE_SINGLE	BIT(5)
#define  REG_DSI_LANE_CHA_DSI_LANES(n)		    (((n) & 0x3) << 3)
#define  REG_DSI_LANE_CHB_DSI_LANES(n)		    (((n) & 0x3) << 1)
#define  REG_DSI_LANE_SOT_ERR_TOL_DIS		    BIT(0)
#define REG_DSI_EQ				                0x11
#define  REG_DSI_EQ_CHA_DSI_DATA_EQ(n)		    (((n) & 0x3) << 6)
#define  REG_DSI_EQ_CHA_DSI_CLK_EQ(n)		    (((n) & 0x3) << 2)
#define REG_DSI_CLK				                0x12
#define  REG_DSI_CLK_CHA_DSI_CLK_RANGE(n)	    ((n) & 0xff)
/* LVDS registers */
#define REG_LVDS_FMT				            0x18
#define  REG_LVDS_FMT_DE_NEG_POLARITY		    BIT(7)
#define  REG_LVDS_FMT_HS_NEG_POLARITY		    BIT(6)
#define  REG_LVDS_FMT_VS_NEG_POLARITY		    BIT(5)
#define  REG_LVDS_FMT_LVDS_LINK_CFG		        BIT(4)	      /* 0:AB 1:A-only */
#define  REG_LVDS_FMT_CHA_24BPP_MODE		    BIT(3)
#define  REG_LVDS_FMT_CHB_24BPP_MODE		    BIT(2)
#define  REG_LVDS_FMT_CHA_24BPP_FORMAT1		    BIT(1)
#define  REG_LVDS_FMT_CHB_24BPP_FORMAT1		    BIT(0)
#define REG_LVDS_VCOM				            0x19
#define  REG_LVDS_VCOM_CHA_LVDS_VOCM		    BIT(6)
#define  REG_LVDS_VCOM_CHB_LVDS_VOCM		    BIT(4)
#define  REG_LVDS_VCOM_CHA_LVDS_VOD_SWING(n)	(((n) & 0x3) << 2)
#define  REG_LVDS_VCOM_CHB_LVDS_VOD_SWING(n)	((n) & 0x3)
#define REG_LVDS_LANE				            0x1a
#define  REG_LVDS_LANE_EVEN_ODD_SWAP		    BIT(6)
#define  REG_LVDS_LANE_CHA_REVERSE_LVDS		    BIT(5)
#define  REG_LVDS_LANE_CHB_REVERSE_LVDS		    BIT(4)
#define  REG_LVDS_LANE_CHA_LVDS_TERM		    BIT(1)
#define  REG_LVDS_LANE_CHB_LVDS_TERM		    BIT(0)
#define REG_LVDS_CM				                0x1b
#define  REG_LVDS_CM_CHA_LVDS_CM_ADJUST(n)	    (((n) & 0x3) << 4)
#define  REG_LVDS_CM_CHB_LVDS_CM_ADJUST(n)	    ((n) & 0x3)
/* Video registers */
#define REG_VID_CHA_ACTIVE_LINE_LENGTH_LOW	    0x20
#define REG_VID_CHA_ACTIVE_LINE_LENGTH_HIGH	    0x21
#define REG_VID_CHA_VERTICAL_DISPLAY_SIZE_LOW	0x24
#define REG_VID_CHA_VERTICAL_DISPLAY_SIZE_HIGH	0x25
#define REG_VID_CHA_SYNC_DELAY_LOW		        0x28
#define REG_VID_CHA_SYNC_DELAY_HIGH		        0x29
#define REG_VID_CHA_HSYNC_PULSE_WIDTH_LOW	    0x2c
#define REG_VID_CHA_HSYNC_PULSE_WIDTH_HIGH	    0x2d
#define REG_VID_CHA_VSYNC_PULSE_WIDTH_LOW	    0x30
#define REG_VID_CHA_VSYNC_PULSE_WIDTH_HIGH	    0x31
#define REG_VID_CHA_HORIZONTAL_BACK_PORCH	    0x34
#define REG_VID_CHA_VERTICAL_BACK_PORCH		    0x36
#define REG_VID_CHA_HORIZONTAL_FRONT_PORCH	    0x38
#define REG_VID_CHA_VERTICAL_FRONT_PORCH	    0x3a
#define REG_VID_CHA_TEST_PATTERN		        0x3c
/* IRQ registers */
#define REG_IRQ_GLOBAL				            0xe0
#define  REG_IRQ_GLOBAL_IRQ_EN			        BIT(0)
#define REG_IRQ_EN				                0xe1
#define  REG_IRQ_EN_CHA_SYNCH_ERR_EN		    BIT(7)
#define  REG_IRQ_EN_CHA_CRC_ERR_EN		        BIT(6)
#define  REG_IRQ_EN_CHA_UNC_ECC_ERR_EN		    BIT(5)
#define  REG_IRQ_EN_CHA_COR_ECC_ERR_EN		    BIT(4)
#define  REG_IRQ_EN_CHA_LLP_ERR_EN		        BIT(3)
#define  REG_IRQ_EN_CHA_SOT_BIT_ERR_EN		    BIT(2)
#define  REG_IRQ_EN_CHA_PLL_UNLOCK_EN		    BIT(0)
#define REG_IRQ_STAT				            0xe5
#define  REG_IRQ_STAT_CHA_SYNCH_ERR		        BIT(7)
#define  REG_IRQ_STAT_CHA_CRC_ERR		        BIT(6)
#define  REG_IRQ_STAT_CHA_UNC_ECC_ERR		    BIT(5)
#define  REG_IRQ_STAT_CHA_COR_ECC_ERR		    BIT(4)
#define  REG_IRQ_STAT_CHA_LLP_ERR		        BIT(3)
#define  REG_IRQ_STAT_CHA_SOT_BIT_ERR		    BIT(2)
#define  REG_IRQ_STAT_CHA_PLL_UNLOCK		    BIT(0)

/*
 * Noccarc: runtime monitor (ported from NX5 commit 3818b595).
 *
 * Before this, 0xE5 was checked only once at enable. After that nothing
 * watched the bridge, so an ESD/EFT hit that unlocks the LVDS PLL,
 * corrupts DSI packets or resets the chip left the screen dead until a
 * reboot or the next modeset.
 *
 * Detection: poll every MON_POLL_MS (and at once on DSI_IRQN, if the DT
 * gives an interrupt). Each poll reads and clears 0xE5 and reads back
 * 0x0A/0x0D/0x10/0x18. The read-back is the only way to see a bridge
 * that was reset by ESD: that also clears 0xE0/0xE1/0xE5, so no IRQ
 * arrives and 0xE5 reads 0 while LVDS is dead.
 *
 * Fault rules:
 *  - CSR read-back differs from what was written: full re-init now.
 *  - PLL_UNLOCK flagged: recover now.
 *  - Any other DSI error (SYNCH, CRC, UNC_ECC, LLP, SOT) or an I2C
 *    failure: recover only if seen on MON_ERR_POLLS polls in a row, so a
 *    single EFT burst that the bridge rides through causes no blanking.
 *  - COR_ECC alone is ignored (the bridge already corrected it).
 *
 * Recovery: soft reset (0x09, CSRs kept, EN stays high) first, if the
 * CSRs are intact. If that does not clear it, full re-init (EN toggle +
 * all CSRs). If that fails, retry every MON_SLOW_MS.
 *
 * V730i: the DV150X0M is normally white, so the EN toggle of a full
 * re-init shows a short white frame (panel VDD and backlight stay on).
 * The soft reset does not stop LVDS.
 */
#define MON_POLL_MS				500
#define MON_SLOW_MS				5000
#define MON_ERR_POLLS				2
#define MON_INIT_TRIES				3
#define MON_FULL_TRIES				2
#define REG_IRQ_STAT_IGNORE			REG_IRQ_STAT_CHA_COR_ECC_ERR
#define REG_RC_LVDS_PLL_CFG_MASK		0x0f
/* All error IRQs except COR_ECC (already corrected by the bridge). */
#define REG_IRQ_EN_MASK				(REG_IRQ_EN_CHA_SYNCH_ERR_EN | \
						 REG_IRQ_EN_CHA_CRC_ERR_EN | \
						 REG_IRQ_EN_CHA_UNC_ECC_ERR_EN | \
						 REG_IRQ_EN_CHA_LLP_ERR_EN | \
						 REG_IRQ_EN_CHA_SOT_BIT_ERR_EN | \
						 REG_IRQ_EN_CHA_PLL_UNLOCK_EN)

#define SINGLE_LINK		                        1
#define DUAL_LINK		                        2


enum sn65dsi83_ports {
	SN65DSI83_DSI_IN,
	SN65DSI83_LVDS_OUT0,
	SN65DSI83_LVDS_OUT1,
};


struct ti_data {
	struct i2c_client	*i2c;
	struct device		*dev;

	struct drm_bridge	bridge;
	struct drm_bridge	*panel_bridge;

	struct device_node       *host_node;
	struct mipi_dsi_device   *dsi;
	u8 num_dsi_lanes;

	struct regulator	*vdd;
	struct regulator	*vcc;
	struct gpio_desc	*enable_gpio;
	bool			supplies_on;	/* vcc/vdd enabled by pre_enable */
	struct drm_panel	*panel;	/* for ordered shutdown */
	u8			lvds_link; /* single-link or dual-link */
	u8			bpc;

	/* runtime monitor */
	struct mutex		lock;		/* hw access: enable/disable vs monitor */
	struct delayed_work	monitor;
	bool			monitoring;
	bool			need_full;	/* last full init failed */
	struct drm_display_mode	mode;		/* copy of the mode in use */
	bool			fmt_24bpp;
	bool			fmt_jeida;
	u8			exp_lvds_pll;	/* 0x0A config bits written */
	u8			exp_dsi_lane;	/* 0x10 */
	u8			exp_lvds_fmt;	/* 0x18 */
	int			irq;		/* DSI_IRQN, 0 if not in DT */
	unsigned int		irq_count;
	unsigned int		err_polls;	/* consecutive polls with an error */
	unsigned int		error_events;	/* polls that saw any error */
	unsigned int		soft_recoveries;
	unsigned int		full_recoveries;
	unsigned int		failed_recoveries;
	u8			last_status;	/* last non-zero 0xE5 */
};

static int d2l_write(struct i2c_client *i2c, u8 addr, u8 val);

/* Stop the monitor and wait until a running check has finished. */
static void ti_monitor_stop(struct ti_data *ti)
{
	mutex_lock(&ti->lock);
	ti->monitoring = false;
	mutex_unlock(&ti->lock);
	cancel_delayed_work_sync(&ti->monitor);
}

static inline struct ti_data *bridge_to_ti(struct drm_bridge *b)
{
	return container_of(b, struct ti_data, bridge);
}

static void ti_bridge_pre_enable(struct drm_bridge *bridge)
{
	struct ti_data *ti = bridge_to_ti(bridge);
	struct device *dev = &ti->dsi->dev;
	int ret;

	if (!ti->supplies_on) {
		ret = regulator_enable(ti->vcc);
		if (ret < 0) {
			dev_err(dev, "regulator vcc enable failed, %d\n", ret);
		} else {
			ret = regulator_enable(ti->vdd);
			if (ret < 0) {
				dev_err(dev, "regulator vdd enable failed, %d\n", ret);
				regulator_disable(ti->vcc);
			} else {
				ti->supplies_on = true;
			}
		}
	}

	/*
	 * Reset the chip: EN low >= 10 ms, then high and wait >= 10 ms
	 * (TI init sequence steps 3/4). The DSI clock lane is already in HS
	 * here (dw-mipi-dsi powers the D-PHY in mode_set), as TI requires.
	 * Noccarc: EN low time was 1 ms; TI asks for 10 ms.
	 */
	gpiod_set_value(ti->enable_gpio, 0);
	usleep_range(10000, 11000);
	gpiod_set_value(ti->enable_gpio, 1);
	usleep_range(10000, 11000);

}

/*
 * Noccarc: runs after the panel's .disable (backlight off + T4 delay) and
 * before the DSI host stops its HS clock in post_disable. Stop the
 * monitor first so it cannot re-init the bridge behind our back, then
 * stop LVDS while it still has a valid PLL reference.
 */
static void ti_bridge_disable(struct drm_bridge *bridge)
{
	struct ti_data *ti = bridge_to_ti(bridge);

	ti_monitor_stop(ti);

	mutex_lock(&ti->lock);
	d2l_write(ti->i2c, REG_RC_PLL_EN, 0x00);
	gpiod_set_value_cansleep(ti->enable_gpio, 0);
	mutex_unlock(&ti->lock);
}

static void ti_bridge_post_disable(struct drm_bridge *bridge)
{
	struct ti_data *ti = bridge_to_ti(bridge);
	struct device *dev = &ti->dsi->dev;
	int ret;

	gpiod_set_value(ti->enable_gpio, 0);
	usleep_range(10, 20);

	/*
	 * Noccarc: dw-mipi-dsi calls this directly from its own post_disable
	 * and the DRM core calls it again. Disable the supplies only once so
	 * the regulator enable count stays balanced.
	 */
	if (!ti->supplies_on)
		return;
	ti->supplies_on = false;

	ret = regulator_disable(ti->vdd);
	if (ret < 0)
		dev_err(dev, "regulator vdd disable failed, %d\n", ret);
	usleep_range(10000, 11000);

	ret = regulator_disable(ti->vcc);
	if (ret < 0)
		dev_err(dev, "regulator vcc disable failed, %d\n", ret);
	usleep_range(10000, 11000);
}

static u8 sn65dsi83_get_lvds_pll(const struct drm_display_mode *mode)
{
	/*
	 * The encoding of the LVDS_CLK_RANGE is as follows:
	 * 000 - 25 MHz <= LVDS_CLK < 37.5 MHz
	 * 001 - 37.5 MHz <= LVDS_CLK < 62.5 MHz
	 * 010 - 62.5 MHz <= LVDS_CLK < 87.5 MHz
	 * 011 - 87.5 MHz <= LVDS_CLK < 112.5 MHz
	 * 100 - 112.5 MHz <= LVDS_CLK < 137.5 MHz
	 * 101 - 137.5 MHz <= LVDS_CLK <= 154 MHz
	 * which is a range of 12.5MHz..162.5MHz in 50MHz steps, except that
	 * the ends of the ranges are clamped to the supported range. Since
	 * sn65dsi83_mode_valid() already filters the valid modes and limits
	 * the clock to 25..154 MHz, the range calculation can be simplified
	 * as follows:
	 */
	int mode_clock = mode->clock;

	return (mode_clock - 12500) / 25000;
}
static u8 sn65dsi83_get_dsi_clk(struct ti_data *ti,
				  const struct drm_display_mode *mode)
{
	/*
	 * The encoding of the CHA_DSI_CLK_RANGE is as follows:
	 * 0x00 through 0x07 - Reserved
	 * 0x08 - 40 <= DSI_CLK < 45 MHz
	 * 0x09 - 45 <= DSI_CLK < 50 MHz
	 * ...
	 * 0x63 - 495 <= DSI_CLK < 500 MHz
	 * 0x64 - 500 MHz
	 * 0x65 through 0xFF - Reserved
	 * which is DSI clock in 5 MHz steps, clamped to 40..500 MHz.
	 * The DSI clock are calculated as:
	 *  DSI_CLK = mode clock * bpp / dsi_data_lanes / 2
	 *  DSI_CLK = mode clock * bpp / dsi_data_lanes / 2
	 * the 2 is there because the bus is DDR.
	 */
	
	/*
	 * Noccarc: TI table is floor(DSI_CLK / 5 MHz) (0x08 = 40..45 MHz).
	 * DIV_ROUND_UP selected the next band up for exact multiples
	 * (396 MHz -> 0x50 = 400..405 MHz instead of 0x4F = 395..400 MHz).
	 * Valid in non-burst mode, where DSI_CLK is exactly
	 * pixel clock * bpp / lanes / 2 (see dw_mipi_dsi-stm.c).
	 */
	return clamp((unsigned int)mode->clock *
		     mipi_dsi_pixel_format_to_bpp(ti->dsi->format) /
		     ti->num_dsi_lanes / 2, 40000U, 500000U) / 5000U;
}

static u8 sn65dsi83_get_dsi_div(struct ti_data *ti)
{
	/* The divider is (DSI_CLK / LVDS_CLK) - 1, which really is: */
	unsigned int dsi_div = mipi_dsi_pixel_format_to_bpp(ti->dsi->format);

	dsi_div /= ti->num_dsi_lanes;

	if (ti->lvds_link == SINGLE_LINK)
		dsi_div /= 2;

	return dsi_div - 1;
}

/*
 * Noccarc: return the I2C error so the monitor can count it, and rate-limit
 * the message so an EFT burst does not flood the kernel log.
 */
static int d2l_read(struct i2c_client *i2c, u8 addr, u8 *val)
{
	int ret;

	ret = i2c_master_send(i2c, &addr, 1);
	if (ret >= 0)
		ret = i2c_master_recv(i2c, val, 1);
	if (ret < 0) {
		dev_err_ratelimited(&i2c->dev,
				    "Error %d reading from subaddress 0x%x\n",
				    ret, addr);
		return ret;
	}

	pr_debug("d2l: I2C : addr:%02x value:%02x\n", addr, *val);
	return 0;
}

static int d2l_write(struct i2c_client *i2c, u8 addr, u8 val)
{
	u8 data[2] = { addr, val };
	int ret;

	ret = i2c_master_send(i2c, data, ARRAY_SIZE(data));
	if (ret < 0) {
		dev_err_ratelimited(&i2c->dev,
				    "Error %d writing to subaddress 0x%x\n",
				    ret, addr);
		return ret;
	}
	return 0;
}

/* helper function to access bus_formats */
static struct drm_connector *get_connector(struct drm_encoder *encoder)
{
	struct drm_device *dev = encoder->dev;
	struct drm_connector *connector;

	list_for_each_entry(connector, &dev->mode_config.connector_list, head)
		if (connector->encoder == encoder)
			return connector;

	return NULL;
}

/*
 * Noccarc: program the bridge and start LVDS (TI init sequence, steps 3-11).
 * Used by .enable and by the monitor's full re-init, so it returns an error
 * instead of giving up silently.
 *
 * On the first pass from .enable, pre_enable has just reset the chip
 * (EN low 10 ms, EN high 10 ms), so @retry is false and EN is left alone.
 * On a retry or a monitor re-init, EN is toggled here.
 *
 * Register values are the same as the previous ti_bridge_enable().
 * Called with ti->lock held.
 */
static int ti_bridge_hw_init(struct ti_data *ti,
			     const struct drm_display_mode *mode,
			     bool lvds_format_24bpp, bool lvds_format_jeida,
			     bool retry)
{
	struct i2c_client *c = ti->i2c;
	u32 hback_porch, hsync_len, hfront_porch, hactive;
	u32 vback_porch, vsync_len, vfront_porch, vactive;
	u8 val = 0, lvds_pll, dsi_clk, lvds_fmt;
	int i, ret = 0;

/* Stop at the first I2C error: the chip is not answering. */
#define TI_WR(reg, v)					\
	do {						\
		ret = d2l_write(c, (reg), (v));		\
		if (ret)				\
			return ret;			\
	} while (0)

	if (retry) {
		gpiod_set_value_cansleep(ti->enable_gpio, 0);
		usleep_range(10000, 11000);
		gpiod_set_value_cansleep(ti->enable_gpio, 1);
		usleep_range(10000, 11000);
	}

	lvds_pll = (sn65dsi83_get_lvds_pll(mode) << 1) |
		   REG_RC_LVDS_PLL_HS_CLK_SRC_DPHY;
	dsi_clk = sn65dsi83_get_dsi_clk(ti, mode);

	/* Set up sync signal polarity. Default value 0x10 (A only) per datasheet. */
	lvds_fmt = 0x10 |
		   (mode->flags & DRM_MODE_FLAG_NHSYNC ?
		    REG_LVDS_FMT_HS_NEG_POLARITY : 0) |
		   (mode->flags & DRM_MODE_FLAG_NVSYNC ?
		    REG_LVDS_FMT_VS_NEG_POLARITY : 0);
	/* Set up bits-per-pixel, 18bpp or 24bpp. */
	if (lvds_format_24bpp)
		lvds_fmt |= REG_LVDS_FMT_CHA_24BPP_MODE;
	/* Set up LVDS format, JEIDA/Format 1 or SPWG/Format 2 */
	if (lvds_format_jeida)
		lvds_fmt |= REG_LVDS_FMT_CHA_24BPP_FORMAT1;

	/* What the monitor reads back to detect a reset or upset chip. */
	ti->exp_lvds_pll = lvds_pll & REG_RC_LVDS_PLL_CFG_MASK;
	ti->exp_dsi_lane = 0x30;
	ti->exp_lvds_fmt = lvds_fmt;

	/* Disable PLL */
	TI_WR(REG_RC_PLL_EN, 0x00);			//0d
	usleep_range(1000, 1100);

	/* Reference clock derived from DSI link clock. */
	TI_WR(REG_RC_LVDS_PLL, lvds_pll);		//0a
	TI_WR(REG_DSI_CLK, dsi_clk);			//12
	TI_WR(REG_RC_DSI_CLK,
	      REG_RC_DSI_CLK_DSI_CLK_DIVIDER(sn65dsi83_get_dsi_div(ti)));	//0b
	TI_WR(REG_RC_PLL_EN, 0x00);			//0d

	/* Set number of DSI lanes and LVDS link config. */
	TI_WR(REG_DSI_LANE, ti->exp_dsi_lane);		//10

	/* No equalization. */
	TI_WR(REG_DSI_EQ, 0x00);			//11

	TI_WR(REG_LVDS_FMT, lvds_fmt);			//18
	TI_WR(REG_LVDS_VCOM, REG_LVDS_VCOM_CHA_LVDS_VOD_SWING(2));	//19: VOD swing 10b (was 00b = lowest)
	TI_WR(REG_LVDS_LANE, 0x00);			//1a
	TI_WR(REG_LVDS_CM, 0x00);			//1b

	hback_porch = mode->htotal - mode->hsync_end;
	hsync_len  = mode->hsync_end - mode->hsync_start;
	vback_porch = mode->vtotal - mode->vsync_end;
	vsync_len  = mode->vsync_end - mode->vsync_start;
	hfront_porch = mode->hsync_start - mode->hdisplay;
	hactive = mode->hdisplay;
	vfront_porch = mode->vsync_start - mode->vdisplay;
	vactive = mode->vdisplay;

	TI_WR(REG_VID_CHA_ACTIVE_LINE_LENGTH_LOW, (u8)(hactive & 0xff));		//20
	TI_WR(REG_VID_CHA_ACTIVE_LINE_LENGTH_HIGH, (u8)((hactive >> 8) & 0xff));	//21
	TI_WR(REG_VID_CHA_VERTICAL_DISPLAY_SIZE_LOW, (u8)(vactive & 0xff));		//24
	TI_WR(REG_VID_CHA_VERTICAL_DISPLAY_SIZE_HIGH, (u8)((vactive >> 8) & 0xff));	//25

	/* 32 + 1 pixel clock to ensure proper operation */
	TI_WR(REG_VID_CHA_SYNC_DELAY_LOW, 32 + 1);					//28
	TI_WR(REG_VID_CHA_SYNC_DELAY_HIGH, 0x00);					//29
	TI_WR(REG_VID_CHA_HSYNC_PULSE_WIDTH_LOW, (u8)(hsync_len & 0xff));		//2c
	TI_WR(REG_VID_CHA_HSYNC_PULSE_WIDTH_HIGH, (u8)((hsync_len >> 8) & 0xff));	//2d
	TI_WR(REG_VID_CHA_VSYNC_PULSE_WIDTH_LOW, (u8)(vsync_len & 0xff));		//30
	TI_WR(REG_VID_CHA_VSYNC_PULSE_WIDTH_HIGH, (u8)((vsync_len >> 8) & 0xff));	//31
	TI_WR(REG_VID_CHA_HORIZONTAL_BACK_PORCH, (u8)(hback_porch & 0xff));		//34
	TI_WR(REG_VID_CHA_VERTICAL_BACK_PORCH, (u8)(vback_porch & 0xff));		//36
	TI_WR(REG_VID_CHA_HORIZONTAL_FRONT_PORCH, (u8)(hfront_porch & 0xff));		//38
	TI_WR(REG_VID_CHA_VERTICAL_FRONT_PORCH, (u8)(vfront_porch & 0xff));		//3a
	TI_WR(REG_VID_CHA_TEST_PATTERN, 0x00);						//3c

	/* Enable PLL, then wait 10 ms (TI init sequence step 6) */
	TI_WR(REG_RC_PLL_EN, REG_RC_PLL_EN_PLL_EN);
	usleep_range(10000, 11000);

	/*
	 * Noccarc: old check was "val & 0x80 == 0x80", which C evaluates as
	 * "val & 1" (HS_CLK_SRC bit, always set by us), so it always passed.
	 */
	for (i = 0; i < 10; i++) {
		val = 0;
		ret = d2l_read(c, REG_RC_LVDS_PLL, &val);
		if (!ret && (val & REG_RC_LVDS_PLL_PLL_EN_STAT))
			break;
		usleep_range(1000, 1100);
	}
	if (i == 10) {
		dev_err_ratelimited(ti->dev,
				    "failed to lock PLL, reg 0x0a=0x%02x\n", val);
		/* On failure, disable PLL again. */
		d2l_write(c, REG_RC_PLL_EN, 0x00);
		return ret ? ret : -ETIMEDOUT;
	}

	/* Trigger reset after CSR register update. */
	TI_WR(REG_RC_RESET, REG_RC_RESET_SOFT_RESET);
	usleep_range(10000, 11000);

	/*
	 * Steps 10/11: log errors asserted during initialization, clear them,
	 * then check again after one frame. If they come back, the caller
	 * re-inits.
	 */
	val = 0;
	ret = d2l_read(c, REG_IRQ_STAT, &val);
	if (ret)
		return ret;
	if (val)
		dev_dbg(ti->dev, "CSR 0xE5 after init: 0x%02x (clearing)\n", val);
	TI_WR(REG_IRQ_STAT, 0xff);

	msleep(20);	/* > one frame (16.4 ms at 66 MHz, 1344 x 806) */
	val = 0;
	ret = d2l_read(c, REG_IRQ_STAT, &val);
	if (ret)
		return ret;
	val &= ~REG_IRQ_STAT_IGNORE;
	if (val) {
		dev_warn_ratelimited(ti->dev,
				     "CSR 0xE5 errors while streaming: 0x%02x\n",
				     val);
		return -EAGAIN;
	}

	/* EN low cleared 0xE0/0xE1, so set them on every init. */
	if (ti->irq) {
		TI_WR(REG_IRQ_EN, REG_IRQ_EN_MASK);
		TI_WR(REG_IRQ_GLOBAL, REG_IRQ_GLOBAL_IRQ_EN);
	}

#undef TI_WR
	return 0;
}

static void ti_bridge_enable(struct drm_bridge *bridge)
{
	struct ti_data *ti = bridge_to_ti(bridge);
	struct drm_connector *connector = get_connector(bridge->encoder);
	struct drm_display_mode *mode;
	bool lvds_format_24bpp = true;
	bool lvds_format_jeida = false;
	u32 bus_format = 0;
	u8 val = 0;
	int tries, ret = -ENODEV;

	if (!d2l_read(ti->i2c, REG_ID(0), &val))
		dev_info(ti->dev, "DSI->LVDS V1 Chip ID %02d\n", val & 0xFF);

	if (connector && connector->display_info.num_bus_formats)
		bus_format = connector->display_info.bus_formats[0];

	switch (bus_format) {
	case MEDIA_BUS_FMT_RGB666_1X7X3_SPWG:
		lvds_format_24bpp = false;
		lvds_format_jeida = true;
		break;
	case MEDIA_BUS_FMT_RGB888_1X7X4_JEIDA:
		lvds_format_jeida = true;
		break;
	case MEDIA_BUS_FMT_RGB888_1X7X4_SPWG:
		break;
	default:
		/*
		 * Some bridges still don't set the correct
		 * LVDS bus pixel format, use SPWG24 default
		 * format until those are fixed.
		 */
		dev_info(ti->dev,
			 "Unsupported LVDS bus format 0x%04x, please check output bridge driver. Falling back to SPWG24.\n",
			 bus_format);
		break;
	}

	mode = &bridge->encoder->crtc->state->adjusted_mode;

	mutex_lock(&ti->lock);
	/* The monitor re-inits from this copy; crtc->state can be swapped. */
	drm_mode_copy(&ti->mode, mode);
	ti->fmt_24bpp = lvds_format_24bpp;
	ti->fmt_jeida = lvds_format_jeida;

	/* Table 7-2 step 11: if errors are flagged, go back and re-init. */
	for (tries = 0; tries < MON_INIT_TRIES; tries++) {
		ret = ti_bridge_hw_init(ti, &ti->mode, lvds_format_24bpp,
					lvds_format_jeida, tries > 0);
		if (!ret)
			break;
	}
	if (ret)
		dev_err(ti->dev, "bridge init failed after %d tries, %d\n",
			tries, ret);
	else
		dev_info(ti->dev, "SN65DSI83 locked, CSR 0xE5 clean\n");

	/* Monitor also runs after a failed init, to keep retrying. */
	ti->need_full = ret != 0;
	ti->err_polls = 0;
	ti->monitoring = true;
	schedule_delayed_work(&ti->monitor,
			      msecs_to_jiffies(ret ? MON_SLOW_MS : MON_POLL_MS));
	mutex_unlock(&ti->lock);
}

/*
 * Read back the CSRs that decide whether LVDS runs at all. A mismatch
 * means the chip was reset or upset (ESD) and only a full init helps.
 * Returns 0 if intact, 1 if lost, <0 on I2C error.
 */
static int ti_csr_check(struct ti_data *ti)
{
	struct i2c_client *c = ti->i2c;
	u8 pll, pll_en, lane, fmt;
	int ret;

	ret = d2l_read(c, REG_RC_LVDS_PLL, &pll);
	if (!ret)
		ret = d2l_read(c, REG_RC_PLL_EN, &pll_en);
	if (!ret)
		ret = d2l_read(c, REG_DSI_LANE, &lane);
	if (!ret)
		ret = d2l_read(c, REG_LVDS_FMT, &fmt);
	if (ret)
		return ret;

	if ((pll & REG_RC_LVDS_PLL_CFG_MASK) != ti->exp_lvds_pll ||
	    !(pll & REG_RC_LVDS_PLL_PLL_EN_STAT) ||
	    !(pll_en & REG_RC_PLL_EN_PLL_EN) ||
	    lane != ti->exp_dsi_lane || fmt != ti->exp_lvds_fmt) {
		dev_warn_ratelimited(ti->dev,
			"CSR lost: 0x0A=%02x(%02x) 0x0D=%02x 0x10=%02x(%02x) 0x18=%02x(%02x)\n",
			pll, (u8)(ti->exp_lvds_pll | REG_RC_LVDS_PLL_PLL_EN_STAT),
			pll_en, lane, ti->exp_dsi_lane, fmt, ti->exp_lvds_fmt);
		return 1;
	}
	return 0;
}

/* Clear 0xE5, wait, read it again. Returns the error bits that came back. */
static int ti_clear_and_check(struct ti_data *ti, u8 *stat)
{
	int ret;

	ret = d2l_write(ti->i2c, REG_IRQ_STAT, 0xff);
	if (ret)
		return ret;
	usleep_range(2000, 2500);
	ret = d2l_read(ti->i2c, REG_IRQ_STAT, stat);
	if (ret)
		return ret;
	*stat &= ~REG_IRQ_STAT_IGNORE;
	return 0;
}

/* Soft reset: resets the DSI/LVDS logic, keeps the CSRs, no EN toggle. */
static int ti_soft_recover(struct ti_data *ti)
{
	u8 stat;
	int ret;

	ret = d2l_write(ti->i2c, REG_RC_RESET, REG_RC_RESET_SOFT_RESET);
	if (ret)
		return ret;
	usleep_range(10000, 11000);
	ret = ti_clear_and_check(ti, &stat);
	if (ret)
		return ret;
	if (stat || ti_csr_check(ti))
		return -EAGAIN;
	return 0;
}

static int ti_full_recover(struct ti_data *ti)
{
	int i, ret = -EIO;

	for (i = 0; i < MON_FULL_TRIES; i++) {
		ret = ti_bridge_hw_init(ti, &ti->mode, ti->fmt_24bpp,
					ti->fmt_jeida, true);
		if (!ret)
			break;
	}
	return ret;
}

static void ti_monitor_work(struct work_struct *work)
{
	struct ti_data *ti = container_of(to_delayed_work(work),
					  struct ti_data, monitor);
	unsigned int next = MON_POLL_MS;
	bool recover = false, full = false;
	u8 stat = 0;
	int ret;

	mutex_lock(&ti->lock);
	if (!ti->monitoring)
		goto out_unlock;

	if (ti->need_full) {
		full = true;
		goto do_recover;
	}

	ret = d2l_read(ti->i2c, REG_IRQ_STAT, &stat);
	if (!ret) {
		if (stat)
			d2l_write(ti->i2c, REG_IRQ_STAT, stat);	/* W1C */
		stat &= ~REG_IRQ_STAT_IGNORE;
		ret = ti_csr_check(ti);
	}

	if (ret > 0) {
		/* registers lost: soft reset cannot help */
		recover = full = true;
	} else if (stat & REG_IRQ_STAT_CHA_PLL_UNLOCK) {
		recover = true;
	} else if (ret < 0 || stat) {
		if (++ti->err_polls >= MON_ERR_POLLS)
			recover = true;
	} else {
		ti->err_polls = 0;
	}

	if (ret || stat) {
		ti->error_events++;
		if (stat)
			ti->last_status = stat;
	}

	if (!recover)
		goto out_resched;

	dev_warn_ratelimited(ti->dev,
		"bridge fault (0xE5=0x%02x, i2c %d, csr %s), recovering\n",
		stat, ret < 0 ? ret : 0, ret > 0 ? "lost" : "ok");

	if (!full) {
		if (!ti_soft_recover(ti)) {
			ti->soft_recoveries++;
			ti->err_polls = 0;
			dev_info_ratelimited(ti->dev, "recovered by soft reset\n");
			goto out_resched;
		}
		full = true;
	}

do_recover:
	ret = ti_full_recover(ti);
	if (!ret) {
		ti->full_recoveries++;
		ti->need_full = false;
		ti->err_polls = 0;
		dev_info_ratelimited(ti->dev, "recovered by full re-init\n");
	} else {
		ti->failed_recoveries++;
		ti->need_full = true;
		next = MON_SLOW_MS;
		dev_err_ratelimited(ti->dev, "re-init failed %d, retry in %d ms\n",
				    ret, MON_SLOW_MS);
	}

out_resched:
	if (ti->monitoring)
		schedule_delayed_work(&ti->monitor, msecs_to_jiffies(next));
out_unlock:
	mutex_unlock(&ti->lock);
}

/* Hard IRQ: no I2C here, just run the monitor check now. */
static irqreturn_t ti_irq_handler(int irq, void *data)
{
	struct ti_data *ti = data;

	ti->irq_count++;
	if (READ_ONCE(ti->monitoring))
		mod_delayed_work(system_wq, &ti->monitor, 0);
	return IRQ_HANDLED;
}

/* Diagnostics: /sys/bus/i2c/devices/<bus>-002c/ */
#define TI_ATTR_RO(_name)						\
static ssize_t _name##_show(struct device *dev,				\
			    struct device_attribute *attr, char *buf)	\
{									\
	struct ti_data *ti = dev_get_drvdata(dev);			\
									\
	return sprintf(buf, "%u\n", ti->_name);				\
}									\
static DEVICE_ATTR_RO(_name)

TI_ATTR_RO(error_events);
TI_ATTR_RO(soft_recoveries);
TI_ATTR_RO(full_recoveries);
TI_ATTR_RO(failed_recoveries);
TI_ATTR_RO(irq_count);

static ssize_t last_status_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct ti_data *ti = dev_get_drvdata(dev);

	return sprintf(buf, "0x%02x\n", ti->last_status);
}
static DEVICE_ATTR_RO(last_status);

static struct attribute *ti_attrs[] = {
	&dev_attr_error_events.attr,
	&dev_attr_soft_recoveries.attr,
	&dev_attr_full_recoveries.attr,
	&dev_attr_failed_recoveries.attr,
	&dev_attr_irq_count.attr,
	&dev_attr_last_status.attr,
	NULL
};

static const struct attribute_group ti_attr_group = {
	.attrs = ti_attrs,
};

static enum drm_mode_status
ti_mode_valid(struct drm_bridge *bridge,
	      const struct drm_display_info *info,
	      const struct drm_display_mode *mode)
{
	struct ti_data *ti = bridge_to_ti(bridge);

	/*
	 * Maximum pixel clock speed 135MHz for single-link
	 * 270MHz for dual-link
	 */
	if ((mode->clock > 154000 && ti->lvds_link == SINGLE_LINK) ||
	    (mode->clock > 308000 && ti->lvds_link == DUAL_LINK))
		return MODE_CLOCK_HIGH;

	switch (info->bus_formats[0]) {
	case MEDIA_BUS_FMT_RGB888_1X7X4_SPWG:
	case MEDIA_BUS_FMT_RGB888_1X7X4_JEIDA:
		/* RGB888 */
		ti->bpc = 8;
		break;
	case MEDIA_BUS_FMT_RGB666_1X7X3_SPWG:
		/* RGB666 */
		ti->bpc = 6;
		break;
	default:
		dev_warn(ti->dev,
			 "unsupported LVDS bus format 0x%04x\n",
			 info->bus_formats[0]);
		return MODE_NOMODE;
	}

	return MODE_OK;
}

static int sn65dsi83_parse_dt(struct device_node *np, struct ti_data *ti)
{
	struct device_node *endpoint;
	struct device_node *parent;
	struct device_node *remote;
	struct property *prop;
	int len = 0;

	/*
	 * To get the data-lanes of dsi, we need to access the dsi0_out of port1
	 *  of dsi0 endpoint from bridge port0 of d2l_in
	 */
	endpoint = of_graph_get_endpoint_by_regs(ti->dev->of_node,
						 SN65DSI83_DSI_IN, -1);
	if (endpoint) {
		/* dsi0_out node */
		parent = of_graph_get_remote_port_parent(endpoint);
		of_node_put(endpoint);
		if (parent) {
			/* dsi0 port 1 */
			endpoint = of_graph_get_endpoint_by_regs(parent, 1, -1);
			of_node_put(parent);
			if (endpoint) {
				prop = of_find_property(endpoint, "data-lanes",
							&len);
				of_node_put(endpoint);
				if (!prop) {
					dev_err(ti->dev,
						"failed to find data lane\n");
					return -EPROBE_DEFER;
				}
			}
		}
	}	
	


	ti->num_dsi_lanes = len / sizeof(u32);

	if (ti->num_dsi_lanes < 1 || ti->num_dsi_lanes > 2)
		return -EINVAL;

	ti->host_node = of_graph_get_remote_node(np, 0, 0);
	if (!ti->host_node)
		return -ENODEV;

		(ti->host_node);

	ti->lvds_link = SINGLE_LINK;
	endpoint = of_graph_get_endpoint_by_regs(ti->dev->of_node,
						 SN65DSI83_LVDS_OUT1, -1);
	if (endpoint) {
		remote = of_graph_get_remote_port_parent(endpoint);
		of_node_put(endpoint);

		if (remote) {
			if (of_device_is_available(remote))
				ti->lvds_link = DUAL_LINK;
			of_node_put(remote);
		}
	}

	dev_dbg(ti->dev, "no.of dsi lanes: %d\n", ti->num_dsi_lanes);
	dev_dbg(ti->dev, "operating in %d-link mode\n",	ti->lvds_link);

	return 0;
}

static int ti_bridge_attach(struct drm_bridge *bridge,
			    enum drm_bridge_attach_flags flags)
{
	struct ti_data *ti = bridge_to_ti(bridge);
	struct device *dev = &ti->i2c->dev;
	struct mipi_dsi_host *host;
	struct mipi_dsi_device *dsi;
	int ret;

	const struct mipi_dsi_device_info info = { .type = "sn65dsi83",
							.channel = 0,
							.node = NULL,
						};

	host = of_find_mipi_dsi_host_by_node(ti->host_node);
	if (!host) {
		dev_err(dev, "failed to find dsi host\n");
		return -EPROBE_DEFER;
	}

	dsi = mipi_dsi_device_register_full(host, &info);
	if (IS_ERR(dsi)) {
		dev_err(dev, "failed to create dsi device\n");
		ret = PTR_ERR(dsi);
		goto err_dsi_device;
	}

	ti->dsi = dsi;
	dsi->lanes = ti->num_dsi_lanes;
	dsi->format = MIPI_DSI_FMT_RGB888;
	/*
	 * Non-burst with sync pulses: the DSI link runs at exactly
	 * pixel_clock * 24 / lanes, so DSI_CLK / (dsi_div + 1) gives the
	 * exact LVDS pixel clock (65 MHz instead of ~78 MHz in burst mode).
	 */
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_SYNC_PULSE;
	ret = mipi_dsi_attach(dsi);

	if (ret < 0) {
		dev_err(dev, "failed to attach dsi to host\n");
		goto err_dsi_attach;
	}

	/* Attach the panel-bridge to the dsi bridge */
	
	return drm_bridge_attach(bridge->encoder, ti->panel_bridge,
				 &ti->bridge, flags);
err_dsi_attach:
	mipi_dsi_device_unregister(dsi);
err_dsi_device:
	return ret;
}

static const struct drm_bridge_funcs ti_bridge_funcs = {
	.attach = ti_bridge_attach,
	.pre_enable = ti_bridge_pre_enable,
	.enable = ti_bridge_enable,
	.disable = ti_bridge_disable,
	.mode_valid = ti_mode_valid,
	.post_disable = ti_bridge_post_disable,
};

static int ti_probe(struct i2c_client *client, const struct i2c_device_id *id)
{
	struct device *dev = &client->dev;
	struct drm_panel *panel;
	struct ti_data *ti;
	int ret;

	ti = devm_kzalloc(dev, sizeof(*ti), GFP_KERNEL);

	if (!ti)
	{
		return -ENOMEM;
	}

	ti->dev = dev;
	ti->i2c = client;

	ret = drm_of_find_panel_or_bridge(dev->of_node, SN65DSI83_LVDS_OUT0,
					   0, &panel, NULL);
	 if (ret < 0)
		 return ret;
	 if (!panel)
		return -ENODEV;

	ti->panel = panel;
	/*
	 * Noccarc: make the bridge a consumer of the panel device so that on
	 * reboot/poweroff the bridge's .shutdown runs before panel-simple's.
	 */
	if (panel->dev && !device_link_add(dev, panel->dev, DL_FLAG_STATELESS))
		dev_warn(dev, "failed to link panel for shutdown ordering\n");

	ti->panel_bridge = devm_drm_panel_bridge_add(dev, panel);
	if (IS_ERR(ti->panel_bridge))
		return PTR_ERR(ti->panel_bridge);

	ret = sn65dsi83_parse_dt(dev->of_node, ti);
	if (ret)
		return ret;

	ti->vcc = devm_regulator_get(dev, "vcc");
	if (IS_ERR(ti->vcc)) {
		ret = PTR_ERR(ti->vcc);
		dev_err(dev, "vcc-supply not found\n");
		return ret;
	}

	ti->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(ti->vdd)) {
		ret = PTR_ERR(ti->vdd);
		dev_err(dev, "vdd-supply not found\n");
		return ret;
	}

	ti->enable_gpio = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(ti->enable_gpio)) {
		ret = PTR_ERR(ti->enable_gpio);
		dev_err(dev, "cannot get enable-gpios %d\n", ret);
		return ret;
	}

	mutex_init(&ti->lock);
	INIT_DELAYED_WORK(&ti->monitor, ti_monitor_work);
	i2c_set_clientdata(client, ti);

	/*
	 * DSI_IRQN (optional). The bridge drives it only after init enables
	 * 0xE0/0xE1; with EN low the IRQs are off. Without it, polling still
	 * catches every fault, up to MON_POLL_MS later.
	 */
	if (client->irq > 0) {
		ret = devm_request_irq(dev, client->irq, ti_irq_handler, 0,
				       "sn65dsi83", ti);
		if (ret) {
			dev_warn(dev, "IRQ %d request failed %d, polling only\n",
				 client->irq, ret);
		} else {
			ti->irq = client->irq;
			dev_info(dev, "error IRQ %d + %d ms polling\n",
				 ti->irq, MON_POLL_MS);
		}
	} else {
		dev_info(dev, "no interrupt in DT, %d ms polling only\n",
			 MON_POLL_MS);
	}

	ret = devm_device_add_group(dev, &ti_attr_group);
	if (ret)
		dev_warn(dev, "sysfs group failed, %d\n", ret);

	ti->bridge.funcs = &ti_bridge_funcs;
	ti->bridge.of_node = dev->of_node;
	drm_bridge_add(&ti->bridge);

	return 0;
}

static int ti_remove(struct i2c_client *client)
{
	struct ti_data *ti = i2c_get_clientdata(client);

	if (ti->irq)
		disable_irq(ti->irq);
	ti_monitor_stop(ti);
	drm_bridge_remove(&ti->bridge);

	return 0;
}

/*
 * Noccarc: LTDC has no .shutdown, so on reboot the DRM pipeline is not torn
 * down and LVDS kept running while panel/backlight shutdown removed panel
 * VDD. Run the datasheet order here instead:
 * backlight off -> T4 delay (panel .disable) -> LVDS off -> panel VDD off.
 */
static void ti_shutdown(struct i2c_client *client)
{
	struct ti_data *ti = i2c_get_clientdata(client);

	if (!ti)
		return;

	/* Noccarc: the monitor must not re-init LVDS after this point. */
	if (ti->irq)
		disable_irq(ti->irq);
	ti_monitor_stop(ti);

	if (ti->panel)
		drm_panel_disable(ti->panel);	/* backlight off + .disable delay */

	d2l_write(ti->i2c, REG_RC_PLL_EN, 0x00);
	gpiod_set_value_cansleep(ti->enable_gpio, 0);	/* LVDS outputs off */
	usleep_range(1000, 1100);

	if (ti->panel)
		drm_panel_unprepare(ti->panel);	/* panel VDD off */

	/*
	 * DV150X0M: VDD must stay off >= 1 s before it is applied again. On
	 * reboot the SoC resets right after this and U-Boot re-powered the
	 * panel ~0.65 s later (measured), so hold here.
	 */
	msleep(1000);
}

static const struct i2c_device_id sn65dsi83_i2c_ids[] = {
	{ "sn65dsi83", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sn65dsi83_i2c_ids);

static const struct of_device_id sn65dsi83_of_ids[] = {
	{ .compatible = "ti,sn65dsi83", },
	{ }
};
MODULE_DEVICE_TABLE(of, sn65dsi83_of_ids);

static struct i2c_driver sn65dsi83_driver = {
	.driver = {
		.name = "sn65dsi83",
		.of_match_table = sn65dsi83_of_ids,
	},
	.id_table = sn65dsi83_i2c_ids,
	.probe = ti_probe,
	.remove	= ti_remove,
	.shutdown = ti_shutdown,
};
module_i2c_driver(sn65dsi83_driver);

MODULE_AUTHOR("Deepak Kapure");
MODULE_DESCRIPTION("SN65DSI83 DSI/LVDS bridge driver");
MODULE_LICENSE("GPL v2");
