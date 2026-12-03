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
 *  - the DSI host / D-PHY / panel are never touched;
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
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/gpio/consumer.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/regmap.h>
#include <video/mipi_display.h>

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
#include <drm/drm_modeset_helper.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_of.h>
#include <drm/drm_plane.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>

static bool panel_sleep = true;
module_param(panel_sleep, bool, 0644);
MODULE_PARM_DESC(panel_sleep, "Send MIPI-DSI 0x28/0x10 sleep-in during system suspend (default: true)");

static bool full_poweroff = true;
module_param(full_poweroff, bool, 0644);
MODULE_PARM_DESC(full_poweroff, "Power off DPU, DSI, D-PHY, clocks, and panel during system suspend (default: true)");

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

#define REG_WB_CTRL		0x1b4
#define REG_WB_CFG		0x1b8

#define REG_DPU_INT_EN		0x1e0
#define REG_DPU_INT_CLR		0x1e4
#define REG_DPU_INT_STS		0x1e8
#define REG_DPU_INT_RAW		0x1ec
#define REG_DPI_CTRL		0x1f0
#define REG_DPI_H_TIMING	0x1f4
#define REG_DPI_V_TIMING	0x1f8
#define REG_DPU_ENHANCE_CFG	0x200

#define DPU_CTRL_RUN		BIT(0)
#define DPU_CTRL_STOP		BIT(1)
#define DPU_CTRL_REG_UPDATE	BIT(2)
#define DPU_CFG0_IF_EDPI	BIT(0)
#define DPU_CFG1_QOS		((0xa << 12) | (0xa << 8) | (0xd << 4) | 0xc | \
				 BIT(18) | BIT(22))
#define DPU_CFG2_INIT		0x14002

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

#define NUM_PLANES		4

/* ---- Unisoc DSI r3p1 host registers ------------------------------------ */
#define DSI_REG_SOFT_RESET		0x04
#define DSI_REG_MASK_PROTOCOL_INT	0x0c
#define DSI_REG_MASK_INTERNAL_INT	0x14
#define DSI_REG_MODE_CFG		0x18
#define DSI_REG_VIRTUAL_CHANNEL_ID	0x1c
#define DSI_REG_DPI_VIDEO_FORMAT	0x20
#define DSI_REG_VIDEO_PKT_CFG		0x24
#define DSI_REG_VIDEO_LINE_HBLK		0x28
#define DSI_REG_VIDEO_LINE_TIME		0x2c
#define DSI_REG_VIDEO_VBLK_LINES	0x30
#define DSI_REG_VIDEO_VACTIVE_LINES	0x34
#define DSI_REG_VID_MODE_CFG		0x38
#define DSI_VID_LP_CMD_EN		BIT(15)
#define DSI_REG_TIMEOUT_CNT_CLK		0x40
#define DSI_REG_HTX_TO			0x44
#define DSI_REG_LRX_H_TO		0x48
#define DSI_REG_TX_ESC_CLK		0x5c
#define DSI_REG_CMD_MODE_CFG		0x68
#define DSI_REG_GEN_HDR			0x6c
#define DSI_REG_GEN_PLD_DATA		0x70
#define DSI_REG_PHY_CLK_LANE_LP_CTRL	0x74
#define DSI_PHY_CLKLANE_TX_REQ_HS	BIT(0)
#define DSI_REG_PHY_INTERFACE_CTRL	0x78
#define DSI_RF_PHY_SHUTDOWN		BIT(0)
#define DSI_RF_PHY_RESET_N		BIT(1)
#define DSI_RF_PHY_CLK_EN		BIT(2)
#define DSI_REG_CMD_MODE_STATUS		0x98
#define DSI_GEN_WDATA_FIFO_EMPTY	BIT(3)
#define DSI_GEN_CMD_FIFO_EMPTY		BIT(5)
#define DSI_REG_PHY_STATUS		0x9c
#define DSI_PHY_LOCK			BIT(1)
#define DSI_REG_PHY_MIN_STOP_TIME	0xa0
#define DSI_REG_PHY_LANE_NUM		0xa4
#define DSI_REG_PHY_CLKLANE_TIME	0xa8
#define DSI_REG_PHY_DATALANE_TIME	0xac
#define DSI_REG_MAX_READ_TIME		0xb0
#define DSI_REG_RX_PKT_CHECK		0xb4
#define DSI_REG_TA_EN			0xb8
#define DSI_REG_EOTP_EN			0xbc
#define DSI_REG_VIDEO_NULLPKT		0xc0
#define DSI_REG_VIDEO_SIG_DELAY		0xd0
#define DSI_REG_PHY_TST_CTRL0		0xf0
#define DSI_PHY_TESTCLR			BIT(0)
#define DSI_PHY_TESTCLK			BIT(1)
#define DSI_REG_PHY_TST_CTRL1		0xf4
#define DSI_PHY_TESTEN			BIT(16)

/* ---- SoC syscon registers for DPU/DSI/D-PHY power & reset -------------- */
#define AP_AHB_RST			0x04
#define AP_AHB_RST_DSI			BIT(0)
#define AP_AHB_RST_DPU			BIT(1)
#define AP_AHB_DPHY_EN			0x40
#define AP_AHB_DPHY_EN_MASK		GENMASK(1, 0)
#define AP_AHB_DPU_QOS			0xbc
#define AP_AHB_DPU_QOS_MASK		GENMASK(7, 0)

#define PMU_APB_DPHY_PWR		0x35c
#define PMU_APB_DPHY_PD_MASK		BIT(3)

#define ANLG_PHY_G1_DIV6_GATE		0x000
#define ANLG_PHY_G1_DIV6_GATE_BIT	BIT(0)
#define ANLG_PHY_G1_REG20		0x020
#define ANLG_PHY_G1_REG24		0x024
#define ANLG_PHY_G1_REG28		0x028

enum dpu_panel_type {
	DPU_PANEL_NT36523B = 0,
	DPU_PANEL_HX83102E,
	DPU_PANEL_FT8201AB,
};

struct dpu_dsi_cmd {
	u8 type;
	u8 len;
	u8 data[2];
	u16 delay_ms;
};

struct dpu_hw_snapshot {
	u32 cfg0, cfg1, cfg2;
	u32 panel_size, blend_size;
	u32 dpi_ctrl, dpi_h_timing, dpi_v_timing;
	u32 vau_cfg;

	u32 ahb_qos;
	u32 g1_reg0, g1_reg20, g1_reg24, g1_reg28;

	u32 virtual_channel_id;
	u32 dpi_video_format;
	u32 video_pkt_cfg;
	u32 video_line_hblk;
	u32 video_line_time;
	u32 video_vblk_lines;
	u32 video_vactive_lines;
	u32 vid_mode_cfg;
	u32 timeout_cnt_clk;
	u32 htx_to;
	u32 lrx_h_to;
	u32 tx_esc_clk;
	u32 cmd_mode_cfg;
	u32 phy_clk_lane_lp;
	u32 phy_min_stop_time;
	u32 phy_lane_num;
	u32 phy_clklane_time;
	u32 phy_datalane_time;
	u32 max_read_time;
	u32 rx_pkt_check;
	u32 ta_en;
	u32 eotp_en;
	u32 video_nullpkt;
	u32 video_sig_delay;

	u8 dphy_pll[9];
	u8 dphy_timing[60];
	bool dphy_snapshot_valid;
};

struct ums512_dpu {
	struct drm_device drm;
	void __iomem *base;
	void __iomem *mmu;
	void __iomem *dsi;
	int irq;

	struct clk_bulk_data *clks;
	int num_clks;
	bool clks_enabled;

	struct regmap *ap_ahb;
	struct regmap *pmu_apb;
	struct regmap *anlg_phy_g1;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *avdd_gpio;
	struct gpio_desc *avee_gpio;

	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_connector connector;
	struct drm_display_mode mode;
	u32 width_mm, height_mm;

	struct backlight_device *bl_dev;
	struct mutex dsi_lock;		/* serializes DSI TX & panel state */
	enum dpu_panel_type panel_type;
	bool crtc_enabled;
	bool dpu_running;
	bool panel_asleep;
	bool hw_powered_off;
	struct dpu_hw_snapshot saved;

	spinlock_t lock;		/* protects event, int_en */
	struct drm_pending_vblank_event *event;
	u32 int_en;
	unsigned long underflows;
};

#define to_dpu(dev) container_of(dev, struct ums512_dpu, drm)

/* ---- MIPI-DSI DCS panel & backlight control ---------------------------- */

static enum dpu_panel_type dpu_detect_panel_type(void)
{
	if (strstr(saved_command_line, "hx83102e"))
		return DPU_PANEL_HX83102E;
	if (strstr(saved_command_line, "ft8201ab"))
		return DPU_PANEL_FT8201AB;
	return DPU_PANEL_NT36523B;
}

static const char *dpu_panel_name(enum dpu_panel_type type)
{
	switch (type) {
	case DPU_PANEL_HX83102E:
		return "hx83102e";
	case DPU_PANEL_FT8201AB:
		return "ft8201ab";
	case DPU_PANEL_NT36523B:
	default:
		return "nt36523b";
	}
}

static int dpu_dsi_write_locked(struct ums512_dpu *dpu, u8 type,
				const u8 *buf, size_t len)
{
	u32 val, hdr;
	size_t i;
	int ret;

	if (!dpu->dsi || !dpu->clks_enabled)
		return -ENODEV;

	/*
	 * Ensure LP command transmission during video blanking without
	 * touching SOFT_RESET, DSI_MODE_CFG, or PHY_INTERFACE_CTRL when
	 * operating in video mode.
	 */
	if (!readl(dpu->dsi + DSI_REG_MODE_CFG)) {
		val = readl(dpu->dsi + DSI_REG_VID_MODE_CFG);
		if (!(val & DSI_VID_LP_CMD_EN))
			writel(val | DSI_VID_LP_CMD_EN,
			       dpu->dsi + DSI_REG_VID_MODE_CFG);
	}

	if (type == MIPI_DSI_DCS_LONG_WRITE ||
	    type == MIPI_DSI_GENERIC_LONG_WRITE) {
		ret = readl_poll_timeout(dpu->dsi + DSI_REG_CMD_MODE_STATUS,
					 val, val & DSI_GEN_WDATA_FIFO_EMPTY,
					 10, 50000);
		if (ret) {
			drm_err_ratelimited(&dpu->drm,
					    "DSI TX payload FIFO timeout\n");
			return ret;
		}

		for (i = 0; i < len; i += 4) {
			u32 payload = 0;
			size_t j;

			for (j = 0; j < 4 && (i + j) < len; j++)
				payload |= (u32)buf[i + j] << (j * 8);
			writel(payload, dpu->dsi + DSI_REG_GEN_PLD_DATA);
		}

		hdr = type | ((len & 0xff) << 8) | (((len >> 8) & 0xff) << 16);
	} else {
		u8 b0 = len > 0 ? buf[0] : 0;
		u8 b1 = len > 1 ? buf[1] : 0;

		hdr = type | ((u32)b0 << 8) | ((u32)b1 << 16);
	}

	ret = readl_poll_timeout(dpu->dsi + DSI_REG_CMD_MODE_STATUS, val,
				 val & DSI_GEN_CMD_FIFO_EMPTY, 10, 50000);
	if (ret) {
		drm_err_ratelimited(&dpu->drm, "DSI TX cmd FIFO timeout\n");
		return ret;
	}

	writel(hdr, dpu->dsi + DSI_REG_GEN_HDR);

	ret = readl_poll_timeout(dpu->dsi + DSI_REG_CMD_MODE_STATUS, val,
				 (val & DSI_GEN_CMD_FIFO_EMPTY) &&
				 (val & DSI_GEN_WDATA_FIFO_EMPTY),
				 10, 50000);
	if (ret)
		drm_err_ratelimited(&dpu->drm, "DSI TX drain timeout\n");

	return ret;
}

static int dpu_dsi_send_seq_locked(struct ums512_dpu *dpu,
				   const struct dpu_dsi_cmd *cmds, size_t n)
{
	size_t i;
	int ret;

	for (i = 0; i < n; i++) {
		ret = dpu_dsi_write_locked(dpu, cmds[i].type, cmds[i].data,
					   cmds[i].len);
		if (ret)
			return ret;
		if (cmds[i].delay_ms)
			msleep(cmds[i].delay_ms);
	}

	return 0;
}

static const u8 dphy_pll_addrs[9] = {
	0x03, 0x04, 0x06, 0x08, 0x09, 0x0a, 0x0b, 0x0e, 0x0f,
};

static const u8 dphy_timing_addrs[60] = {
	0x31, 0x32, 0x33, 0x34, 0x35, 0x36,
	0x41, 0x42, 0x43, 0x44, 0x45, 0x46,
	0x51, 0x52, 0x53, 0x54, 0x55, 0x56,
	0x61, 0x62, 0x63, 0x64, 0x65, 0x66,
	0x71, 0x72, 0x73, 0x74, 0x75, 0x76,
	0x90, 0x91, 0x92, 0x93, 0x94, 0x95,
	0xa0, 0xa1, 0xa2, 0xa3, 0xa4, 0xa5,
	0xb0, 0xb1, 0xb2, 0xb3, 0xb4, 0xb5,
	0xc0, 0xc1, 0xc2, 0xc3, 0xc4, 0xc5,
	0xd0, 0xd1, 0xd2, 0xd3, 0xd4, 0xd5,
};

static u8 dpu_dphy_tst_read(struct ums512_dpu *dpu, u8 reg)
{
	u32 val;

	val = readl(dpu->dsi + DSI_REG_PHY_TST_CTRL1);
	writel(val | DSI_PHY_TESTEN, dpu->dsi + DSI_REG_PHY_TST_CTRL1);
	val = readl(dpu->dsi + DSI_REG_PHY_TST_CTRL1);
	writel((val & ~0xffU) | reg, dpu->dsi + DSI_REG_PHY_TST_CTRL1);

	val = readl(dpu->dsi + DSI_REG_PHY_TST_CTRL0);
	writel(val | DSI_PHY_TESTCLK, dpu->dsi + DSI_REG_PHY_TST_CTRL0);
	writel(val & ~DSI_PHY_TESTCLK, dpu->dsi + DSI_REG_PHY_TST_CTRL0);

	val = readl(dpu->dsi + DSI_REG_PHY_TST_CTRL1);
	writel(val & ~DSI_PHY_TESTEN, dpu->dsi + DSI_REG_PHY_TST_CTRL1);
	udelay(1);

	return (readl(dpu->dsi + DSI_REG_PHY_TST_CTRL1) >> 8) & 0xff;
}

static void dpu_dphy_tst_write(struct ums512_dpu *dpu, u8 reg, u8 data)
{
	u32 val;

	val = readl(dpu->dsi + DSI_REG_PHY_TST_CTRL1);
	writel(val | DSI_PHY_TESTEN, dpu->dsi + DSI_REG_PHY_TST_CTRL1);
	val = readl(dpu->dsi + DSI_REG_PHY_TST_CTRL1);
	writel((val & ~0xffU) | reg, dpu->dsi + DSI_REG_PHY_TST_CTRL1);

	val = readl(dpu->dsi + DSI_REG_PHY_TST_CTRL0);
	writel(val | DSI_PHY_TESTCLK, dpu->dsi + DSI_REG_PHY_TST_CTRL0);
	writel(val & ~DSI_PHY_TESTCLK, dpu->dsi + DSI_REG_PHY_TST_CTRL0);

	val = readl(dpu->dsi + DSI_REG_PHY_TST_CTRL1);
	writel(val & ~DSI_PHY_TESTEN, dpu->dsi + DSI_REG_PHY_TST_CTRL1);
	val = readl(dpu->dsi + DSI_REG_PHY_TST_CTRL1);
	writel((val & ~0xffU) | data, dpu->dsi + DSI_REG_PHY_TST_CTRL1);

	val = readl(dpu->dsi + DSI_REG_PHY_TST_CTRL0);
	writel(val | DSI_PHY_TESTCLK, dpu->dsi + DSI_REG_PHY_TST_CTRL0);
	writel(val & ~DSI_PHY_TESTCLK, dpu->dsi + DSI_REG_PHY_TST_CTRL0);
}

static void dpu_dphy_timing_set_pair(struct dpu_hw_snapshot *s,
				     u8 clk_reg, u8 clk_val,
				     u8 data_reg_base, u8 data_val)
{
	static const u8 lane_offs[4] = { 0x00, 0x10, 0x20, 0x30 };
	size_t i, lane;

	for (i = 0; i < ARRAY_SIZE(dphy_timing_addrs); i++) {
		if (dphy_timing_addrs[i] == clk_reg)
			s->dphy_timing[i] = clk_val;
		if (data_reg_base) {
			for (lane = 0; lane < ARRAY_SIZE(lane_offs); lane++) {
				if (dphy_timing_addrs[i] ==
				    data_reg_base + lane_offs[lane])
					s->dphy_timing[i] = data_val;
			}
		}
	}
}

static void dpu_dphy_compute_1020m_fallback(struct ums512_dpu *dpu)
{
	struct dpu_hw_snapshot *s = &dpu->saved;
	const u32 freq_mhz = 1020;
	const u32 scale = 100;
	const u32 factor = 2;
	u32 t_ui, t_byteck, t_half_byteck, constant;
	u32 clk_prep, data_prep, clk_zero, data_zero;
	u32 clk_trail, data_trail, lpx, exit_t, clkpost;
	u32 data_trail_ns;

	/* UMS512 Megacores D-PHY PLL parameters for 1020 Mbps @ 26 MHz ref */
	s->dphy_pll[0] = 0x03;	/* 0x03: lpf_sel=0 */
	s->dphy_pll[1] = 0x88;	/* 0x04: fdk_s=1 */
	s->dphy_pll[2] = 0x4e;	/* 0x06: nint=78 */
	s->dphy_pll[3] = 0x0f;	/* 0x08: vco_band=1, sdm_en=1, refin=3 */
	s->dphy_pll[4] = 0x76;	/* 0x09: kint[19:12] */
	s->dphy_pll[5] = 0x27;	/* 0x0a: kint[11:4] */
	s->dphy_pll[6] = 0x72;	/* 0x0b: out_sel=2 | kint[3:0]<<4 */
	s->dphy_pll[7] = 0x10;	/* 0x0e */
	s->dphy_pll[8] = 0x01;	/* 0x0f: det_delay=1 */

	memset(s->dphy_timing, 0, sizeof(s->dphy_timing));
	t_ui = 1000 * scale / freq_mhz;
	t_byteck = t_ui << 3;
	t_half_byteck = t_ui << 2;
	constant = t_ui << 1;

	lpx = DIV_ROUND_UP(50 * scale * (factor << 1), t_byteck) - 2;
	clk_prep = (38 * scale + 95 * scale) / 2;
	data_prep = ((40 * scale + 4 * t_ui) + (85 * scale + 6 * t_ui)) / 2;
	clk_zero = DIV_ROUND_UP(300 * scale * factor + clk_prep -
				525 * t_byteck / 100, t_byteck) - 2;
	data_zero = DIV_ROUND_UP((145 * scale + 10 * t_ui) * factor + data_prep -
				 525 * t_byteck / 100, t_byteck) - 2;
	clk_prep = DIV_ROUND_UP(clk_prep, t_half_byteck) - 1;
	data_prep = DIV_ROUND_UP(data_prep, t_half_byteck) - 1;
	clk_trail = DIV_ROUND_UP(60 * scale * factor - constant, t_half_byteck);
	data_trail_ns = max(8 * t_ui, 60 * scale + 4 * t_ui);
	data_trail = DIV_ROUND_UP(data_trail_ns * 3 / 2 - constant,
				  t_half_byteck) - 2;
	exit_t = DIV_ROUND_UP(100 * scale * factor, t_byteck) - 2;
	clkpost = DIV_ROUND_UP((60 * scale + 52 * t_ui) * factor, t_byteck) - 2;

	dpu_dphy_timing_set_pair(s, 0x31, lpx, 0x41, lpx);
	dpu_dphy_timing_set_pair(s, 0x90, lpx, 0xa0, lpx);
	dpu_dphy_timing_set_pair(s, 0x32, clk_prep, 0x42, data_prep);
	dpu_dphy_timing_set_pair(s, 0x91, clk_prep, 0xa1, data_prep);
	dpu_dphy_timing_set_pair(s, 0x33, clk_zero, 0x43, data_zero);
	dpu_dphy_timing_set_pair(s, 0x92, clk_zero, 0xa2, data_zero);
	dpu_dphy_timing_set_pair(s, 0x34, clk_trail, 0x44, data_trail);
	dpu_dphy_timing_set_pair(s, 0x93, clk_trail, 0xa3, data_trail);
	dpu_dphy_timing_set_pair(s, 0x36, exit_t, 0x46, exit_t);
	dpu_dphy_timing_set_pair(s, 0x95, exit_t, 0xa5, exit_t);
	dpu_dphy_timing_set_pair(s, 0x35, clkpost, 0, 0);
	dpu_dphy_timing_set_pair(s, 0x94, clkpost, 0, 0);
}

static int dpu_dsi_send_packed_cmds_locked(struct ums512_dpu *dpu,
					   const u8 *blob, size_t size)
{
	size_t off = 0;

	while (off + 4 <= size) {
		u8 type = blob[off];
		u8 delay_ms = blob[off + 1];
		u16 len = ((u16)blob[off + 2] << 8) | blob[off + 3];
		int ret;

		off += 4;
		if (off + len > size)
			return -EINVAL;

		ret = dpu_dsi_write_locked(dpu, type, &blob[off], len);
		if (ret)
			return ret;

		if (delay_ms)
			msleep(delay_ms);

		off += len;
	}

	return off == size ? 0 : -EINVAL;
}

/* Exact stock LK initialization table for lcd_nt36523b_qc_inx_mipi_hdp */
static const u8 nt36523b_init_blob[] = {
	0x39, 0x00, 0x00, 0x02, 0xff, 0x20, 0x39, 0x00, 0x00, 0x02, 0xfb, 0x01,
	0x39, 0x00, 0x00, 0x02, 0x01, 0x55, 0x39, 0x00, 0x00, 0x02, 0x05, 0xd1,
	0x39, 0x00, 0x00, 0x02, 0x07, 0x87, 0x39, 0x00, 0x00, 0x02, 0x08, 0x61,
	0x39, 0x00, 0x00, 0x02, 0x0e, 0x7d, 0x39, 0x00, 0x00, 0x02, 0x0f, 0x7f,
	0x39, 0x00, 0x00, 0x02, 0x94, 0xc0, 0x39, 0x00, 0x00, 0x02, 0x95, 0x09,
	0x39, 0x00, 0x00, 0x02, 0x96, 0x09, 0x39, 0x00, 0x00, 0x02, 0x9d, 0x00,
	0x39, 0x00, 0x00, 0x02, 0x9e, 0x00, 0x39, 0x00, 0x00, 0x02, 0x69, 0x98,
	0x39, 0x00, 0x00, 0x02, 0x75, 0xa2, 0x39, 0x00, 0x00, 0x02, 0x77, 0xb3,
	0x39, 0x00, 0x00, 0x02, 0x0d, 0x63, 0x39, 0x00, 0x00, 0x02, 0x58, 0x60,
	0x39, 0x00, 0x00, 0x02, 0xff, 0x24, 0x39, 0x00, 0x00, 0x02, 0xfb, 0x01,
	0x39, 0x00, 0x00, 0x02, 0x91, 0x44, 0x39, 0x00, 0x00, 0x02, 0x92, 0x7b,
	0x39, 0x00, 0x00, 0x02, 0x93, 0xcd, 0x39, 0x00, 0x00, 0x02, 0x94, 0x22,
	0x39, 0x00, 0x00, 0x02, 0x60, 0x96, 0x39, 0x00, 0x00, 0x02, 0x61, 0x80,
	0x39, 0x00, 0x00, 0x02, 0x63, 0x70, 0x39, 0x00, 0x00, 0x02, 0xc2, 0xcc,
	0x39, 0x00, 0x00, 0x02, 0x00, 0x03, 0x39, 0x00, 0x00, 0x02, 0x01, 0x03,
	0x39, 0x00, 0x00, 0x02, 0x02, 0x03, 0x39, 0x00, 0x00, 0x02, 0x03, 0x03,
	0x39, 0x00, 0x00, 0x02, 0x04, 0x03, 0x39, 0x00, 0x00, 0x02, 0x05, 0x03,
	0x39, 0x00, 0x00, 0x02, 0x06, 0x03, 0x39, 0x00, 0x00, 0x02, 0x07, 0x03,
	0x39, 0x00, 0x00, 0x02, 0x08, 0x22, 0x39, 0x00, 0x00, 0x02, 0x09, 0x06,
	0x39, 0x00, 0x00, 0x02, 0x0a, 0x05, 0x39, 0x00, 0x00, 0x02, 0x0b, 0x1d,
	0x39, 0x00, 0x00, 0x02, 0x0c, 0x1c, 0x39, 0x00, 0x00, 0x02, 0x0d, 0x11,
	0x39, 0x00, 0x00, 0x02, 0x0e, 0x10, 0x39, 0x00, 0x00, 0x02, 0x0f, 0x0f,
	0x39, 0x00, 0x00, 0x02, 0x10, 0x0e, 0x39, 0x00, 0x00, 0x02, 0x11, 0x0d,
	0x39, 0x00, 0x00, 0x02, 0x12, 0x0c, 0x39, 0x00, 0x00, 0x02, 0x13, 0x04,
	0x39, 0x00, 0x00, 0x02, 0x14, 0x03, 0x39, 0x00, 0x00, 0x02, 0x15, 0x03,
	0x39, 0x00, 0x00, 0x02, 0x16, 0x03, 0x39, 0x00, 0x00, 0x02, 0x17, 0x03,
	0x39, 0x00, 0x00, 0x02, 0x18, 0x03, 0x39, 0x00, 0x00, 0x02, 0x19, 0x03,
	0x39, 0x00, 0x00, 0x02, 0x1a, 0x03, 0x39, 0x00, 0x00, 0x02, 0x1b, 0x03,
	0x39, 0x00, 0x00, 0x02, 0x1c, 0x03, 0x39, 0x00, 0x00, 0x02, 0x1d, 0x03,
	0x39, 0x00, 0x00, 0x02, 0x1e, 0x22, 0x39, 0x00, 0x00, 0x02, 0x1f, 0x06,
	0x39, 0x00, 0x00, 0x02, 0x20, 0x05, 0x39, 0x00, 0x00, 0x02, 0x21, 0x1d,
	0x39, 0x00, 0x00, 0x02, 0x22, 0x1c, 0x39, 0x00, 0x00, 0x02, 0x23, 0x11,
	0x39, 0x00, 0x00, 0x02, 0x24, 0x10, 0x39, 0x00, 0x00, 0x02, 0x25, 0x0f,
	0x39, 0x00, 0x00, 0x02, 0x26, 0x0e, 0x39, 0x00, 0x00, 0x02, 0x27, 0x0d,
	0x39, 0x00, 0x00, 0x02, 0x28, 0x0c, 0x39, 0x00, 0x00, 0x02, 0x29, 0x04,
	0x39, 0x00, 0x00, 0x02, 0x2a, 0x03, 0x39, 0x00, 0x00, 0x02, 0x2b, 0x03,
	0x39, 0x00, 0x00, 0x02, 0x2f, 0x04, 0x39, 0x00, 0x00, 0x02, 0x30, 0x32,
	0x39, 0x00, 0x00, 0x02, 0x31, 0x41, 0x39, 0x00, 0x00, 0x02, 0x33, 0x32,
	0x39, 0x00, 0x00, 0x02, 0x34, 0x04, 0x39, 0x00, 0x00, 0x02, 0x35, 0x41,
	0x39, 0x00, 0x00, 0x02, 0x37, 0x44, 0x39, 0x00, 0x00, 0x02, 0x38, 0x40,
	0x39, 0x00, 0x00, 0x02, 0x39, 0x00, 0x39, 0x00, 0x00, 0x02, 0x3a, 0x00,
	0x39, 0x00, 0x00, 0x02, 0x3b, 0x5b, 0x39, 0x00, 0x00, 0x02, 0x3d, 0x93,
	0x39, 0x00, 0x00, 0x02, 0xab, 0x44, 0x39, 0x00, 0x00, 0x02, 0xac, 0x40,
	0x39, 0x00, 0x00, 0x02, 0x4d, 0x21, 0x39, 0x00, 0x00, 0x02, 0x4e, 0x43,
	0x39, 0x00, 0x00, 0x02, 0x4f, 0x65, 0x39, 0x00, 0x00, 0x02, 0x51, 0x56,
	0x39, 0x00, 0x00, 0x02, 0x52, 0x34, 0x39, 0x00, 0x00, 0x02, 0x53, 0x12,
	0x39, 0x00, 0x00, 0x03, 0x55, 0x83, 0x03, 0x39, 0x00, 0x00, 0x02, 0x56,
	0x06, 0x39, 0x00, 0x00, 0x02, 0x58, 0x21, 0x39, 0x00, 0x00, 0x02, 0x59,
	0x40, 0x39, 0x00, 0x00, 0x02, 0x5a, 0x00, 0x39, 0x00, 0x00, 0x02, 0x5b,
	0x5b, 0x39, 0x00, 0x00, 0x03, 0x5e, 0x00, 0x0c, 0x39, 0x00, 0x00, 0x02,
	0x5f, 0x00, 0x39, 0x00, 0x00, 0x02, 0x7a, 0x00, 0x39, 0x00, 0x00, 0x02,
	0x7b, 0x00, 0x39, 0x00, 0x00, 0x02, 0x7c, 0x00, 0x39, 0x00, 0x00, 0x02,
	0x7d, 0x00, 0x39, 0x00, 0x00, 0x02, 0x7e, 0x20, 0x39, 0x00, 0x00, 0x02,
	0x7f, 0x3c, 0x39, 0x00, 0x00, 0x02, 0x80, 0x00, 0x39, 0x00, 0x00, 0x02,
	0x81, 0x00, 0x39, 0x00, 0x00, 0x02, 0x82, 0x08, 0x39, 0x00, 0x00, 0x02,
	0x97, 0x02, 0x39, 0x00, 0x00, 0x02, 0xc5, 0x10, 0x39, 0x00, 0x00, 0x02,
	0xd7, 0x55, 0x39, 0x00, 0x00, 0x02, 0xd8, 0x55, 0x39, 0x00, 0x00, 0x02,
	0xd9, 0x23, 0x39, 0x00, 0x00, 0x02, 0xda, 0x05, 0x39, 0x00, 0x00, 0x02,
	0xdb, 0x01, 0x39, 0x00, 0x00, 0x02, 0xdc, 0x7b, 0x39, 0x00, 0x00, 0x02,
	0xdd, 0x55, 0x39, 0x00, 0x00, 0x02, 0xde, 0x27, 0x39, 0x00, 0x00, 0x0d,
	0xb6, 0x05, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x05, 0x05, 0x00,
	0x00, 0x39, 0x00, 0x00, 0x02, 0xff, 0x25, 0x39, 0x00, 0x00, 0x02, 0xfb,
	0x01, 0x39, 0x00, 0x00, 0x02, 0x13, 0x02, 0x39, 0x00, 0x00, 0x02, 0x14,
	0xe5, 0x39, 0x00, 0x00, 0x02, 0xff, 0x26, 0x39, 0x00, 0x00, 0x02, 0xfb,
	0x01, 0x39, 0x00, 0x00, 0x02, 0x00, 0xa0, 0x39, 0x00, 0x00, 0x02, 0x02,
	0x31, 0x39, 0x00, 0x00, 0x02, 0x04, 0x28, 0x39, 0x00, 0x00, 0x02, 0x0a,
	0xf2, 0x39, 0x00, 0x00, 0x02, 0x06, 0x20, 0x39, 0x00, 0x00, 0x02, 0x0c,
	0x13, 0x39, 0x00, 0x00, 0x02, 0x0d, 0x0a, 0x39, 0x00, 0x00, 0x02, 0x0f,
	0x0a, 0x39, 0x00, 0x00, 0x02, 0x11, 0x00, 0x39, 0x00, 0x00, 0x02, 0x12,
	0x50, 0x39, 0x00, 0x00, 0x02, 0x13, 0x26, 0x39, 0x00, 0x00, 0x02, 0x14,
	0x61, 0x39, 0x00, 0x00, 0x02, 0x15, 0x00, 0x39, 0x00, 0x00, 0x02, 0x16,
	0x10, 0x39, 0x00, 0x00, 0x02, 0x17, 0xa0, 0x39, 0x00, 0x00, 0x02, 0x18,
	0x86, 0x39, 0x00, 0x00, 0x02, 0x19, 0x0c, 0x39, 0x00, 0x00, 0x02, 0x1a,
	0x00, 0x39, 0x00, 0x00, 0x02, 0x1b, 0x0c, 0x39, 0x00, 0x00, 0x02, 0x1c,
	0x00, 0x39, 0x00, 0x00, 0x02, 0x2a, 0x0c, 0x39, 0x00, 0x00, 0x02, 0x2b,
	0x00, 0x39, 0x00, 0x00, 0x02, 0x20, 0x00, 0x39, 0x00, 0x00, 0x02, 0xff,
	0x27, 0x39, 0x00, 0x00, 0x02, 0xfb, 0x01, 0x39, 0x00, 0x00, 0x02, 0xc0,
	0x18, 0x39, 0x00, 0x00, 0x02, 0xc1, 0x00, 0x39, 0x00, 0x00, 0x02, 0xc2,
	0x00, 0x39, 0x00, 0x00, 0x02, 0x56, 0x00, 0x39, 0x00, 0x00, 0x02, 0x58,
	0x80, 0x39, 0x00, 0x00, 0x02, 0x59, 0x50, 0x39, 0x00, 0x00, 0x02, 0x5a,
	0x00, 0x39, 0x00, 0x00, 0x02, 0x5b, 0x14, 0x39, 0x00, 0x00, 0x02, 0x5c,
	0x00, 0x39, 0x00, 0x00, 0x02, 0x5d, 0x01, 0x39, 0x00, 0x00, 0x02, 0x5e,
	0x20, 0x39, 0x00, 0x00, 0x02, 0x5f, 0x10, 0x39, 0x00, 0x00, 0x02, 0x60,
	0x00, 0x39, 0x00, 0x00, 0x02, 0x61, 0x1b, 0x39, 0x00, 0x00, 0x02, 0x62,
	0x00, 0x39, 0x00, 0x00, 0x02, 0x63, 0x01, 0x39, 0x00, 0x00, 0x02, 0x64,
	0x22, 0x39, 0x00, 0x00, 0x02, 0x65, 0x1a, 0x39, 0x00, 0x00, 0x02, 0x66,
	0x00, 0x39, 0x00, 0x00, 0x02, 0x67, 0x01, 0x39, 0x00, 0x00, 0x02, 0x68,
	0x23, 0x39, 0x00, 0x00, 0x02, 0x78, 0x80, 0x39, 0x00, 0x00, 0x02, 0x79,
	0x00, 0x39, 0x00, 0x00, 0x02, 0x7a, 0x00, 0x39, 0x00, 0x00, 0x02, 0x7b,
	0xcc, 0x39, 0x00, 0x00, 0x02, 0x7c, 0x00, 0x39, 0x00, 0x00, 0x02, 0x7d,
	0x0c, 0x39, 0x00, 0x00, 0x02, 0x7e, 0xb3, 0x39, 0x00, 0x00, 0x02, 0x7f,
	0x10, 0x39, 0x00, 0x00, 0x02, 0x98, 0x01, 0x39, 0x00, 0x00, 0x02, 0xb4,
	0x03, 0x39, 0x00, 0x00, 0x02, 0x9b, 0xbe, 0x39, 0x00, 0x00, 0x02, 0xa0,
	0x90, 0x39, 0x00, 0x00, 0x02, 0xab, 0x28, 0x39, 0x00, 0x00, 0x02, 0xbc,
	0x0c, 0x39, 0x00, 0x00, 0x02, 0xbd, 0x28, 0x39, 0x00, 0x00, 0x02, 0xff,
	0x2a, 0x39, 0x00, 0x00, 0x02, 0xfb, 0x01, 0x39, 0x00, 0x00, 0x02, 0xf1,
	0x03, 0x39, 0x00, 0x00, 0x02, 0x23, 0x09, 0x39, 0x00, 0x00, 0x02, 0x24,
	0x00, 0x39, 0x00, 0x00, 0x02, 0x25, 0x7b, 0x39, 0x00, 0x00, 0x02, 0x26,
	0xf8, 0x39, 0x00, 0x00, 0x02, 0x27, 0x00, 0x39, 0x00, 0x00, 0x02, 0x28,
	0x1a, 0x39, 0x00, 0x00, 0x02, 0x29, 0x00, 0x39, 0x00, 0x00, 0x02, 0x2a,
	0x1a, 0x39, 0x00, 0x00, 0x02, 0x2b, 0x00, 0x39, 0x00, 0x00, 0x02, 0x2d,
	0x1a, 0x39, 0x00, 0x00, 0x02, 0x2f, 0x00, 0x39, 0x00, 0x00, 0x02, 0x30,
	0x98, 0x39, 0x00, 0x00, 0x02, 0x31, 0xff, 0x39, 0x00, 0x00, 0x02, 0x32,
	0x00, 0x39, 0x00, 0x00, 0x02, 0x33, 0xcd, 0x39, 0x00, 0x00, 0x02, 0x34,
	0x00, 0x39, 0x00, 0x00, 0x02, 0x35, 0xcd, 0x39, 0x00, 0x00, 0x02, 0x36,
	0x00, 0x39, 0x00, 0x00, 0x02, 0x37, 0xcd, 0x39, 0x00, 0x00, 0x02, 0x64,
	0x96, 0x39, 0x00, 0x00, 0x02, 0x65, 0x00, 0x39, 0x00, 0x00, 0x02, 0x66,
	0x00, 0x39, 0x00, 0x00, 0x02, 0x6a, 0x96, 0x39, 0x00, 0x00, 0x02, 0x6b,
	0x00, 0x39, 0x00, 0x00, 0x02, 0x6c, 0x00, 0x39, 0x00, 0x00, 0x02, 0x70,
	0x92, 0x39, 0x00, 0x00, 0x02, 0x71, 0x00, 0x39, 0x00, 0x00, 0x02, 0x72,
	0x00, 0x39, 0x00, 0x00, 0x02, 0xa2, 0x33, 0x39, 0x00, 0x00, 0x02, 0xa3,
	0x30, 0x39, 0x00, 0x00, 0x02, 0xa4, 0xc0, 0x39, 0x00, 0x00, 0x02, 0xe8,
	0x00, 0x39, 0x00, 0x00, 0x02, 0x97, 0x3c, 0x39, 0x00, 0x00, 0x02, 0x98,
	0x02, 0x39, 0x00, 0x00, 0x02, 0x99, 0x95, 0x39, 0x00, 0x00, 0x02, 0x9a,
	0x06, 0x39, 0x00, 0x00, 0x02, 0x9b, 0x00, 0x39, 0x00, 0x00, 0x02, 0x9c,
	0x0b, 0x39, 0x00, 0x00, 0x02, 0x9d, 0x0a, 0x39, 0x00, 0x00, 0x02, 0x9e,
	0x90, 0x39, 0x00, 0x00, 0x02, 0xff, 0x20, 0x39, 0x00, 0x00, 0x02, 0xfb,
	0x01, 0x39, 0x00, 0x00, 0x11, 0xb0, 0x00, 0x00, 0x00, 0x10, 0x00, 0x30,
	0x00, 0x4a, 0x00, 0x63, 0x00, 0x78, 0x00, 0x8c, 0x00, 0x9e, 0x39, 0x00,
	0x00, 0x11, 0xb1, 0x00, 0xaf, 0x00, 0xe6, 0x01, 0x14, 0x01, 0x57, 0x01,
	0x8b, 0x01, 0xdb, 0x02, 0x1b, 0x02, 0x1d, 0x39, 0x00, 0x00, 0x11, 0xb2,
	0x02, 0x5a, 0x02, 0x9e, 0x02, 0xc9, 0x02, 0xff, 0x03, 0x24, 0x03, 0x53,
	0x03, 0x60, 0x03, 0x6f, 0x39, 0x00, 0x00, 0x0d, 0xb3, 0x03, 0x7d, 0x03,
	0x8a, 0x03, 0x8c, 0x03, 0x8e, 0x03, 0x8f, 0x03, 0x90, 0x39, 0x00, 0x00,
	0x11, 0xb4, 0x00, 0x00, 0x00, 0x12, 0x00, 0x35, 0x00, 0x51, 0x00, 0x6d,
	0x00, 0x84, 0x00, 0x99, 0x00, 0xab, 0x39, 0x00, 0x00, 0x11, 0xb5, 0x00,
	0xbd, 0x00, 0xf6, 0x01, 0x22, 0x01, 0x63, 0x01, 0x97, 0x01, 0xe6, 0x02,
	0x26, 0x02, 0x27, 0x39, 0x00, 0x00, 0x11, 0xb6, 0x02, 0x62, 0x02, 0xa4,
	0x02, 0xce, 0x03, 0x06, 0x03, 0x29, 0x03, 0x54, 0x03, 0x62, 0x03, 0x73,
	0x39, 0x00, 0x00, 0x0d, 0xb7, 0x03, 0x7e, 0x03, 0x8b, 0x03, 0x8d, 0x03,
	0x8e, 0x03, 0x8f, 0x03, 0x90, 0x39, 0x00, 0x00, 0x11, 0xb8, 0x00, 0x00,
	0x00, 0x15, 0x00, 0x3e, 0x00, 0x5b, 0x00, 0x78, 0x00, 0x8e, 0x00, 0xa3,
	0x00, 0xb5, 0x39, 0x00, 0x00, 0x11, 0xb9, 0x00, 0xc6, 0x00, 0xfd, 0x01,
	0x27, 0x01, 0x69, 0x01, 0x9b, 0x01, 0xe8, 0x02, 0x28, 0x02, 0x29, 0x39,
	0x00, 0x00, 0x11, 0xba, 0x02, 0x64, 0x02, 0xa6, 0x02, 0xcf, 0x03, 0x06,
	0x03, 0x27, 0x03, 0x54, 0x03, 0x63, 0x03, 0x77, 0x39, 0x00, 0x00, 0x0d,
	0xbb, 0x03, 0x86, 0x03, 0x88, 0x03, 0x8a, 0x03, 0x8c, 0x03, 0x8e, 0x03,
	0x90, 0x39, 0x00, 0x00, 0x02, 0xff, 0x21, 0x39, 0x00, 0x00, 0x02, 0xfb,
	0x01, 0x39, 0x00, 0x00, 0x11, 0xb0, 0x00, 0x00, 0x00, 0x10, 0x00, 0x30,
	0x00, 0x4a, 0x00, 0x63, 0x00, 0x78, 0x00, 0x8c, 0x00, 0x9e, 0x39, 0x00,
	0x00, 0x11, 0xb1, 0x00, 0xaf, 0x00, 0xe6, 0x01, 0x14, 0x01, 0x57, 0x01,
	0x8b, 0x01, 0xdb, 0x02, 0x1b, 0x02, 0x1d, 0x39, 0x00, 0x00, 0x11, 0xb2,
	0x02, 0x5a, 0x02, 0x9e, 0x02, 0xc9, 0x02, 0xff, 0x03, 0x24, 0x03, 0x53,
	0x03, 0x60, 0x03, 0x6f, 0x39, 0x00, 0x00, 0x0d, 0xb3, 0x03, 0x7d, 0x03,
	0x8a, 0x03, 0xad, 0x03, 0xbe, 0x03, 0xda, 0x03, 0xed, 0x39, 0x00, 0x00,
	0x11, 0xb4, 0x00, 0x00, 0x00, 0x12, 0x00, 0x35, 0x00, 0x51, 0x00, 0x6d,
	0x00, 0x84, 0x00, 0x99, 0x00, 0xab, 0x39, 0x00, 0x00, 0x11, 0xb5, 0x00,
	0xbd, 0x00, 0xf6, 0x01, 0x22, 0x01, 0x63, 0x01, 0x97, 0x01, 0xe6, 0x02,
	0x26, 0x02, 0x27, 0x39, 0x00, 0x00, 0x11, 0xb6, 0x02, 0x62, 0x02, 0xa4,
	0x02, 0xce, 0x03, 0x06, 0x03, 0x29, 0x03, 0x54, 0x03, 0x62, 0x03, 0x73,
	0x39, 0x00, 0x00, 0x0d, 0xb7, 0x03, 0x7e, 0x03, 0x8b, 0x03, 0xae, 0x03,
	0xbe, 0x03, 0xda, 0x03, 0xed, 0x39, 0x00, 0x00, 0x11, 0xb8, 0x00, 0x00,
	0x00, 0x15, 0x00, 0x3e, 0x00, 0x5b, 0x00, 0x78, 0x00, 0x8e, 0x00, 0xa3,
	0x00, 0xb5, 0x39, 0x00, 0x00, 0x11, 0xb9, 0x00, 0xc5, 0x00, 0xfd, 0x01,
	0x27, 0x01, 0x69, 0x01, 0x9b, 0x01, 0xe8, 0x02, 0x28, 0x02, 0x29, 0x39,
	0x00, 0x00, 0x11, 0xba, 0x02, 0x64, 0x02, 0xa6, 0x02, 0xcf, 0x03, 0x06,
	0x03, 0x27, 0x03, 0x54, 0x03, 0x63, 0x03, 0x77, 0x39, 0x00, 0x00, 0x0d,
	0xbb, 0x03, 0x86, 0x03, 0xa2, 0x03, 0xac, 0x03, 0xbc, 0x03, 0xd9, 0x03,
	0xed, 0x39, 0x00, 0x00, 0x02, 0xff, 0x23, 0x39, 0x00, 0x00, 0x02, 0xfb,
	0x01, 0x39, 0x00, 0x00, 0x02, 0x00, 0x80, 0x39, 0x00, 0x00, 0x02, 0x07,
	0x00, 0x39, 0x00, 0x00, 0x02, 0xff, 0x25, 0x39, 0x00, 0x00, 0x02, 0xfb,
	0x01, 0x39, 0x00, 0x00, 0x02, 0x17, 0xc2, 0x39, 0x00, 0x00, 0x02, 0x19,
	0x1f, 0x39, 0x00, 0x00, 0x02, 0x1b, 0x5b, 0x39, 0x00, 0x00, 0x02, 0x1d,
	0x00, 0x39, 0x00, 0x00, 0x02, 0xff, 0xf0, 0x39, 0x00, 0x00, 0x02, 0xfb,
	0x01, 0x39, 0x00, 0x00, 0x02, 0x3a, 0x08, 0x39, 0x00, 0x00, 0x02, 0xff,
	0xd0, 0x39, 0x00, 0x00, 0x02, 0xfb, 0x01, 0x39, 0x00, 0x00, 0x02, 0x02,
	0xa7, 0x39, 0x00, 0x00, 0x02, 0x09, 0xbf, 0x39, 0x00, 0x00, 0x02, 0xff,
	0x10, 0x39, 0x00, 0x00, 0x02, 0xb9, 0x01, 0x39, 0x00, 0x00, 0x02, 0xff,
	0x20, 0x39, 0x00, 0x00, 0x02, 0x18, 0x40, 0x39, 0x00, 0x00, 0x02, 0xff,
	0x10, 0x39, 0x00, 0x00, 0x02, 0xb9, 0x02, 0x39, 0x00, 0x00, 0x02, 0xff,
	0x2a, 0x39, 0x00, 0x00, 0x02, 0xfb, 0x01, 0x39, 0x00, 0x00, 0x02, 0xf1,
	0x03, 0x39, 0x00, 0x00, 0x02, 0xff, 0x10, 0x39, 0x00, 0x00, 0x02, 0xfb,
	0x01, 0x39, 0x00, 0x00, 0x02, 0x53, 0x2c, 0x39, 0x00, 0x00, 0x03, 0x51,
	0x00, 0x00, 0x39, 0x00, 0x00, 0x03, 0x68, 0x05, 0x01, 0x39, 0x00, 0x00,
	0x06, 0x3b, 0x03, 0x22, 0xcd, 0x04, 0x04, 0x39, 0x00, 0x00, 0x02, 0x35,
	0x00, 0x39, 0x00, 0x00, 0x02, 0x36, 0x03, 0x39, 0x00, 0x00, 0x02, 0xb0,
	0x01, 0x05, 0x64, 0x00, 0x01, 0x11, 0x05, 0x05, 0x00, 0x01, 0x29, 0x39,
	0x00, 0x00, 0x02, 0xf0, 0x55, 0x39, 0x00, 0x00, 0x02, 0xf1, 0xaa, 0x39,
	0x00, 0x00, 0x02, 0xf2, 0x66,
};

static const struct dpu_dsi_cmd nt36523b_cmd_lock_cmds[] = {
	{ MIPI_DSI_GENERIC_SHORT_WRITE_2_PARAM, 2, { 0xff, 0x10 }, 0 },
	{ MIPI_DSI_GENERIC_SHORT_WRITE_2_PARAM, 2, { 0xf0, 0x55 }, 0 },
	{ MIPI_DSI_GENERIC_SHORT_WRITE_2_PARAM, 2, { 0xf1, 0xaa }, 0 },
	{ MIPI_DSI_GENERIC_SHORT_WRITE_2_PARAM, 2, { 0xf2, 0x66 }, 0 },
};

static const struct dpu_dsi_cmd nt36523b_cmd_unlock_cmds[] = {
	{ MIPI_DSI_GENERIC_SHORT_WRITE_2_PARAM, 2, { 0xff, 0x10 }, 0 },
	{ MIPI_DSI_GENERIC_SHORT_WRITE_2_PARAM, 2, { 0xf0, 0xaa }, 0 },
	{ MIPI_DSI_GENERIC_SHORT_WRITE_2_PARAM, 2, { 0xf1, 0x55 }, 0 },
	{ MIPI_DSI_GENERIC_SHORT_WRITE_2_PARAM, 2, { 0xf2, 0x99 }, 0 },
};

static int dpu_bl_set_hw_locked(struct ums512_dpu *dpu, u8 level)
{
	u8 cmd12[3];
	u8 cmd8[2];
	u16 val12;
	int ret;

	if (!dpu->dsi)
		return 0;

	if (dpu->panel_type == DPU_PANEL_FT8201AB) {
		cmd8[0] = MIPI_DCS_SET_DISPLAY_BRIGHTNESS;
		cmd8[1] = level;
		return dpu_dsi_write_locked(dpu, MIPI_DSI_DCS_SHORT_WRITE_PARAM,
					    cmd8, sizeof(cmd8));
	}

	val12 = level ? min_t(u16, ((u16)level << 4) | (level >> 4), 0x0ffe) : 0;
	cmd12[0] = MIPI_DCS_SET_DISPLAY_BRIGHTNESS;
	cmd12[1] = val12 >> 8;
	cmd12[2] = val12 & 0xff;

	if (dpu->panel_type == DPU_PANEL_NT36523B) {
		ret = dpu_dsi_send_seq_locked(dpu, nt36523b_cmd_unlock_cmds,
					      ARRAY_SIZE(nt36523b_cmd_unlock_cmds));
		if (ret)
			return ret;
	}

	ret = dpu_dsi_write_locked(dpu, MIPI_DSI_DCS_LONG_WRITE,
				   cmd12, sizeof(cmd12));

	if (dpu->panel_type == DPU_PANEL_NT36523B && !ret)
		ret = dpu_dsi_send_seq_locked(dpu, nt36523b_cmd_lock_cmds,
					      ARRAY_SIZE(nt36523b_cmd_lock_cmds));

	return ret;
}

static int dpu_bl_update_status(struct backlight_device *bl)
{
	struct ums512_dpu *dpu = bl_get_data(bl);
	int level = backlight_get_brightness(bl);
	int ret = 0;

	mutex_lock(&dpu->dsi_lock);
	if (dpu->clks_enabled && dpu->crtc_enabled && !dpu->panel_asleep)
		ret = dpu_bl_set_hw_locked(dpu, clamp_t(int, level, 0, 255));
	mutex_unlock(&dpu->dsi_lock);

	return ret;
}

static const struct backlight_ops dpu_bl_ops = {
	.update_status = dpu_bl_update_status,
};

static const struct dpu_dsi_cmd nt36523b_sleep_in_cmds[] = {
	{ MIPI_DSI_DCS_SHORT_WRITE, 1, { MIPI_DCS_SET_DISPLAY_OFF }, 50 },
	{ MIPI_DSI_DCS_SHORT_WRITE, 1, { MIPI_DCS_ENTER_SLEEP_MODE }, 120 },
};

static const struct dpu_dsi_cmd nt36523b_sleep_out_cmds[] = {
	{ MIPI_DSI_DCS_SHORT_WRITE, 1, { MIPI_DCS_EXIT_SLEEP_MODE }, 120 },
	{ MIPI_DSI_DCS_SHORT_WRITE, 1, { MIPI_DCS_SET_DISPLAY_ON }, 20 },
};

static const struct dpu_dsi_cmd hx83102e_sleep_in_cmds[] = {
	{ MIPI_DSI_DCS_SHORT_WRITE, 1, { MIPI_DCS_SET_DISPLAY_OFF }, 20 },
	{ MIPI_DSI_DCS_SHORT_WRITE, 1, { MIPI_DCS_ENTER_SLEEP_MODE }, 120 },
};

static const struct dpu_dsi_cmd hx83102e_sleep_out_cmds[] = {
	{ MIPI_DSI_DCS_SHORT_WRITE, 1, { MIPI_DCS_EXIT_SLEEP_MODE }, 50 },
	{ MIPI_DSI_DCS_SHORT_WRITE, 1, { MIPI_DCS_SET_DISPLAY_ON }, 20 },
};

static const struct dpu_dsi_cmd ft8201ab_sleep_in_cmds[] = {
	{ MIPI_DSI_DCS_SHORT_WRITE, 1, { MIPI_DCS_SET_DISPLAY_OFF }, 20 },
	{ MIPI_DSI_DCS_SHORT_WRITE, 1, { MIPI_DCS_ENTER_SLEEP_MODE }, 140 },
};

static const struct dpu_dsi_cmd ft8201ab_sleep_out_cmds[] = {
	{ MIPI_DSI_DCS_SHORT_WRITE, 1, { MIPI_DCS_EXIT_SLEEP_MODE }, 90 },
	{ MIPI_DSI_DCS_SHORT_WRITE, 1, { MIPI_DCS_SET_DISPLAY_ON }, 20 },
};

static void dpu_panel_sleep_in_locked(struct ums512_dpu *dpu)
{
	int ret = 0;

	if (!dpu->dsi || dpu->panel_asleep)
		return;

	dpu_bl_set_hw_locked(dpu, 0);

	if (!panel_sleep)
		return;

	switch (dpu->panel_type) {
	case DPU_PANEL_HX83102E:
		ret = dpu_dsi_send_seq_locked(dpu, hx83102e_sleep_in_cmds,
					      ARRAY_SIZE(hx83102e_sleep_in_cmds));
		break;
	case DPU_PANEL_FT8201AB:
		ret = dpu_dsi_send_seq_locked(dpu, ft8201ab_sleep_in_cmds,
					      ARRAY_SIZE(ft8201ab_sleep_in_cmds));
		break;
	case DPU_PANEL_NT36523B:
	default:
		ret = dpu_dsi_send_seq_locked(dpu, nt36523b_cmd_unlock_cmds,
					      ARRAY_SIZE(nt36523b_cmd_unlock_cmds));
		if (!ret)
			ret = dpu_dsi_send_seq_locked(dpu, nt36523b_sleep_in_cmds,
						      ARRAY_SIZE(nt36523b_sleep_in_cmds));
		break;
	}

	if (ret)
		drm_warn(&dpu->drm, "panel sleep-in failed (%d)\n", ret);
	else
		dpu->panel_asleep = true;
}

static void dpu_panel_sleep_out_locked(struct ums512_dpu *dpu)
{
	int ret = 0;

	if (!dpu->dsi || !dpu->panel_asleep)
		return;

	switch (dpu->panel_type) {
	case DPU_PANEL_HX83102E:
		ret = dpu_dsi_send_seq_locked(dpu, hx83102e_sleep_out_cmds,
					      ARRAY_SIZE(hx83102e_sleep_out_cmds));
		break;
	case DPU_PANEL_FT8201AB:
		ret = dpu_dsi_send_seq_locked(dpu, ft8201ab_sleep_out_cmds,
					      ARRAY_SIZE(ft8201ab_sleep_out_cmds));
		break;
	case DPU_PANEL_NT36523B:
	default:
		ret = dpu_dsi_send_seq_locked(dpu, nt36523b_cmd_unlock_cmds,
					      ARRAY_SIZE(nt36523b_cmd_unlock_cmds));
		if (!ret)
			ret = dpu_dsi_send_seq_locked(dpu, nt36523b_sleep_out_cmds,
						      ARRAY_SIZE(nt36523b_sleep_out_cmds));
		if (!ret)
			ret = dpu_dsi_send_seq_locked(dpu, nt36523b_cmd_lock_cmds,
						      ARRAY_SIZE(nt36523b_cmd_lock_cmds));
		break;
	}

	if (ret)
		drm_warn(&dpu->drm, "panel sleep-out failed (%d)\n", ret);
	dpu->panel_asleep = false;
}

static const u32 dpu_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_XBGR8888,
	DRM_FORMAT_ABGR8888,
	DRM_FORMAT_RGB565,
	DRM_FORMAT_BGR565,
};

static const u64 dpu_modifiers[] = {
	DRM_FORMAT_MOD_LINEAR,
	DRM_FORMAT_MOD_INVALID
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
				  struct drm_atomic_commit *state)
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
				    struct drm_atomic_commit *state)
{
	struct ums512_dpu *dpu = to_dpu(plane->dev);
	struct drm_plane_state *s = drm_atomic_get_new_plane_state(state, plane);
	struct drm_framebuffer *fb = s->fb;
	unsigned int idx = plane->index;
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
				     struct drm_atomic_commit *state)
{
	struct ums512_dpu *dpu = to_dpu(plane->dev);

	lay_wr(dpu, plane->index, REG_LAY_CTRL, 0);
}

static bool dpu_plane_format_mod_supported(struct drm_plane *plane, u32 format,
					   u64 modifier)
{
	return modifier == DRM_FORMAT_MOD_LINEAR;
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
	.format_mod_supported	= dpu_plane_format_mod_supported,
};

/* ---- CRTC -------------------------------------------------------------- */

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
				 struct drm_atomic_commit *state)
{
	struct drm_crtc_state *cs = drm_atomic_get_new_crtc_state(state, crtc);

	if (!cs->enable)
		return 0;
	/* A visible primary plane is required: the DPU has no "off" state. */
	return drm_atomic_helper_check_crtc_primary_plane(cs);
}

static void dpu_crtc_atomic_enable(struct drm_crtc *crtc,
				   struct drm_atomic_commit *state)
{
	struct ums512_dpu *dpu = to_dpu(crtc->dev);

	if (!dpu->dpu_running) {
		writel(DPU_CTRL_RUN, dpu->base + REG_DPU_CTRL);
		dpu->dpu_running = true;
	}
	dpu_int_update(dpu, INT_UPDATE_DONE | INT_ERR, 0);
	drm_crtc_vblank_on(crtc);

	mutex_lock(&dpu->dsi_lock);
	dpu->crtc_enabled = true;
	if (!dpu->panel_asleep && dpu->bl_dev)
		dpu_bl_set_hw_locked(dpu, clamp_t(int,
						  backlight_get_brightness(dpu->bl_dev),
						  0, 255));
	mutex_unlock(&dpu->dsi_lock);
}

static void dpu_crtc_atomic_disable(struct drm_crtc *crtc,
				    struct drm_atomic_commit *state)
{
	struct ums512_dpu *dpu = to_dpu(crtc->dev);
	struct drm_pending_vblank_event *event;
	unsigned int i;

	mutex_lock(&dpu->dsi_lock);
	dpu->crtc_enabled = false;
	if (dpu->dsi && !dpu->panel_asleep)
		dpu_bl_set_hw_locked(dpu, 0);
	mutex_unlock(&dpu->dsi_lock);

	/*
	 * Stopping the DPU would break the bootloader-owned DSI video stream
	 * and we cannot restart the panel, so "off" means: turn off backlight,
	 * blank all layers, and keep scanning out the black background.
	 */
	for (i = 0; i < LAY_HW_MAX; i++)
		lay_wr(dpu, i, REG_LAY_CTRL, 0);
	dpu_latch(dpu);

	dpu_int_update(dpu, 0, INT_UPDATE_DONE | INT_ERR);
	synchronize_irq(dpu->irq);

	spin_lock_irq(&crtc->dev->event_lock);
	event = dpu->event;
	dpu->event = NULL;
	if (event)
		drm_crtc_send_vblank_event(crtc, event);
	spin_unlock_irq(&crtc->dev->event_lock);
	if (event)
		drm_crtc_vblank_put(crtc);

	drm_crtc_vblank_off(crtc);

	spin_lock_irq(&crtc->dev->event_lock);
	if (crtc->state->event && !crtc->state->active) {
		drm_crtc_send_vblank_event(crtc, crtc->state->event);
		crtc->state->event = NULL;
	}
	spin_unlock_irq(&crtc->dev->event_lock);
}

static void dpu_crtc_atomic_flush(struct drm_crtc *crtc,
				  struct drm_atomic_commit *state)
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

static const struct drm_driver dpu_drm_driver = {
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.fops	= &dpu_fops,
	.name	= DRIVER_NAME,
	.desc	= DRIVER_DESC,
	.major	= 1,
	.minor	= 0,
	DRM_GEM_DMA_DRIVER_OPS,
	DRM_FBDEV_DMA_DRIVER_OPS,
};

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

static struct regmap *dpu_get_optional_syscon(struct device *dev,
					    const char *prop)
{
	if (!of_property_present(dev->of_node, prop))
		return NULL;

	return syscon_regmap_lookup_by_phandle(dev->of_node, prop);
}

static void dpu_snapshot_hw(struct ums512_dpu *dpu)
{
	struct dpu_hw_snapshot *s = &dpu->saved;
	size_t i;

	s->cfg0 = readl(dpu->base + REG_DPU_CFG0);
	s->cfg1 = readl(dpu->base + REG_DPU_CFG1);
	s->cfg2 = readl(dpu->base + REG_DPU_CFG2);
	if (!s->cfg2)
		s->cfg2 = DPU_CFG2_INIT;
	s->panel_size = readl(dpu->base + REG_PANEL_SIZE);
	s->blend_size = readl(dpu->base + REG_BLEND_SIZE);
	s->dpi_ctrl = readl(dpu->base + REG_DPI_CTRL);
	s->dpi_h_timing = readl(dpu->base + REG_DPI_H_TIMING);
	s->dpi_v_timing = readl(dpu->base + REG_DPI_V_TIMING);
	if (dpu->mmu)
		s->vau_cfg = readl(dpu->mmu + VAU_CFG);

	if (dpu->ap_ahb) {
		regmap_read(dpu->ap_ahb, AP_AHB_DPU_QOS, &s->ahb_qos);
		s->ahb_qos &= AP_AHB_DPU_QOS_MASK;
	}
	if (dpu->anlg_phy_g1) {
		regmap_read(dpu->anlg_phy_g1, ANLG_PHY_G1_DIV6_GATE,
			    &s->g1_reg0);
		regmap_read(dpu->anlg_phy_g1, ANLG_PHY_G1_REG20, &s->g1_reg20);
		regmap_read(dpu->anlg_phy_g1, ANLG_PHY_G1_REG24, &s->g1_reg24);
		regmap_read(dpu->anlg_phy_g1, ANLG_PHY_G1_REG28, &s->g1_reg28);
	}

	if (!dpu->dsi)
		return;

	s->virtual_channel_id = readl(dpu->dsi + DSI_REG_VIRTUAL_CHANNEL_ID);
	s->dpi_video_format = readl(dpu->dsi + DSI_REG_DPI_VIDEO_FORMAT);
	s->video_pkt_cfg = readl(dpu->dsi + DSI_REG_VIDEO_PKT_CFG);
	s->video_line_hblk = readl(dpu->dsi + DSI_REG_VIDEO_LINE_HBLK);
	s->video_line_time = readl(dpu->dsi + DSI_REG_VIDEO_LINE_TIME);
	s->video_vblk_lines = readl(dpu->dsi + DSI_REG_VIDEO_VBLK_LINES);
	s->video_vactive_lines = readl(dpu->dsi + DSI_REG_VIDEO_VACTIVE_LINES);
	s->vid_mode_cfg = readl(dpu->dsi + DSI_REG_VID_MODE_CFG);
	s->timeout_cnt_clk = readl(dpu->dsi + DSI_REG_TIMEOUT_CNT_CLK);
	s->htx_to = readl(dpu->dsi + DSI_REG_HTX_TO);
	s->lrx_h_to = readl(dpu->dsi + DSI_REG_LRX_H_TO);
	s->tx_esc_clk = readl(dpu->dsi + DSI_REG_TX_ESC_CLK);
	s->cmd_mode_cfg = readl(dpu->dsi + DSI_REG_CMD_MODE_CFG);
	s->phy_clk_lane_lp = readl(dpu->dsi + DSI_REG_PHY_CLK_LANE_LP_CTRL);
	s->phy_min_stop_time = readl(dpu->dsi + DSI_REG_PHY_MIN_STOP_TIME);
	s->phy_lane_num = readl(dpu->dsi + DSI_REG_PHY_LANE_NUM);
	s->phy_clklane_time = readl(dpu->dsi + DSI_REG_PHY_CLKLANE_TIME);
	s->phy_datalane_time = readl(dpu->dsi + DSI_REG_PHY_DATALANE_TIME);
	s->max_read_time = readl(dpu->dsi + DSI_REG_MAX_READ_TIME);
	s->rx_pkt_check = readl(dpu->dsi + DSI_REG_RX_PKT_CHECK);
	s->ta_en = readl(dpu->dsi + DSI_REG_TA_EN);
	s->eotp_en = readl(dpu->dsi + DSI_REG_EOTP_EN);
	s->video_nullpkt = readl(dpu->dsi + DSI_REG_VIDEO_NULLPKT);
	s->video_sig_delay = readl(dpu->dsi + DSI_REG_VIDEO_SIG_DELAY);

	for (i = 0; i < ARRAY_SIZE(dphy_pll_addrs); i++)
		s->dphy_pll[i] = dpu_dphy_tst_read(dpu, dphy_pll_addrs[i]);
	for (i = 0; i < ARRAY_SIZE(dphy_timing_addrs); i++)
		s->dphy_timing[i] = dpu_dphy_tst_read(dpu, dphy_timing_addrs[i]);

	s->dphy_snapshot_valid = s->dphy_pll[2] >= 20 && s->dphy_pll[2] <= 120;
	drm_info(&dpu->drm,
		 "D-PHY PLL snapshot (%s): %9ph\n",
		 s->dphy_snapshot_valid ? "valid" : "fallback",
		 s->dphy_pll);
}

static bool dpu_can_full_poweroff(struct ums512_dpu *dpu)
{
	return full_poweroff &&
	       dpu->panel_type == DPU_PANEL_NT36523B &&
	       dpu->dsi && dpu->ap_ahb && dpu->pmu_apb && dpu->anlg_phy_g1 &&
	       dpu->reset_gpio && dpu->avdd_gpio && dpu->avee_gpio &&
	       dpu->num_clks > 0;
}

static void dpu_hw_power_off_locked(struct ums512_dpu *dpu)
{
	u32 val;
	int ret;

	if (dpu->dpu_running) {
		writel(INT_DONE, dpu->base + REG_DPU_INT_CLR);
		writel(DPU_CTRL_STOP, dpu->base + REG_DPU_CTRL);
		ret = readl_poll_timeout(dpu->base + REG_DPU_INT_RAW, val,
					 val & INT_DONE, 1000, 100000);
		if (ret)
			drm_warn(&dpu->drm, "DPU stop timeout during suspend\n");
		dpu->dpu_running = false;
	}

	writel(0, dpu->base + REG_DPU_INT_EN);
	writel(0xffffffff, dpu->base + REG_DPU_INT_CLR);

	writel(1, dpu->dsi + DSI_REG_MODE_CFG);
	writel(0, dpu->dsi + DSI_REG_PHY_CLK_LANE_LP_CTRL);
	usleep_range(1000, 1500);

	writel(0, dpu->dsi + DSI_REG_PHY_INTERFACE_CTRL);
	writel(0xffffffff, dpu->dsi + DSI_REG_MASK_PROTOCOL_INT);
	writel(0xffffffff, dpu->dsi + DSI_REG_MASK_INTERNAL_INT);
	writel(0, dpu->dsi + DSI_REG_SOFT_RESET);

	regmap_update_bits(dpu->ap_ahb, AP_AHB_DPHY_EN,
			   AP_AHB_DPHY_EN_MASK, 0);
	regmap_update_bits(dpu->pmu_apb, PMU_APB_DPHY_PWR,
			   PMU_APB_DPHY_PD_MASK, PMU_APB_DPHY_PD_MASK);
	regmap_update_bits(dpu->anlg_phy_g1, ANLG_PHY_G1_DIV6_GATE,
			   ANLG_PHY_G1_DIV6_GATE_BIT, 0);

	gpiod_direction_output(dpu->avee_gpio, 0);
	msleep(2);
	gpiod_direction_output(dpu->avdd_gpio, 0);
	msleep(2);
	gpiod_direction_output(dpu->reset_gpio, 0);

	clk_bulk_disable_unprepare(dpu->num_clks, dpu->clks);
	dpu->clks_enabled = false;
	dpu->hw_powered_off = true;
}

static int dpu_hw_power_on_locked(struct ums512_dpu *dpu)
{
	struct dpu_hw_snapshot *s = &dpu->saved;
	u32 val;
	size_t i;
	int ret;

	ret = clk_bulk_prepare_enable(dpu->num_clks, dpu->clks);
	if (ret) {
		drm_err(&dpu->drm, "failed to enable DPU/DSI clocks (%d)\n", ret);
		return ret;
	}
	dpu->clks_enabled = true;

	regmap_write(dpu->anlg_phy_g1, ANLG_PHY_G1_REG20, s->g1_reg20);
	regmap_write(dpu->anlg_phy_g1, ANLG_PHY_G1_REG24, s->g1_reg24);
	regmap_write(dpu->anlg_phy_g1, ANLG_PHY_G1_REG28, s->g1_reg28);
	regmap_update_bits(dpu->anlg_phy_g1, ANLG_PHY_G1_DIV6_GATE,
			   ANLG_PHY_G1_DIV6_GATE_BIT, s->g1_reg0);

	regmap_update_bits(dpu->pmu_apb, PMU_APB_DPHY_PWR,
			   PMU_APB_DPHY_PD_MASK, 0);
	regmap_update_bits(dpu->ap_ahb, AP_AHB_DPHY_EN,
			   AP_AHB_DPHY_EN_MASK, AP_AHB_DPHY_EN_MASK);
	regmap_update_bits(dpu->ap_ahb, AP_AHB_DPU_QOS,
			   AP_AHB_DPU_QOS_MASK, s->ahb_qos);

	regmap_update_bits(dpu->ap_ahb, AP_AHB_RST,
			   AP_AHB_RST_DSI | AP_AHB_RST_DPU,
			   AP_AHB_RST_DSI | AP_AHB_RST_DPU);
	udelay(20);
	regmap_update_bits(dpu->ap_ahb, AP_AHB_RST,
			   AP_AHB_RST_DSI | AP_AHB_RST_DPU, 0);
	usleep_range(1000, 1500);

	/* Re-init DSI host in LP command mode */
	writel(0, dpu->dsi + DSI_REG_SOFT_RESET);
	writel(0xffffffff, dpu->dsi + DSI_REG_MASK_PROTOCOL_INT);
	writel(0xffffffff, dpu->dsi + DSI_REG_MASK_INTERNAL_INT);
	writel(1, dpu->dsi + DSI_REG_MODE_CFG);
	writel(s->virtual_channel_id, dpu->dsi + DSI_REG_VIRTUAL_CHANNEL_ID);
	writel(s->dpi_video_format, dpu->dsi + DSI_REG_DPI_VIDEO_FORMAT);
	writel(s->video_pkt_cfg, dpu->dsi + DSI_REG_VIDEO_PKT_CFG);
	writel(s->video_line_hblk, dpu->dsi + DSI_REG_VIDEO_LINE_HBLK);
	writel(s->video_line_time, dpu->dsi + DSI_REG_VIDEO_LINE_TIME);
	writel(s->video_vblk_lines, dpu->dsi + DSI_REG_VIDEO_VBLK_LINES);
	writel(s->video_vactive_lines, dpu->dsi + DSI_REG_VIDEO_VACTIVE_LINES);
	writel(s->vid_mode_cfg, dpu->dsi + DSI_REG_VID_MODE_CFG);
	writel(s->timeout_cnt_clk, dpu->dsi + DSI_REG_TIMEOUT_CNT_CLK);
	writel(s->htx_to, dpu->dsi + DSI_REG_HTX_TO);
	writel(s->lrx_h_to, dpu->dsi + DSI_REG_LRX_H_TO);
	writel(s->tx_esc_clk, dpu->dsi + DSI_REG_TX_ESC_CLK);
	writel(s->cmd_mode_cfg, dpu->dsi + DSI_REG_CMD_MODE_CFG);
	writel(0, dpu->dsi + DSI_REG_PHY_CLK_LANE_LP_CTRL);
	writel(s->phy_min_stop_time, dpu->dsi + DSI_REG_PHY_MIN_STOP_TIME);
	writel(s->phy_lane_num, dpu->dsi + DSI_REG_PHY_LANE_NUM);
	writel(s->phy_clklane_time, dpu->dsi + DSI_REG_PHY_CLKLANE_TIME);
	writel(s->phy_datalane_time, dpu->dsi + DSI_REG_PHY_DATALANE_TIME);
	writel(s->max_read_time, dpu->dsi + DSI_REG_MAX_READ_TIME);
	writel(s->rx_pkt_check, dpu->dsi + DSI_REG_RX_PKT_CHECK);
	writel(s->ta_en, dpu->dsi + DSI_REG_TA_EN);
	writel(s->eotp_en, dpu->dsi + DSI_REG_EOTP_EN);
	writel(s->video_nullpkt, dpu->dsi + DSI_REG_VIDEO_NULLPKT);
	writel(s->video_sig_delay, dpu->dsi + DSI_REG_VIDEO_SIG_DELAY);
	writel(1, dpu->dsi + DSI_REG_SOFT_RESET);

	/* Re-init Megacores D-PHY PLL & timings */
	writel(0, dpu->dsi + DSI_REG_PHY_INTERFACE_CTRL);
	writel(0, dpu->dsi + DSI_REG_PHY_TST_CTRL0);
	writel(DSI_PHY_TESTCLR, dpu->dsi + DSI_REG_PHY_TST_CTRL0);
	writel(0, dpu->dsi + DSI_REG_PHY_TST_CTRL0);

	if (!s->dphy_snapshot_valid)
		dpu_dphy_compute_1020m_fallback(dpu);

	for (i = 0; i < ARRAY_SIZE(dphy_pll_addrs); i++)
		dpu_dphy_tst_write(dpu, dphy_pll_addrs[i], s->dphy_pll[i]);
	for (i = 0; i < ARRAY_SIZE(dphy_timing_addrs); i++)
		dpu_dphy_tst_write(dpu, dphy_timing_addrs[i],
				   s->dphy_timing[i]);

	writel(DSI_RF_PHY_SHUTDOWN, dpu->dsi + DSI_REG_PHY_INTERFACE_CTRL);
	writel(DSI_RF_PHY_SHUTDOWN | DSI_RF_PHY_RESET_N,
	       dpu->dsi + DSI_REG_PHY_INTERFACE_CTRL);
	writel(s->phy_min_stop_time, dpu->dsi + DSI_REG_PHY_MIN_STOP_TIME);
	writel(DSI_RF_PHY_SHUTDOWN | DSI_RF_PHY_RESET_N | DSI_RF_PHY_CLK_EN,
	       dpu->dsi + DSI_REG_PHY_INTERFACE_CTRL);
	writel(s->phy_lane_num, dpu->dsi + DSI_REG_PHY_LANE_NUM);

	ret = readl_poll_timeout(dpu->dsi + DSI_REG_PHY_STATUS, val,
				 val & DSI_PHY_LOCK, 10, 150000);
	if (ret)
		drm_warn(&dpu->drm, "D-PHY PLL lock timeout after reset (%08x)\n",
			 readl(dpu->dsi + DSI_REG_PHY_STATUS));

	{
		u8 pll_rb[ARRAY_SIZE(dphy_pll_addrs)];

		for (i = 0; i < ARRAY_SIZE(dphy_pll_addrs); i++)
			pll_rb[i] = dpu_dphy_tst_read(dpu, dphy_pll_addrs[i]);
		if (memcmp(pll_rb, s->dphy_pll, sizeof(pll_rb)))
			drm_warn(&dpu->drm,
				 "D-PHY PLL readback mismatch: got %9ph expected %9ph\n",
				 pll_rb, s->dphy_pll);
	}

	/* Power on panel rails & pulse RESX */
	gpiod_direction_output(dpu->avdd_gpio, 1);
	msleep(5);
	gpiod_direction_output(dpu->avee_gpio, 1);
	msleep(15);

	gpiod_direction_output(dpu->reset_gpio, 1);
	msleep(10);
	gpiod_set_value_cansleep(dpu->reset_gpio, 0);
	msleep(5);
	gpiod_set_value_cansleep(dpu->reset_gpio, 1);
	msleep(5);
	gpiod_set_value_cansleep(dpu->reset_gpio, 0);
	msleep(5);
	gpiod_set_value_cansleep(dpu->reset_gpio, 1);
	msleep(15);

	ret = dpu_dsi_send_packed_cmds_locked(dpu, nt36523b_init_blob,
					      ARRAY_SIZE(nt36523b_init_blob));
	if (ret)
		drm_warn(&dpu->drm, "panel init sequence failed (%d)\n", ret);
	usleep_range(500, 1000);

	/* Restore DPU r4p0 registers and IOMMU bypass before starting video */
	for (i = 0; i < LAY_HW_MAX; i++)
		lay_wr(dpu, i, REG_LAY_CTRL, 0);
	writel(0, dpu->base + REG_DPU_INT_EN);
	writel(0xffffffff, dpu->base + REG_DPU_INT_CLR);
	writel(0, dpu->base + REG_BG_COLOR);
	writel(s->cfg0, dpu->base + REG_DPU_CFG0);
	writel(s->cfg1, dpu->base + REG_DPU_CFG1);
	writel(s->cfg2, dpu->base + REG_DPU_CFG2);
	writel(s->panel_size, dpu->base + REG_PANEL_SIZE);
	writel(s->blend_size, dpu->base + REG_BLEND_SIZE);
	writel(s->dpi_ctrl, dpu->base + REG_DPI_CTRL);
	writel(s->dpi_h_timing, dpu->base + REG_DPI_H_TIMING);
	writel(s->dpi_v_timing, dpu->base + REG_DPI_V_TIMING);
	/*
	 * Non-reset DPU r4p0 registers wake up with random power-on state
	 * after PD_AP_SYS powers off during deep sleep (notably
	 * REG_DPU_ENHANCE_CFG enabling CM/HSV/SLP with garbage coefficients).
	 * Explicitly disable writeback and enhancement before DPU_CTRL_RUN
	 * latches the shadow registers on the first resumed frame.
	 */
	writel(0, dpu->base + REG_WB_CTRL);
	writel(0, dpu->base + REG_WB_CFG);
	writel(0, dpu->base + REG_DPU_ENHANCE_CFG);
	if (dpu->mmu)
		writel(s->vau_cfg & ~(VAU_EN | VAU_GATE_EN),
		       dpu->mmu + VAU_CFG);

	/* Switch to video burst mode */
	writel(0, dpu->dsi + DSI_REG_MODE_CFG);
	writel(0, dpu->dsi + DSI_REG_SOFT_RESET);
	udelay(100);
	writel(1, dpu->dsi + DSI_REG_SOFT_RESET);
	writel(s->phy_clk_lane_lp ? s->phy_clk_lane_lp :
				    DSI_PHY_CLKLANE_TX_REQ_HS,
	       dpu->dsi + DSI_REG_PHY_CLK_LANE_LP_CTRL);

	ret = readl_poll_timeout(dpu->dsi + DSI_REG_PHY_STATUS, val,
				 val & DSI_PHY_LOCK, 10, 50000);
	if (ret)
		drm_warn(&dpu->drm, "D-PHY PLL lock timeout in video mode (%08x)\n",
			 readl(dpu->dsi + DSI_REG_PHY_STATUS));

	/*
	 * Start DPU immediately with all layers blanked (black background)
	 * so the MIPI-DSI video stream and NT36523B stay synchronized even
	 * when resuming from a DPMS-off suspend before userspace enables CRTC.
	 */
	writel(DPU_CTRL_RUN, dpu->base + REG_DPU_CTRL);
	dpu->dpu_running = true;
	dpu->panel_asleep = false;
	dpu->hw_powered_off = false;

	return 0;
}

static void dpu_clk_disable_action(void *data)
{
	struct ums512_dpu *dpu = data;

	if (dpu->clks_enabled) {
		clk_bulk_disable_unprepare(dpu->num_clks, dpu->clks);
		dpu->clks_enabled = false;
	}
}

static int dpu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ums512_dpu *dpu;
	struct drm_device *drm;
	struct drm_plane *primary = NULL;
	struct clk *dpi_clk;
	struct device_node *fb_np;
	struct resource fb_res;
	enum drm_panel_orientation orientation;
	unsigned int i;
	int ret;

	dpu = devm_drm_dev_alloc(dev, &dpu_drm_driver, struct ums512_dpu, drm);
	if (IS_ERR(dpu))
		return PTR_ERR(dpu);
	drm = &dpu->drm;
	spin_lock_init(&dpu->lock);
	mutex_init(&dpu->dsi_lock);
	dpu->crtc_enabled = true;
	dpu->dpu_running = true;
	dpu->panel_type = dpu_detect_panel_type();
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
	if (platform_get_resource(pdev, IORESOURCE_MEM, 2)) {
		dpu->dsi = devm_platform_ioremap_resource(pdev, 2);
		if (IS_ERR(dpu->dsi))
			dpu->dsi = NULL;
	}

	ret = devm_clk_bulk_get_all(dev, &dpu->clks);
	if (ret < 0)
		return dev_err_probe(dev, ret, "clocks\n");
	dpu->num_clks = ret;
	ret = clk_bulk_prepare_enable(dpu->num_clks, dpu->clks);
	if (ret)
		return dev_err_probe(dev, ret, "enable clocks\n");
	dpu->clks_enabled = true;
	ret = devm_add_action_or_reset(dev, dpu_clk_disable_action, dpu);
	if (ret)
		return ret;

	dpi_clk = devm_clk_get_optional(dev, "dpi");
	if (IS_ERR(dpi_clk))
		dpi_clk = NULL;

	dpu->ap_ahb = dpu_get_optional_syscon(dev, "sprd,ap-ahb");
	if (IS_ERR(dpu->ap_ahb))
		return dev_err_probe(dev, PTR_ERR(dpu->ap_ahb), "sprd,ap-ahb\n");
	dpu->pmu_apb = dpu_get_optional_syscon(dev, "sprd,pmu-apb");
	if (IS_ERR(dpu->pmu_apb))
		return dev_err_probe(dev, PTR_ERR(dpu->pmu_apb), "sprd,pmu-apb\n");
	dpu->anlg_phy_g1 = dpu_get_optional_syscon(dev, "sprd,anlg-phy-g1");
	if (IS_ERR(dpu->anlg_phy_g1))
		return dev_err_probe(dev, PTR_ERR(dpu->anlg_phy_g1),
				     "sprd,anlg-phy-g1\n");

	dpu->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(dpu->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(dpu->reset_gpio), "reset gpio\n");
	dpu->avdd_gpio = devm_gpiod_get_optional(dev, "avdd", GPIOD_ASIS);
	if (IS_ERR(dpu->avdd_gpio))
		return dev_err_probe(dev, PTR_ERR(dpu->avdd_gpio), "avdd gpio\n");
	dpu->avee_gpio = devm_gpiod_get_optional(dev, "avee", GPIOD_ASIS);
	if (IS_ERR(dpu->avee_gpio))
		return dev_err_probe(dev, PTR_ERR(dpu->avee_gpio), "avee gpio\n");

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
						   dpu_modifiers, type, NULL);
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

	ret = drm_of_get_panel_orientation(dev->of_node, &orientation);
	if (ret) {
		drm_warn(drm, "invalid panel rotation property (%d)\n", ret);
	} else {
		ret = drm_connector_set_panel_orientation(&dpu->connector,
							  orientation);
		if (ret)
			return ret;
	}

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
	writel(DPU_CFG1_QOS, dpu->base + REG_DPU_CFG1);
	writel(DPU_CFG2_INIT, dpu->base + REG_DPU_CFG2);
	writel(0, dpu->base + REG_WB_CTRL);
	writel(0, dpu->base + REG_WB_CFG);
	writel(0, dpu->base + REG_DPU_ENHANCE_CFG);
	if (dpu->mmu) {
		u32 cfg = readl(dpu->mmu + VAU_CFG);

		if (cfg & VAU_EN)
			drm_info(drm, "display IOMMU was enabled by bootloader, bypassing\n");
		/* Layer 0 still points at the splash; disable it with the IOMMU. */
		lay_wr(dpu, 0, REG_LAY_CTRL, 0);
		dpu_latch(dpu);
		writel(cfg & ~(VAU_EN | VAU_GATE_EN), dpu->mmu + VAU_CFG);
	}

	drm_info(drm, "DPU version %08x\n", readl(dpu->base + REG_DPU_VERSION));
	dpu_snapshot_hw(dpu);

	if (dpu->dsi) {
		struct backlight_properties bl_props = {
			.type = BACKLIGHT_RAW,
			.max_brightness = 255,
			.brightness = 150,
		};

		dpu->bl_dev = devm_backlight_device_register(dev,
							     "ums512-dpu-backlight",
							     dev, dpu,
							     &dpu_bl_ops,
							     &bl_props);
		if (IS_ERR(dpu->bl_dev)) {
			drm_warn(drm, "failed to register backlight (%ld)\n",
				 PTR_ERR(dpu->bl_dev));
			dpu->bl_dev = NULL;
		} else {
			drm_info(drm, "MIPI-DSI DCS backlight registered (panel %s)\n",
				 dpu_panel_name(dpu->panel_type));
			backlight_update_status(dpu->bl_dev);
		}
	}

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

static int dpu_pm_suspend(struct device *dev)
{
	struct drm_device *drm = dev_get_drvdata(dev);
	struct ums512_dpu *dpu = to_dpu(drm);
	int ret;

	ret = drm_mode_config_helper_suspend(drm);
	if (ret)
		return ret;

	mutex_lock(&dpu->dsi_lock);
	dpu_panel_sleep_in_locked(dpu);
	if (dpu_can_full_poweroff(dpu))
		dpu_hw_power_off_locked(dpu);
	mutex_unlock(&dpu->dsi_lock);

	return 0;
}

static int dpu_pm_resume(struct device *dev)
{
	struct drm_device *drm = dev_get_drvdata(dev);
	struct ums512_dpu *dpu = to_dpu(drm);
	int ret = 0;

	mutex_lock(&dpu->dsi_lock);
	if (dpu->hw_powered_off)
		ret = dpu_hw_power_on_locked(dpu);
	else
		dpu_panel_sleep_out_locked(dpu);
	mutex_unlock(&dpu->dsi_lock);
	if (ret)
		return ret;

	return drm_mode_config_helper_resume(drm);
}

static DEFINE_SIMPLE_DEV_PM_OPS(dpu_pm_ops, dpu_pm_suspend, dpu_pm_resume);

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
		.pm		= pm_sleep_ptr(&dpu_pm_ops),
		.of_match_table	= dpu_of_match,
	},
};
module_platform_driver(dpu_platform_driver);

MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("GPL");
