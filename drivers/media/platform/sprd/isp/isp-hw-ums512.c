// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Unisoc ISP driver - UMS512 (ISP2.6 / sharkl5pro) support
 *
 * Copyright (C) 2025 Otto Pflüger
 */

#include <linux/io.h>

#include "isp.h"
#include "isp-hw-ums9230.h"

/* ISP2.6 registers missing or relocated compared to UMS9230 (ISP2.7) */
#define ISP26_INT_ALL_DONE_DEFAULT			0x1c

#define ISP26_HIST2_PARAM				0x03710
#define ISP26_HIST2_CFG_RDY				0x0371C
#define ISP26_LTM_HIST_RGB_PARAM			0x03810
#define ISP26_LTM_MAP_RGB_PARAM0			0x03910
#define ISP26_HIST_CFG_READY				0x05414
#define ISP26_LTM_HIST_YUV_PARAM			0x05510
#define ISP26_LTM_MAP_YUV_PARAM0			0x05F10

/* ISP2.6 YUV scaler CFG bitfields (ISP_YUV_SCALER_PRE_CAP_BASE + 0x0010) */
#define ISP26_SCALER_PATH_ENABLE			BIT(31)
#define ISP26_SCALER_BYPASS_SCALE			BIT(20)
#define ISP26_SCALER_Y_VER_TAP				GENMASK(19, 16)
#define ISP26_SCALER_UV_VER_TAP				GENMASK(15, 11)
#define ISP26_SCALER_BYPASS_ALL				BIT(9)
#define ISP26_SCALER_ODATA_YUV420			(1 << 6)
#define ISP26_SCALER_DECI_Y_EB				BIT(5)
#define ISP26_SCALER_DECI_Y				GENMASK(4, 3)
#define ISP26_SCALER_DECI_X_EB				BIT(2)
#define ISP26_SCALER_DECI_X				GENMASK(1, 0)

/* ISP2.6 YUV scaler BUF0 coefficient tables */
#define ISP26_SCALER_PRE_LUMA_HCOEF_BUF0		0x39100
#define ISP26_SCALER_PRE_CHROMA_HCOEF_BUF0		0x39300
#define ISP26_SCALER_PRE_LUMA_VCOEF_BUF0		0x394F0
#define ISP26_SCALER_PRE_CHROMA_VCOEF_BUF0		0x39AF0

static const u32 ums512_isp_cfg_map[] = {
	ISP_CFG_RANGE(ISP_COMMON_SPACE_SEL, ISP_COMMON_SCL_PATH_SEL),
	ISP_CFG_RANGE(ISP_CMC10_PARAM, ISP_CMC10_MATRIX4),
	ISP_CFG_REG(ISP_GAMMA_PARAM),
	ISP_CFG_RANGE(ISP_FGAMMA_R_BUF0, ISP_FGAMMA_R_BUF0 + 0x3fc),
	ISP_CFG_RANGE(ISP_FGAMMA_G_BUF0, ISP_FGAMMA_G_BUF0 + 0x3fc),
	ISP_CFG_RANGE(ISP_FGAMMA_B_BUF0, ISP_FGAMMA_B_BUF0 + 0x3fc),
	ISP_CFG_RANGE(ISP_FETCH_PARAM, ISP_FETCH_LINE_DLY_CTRL),
	ISP_CFG_RANGE(ISP_DISPATCH_CH0_BAYER, ISP_DISPATCH_CH0_SIZE),
	ISP_CFG_RANGE(ISP_YUV_SCALER_PRE_CAP_BASE + ISP_YUV_SCALER_CFG,
		      ISP_YUV_SCALER_PRE_CAP_BASE + ISP_YUV_SCALER_FACTOR_VER),
	ISP_CFG_RANGE(ISP26_SCALER_PRE_LUMA_HCOEF_BUF0,
		      ISP26_SCALER_PRE_LUMA_HCOEF_BUF0 + 0x7c),
	ISP_CFG_RANGE(ISP26_SCALER_PRE_CHROMA_HCOEF_BUF0,
		      ISP26_SCALER_PRE_CHROMA_HCOEF_BUF0 + 0x3c),
	ISP_CFG_RANGE(ISP26_SCALER_PRE_LUMA_VCOEF_BUF0,
		      ISP26_SCALER_PRE_LUMA_VCOEF_BUF0 + 0x20c),
	ISP_CFG_RANGE(ISP26_SCALER_PRE_CHROMA_VCOEF_BUF0,
		      ISP26_SCALER_PRE_CHROMA_VCOEF_BUF0 + 0x20c),
	ISP_CFG_RANGE(ISP_STORE_PRE_CAP_BASE + ISP_STORE_PARAM,
		      ISP_STORE_PRE_CAP_BASE + ISP_STORE_SLICE_V_PITCH),
};

static void ums512_isp_init_regs(struct sprd_isp *isp)
{
	u32 val;

	sprd_isp_hw_init_common(isp, ums512_isp_cfg_map,
				ARRAY_SIZE(ums512_isp_cfg_map));

	val = readl(isp->base + ISP_AXI_ITI2AXIM_CTRL);
	val &= ~ISP_AXI_STOP;
	writel(val, isp->base + ISP_AXI_ITI2AXIM_CTRL);

	writel(ISP26_INT_ALL_DONE_DEFAULT, isp->base + ISP_INT_ALL_DONE_CTRL);

	/* ISP2.6 uses LTM + HIST2 (plus YNR 0x3); there is no GTM_GLB_CTRL. */
	writel(0x3, isp->base + ISP_YNR_CONTRL0);
	writel(BIT(0), isp->base + ISP26_HIST_CFG_READY);
	writel(BIT(0), isp->base + ISP26_HIST2_PARAM);
	writel(BIT(0), isp->base + ISP26_HIST2_CFG_RDY);
	writel(BIT(0), isp->base + ISP26_LTM_HIST_RGB_PARAM);
	writel(BIT(0), isp->base + ISP26_LTM_MAP_RGB_PARAM0);
	writel(BIT(0), isp->base + ISP26_LTM_HIST_YUV_PARAM);
	writel(BIT(0), isp->base + ISP26_LTM_MAP_YUV_PARAM0);
}

static void ums512_isp_config_scaler(struct sprd_isp_ctx *ctx)
{
	void __iomem *scaler_base = ctx->cfg_base + ISP_YUV_SCALER_PRE_CAP_BASE;
	void __iomem *hor_luma = ctx->cfg_base + ISP26_SCALER_PRE_LUMA_HCOEF_BUF0;
	void __iomem *hor_chroma = ctx->cfg_base + ISP26_SCALER_PRE_CHROMA_HCOEF_BUF0;
	void __iomem *ver_luma = ctx->cfg_base + ISP26_SCALER_PRE_LUMA_VCOEF_BUF0;
	void __iomem *ver_chroma = ctx->cfg_base + ISP26_SCALER_PRE_CHROMA_VCOEF_BUF0;
	u32 i, val, ver_tap_num;

	if (ctx->input.rect.height == ctx->output.rect.height &&
	    ctx->input.rect.width == ctx->output.rect.width) {
		val = ISP26_SCALER_PATH_ENABLE |
		      ISP26_SCALER_ODATA_YUV420 |
		      ISP26_SCALER_BYPASS_SCALE;
		writel(val, scaler_base + ISP_YUV_SCALER_CFG);
		return;
	}

	ver_tap_num = clamp((ctx->input.rect.height /
			     ctx->output.rect.height) * 2, 4U, 8U);

	val = ISP26_SCALER_PATH_ENABLE | ISP26_SCALER_ODATA_YUV420;
	val |= FIELD_PREP(ISP26_SCALER_Y_VER_TAP, ver_tap_num);
	val |= FIELD_PREP(ISP26_SCALER_UV_VER_TAP, ver_tap_num);
	writel(val, scaler_base + ISP_YUV_SCALER_CFG);

	val = FIELD_PREP(ISP_FACTOR_IN, ctx->input.total_width);
	val |= FIELD_PREP(ISP_FACTOR_OUT, ctx->output.total_width);
	writel(val, scaler_base + ISP_YUV_SCALER_FACTOR);

	val = FIELD_PREP(ISP_FACTOR_IN, ctx->input.rect.height);
	val |= FIELD_PREP(ISP_FACTOR_OUT, ctx->output.rect.height);
	writel(val, scaler_base + ISP_YUV_SCALER_FACTOR_VER);

	for (i = 0; i < 64; i++)
		writew((i % 8) == 4 ? 0xff : 0, hor_luma + i * 2);

	for (i = 0; i < 32; i++)
		writew((i % 4) == 2 ? 0xff : 0, hor_chroma + i * 2);

	for (i = 0; i < 132; i++) {
		val = ((i % ver_tap_num) == (ver_tap_num / 2)) ? 0xff : 0;
		writel(val, ver_luma + i * 4);
		writel(val, ver_chroma + i * 4);
	}
}

static int ums512_isp_start_slice(struct sprd_isp *isp, int ctx_id,
				  dma_addr_t *in_addr, dma_addr_t *out_addr,
				  u32 *in_pitch, u32 *out_pitch)
{
	return sprd_isp_hw_start_slice(isp, ctx_id, in_addr, out_addr,
				       in_pitch, out_pitch,
				       ums512_isp_config_scaler);
}

const struct sprd_isp_hardware ums512_isp_hw = {
	.config_block = {
		[SPRD_ISP_BLOCK_CCM] = sprd_isp_hw_config_ccm,
		[SPRD_ISP_BLOCK_GAMMA] = sprd_isp_hw_config_gamma,
	},

	.init_regs = ums512_isp_init_regs,
	.set_formats = sprd_isp_hw_set_formats,
	.start_slice = ums512_isp_start_slice,
	.stop = sprd_isp_hw_stop,
	.handle_irq = sprd_isp_hw_handle_irq,

	.max_width = 2560,
	.max_height = 9000,
};
