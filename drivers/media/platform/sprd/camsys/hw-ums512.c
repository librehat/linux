// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Unisoc camera subsystem media device driver - UMS512 (sharkl5pro) support
 *
 * Copyright (C) 2025 Otto Pflüger
 */

#include <linux/delay.h>
#include <linux/regmap.h>

#include "camsys.h"
#include "csi-regs.h"

/* Platform-specific syscon registers */
#define UMS512_MM_AHB_CSI_PHY_SEL		0x0030

#define UMS512_ANLG_PHY_G10_CSI_2L_BIST_TEST	0x0014
#define UMS512_ANLG_PHY_G10_CSI_2P2_CTRL	0x0038
#define UMS512_ANLG_PHY_G10_CSI_2P2		BIT(4)

#define UMS512_ANLG_PHY_G10_CSI_BIST_TEST	0x00B4
#define UMS512_ANLG_PHY_G10_TESTCLR_M_EN	BIT(22)
#define UMS512_ANLG_PHY_G10_TESTCLR_S_EN	BIT(19)

#define UMS512_DCAM_AXIM_CTRL			0x0000
#define UMS512_DCAM_AXIM_STOP_MASK		(BIT(24) | BIT(23))
#define UMS512_DCAM_AXIM_AQOS_MASK		0x0030ffff
#define UMS512_DCAM_AXIM_AQOS_DEFAULT		0x00000877

static void ums512_csi_phy_write_masked(struct sprd_csi *csi,
					u8 code, u8 val, u8 mask)
{
	u32 ctrl0 = readl(csi->regs + CSI_PHY_TEST_CTRL0);
	u8 cur, out;

	writel(CSI_PHY_TESTEN, csi->regs + CSI_PHY_TEST_CTRL1);
	udelay(1);
	writel(ctrl0 | CSI_PHY_TESTCLK, csi->regs + CSI_PHY_TEST_CTRL0);
	udelay(1);
	writel(CSI_PHY_TESTEN | code, csi->regs + CSI_PHY_TEST_CTRL1);
	udelay(1);
	writel(ctrl0 & ~CSI_PHY_TESTCLK, csi->regs + CSI_PHY_TEST_CTRL0);
	udelay(1);

	cur = (readl(csi->regs + CSI_PHY_TEST_CTRL1) >> 8) & 0xff;
	udelay(1);
	out = (cur & ~mask) | (val & mask);

	writel(out, csi->regs + CSI_PHY_TEST_CTRL1);
	udelay(1);
	writel(ctrl0 | CSI_PHY_TESTCLK, csi->regs + CSI_PHY_TEST_CTRL0);
	udelay(1);
	writel(ctrl0 & ~CSI_PHY_TESTCLK, csi->regs + CSI_PHY_TEST_CTRL0);
	udelay(1);
}

static void ums512_csi_power_phy(struct sprd_csi *csi, int enable)
{
	u32 reg, val;

	switch (csi->index) {
	case 0:
		reg = UMS512_ANLG_PHY_G10_CSI_BIST_TEST;
		val = BIT(26);
		break;
	case 1:
		reg = UMS512_ANLG_PHY_G10_CSI_BIST_TEST;
		val = BIT(24);
		break;
	case 2:
		reg = UMS512_ANLG_PHY_G10_CSI_2L_BIST_TEST;
		val = BIT(26);
		break;
	default:
		return;
	}

	regmap_assign_bits(csi->camsys->anlg_phy_regs, reg, val, enable);
}

static void ums512_csi_setup_phy(struct sprd_csi *csi, int enable)
{
	u32 ctrl0, mask, val = 0;

	if (csi->index == 0 || csi->index == 1) {
		mask = 0x3f << (csi->index * 6);

		if (enable) {
			switch (csi->phy_id) {
			case CAMSYS_CSI_M_S:
				regmap_set_bits(csi->camsys->anlg_phy_regs,
						UMS512_ANLG_PHY_G10_CSI_2P2_CTRL,
						UMS512_ANLG_PHY_G10_CSI_2P2);
				val = 0x01;
				break;
			case CAMSYS_CSI_M:
				regmap_clear_bits(csi->camsys->anlg_phy_regs,
						  UMS512_ANLG_PHY_G10_CSI_2P2_CTRL,
						  UMS512_ANLG_PHY_G10_CSI_2P2);
				val = 0x21;
				break;
			case CAMSYS_CSI_S:
				regmap_clear_bits(csi->camsys->anlg_phy_regs,
						  UMS512_ANLG_PHY_G10_CSI_2P2_CTRL,
						  UMS512_ANLG_PHY_G10_CSI_2P2);
				val = 0x20;
				break;
			case CAMSYS_CSI_4LANE:
				val = 0x12;
				break;
			case CAMSYS_CSI_2LANE:
				val = 0x24;
				break;
			default:
				return;
			}
			val <<= csi->index * 6;
		}
	} else if (csi->index == 2) {
		mask = 0x7 << 12;

		if (enable) {
			switch (csi->phy_id) {
			case CAMSYS_CSI_2LANE:
				val = 4;
				break;
			case CAMSYS_CSI_M:
				val = 1;
				break;
			case CAMSYS_CSI_S:
				val = 0;
				break;
			default:
				return;
			}
			val <<= 12;
		}
	} else {
		return;
	}

	regmap_update_bits(csi->camsys->cam_ahb_regs,
			   UMS512_MM_AHB_CSI_PHY_SEL, mask, val);

	if (!enable)
		return;

	regmap_set_bits(csi->camsys->anlg_phy_regs,
			UMS512_ANLG_PHY_G10_CSI_BIST_TEST,
			UMS512_ANLG_PHY_G10_TESTCLR_M_EN |
			UMS512_ANLG_PHY_G10_TESTCLR_S_EN);

	writel(CSI_PHY_TESTCLR, csi->regs + CSI_PHY_TEST_CTRL0);
	udelay(2);
	writel(0, csi->regs + CSI_PHY_TEST_CTRL0);
	udelay(2);

	ctrl0 = readl(csi->regs + CSI_PHY_TEST_CTRL0);

	switch (csi->phy_id) {
	case CAMSYS_CSI_4LANE:
		writel(ctrl0 | CSI_PHY_REG_SEL, csi->regs + CSI_PHY_TEST_CTRL0);
		ums512_csi_phy_write_masked(csi, 0x60, 0x81, 0xff);
		ums512_csi_phy_write_masked(csi, 0x62, 0x81, 0xff);

		writel(ctrl0 & ~CSI_PHY_REG_SEL, csi->regs + CSI_PHY_TEST_CTRL0);
		ums512_csi_phy_write_masked(csi, 0x01, BIT(0) | BIT(1) | BIT(3),
					    BIT(0) | BIT(1) | BIT(3));
		ums512_csi_phy_write_masked(csi, 0x3d, BIT(7), BIT(7));
		ums512_csi_phy_write_masked(csi, 0x4d, BIT(7), BIT(7));
		ums512_csi_phy_write_masked(csi, 0x6d, BIT(7), BIT(7));
		ums512_csi_phy_write_masked(csi, 0xf1, 0xe4, 0xff);
		break;
	case CAMSYS_CSI_2LANE:
		writel(ctrl0 & ~CSI_PHY_REG_SEL, csi->regs + CSI_PHY_TEST_CTRL0);
		break;
	default:
		break;
	}
}

static void ums512_csi_connect_dcam(struct sprd_csi *csi, int enable)
{
	/* UMS512 routes CSI0->DCAM0 and CSI1->DCAM1 directly in hardware. */
}

static void ums512_axi_init(struct sprd_camsys *cs)
{
	u32 val;

	if (!cs->dcam_axi_regs)
		return;

	val = readl(cs->dcam_axi_regs + UMS512_DCAM_AXIM_CTRL);
	val &= ~(UMS512_DCAM_AXIM_STOP_MASK | UMS512_DCAM_AXIM_AQOS_MASK);
	val |= UMS512_DCAM_AXIM_AQOS_DEFAULT;
	writel(val, cs->dcam_axi_regs + UMS512_DCAM_AXIM_CTRL);
}

static const struct sprd_csi_hw_ops ums512_csi_ops = {
	.power_phy = ums512_csi_power_phy,
	.setup_phy = ums512_csi_setup_phy,
	.connect_dcam = ums512_csi_connect_dcam,
};

const struct sprd_camsys_hardware ums512_camsys_info = {
	.csi_ops = &ums512_csi_ops,
	.dcam_ops = &ums9230_dcam_ops,
	.axi_init = ums512_axi_init,
	.fixed_csi_dcam = true,
	.max_width = 4672,
	.max_height = 3504,
	.formats = ums9230_camsys_formats,
	.num_formats = SPRD_CAMSYS_NUM_FORMATS,
};
