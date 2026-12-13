// SPDX-License-Identifier: GPL-2.0-only
/*
 * Unisoc UMS512 Hardware DVFS CPUFreq driver
 *
 * Copyright (C) 2019 Unisoc Communications Inc.
 * Copyright (C) 2026 Simeon Huang <hzwhuang@gmail.com>
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/cpufreq.h>
#include <linux/cpumask.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/i2c.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_opp.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/topology.h>

/* AON APB registers */
#define AON_APB_DVFS_EB_REG		0x0004
#define AON_APB_DVFS_EB			BIT(7)

/* PMU APB registers */
#define PMU_DVFS_BLK_SD_REG		0x04fc
#define PMU_DVFS_BLK_CPU0		BIT(0)
#define PMU_DVFS_BLK_CPU1		BIT(1)

/* ANLG PHY G2 / G3 registers for MPLL tuning */
#define ANLG_G2_MPLL1_CTRL0		0x002c
#define ANLG_G2_MPLL1_RST		0x0044
#define ANLG_G3_MPLL0_CTRL0		0x008c
#define ANLG_G3_MPLL0_RST		0x0098
#define ANLG_G3_MPLL2_CTRL0		0x00c8
#define ANLG_G3_MPLL2_RST		0x00dc

#define MPLL_RST_MASK_G23_01		(BIT(4) | BIT(6) | BIT(7))
#define MPLL_RST_MASK_MPLL2		(BIT(3) | BIT(5) | BIT(6))
#define MPLL_ENTRY_MASK			GENMASK(14, 0)

/* TOP DVFS APB registers (0x322a0000) */
#define TOP_DVFS_CPU0_UP_DLY2		0x0050
#define TOP_DVFS_CPU0_UP_DLY1		0x0054
#define TOP_DVFS_CPU0_UP_DLY0		0x0058
#define TOP_DVFS_CPU0_DN_DLY2		0x005c
#define TOP_DVFS_CPU0_DN_DLY1		0x0060
#define TOP_DVFS_CPU0_DN_DLY0		0x0064
#define TOP_DVFS_CPU0_CTL		0x0068
#define TOP_DVFS_CPU0_EN_N		BIT(20)
#define TOP_DVFS_CPU0_JUDGE_SHIFT	1
#define TOP_DVFS_CPU0_JUDGE_MASK	GENMASK(3, 1)

#define TOP_DVFS_CPU1_UP_DLY2		0x007c
#define TOP_DVFS_CPU1_UP_DLY1		0x0080
#define TOP_DVFS_CPU1_UP_DLY0		0x0084
#define TOP_DVFS_CPU1_DN_DLY2		0x0088
#define TOP_DVFS_CPU1_DN_DLY1		0x008c
#define TOP_DVFS_CPU1_DN_DLY0		0x0090
#define TOP_DVFS_CPU1_CTL		0x0094
#define TOP_DVFS_CPU1_EN_N		BIT(0)

#define TOP_DVFS_CPU0_VOL_GRADE0	0x00f4
#define TOP_DVFS_CPU0_VOL_GRADE1	0x00f8
#define TOP_DVFS_CPU0_VOL_GRADE2	0x00fc
#define TOP_DVFS_CPU0_UP_DLY3		0x0110
#define TOP_DVFS_CPU0_DN_DLY3		0x0114
#define TOP_DVFS_CPU1_UP_DLY3		0x0118
#define TOP_DVFS_CPU1_DN_DLY3		0x011c
#define TOP_DVFS_CPU1_SUPPLY_SEL	0x0120
#define TOP_DVFS_CPU1_I2C_SEL		BIT(0)
#define TOP_DVFS_CPU1_I2C_GRADE0	0x012c
#define TOP_DVFS_CPU1_I2C_GRADE1	0x0130
#define TOP_DVFS_CPU1_JUDGE_REG		0x0138
#define TOP_DVFS_CPU1_JUDGE_SHIFT	15
#define TOP_DVFS_CPU1_JUDGE_MASK	GENMASK(17, 15)

#define TOP_DVFS_SUBSYS_TUNE_CTL	0x0150
#define TOP_DVFS_SUBSYS_CPU0_EN_N	BIT(6)
#define TOP_DVFS_SUBSYS_CPU1_EN_N	BIT(7)

#define TOP_DVFS_IDLE_VOL_REG		0x016c
#define TOP_DVFS_CPU0_IDLE_VOL_SHIFT	3
#define TOP_DVFS_CPU1_IDLE_VOL_SHIFT	0
#define TOP_DVFS_IDLE_VOL_MASK		(GENMASK(5, 3) | GENMASK(2, 0))

/* APCPU DVFS registers (0x322a8000) */
#define CPUDVFS_AUTO_TUNE_EN		0x0018
#define CPUDVFS_DFS_IDLE_DISABLE	0x001c
#define CPUDVFS_CPU0_VOL_SW		0x0020
#define CPUDVFS_CPU1_VOL_SW		0x0024
#define CPUDVFS_VOL_SW_SHIFT		4
#define CPUDVFS_VOL_SW_MASK		GENMASK(6, 4)

#define CPUDVFS_LIT_TBL_BASE		0x0060
#define CPUDVFS_BIG_TBL_BASE		0x00a0
#define CPUDVFS_SCU_TBL_BASE		0x0180
#define CPUDVFS_PERI_TBL_BASE		0x01f4
#define CPUDVFS_LIT_WORK_IDX		0x0214
#define CPUDVFS_BIG_WORK_IDX		0x0224
#define CPUDVFS_SCU_WORK_IDX		0x022c
#define CPUDVFS_MPLL0_CTL		0x0244
#define CPUDVFS_MPLL1_CTL		0x0258
#define CPUDVFS_MPLL2_CTL		0x026c
#define CPUDVFS_GIC_TBL_BASE		0x0280

#define CPUDVFS_DFS_IDLE_DIS_MASK	0x0fdf
#define CPUDVFS_SLAVE_AUTO_TUNE_MASK	(BIT(0) | BIT(1) | BIT(2))
#define CPUDVFS_WORK_IDX_MASK		GENMASK(3, 0)
#define CPUDVFS_MPLL_RELOCK_PD_EN	(BIT(0) | BIT(1))

#define UMS512_TRANSITION_LATENCY_NS	50000
#define UMS512_LIT_TRANSITION_DELAY_US	1000
#define UMS512_BIG_TRANSITION_DELAY_US	4000
#define UMS512_DEFAULT_MOD_CLK_KHZ	128000
#define UMS512_HW_I2C_WAIT_US		50

#define CPU0_PMIC_BASE_UV		0
#define CPU0_PMIC_STEP_UV		3125
#define CPU0_PMIC_SLEW_UV_US		9375
#define CPU0_PMIC_MARGIN_US		40

#define CPU1_PMIC_BASE_UV		600000
#define CPU1_PMIC_STEP_UV		10000
#define CPU1_PMIC_SLEW_UV_US		4000
#define CPU1_PMIC_MARGIN_US		20
/* Tab A8 SL6215DEV-3988 quirk: force FAN53555 PWM mode (bit 6 in VSEL0) */
#define FAN53555_VSEL_FORCE_PWM		BIT(6)

#define UMS512_MAX_VOLT_GRADES		7
#define UMS512_LIT_OPPS			10
#define UMS512_BIG_OPPS			6
#define UMS512_LIT_ROWS			11
#define UMS512_BIG_ROWS			7
#define UMS512_SCU_ROWS			10
#define UMS512_PERI_ROWS		6
#define UMS512_GIC_ROWS			6

struct ums512_opp {
	u32 freq_khz;
	u32 volt_uv;
};

struct ums512_mpll_entry {
	u8 icp;
	u8 postdiv;
	u16 n;
};

struct ums512_reg_field {
	u32 reg;
	u8 shift;
	u32 mask;
};

struct ums512_host_row {
	u8 sel;
	u8 div;
	u8 vol;
	u8 scu;
	u8 peri;
	u8 gic;
	u8 mpll;
};

struct ums512_scu_row {
	u8 sel;
	u8 div;
	u8 vol;
	u8 div_ace;
	u8 mpll;
};

struct ums512_slave_row {
	u8 sel;
	u8 div;
	u8 vol;
};

struct ums512_cpudvfs {
	struct device *dev;
	void __iomem *base;
	struct regmap *aon_apb;
	struct regmap *pmu_apb;
	struct regmap *top_dvfs;
	struct regmap *anlg_g2;
	struct regmap *anlg_g3;
	struct i2c_adapter *i2c_adap;
	struct clk *clk;
	u32 mod_clk_khz;

	const struct ums512_opp *opps[2];
	size_t n_opps[2];
	cpumask_t cluster_cpus[2];
	u8 lit_bin;
	u8 big_bin;

	raw_spinlock_t lit_lock;
	struct mutex big_lock;
};

static const struct ums512_opp t618_lit_bin1[UMS512_LIT_OPPS] = {
	{  614400,  750000 },
	{  768000,  750000 },
	{  962000,  750000 },
	{ 1144000,  750000 },
	{ 1228800,  750000 },
	{ 1482000,  825000 },
	{ 1536000,  840625 },
	{ 1716000,  903125 },
	{ 1820000,  940625 },
	{ 2002000, 1000000 },
};

static const struct ums512_opp t618_lit_bin2[UMS512_LIT_OPPS] = {
	{  614400,  756250 },
	{  768000,  756250 },
	{  962000,  756250 },
	{ 1144000,  756250 },
	{ 1228800,  787500 },
	{ 1482000,  875000 },
	{ 1536000,  890625 },
	{ 1716000,  953125 },
	{ 1820000,  990625 },
	{ 2002000, 1050000 },
};

static const struct ums512_opp t618_big_bin1[UMS512_BIG_OPPS] = {
	{ 1228800,  750000 },
	{ 1482000,  800000 },
	{ 1536000,  820000 },
	{ 1742000,  900000 },
	{ 1872000,  950000 },
	{ 2002000, 1000000 },
};

static const struct ums512_opp t618_big_bin2[UMS512_BIG_OPPS] = {
	{ 1228800,  750000 },
	{ 1482000,  850000 },
	{ 1536000,  870000 },
	{ 1742000,  950000 },
	{ 1872000, 1000000 },
	{ 2002000, 1050000 },
};

static const struct ums512_mpll_entry ums512_mpll0_tbl[] = {
	{ .icp = 5, .postdiv = 0, .n = 0x4d },
	{ .icp = 5, .postdiv = 0, .n = 0x4d },
	{ .icp = 5, .postdiv = 0, .n = 0x4d },
};

static const struct ums512_mpll_entry ums512_mpll1_tbl[] = {
	{ .icp = 4, .postdiv = 0, .n = 0x46 },
	{ .icp = 4, .postdiv = 0, .n = 0x48 },
	{ .icp = 5, .postdiv = 0, .n = 0x4d },
	{ .icp = 5, .postdiv = 0, .n = 0x4d },
	{ .icp = 5, .postdiv = 0, .n = 0x4d },
	{ .icp = 5, .postdiv = 0, .n = 0x4d },
};

static const struct ums512_mpll_entry ums512_mpll2_tbl[] = {
	{ .icp = 0, .postdiv = 0, .n = 0x27 },
	{ .icp = 0, .postdiv = 0, .n = 0x2b },
	{ .icp = 1, .postdiv = 0, .n = 0x2f },
	{ .icp = 1, .postdiv = 0, .n = 0x33 },
	{ .icp = 2, .postdiv = 0, .n = 0x36 },
};

static const struct ums512_host_row t618_lit_rows_bin1[UMS512_LIT_ROWS] = {
	{ 0, 0, 0, 0, 0, 0, 0 },
	{ 1, 1, 0, 1, 1, 1, 0 },
	{ 2, 1, 0, 2, 1, 1, 0 },
	{ 3, 0, 0, 2, 1, 1, 0 },
	{ 3, 0, 0, 3, 1, 1, 1 },
	{ 1, 0, 0, 4, 1, 1, 0 },
	{ 3, 0, 1, 5, 4, 4, 2 },
	{ 2, 0, 2, 6, 4, 4, 0 },
	{ 3, 0, 3, 7, 4, 5, 3 },
	{ 3, 0, 4, 8, 4, 5, 4 },
	{ 3, 0, 5, 9, 5, 5, 5 },
};

static const struct ums512_host_row t618_lit_rows_bin2[UMS512_LIT_ROWS] = {
	{ 0, 0, 0, 0, 0, 0, 0 },
	{ 1, 1, 0, 1, 1, 1, 0 },
	{ 2, 1, 0, 2, 1, 1, 0 },
	{ 3, 0, 0, 2, 1, 1, 0 },
	{ 3, 0, 0, 3, 1, 1, 1 },
	{ 1, 0, 1, 4, 1, 1, 0 },
	{ 3, 0, 2, 5, 4, 4, 2 },
	{ 2, 0, 3, 6, 4, 4, 0 },
	{ 3, 0, 4, 7, 4, 5, 3 },
	{ 3, 0, 5, 8, 4, 5, 4 },
	{ 3, 0, 6, 9, 5, 5, 5 },
};

static const struct ums512_host_row t618_big_rows[UMS512_BIG_ROWS] = {
	{ 0, 0, 0, 0, 0, 0, 0 },
	{ 1, 0, 0, 3, 1, 1, 0 },
	{ 3, 0, 1, 5, 4, 4, 0 },
	{ 2, 0, 2, 6, 4, 4, 0 },
	{ 3, 0, 3, 7, 4, 5, 1 },
	{ 3, 0, 4, 8, 4, 5, 3 },
	{ 3, 0, 5, 9, 5, 5, 4 },
};

static const struct ums512_scu_row t618_scu_rows_bin1[UMS512_SCU_ROWS] = {
	{ 0, 0, 0, 0, 0 },
	{ 3, 0, 0, 1, 0 },
	{ 3, 0, 0, 1, 1 },
	{ 1, 0, 0, 1, 0 },
	{ 3, 0, 0, 1, 2 },
	{ 3, 0, 1, 1, 3 },
	{ 3, 0, 2, 1, 4 },
	{ 3, 0, 3, 1, 5 },
	{ 3, 0, 4, 1, 6 },
	{ 3, 0, 5, 1, 7 },
};

static const struct ums512_scu_row t618_scu_rows_bin2[UMS512_SCU_ROWS] = {
	{ 0, 0, 0, 0, 0 },
	{ 3, 0, 0, 1, 0 },
	{ 3, 0, 0, 1, 1 },
	{ 1, 0, 0, 1, 0 },
	{ 3, 0, 1, 1, 2 },
	{ 3, 0, 2, 1, 3 },
	{ 3, 0, 3, 1, 4 },
	{ 3, 0, 4, 1, 5 },
	{ 3, 0, 5, 1, 6 },
	{ 3, 0, 6, 1, 7 },
};

static const struct ums512_slave_row t618_peri_rows_bin1[UMS512_PERI_ROWS] = {
	{ 0, 0, 0 },
	{ 1, 0, 0 },
	{ 2, 1, 1 },
	{ 3, 1, 1 },
	{ 2, 0, 1 },
	{ 3, 0, 5 },
};

static const struct ums512_slave_row t618_peri_rows_bin2[UMS512_PERI_ROWS] = {
	{ 0, 0, 0 },
	{ 1, 0, 0 },
	{ 2, 1, 2 },
	{ 3, 1, 2 },
	{ 2, 0, 2 },
	{ 3, 0, 6 },
};

static const struct ums512_slave_row t618_gic_rows_bin1[UMS512_GIC_ROWS] = {
	{ 0, 0, 0 },
	{ 1, 0, 0 },
	{ 2, 1, 1 },
	{ 3, 1, 1 },
	{ 2, 0, 1 },
	{ 3, 0, 1 },
};

static const struct ums512_slave_row t618_gic_rows_bin2[UMS512_GIC_ROWS] = {
	{ 0, 0, 0 },
	{ 1, 0, 0 },
	{ 2, 1, 2 },
	{ 3, 1, 2 },
	{ 2, 0, 2 },
	{ 3, 0, 2 },
};

static const struct ums512_reg_field cpu0_grade_fields[UMS512_MAX_VOLT_GRADES] = {
	{ TOP_DVFS_CPU0_VOL_GRADE0,  0, 0x1ff },
	{ TOP_DVFS_CPU0_VOL_GRADE0,  9, 0x1ff },
	{ TOP_DVFS_CPU0_VOL_GRADE0, 18, 0x1ff },
	{ TOP_DVFS_CPU0_VOL_GRADE1,  0, 0x1ff },
	{ TOP_DVFS_CPU0_VOL_GRADE1,  9, 0x1ff },
	{ TOP_DVFS_CPU0_VOL_GRADE1, 18, 0x1ff },
	{ TOP_DVFS_CPU0_VOL_GRADE2,  0, 0x1ff },
};

static const struct ums512_reg_field cpu1_grade_fields[UMS512_BIG_OPPS] = {
	{ TOP_DVFS_CPU1_I2C_GRADE0,  0, 0x7f },
	{ TOP_DVFS_CPU1_I2C_GRADE0,  7, 0x7f },
	{ TOP_DVFS_CPU1_I2C_GRADE0, 14, 0x7f },
	{ TOP_DVFS_CPU1_I2C_GRADE0, 21, 0x7f },
	{ TOP_DVFS_CPU1_I2C_GRADE1,  0, 0x7f },
	{ TOP_DVFS_CPU1_I2C_GRADE1,  7, 0x7f },
};

static const struct ums512_reg_field cpu0_up_dly_fields[UMS512_MAX_VOLT_GRADES] = {
	{ TOP_DVFS_CPU0_UP_DLY0,  0, 0xffff },
	{ TOP_DVFS_CPU0_UP_DLY0, 16, 0xffff },
	{ TOP_DVFS_CPU0_UP_DLY1,  0, 0xffff },
	{ TOP_DVFS_CPU0_UP_DLY1, 16, 0xffff },
	{ TOP_DVFS_CPU0_UP_DLY2,  0, 0xffff },
	{ TOP_DVFS_CPU0_UP_DLY2, 16, 0xffff },
	{ TOP_DVFS_CPU0_UP_DLY3,  0, 0xffff },
};

static const struct ums512_reg_field cpu0_dn_dly_fields[UMS512_MAX_VOLT_GRADES] = {
	{ TOP_DVFS_CPU0_DN_DLY0,  0, 0xffff },
	{ TOP_DVFS_CPU0_DN_DLY0, 16, 0xffff },
	{ TOP_DVFS_CPU0_DN_DLY1,  0, 0xffff },
	{ TOP_DVFS_CPU0_DN_DLY1, 16, 0xffff },
	{ TOP_DVFS_CPU0_DN_DLY2,  0, 0xffff },
	{ TOP_DVFS_CPU0_DN_DLY2, 16, 0xffff },
	{ TOP_DVFS_CPU0_DN_DLY3,  0, 0xffff },
};

static const struct ums512_reg_field cpu1_up_dly_fields[UMS512_MAX_VOLT_GRADES] = {
	{ TOP_DVFS_CPU1_UP_DLY0,  0, 0xffff },
	{ TOP_DVFS_CPU1_UP_DLY0, 16, 0xffff },
	{ TOP_DVFS_CPU1_UP_DLY1,  0, 0xffff },
	{ TOP_DVFS_CPU1_UP_DLY1, 16, 0xffff },
	{ TOP_DVFS_CPU1_UP_DLY2,  0, 0xffff },
	{ TOP_DVFS_CPU1_UP_DLY2, 16, 0xffff },
	{ TOP_DVFS_CPU1_UP_DLY3,  0, 0xffff },
};

static const struct ums512_reg_field cpu1_dn_dly_fields[UMS512_MAX_VOLT_GRADES] = {
	{ TOP_DVFS_CPU1_DN_DLY0,  0, 0xffff },
	{ TOP_DVFS_CPU1_DN_DLY0, 16, 0xffff },
	{ TOP_DVFS_CPU1_DN_DLY1,  0, 0xffff },
	{ TOP_DVFS_CPU1_DN_DLY1, 16, 0xffff },
	{ TOP_DVFS_CPU1_DN_DLY2,  0, 0xffff },
	{ TOP_DVFS_CPU1_DN_DLY2, 16, 0xffff },
	{ TOP_DVFS_CPU1_DN_DLY3,  0, 0xffff },
};

static struct ums512_cpudvfs *ums512_dvfs_dev;

static void ums512_cpudvfs_bits_update(struct ums512_cpudvfs *dvfs,
				       u32 reg, u32 mask, u32 val)
{
	u32 tmp = readl(dvfs->base + reg);

	tmp = (tmp & ~mask) | (val & mask);
	writel(tmp, dvfs->base + reg);
}

static int ums512_write_mpll_tbl(struct regmap *map, u32 base_reg,
				 const struct ums512_mpll_entry *tbl,
				 size_t count)
{
	size_t i;
	int ret;

	for (i = 0; i < count; i++) {
		u32 val = (tbl[i].icp & 0x7) |
			  ((tbl[i].postdiv & 0x1) << 3) |
			  ((tbl[i].n & 0x7ff) << 4);

		ret = regmap_update_bits(map, base_reg + i * 4,
					 MPLL_ENTRY_MASK, val);
		if (ret)
			return ret;
	}

	return 0;
}

static int ums512_init_mplls(struct ums512_cpudvfs *dvfs)
{
	int ret;

	ums512_cpudvfs_bits_update(dvfs, CPUDVFS_MPLL0_CTL,
				   CPUDVFS_MPLL_RELOCK_PD_EN,
				   CPUDVFS_MPLL_RELOCK_PD_EN);
	ums512_cpudvfs_bits_update(dvfs, CPUDVFS_MPLL1_CTL,
				   CPUDVFS_MPLL_RELOCK_PD_EN,
				   CPUDVFS_MPLL_RELOCK_PD_EN);
	ums512_cpudvfs_bits_update(dvfs, CPUDVFS_MPLL2_CTL,
				   CPUDVFS_MPLL_RELOCK_PD_EN,
				   CPUDVFS_MPLL_RELOCK_PD_EN);

	/* Hand MPLL POST_DIV/ICP/N tuning over to hardware DVFS */
	ret = regmap_update_bits(dvfs->anlg_g3, ANLG_G3_MPLL0_RST,
				 MPLL_RST_MASK_G23_01, 0);
	if (ret)
		return ret;

	ret = regmap_update_bits(dvfs->anlg_g2, ANLG_G2_MPLL1_RST,
				 MPLL_RST_MASK_G23_01, 0);
	if (ret)
		return ret;

	ret = regmap_update_bits(dvfs->anlg_g3, ANLG_G3_MPLL2_RST,
				 MPLL_RST_MASK_MPLL2, 0);
	if (ret)
		return ret;

	ret = ums512_write_mpll_tbl(dvfs->anlg_g3, ANLG_G3_MPLL0_CTRL0,
				    ums512_mpll0_tbl,
				    ARRAY_SIZE(ums512_mpll0_tbl));
	if (ret)
		return ret;

	ret = ums512_write_mpll_tbl(dvfs->anlg_g2, ANLG_G2_MPLL1_CTRL0,
				    ums512_mpll1_tbl,
				    ARRAY_SIZE(ums512_mpll1_tbl));
	if (ret)
		return ret;

	return ums512_write_mpll_tbl(dvfs->anlg_g3, ANLG_G3_MPLL2_CTRL0,
				     ums512_mpll2_tbl,
				     ARRAY_SIZE(ums512_mpll2_tbl));
}

static size_t ums512_collect_unique_grades(const struct ums512_opp *opps,
					   size_t n_opps, u32 *grades,
					   size_t max_grades)
{
	size_t i, count = 0;

	for (i = 0; i < n_opps; i++) {
		if (count == 0 || grades[count - 1] != opps[i].volt_uv) {
			if (count >= max_grades)
				break;
			grades[count++] = opps[i].volt_uv;
		}
	}

	return count;
}

static int ums512_write_dcdc_delays(struct regmap *map,
				    const struct ums512_reg_field *up_fields,
				    const struct ums512_reg_field *dn_fields,
				    size_t n_fields,
				    const u32 *grades, size_t n_grades,
				    u32 slew_rate_uv_us, u32 margin_us,
				    u32 mod_clk_khz)
{
	size_t i, j;
	int ret;

	for (i = 0; i < n_fields; i++) {
		size_t span = min(i + 1, n_grades - 1);
		u32 max_diff = 0;
		u64 cycles;
		u32 val;

		for (j = 0; j + span < n_grades; j++) {
			u32 diff = grades[j + span] - grades[j];

			if (diff > max_diff)
				max_diff = diff;
		}

		cycles = ((u64)(max_diff / slew_rate_uv_us + margin_us) *
			  mod_clk_khz) / 1000;
		val = min_t(u64, cycles, 0xffff);

		ret = regmap_update_bits(map, up_fields[i].reg,
					 up_fields[i].mask << up_fields[i].shift,
					 (val & up_fields[i].mask) << up_fields[i].shift);
		if (ret)
			return ret;

		ret = regmap_update_bits(map, dn_fields[i].reg,
					 dn_fields[i].mask << dn_fields[i].shift,
					 (val & dn_fields[i].mask) << dn_fields[i].shift);
		if (ret)
			return ret;
	}

	return 0;
}

static int ums512_init_dcdcs(struct ums512_cpudvfs *dvfs)
{
	u32 cpu0_grades[UMS512_MAX_VOLT_GRADES];
	u32 cpu1_grades[UMS512_BIG_OPPS];
	size_t n_cpu0, n_cpu1, i;
	int ret;

	n_cpu0 = ums512_collect_unique_grades(dvfs->opps[0], dvfs->n_opps[0],
					      cpu0_grades, ARRAY_SIZE(cpu0_grades));
	n_cpu1 = ums512_collect_unique_grades(dvfs->opps[1], dvfs->n_opps[1],
					      cpu1_grades, ARRAY_SIZE(cpu1_grades));
	if (!n_cpu0 || !n_cpu1)
		return -EINVAL;

	/* Select external I2C regulator (FAN53555) for DCDC_CPU1 */
	ret = regmap_update_bits(dvfs->top_dvfs, TOP_DVFS_CPU1_SUPPLY_SEL,
				 TOP_DVFS_CPU1_I2C_SEL, TOP_DVFS_CPU1_I2C_SEL);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(cpu0_grade_fields); i++) {
		u32 volt_uv = cpu0_grades[min(i, n_cpu0 - 1)];
		u32 code = DIV_ROUND_UP(volt_uv - CPU0_PMIC_BASE_UV,
					CPU0_PMIC_STEP_UV);

		ret = regmap_update_bits(dvfs->top_dvfs,
					 cpu0_grade_fields[i].reg,
					 cpu0_grade_fields[i].mask << cpu0_grade_fields[i].shift,
					 (code & cpu0_grade_fields[i].mask) << cpu0_grade_fields[i].shift);
		if (ret)
			return ret;
	}

	for (i = 0; i < ARRAY_SIZE(cpu1_grade_fields); i++) {
		u32 volt_uv = cpu1_grades[min(i, n_cpu1 - 1)];
		u32 code = DIV_ROUND_UP(volt_uv - CPU1_PMIC_BASE_UV,
					CPU1_PMIC_STEP_UV);

		code |= FAN53555_VSEL_FORCE_PWM;
		ret = regmap_update_bits(dvfs->top_dvfs,
					 cpu1_grade_fields[i].reg,
					 cpu1_grade_fields[i].mask << cpu1_grade_fields[i].shift,
					 (code & cpu1_grade_fields[i].mask) << cpu1_grade_fields[i].shift);
		if (ret)
			return ret;
	}

	/* Coordinate initial DCDC voltage state with HW DVFS controller */
	ret = regmap_update_bits(dvfs->top_dvfs, TOP_DVFS_CPU0_CTL,
				 TOP_DVFS_CPU0_JUDGE_MASK, 0);
	if (ret)
		return ret;
	ums512_cpudvfs_bits_update(dvfs, CPUDVFS_CPU0_VOL_SW,
				   CPUDVFS_VOL_SW_MASK,
				   6 << CPUDVFS_VOL_SW_SHIFT);

	ret = regmap_update_bits(dvfs->top_dvfs, TOP_DVFS_CPU1_JUDGE_REG,
				 TOP_DVFS_CPU1_JUDGE_MASK, 0);
	if (ret)
		return ret;
	ums512_cpudvfs_bits_update(dvfs, CPUDVFS_CPU1_VOL_SW,
				   CPUDVFS_VOL_SW_MASK,
				   5 << CPUDVFS_VOL_SW_SHIFT);

	ret = ums512_write_dcdc_delays(dvfs->top_dvfs,
				       cpu0_up_dly_fields, cpu0_dn_dly_fields,
				       ARRAY_SIZE(cpu0_up_dly_fields),
				       cpu0_grades, n_cpu0,
				       CPU0_PMIC_SLEW_UV_US, CPU0_PMIC_MARGIN_US,
				       dvfs->mod_clk_khz);
	if (ret)
		return ret;

	ret = ums512_write_dcdc_delays(dvfs->top_dvfs,
				       cpu1_up_dly_fields, cpu1_dn_dly_fields,
				       ARRAY_SIZE(cpu1_up_dly_fields),
				       cpu1_grades, n_cpu1,
				       CPU1_PMIC_SLEW_UV_US, CPU1_PMIC_MARGIN_US,
				       dvfs->mod_clk_khz);
	if (ret)
		return ret;

	/* Block DCDC power-down until DVFS finishes voltage transitions */
	ret = regmap_update_bits(dvfs->pmu_apb, PMU_DVFS_BLK_SD_REG,
				 PMU_DVFS_BLK_CPU0 | PMU_DVFS_BLK_CPU1,
				 PMU_DVFS_BLK_CPU0 | PMU_DVFS_BLK_CPU1);
	if (ret)
		return ret;

	/* Idle voltage must be max grade when DFS idle is disabled */
	return regmap_update_bits(dvfs->top_dvfs, TOP_DVFS_IDLE_VOL_REG,
				  TOP_DVFS_IDLE_VOL_MASK,
				  ((n_cpu0 - 1) << TOP_DVFS_CPU0_IDLE_VOL_SHIFT) |
				  ((n_cpu1 - 1) << TOP_DVFS_CPU1_IDLE_VOL_SHIFT));
}

static void ums512_write_map_tables(struct ums512_cpudvfs *dvfs)
{
	const struct ums512_host_row *lit_rows;
	const struct ums512_scu_row *scu_rows;
	const struct ums512_slave_row *peri_rows, *gic_rows;
	size_t i;

	if (dvfs->lit_bin == 1) {
		lit_rows = t618_lit_rows_bin1;
		scu_rows = t618_scu_rows_bin1;
		peri_rows = t618_peri_rows_bin1;
		gic_rows = t618_gic_rows_bin1;
	} else {
		lit_rows = t618_lit_rows_bin2;
		scu_rows = t618_scu_rows_bin2;
		peri_rows = t618_peri_rows_bin2;
		gic_rows = t618_gic_rows_bin2;
	}

	for (i = 0; i < UMS512_LIT_ROWS; i++) {
		u32 val = (lit_rows[i].sel & 0x3) |
			  ((lit_rows[i].div & 0x7) << 2) |
			  ((lit_rows[i].scu & 0xf) << 5) |
			  ((lit_rows[i].peri & 0x7) << 9) |
			  ((lit_rows[i].mpll & 0x7) << 12) |
			  ((lit_rows[i].vol & 0x7) << 15) |
			  ((lit_rows[i].gic & 0x7) << 18);

		writel(val, dvfs->base + CPUDVFS_LIT_TBL_BASE + i * 4);
	}

	for (i = 0; i < UMS512_BIG_ROWS; i++) {
		const struct ums512_host_row *r = &t618_big_rows[i];
		u32 val = (r->sel & 0x3) |
			  ((r->div & 0x7) << 2) |
			  ((r->scu & 0xf) << 5) |
			  ((r->peri & 0x7) << 9) |
			  ((r->mpll & 0x7) << 12) |
			  ((r->vol & 0x7) << 15) |
			  ((r->gic & 0x7) << 21);

		writel(val, dvfs->base + CPUDVFS_BIG_TBL_BASE + i * 4);
	}

	for (i = 0; i < UMS512_SCU_ROWS; i++) {
		u32 val = (scu_rows[i].sel & 0x3) |
			  ((scu_rows[i].div & 0x7) << 2) |
			  ((scu_rows[i].div_ace & 0x7) << 5) |
			  ((scu_rows[i].mpll & 0x7) << 8) |
			  ((scu_rows[i].vol & 0x7) << 11);

		writel(val, dvfs->base + CPUDVFS_SCU_TBL_BASE + i * 4);
	}

	for (i = 0; i < UMS512_PERI_ROWS; i++) {
		u32 val = (peri_rows[i].sel & 0x3) |
			  ((peri_rows[i].div & 0x7) << 2) |
			  ((peri_rows[i].vol & 0x7) << 5);

		writel(val, dvfs->base + CPUDVFS_PERI_TBL_BASE + i * 4);
	}

	for (i = 0; i < UMS512_GIC_ROWS; i++) {
		u32 val = (gic_rows[i].sel & 0x3) |
			  ((gic_rows[i].div & 0x7) << 2) |
			  ((gic_rows[i].vol & 0x7) << 5);

		writel(val, dvfs->base + CPUDVFS_GIC_TBL_BASE + i * 4);
	}
}

static int ums512_hw_dvfs_init(struct ums512_cpudvfs *dvfs)
{
	int ret;

	ret = regmap_update_bits(dvfs->aon_apb, AON_APB_DVFS_EB_REG,
				 AON_APB_DVFS_EB, AON_APB_DVFS_EB);
	if (ret)
		return ret;

	ret = ums512_init_mplls(dvfs);
	if (ret)
		return ret;

	ret = ums512_init_dcdcs(dvfs);
	if (ret)
		return ret;

	ums512_cpudvfs_bits_update(dvfs, CPUDVFS_DFS_IDLE_DISABLE,
				   CPUDVFS_DFS_IDLE_DIS_MASK,
				   CPUDVFS_DFS_IDLE_DIS_MASK);

	ums512_write_map_tables(dvfs);

	/* Seed initial valid HW work indices before enabling auto-tuning */
	ums512_cpudvfs_bits_update(dvfs, CPUDVFS_LIT_WORK_IDX,
				   CPUDVFS_WORK_IDX_MASK, 2);
	ums512_cpudvfs_bits_update(dvfs, CPUDVFS_BIG_WORK_IDX,
				   CPUDVFS_WORK_IDX_MASK, 1);
	ums512_cpudvfs_bits_update(dvfs, CPUDVFS_SCU_WORK_IDX,
				   CPUDVFS_WORK_IDX_MASK, 3);

	/* Enable slave clusters (periph, scu, gic) */
	ums512_cpudvfs_bits_update(dvfs, CPUDVFS_AUTO_TUNE_EN,
				   CPUDVFS_SLAVE_AUTO_TUNE_MASK,
				   CPUDVFS_SLAVE_AUTO_TUNE_MASK);

	return 0;
}

static int ums512_enable_cluster_dvfs(struct ums512_cpudvfs *dvfs, int cluster)
{
	int ret;

	/* TOPDVFS host DCDC/subsys enable bits are active-low */
	if (cluster == 0) {
		ret = regmap_update_bits(dvfs->top_dvfs, TOP_DVFS_CPU0_CTL,
					 TOP_DVFS_CPU0_EN_N, 0);
		if (ret)
			return ret;

		return regmap_update_bits(dvfs->top_dvfs,
					  TOP_DVFS_SUBSYS_TUNE_CTL,
					  TOP_DVFS_SUBSYS_CPU0_EN_N, 0);
	}

	ret = regmap_update_bits(dvfs->top_dvfs, TOP_DVFS_CPU1_CTL,
				 TOP_DVFS_CPU1_EN_N, 0);
	if (ret)
		return ret;

	return regmap_update_bits(dvfs->top_dvfs, TOP_DVFS_SUBSYS_TUNE_CTL,
				  TOP_DVFS_SUBSYS_CPU1_EN_N, 0);
}

static unsigned int ums512_cpufreq_get(unsigned int cpu)
{
	struct ums512_cpudvfs *dvfs = ums512_dvfs_dev;
	int cluster = topology_cluster_id(cpu);
	u32 reg, hw_idx;

	if (!dvfs || cluster < 0 || cluster > 1)
		return 0;

	reg = cluster ? CPUDVFS_BIG_WORK_IDX : CPUDVFS_LIT_WORK_IDX;
	hw_idx = readl(dvfs->base + reg) & CPUDVFS_WORK_IDX_MASK;

	if (hw_idx < 1 || hw_idx > dvfs->n_opps[cluster])
		return 0;

	return dvfs->opps[cluster][hw_idx - 1].freq_khz;
}

static int ums512_cpufreq_target_index(struct cpufreq_policy *policy,
				       unsigned int index)
{
	struct ums512_cpudvfs *dvfs = ums512_dvfs_dev;
	int cluster = topology_cluster_id(policy->cpu);
	u32 hw_idx = index + 1;
	unsigned long flags;
	bool lock_i2c;

	if (!dvfs || cluster < 0 || cluster > 1)
		return -EINVAL;

	if (index >= dvfs->n_opps[cluster])
		return -EINVAL;

	if (cluster == 0) {
		raw_spin_lock_irqsave(&dvfs->lit_lock, flags);
		ums512_cpudvfs_bits_update(dvfs, CPUDVFS_LIT_WORK_IDX,
					   CPUDVFS_WORK_IDX_MASK, hw_idx);
		raw_spin_unlock_irqrestore(&dvfs->lit_lock, flags);
		return 0;
	}

	lock_i2c = (dvfs->i2c_adap != NULL);

	mutex_lock(&dvfs->big_lock);

	if (lock_i2c)
		i2c_lock_bus(dvfs->i2c_adap, I2C_LOCK_ROOT_ADAPTER);

	ums512_cpudvfs_bits_update(dvfs, CPUDVFS_BIG_WORK_IDX,
				   CPUDVFS_WORK_IDX_MASK, hw_idx);

	if (lock_i2c) {
		udelay(UMS512_HW_I2C_WAIT_US);
		i2c_unlock_bus(dvfs->i2c_adap, I2C_LOCK_ROOT_ADAPTER);
	}

	mutex_unlock(&dvfs->big_lock);

	return 0;
}

static unsigned int ums512_cpufreq_fast_switch(struct cpufreq_policy *policy,
					       unsigned int target_freq)
{
	struct ums512_cpudvfs *dvfs = policy->driver_data;
	int index;
	unsigned long flags;

	index = cpufreq_table_find_index_l(policy, target_freq, false);
	if (!dvfs || index < 0 || index >= dvfs->n_opps[0])
		return 0;

	raw_spin_lock_irqsave(&dvfs->lit_lock, flags);
	ums512_cpudvfs_bits_update(dvfs, CPUDVFS_LIT_WORK_IDX,
				   CPUDVFS_WORK_IDX_MASK, index + 1);
	raw_spin_unlock_irqrestore(&dvfs->lit_lock, flags);

	return policy->freq_table[index].frequency;
}

static int ums512_cpufreq_init(struct cpufreq_policy *policy)
{
	struct ums512_cpudvfs *dvfs = ums512_dvfs_dev;
	int cluster = topology_cluster_id(policy->cpu);
	struct cpufreq_frequency_table *freq_table;
	struct device *cpu_dev;
	size_t i;
	int ret;

	if (!dvfs || cluster < 0 || cluster > 1)
		return -ENODEV;

	cpu_dev = get_cpu_device(policy->cpu);
	if (!cpu_dev)
		return -ENODEV;

	if (!cpumask_empty(&dvfs->cluster_cpus[cluster]))
		cpumask_copy(policy->cpus, &dvfs->cluster_cpus[cluster]);
	else
		cpumask_copy(policy->cpus, topology_cluster_cpumask(policy->cpu));

	for (i = 0; i < dvfs->n_opps[cluster]; i++) {
		ret = dev_pm_opp_add(cpu_dev,
				     (unsigned long)dvfs->opps[cluster][i].freq_khz * 1000UL,
				     dvfs->opps[cluster][i].volt_uv);
		if (ret) {
			dev_err(cpu_dev, "failed to add OPP %u kHz: %d\n",
				dvfs->opps[cluster][i].freq_khz, ret);
			goto err_remove_opp;
		}
	}

	ret = dev_pm_opp_set_sharing_cpus(cpu_dev, policy->cpus);
	if (ret)
		goto err_remove_opp;

	ret = dev_pm_opp_init_cpufreq_table(cpu_dev, &freq_table);
	if (ret)
		goto err_remove_opp;

	policy->freq_table = freq_table;
	policy->cpuinfo.transition_latency = UMS512_TRANSITION_LATENCY_NS;
	policy->transition_delay_us = cluster ? UMS512_BIG_TRANSITION_DELAY_US :
						UMS512_LIT_TRANSITION_DELAY_US;
	policy->suspend_freq = freq_table[0].frequency;
	policy->dvfs_possible_from_any_cpu = true;
	policy->fast_switch_possible = (cluster == 0);
	policy->driver_data = dvfs;

	ret = ums512_enable_cluster_dvfs(dvfs, cluster);
	if (ret)
		goto err_free_table;

	return 0;

err_free_table:
	dev_pm_opp_free_cpufreq_table(cpu_dev, &policy->freq_table);
err_remove_opp:
	dev_pm_opp_remove_all_dynamic(cpu_dev);
	return ret;
}

static void ums512_cpufreq_exit(struct cpufreq_policy *policy)
{
	struct device *cpu_dev = get_cpu_device(policy->cpu);

	if (!cpu_dev)
		return;

	dev_pm_opp_free_cpufreq_table(cpu_dev, &policy->freq_table);
	dev_pm_opp_remove_all_dynamic(cpu_dev);
}

static int ums512_cpufreq_online(struct cpufreq_policy *policy)
{
	return 0;
}

static int ums512_cpufreq_offline(struct cpufreq_policy *policy)
{
	return 0;
}

static struct cpufreq_driver ums512_cpufreq_driver = {
	.name		= "sprd-ums512",
	.flags		= CPUFREQ_HAVE_GOVERNOR_PER_POLICY |
			  CPUFREQ_NEED_INITIAL_FREQ_CHECK |
			  CPUFREQ_IS_COOLING_DEV,
	.init		= ums512_cpufreq_init,
	.exit		= ums512_cpufreq_exit,
	.online		= ums512_cpufreq_online,
	.offline	= ums512_cpufreq_offline,
	.verify		= cpufreq_generic_frequency_table_verify,
	.target_index	= ums512_cpufreq_target_index,
	.fast_switch	= ums512_cpufreq_fast_switch,
	.get		= ums512_cpufreq_get,
	.register_em	= cpufreq_register_em_with_opp,
	.suspend	= cpufreq_generic_suspend,
};

static void ums512_put_i2c_adap(void *data)
{
	i2c_put_adapter(data);
}

static void ums512_clk_disable(void *data)
{
	clk_disable_unprepare(data);
}

static int ums512_resolve_cpu1_i2c(struct ums512_cpudvfs *dvfs)
{
	struct device_node *reg_np, *bus_np;
	struct regulator *cpu1_reg;

	/* Ensure external FAN53555 regulator is probed and configured first */
	cpu1_reg = devm_regulator_get(dvfs->dev, "cpu1");
	if (IS_ERR(cpu1_reg))
		return PTR_ERR(cpu1_reg);

	reg_np = of_parse_phandle(dvfs->dev->of_node, "cpu1-supply", 0);
	if (!reg_np)
		return 0;

	bus_np = of_get_parent(reg_np);
	of_node_put(reg_np);
	if (!bus_np)
		return -ENODEV;

	dvfs->i2c_adap = of_find_i2c_adapter_by_node(bus_np);
	of_node_put(bus_np);
	if (!dvfs->i2c_adap)
		return -EPROBE_DEFER;

	return devm_add_action_or_reset(dvfs->dev, ums512_put_i2c_adap,
					dvfs->i2c_adap);
}

static int ums512_select_sku_and_bins(struct ums512_cpudvfs *dvfs)
{
	struct device_node *hw_np;
	const char *efuse_sku = NULL;
	u8 val = 0;
	int ret;

	hw_np = of_find_node_by_path("/hwfeature/auto");
	if (hw_np) {
		ret = of_property_read_string(hw_np, "efuse", &efuse_sku);
		of_node_put(hw_np);
		if (!ret && strcmp(efuse_sku, "T618")) {
			dev_err(dvfs->dev,
				"unsupported UMS512 efuse SKU '%s' (expected T618)\n",
				efuse_sku);
			return -ENODEV;
		}
	}

	ret = nvmem_cell_read_u8(dvfs->dev, "cluster0", &val);
	if (ret)
		return ret;
	dvfs->lit_bin = val & 0x7;

	ret = nvmem_cell_read_u8(dvfs->dev, "cluster1", &val);
	if (ret)
		return ret;
	dvfs->big_bin = val & 0x7;

	/*
	 * Bin 1 uses lower-voltage tables; Bin 2 (default fallback if 0 or
	 * out of range) uses the conservative higher-voltage T618 tables.
	 */
	if (dvfs->lit_bin == 1) {
		dvfs->opps[0] = t618_lit_bin1;
		dvfs->n_opps[0] = ARRAY_SIZE(t618_lit_bin1);
	} else {
		dvfs->opps[0] = t618_lit_bin2;
		dvfs->n_opps[0] = ARRAY_SIZE(t618_lit_bin2);
	}

	if (dvfs->big_bin == 1) {
		dvfs->opps[1] = t618_big_bin1;
		dvfs->n_opps[1] = ARRAY_SIZE(t618_big_bin1);
	} else {
		dvfs->opps[1] = t618_big_bin2;
		dvfs->n_opps[1] = ARRAY_SIZE(t618_big_bin2);
	}

	dev_info(dvfs->dev,
		 "T618 HW DVFS bins: cluster0=%u cluster1=%u (sku=%s)\n",
		 dvfs->lit_bin, dvfs->big_bin,
		 efuse_sku ? efuse_sku : "default");

	return 0;
}

static int ums512_cpudvfs_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ums512_cpudvfs *dvfs;
	struct clk *clk;
	unsigned int cpu;
	int ret;

	dvfs = devm_kzalloc(dev, sizeof(*dvfs), GFP_KERNEL);
	if (!dvfs)
		return -ENOMEM;

	dvfs->dev = dev;
	raw_spin_lock_init(&dvfs->lit_lock);
	mutex_init(&dvfs->big_lock);

	dvfs->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dvfs->base))
		return PTR_ERR(dvfs->base);

	dvfs->aon_apb = syscon_regmap_lookup_by_phandle(dev->of_node,
							"sprd,syscon-aon-apb");
	if (IS_ERR(dvfs->aon_apb))
		return dev_err_probe(dev, PTR_ERR(dvfs->aon_apb),
				     "failed to get aon-apb syscon\n");

	dvfs->pmu_apb = syscon_regmap_lookup_by_phandle(dev->of_node,
							"sprd,syscon-pmu-apb");
	if (IS_ERR(dvfs->pmu_apb))
		return dev_err_probe(dev, PTR_ERR(dvfs->pmu_apb),
				     "failed to get pmu-apb syscon\n");

	dvfs->top_dvfs = syscon_regmap_lookup_by_phandle(dev->of_node,
							 "sprd,syscon-top-dvfs");
	if (IS_ERR(dvfs->top_dvfs))
		return dev_err_probe(dev, PTR_ERR(dvfs->top_dvfs),
				     "failed to get top-dvfs syscon\n");

	dvfs->anlg_g2 = syscon_regmap_lookup_by_phandle(dev->of_node,
							"sprd,syscon-anlg-g2");
	if (IS_ERR(dvfs->anlg_g2))
		return dev_err_probe(dev, PTR_ERR(dvfs->anlg_g2),
				     "failed to get anlg-g2 syscon\n");

	dvfs->anlg_g3 = syscon_regmap_lookup_by_phandle(dev->of_node,
							"sprd,syscon-anlg-g3");
	if (IS_ERR(dvfs->anlg_g3))
		return dev_err_probe(dev, PTR_ERR(dvfs->anlg_g3),
				     "failed to get anlg-g3 syscon\n");

	clk = devm_clk_get(dev, "top-dvfs");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk),
				     "failed to get top-dvfs clock\n");

	ret = clk_prepare_enable(clk);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to enable top-dvfs clock\n");

	ret = devm_add_action_or_reset(dev, ums512_clk_disable, clk);
	if (ret)
		return ret;

	dvfs->clk = clk;
	dvfs->mod_clk_khz = clk_get_rate(clk) / 1000;
	if (!dvfs->mod_clk_khz)
		dvfs->mod_clk_khz = UMS512_DEFAULT_MOD_CLK_KHZ;

	ret = ums512_resolve_cpu1_i2c(dvfs);
	if (ret)
		return dev_err_probe(dev, ret,
				     "waiting for FAN53555 / AON I2C\n");

	ret = ums512_select_sku_and_bins(dvfs);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to resolve eFuse SKU/bins\n");

	ret = ums512_hw_dvfs_init(dvfs);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to initialize HW DVFS registers\n");

	for_each_possible_cpu(cpu) {
		int cluster = topology_cluster_id(cpu);

		if (cluster >= 0 && cluster <= 1)
			cpumask_set_cpu(cpu, &dvfs->cluster_cpus[cluster]);
	}

	ums512_dvfs_dev = dvfs;
	platform_set_drvdata(pdev, dvfs);

	ret = cpufreq_register_driver(&ums512_cpufreq_driver);
	if (ret) {
		ums512_dvfs_dev = NULL;
		return dev_err_probe(dev, ret,
				     "failed to register cpufreq driver\n");
	}

	return 0;
}

static void ums512_cpudvfs_remove(struct platform_device *pdev)
{
	cpufreq_unregister_driver(&ums512_cpufreq_driver);
	ums512_dvfs_dev = NULL;
}

static int ums512_cpudvfs_suspend(struct device *dev)
{
	struct ums512_cpudvfs *dvfs = dev_get_drvdata(dev);

	clk_disable_unprepare(dvfs->clk);
	return 0;
}

static int ums512_cpudvfs_resume(struct device *dev)
{
	struct ums512_cpudvfs *dvfs = dev_get_drvdata(dev);
	int ret;

	ret = clk_prepare_enable(dvfs->clk);
	if (ret) {
		dev_err(dev, "failed to re-enable top-dvfs clock: %d\n", ret);
		return ret;
	}

	return 0;
}

static int ums512_cpudvfs_resume_noirq(struct device *dev)
{
	struct ums512_cpudvfs *dvfs = dev_get_drvdata(dev);

	/* Re-assert DFS idle disable bits after AP_SYS deep sleep */
	ums512_cpudvfs_bits_update(dvfs, CPUDVFS_DFS_IDLE_DISABLE,
				   CPUDVFS_DFS_IDLE_DIS_MASK,
				   CPUDVFS_DFS_IDLE_DIS_MASK);
	return 0;
}

static const struct dev_pm_ops ums512_cpudvfs_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(ums512_cpudvfs_suspend, ums512_cpudvfs_resume)
	NOIRQ_SYSTEM_SLEEP_PM_OPS(NULL, ums512_cpudvfs_resume_noirq)
};

static const struct of_device_id ums512_cpudvfs_of_match[] = {
	{ .compatible = "sprd,ums512-cpudvfs" },
	{ }
};
MODULE_DEVICE_TABLE(of, ums512_cpudvfs_of_match);

static struct platform_driver ums512_cpudvfs_driver = {
	.probe = ums512_cpudvfs_probe,
	.remove = ums512_cpudvfs_remove,
	.driver = {
		.name = "sprd-ums512-cpudvfs",
		.pm = pm_sleep_ptr(&ums512_cpudvfs_pm_ops),
		.of_match_table = ums512_cpudvfs_of_match,
	},
};
module_platform_driver(ums512_cpudvfs_driver);

MODULE_DESCRIPTION("Unisoc UMS512 Hardware DVFS CPUFreq driver");
MODULE_LICENSE("GPL");
