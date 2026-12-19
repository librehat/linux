// SPDX-License-Identifier: GPL-2.0
/*
 * Charger driver for SGM4154x
 *
 * Copyright (c) 2026 Rockchip Electronics Co., Ltd.
 *
 * Author: Xu Shengfei <xsf@rock-chips.com>
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/pm.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/types.h>

#define SGM4154X_MANUFACTURER			"SGMICRO"
#define SGM4154X_NAME				"sgm41542"

#define SGM4154X_CHRG_CTRL_0			0x00
#define SGM4154X_HIZ_EN				BIT(7)
#define SGM4154X_IINDPM_I_MASK			GENMASK(4, 0)
#define SGM4154X_IINDPM_I_MIN_UA		100000
#define SGM4154X_IINDPM_I_MAX_UA		3800000
#define SGM4154X_IINDPM_STEP_UA			100000
#define SGM4154X_IINDPM_DEF_UA			2400000

#define SGM4154X_CHRG_CTRL_1			0x01
#define SGM4154X_WDT_RST			BIT(6)
#define SGM4154X_OTG_EN				BIT(5)
#define SGM4154X_CHRG_EN			BIT(4)

#define SGM4154X_CHRG_CTRL_2			0x02
#define SGM4154X_BOOST_LIM			BIT(7)
#define SGM4154X_ICHRG_CUR_MASK			GENMASK(5, 0)
#define SGM4154X_ICHRG_I_STEP_UA		60000
#define SGM4154X_ICHRG_I_MIN_UA			0
#define SGM4154X_ICHRG_I_MAX_UA			3780000
#define SGM4154X_ICHRG_I_DEF_UA			2040000

#define SGM4154X_CHRG_CTRL_3			0x03
#define SGM4154X_PRECHRG_CUR_MASK		GENMASK(7, 4)
#define SGM4154X_PRECHRG_CURRENT_STEP_UA	60000
#define SGM4154X_PRECHRG_I_MIN_UA		60000
#define SGM4154X_PRECHRG_I_MAX_UA		780000
#define SGM4154X_PRECHRG_I_DEF_UA		180000
#define SGM4154X_TERMCHRG_CUR_MASK		GENMASK(3, 0)
#define SGM4154X_TERMCHRG_CURRENT_STEP_UA	60000
#define SGM4154X_TERMCHRG_I_MIN_UA		60000
#define SGM4154X_TERMCHRG_I_MAX_UA		960000
#define SGM4154X_TERMCHRG_I_DEF_UA		180000

#define SGM4154X_CHRG_CTRL_4			0x04
#define SGM4154X_VREG_V_MASK			GENMASK(7, 3)
#define SGM4154X_VREG_V_MAX_UV			4624000
#define SGM4154X_VREG_V_MIN_UV			3856000
#define SGM4154X_VREG_V_DEF_UV			4208000
#define SGM4154X_VREG_V_STEP_UV			32000
#define SGM4154X_VRECHARGE			BIT(0)
#define SGM4154X_VRECHRG_STEP_UV		100000
#define SGM4154X_VRECHRG_OFFSET_UV		100000

#define SGM4154X_CHRG_CTRL_5			0x05
#define SGM4154X_TERM_EN			BIT(7)
#define SGM4154X_WDT_TIMER_MASK			GENMASK(5, 4)

#define SGM4154X_CHRG_CTRL_6			0x06
#define SGM4154X_VAC_OVP_MASK			GENMASK(7, 6)
#define SGM4154X_OVP_14V			(BIT(7) | BIT(6))
#define SGM4154X_OVP_10_5V			BIT(7)
#define SGM4154X_OVP_6_5V			BIT(6)
#define SGM4154X_OVP_5_5V			0
#define SGM4154X_OVP_DEFAULT			SGM4154X_OVP_14V
#define SGM4154X_BOOSTV				GENMASK(5, 4)
#define SGM4154X_VINDPM_V_MASK			GENMASK(3, 0)
#define SGM4154X_VINDPM_V_MIN_UV		3900000
#define SGM4154X_VINDPM_V_MAX_UV		12000000
#define SGM4154X_VINDPM_STEP_UV			100000
#define SGM4154X_VINDPM_DEF_UV			4500000

#define SGM4154X_CHRG_CTRL_7			0x07

#define SGM4154X_CHRG_STAT		0x08
#define SGM4154X_VBUS_STAT_MASK		GENMASK(7, 5)
#define SGM4154X_OTG_MODE		(BIT(7) | BIT(6) | BIT(5))
#define SGM4154X_NON_STANDARD		(BIT(7) | BIT(6))
#define SGM4154X_UNKNOWN		(BIT(7) | BIT(5))
#define SGM4154X_USB_DCP		(BIT(6) | BIT(5))
#define SGM4154X_USB_CDP		BIT(6)
#define SGM4154X_USB_SDP		BIT(5)
#define SGM4154X_NOT_CHRGING		0
#define SGM4154X_CHG_STAT_MASK		GENMASK(4, 3)
#define SGM4154X_TERM_CHRG		(BIT(4) | BIT(3))
#define SGM4154X_FAST_CHRG		BIT(4)
#define SGM4154X_PRECHRG		BIT(3)
#define SGM4154X_PG_STAT		BIT(2)
#define SGM4154X_THERM_STAT		BIT(1)
#define SGM4154X_VSYS_STAT		BIT(0)

#define SGM4154X_CHRG_FAULT		0x09
#define SGM4154X_CHRG_FAULT_MASK	GENMASK(7, 3)
#define SGM4154X_CHRG_FAULT_WDT		BIT(7)
#define SGM4154X_CHRG_FAULT_BOOST	BIT(6)
#define SGM4154X_CHRG_FAULT_CHRG_MASK	GENMASK(5, 4)
#define SGM4154X_CHRG_FAULT_INPUT	BIT(4)
#define SGM4154X_CHRG_FAULT_THERMAL	BIT(5)
#define SGM4154X_CHRG_FAULT_TIMER	(BIT(5) | BIT(4))
#define SGM4154X_CHRG_FAULT_BAT_OVP	BIT(3)
#define SGM4154X_TEMP_MASK		GENMASK(2, 0)
#define SGM4154X_TEMP_HOT		(BIT(2) | BIT(1))
#define SGM4154X_TEMP_COLD		(BIT(2) | BIT(0))
#define SGM4154X_TEMP_COOL		(BIT(1) | BIT(0))
#define SGM4154X_TEMP_WARM		BIT(1)
#define SGM4154X_TEMP_NORMAL		BIT(0)

#define SGM4154X_CHRG_CTRL_A		0x0a
#define SGM4154X_VBUS_GOOD		BIT(7)
#define SGM4154X_VINDPM_INT_MASK	BIT(1)
#define SGM4154X_IINDPM_INT_MASK	BIT(0)

#define SGM4154X_CHRG_CTRL_B		0x0b
#define SGM4154X_PN_ID			(BIT(6) | BIT(5) | BIT(3))
#define SGM4154X_PN_MASK		GENMASK(6, 3)

#define SGM4154X_CHRG_CTRL_C		0x0c

#define SGM4154X_CHRG_CTRL_D		0x0d
#define SGM4154X_JEITA_EN		BIT(0)

#define SGM4154X_INPUT_DET		0x0e
#define SGM4154X_DPDM_ONGOING		BIT(7)

#define SGM4154X_CHRG_CTRL_F		0x0f
#define SGM4154X_VINDPM_OS_MASK	 GENMASK(1, 0)

#define SGM4154X_DEFAULT_INPUT_CUR	(500 * 1000)

#define SGM4154X_POLL_INTERVAL_MS	15000
#define SGM4154X_SETTLE_POLL_MS		500
#define SGM4154X_SETTLE_MAX_RETRIES	4
#define SGM4154X_5V_ICHG_MAX_UA		2000000
#define SGM4154X_RP_DEF_FALLBACK_UA	1500000
#define SGM4154X_HV_VBUS_THRESH_UV	7500000
#define SGM4154X_HV_VINDPM_DROP_UV	700000
#define SGM4154X_SUSPEND_ICHG_MAX_UA	1500000
#define SGM4154X_SUSPEND_HV_IINDPM_UA	1000000
#define SGM4154X_SUSPEND_LV_IINDPM_UA	1500000
#define SGM4154X_UNKNOWN_TEMP_ICHG_UA	1500000
#define SGM4154X_UNKNOWN_TEMP_HV_ILIM_UA 1000000

/* Software JEITA thresholds in tenths of degC with 3 degC hysteresis */
#define SGM4154X_TEMP_VALID_MIN_DC	(-300)
#define SGM4154X_TEMP_VALID_MAX_DC	850
#define SGM4154X_TEMP_COLD_ENTER_DC	0
#define SGM4154X_TEMP_COLD_EXIT_DC	30
#define SGM4154X_TEMP_VCOOL_ENTER_DC	50
#define SGM4154X_TEMP_VCOOL_EXIT_DC	80
#define SGM4154X_TEMP_COOL_ENTER_DC	120
#define SGM4154X_TEMP_COOL_EXIT_DC	150
#define SGM4154X_TEMP_WARM_ENTER_DC	450
#define SGM4154X_TEMP_WARM_EXIT_DC	420
#define SGM4154X_TEMP_HOT_ENTER_DC	500
#define SGM4154X_TEMP_HOT_EXIT_DC	470

#define SGM4154X_JEITA_VCOOL_ICHG_UA	540000
#define SGM4154X_JEITA_COOL_ICHG_UA	1500000
#define SGM4154X_JEITA_WARM_ICHG_UA	1500000
#define SGM4154X_JEITA_DERATE_VREG_UV	4208000

enum sgm4154x_jeita_zone {
	SGM4154X_JEITA_UNKNOWN = 0,
	SGM4154X_JEITA_COLD,
	SGM4154X_JEITA_VERY_COOL,
	SGM4154X_JEITA_COOL,
	SGM4154X_JEITA_NORMAL,
	SGM4154X_JEITA_WARM,
	SGM4154X_JEITA_HOT,
};

struct sgm4154x_init_data {
	int ilim;	/* input current limit */
	int vlim;	/* minimum system voltage limit */
	int iterm;	/* termination current */
	int iprechg;	/* precharge current */
	int max_ichg;	/* maximum charge current */
	int max_vreg;	/* maximum charge voltage */
};

struct sgm4154x_state {
	bool vsys_stat;
	bool therm_stat;
	bool online;
	u8 chrg_stat;
	bool chrg_en;
	bool vbus_gd;
	u8 chrg_type;
	u8 health;
	u8 chrg_fault;
	u8 ntc_fault;
};

struct sgm4154x_device {
	struct device *dev;
	struct power_supply *charger;
	struct regmap *regmap;
	struct sgm4154x_init_data init_data;
	struct sgm4154x_state state;
	struct regulator_dev *otg_rdev;
	struct mutex lock;
	bool watchdog_enable;
	struct workqueue_struct *sgm_monitor_wq;
	struct delayed_work sgm_delay_work;
	struct delayed_work policy_work;
	struct notifier_block psy_nb;
	spinlock_t psy_name_lock;
	char tcpm_psy_name[64];
	char bat_psy_name[64];
	enum sgm4154x_jeita_zone jeita_zone;
	bool suspended;
	bool user_chg_disable;
	int user_ilim;
	int user_ichg;
	int user_vreg;
	int active_ilim_cap;
	int active_ichg_cap;
	int active_vreg_cap;
	int last_src_uv;
	int last_ilim;
	int last_ichg;
	bool reported_online;
	bool reported_vbus_gd;
	u8 reported_chrg_stat;
	u8 reported_faults;
	u8 settle_retries;
};

enum SGM4154X_VINDPM_OS {
	VINDPM_OS_3900MV,
	VINDPM_OS_5900MV,
	VINDPM_OS_7500MV,
	VINDPM_OS_10500MV,
};

enum sgm4154x_wdt_values {
	SGM4154X_WDT_TIMER_DISABLE = 0,
	SGM4154X_WDT_TIMER_40S = 1,
	SGM4154X_WDT_TIMER_80S = 2,
	SGM4154X_WDT_TIMER_160S = 3,
};

static int sgm4154x_set_term_curr(struct sgm4154x_device *sgm, int cur_ua)
{
	int reg_val;
	int ret;

	cur_ua = clamp(cur_ua, SGM4154X_TERMCHRG_I_MIN_UA, SGM4154X_TERMCHRG_I_MAX_UA);
	reg_val = (cur_ua - SGM4154X_TERMCHRG_I_MIN_UA) / SGM4154X_TERMCHRG_CURRENT_STEP_UA;

	ret = regmap_update_bits(sgm->regmap,
				 SGM4154X_CHRG_CTRL_3,
				 SGM4154X_TERMCHRG_CUR_MASK,
				 reg_val);
	if (ret)
		dev_err(sgm->dev, "set term current error!\n");

	return ret;
}

static int sgm4154x_set_prechrg_curr(struct sgm4154x_device *sgm, int cur_ua)
{
	int reg_val;
	int ret;

	cur_ua = clamp(cur_ua, SGM4154X_PRECHRG_I_MIN_UA, SGM4154X_PRECHRG_I_MAX_UA);
	reg_val = (cur_ua - SGM4154X_PRECHRG_I_MIN_UA) / SGM4154X_PRECHRG_CURRENT_STEP_UA;

	reg_val = FIELD_PREP(SGM4154X_PRECHRG_CUR_MASK, reg_val);
	ret = regmap_update_bits(sgm->regmap,
				 SGM4154X_CHRG_CTRL_3,
				 SGM4154X_PRECHRG_CUR_MASK,
				 reg_val);
	if (ret)
		dev_err(sgm->dev, "set precharge current error!\n");

	return ret;
}

static int sgm4154x_set_ichrg_curr(struct sgm4154x_device *sgm, int cur_ua)
{
	int reg_val;
	int ret;

	cur_ua = clamp(cur_ua, SGM4154X_ICHRG_I_MIN_UA, sgm->init_data.max_ichg);
	reg_val = cur_ua / SGM4154X_ICHRG_I_STEP_UA;

	ret = regmap_update_bits(sgm->regmap,
				 SGM4154X_CHRG_CTRL_2,
				 SGM4154X_ICHRG_CUR_MASK,
				 reg_val);
	if (ret)
		dev_err(sgm->dev, "set icharge current error!\n");

	return ret;
}

static int sgm4154x_get_ichrg_curr(struct sgm4154x_device *sgm)
{
	u32 reg;
	int ret, val;

	ret = regmap_read(sgm->regmap, SGM4154X_CHRG_CTRL_2, &reg);
	if (ret) {
		dev_err(sgm->dev, "get charge current error!\n");
		return ret;
	}

	val = FIELD_GET(SGM4154X_ICHRG_CUR_MASK, reg);

	return val * SGM4154X_ICHRG_I_STEP_UA;
}

static int sgm4154x_set_chrg_volt(struct sgm4154x_device *sgm, int chrg_volt)
{
	int reg_val;
	int ret;

	/*
	 * Note that the value of 0x01111 represents a "special value"
	 * corresponding to 4352000uV instead of the expected 4336000uV,
	 * per the datasheet. All other values are as expected. So not
	 * only do we need to clamp between max and min values, but
	 * also clamp anything below 4352000uv to 4304000uv to prevent
	 * overcharging.
	 */
	chrg_volt = clamp(chrg_volt, SGM4154X_VREG_V_MIN_UV, sgm->init_data.max_vreg);
	if (chrg_volt < 4352000)
		chrg_volt = clamp(chrg_volt, SGM4154X_VREG_V_MIN_UV, 4304000);
	reg_val = (chrg_volt - SGM4154X_VREG_V_MIN_UV) / SGM4154X_VREG_V_STEP_UV;
	reg_val = FIELD_PREP(SGM4154X_VREG_V_MASK, reg_val);
	ret = regmap_update_bits(sgm->regmap,
				 SGM4154X_CHRG_CTRL_4,
				 SGM4154X_VREG_V_MASK,
				 reg_val);
	if (ret)
		dev_err(sgm->dev, "set charge voltage error!\n");

	return ret;
}

static int sgm4154x_get_chrg_volt(struct sgm4154x_device *sgm)
{
	u32 reg;
	int ret, val;

	ret = regmap_read(sgm->regmap, SGM4154X_CHRG_CTRL_4, &reg);
	if (ret) {
		dev_err(sgm->dev, "get charge voltage error!\n");
		return ret;
	}

	val = FIELD_GET(SGM4154X_VREG_V_MASK, reg);

	/*
	 * 0x01111 is a special value meaning 4352000uV, all other
	 * values are as expected based on the offset and step values.
	 */
	if (val == 0x0f)
		return 4352000;

	return val * SGM4154X_VREG_V_STEP_UV + SGM4154X_VREG_V_MIN_UV;
}

static int sgm4154x_set_input_volt_lim(struct sgm4154x_device *sgm,
				       unsigned int vindpm)
{
	enum SGM4154X_VINDPM_OS os_val;
	unsigned int offset;
	u8 reg_val;
	int ret;


	if (vindpm < SGM4154X_VINDPM_V_MIN_UV ||
	    vindpm > SGM4154X_VINDPM_V_MAX_UV) {
		dev_err(sgm->dev, "input voltage limit %u outside range\n", vindpm);
		return -EINVAL;
	}

	/*
	 * Supported ranges per the datasheet are as follows:
	 * 3.9v - 5.4v with a 3.9v offset
	 * 5.9v - 7.4v with a 5.9v offset
	 * 7.5v - 9.0v with a 7.5v offset
	 * 10.5v - 12.0v with a 10.5v offset
	 * Step size is a constant 100mv
	 */
	if (vindpm < 5900000) {
		offset = 3900000;
		vindpm = clamp(vindpm, offset, 5400000);
		os_val = VINDPM_OS_3900MV;
	} else if (vindpm < 7500000) {
		offset = 5900000;
		vindpm = clamp(vindpm, offset, 7400000);
		os_val = VINDPM_OS_5900MV;
	} else if (vindpm < 10500000) {
		offset = 7500000;
		vindpm = clamp(vindpm, offset, 9000000);
		os_val = VINDPM_OS_7500MV;
	} else {
		offset = 10500000;
		vindpm = clamp(vindpm, offset, 12000000);
		os_val = VINDPM_OS_10500MV;
	}

	ret = regmap_update_bits(sgm->regmap,
				 SGM4154X_CHRG_CTRL_F,
				 SGM4154X_VINDPM_OS_MASK,
				 os_val);
	if (ret) {
		dev_err(sgm->dev, "set vin dpm error!\n");
		return ret;
	}

	reg_val = (vindpm - offset) / SGM4154X_VINDPM_STEP_UV;

	ret = regmap_update_bits(sgm->regmap, SGM4154X_CHRG_CTRL_6,
				 SGM4154X_VINDPM_V_MASK, reg_val);
	if (ret)
		dev_err(sgm->dev, "input voltage error!\n");

	return ret;
}

static int sgm4154x_get_input_volt_lim_locked(struct sgm4154x_device *sgm)
{
	u32 reg_f, reg_6;
	unsigned int offset;
	int ret;

	ret = regmap_read(sgm->regmap, SGM4154X_CHRG_CTRL_F, &reg_f);
	if (ret)
		return ret;

	ret = regmap_read(sgm->regmap, SGM4154X_CHRG_CTRL_6, &reg_6);
	if (ret)
		return ret;

	switch (FIELD_GET(SGM4154X_VINDPM_OS_MASK, reg_f)) {
	case VINDPM_OS_3900MV:
		offset = 3900000;
		break;
	case VINDPM_OS_5900MV:
		offset = 5900000;
		break;
	case VINDPM_OS_7500MV:
		offset = 7500000;
		break;
	case VINDPM_OS_10500MV:
	default:
		offset = 10500000;
		break;
	}

	return offset + FIELD_GET(SGM4154X_VINDPM_V_MASK, reg_6) *
		SGM4154X_VINDPM_STEP_UV;
}

static int sgm4154x_get_input_volt_lim(struct sgm4154x_device *sgm)
{
	guard(mutex)(&sgm->lock);

	return sgm4154x_get_input_volt_lim_locked(sgm);
}

static int sgm4154x_set_input_curr_lim(struct sgm4154x_device *sgm, int iindpm)
{
	int reg_val;
	int ret;

	if (iindpm < SGM4154X_IINDPM_I_MIN_UA)
		return -EINVAL;

	/*
	 * Protect against a timing-issue edge case if a sysfs write occurs in the middle
	 * of a probe (very unlikely).
	 */
	if (sgm->init_data.ilim < SGM4154X_IINDPM_I_MIN_UA)
		return -EINVAL;

	/*
	 * Per the datasheet, values between 100000uA and 3100000uA work
	 * as expected with the register defined as having a step of
	 * 100000 and a min/max of 100000 (0x00) through 3100000 (0x1e).
	 * The register value of 0x1f however corresponds to 3800000uA not
	 * 3200000uA as one would expect.
	 */
	if ((iindpm > SGM4154X_IINDPM_I_MAX_UA) || (iindpm > sgm->init_data.ilim))
		iindpm = min(SGM4154X_IINDPM_I_MAX_UA, sgm->init_data.ilim);

	if (iindpm > 3100000 && iindpm < SGM4154X_IINDPM_I_MAX_UA)
		iindpm = 3100000;

	if (iindpm == SGM4154X_IINDPM_I_MAX_UA)
		reg_val = 0x1f;
	else
		reg_val = (iindpm - SGM4154X_IINDPM_I_MIN_UA) / SGM4154X_IINDPM_STEP_UA;

	ret = regmap_update_bits(sgm->regmap,
				 SGM4154X_CHRG_CTRL_0,
				 SGM4154X_IINDPM_I_MASK,
				 reg_val);
	if (ret)
		dev_err(sgm->dev, "set input current limit error!\n");

	return ret;
}

static int sgm4154x_get_input_curr_lim(struct sgm4154x_device *sgm)
{
	int ret;
	int ilim;

	ret = regmap_read(sgm->regmap, SGM4154X_CHRG_CTRL_0, &ilim);
	if (ret) {
		dev_err(sgm->dev, "get input current limit error!\n");
		return ret;
	}

	ilim &= SGM4154X_IINDPM_I_MASK;

	/* Max value is not 3200000uA as expected but is 3800000uA */
	if (ilim == SGM4154X_IINDPM_I_MASK)
		return SGM4154X_IINDPM_I_MAX_UA;

	ilim = ilim * SGM4154X_IINDPM_STEP_UA + SGM4154X_IINDPM_I_MIN_UA;

	return ilim;
}

static int sgm4154x_watchdog_timer_reset(struct sgm4154x_device *sgm)
{
	int ret;

	ret = regmap_update_bits(sgm->regmap,
				 SGM4154X_CHRG_CTRL_1,
				 SGM4154X_WDT_RST,
				 SGM4154X_WDT_RST);

	if (ret)
		dev_err(sgm->dev, "set watchdog timer error!\n");

	return ret;
}

static int sgm4154x_set_watchdog_timer(struct sgm4154x_device *sgm, u8 time)
{
	int ret;

	if (time > SGM4154X_WDT_TIMER_160S)
		return -EINVAL;

	time = FIELD_PREP(SGM4154X_WDT_TIMER_MASK, time);
	ret = regmap_update_bits(sgm->regmap,
				 SGM4154X_CHRG_CTRL_5,
				 SGM4154X_WDT_TIMER_MASK,
				 time);

	if (ret) {
		dev_err(sgm->dev, "set watchdog timer error!\n");
		return ret;
	}

	if (time) {
		if (!sgm->watchdog_enable)
			queue_delayed_work(sgm->sgm_monitor_wq,
					   &sgm->sgm_delay_work,
					   msecs_to_jiffies(1000 * 5));
		sgm->watchdog_enable = true;
	} else {
		sgm->watchdog_enable = false;
		sgm4154x_watchdog_timer_reset(sgm);
	}

	return ret;
}

static int sgm4154x_enable_charger(struct sgm4154x_device *sgm)
{
	int ret;

	ret = regmap_update_bits(sgm->regmap,
				 SGM4154X_CHRG_CTRL_1,
				 SGM4154X_CHRG_EN,
				 SGM4154X_CHRG_EN);
	if (ret)
		dev_err(sgm->dev, "enable charger error!\n");

	return ret;
}

static int sgm4154x_disable_charger(struct sgm4154x_device *sgm)
{
	int ret;

	ret = regmap_update_bits(sgm->regmap,
				 SGM4154X_CHRG_CTRL_1,
				 SGM4154X_CHRG_EN,
				 0);
	if (ret)
		dev_err(sgm->dev, "disable charger error!\n");

	return ret;
}

static bool sgm4154x_is_otg_enabled(struct sgm4154x_device *sgm)
{
	u32 reg;
	int ret;

	ret = regmap_read(sgm->regmap, SGM4154X_CHRG_CTRL_1, &reg);
	if (ret)
		return false;

	return !!(reg & SGM4154X_OTG_EN);
}

static const char *sgm4154x_jeita_zone_name(enum sgm4154x_jeita_zone zone)
{
	switch (zone) {
	case SGM4154X_JEITA_COLD:
		return "cold";
	case SGM4154X_JEITA_VERY_COOL:
		return "very-cool";
	case SGM4154X_JEITA_COOL:
		return "cool";
	case SGM4154X_JEITA_NORMAL:
		return "normal";
	case SGM4154X_JEITA_WARM:
		return "warm";
	case SGM4154X_JEITA_HOT:
		return "hot";
	case SGM4154X_JEITA_UNKNOWN:
	default:
		return "unknown";
	}
}

static enum sgm4154x_jeita_zone sgm4154x_eval_jeita_zone(enum sgm4154x_jeita_zone prev,
							 int temp_deci_c)
{
	if (temp_deci_c < SGM4154X_TEMP_VALID_MIN_DC ||
	    temp_deci_c > SGM4154X_TEMP_VALID_MAX_DC)
		return SGM4154X_JEITA_UNKNOWN;

	if (temp_deci_c < SGM4154X_TEMP_COLD_ENTER_DC ||
	    (prev == SGM4154X_JEITA_COLD && temp_deci_c < SGM4154X_TEMP_COLD_EXIT_DC))
		return SGM4154X_JEITA_COLD;

	if (temp_deci_c >= SGM4154X_TEMP_HOT_ENTER_DC ||
	    (prev == SGM4154X_JEITA_HOT && temp_deci_c > SGM4154X_TEMP_HOT_EXIT_DC))
		return SGM4154X_JEITA_HOT;

	if (temp_deci_c >= SGM4154X_TEMP_WARM_ENTER_DC ||
	    ((prev == SGM4154X_JEITA_WARM || prev == SGM4154X_JEITA_HOT) &&
	     temp_deci_c > SGM4154X_TEMP_WARM_EXIT_DC))
		return SGM4154X_JEITA_WARM;

	if (temp_deci_c < SGM4154X_TEMP_VCOOL_ENTER_DC ||
	    ((prev == SGM4154X_JEITA_VERY_COOL || prev == SGM4154X_JEITA_COLD) &&
	     temp_deci_c < SGM4154X_TEMP_VCOOL_EXIT_DC))
		return SGM4154X_JEITA_VERY_COOL;

	if (temp_deci_c < SGM4154X_TEMP_COOL_ENTER_DC ||
	    ((prev == SGM4154X_JEITA_COOL || prev == SGM4154X_JEITA_VERY_COOL ||
	      prev == SGM4154X_JEITA_COLD) &&
	     temp_deci_c < SGM4154X_TEMP_COOL_EXIT_DC))
		return SGM4154X_JEITA_COOL;

	return SGM4154X_JEITA_NORMAL;
}

static int sgm4154x_get_health(enum sgm4154x_jeita_zone zone,
			       const struct sgm4154x_state *state)
{
	u8 chg_fault = state->chrg_fault & SGM4154X_CHRG_FAULT_CHRG_MASK;

	if (state->chrg_fault & SGM4154X_CHRG_FAULT_BAT_OVP)
		return POWER_SUPPLY_HEALTH_OVERVOLTAGE;

	switch (chg_fault) {
	case SGM4154X_CHRG_FAULT_TIMER:
		return POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE;
	case SGM4154X_CHRG_FAULT_THERMAL:
		return POWER_SUPPLY_HEALTH_OVERHEAT;
	case SGM4154X_CHRG_FAULT_INPUT:
		return POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	default:
		break;
	}

	switch (zone) {
	case SGM4154X_JEITA_HOT:
		return POWER_SUPPLY_HEALTH_OVERHEAT;
	case SGM4154X_JEITA_WARM:
		return POWER_SUPPLY_HEALTH_WARM;
	case SGM4154X_JEITA_COLD:
		return POWER_SUPPLY_HEALTH_COLD;
	case SGM4154X_JEITA_VERY_COOL:
	case SGM4154X_JEITA_COOL:
		return POWER_SUPPLY_HEALTH_COOL;
	case SGM4154X_JEITA_NORMAL:
	case SGM4154X_JEITA_UNKNOWN:
	default:
		return POWER_SUPPLY_HEALTH_GOOD;
	}
}

static int sgm4154x_bc12_ilim(struct sgm4154x_device *sgm, u8 chrg_type)
{
	switch (chrg_type) {
	case SGM4154X_USB_SDP:
		return SGM4154X_DEFAULT_INPUT_CUR;
	case SGM4154X_USB_CDP:
		return 1500000;
	case SGM4154X_USB_DCP:
	case SGM4154X_NON_STANDARD:
		return min(sgm->init_data.ilim, 2000000);
	default:
		return min(sgm->init_data.ilim, SGM4154X_RP_DEF_FALLBACK_UA);
	}
}

static int sgm4154x_set_vac_ovp(struct sgm4154x_device *sgm)
{
	int reg_val;
	int ret;

	reg_val = SGM4154X_OVP_DEFAULT & SGM4154X_VAC_OVP_MASK;

	ret = regmap_update_bits(sgm->regmap,
				 SGM4154X_CHRG_CTRL_6,
				 SGM4154X_VAC_OVP_MASK,
				 reg_val);
	if (ret)
		dev_err(sgm->dev, "set vac ovp error!\n");

	return ret;
}

static int sgm4154x_set_recharge_volt_ua(struct sgm4154x_device *sgm, int recharge_volt)
{
	int reg_val;
	int ret;

	reg_val = (recharge_volt - SGM4154X_VRECHRG_OFFSET_UV) / SGM4154X_VRECHRG_STEP_UV;

	ret = regmap_update_bits(sgm->regmap,
				 SGM4154X_CHRG_CTRL_4,
				 SGM4154X_VRECHARGE,
				 reg_val);
	if (ret)
		dev_err(sgm->dev, "set recharger error!\n");

	return ret;
}

static int sgm4154x_get_state(struct sgm4154x_device *sgm,
			      struct sgm4154x_state *state)
{
	unsigned int reg;
	int ret;

	ret = regmap_read(sgm->regmap, SGM4154X_CHRG_STAT, &reg);
	if (ret) {
		dev_err(sgm->dev, "read SGM4154X_CHRG_STAT fail\n");
		return ret;
	}
	state->chrg_type = reg & SGM4154X_VBUS_STAT_MASK;
	state->chrg_stat = reg & SGM4154X_CHG_STAT_MASK;
	state->online = !!(reg & SGM4154X_PG_STAT);
	state->therm_stat = !!(reg & SGM4154X_THERM_STAT);
	state->vsys_stat = !!(reg & SGM4154X_VSYS_STAT);

	ret = regmap_read(sgm->regmap, SGM4154X_CHRG_FAULT, &reg);
	if (ret) {
		dev_err(sgm->dev, "read SGM4154X_CHRG_FAULT fail\n");
		return ret;
	}
	state->chrg_fault = reg;
	state->ntc_fault = reg & SGM4154X_TEMP_MASK;
	state->health = state->ntc_fault;

	ret = regmap_read(sgm->regmap, SGM4154X_CHRG_CTRL_A, &reg);
	if (ret) {
		dev_err(sgm->dev, "read SGM4154X_CHRG_CTRL_A fail\n");
		return ret;
	}
	state->vbus_gd = !!(reg & SGM4154X_VBUS_GOOD);

	return ret;
}

static int sgm4154x_property_is_writeable(struct power_supply *psy,
					  enum power_supply_property prop)
{
	switch (prop) {
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
	case POWER_SUPPLY_PROP_ONLINE:
		return true;
	default:
		return false;
	}
}

static int sgm4154x_charger_set_property(struct power_supply *psy,
					 enum power_supply_property prop,
					 const union power_supply_propval *val)
{
	struct sgm4154x_device *sgm = power_supply_get_drvdata(psy);
	int ret = -EINVAL;

	guard(mutex)(&sgm->lock);

	switch (prop) {
	case POWER_SUPPLY_PROP_ONLINE:
		if (val->intval) {
			sgm->user_chg_disable = false;
			if (sgm->jeita_zone == SGM4154X_JEITA_COLD ||
			    sgm->jeita_zone == SGM4154X_JEITA_HOT) {
				sgm4154x_set_watchdog_timer(sgm, SGM4154X_WDT_TIMER_DISABLE);
				sgm4154x_disable_charger(sgm);
				ret = -EPERM;
				break;
			}
			ret = sgm4154x_enable_charger(sgm);
			if (!sgm->watchdog_enable)
				sgm4154x_set_watchdog_timer(sgm, SGM4154X_WDT_TIMER_40S);
		} else {
			sgm->user_chg_disable = true;
			sgm4154x_set_watchdog_timer(sgm, SGM4154X_WDT_TIMER_DISABLE);
			ret = sgm4154x_disable_charger(sgm);
		}
		break;

	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		if (val->intval < SGM4154X_IINDPM_I_MIN_UA)
			return -EINVAL;
		sgm->user_ilim = min(val->intval, sgm->init_data.ilim);
		ret = sgm4154x_set_input_curr_lim(sgm,
						  min(sgm->user_ilim,
						      sgm->active_ilim_cap));
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		if (val->intval < 0)
			return -EINVAL;
		sgm->user_ichg = min(val->intval, sgm->init_data.max_ichg);
		ret = sgm4154x_set_ichrg_curr(sgm,
					      min(sgm->user_ichg,
						  sgm->active_ichg_cap));
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		if (val->intval < SGM4154X_VREG_V_MIN_UV)
			return -EINVAL;
		sgm->user_vreg = min(val->intval, sgm->init_data.max_vreg);
		ret = sgm4154x_set_chrg_volt(sgm,
					     min(sgm->user_vreg,
						 sgm->active_vreg_cap));
		break;

	default:
		return -EINVAL;
	}

	if (!sgm->suspended)
		mod_delayed_work(sgm->sgm_monitor_wq, &sgm->policy_work, 0);

	return ret;
}

static int sgm4154x_charger_get_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 union power_supply_propval *val)
{
	struct sgm4154x_device *sgm = power_supply_get_drvdata(psy);
	enum sgm4154x_jeita_zone zone;
	struct sgm4154x_state state;
	int ret;

	scoped_guard(mutex, &sgm->lock) {
		ret = sgm4154x_get_state(sgm, &state);
		if (ret) {
			dev_err(sgm->dev, "get state error!\n");
			return ret;
		}
		sgm->state = state;
		zone = sgm->jeita_zone;
	}

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		if (!state.chrg_type || (state.chrg_type == SGM4154X_OTG_MODE))
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		else if (!state.chrg_stat)
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		else if (state.chrg_stat == SGM4154X_TERM_CHRG)
			val->intval = POWER_SUPPLY_STATUS_FULL;
		else
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = sgm4154x_get_health(zone, &state);
		break;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		switch (state.chrg_stat) {
		case SGM4154X_PRECHRG:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
			break;
		case SGM4154X_FAST_CHRG:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_FAST;
			break;
		case SGM4154X_TERM_CHRG:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
			break;
		case SGM4154X_NOT_CHRGING:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_NONE;
			break;
		default:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_UNKNOWN;
		}
		break;
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = SGM4154X_MANUFACTURER;
		break;

	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = SGM4154X_NAME;
		break;

	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = state.online;
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = state.vbus_gd;
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		val->intval = sgm4154x_get_chrg_volt(sgm);
		if (val->intval < 0)
			return -EINVAL;
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		val->intval = sgm4154x_get_ichrg_curr(sgm);
		if (val->intval < 0)
			return -EINVAL;
		break;
	case POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT:
		val->intval = sgm4154x_get_input_volt_lim(sgm);
		if (val->intval < 0)
			return val->intval;
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		val->intval = sgm4154x_get_input_curr_lim(sgm);
		if (val->intval < 0)
			return  -EINVAL;
		break;
	default:
		return -EINVAL;
	}

	return ret;
}

static bool sgm4154x_is_bat_supplicant(struct sgm4154x_device *sgm,
				      struct power_supply *psy)
{
	size_t i;

	if (!psy || !psy->desc || psy->desc->type != POWER_SUPPLY_TYPE_BATTERY)
		return false;

	if (psy == sgm->charger)
		return false;

	if (psy->num_supplies == 0 || !psy->supplied_from)
		return true;

	if (!sgm->charger || !sgm->charger->desc || !sgm->charger->desc->name)
		return false;

	for (i = 0; i < psy->num_supplies; i++) {
		if (psy->supplied_from[i] &&
		    !strcmp(psy->supplied_from[i], sgm->charger->desc->name))
			return true;
	}

	return false;
}

static int sgm4154x_find_psy_cb(struct power_supply *psy, void *data)
{
	struct sgm4154x_device *sgm = data;

	if (!psy->desc || !psy->desc->name)
		return 0;

	scoped_guard(spinlock_irqsave, &sgm->psy_name_lock) {
		if (!sgm->tcpm_psy_name[0] &&
		    strstarts(psy->desc->name, "tcpm-source-psy-")) {
			strscpy(sgm->tcpm_psy_name, psy->desc->name,
				sizeof(sgm->tcpm_psy_name));
		} else if (!sgm->bat_psy_name[0] &&
			   sgm4154x_is_bat_supplicant(sgm, psy)) {
			strscpy(sgm->bat_psy_name, psy->desc->name,
				sizeof(sgm->bat_psy_name));
		}
	}

	return 0;
}

static int sgm4154x_psy_notifier(struct notifier_block *nb,
				 unsigned long evt, void *data)
{
	struct sgm4154x_device *sgm =
		container_of(nb, struct sgm4154x_device, psy_nb);
	struct power_supply *psy = data;
	bool kick = false;

	if (evt != PSY_EVENT_PROP_CHANGED || !psy || !psy->desc ||
	    !psy->desc->name)
		return NOTIFY_OK;

	if (strstarts(psy->desc->name, "tcpm-source-psy-")) {
		scoped_guard(spinlock_irqsave, &sgm->psy_name_lock) {
			strscpy(sgm->tcpm_psy_name, psy->desc->name,
				sizeof(sgm->tcpm_psy_name));
		}
		kick = true;
	} else if (sgm4154x_is_bat_supplicant(sgm, psy)) {
		scoped_guard(spinlock_irqsave, &sgm->psy_name_lock) {
			if (!sgm->bat_psy_name[0]) {
				strscpy(sgm->bat_psy_name, psy->desc->name,
					sizeof(sgm->bat_psy_name));
				kick = true;
			}
		}
	}

	if (kick)
		mod_delayed_work(sgm->sgm_monitor_wq, &sgm->policy_work, 0);

	return NOTIFY_OK;
}

static void sgm4154x_unreg_psy_notifier(void *data)
{
	struct sgm4154x_device *sgm = data;

	power_supply_unreg_notifier(&sgm->psy_nb);
}

static void sgm4154x_policy_work(struct work_struct *work)
{
	struct sgm4154x_device *sgm =
		container_of(work, struct sgm4154x_device, policy_work.work);
	char tcpm_name[sizeof(sgm->tcpm_psy_name)];
	char bat_name[sizeof(sgm->bat_psy_name)];
	struct power_supply *tcpm_psy, *bat_psy;
	bool has_tcpm = false, tcpm_online = false;
	int tcpm_uv = 0, tcpm_ua = 0;
	bool bat_temp_valid = false, bat_present = true;
	int bat_temp = 0;
	struct sgm4154x_state state;
	enum sgm4154x_jeita_zone old_zone, zone;
	int src_uv, target_ilim, target_vindpm, target_ichg, target_vreg;
	int cur_vindpm, safe_ichg, ret;
	unsigned int poll_ms;
	bool chg_allow, was_online;
	u8 faults, old_faults;

	scoped_guard(spinlock_irqsave, &sgm->psy_name_lock) {
		strscpy(tcpm_name, sgm->tcpm_psy_name, sizeof(tcpm_name));
		strscpy(bat_name, sgm->bat_psy_name, sizeof(bat_name));
	}

	if (!tcpm_name[0] || !bat_name[0]) {
		power_supply_for_each_psy(sgm, sgm4154x_find_psy_cb);
		scoped_guard(spinlock_irqsave, &sgm->psy_name_lock) {
			strscpy(tcpm_name, sgm->tcpm_psy_name, sizeof(tcpm_name));
			strscpy(bat_name, sgm->bat_psy_name, sizeof(bat_name));
		}
	}

	if (tcpm_name[0]) {
		tcpm_psy = power_supply_get_by_name(tcpm_name);
		if (tcpm_psy) {
			union power_supply_propval val;

			has_tcpm = true;
			if (!power_supply_get_property(tcpm_psy,
						       POWER_SUPPLY_PROP_ONLINE,
						       &val))
				tcpm_online = !!val.intval;
			if (!power_supply_get_property(tcpm_psy,
						       POWER_SUPPLY_PROP_VOLTAGE_NOW,
						       &val))
				tcpm_uv = val.intval;
			if (!power_supply_get_property(tcpm_psy,
						       POWER_SUPPLY_PROP_CURRENT_MAX,
						       &val))
				tcpm_ua = val.intval;
			power_supply_put(tcpm_psy);
		} else {
			scoped_guard(spinlock_irqsave, &sgm->psy_name_lock)
				sgm->tcpm_psy_name[0] = '\0';
		}
	}

	if (bat_name[0]) {
		bat_psy = power_supply_get_by_name(bat_name);
		if (bat_psy) {
			union power_supply_propval val;

			if (!power_supply_get_property(bat_psy,
						       POWER_SUPPLY_PROP_TEMP,
						       &val)) {
				bat_temp = val.intval;
				bat_temp_valid = true;
			}
			if (!power_supply_get_property(bat_psy,
						       POWER_SUPPLY_PROP_PRESENT,
						       &val))
				bat_present = !!val.intval;
			power_supply_put(bat_psy);
		} else {
			scoped_guard(spinlock_irqsave, &sgm->psy_name_lock)
				sgm->bat_psy_name[0] = '\0';
		}
	}

	guard(mutex)(&sgm->lock);

	if (sgm->suspended)
		return;

	ret = sgm4154x_get_state(sgm, &state);
	if (ret) {
		queue_delayed_work(sgm->sgm_monitor_wq, &sgm->policy_work,
				   msecs_to_jiffies(5000));
		return;
	}
	sgm->state = state;

	safe_ichg = min(sgm->init_data.max_ichg, SGM4154X_5V_ICHG_MAX_UA);

	if (sgm4154x_is_otg_enabled(sgm) ||
	    state.chrg_type == SGM4154X_OTG_MODE) {
		was_online = sgm->reported_online || sgm->reported_vbus_gd ||
			     sgm->last_src_uv != 0;
		sgm4154x_set_input_volt_lim(sgm, sgm->init_data.vlim);
		sgm4154x_set_input_curr_lim(sgm, SGM4154X_DEFAULT_INPUT_CUR);
		sgm->active_ilim_cap = SGM4154X_DEFAULT_INPUT_CUR;
		sgm->active_ichg_cap = safe_ichg;
		sgm->active_vreg_cap = sgm->init_data.max_vreg;
		if (sgm->watchdog_enable)
			sgm4154x_set_watchdog_timer(sgm,
						    SGM4154X_WDT_TIMER_DISABLE);
		sgm->jeita_zone = SGM4154X_JEITA_UNKNOWN;
		sgm->last_src_uv = 0;
		sgm->last_ilim = 0;
		sgm->last_ichg = 0;
		sgm->reported_online = false;
		sgm->reported_vbus_gd = false;
		sgm->reported_chrg_stat = 0;
		sgm->reported_faults = 0;
		sgm->settle_retries = 0;
		if (was_online)
			power_supply_changed(sgm->charger);
		return;
	}

	if (!state.vbus_gd && !tcpm_online) {
		was_online = sgm->reported_online || sgm->reported_vbus_gd ||
			     sgm->last_src_uv != 0;
		sgm4154x_set_ichrg_curr(sgm, safe_ichg);
		sgm4154x_set_input_curr_lim(sgm, SGM4154X_DEFAULT_INPUT_CUR);
		sgm4154x_set_input_volt_lim(sgm, sgm->init_data.vlim);
		sgm4154x_set_chrg_volt(sgm, sgm->init_data.max_vreg);
		sgm->active_ilim_cap = SGM4154X_DEFAULT_INPUT_CUR;
		sgm->active_ichg_cap = safe_ichg;
		sgm->active_vreg_cap = sgm->init_data.max_vreg;
		sgm->jeita_zone = SGM4154X_JEITA_UNKNOWN;
		sgm->last_src_uv = 0;
		sgm->last_ilim = 0;
		sgm->last_ichg = 0;
		sgm->reported_online = false;
		sgm->reported_vbus_gd = false;
		sgm->reported_chrg_stat = 0;
		sgm->reported_faults = 0;
		sgm->settle_retries = 0;
		if (sgm->watchdog_enable)
			sgm4154x_set_watchdog_timer(sgm,
						    SGM4154X_WDT_TIMER_DISABLE);
		if (was_online)
			power_supply_changed(sgm->charger);
		return;
	}

	if (has_tcpm && tcpm_online) {
		src_uv = tcpm_uv > 0 ? tcpm_uv : 5000000;
		if (tcpm_ua > 0)
			target_ilim = tcpm_ua;
		else
			target_ilim = sgm4154x_bc12_ilim(sgm, state.chrg_type);
	} else {
		src_uv = 5000000;
		if (has_tcpm)
			target_ilim = SGM4154X_DEFAULT_INPUT_CUR;
		else
			target_ilim = sgm4154x_bc12_ilim(sgm, state.chrg_type);
	}
	target_ilim = clamp(target_ilim, SGM4154X_IINDPM_I_MIN_UA,
			    sgm->init_data.ilim);

	if (src_uv >= SGM4154X_HV_VBUS_THRESH_UV) {
		target_vindpm = clamp(src_uv - SGM4154X_HV_VINDPM_DROP_UV,
				      sgm->init_data.vlim,
				      SGM4154X_VINDPM_V_MAX_UV);
		target_ichg = sgm->init_data.max_ichg;
	} else {
		target_vindpm = sgm->init_data.vlim;
		target_ichg = safe_ichg;
	}

	target_vreg = sgm->init_data.max_vreg;
	old_zone = sgm->jeita_zone;
	zone = bat_temp_valid ?
	       sgm4154x_eval_jeita_zone(old_zone, bat_temp) :
	       SGM4154X_JEITA_UNKNOWN;
	sgm->jeita_zone = zone;

	chg_allow = bat_present && !sgm->user_chg_disable;

	switch (zone) {
	case SGM4154X_JEITA_COLD:
	case SGM4154X_JEITA_HOT:
		chg_allow = false;
		target_ichg = 0;
		target_vreg = min(target_vreg, SGM4154X_JEITA_DERATE_VREG_UV);
		break;
	case SGM4154X_JEITA_VERY_COOL:
		target_ichg = min(target_ichg, SGM4154X_JEITA_VCOOL_ICHG_UA);
		target_vreg = min(target_vreg, SGM4154X_JEITA_DERATE_VREG_UV);
		break;
	case SGM4154X_JEITA_COOL:
		target_ichg = min(target_ichg, SGM4154X_JEITA_COOL_ICHG_UA);
		break;
	case SGM4154X_JEITA_WARM:
		target_ichg = min(target_ichg, SGM4154X_JEITA_WARM_ICHG_UA);
		target_vreg = min(target_vreg, SGM4154X_JEITA_DERATE_VREG_UV);
		break;
	case SGM4154X_JEITA_NORMAL:
		break;
	case SGM4154X_JEITA_UNKNOWN:
	default:
		target_ichg = min(target_ichg, SGM4154X_UNKNOWN_TEMP_ICHG_UA);
		if (src_uv >= SGM4154X_HV_VBUS_THRESH_UV)
			target_ilim = min(target_ilim,
					  SGM4154X_UNKNOWN_TEMP_HV_ILIM_UA);
		break;
	}

	sgm->active_ilim_cap = target_ilim;
	sgm->active_ichg_cap = target_ichg;
	sgm->active_vreg_cap = target_vreg;

	if (sgm->user_ilim > 0)
		target_ilim = min(target_ilim, sgm->user_ilim);
	if (sgm->user_ichg > 0)
		target_ichg = min(target_ichg, sgm->user_ichg);
	if (sgm->user_vreg > 0)
		target_vreg = min(target_vreg, sgm->user_vreg);

	cur_vindpm = sgm4154x_get_input_volt_lim_locked(sgm);
	if (cur_vindpm > 0 && target_vindpm < cur_vindpm) {
		sgm4154x_set_ichrg_curr(sgm, target_ichg);
		sgm4154x_set_input_curr_lim(sgm, target_ilim);
		sgm4154x_set_input_volt_lim(sgm, target_vindpm);
		sgm4154x_set_chrg_volt(sgm, target_vreg);
	} else {
		sgm4154x_set_chrg_volt(sgm, target_vreg);
		sgm4154x_set_input_volt_lim(sgm, target_vindpm);
		sgm4154x_set_input_curr_lim(sgm, target_ilim);
		sgm4154x_set_ichrg_curr(sgm, target_ichg);
	}

	if (chg_allow) {
		sgm4154x_enable_charger(sgm);
		if (!sgm->watchdog_enable)
			sgm4154x_set_watchdog_timer(sgm, SGM4154X_WDT_TIMER_40S);
		else
			sgm4154x_watchdog_timer_reset(sgm);
	} else {
		sgm4154x_disable_charger(sgm);
		if (sgm->watchdog_enable)
			sgm4154x_set_watchdog_timer(sgm,
						    SGM4154X_WDT_TIMER_DISABLE);
	}

	faults = state.chrg_fault & SGM4154X_CHRG_FAULT_MASK;
	old_faults = sgm->reported_faults;
	if (faults && faults != old_faults)
		dev_warn(sgm->dev,
			 "charger fault 0x%02x (wdt=%d chg=%lu bat_ovp=%d)\n",
			 faults,
			 !!(faults & SGM4154X_CHRG_FAULT_WDT),
			 FIELD_GET(SGM4154X_CHRG_FAULT_CHRG_MASK, faults),
			 !!(faults & SGM4154X_CHRG_FAULT_BAT_OVP));

	if (zone != old_zone || src_uv != sgm->last_src_uv ||
	    target_ilim != sgm->last_ilim || target_ichg != sgm->last_ichg)
		dev_info(sgm->dev,
			 "policy: vbus=%dmV ilim=%dmA ichg=%dmA vreg=%dmV vindpm=%dmV jeita=%s temp=%d.%dC chg=%d\n",
			 src_uv / 1000, target_ilim / 1000, target_ichg / 1000,
			 target_vreg / 1000, target_vindpm / 1000,
			 sgm4154x_jeita_zone_name(zone),
			 bat_temp_valid ? bat_temp / 10 : 0,
			 bat_temp_valid ? abs(bat_temp % 10) : 0,
			 chg_allow);

	if (zone != old_zone || faults != old_faults ||
	    src_uv != sgm->last_src_uv ||
	    state.online != sgm->reported_online ||
	    state.vbus_gd != sgm->reported_vbus_gd ||
	    state.chrg_stat != sgm->reported_chrg_stat)
		power_supply_changed(sgm->charger);

	sgm->last_src_uv = src_uv;
	sgm->last_ilim = target_ilim;
	sgm->last_ichg = target_ichg;
	sgm->reported_online = state.online;
	sgm->reported_vbus_gd = state.vbus_gd;
	sgm->reported_chrg_stat = state.chrg_stat;
	sgm->reported_faults = faults;

	if (tcpm_online && !state.online &&
	    sgm->settle_retries < SGM4154X_SETTLE_MAX_RETRIES) {
		sgm->settle_retries++;
		poll_ms = SGM4154X_SETTLE_POLL_MS;
	} else {
		if (state.online)
			sgm->settle_retries = 0;
		poll_ms = SGM4154X_POLL_INTERVAL_MS;
	}

	queue_delayed_work(sgm->sgm_monitor_wq, &sgm->policy_work,
			   msecs_to_jiffies(poll_ms));
}

static irqreturn_t sgm4154x_irq_handler_thread(int irq, void *private)
{
	struct sgm4154x_device *sgm = private;
	struct sgm4154x_state state;
	int ret;

	guard(mutex)(&sgm->lock);

	ret = sgm4154x_get_state(sgm, &state);
	if (ret) {
		dev_err(sgm->dev, "get state error!\n");
		return IRQ_NONE;
	}

	sgm->state = state;

	if (!sgm->suspended)
		mod_delayed_work(sgm->sgm_monitor_wq, &sgm->policy_work, 0);

	power_supply_changed(sgm->charger);

	return IRQ_HANDLED;
}

static int sgm4154x_hw_init(struct power_supply *psy)
{
	struct sgm4154x_device *sgm = power_supply_get_drvdata(psy);
	struct power_supply_battery_info *bat_info;
	int boot_ilim, boot_ichg;
	int ret;
	u32 val;

	/*
	 * If unable to read devicetree info, use default/reset
	 * values from hardware. If the devicetree info has data out
	 * of range for any of the values, use the default value.
	 */
	sgm->init_data.iprechg = SGM4154X_PRECHRG_I_DEF_UA;
	sgm->init_data.iterm = SGM4154X_TERMCHRG_I_DEF_UA;
	sgm->init_data.max_ichg = SGM4154X_ICHRG_I_DEF_UA;
	sgm->init_data.max_vreg = SGM4154X_VREG_V_DEF_UV;
	sgm->init_data.vlim = SGM4154X_VINDPM_DEF_UV;
	sgm->init_data.ilim = SGM4154X_IINDPM_DEF_UA;

	ret = power_supply_get_battery_info(psy, &bat_info);
	if (ret)
		dev_warn(sgm->dev, "sgm4154x: cannot read battery info\n");
	else {
		if ((bat_info->constant_charge_current_max_ua >= SGM4154X_ICHRG_I_MIN_UA) &&
			(bat_info->constant_charge_current_max_ua <= SGM4154X_ICHRG_I_MAX_UA))
			sgm->init_data.max_ichg = bat_info->constant_charge_current_max_ua;
		if ((bat_info->constant_charge_voltage_max_uv >= SGM4154X_VREG_V_MIN_UV) &&
			(bat_info->constant_charge_voltage_max_uv <= SGM4154X_VREG_V_MAX_UV))
			sgm->init_data.max_vreg = bat_info->constant_charge_voltage_max_uv;
		if ((bat_info->charge_term_current_ua >= SGM4154X_TERMCHRG_I_MIN_UA) &&
			(bat_info->charge_term_current_ua <= SGM4154X_TERMCHRG_I_MAX_UA))
			sgm->init_data.iterm = bat_info->charge_term_current_ua;
		if ((bat_info->precharge_current_ua >= SGM4154X_PRECHRG_I_MIN_UA) &&
			(bat_info->precharge_current_ua <= SGM4154X_PRECHRG_I_MAX_UA))
			sgm->init_data.iprechg = bat_info->precharge_current_ua;

		power_supply_put_battery_info(psy, bat_info);
	}

	ret = device_property_read_u32(sgm->dev,
				       "input-voltage-limit-microvolt",
				       &val);
	if (!ret)
		sgm->init_data.vlim = clamp(val, SGM4154X_VINDPM_V_MIN_UV,
					    SGM4154X_VINDPM_V_MAX_UV);

	ret = device_property_read_u32(sgm->dev,
				       "input-current-limit-microamp",
				       &val);
	if (!ret)
		sgm->init_data.ilim = clamp(val, SGM4154X_IINDPM_I_MIN_UA,
					    SGM4154X_IINDPM_I_MAX_UA);

	boot_ilim = min(sgm->init_data.ilim, SGM4154X_DEFAULT_INPUT_CUR);
	boot_ichg = min(sgm->init_data.max_ichg, SGM4154X_UNKNOWN_TEMP_ICHG_UA);
	sgm->active_ilim_cap = boot_ilim;
	sgm->active_ichg_cap = boot_ichg;
	sgm->active_vreg_cap = sgm->init_data.max_vreg;
	sgm->jeita_zone = SGM4154X_JEITA_UNKNOWN;

	ret = sgm4154x_set_watchdog_timer(sgm, SGM4154X_WDT_TIMER_DISABLE);
	if (ret)
		return ret;

	ret = sgm4154x_set_prechrg_curr(sgm, sgm->init_data.iprechg);
	if (ret)
		return ret;

	ret = sgm4154x_set_chrg_volt(sgm, sgm->init_data.max_vreg);
	if (ret)
		return ret;

	ret = sgm4154x_set_term_curr(sgm, sgm->init_data.iterm);
	if (ret)
		return ret;

	ret = sgm4154x_set_ichrg_curr(sgm, boot_ichg);
	if (ret)
		return ret;

	ret = sgm4154x_set_input_volt_lim(sgm, sgm->init_data.vlim);
	if (ret)
		return ret;

	ret = sgm4154x_set_input_curr_lim(sgm, boot_ilim);
	if (ret)
		return ret;

	ret = sgm4154x_set_vac_ovp(sgm);
	if (ret)
		return ret;

	ret = regmap_update_bits(sgm->regmap,
				 SGM4154X_CHRG_CTRL_D,
				 SGM4154X_JEITA_EN,
				 0);
	if (ret)
		return ret;

	ret = regmap_update_bits(sgm->regmap,
				 SGM4154X_CHRG_CTRL_A,
				 SGM4154X_IINDPM_INT_MASK,
				 SGM4154X_IINDPM_INT_MASK);
	if (ret)
		return ret;

	ret = regmap_update_bits(sgm->regmap,
				 SGM4154X_CHRG_CTRL_A,
				 SGM4154X_VINDPM_INT_MASK,
				 SGM4154X_VINDPM_INT_MASK);
	if (ret)
		return ret;

	/*
	 * Recharge microvolt set to 200000 by BSP driver instead of hardware
	 * default value of 100000.
	 */
	ret = sgm4154x_set_recharge_volt_ua(sgm, 200000);

	return ret;
}

static enum power_supply_property sgm4154x_power_supply_props[] = {
	POWER_SUPPLY_PROP_MANUFACTURER,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_PRESENT
};

static char *sgm4154x_supplied_to[] = {
	"sc27xx-fgu",
};

static struct power_supply_desc sgm4154x_power_supply_desc = {
	.name = "sgm4154x-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.init = sgm4154x_hw_init,
	.properties = sgm4154x_power_supply_props,
	.num_properties = ARRAY_SIZE(sgm4154x_power_supply_props),
	.get_property = sgm4154x_charger_get_property,
	.set_property = sgm4154x_charger_set_property,
	.property_is_writeable = sgm4154x_property_is_writeable,
};

static const struct regmap_config sgm4154x_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = SGM4154X_CHRG_CTRL_F,
	.cache_type = REGCACHE_NONE,
};

static const u32 sgm4154x_chg_otg_cur_ua[] = {
	1200000, 2000000,
};

static const struct regulator_ops sgm4154x_vbus_ops = {
	.list_voltage = regulator_list_voltage_linear,
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_current_limit = regulator_set_current_limit_regmap,
	.get_current_limit = regulator_get_current_limit_regmap,
};

static const struct regulator_desc sgm4154x_otg_rdesc = {
	.of_match = "otg-vbus",
	.name = "otg-vbus",
	.regulators_node = of_match_ptr("regulators"),
	.ops = &sgm4154x_vbus_ops,
	.owner = THIS_MODULE,
	.type = REGULATOR_VOLTAGE,
	.min_uV = 4850000,
	.uV_step = 150000,
	.n_voltages = 4,
	.vsel_reg = SGM4154X_CHRG_CTRL_6,
	.vsel_mask = SGM4154X_BOOSTV,
	.enable_reg = SGM4154X_CHRG_CTRL_1,
	.enable_mask = SGM4154X_OTG_EN,
	.curr_table = sgm4154x_chg_otg_cur_ua,
	.n_current_limits = ARRAY_SIZE(sgm4154x_chg_otg_cur_ua),
	.csel_reg = SGM4154X_CHRG_CTRL_2,
	.csel_mask = SGM4154X_BOOST_LIM,
};

static int sgm4154x_vbus_regulator_register(struct sgm4154x_device *sgm)
{
	struct regulator_config config = {
		.dev = sgm->dev,
		.regmap = sgm->regmap,
		.driver_data = sgm,
	};

	sgm->otg_rdev = devm_regulator_register(sgm->dev,
						&sgm4154x_otg_rdesc,
						&config);

	return PTR_ERR_OR_ZERO(sgm->otg_rdev);
}

static int sgm4154x_hw_chipid_detect(struct sgm4154x_device *sgm)
{
	int ret;
	int val;

	ret = regmap_read(sgm->regmap, SGM4154X_CHRG_CTRL_B, &val);
	if (ret)
		return ret;

	if ((val & SGM4154X_PN_MASK) != SGM4154X_PN_ID)
		dev_warn(sgm->dev, "sgm4154x device ID mismatch\n");

	return 0;
}

static void sgm_charger_work(struct work_struct *work)
{
	struct sgm4154x_device *sgm =
		container_of(work,
			     struct sgm4154x_device,
			     sgm_delay_work.work);

	guard(mutex)(&sgm->lock);

	if (sgm->suspended || !sgm->watchdog_enable)
		return;

	sgm4154x_watchdog_timer_reset(sgm);
	if (sgm->watchdog_enable)
		queue_delayed_work(sgm->sgm_monitor_wq,
				   &sgm->sgm_delay_work,
				   msecs_to_jiffies(1000 * 5));
}

static void sgm4154x_disable_irq_wake(void *data)
{
	struct sgm4154x_device *sgm = data;
	struct i2c_client *client = to_i2c_client(sgm->dev);

	disable_irq_wake(client->irq);
}

static int sgm4154x_probe(struct i2c_client *client)
{
	struct power_supply_config psy_cfg = {};
	struct device *dev = &client->dev;
	struct sgm4154x_device *sgm;
	int ret;

	sgm = devm_kzalloc(dev, sizeof(*sgm), GFP_KERNEL);
	if (!sgm)
		return -ENOMEM;

	sgm->dev = dev;

	sgm->regmap = devm_regmap_init_i2c(client, &sgm4154x_regmap_config);
	if (IS_ERR(sgm->regmap))
		return dev_err_probe(dev, PTR_ERR(sgm->regmap),
				     "Failed to allocate register map\n");

	i2c_set_clientdata(client, sgm);

	spin_lock_init(&sgm->psy_name_lock);

	ret = devm_mutex_init(dev, &sgm->lock);
	if (ret)
		return ret;

	ret = sgm4154x_hw_chipid_detect(sgm);
	if (ret) {
		if (ret == -EIO || ret == -ENXIO) {
			dev_dbg(dev, "No SGM4154x charger found (%d)\n", ret);
			return -ENODEV;
		}
		return dev_err_probe(dev, ret, "Unable to read HW ID\n");
	}

	devm_device_init_wakeup(dev);

	sgm->sgm_monitor_wq = devm_alloc_ordered_workqueue(dev, "sgm-monitor-wq",
			WQ_MEM_RECLAIM | WQ_FREEZABLE);
	if (!sgm->sgm_monitor_wq)
		return -EINVAL;

	ret = devm_delayed_work_autocancel(dev, &sgm->sgm_delay_work,
					   sgm_charger_work);
	if (ret)
		return dev_err_probe(dev, ret, "Unable to register delayed work\n");

	psy_cfg.drv_data = sgm;
	psy_cfg.fwnode = dev_fwnode(dev);
	psy_cfg.supplied_to = sgm4154x_supplied_to;
	psy_cfg.num_supplicants = ARRAY_SIZE(sgm4154x_supplied_to);

	sgm->charger = devm_power_supply_register(sgm->dev,
						  &sgm4154x_power_supply_desc,
						  &psy_cfg);
	if (IS_ERR(sgm->charger))
		return dev_err_probe(dev, PTR_ERR(sgm->charger),
				     "Failed to register power supply\n");

	ret = devm_delayed_work_autocancel(dev, &sgm->policy_work,
					   sgm4154x_policy_work);
	if (ret)
		return dev_err_probe(dev, ret, "Unable to register policy work\n");

	sgm->psy_nb.notifier_call = sgm4154x_psy_notifier;
	sgm->psy_nb.priority = 1;
	ret = power_supply_reg_notifier(&sgm->psy_nb);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to register psy notifier\n");

	ret = devm_add_action_or_reset(dev, sgm4154x_unreg_psy_notifier, sgm);
	if (ret)
		return ret;

	if (client->irq) {
		ret = devm_request_threaded_irq(dev, client->irq, NULL,
						sgm4154x_irq_handler_thread,
						IRQF_TRIGGER_FALLING |
						IRQF_ONESHOT,
						"sgm41542-irq", sgm);
		if (ret)
			return ret;

		ret = enable_irq_wake(client->irq);
		if (!ret) {
			ret = devm_add_action_or_reset(dev, sgm4154x_disable_irq_wake, sgm);
			if (ret)
				return ret;
		}
	}

	ret = sgm4154x_vbus_regulator_register(sgm);
	if (ret) {
		return dev_err_probe(dev, ret,
				     "Unable to register VBUS regulator\n");
	}

	mod_delayed_work(sgm->sgm_monitor_wq, &sgm->policy_work,
			 msecs_to_jiffies(100));

	return 0;
}

static int __maybe_unused sgm4154x_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct sgm4154x_device *sgm = i2c_get_clientdata(client);
	struct sgm4154x_state state;
	int cur_vindpm, cur_ichg, cur_iindpm;
	int ret;

	scoped_guard(mutex, &sgm->lock)
		sgm->suspended = true;

	cancel_delayed_work_sync(&sgm->policy_work);
	cancel_delayed_work_sync(&sgm->sgm_delay_work);

	guard(mutex)(&sgm->lock);

	/*
	 * Disable the hardware watchdog before entering suspend so it cannot
	 * expire while the AP is asleep, and derate unattended charging.
	 */
	ret = sgm4154x_set_watchdog_timer(sgm, SGM4154X_WDT_TIMER_DISABLE);
	if (ret == -EIO)
		ret = sgm4154x_set_watchdog_timer(sgm,
						  SGM4154X_WDT_TIMER_DISABLE);
	if (ret) {
		sgm->suspended = false;
		mod_delayed_work(sgm->sgm_monitor_wq, &sgm->policy_work, 0);
		return ret;
	}

	ret = sgm4154x_get_state(sgm, &state);
	if (!ret && state.vbus_gd && !sgm4154x_is_otg_enabled(sgm) &&
	    state.chrg_type != SGM4154X_OTG_MODE) {
		if (sgm->jeita_zone == SGM4154X_JEITA_COLD ||
		    sgm->jeita_zone == SGM4154X_JEITA_HOT ||
		    sgm->user_chg_disable) {
			sgm4154x_disable_charger(sgm);
		} else {
			cur_vindpm = sgm4154x_get_input_volt_lim_locked(sgm);
			cur_ichg = sgm4154x_get_ichrg_curr(sgm);
			cur_iindpm = sgm4154x_get_input_curr_lim(sgm);
			if (cur_ichg > SGM4154X_SUSPEND_ICHG_MAX_UA)
				sgm4154x_set_ichrg_curr(sgm,
							SGM4154X_SUSPEND_ICHG_MAX_UA);
			if (cur_vindpm >= 5900000) {
				if (cur_iindpm > SGM4154X_SUSPEND_HV_IINDPM_UA)
					sgm4154x_set_input_curr_lim(sgm,
								    SGM4154X_SUSPEND_HV_IINDPM_UA);
			} else if (cur_iindpm > SGM4154X_SUSPEND_LV_IINDPM_UA) {
				sgm4154x_set_input_curr_lim(sgm,
							    SGM4154X_SUSPEND_LV_IINDPM_UA);
			}
		}
	}

	return 0;
}

static int __maybe_unused sgm4154x_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct sgm4154x_device *sgm = i2c_get_clientdata(client);

	scoped_guard(mutex, &sgm->lock)
		sgm->suspended = false;

	mod_delayed_work(sgm->sgm_monitor_wq, &sgm->policy_work, 0);

	return 0;
}

static SIMPLE_DEV_PM_OPS(sgm4154x_pm_ops, sgm4154x_suspend, sgm4154x_resume);

static const struct i2c_device_id sgm4154x_i2c_ids[] = {
	{ "sgm41542" },
	{ },
};
MODULE_DEVICE_TABLE(i2c, sgm4154x_i2c_ids);

static const struct of_device_id sgm4154x_of_match[] = {
	{ .compatible = "sgmicro,sgm41542", },
	{ },
};
MODULE_DEVICE_TABLE(of, sgm4154x_of_match);

static struct i2c_driver sgm4154x_driver = {
	.driver = {
		.name = "sgm4154x-charger",
		.of_match_table = sgm4154x_of_match,
		.pm = &sgm4154x_pm_ops,
	},
	.probe = sgm4154x_probe,
	.id_table = sgm4154x_i2c_ids,
};

module_i2c_driver(sgm4154x_driver);

MODULE_AUTHOR("Xu Shengfei <xsf@rock-chips.com>");
MODULE_DESCRIPTION("sgm4154x charger driver");
MODULE_LICENSE("GPL");
