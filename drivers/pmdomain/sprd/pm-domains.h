// SPDX-License-Identifier: GPL-2.0-only

#ifndef __SOC_SPRD_PM_DOMAINS_H
#define __SOC_SPRD_PM_DOMAINS_H

#define SPRD_PD_ALWAYS_ON		BIT(0)
#define SPRD_PD_SHUTDOWN		BIT(1)
#define SPRD_PD_ACTIVE_WAKEUP		BIT(2)
#define SPRD_PD_CAPS(_pd, _x)		((_pd)->data->caps & (_x))

#define SPRD_PMU_AUTO_SHUTDOWN_MASK	BIT(24)
#define SPRD_PMU_FORCE_SHUTDOWN_MASK	BIT(25)
#define SPRD_PMU_PWR_STATUS_ON		0x0
#define SPRD_PMU_PWR_STATUS_OFF		0x7

struct sprd_pmu_domain_data {
	const char *name;
	u16 caps;
	u32 pd_cfg_offs;
	u32 pwr_status_offs;
	u32 pwr_status_mask;
	u32 force_deep_sleep_offs;
	u32 force_deep_sleep_mask;
};

struct sprd_pmu_sp_sleep_data {
	u32 aon_corereset_offs;
	u32 aon_corereset_mask;
	u32 aon_cfg_bus_offs;
	u32 aon_cfg_bus_sleep_mask;
	u32 pmu_sleep_ctrl_offs;
	u32 pmu_force_deep_sleep_mask;
	u32 pmu_deep_sleep_status_mask;
	u32 pmu_sleep_status_offs;
	u32 pmu_sleep_status_mask;
};

struct sprd_pmu_soc_data {
	const struct sprd_pmu_domain_data *domains_data;
	int num_domains;
	const struct sprd_pmu_sp_sleep_data *sp_sleep;
};

#endif
