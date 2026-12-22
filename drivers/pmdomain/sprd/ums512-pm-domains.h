// SPDX-License-Identifier: GPL-2.0-only

#ifndef __SOC_SPRD_UMS512_PM_DOMAINS_H
#define __SOC_SPRD_UMS512_PM_DOMAINS_H

#include "pm-domains.h"
#include <dt-bindings/power/sprd,ums512-power.h>

static const struct sprd_pmu_domain_data sprd_pmu_domain_data_ums512[] = {
	[UMS512_POWER_DOMAIN_GPU_TOP] = {
		.name = "gpu_top",
		.caps = SPRD_PD_SHUTDOWN,
		.pd_cfg_offs = 0x0030,
		.pwr_status_offs = 0x010c,
		.pwr_status_mask = GENMASK(15, 8),
	},
	[UMS512_POWER_DOMAIN_MM] = {
		.name = "mm",
		.caps = SPRD_PD_SHUTDOWN,
		.pd_cfg_offs = 0x0024,
		.pwr_status_offs = 0x010c,
		.pwr_status_mask = GENMASK(23, 16),
	},
	[UMS512_POWER_DOMAIN_PUBCP] = {
		.name = "pubcp",
		.caps = SPRD_PD_SHUTDOWN | SPRD_PD_ACTIVE_WAKEUP,
		.pd_cfg_offs = 0x0058,
		.pwr_status_offs = 0x00c4,
		.pwr_status_mask = GENMASK(15, 8),
		.force_deep_sleep_offs = 0x00cc,
		.force_deep_sleep_mask = BIT(18),
	},
	[UMS512_POWER_DOMAIN_AUDCP] = {
		.name = "audcp",
		.caps = SPRD_PD_SHUTDOWN | SPRD_PD_ACTIVE_WAKEUP,
		.pd_cfg_offs = 0x0060,
		.pwr_status_offs = 0x00b8,
		.pwr_status_mask = GENMASK(31, 24),
		.force_deep_sleep_offs = 0x00cc,
		.force_deep_sleep_mask = BIT(19),
	},
};

static const struct sprd_pmu_sp_sleep_data ums512_sp_sleep_data = {
	.aon_corereset_offs = 0x008c,
	.aon_corereset_mask = BIT(0),
	.aon_cfg_bus_offs = 0x0124,
	.aon_cfg_bus_sleep_mask = BIT(0),
	.pmu_sleep_ctrl_offs = 0x00cc,
	.pmu_force_deep_sleep_mask = BIT(20),
	.pmu_deep_sleep_status_mask = BIT(6),
	.pmu_sleep_status_offs = 0x00d4,
	.pmu_sleep_status_mask = GENMASK(23, 20),
};

static const struct sprd_pmu_soc_data ums512_pmu_data = {
	.domains_data = sprd_pmu_domain_data_ums512,
	.num_domains = ARRAY_SIZE(sprd_pmu_domain_data_ums512),
	.sp_sleep = &ums512_sp_sleep_data,
};

#endif
