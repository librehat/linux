// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2024 Otto Pflüger
 */

#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/remoteproc.h>
#include <linux/reset.h>

#include "sprd_common.h"

#define SPRD_DHTB_MAGIC		"DHTB"
#define SPRD_DHTB_HEADER_SIZE	0x200
#define SPRD_DHTB_IMG_SIZE_OFF	0x30

struct sprd_pmsys_info {
	u32 corereset_reg;
	u32 corereset_mask;
};

struct sprd_pmsys {
	struct device *dev;
	struct sprd_sipc_subdev sipc;
	struct reset_control *reset;
	struct regmap *aon_apb_regs;
	const struct sprd_pmsys_info *info;
	phys_addr_t mem_base;
	size_t mem_size;
	const char *sys_fw_name;
	u32 *iram_data;
	size_t iram_words;
	void __iomem *bootmem;
	size_t bootmem_size;
	bool attached;
};

static int sprd_pmsys_copy_image(struct sprd_pmsys *p, const struct firmware *fw)
{
	const u8 *img_data = fw->data;
	size_t img_size = fw->size;
	void *mem;

	if (img_size > SPRD_DHTB_HEADER_SIZE &&
	    !memcmp(img_data, SPRD_DHTB_MAGIC, 4)) {
		u32 payload_size =
			le32_to_cpu(*(const __le32 *)(img_data + SPRD_DHTB_IMG_SIZE_OFF));

		img_data += SPRD_DHTB_HEADER_SIZE;
		img_size -= SPRD_DHTB_HEADER_SIZE;
		if (payload_size && payload_size <= img_size)
			img_size = payload_size;
	}

	if (img_size > p->mem_size) {
		dev_err(p->dev, "pmsys firmware too large (%zu > %zu)\n",
			img_size, p->mem_size);
		return -ENOMEM;
	}

	mem = memremap(p->mem_base, p->mem_size, MEMREMAP_WC);
	if (!mem) {
		dev_err(p->dev, "failed to map memory region\n");
		return -EBUSY;
	}

	memcpy(mem, img_data, img_size);
	memunmap(mem);

	return 0;
}

static int sprd_pmsys_load(struct rproc *rproc, const struct firmware *fw)
{
	struct sprd_pmsys *p = rproc->priv;
	const struct firmware *sys_fw;
	size_t i;
	int ret;

	if (p->iram_data) {
		if (p->iram_words * sizeof(u32) > p->bootmem_size) {
			dev_err(p->dev, "iram bootcode too large\n");
			return -ENOMEM;
		}

		for (i = 0; i < p->iram_words; i++)
			writel(p->iram_data[i], (u32 __iomem *)p->bootmem + i);

		return sprd_pmsys_copy_image(p, fw);
	}

	if (fw->size > p->bootmem_size) {
		dev_err(p->dev, "bootcode firmware too large\n");
		return -ENOMEM;
	}

	memcpy_toio(p->bootmem, fw->data, fw->size);

	ret = request_firmware(&sys_fw, p->sys_fw_name, p->dev);
	if (ret)
		return ret;

	ret = sprd_pmsys_copy_image(p, sys_fw);
	release_firmware(sys_fw);

	return ret;
}

static int sprd_pmsys_start(struct rproc *rproc)
{
	struct sprd_pmsys *p = rproc->priv;
	u32 val;
	int ret;

	p->attached = false;

	ret = reset_control_deassert(p->reset);
	if (ret < 0)
		return ret;

	/* start processor */
	regmap_clear_bits(p->aon_apb_regs, p->info->corereset_reg,
			  p->info->corereset_mask);

	if (regmap_read(p->aon_apb_regs, p->info->corereset_reg, &val) == 0 &&
	    (val & p->info->corereset_mask)) {
		dev_err(p->dev,
			"corereset (0x%x) remained asserted; TrustZone/kernelbootcp is required to start pmsys\n",
			val);
		return -EACCES;
	}

	return 0;
}

static int sprd_pmsys_stop(struct rproc *rproc)
{
	struct sprd_pmsys *p = rproc->priv;

	/* stop processor */
	regmap_set_bits(p->aon_apb_regs, p->info->corereset_reg,
			p->info->corereset_mask);

	reset_control_assert(p->reset);

	return 0;
}

static int sprd_pmsys_attach(struct rproc *rproc)
{
	struct sprd_pmsys *p = rproc->priv;

	sprd_rproc_sipc_open_channels(&p->sipc);

	return 0;
}

static int sprd_pmsys_detach(struct rproc *rproc)
{
	return 0;
}

static const struct rproc_ops sprd_pmsys_ops = {
	.load		= sprd_pmsys_load,
	.start		= sprd_pmsys_start,
	.stop		= sprd_pmsys_stop,
	.attach		= sprd_pmsys_attach,
	.detach		= sprd_pmsys_detach,
};

static int sprd_pmsys_parse_memory_region(struct sprd_pmsys *p)
{
	struct device_node *np;
	struct reserved_mem *rmem;

	np = of_parse_phandle(p->dev->of_node, "memory-region", 0);
	if (!np) {
		dev_err(p->dev, "no memory region specified\n");
		return -EINVAL;
	}

	rmem = of_reserved_mem_lookup(np);
	if (!rmem) {
		of_node_put(np);
		dev_err(p->dev, "failed to look up memory region\n");
		return -EINVAL;
	}

	p->mem_base = rmem->base;
	p->mem_size = rmem->size;

	of_node_put(np);

	return 0;
}

static int sprd_pmsys_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource *bootmem;
	struct sprd_pmsys *p;
	struct rproc *rproc;
	const char *fw_name;
	int iram_count;
	u32 val;
	int ret;

	ret = of_property_read_string_index(dev->of_node, "firmware-name",
					    0, &fw_name);
	if (ret < 0) {
		dev_err(&pdev->dev, "unable to read firmware-name\n");
		return ret;
	}

	rproc = devm_rproc_alloc(dev, dev->of_node->name, &sprd_pmsys_ops,
				 fw_name, sizeof(*p));
	if (!rproc)
		return -ENOMEM;

	platform_set_drvdata(pdev, rproc);

	p = rproc->priv;
	p->dev = dev;

	iram_count = of_property_count_u32_elems(dev->of_node, "sprd,iram-data");
	if (iram_count > 0) {
		p->iram_data = devm_kcalloc(dev, iram_count, sizeof(*p->iram_data),
					    GFP_KERNEL);
		if (!p->iram_data)
			return -ENOMEM;

		ret = of_property_read_u32_array(dev->of_node, "sprd,iram-data",
						 p->iram_data, iram_count);
		if (ret < 0) {
			dev_err(p->dev, "unable to read sprd,iram-data\n");
			return ret;
		}
		p->iram_words = iram_count;
	} else if (iram_count == -EINVAL || iram_count == -ENODATA) {
		ret = of_property_read_string_index(dev->of_node, "firmware-name",
						    1, &p->sys_fw_name);
		if (ret < 0) {
			dev_err(p->dev, "unable to read second firmware-name\n");
			return ret;
		}
	} else {
		dev_err(p->dev, "invalid sprd,iram-data property: %d\n", iram_count);
		return iram_count < 0 ? iram_count : -EINVAL;
	}

	p->info = of_device_get_match_data(dev);
	if (!p->info)
		return -EINVAL;

	p->bootmem = devm_platform_get_and_ioremap_resource(pdev, 0, &bootmem);
	if (IS_ERR(p->bootmem))
		return PTR_ERR(p->bootmem);

	p->bootmem_size = resource_size(bootmem);

	ret = sprd_pmsys_parse_memory_region(p);
	if (ret < 0)
		return ret;

	p->aon_apb_regs = syscon_regmap_lookup_by_phandle(dev->of_node, "sprd,syscon-aon-apb");
	if (IS_ERR(p->aon_apb_regs)) {
		dev_err(p->dev, "failed to get aon-apb syscon handle\n");
		return PTR_ERR(p->aon_apb_regs);
	}

	p->reset = devm_reset_control_get_optional(dev, NULL);
	if (IS_ERR(p->reset)) {
		dev_err(p->dev, "failed to get pmsys reset\n");
		return PTR_ERR(p->reset);
	}

	ret = devm_sprd_rproc_add_sipc_subdev(rproc, dev->of_node, &p->sipc);
	if (ret < 0) {
		dev_err(dev, "failed to add SIPC subdev\n");
		return ret;
	}

	ret = regmap_read(p->aon_apb_regs, p->info->corereset_reg, &val);
	if (ret < 0) {
		dev_err(dev, "failed to read corereset register\n");
		return ret;
	}

	if (!(val & p->info->corereset_mask)) {
		p->attached = true;
		rproc->state = RPROC_DETACHED;
		dev_info(dev, "pmsys already running (corereset=0x%x), attaching\n", val);
	} else {
		dev_info(dev, "pmsys in reset (corereset=0x%x), booting from firmware\n", val);
	}

	ret = devm_rproc_add(dev, rproc);
	if (ret < 0) {
		dev_err(dev, "failed to add rproc\n");
		return ret;
	}

	return 0;
}

static const struct sprd_pmsys_info ums512_pmsys_info = {
	.corereset_reg = 0x008c,
	.corereset_mask = BIT(0),
};

static const struct sprd_pmsys_info ums9230_pmsys_info = {
	.corereset_reg = 0x008c,
	.corereset_mask = BIT(0),
};

static const struct of_device_id sprd_pmsys_of_match[] = {
	{ .compatible = "sprd,ums512-pmsys", .data = &ums512_pmsys_info },
	{ .compatible = "sprd,ums9230-pmsys", .data = &ums9230_pmsys_info },
	{ }
};
MODULE_DEVICE_TABLE(of, sprd_pmsys_of_match);

static struct platform_driver sprd_pmsys_driver = {
	.probe = sprd_pmsys_probe,
	.driver = {
		.name = "sprd-pmsys",
		.of_match_table = sprd_pmsys_of_match,
	},
};

module_platform_driver(sprd_pmsys_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Unisoc PMSYS remoteproc driver");
