// SPDX-License-Identifier: GPL-2.0-only
/*
 * Unisoc UMS512 (r9p0) HW-channel AON I2C controller driver
 *
 * Copyright (C) 2018 Spreadtrum Communications Inc.
 * Copyright (C) 2026 Simeon Huang <hzwhuang@gmail.com>
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/i2c.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/syscore_ops.h>

#define I2C_CTL			0x000
#define I2C_STATUS		0x014
#define I2C_HSMODE_CFG		0x018
#define ADDR_DVD0		0x020
#define ADDR_DVD1		0x024
#define ADDR_STA0_DVD		0x028
#define ADDR_RST		0x02c

#define HW_CTL			0x030
#define HW_CHNL_PRIL		0x034
#define CHNL_EN0		0x060
#define ARM_CMD_WR		0x134
#define ARM_DAT_WR		0x138
#define ARM_RD_CMD		0x13c
#define ARM_RD_DATA		0x140
#define ARM_DEBUG0		0x144
#define ARM_DEBUG1		0x148

/* I2C_CTL */
#define I2C_DVD_OPT		BIT(8)
#define I2C_HS_MODE		BIT(4)
#define I2C_EN			BIT(2)
#define I2C_INT_EN		BIT(1)

/* I2C_STATUS */
#define I2C_RX_ACK		BIT(1)

/* ADDR_RST */
#define I2C_RST			BIT(0)

/* HW_CTL / HW_CHNL_PRIL */
#define HW_CTL_VALUE		0x30
#define PRIL_HIGH_APB		0x64

/* ARM_CMD_WR / ARM_RD_CMD / ARM_RD_DATA */
#define SLAVE_ADDR_SHIFT	10
#define REG_ADDR_SHIFT		2
#define ARM_RD_CMD_BUSY		BIT(31)

/* ARM_DEBUG1 */
#define CHNL_PENDING		BIT(6)
#define CHNL_SEL_MASK		GENMASK(4, 0)
#define CHNL_WRITE		0

#define I2C_HSMODE_CFG_DFT	0x000f0209
#define I2C_SOURCE_CLK_26M	26000000

#define I2C_CLK_100K		100000
#define I2C_CLK_400K		400000
#define I2C_CLK_1M		1000000
#define I2C_CLK_3M4		3400000

#define I2C_100K_WRITE_WAIT_US	1500
#define I2C_400K_WRITE_WAIT_US	1000
#define I2C_1M_WRITE_WAIT_US	600
#define I2C_3M4_WRITE_WAIT_US	200

#define I2C_RD_POLL_US		20
#define I2C_RD_TIMEOUT_US	10000

struct sprd_i2c_hw {
	struct i2c_adapter adap;
	struct device *dev;
	void __iomem *base;
	struct clk *clk_i2c;
	struct clk *clk_en;
#ifdef CONFIG_PM_SLEEP
	struct syscore syscore;
	bool clks_gated;
#endif
	u32 src_clk;
	u32 bus_freq;
	u32 write_wait_us;
};

static void sprd_i2c_hw_clk_disable(void *data)
{
	clk_disable_unprepare(data);
}

static void sprd_i2c_hw_dump_reg(struct sprd_i2c_hw *i2c_dev)
{
	struct device *dev = &i2c_dev->adap.dev;

	dev_err(dev, "I2C_CTL=0x%08x I2C_STATUS=0x%08x ADDR_DVD0=0x%08x ADDR_DVD1=0x%08x\n",
		readl(i2c_dev->base + I2C_CTL),
		readl(i2c_dev->base + I2C_STATUS),
		readl(i2c_dev->base + ADDR_DVD0),
		readl(i2c_dev->base + ADDR_DVD1));
	dev_err(dev, "HW_CTL=0x%08x CHNL_EN0=0x%08x ARM_DEBUG0=0x%08x ARM_DEBUG1=0x%08x\n",
		readl(i2c_dev->base + HW_CTL),
		readl(i2c_dev->base + CHNL_EN0),
		readl(i2c_dev->base + ARM_DEBUG0),
		readl(i2c_dev->base + ARM_DEBUG1));
}

static void sprd_i2c_hw_reset_fifo(struct sprd_i2c_hw *i2c_dev)
{
	writel(I2C_RST, i2c_dev->base + ADDR_RST);
}

static void sprd_i2c_hw_clear_ack(struct sprd_i2c_hw *i2c_dev)
{
	u32 status = readl(i2c_dev->base + I2C_STATUS);

	if (status & I2C_RX_ACK) {
		sprd_i2c_hw_reset_fifo(i2c_dev);
		writel(status & ~I2C_RX_ACK, i2c_dev->base + I2C_STATUS);
	}
}

static int sprd_i2c_hw_check_noack(struct sprd_i2c_hw *i2c_dev)
{
	u32 status = readl(i2c_dev->base + I2C_STATUS);

	if (status & I2C_RX_ACK) {
		dev_warn(&i2c_dev->adap.dev, "stale no-ack error in I2C_STATUS\n");
		sprd_i2c_hw_dump_reg(i2c_dev);
		writel(status & ~I2C_RX_ACK, i2c_dev->base + I2C_STATUS);
		sprd_i2c_hw_reset_fifo(i2c_dev);
		return -EIO;
	}

	return 0;
}

static void sprd_i2c_hw_set_clk(struct sprd_i2c_hw *i2c_dev, u32 freq)
{
	u32 apb_clk = i2c_dev->src_clk;
	u32 i2c_dvd = apb_clk / (4 * freq) - 1;
	u32 high, low, div0, div1;

	if (freq == I2C_CLK_3M4) {
		high = (((i2c_dvd - 1) << 1) * 3) / 10;
		low = (((i2c_dvd - 1) << 1) * 7) / 10;
	} else {
		high = ((i2c_dvd << 1) * 2) / 6;
		low = ((i2c_dvd << 1) * 3) / 6;
	}

	div0 = ((high & GENMASK(15, 0)) << 16) | (low & GENMASK(15, 0));
	div1 = (high & GENMASK(31, 16)) | ((low & GENMASK(31, 16)) >> 16);

	writel(div0, i2c_dev->base + ADDR_DVD0);
	writel(div1, i2c_dev->base + ADDR_DVD1);

	switch (freq) {
	case I2C_CLK_3M4:
		writel((18 * apb_clk) / 100000000, i2c_dev->base + ADDR_STA0_DVD);
		i2c_dev->write_wait_us = I2C_3M4_WRITE_WAIT_US;
		break;
	case I2C_CLK_1M:
		writel((8 * apb_clk) / 10000000, i2c_dev->base + ADDR_STA0_DVD);
		i2c_dev->write_wait_us = I2C_1M_WRITE_WAIT_US;
		break;
	case I2C_CLK_400K:
		writel((6 * apb_clk) / 10000000, i2c_dev->base + ADDR_STA0_DVD);
		i2c_dev->write_wait_us = I2C_400K_WRITE_WAIT_US;
		break;
	case I2C_CLK_100K:
	default:
		if (freq != I2C_CLK_100K)
			dev_warn(i2c_dev->dev,
				 "unsupported bus frequency %u, using 100kHz hold timing\n",
				 freq);
		writel((4 * apb_clk) / 1000000, i2c_dev->base + ADDR_STA0_DVD);
		i2c_dev->write_wait_us = I2C_100K_WRITE_WAIT_US;
		break;
	}
}

static void sprd_i2c_hw_enable(struct sprd_i2c_hw *i2c_dev)
{
	sprd_i2c_hw_clear_ack(i2c_dev);

	writel(I2C_DVD_OPT, i2c_dev->base + I2C_CTL);
	sprd_i2c_hw_set_clk(i2c_dev, i2c_dev->bus_freq);
	writel(I2C_DVD_OPT | I2C_EN | I2C_INT_EN, i2c_dev->base + I2C_CTL);
	writel(HW_CTL_VALUE, i2c_dev->base + HW_CTL);

	if (i2c_dev->bus_freq == I2C_CLK_3M4) {
		writel(I2C_HSMODE_CFG_DFT, i2c_dev->base + I2C_HSMODE_CFG);
		writel(readl(i2c_dev->base + I2C_CTL) | I2C_HS_MODE,
		       i2c_dev->base + I2C_CTL);
	}

	writel(PRIL_HIGH_APB, i2c_dev->base + HW_CHNL_PRIL);
}

static int sprd_i2c_hw_write(struct sprd_i2c_hw *i2c_dev, struct i2c_msg *msg)
{
	u32 cmd = ((u32)msg->addr << SLAVE_ADDR_SHIFT) |
		  ((u32)msg->buf[0] << REG_ADDR_SHIFT);
	u32 dbg, status;

	if (msg->len == 1) {
		writel(cmd, i2c_dev->base + ARM_RD_CMD);
		/* Let the command sync into the 26 MHz domain before polling */
		udelay(2);
		return 0;
	}

	writel(cmd, i2c_dev->base + ARM_CMD_WR);
	writel(msg->buf[1], i2c_dev->base + ARM_DAT_WR);

	usleep_range(i2c_dev->write_wait_us, i2c_dev->write_wait_us + 50);

	dbg = readl(i2c_dev->base + ARM_DEBUG1);
	if (!(dbg & CHNL_PENDING))
		return 0;

	status = readl(i2c_dev->base + I2C_STATUS);
	if (status & I2C_RX_ACK) {
		dev_err(&i2c_dev->adap.dev, "%sno ack error!\n",
			(dbg & CHNL_SEL_MASK) == CHNL_WRITE ? "" : "hw channel ");
		sprd_i2c_hw_dump_reg(i2c_dev);
		return -EIO;
	}

	if ((dbg & CHNL_SEL_MASK) == CHNL_WRITE) {
		dev_err(&i2c_dev->adap.dev, "bus error during write!\n");
		sprd_i2c_hw_dump_reg(i2c_dev);
		sprd_i2c_hw_reset_fifo(i2c_dev);
		return -EIO;
	}

	return 0;
}

static int sprd_i2c_hw_read(struct sprd_i2c_hw *i2c_dev, struct i2c_msg *msg)
{
	u32 data;
	int i, ret;

	for (i = 0; i < msg->len; i++) {
		ret = readl_poll_timeout_atomic(i2c_dev->base + ARM_RD_DATA,
						data, !(data & ARM_RD_CMD_BUSY),
						I2C_RD_POLL_US, I2C_RD_TIMEOUT_US);
		if (ret) {
			dev_err(&i2c_dev->adap.dev,
				"timed out reading register data (0x%08x)\n",
				data);
			sprd_i2c_hw_dump_reg(i2c_dev);
			return -ETIMEDOUT;
		}

		msg->buf[i] = data & 0xff;
	}

	return 0;
}

static int sprd_i2c_hw_xfer(struct i2c_adapter *adap, struct i2c_msg *msgs, int num)
{
	struct sprd_i2c_hw *i2c_dev = adap->algo_data;
	int i, ret;

	for (i = 0; i < num; i++) {
		struct i2c_msg *msg = &msgs[i];

		ret = sprd_i2c_hw_check_noack(i2c_dev);
		if (ret)
			return ret;

		if (msg->len == 0 || msg->len > 2) {
			dev_err(&adap->dev, "unsupported transfer length %u\n",
				msg->len);
			return -EINVAL;
		}

		if (msg->flags & I2C_M_RD)
			ret = sprd_i2c_hw_read(i2c_dev, msg);
		else
			ret = sprd_i2c_hw_write(i2c_dev, msg);

		sprd_i2c_hw_clear_ack(i2c_dev);
		if (ret)
			return ret;
	}

	return i;
}

static u32 sprd_i2c_hw_func(struct i2c_adapter *adap)
{
	return I2C_FUNC_I2C | I2C_FUNC_SMBUS_EMUL;
}

static const struct i2c_algorithm sprd_i2c_hw_algo = {
	.xfer = sprd_i2c_hw_xfer,
	.functionality = sprd_i2c_hw_func,
};

static int sprd_i2c_hw_clk_init(struct sprd_i2c_hw *i2c_dev)
{
	struct clk *clk_i2c, *clk_src, *clk_en;
	int ret;

	clk_i2c = devm_clk_get(i2c_dev->dev, "i2c");
	if (IS_ERR(clk_i2c))
		return dev_err_probe(i2c_dev->dev, PTR_ERR(clk_i2c),
				     "failed to get i2c clock\n");

	clk_src = devm_clk_get(i2c_dev->dev, "source");
	if (IS_ERR(clk_src))
		return dev_err_probe(i2c_dev->dev, PTR_ERR(clk_src),
				     "failed to get source clock\n");

	clk_en = devm_clk_get(i2c_dev->dev, "enable");
	if (IS_ERR(clk_en))
		return dev_err_probe(i2c_dev->dev, PTR_ERR(clk_en),
				     "failed to get enable clock\n");

	ret = clk_set_parent(clk_i2c, clk_src);
	if (ret)
		dev_warn(i2c_dev->dev, "failed to set i2c parent clock: %d\n", ret);

	i2c_dev->src_clk = clk_get_rate(clk_i2c);
	if (!i2c_dev->src_clk)
		i2c_dev->src_clk = I2C_SOURCE_CLK_26M;

	i2c_dev->clk_en = clk_en;
	i2c_dev->clk_i2c = clk_i2c;

	/*
	 * Keep the AON I2C gate and module clock enabled while active:
	 * TOPDVFS hardware autonomously drives PMIC writes over HW channels,
	 * and clocks are gated across deep sleep in syscore callbacks.
	 */
	ret = clk_prepare_enable(clk_en);
	if (ret)
		return dev_err_probe(i2c_dev->dev, ret,
				     "failed to enable gate clock\n");

	ret = devm_add_action_or_reset(i2c_dev->dev, sprd_i2c_hw_clk_disable, clk_en);
	if (ret)
		return ret;

	ret = clk_prepare_enable(clk_i2c);
	if (ret)
		return dev_err_probe(i2c_dev->dev, ret,
				     "failed to enable i2c clock\n");

	return devm_add_action_or_reset(i2c_dev->dev, sprd_i2c_hw_clk_disable, clk_i2c);
}

#ifdef CONFIG_PM_SLEEP
static int sprd_i2c_hw_syscore_suspend(void *data)
{
	struct sprd_i2c_hw *i2c_dev = data;
	u32 dbg;
	int ret;

	/*
	 * Wait briefly for any final TOPDVFS HW-channel transaction (e.g.
	 * big-cluster CPU_OFF ramp-down) to drain before gating AON I2C.
	 */
	ret = readl_poll_timeout_atomic(i2c_dev->base + ARM_DEBUG1, dbg,
					!(dbg & CHNL_PENDING),
					I2C_RD_POLL_US, 1000);
	if (ret) {
		dev_warn(i2c_dev->dev,
			 "HW channel still pending on suspend (ARM_DEBUG1=0x%08x), keeping clocks on\n",
			 dbg);
		i2c_dev->clks_gated = false;
		return 0;
	}

	clk_disable(i2c_dev->clk_i2c);
	clk_disable(i2c_dev->clk_en);
	i2c_dev->clks_gated = true;

	return 0;
}

static void sprd_i2c_hw_syscore_resume(void *data)
{
	struct sprd_i2c_hw *i2c_dev = data;
	int ret;

	if (!i2c_dev->clks_gated)
		return;

	ret = clk_enable(i2c_dev->clk_en);
	if (ret)
		dev_err(i2c_dev->dev, "failed to re-enable gate clock: %d\n", ret);

	ret = clk_enable(i2c_dev->clk_i2c);
	if (ret)
		dev_err(i2c_dev->dev, "failed to re-enable i2c clock: %d\n", ret);

	i2c_dev->clks_gated = false;
}

static const struct syscore_ops sprd_i2c_hw_syscore_ops = {
	.suspend = sprd_i2c_hw_syscore_suspend,
	.resume = sprd_i2c_hw_syscore_resume,
};
#endif

static int sprd_i2c_hw_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sprd_i2c_hw *i2c_dev;
	int id, irq, ret;

	i2c_dev = devm_kzalloc(dev, sizeof(*i2c_dev), GFP_KERNEL);
	if (!i2c_dev)
		return -ENOMEM;

	i2c_dev->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(i2c_dev->base))
		return PTR_ERR(i2c_dev->base);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	i2c_dev->dev = dev;
	i2c_dev->bus_freq = I2C_CLK_100K;
	of_property_read_u32(dev->of_node, "clock-frequency", &i2c_dev->bus_freq);

	ret = sprd_i2c_hw_clk_init(i2c_dev);
	if (ret)
		return ret;

	sprd_i2c_hw_enable(i2c_dev);

	i2c_set_adapdata(&i2c_dev->adap, i2c_dev);
	snprintf(i2c_dev->adap.name, sizeof(i2c_dev->adap.name), "sprd-i2c-hw");
	i2c_dev->adap.owner = THIS_MODULE;
	i2c_dev->adap.retries = 3;
	i2c_dev->adap.algo = &sprd_i2c_hw_algo;
	i2c_dev->adap.algo_data = i2c_dev;
	i2c_dev->adap.dev.parent = dev;
	i2c_dev->adap.dev.of_node = dev->of_node;

	platform_set_drvdata(pdev, i2c_dev);

	id = of_alias_get_id(dev->of_node, "i2c");
	if (id >= 0) {
		i2c_dev->adap.nr = id;
		ret = i2c_add_numbered_adapter(&i2c_dev->adap);
	} else {
		ret = i2c_add_adapter(&i2c_dev->adap);
	}
	if (ret)
		return dev_err_probe(dev, ret, "failed to add i2c adapter\n");

#ifdef CONFIG_PM_SLEEP
	i2c_dev->syscore.ops = &sprd_i2c_hw_syscore_ops;
	i2c_dev->syscore.data = i2c_dev;
	register_syscore(&i2c_dev->syscore);
#endif

	return 0;
}

static void sprd_i2c_hw_remove(struct platform_device *pdev)
{
	struct sprd_i2c_hw *i2c_dev = platform_get_drvdata(pdev);

#ifdef CONFIG_PM_SLEEP
	unregister_syscore(&i2c_dev->syscore);
#endif
	i2c_del_adapter(&i2c_dev->adap);
}

static const struct of_device_id sprd_i2c_hw_of_match[] = {
	{ .compatible = "sprd,ums512-hw-i2c" },
	{ }
};
MODULE_DEVICE_TABLE(of, sprd_i2c_hw_of_match);

static struct platform_driver sprd_i2c_hw_driver = {
	.probe = sprd_i2c_hw_probe,
	.remove = sprd_i2c_hw_remove,
	.driver = {
		.name = "sprd-i2c-hw",
		.of_match_table = sprd_i2c_hw_of_match,
	},
};
module_platform_driver(sprd_i2c_hw_driver);

MODULE_DESCRIPTION("Unisoc UMS512 r9p0 HW-channel I2C driver");
MODULE_LICENSE("GPL");
