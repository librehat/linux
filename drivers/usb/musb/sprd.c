// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2024 Otto Pflüger
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/processor.h>
#include <linux/regulator/consumer.h>
#include <linux/timer.h>
#include <linux/usb/role.h>
#include <linux/workqueue.h>
#include "musb_core.h"
#include "sprd_dma.h"

struct sprd_glue {
	struct device *dev;
	struct musb *musb;
	struct platform_device *musb_pdev;
	struct phy *phy;
	struct clk *clk;
	enum usb_role role;
	enum usb_role role_suspended;
	bool suspended;
	bool clk_enabled;
	bool rpm_active;
	struct mutex role_lock;
	struct usb_role_switch *role_sw;
	struct regulator *vbus;
};

static int __sprd_otg_switch_set_locked(struct sprd_glue *glue,
					enum usb_role role)
{
	struct musb *musb = glue->musb;
	unsigned long flags;
	u8 devctl, power;
	int ret;

	lockdep_assert_held(&glue->role_lock);

	if (role == glue->role)
		return 0;

	if (role != USB_ROLE_NONE && !glue->rpm_active) {
		ret = pm_runtime_resume_and_get(musb->controller);
		if (ret < 0)
			return ret;
		glue->rpm_active = true;
	}

	if (glue->role != USB_ROLE_NONE) {
		devctl = musb_readb(musb->mregs, MUSB_DEVCTL);

		/*
		 * Detach before dropping session / PHY power: an out-of-band
		 * TCPM switch or system suspend (after MUSB IRQs are masked)
		 * will not deliver a hardware disconnect IRQ to the gadget or
		 * host stack, leaving USB network TX timers active after clocks
		 * are gated.
		 */
		if (glue->role == USB_ROLE_HOST) {
			spin_lock_irqsave(&musb->lock, flags);
			if (musb->port1_status & USB_PORT_STAT_ENABLE)
				musb_root_disconnect(musb);
			spin_unlock_irqrestore(&musb->lock, flags);
		} else if (glue->role == USB_ROLE_DEVICE) {
			power = musb_readb(musb->mregs, MUSB_POWER);
			power &= ~MUSB_POWER_SOFTCONN;
			musb_writeb(musb->mregs, MUSB_POWER, power);
			spin_lock_irqsave(&musb->lock, flags);
			musb_g_disconnect(musb);
			spin_unlock_irqrestore(&musb->lock, flags);
		}

		/* force disconnect */
		musb->is_active = 0;
		devctl &= ~MUSB_DEVCTL_SESSION;
		musb_writeb(musb->mregs, MUSB_DEVCTL, devctl);
		phy_power_off(glue->phy);
		/* wait for disconnect event */
		msleep(20);
		/* drop VBUS if we were sourcing it as host */
		if (glue->role == USB_ROLE_HOST && glue->vbus)
			regulator_disable(glue->vbus);
	}

	switch (role) {
	case USB_ROLE_HOST:
		if (glue->vbus) {
			ret = regulator_enable(glue->vbus);
			if (ret)
				dev_err(glue->dev,
					"failed to enable vbus: %d\n", ret);
		}
		musb_set_state(musb, OTG_STATE_A_IDLE);
		MUSB_HST_MODE(musb);
		phy_power_on(glue->phy);
		phy_set_mode(glue->phy, PHY_MODE_USB_HOST);
		musb_start(musb);
		musb->is_active = 1;
		musb_writeb(musb->mregs, MUSB_DEVCTL,
			    musb_readb(musb->mregs, MUSB_DEVCTL) |
			    MUSB_DEVCTL_SESSION);
		break;
	case USB_ROLE_DEVICE:
		MUSB_DEV_MODE(musb);
		phy_power_on(glue->phy);
		phy_set_mode(glue->phy, PHY_MODE_USB_DEVICE);
		/*
		 * UMS512 PHY force-asserts VBUS with no session edge, so start
		 * the controller and assert peripheral session. Only assert the
		 * D+ pullup once a gadget driver has enabled softconnect.
		 */
		musb_start(musb);
		musb->is_active = 1;
		musb_set_state(musb, OTG_STATE_B_PERIPHERAL);
		musb_writeb(musb->mregs, MUSB_DEVCTL,
			    musb_readb(musb->mregs, MUSB_DEVCTL) |
			    MUSB_DEVCTL_SESSION);
		power = musb_readb(musb->mregs, MUSB_POWER) |
			MUSB_POWER_HSENAB;
		if (musb->softconnect)
			power |= MUSB_POWER_SOFTCONN;
		musb_writeb(musb->mregs, MUSB_POWER, power);
		break;
	case USB_ROLE_NONE:
	default:
		/*
		 * Let musb_pm_runtime_check_session() observe SESSION=0 and
		 * drop any session runtime PM reference it acquired.
		 */
		schedule_delayed_work(&musb->irq_work, 0);
		if (glue->rpm_active) {
			glue->rpm_active = false;
			pm_runtime_put_autosuspend(musb->controller);
		}
		/* keep phy turned off */
		break;
	}

	glue->role = role;

	return 0;
}

static int sprd_otg_switch_set(struct sprd_glue *glue, enum usb_role role)
{
	int ret;

	mutex_lock(&glue->role_lock);

	/*
	 * TCPM (sc2730-pd) runs on an unfreezable kthread worker and may fire
	 * role switches while MUSB is suspended and clock-gated. Defer them
	 * until sprd_musb_complete().
	 */
	if (glue->suspended) {
		glue->role_suspended = role;
		mutex_unlock(&glue->role_lock);
		return 0;
	}

	ret = __sprd_otg_switch_set_locked(glue, role);

	mutex_unlock(&glue->role_lock);

	return ret;
}

static int musb_usb_role_sx_set(struct usb_role_switch *sw, enum usb_role role)
{
	return sprd_otg_switch_set(usb_role_switch_get_drvdata(sw), role);
}

static enum usb_role musb_usb_role_sx_get(struct usb_role_switch *sw)
{
	struct sprd_glue *glue = usb_role_switch_get_drvdata(sw);
	enum usb_role role;

	mutex_lock(&glue->role_lock);
	role = glue->suspended ? glue->role_suspended : glue->role;
	mutex_unlock(&glue->role_lock);

	return role;
}

static int sprd_otg_switch_init(struct sprd_glue *glue)
{
	struct usb_role_switch_desc role_sx_desc = { 0 };

	role_sx_desc.set = musb_usb_role_sx_set;
	role_sx_desc.get = musb_usb_role_sx_get;
	role_sx_desc.allow_userspace_control = true;
	role_sx_desc.fwnode = dev_fwnode(glue->dev);
	role_sx_desc.udc = glue->musb->controller;
	role_sx_desc.driver_data = glue;
	glue->role_sw = usb_role_switch_register(glue->musb->controller,
						 &role_sx_desc);

	return PTR_ERR_OR_ZERO(glue->role_sw);
}

static void sprd_otg_switch_exit(struct sprd_glue *glue)
{
	return usb_role_switch_unregister(glue->role_sw);
}

static irqreturn_t sprd_musb_interrupt(int irq, void *__hci)
{
	unsigned long flags;
	irqreturn_t retval = IRQ_NONE;
	struct musb *musb = __hci;
	u32 int_dma;

	spin_lock_irqsave(&musb->lock, flags);
	musb->int_usb = musb_readb(musb->mregs, MUSB_INTRUSB) &
			musb_readb(musb->mregs, MUSB_INTRUSBE);
	musb->int_rx = musb_readw(musb->mregs, MUSB_INTRRX) &
		       musb_readw(musb->mregs, MUSB_INTRRXE);
	musb->int_tx = musb_readw(musb->mregs, MUSB_INTRTX) &
		       musb_readw(musb->mregs, MUSB_INTRTXE);

	int_dma = musb_readl(musb->mregs, MUSB_DMA_INTR_MASK_STATUS);

	if (musb->int_usb || musb->int_tx || musb->int_rx)
		retval = musb_interrupt(musb);

	if (int_dma)
		retval |= sprd_musb_dma_interrupt(musb, int_dma);

	spin_unlock_irqrestore(&musb->lock, flags);

	return retval;
}

static int sprd_musb_set_mode(struct musb *musb, u8 mode)
{
	struct device *dev = musb->controller;
	struct sprd_glue *glue = dev_get_drvdata(dev->parent);
	enum usb_role new_role;

	switch (mode) {
	case MUSB_HOST:
		new_role = USB_ROLE_HOST;
		break;
	case MUSB_PERIPHERAL:
		new_role = USB_ROLE_DEVICE;
		break;
	case MUSB_OTG:
		sprd_otg_switch_set(glue, USB_ROLE_NONE);
		if (!glue->role_sw)
			return sprd_otg_switch_init(glue);
		return 0;
	default:
		dev_err(glue->dev, "Invalid mode request\n");
		return -EINVAL;
	}

	sprd_otg_switch_set(glue, new_role);

	return 0;
}

static int sprd_musb_init(struct musb *musb)
{
	struct device *dev = musb->controller;
	struct sprd_glue *glue = dev_get_drvdata(dev->parent);

	glue->musb = musb;
	musb->phy = glue->phy;
	musb->is_host = false;
	musb->isr = sprd_musb_interrupt;

	return phy_init(glue->phy);
}

static int sprd_musb_exit(struct musb *musb)
{
	struct device *dev = musb->controller;
	struct sprd_glue *glue = dev_get_drvdata(dev->parent);

	sprd_otg_switch_set(glue, USB_ROLE_NONE);
	if (glue->role_sw)
		sprd_otg_switch_exit(glue);
	phy_exit(glue->phy);
	mutex_lock(&glue->role_lock);
	if (glue->clk_enabled) {
		clk_disable_unprepare(glue->clk);
		glue->clk_enabled = false;
	}
	mutex_unlock(&glue->role_lock);

	return 0;
}

static void sprd_musb_dma_pause(void __iomem *mregs)
{
	int cnt = 262144;
	u32 pause;

	/* Pause DMA during PIO FIFO access to prevent losing TX bytes on UMS512. */
	writel_relaxed(0x1, mregs + MUSB_DMA_PAUSE);
	do {
		pause = readl_relaxed(mregs + MUSB_DMA_PAUSE);
		if (pause & BIT(16))
			break;
		cpu_relax();
	} while (cnt-- > 0);
}

static void sprd_musb_dma_unpause(void __iomem *mregs)
{
	writel_relaxed(0x0, mregs + MUSB_DMA_PAUSE);
}

static void sprd_musb_write_fifo(struct musb_hw_ep *hw_ep, u16 len,
				 const u8 *src)
{
	struct musb *musb = hw_ep->musb;
	void __iomem *fifo = hw_ep->fifo;

	if (unlikely(len == 0))
		return;

	sprd_musb_dma_pause(musb->mregs);

	dev_dbg(musb->controller, "%cX ep%d fifo %p count %d buf %p\n",
		'T', hw_ep->epnum, fifo, len, src);

	/* we can't assume unaligned reads work */
	if (likely((0x01 & (unsigned long)src) == 0)) {
		u16 index = 0;

		/* best case is 32bit-aligned source address */
		if ((0x02 & (unsigned long)src) == 0) {
			if (len >= 4) {
				iowrite32_rep(fifo, src + index, len >> 2);
				index += len & ~0x03;
			}
			if (len & 0x02) {
				__raw_writew(*(u16 *)&src[index], fifo);
				index += 2;
			}
		} else {
			if (len >= 2) {
				iowrite16_rep(fifo, src + index, len >> 1);
				index += len & ~0x01;
			}
		}
		if (len & 0x01)
			__raw_writeb(src[index], fifo);
	} else {
		/* byte aligned */
		iowrite8_rep(fifo, src, len);
	}

	sprd_musb_dma_unpause(musb->mregs);
}

static void sprd_musb_read_fifo(struct musb_hw_ep *hw_ep, u16 len, u8 *dst)
{
	struct musb *musb = hw_ep->musb;
	void __iomem *fifo = hw_ep->fifo;

	if (unlikely(len == 0))
		return;

	sprd_musb_dma_pause(musb->mregs);

	dev_dbg(musb->controller, "%cX ep%d fifo %p count %d buf %p\n",
		'R', hw_ep->epnum, fifo, len, dst);

	/* we can't assume unaligned writes work */
	if (likely((0x01 & (unsigned long)dst) == 0)) {
		u16 index = 0;

		/* best case is 32bit-aligned destination address */
		if ((0x02 & (unsigned long)dst) == 0) {
			if (len >= 4) {
				ioread32_rep(fifo, dst, len >> 2);
				index = len & ~0x03;
			}
			if (len & 0x02) {
				*(u16 *)&dst[index] = __raw_readw(fifo);
				index += 2;
			}
		} else {
			if (len >= 2) {
				ioread16_rep(fifo, dst, len >> 1);
				index = len & ~0x01;
			}
		}
		if (len & 0x01)
			dst[index] = __raw_readb(fifo);
	} else {
		/* byte aligned */
		ioread8_rep(fifo, dst, len);
	}

	sprd_musb_dma_unpause(musb->mregs);
}

static const struct musb_platform_ops sprd_musb_ops = {
	.quirks = MUSB_DMA_SPRD | MUSB_G_NO_SKB_RESERVE,
	.init = sprd_musb_init,
	.exit = sprd_musb_exit,
	.read_fifo = sprd_musb_read_fifo,
	.write_fifo = sprd_musb_write_fifo,
	.dma_init = sprd_musb_dma_controller_create,
	.dma_exit = sprd_musb_dma_controller_destroy,
	.set_mode = sprd_musb_set_mode,
};

#define SPRD_MUSB_MAX_EP_NUM	16
#define SPRD_MUSB_RAM_BITS	13

static struct musb_fifo_cfg sprd_musb_mode_cfg[] = {
	MUSB_EP_FIFO_DOUBLE(1, FIFO_TX, 512),
	MUSB_EP_FIFO_SINGLE(1, FIFO_RX, 512),
	MUSB_EP_FIFO_DOUBLE(2, FIFO_TX, 512),
	MUSB_EP_FIFO_DOUBLE(2, FIFO_RX, 512),
	MUSB_EP_FIFO_DOUBLE(3, FIFO_TX, 512),
	MUSB_EP_FIFO_DOUBLE(3, FIFO_RX, 512),
	MUSB_EP_FIFO_DOUBLE(4, FIFO_TX, 512),
	MUSB_EP_FIFO_DOUBLE(4, FIFO_RX, 512),
	MUSB_EP_FIFO_SINGLE(5, FIFO_TX, 1024),
	MUSB_EP_FIFO_SINGLE(5, FIFO_RX, 4096),
	MUSB_EP_FIFO_DOUBLE(6, FIFO_TX, 1024),
	MUSB_EP_FIFO_DOUBLE(6, FIFO_RX, 512),
	MUSB_EP_FIFO_DOUBLE(7, FIFO_TX, 1024),
	MUSB_EP_FIFO_DOUBLE(7, FIFO_RX, 512),
	MUSB_EP_FIFO_DOUBLE(8, FIFO_TX, 1024),
	MUSB_EP_FIFO_DOUBLE(8, FIFO_RX, 512),
	MUSB_EP_FIFO_DOUBLE(9, FIFO_TX, 1024),
	MUSB_EP_FIFO_DOUBLE(9, FIFO_RX, 512),
	MUSB_EP_FIFO_DOUBLE(10, FIFO_TX, 512),
	MUSB_EP_FIFO_DOUBLE(10, FIFO_RX, 512),
	MUSB_EP_FIFO_DOUBLE(11, FIFO_TX, 512),
	MUSB_EP_FIFO_DOUBLE(11, FIFO_RX, 512),
	MUSB_EP_FIFO_DOUBLE(12, FIFO_TX, 512),
	MUSB_EP_FIFO_DOUBLE(12, FIFO_RX, 512),
	MUSB_EP_FIFO_DOUBLE(13, FIFO_TX, 8),
	MUSB_EP_FIFO_DOUBLE(13, FIFO_RX, 8),
	MUSB_EP_FIFO_DOUBLE(14, FIFO_TX, 8),
	MUSB_EP_FIFO_DOUBLE(14, FIFO_RX, 8),
	MUSB_EP_FIFO_DOUBLE(15, FIFO_TX, 8),
	MUSB_EP_FIFO_DOUBLE(15, FIFO_RX, 8),
};

static const struct musb_hdrc_config sprd_musb_hdrc_config = {
	.fifo_cfg = sprd_musb_mode_cfg,
	.fifo_cfg_size = ARRAY_SIZE(sprd_musb_mode_cfg),
	.multipoint = true,
	.dyn_fifo = true,
	.num_eps = SPRD_MUSB_MAX_EP_NUM,
	.ram_bits = SPRD_MUSB_RAM_BITS,
};

static const struct platform_device_info sprd_dev_info = {
	.name = "musb-hdrc",
	.id = PLATFORM_DEVID_AUTO,
	.dma_mask = DMA_BIT_MASK(36),
};

static int sprd_musb_probe(struct platform_device *pdev)
{
	struct musb_hdrc_platform_data *pdata;
	struct sprd_glue *glue;
	struct platform_device_info pinfo;
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	int ret;

	glue = devm_kzalloc(dev, sizeof(*glue), GFP_KERNEL);
	if (!glue)
		return -ENOMEM;

	glue->dev = dev;
	pdata = devm_kzalloc(dev, sizeof(*pdata), GFP_KERNEL);
	if (!pdata)
		return -ENOMEM;

	ret = of_platform_populate(np, NULL, NULL, dev);
	if (ret)
		return dev_err_probe(dev, ret,
				"failed to create child devices at %p\n", np);

	glue->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(glue->clk))
		return dev_err_probe(dev, PTR_ERR(glue->clk),
				"failed to get clock\n");

	pdata->config = &sprd_musb_hdrc_config;
	pdata->platform_ops = &sprd_musb_ops;
	pdata->mode = usb_get_dr_mode(dev);

	if (IS_ENABLED(CONFIG_USB_MUSB_HOST))
		pdata->mode = USB_DR_MODE_HOST;
	else if (IS_ENABLED(CONFIG_USB_MUSB_GADGET))
		pdata->mode = USB_DR_MODE_PERIPHERAL;

	glue->role = USB_ROLE_NONE;
	ret = devm_mutex_init(dev, &glue->role_lock);
	if (ret)
		return ret;

	glue->phy = devm_of_phy_get_by_index(dev, dev->of_node, 0);
	if (IS_ERR(glue->phy)) {
		return dev_err_probe(dev, PTR_ERR(glue->phy),
			"failed to get phy\n");
	}

	/*
	 * Optional VBUS supply for host mode. On boards with a TCPM the PD
	 * block drives VBUS instead, so absence is not an error.
	 */
	glue->vbus = devm_regulator_get_optional(dev, "vbus");
	if (IS_ERR(glue->vbus)) {
		ret = PTR_ERR(glue->vbus);
		if (ret == -EPROBE_DEFER)
			return dev_err_probe(dev, ret, "failed to get vbus\n");
		glue->vbus = NULL;
	}

	platform_set_drvdata(pdev, glue);

	ret = clk_prepare_enable(glue->clk);
	if (ret)
		return ret;
	glue->clk_enabled = true;

	pinfo = sprd_dev_info;
	pinfo.parent = dev;
	pinfo.res = pdev->resource;
	pinfo.num_res = pdev->num_resources;
	pinfo.data = pdata;
	pinfo.size_data = sizeof(*pdata);
	pinfo.fwnode = of_fwnode_handle(np);
	pinfo.of_node_reused = true;

	glue->musb_pdev = platform_device_register_full(&pinfo);
	if (IS_ERR(glue->musb_pdev)) {
		ret = PTR_ERR(glue->musb_pdev);
		dev_err(dev, "failed to register musb device: %d\n", ret);
		goto err_device_register;
	}

	return 0;

err_device_register:
	clk_disable_unprepare(glue->clk);
	glue->clk_enabled = false;

	return ret;
}

static void sprd_musb_remove(struct platform_device *pdev)
{
	struct sprd_glue *glue = platform_get_drvdata(pdev);

	platform_device_unregister(glue->musb_pdev);
}

/*
 * Leaving the phy powered and the session asserted across suspend keeps the SoC
 * out of deep sleep. Drop the role for the duration of suspend and restore it
 * on resume.
 */
static int sprd_musb_suspend(struct device *dev)
{
	struct sprd_glue *glue = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&glue->role_lock);
	glue->role_suspended = glue->role;
	if (glue->musb && glue->role != USB_ROLE_NONE) {
		ret = __sprd_otg_switch_set_locked(glue, USB_ROLE_NONE);
		if (ret) {
			glue->role_suspended = USB_ROLE_NONE;
			mutex_unlock(&glue->role_lock);
			return ret;
		}
	}
	glue->suspended = true;
	mutex_unlock(&glue->role_lock);

	if (glue->musb) {
		struct musb *musb = glue->musb;

		musb->flush_irq_work = true;
		while (flush_delayed_work(&musb->irq_work))
			;
		musb->flush_irq_work = false;
		cancel_delayed_work_sync(&musb->finish_resume_work);
		cancel_delayed_work_sync(&musb->deassert_reset_work);
		cancel_delayed_work_sync(&musb->gadget_work);
		timer_delete_sync(&musb->otg_timer);
	}

	mutex_lock(&glue->role_lock);
	if (glue->clk_enabled) {
		clk_disable_unprepare(glue->clk);
		glue->clk_enabled = false;
	}
	mutex_unlock(&glue->role_lock);

	return 0;
}

static int sprd_musb_resume(struct device *dev)
{
	struct sprd_glue *glue = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&glue->role_lock);
	if (!glue->clk_enabled) {
		ret = clk_prepare_enable(glue->clk);
		if (!ret)
			glue->clk_enabled = true;
	}
	/*
	 * Keep glue->suspended set until sprd_musb_complete() so neither
	 * sc2730-pd nor child musb_resume() races role restoration.
	 */
	mutex_unlock(&glue->role_lock);

	return ret;
}

static void sprd_musb_complete(struct device *dev)
{
	struct sprd_glue *glue = dev_get_drvdata(dev);
	enum usb_role role;
	int ret;

	mutex_lock(&glue->role_lock);
	if (!glue->suspended) {
		mutex_unlock(&glue->role_lock);
		return;
	}

	role = glue->role_suspended;
	glue->role_suspended = USB_ROLE_NONE;
	glue->suspended = false;

	if (glue->musb && glue->clk_enabled && role != USB_ROLE_NONE) {
		ret = __sprd_otg_switch_set_locked(glue, role);
		if (ret)
			dev_err(dev, "failed to restore USB role %d: %d\n",
				role, ret);
	}
	mutex_unlock(&glue->role_lock);
}

static const struct dev_pm_ops sprd_musb_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(sprd_musb_suspend, sprd_musb_resume)
	.complete = pm_sleep_ptr(sprd_musb_complete),
};

#ifdef CONFIG_OF
static const struct of_device_id sprd_musb_match[] = {
	{ .compatible = "sprd,musb" },
	{ }
};
MODULE_DEVICE_TABLE(of, sprd_musb_match);
#endif

static struct platform_driver sprd_musb_driver = {
	.probe = sprd_musb_probe,
	.remove = sprd_musb_remove,
	.driver = {
		   .name = "musb-sprd",
		   .pm = pm_sleep_ptr(&sprd_musb_pm_ops),
		   .of_match_table = of_match_ptr(sprd_musb_match),
	},
};

module_platform_driver(sprd_musb_driver);

MODULE_DESCRIPTION("Unisoc MUSB Glue Layer");
MODULE_LICENSE("GPL v2");
