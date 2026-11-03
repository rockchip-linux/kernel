// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for ROCKCHIP Integrated FEPHYs
 *
 * Copyright (c) 2025, Rockchip Electronics Co., Ltd.
 *
 * David Wu <david.wu@rock-chips.com>
 */

#include <linux/clk.h>
#include <linux/capability.h>
#include <linux/etherdevice.h>
#include <linux/ethtool.h>
#include <linux/kernel.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mii.h>
#include <linux/netdevice.h>
#include <linux/nvmem-consumer.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/phy.h>
#include <linux/regmap.h>

#define INTERNAL_FEPHY_ID			0x06808101

#define MII_INTERNAL_CTRL_STATUS		17
#define SMI_ADDR_CFGCNTL			20
#define SMI_ADDR_TSTREAD1			21
#define SMI_ADDR_TSTREAD2			22
#define SMI_ADDR_TSTWRITE			23
#define MII_LED_CTRL				25
#define MII_INT_STATUS				29
#define MII_INT_MASK				30
#define MII_SPECIAL_CONTROL_STATUS		31

#define MII_AUTO_MDIX_EN			BIT(7)
#define MII_MDIX_EN				BIT(6)

#define MII_WOL_INT_EN				GENMASK(11, 9)

#define CFGCNTL_WRITE_ADDR			0
#define CFGCNTL_READ_ADDR			5
#define CFGCNTL_GROUP_SEL			11
#define CFGCNTL_RD				(BIT(15) | BIT(10))
#define CFGCNTL_WR				(BIT(14) | BIT(10))

#define CFGCNTL_WRITE(group, reg)		(CFGCNTL_WR | ((group) << CFGCNTL_GROUP_SEL) \
						| ((reg) << CFGCNTL_WRITE_ADDR))
#define CFGCNTL_READ(group, reg)		(CFGCNTL_RD | ((group) << CFGCNTL_GROUP_SEL) \
						| ((reg) << CFGCNTL_READ_ADDR))

#define GAIN_PRE				GENMASK(5, 2)

#define MDIX_OFFSET_MIN				-5
#define MDI_OFFSET_MAX				3

#define DEFAULT_TXAMP				0x9
#define DEFAULT_TXAMP_VARIANT_1			0xf
#define TXAMP_FIELD				GENMASK(4, 0)

enum rockchip_fephy_version {
	RK_FEPHY_VERSION0 = 0,
	RK_FEPHY_VERSION1
};

enum rockchip_fephy_variant {
	FEPHY_VARIANT_DEFAULT = 0,
	FEPHY_VARIANT_1 = 1,
};

enum {
	GROUP_CFG0 = 0,
	GROUP_WOL,
	GROUP_CFG0_READ,
	GROUP_BIST,
	GROUP_AFE,
	GROUP_CFG1
};

struct rockchip_fephy_priv {
	struct phy_device *phydev;
	unsigned int clk_rate;
	struct clk *pclk;
	int old_link;
	int wol_irq;
	int txamp;
	int mdi_offset;
	int mdix_offset;
	int current_group;
	struct regmap *regs;
	bool idle;
	/* Runtime control for the V1 low-power delayed-work state machine. */
	bool low_power_enable;
	bool wol_irq_enabled;
	enum rockchip_fephy_variant variant;
	/* Set while suspending: blocks (re-)arming of service_task so the
	 * low-power polling and its GRF writes stay stopped across system
	 * suspend, even if the phy state machine still fires
	 * link_change_notify() during the late suspend stages.
	 */
	bool suspending;
	/* Protects phydev, group regs and low-power state vs irq/work/notify */
	struct mutex lock;
	struct delayed_work service_task;
	enum rockchip_fephy_version version;
};

/* Return the register value in *value on success (0), or a negative
 * errno otherwise. The combined GROUP_CFG0 value can have bit 31 set,
 * so it must not be returned as a signed int: callers would mistake a
 * valid read for an error.
 */
static int rockchip_fephy_group_read(struct phy_device *phydev, u8 group,
				     u32 reg, u32 *value)
{
	u32 result;
	int ret, val;

	ret = phy_write(phydev, SMI_ADDR_CFGCNTL, CFGCNTL_READ(group, reg));
	if (ret)
		return ret;

	val = phy_read(phydev, SMI_ADDR_TSTREAD1);
	if (val < 0)
		return val;
	result = val;

	if (!group) {
		val = phy_read(phydev, SMI_ADDR_TSTREAD2);
		if (val < 0)
			return val;

		result |= (u32)val << 16;
	}

	*value = result;
	return 0;
}

static int rockchip_fephy_group_write(struct phy_device *phydev, u8 group,
				      u32 reg, u16 val)
{
	int ret;

	ret = phy_write(phydev, SMI_ADDR_TSTWRITE, val);
	if (ret)
		return ret;

	return phy_write(phydev, SMI_ADDR_CFGCNTL, CFGCNTL_WRITE(group, reg));
}

static int rockchip_fephy_get_txamp_from_nvmem(struct phy_device *phydev,
					       struct rockchip_fephy_priv *priv)
{
	unsigned char *buf;
	struct nvmem_cell *cell;
	int txamp_type;
	size_t len;

	cell = nvmem_cell_get(&phydev->mdio.dev, "txamp");
	if (IS_ERR(cell)) {
		phydev_err(phydev, "failed to get txamp cell: %ld, use default\n",
			   PTR_ERR(cell));
		return -EINVAL;
	}

	buf = nvmem_cell_read(cell, &len);
	nvmem_cell_put(cell);
	if (IS_ERR(buf)) {
		phydev_err(phydev, "failed to get nvmem buf, use default\n");
		return -EINVAL;
	}

	if (len == 2) {
		priv->txamp = buf[0] & TXAMP_FIELD;
		txamp_type = buf[1];
		/* For some cases, if it's an odd number, add 3 */
		if (txamp_type == 0x8 && (priv->txamp & 1))
			priv->txamp += 3;
		/* Keep the increment from overflowing the 5-bit field */
		priv->txamp = min_t(int, priv->txamp, TXAMP_FIELD);
		kfree(buf);
		return 0;
	}

	kfree(buf);
	return -EINVAL;
}

static int rockchip_fephy_get_adc_offset_from_nvmem(struct phy_device *phydev,
						    struct rockchip_fephy_priv *priv)
{
	unsigned char *buf;
	struct nvmem_cell *cell;
	size_t len;

	cell = nvmem_cell_get(&phydev->mdio.dev, "adc_offset");
	if (IS_ERR(cell)) {
		phydev_err(phydev, "failed to get offset cell: %ld, use default\n",
			   PTR_ERR(cell));
		return -EINVAL;
	}

	buf = nvmem_cell_read(cell, &len);
	nvmem_cell_put(cell);
	if (IS_ERR(buf)) {
		phydev_err(phydev, "failed to get nvmem buf, use default\n");
		return -EINVAL;
	}

	if (len == 2) {
		priv->mdi_offset = buf[0] & 0x7f;
		priv->mdix_offset = buf[1] & 0x7f;
		kfree(buf);
		return 0;
	}

	kfree(buf);
	return -EINVAL;
}

static int rockchip_fephy_fix_offset_v0(struct phy_device *phydev)
{
	struct rockchip_fephy_priv *priv = phydev->priv;
	int offset, mdi_offset, mdix_offset, sum;
	int mdi_fix, mdix_fix;
	int ret = 0, reg;

	mdi_offset = (priv->mdi_offset < 0x40) ? priv->mdi_offset : (priv->mdi_offset - 0x80);
	mdix_offset = (priv->mdix_offset < 0x40) ? priv->mdix_offset : (priv->mdix_offset - 0x80);

	sum = mdi_offset + mdix_offset;
	/* Balance to smaller side */
	offset = ((sum >= 0) ? (sum + 1) : sum) / 2;
	offset -= (MDI_OFFSET_MAX + MDIX_OFFSET_MIN) / 2;
	mdi_fix = mdi_offset - offset;
	mdix_fix = mdix_offset - offset;
	if (mdi_fix > MDI_OFFSET_MAX || mdi_fix < MDIX_OFFSET_MIN ||
	    mdix_fix > MDI_OFFSET_MAX || mdix_fix < MDIX_OFFSET_MIN) {
		reg = phy_read(phydev, MII_INTERNAL_CTRL_STATUS);
		if (reg < 0)
			return reg;

		if ((abs(mdi_offset)) <= abs(mdix_offset)) {
			offset = mdi_offset;
			/* Force MDI */
			reg &= ~(MII_MDIX_EN | MII_AUTO_MDIX_EN);
		} else {
			offset = mdix_offset;
			/* Force MDIX */
			reg &= ~MII_AUTO_MDIX_EN;
			reg |= MII_MDIX_EN;
		}

		ret = phy_write(phydev, MII_INTERNAL_CTRL_STATUS, reg);
		if (ret)
			return ret;

		/* The forced-mode offset must stay within the valid
		 * correction range; clamp it in case the nvmem calibration
		 * value is out of range.
		 */
		offset = clamp(offset, MDIX_OFFSET_MIN, MDI_OFFSET_MAX);
	}

	offset = (offset >= 0) ? offset : (offset + 0x80);
	offset &= 0x7f;
	ret = regmap_write(priv->regs, 0xC0, 0xFFFF0000 | offset);
	if (ret)
		return ret;

	return regmap_write(priv->regs, 0xA0, 0xFFFF0008);
}

static int rockchip_fephy_fix_offset_v1(struct phy_device *phydev)
{
	struct rockchip_fephy_priv *priv = phydev->priv;
	int val;
	int ret;

	priv->mdi_offset &= 0x7f;
	priv->mdix_offset &= 0x7f;
	val = 0xFFFF0000 | (priv->mdi_offset | (priv->mdix_offset << 8));
	ret = regmap_write(priv->regs, 0xB4, val);
	if (ret)
		return ret;

	return regmap_write(priv->regs, 0xA0, 0xFFFF0008);
}

static void rockchip_fephy_queue_service_task(struct rockchip_fephy_priv *priv,
					      unsigned long delay);

static int rockchip_fephy_enable_low_power_state(struct phy_device *phydev, bool enable)
{
	struct rockchip_fephy_priv *priv = phydev->priv;
	int ret;

	if (enable)
		ret = regmap_write(priv->regs, 0xb0, 0xffff801f);
	else
		ret = regmap_write(priv->regs, 0xb0, 0xffff01f0);
	if (ret) {
		phydev_err(phydev, "failed to %s low power state: %d\n",
			   enable ? "enable" : "disable", ret);
		return ret;
	}

	priv->idle = enable;

	return 0;
}

static int rockchip_fephy_config_init(struct phy_device *phydev)
{
	struct rockchip_fephy_priv *priv = phydev->priv;
	u32 val, sel;
	int ret;

	if (!priv || !priv->phydev)
		return -ENODEV;

	if (priv->variant == FEPHY_VARIANT_1) {
		/* spare<11> = 0 */
		if (rockchip_fephy_group_read(phydev, GROUP_AFE, 0x1b, &sel))
			phydev_warn(phydev, "read AFE 0x1b failed\n");
		else if (rockchip_fephy_group_write(phydev, GROUP_AFE, 0x1b,
						    (u16)(sel & ~BIT(11))))
			phydev_warn(phydev, "clear spare<11> failed\n");
	}

	/* LED Control, default:0x7f */
	ret = phy_write(phydev, MII_LED_CTRL, 0x7aa);
	if (ret)
		return ret;

	/* off-energy level0 threshold */
	ret = rockchip_fephy_group_write(phydev, GROUP_CFG0, 0xa, 0x6664);
	if (ret)
		return ret;

	/* 100M amplitude control: update only the txamp field */
	ret = rockchip_fephy_group_read(phydev, GROUP_CFG0, 0x18, &val);
	if (ret)
		return ret;
	ret = rockchip_fephy_group_write(phydev, GROUP_CFG0, 0x18,
					 (u16)((val & ~TXAMP_FIELD) | priv->txamp));
	if (ret)
		return ret;

	/* 10M amplitude control */
	ret = rockchip_fephy_group_write(phydev, GROUP_CFG0, 0x1f, 0x7);
	if (ret)
		return ret;

	if (priv->clk_rate == 24000000) {
		/* pll cp cur sel */
		ret = rockchip_fephy_group_read(phydev, GROUP_AFE, 0x3, &sel);
		if (ret)
			return ret;
		ret = rockchip_fephy_group_write(phydev, GROUP_AFE, 0x3, sel | 0x1);
		if (ret)
			return ret;

		/* pll lpf res sel */
		ret = rockchip_fephy_group_write(phydev, GROUP_CFG0, 0x1a, 0x6);
		if (ret)
			return ret;
	}

	if (priv->version == RK_FEPHY_VERSION1) {
		/* Cancel any polling left pending by a previous init or
		 * resume. The synchronous cancel is verified safe for the
		 * call contexts of this kernel: config_init() runs from
		 * phy_init_hw() (phy attach, cable-test abort or mdio_bus
		 * PM resume), which holds neither the MDIO bus lock nor
		 * phydev->lock, and service_task only ever takes priv->lock
		 * and writes the GRF regmap (see the invariant note at its
		 * definition), so no wait cycle can form. Must stay outside
		 * of priv->lock.
		 */
		cancel_delayed_work_sync(&priv->service_task);

		mutex_lock(&priv->lock);
		/* config_init() runs on the attach path and at the head of
		 * mdio_bus_phy_resume(), which may fail before .resume() is
		 * called. Never let a failed resume leave this flag set
		 * forever, or the switch and the polling stay dead while
		 * nothing would ever clear it (the next resume would take
		 * the no_resume branch). But config_init() is also reached
		 * from phy_attach_direct(), the BMCR reset ioctl and
		 * phy_abort_cable_test(); if one of those runs during the
		 * suspend transition (suspended_by_mdio_bus == 1), clearing
		 * the flag here would re-arm the polling against a possibly
		 * gated GRF. Only clear it once the PHY is no longer
		 * MDIO-bus suspended (mdio_bus_phy_resume() clears the
		 * field before phy_init_hw()).
		 */
		if (!phydev->suspended_by_mdio_bus)
			priv->suspending = false;
		/* Keep the hardware state in sync with the runtime switch. */
		ret = rockchip_fephy_enable_low_power_state(phydev,
							    priv->low_power_enable);
		if (!ret)
			ret = rockchip_fephy_fix_offset_v1(phydev);
		if (ret) {
			/* Roll back so the PHY is not left in low-power
			 * mode. Only needed when the switch asked for it;
			 * with the switch off the first write already left
			 * the PHY in normal-power state.
			 */
			if (priv->low_power_enable)
				rockchip_fephy_enable_low_power_state(phydev, false);
		} else if (priv->low_power_enable && !priv->suspending &&
			   !delayed_work_pending(&priv->service_task)) {
			/* Only start the low-power polling once the PHY is
			 * fully configured, and never while suspending. If
			 * a store re-armed the work between the cancel above
			 * and this lock, keep its immediate kick instead of
			 * pushing it out to this slower delay.
			 */
			rockchip_fephy_queue_service_task(priv,
							  msecs_to_jiffies(2000));
		}
		mutex_unlock(&priv->lock);
		return ret;
	}

	return rockchip_fephy_fix_offset_v0(phydev);
}

static int rockchip_fephy_config_aneg(struct phy_device *phydev)
{
	return genphy_config_aneg(phydev);
}

static void rockchip_fephy_link_change_notify(struct phy_device *phydev)
{
	struct rockchip_fephy_priv *priv = phydev->priv;
	bool kick_service_task = false;
	u32 gain;
	int ret;

	if (!priv)
		return;

	mutex_lock(&priv->lock);
	/* Consistent with the irq/service paths: bail out if detaching */
	if (!priv->phydev) {
		mutex_unlock(&priv->lock);
		return;
	}
	if (priv->old_link && !phydev->link) {
		/* Update the software state before the register write: if
		 * the write failed with old_link left at 1, the next
		 * link-up edge would match no transition below, drop the
		 * kick and never retry the threshold restore. A failed
		 * restore is only logged; the next down edge retries it.
		 */
		priv->old_link = 0;
		kick_service_task = priv->version == RK_FEPHY_VERSION1 &&
				    priv->low_power_enable && !priv->suspending;

		/* Link is down: restore the default off-energy level0
		 * threshold, in case the gain check below had switched
		 * it from 0x6664 to 0x6666 while the link was up.
		 */
		ret = rockchip_fephy_group_write(phydev, GROUP_CFG0, 0xa, 0x6664);
		if (ret)
			phydev_err(phydev,
				   "failed to restore off-energy threshold: %d\n", ret);
	} else if (!priv->old_link && phydev->link) {
		priv->old_link = 1;
		kick_service_task = priv->version == RK_FEPHY_VERSION1 &&
				    priv->low_power_enable && !priv->suspending;
	}

	if (priv->old_link != 1 || !phydev->link) {
		/* The link edges above are maintained synchronously here
		 * (threshold restore / gain compensation) and do not rely
		 * on service_task: low_power_enable only controls whether
		 * the polling below is (re-)armed. A failed register
		 * access here is retried on the next link edge.
		 * Low-power state transitions are owned by service_task;
		 * kick it instead of touching the registers here. The
		 * mod_delayed_work() inside also pulls a pending long
		 * polling delay forward to fire immediately.
		 */
		goto out;
	}

	/* read gain level */
	ret = rockchip_fephy_group_read(phydev, GROUP_CFG0, 0x0, &gain);
	if (ret)
		goto out;
	if (!(gain & GAIN_PRE)) {
		ret = rockchip_fephy_group_write(phydev, GROUP_CFG0, 0xa, 0x6666);
		if (ret)
			goto out;
	}

out:
	/* Common tail: kick the polling even when a register access
	 * failed, so the low-power state machine is always re-armed.
	 */
	if (kick_service_task)
		rockchip_fephy_queue_service_task(priv, 0);
	mutex_unlock(&priv->lock);
}

static int rockchip_fephy_wol_enable(struct phy_device *phydev)
{
	struct net_device *ndev = phydev->attached_dev;
	u8 addr[ETH_ALEN];
	int val, ret;

	if (!ndev)
		return -ENODEV;

	/* Snapshot the address under the same lock dev_addr_mod() holds,
	 * so a concurrent address change cannot tear the read while the
	 * pattern is programmed into the PHY.
	 */
	netif_addr_lock_bh(ndev);
	memcpy(addr, ndev->dev_addr, ETH_ALEN);
	netif_addr_unlock_bh(ndev);

	ret = rockchip_fephy_group_write(phydev, GROUP_WOL, 0x0,
					 ((u16)addr[4] << 8) | addr[5]);
	if (ret)
		return ret;

	ret = rockchip_fephy_group_write(phydev, GROUP_WOL, 0x1,
					 ((u16)addr[2] << 8) | addr[3]);
	if (ret)
		return ret;

	ret = rockchip_fephy_group_write(phydev, GROUP_WOL, 0x2,
					 ((u16)addr[0] << 8) | addr[1]);
	if (ret)
		return ret;

	ret = rockchip_fephy_group_write(phydev, GROUP_WOL, 0x3, 0xf);
	if (ret)
		return ret;

	/* Enable WOL interrupt: read-modify-write, symmetric with
	 * wol_disable(), so other interrupt enables are preserved.
	 */
	val = phy_read(phydev, MII_INT_MASK);
	if (val < 0)
		return val;

	return phy_write(phydev, MII_INT_MASK, val | MII_WOL_INT_EN);
}

static int rockchip_fephy_wol_disable(struct phy_device *phydev)
{
	int val, ret;

	ret = rockchip_fephy_group_write(phydev, GROUP_WOL, 0x3, 0x0);
	if (ret)
		return ret;

	/* Disable only the WOL interrupt: the PHY may have other
	 * interrupt enables configured outside this driver, so keep
	 * them intact with a read-modify-write.
	 */
	val = phy_read(phydev, MII_INT_MASK);
	if (val < 0)
		return val;

	return phy_write(phydev, MII_INT_MASK, val & ~MII_WOL_INT_EN);
}

static irqreturn_t rockchip_fephy_wol_irq_handler(int irq, void *dev_id)
{
	/* Wakeup-only handler: this irq is armed by suspend() as a wake
	 * source and typically fires from the sleep/noirq phase, where
	 * the MDIO bus and PHY clocks may already be gated. Touching MII
	 * registers here (or from a threaded part) could stall the bus
	 * and hang the suspend flow. The event stays latched in the
	 * PHY's MII_INT_STATUS; resume() reads that register, which
	 * acknowledges it, before disabling WOL.
	 */
	return IRQ_HANDLED;
}

/* INVARIANT: this worker must only take priv->lock and only write the
 * GRF regmap via rockchip_fephy_enable_low_power_state(). It must never
 * issue MDIO transfers (phy_read/phy_write) nor acquire phydev->lock,
 * the MDIO bus lock or rtnl: config_init(), suspend() and remove()
 * cancel it synchronously from phylib contexts, and any such
 * dependency would deadlock those cancellations.
 */
/* Queue the service task. Must be called with priv->lock held: this
 * keeps the kick decision and its delivery in one critical section,
 * which is what makes the teardown in rockchip_fephy_remove() airtight
 * (kernfs drains whole show/store callbacks, including the queueing
 * done inside them -- no kick can land after the group is gone).
 *
 * mod_delayed_work() is safe to call here even with priv->lock held:
 * it never waits for an in-flight service_task. While a work is
 * running its PENDING bit is already clear (cleared by
 * process_one_work() before the function is invoked), so
 * try_to_grab_pending() succeeds immediately and __queue_work()
 * simply queues a non-reentrant follow-up; only a tiny
 * "timer fired but not yet queued" window can yield -EAGAIN, which is
 * unrelated to priv->lock. A kick therefore always takes effect
 * immediately, even if a long (2000ms) polling delay is pending.
 */
static void rockchip_fephy_queue_service_task(struct rockchip_fephy_priv *priv,
					      unsigned long delay)
{
	mod_delayed_work(system_wq, &priv->service_task, delay);
}

static void rockchip_fephy_service_task(struct work_struct *work)
{
	struct rockchip_fephy_priv *priv = container_of(work, struct rockchip_fephy_priv,
							service_task.work);

	mutex_lock(&priv->lock);
	if (!priv->phydev) {
		mutex_unlock(&priv->lock);
		return;
	}
	if (priv->suspending) {
		/* System is suspending: stop the polling here and let
		 * resume() re-arm it once the PHY is back up.
		 */
		mutex_unlock(&priv->lock);
		return;
	}
	if (!priv->phydev->attached_dev) {
		/* Detached: stop all hardware access, including the
		 * normal-power write below.
		 */
		mutex_unlock(&priv->lock);
		return;
	}
	if (!priv->low_power_enable) {
		/* A disable also leaves the PHY in its normal-power state.
		 * A failure is logged by enable_low_power_state() and not
		 * retried: the polling must not keep poking a regmap that
		 * may be persistently broken.
		 */
		rockchip_fephy_enable_low_power_state(priv->phydev, false);
		mutex_unlock(&priv->lock);
		return;
	}

	if (!priv->phydev->link) {
		unsigned int delay_time;

		if (!priv->idle) {
			/* Enable low-power mode for 2000ms */
			rockchip_fephy_enable_low_power_state(priv->phydev, true);
			delay_time = 2000;
		} else {
			/* Disable low-power mode for 300ms */
			rockchip_fephy_enable_low_power_state(priv->phydev, false);
			delay_time = 300;
		}
		rockchip_fephy_queue_service_task(priv,
						  msecs_to_jiffies(delay_time));
	} else {
		/* Disable low-power mode when the network cable is plugged */
		rockchip_fephy_enable_low_power_state(priv->phydev, false);
	}
	mutex_unlock(&priv->lock);
}

static ssize_t low_power_enable_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct phy_device *phydev = to_phy_device(dev);
	struct rockchip_fephy_priv *priv = phydev->priv;
	bool enabled;

	if (!priv)
		return -ENODEV;

	/* Readable by everyone on purpose (0644): the switch state is not
	 * sensitive, only changing it needs CAP_NET_ADMIN.
	 */
	mutex_lock(&priv->lock);
	if (!priv->phydev) {
		mutex_unlock(&priv->lock);
		return -ENODEV;
	}
	enabled = priv->low_power_enable;
	mutex_unlock(&priv->lock);

	return sysfs_emit(buf, "%d\n", enabled);
}

static ssize_t low_power_enable_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	struct phy_device *phydev = to_phy_device(dev);
	struct rockchip_fephy_priv *priv = phydev->priv;
	bool enabled;
	int ret;

	if (!priv)
		return -ENODEV;
	if (!capable(CAP_NET_ADMIN))
		return -EPERM;

	ret = kstrtobool(buf, &enabled);
	if (ret)
		return ret;

	mutex_lock(&priv->lock);
	if (!priv->phydev) {
		mutex_unlock(&priv->lock);
		return -ENODEV;
	}

	priv->low_power_enable = enabled;
	/* Keep the software state in sync with the hardware: the toggle
	 * itself applies the requested power state, so the first
	 * service_task run must not think the PHY is already idling.
	 */
	if (enabled)
		priv->idle = false;
	/* Re-evaluate immediately: mod_delayed_work() also pulls a
	 * pending 2000 ms polling delay forward, so a new setting takes
	 * effect right away. When disabled, the worker leaves
	 * low-power mode and returns without re-arming itself.
	 */
	if (!priv->suspending)
		rockchip_fephy_queue_service_task(priv, 0);
	mutex_unlock(&priv->lock);

	return count;
}

static struct device_attribute dev_attr_low_power_enable =
	__ATTR(low_power_enable, 0644, low_power_enable_show,
	       low_power_enable_store);

static struct attribute *rockchip_fephy_low_power_attrs[] = {
	&dev_attr_low_power_enable.attr,
	NULL,
};

static const struct attribute_group rockchip_fephy_low_power_group = {
	.attrs = rockchip_fephy_low_power_attrs,
};

#ifdef CONFIG_DEBUG_KERNEL
static int rockchip_fephy_group_reg_max(int group)
{
	switch (group) {
	case GROUP_CFG0:
	case GROUP_CFG0_READ:
	case GROUP_BIST:
	case GROUP_AFE:
		return 32;
	case GROUP_CFG1:
		return 18;
	case GROUP_WOL:
		return 13;
	default:
		return -EINVAL;
	}
}

static int rockchip_fephy_dump_group_regs(struct phy_device *phydev, int group,
					  char *buf, ssize_t *offset)
{
	int reg_max, reg, ret;
	u32 val;

	reg_max = rockchip_fephy_group_reg_max(group);
	if (reg_max < 0)
		return reg_max;

	for (reg = 0; reg < reg_max; reg++) {
		ret = rockchip_fephy_group_read(phydev, group, reg, &val);
		if (ret) {
			phydev_err(phydev, "group%d %2d read error: %d\n", group, reg, ret);
			return ret;
		}
		if (buf) {
			/* Each line is at most ~24 bytes; stop before overflowing the page */
			if (*offset >= PAGE_SIZE - 32) {
				phydev_err(phydev, "group%d dump truncated at reg %d\n",
					   group, reg);
				break;
			}
			*offset += sysfs_emit_at(buf, *offset, "group%d %2d: 0x%x\n",
						 group, reg, val);
		} else {
			pr_info("group%d reg_%02d: 0x%x\n", group, reg, val);
		}
	}

	return 0;
}

static void rockchip_fephy_phy_read_priv_reg(struct phy_device *phydev, int group, int reg)
{
	u32 val;
	int ret;

	ret = rockchip_fephy_group_read(phydev, group, reg, &val);
	if (ret) {
		phydev_err(phydev, "group%d %2d read error: %d\n", group, reg, ret);
		return;
	}
	pr_info("read group%d reg_%02d: 0x%x\n", group, reg, val);
}

static void
rockchip_fephy_phy_write_priv_reg(struct phy_device *phydev, int group, int reg, int rval)
{
	int val;

	val = rockchip_fephy_group_write(phydev, group, reg, rval);
	if (val) {
		phydev_err(phydev, "group%d %2d write error: %d\n", group, reg, val);
		return;
	}
	pr_info("write group%d reg_%02d: 0x%x\n", group, reg, rval);
}

static ssize_t
phy_param_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct phy_device *phydev = to_phy_device(dev);
	struct rockchip_fephy_priv *priv = phydev->priv;
	ssize_t offset = 0;
	int group, ret;

	if (!priv)
		return -ENODEV;
	if (!capable(CAP_NET_ADMIN))
		return -EPERM;

	/* Only the group snapshot is taken under the lock: a full group
	 * dump issues up to 64 MDIO transfers and must not keep the WOL
	 * irq thread and service_task waiting for it. The reads outside
	 * the lock are still serialized by the MDIO bus lock; a torn
	 * result interleaved with the link path is acceptable for a
	 * debug interface.
	 */
	mutex_lock(&priv->lock);
	if (!priv->phydev) {
		/* Driver is detaching */
		mutex_unlock(&priv->lock);
		return -ENODEV;
	}
	group = priv->current_group;
	mutex_unlock(&priv->lock);

	ret = rockchip_fephy_dump_group_regs(phydev, group, buf, &offset);
	if (ret)
		return ret;

	return offset;
}

static ssize_t phy_param_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct phy_device *phydev = to_phy_device(dev);
	struct rockchip_fephy_priv *priv = phydev->priv;
	char *buff, *p, *para;
	bool do_reset = false;
	int args[3] = { 0, 0, 0 };
	int i = 0, reg_max, ret = 0;
	char cmd;

	if (!priv)
		return -ENODEV;
	if (!capable(CAP_NET_ADMIN))
		return -EPERM;

	buff = kstrdup(buf, GFP_KERNEL);
	if (!buff)
		return -ENOMEM;

	/* Strip the trailing newline so "echo R 0 5" parses cleanly */
	p = strstrip(buff);
	para = strsep(&p, " ");
	/* The command must be exactly one character: matching on
	 * para[0] alone would interpret "read 0 5" as 'r' (soft
	 * reset!) or "write ..." as 'w' (register dump), silently
	 * running destructive operations on a mistyped command.
	 */
	if (!para || !para[0] || para[1] != '\0') {
		phydev_err(phydev, "invalid command '%s', expected a single character\n",
			   para ? para : "");
		ret = -EINVAL;
		goto end;
	}
	cmd = para[0];

	while (p && (para = strsep(&p, " ")) && i < ARRAY_SIZE(args)) {
		if (kstrtoint(para, 0, &args[i])) {
			ret = -EINVAL;
			goto end;
		}
		i++;
	}

	mutex_lock(&priv->lock);
	if (!priv->phydev) {
		/* Driver is detaching */
		mutex_unlock(&priv->lock);
		kfree(buff);
		return -ENODEV;
	}
	switch (cmd) {
	case 'R':
	case 'W':
		if (i < 2 || (cmd == 'W' && i < 3)) {
			phydev_err(phydev, "missing parameters for '%c'\n", cmd);
			mutex_unlock(&priv->lock);
			ret = -EINVAL;
			goto end;
		}
		reg_max = rockchip_fephy_group_reg_max(args[0]);
		if (reg_max < 0 || args[1] < 0 || args[1] >= reg_max) {
			phydev_err(phydev, "invalid group %d or reg %d\n", args[0], args[1]);
			mutex_unlock(&priv->lock);
			ret = -EINVAL;
			goto end;
		}
		if (cmd == 'R') {
			rockchip_fephy_phy_read_priv_reg(phydev, args[0], args[1]);
		} else {
			if (args[2] < 0 || args[2] > 0xffff) {
				phydev_err(phydev, "invalid value %d\n", args[2]);
				mutex_unlock(&priv->lock);
				ret = -EINVAL;
				goto end;
			}
			if (net_ratelimit())
				phydev_info(phydev, "phy_param write: group%d reg%02d = 0x%x\n",
					    args[0], args[1], args[2]);
			rockchip_fephy_phy_write_priv_reg(phydev, args[0], args[1], args[2]);
		}
		priv->current_group = args[0];
		break;
	case 'd':
		priv->current_group = GROUP_CFG0;
		rockchip_fephy_dump_group_regs(phydev, GROUP_CFG0, NULL, NULL);
		break;
	case 'w':
		priv->current_group = GROUP_WOL;
		rockchip_fephy_dump_group_regs(phydev, GROUP_WOL, NULL, NULL);
		break;
	case 'p':
		priv->current_group = GROUP_CFG0_READ;
		rockchip_fephy_dump_group_regs(phydev, GROUP_CFG0_READ, NULL, NULL);
		break;
	case 'b':
		priv->current_group = GROUP_BIST;
		rockchip_fephy_dump_group_regs(phydev, GROUP_BIST, NULL, NULL);
		break;
	case 'a':
		priv->current_group = GROUP_AFE;
		rockchip_fephy_dump_group_regs(phydev, GROUP_AFE, NULL, NULL);
		break;
	case 's':
		priv->current_group = GROUP_CFG1;
		rockchip_fephy_dump_group_regs(phydev, GROUP_CFG1, NULL, NULL);
		break;
	case 'r':
		priv->current_group = GROUP_CFG0;
		do_reset = true;
		break;
	default:
		mutex_unlock(&priv->lock);
		ret = -EINVAL;
		goto end;
	}
	mutex_unlock(&priv->lock);

	if (do_reset) {
		/* Run the reset outside of priv->lock: genphy_soft_reset()
		 * polls over MDIO for hundreds of milliseconds and must
		 * not stall link_change_notify() and service_task. kernfs
		 * keeps this callback alive until it returns, so phydev
		 * and priv stay valid across the unlock.
		 */
		if (phydev->drv && phydev->drv->soft_reset) {
			ret = phydev->drv->soft_reset(phydev);
			if (ret)
				phydev_err(phydev, "soft reset failed: %d\n", ret);
		}

		/* The reset also wiped the PHY register configuration:
		 * LED mode, off-energy threshold, txamp, 10M amplitude,
		 * PLL selects and (on V1) the ADC offset/low-power setup.
		 * Re-run config_init() to replay them. phy_init_hw() is
		 * not used here: it pulls in phy_suspend()/phy_resume(),
		 * which would run this driver's WOL arming path -- the
		 * sysfs reset must not touch the interrupt/WOL state.
		 * config_init() also re-arms the V1 low-power polling.
		 */
		ret = rockchip_fephy_config_init(phydev);
		if (ret)
			phydev_err(phydev, "config_init after soft reset failed: %d\n", ret);

		/* Re-sync the driver state with the just-reset PHY: the
		 * reset dropped the link and possibly the low-power
		 * effect, while priv->idle and priv->old_link still
		 * describe the pre-reset PHY. config_init() re-applied
		 * the low-power state according to low_power_enable;
		 * force a re-evaluation now so V1 cannot sit in a
		 * stale low-power state.
		 */
		mutex_lock(&priv->lock);
		if (!priv->phydev) {
			/* .remove() ran concurrently with the reset above:
			 * priv is about to be released by devm, do not
			 * touch it (let alone kick its worker) any further.
			 */
			mutex_unlock(&priv->lock);
			ret = -ENODEV;
			goto end;
		}
		priv->idle = false;
		priv->old_link = phydev->link;
		if (priv->version == RK_FEPHY_VERSION1 &&
		    priv->low_power_enable && !priv->suspending)
			rockchip_fephy_queue_service_task(priv, 0);
		mutex_unlock(&priv->lock);
	}

	ret = count;

end:
	kfree(buff);
	return ret;
}

static struct device_attribute dev_attr_phy_param =
	__ATTR(phy_param, 0600, phy_param_show, phy_param_store);

static struct attribute *rockchip_fephy_phy_param_attrs[] = {
	&dev_attr_phy_param.attr,
	NULL,
};

static const struct attribute_group rockchip_fephy_phy_param_group = {
	.attrs = rockchip_fephy_phy_param_attrs,
};
#endif /* CONFIG_DEBUG_KERNEL */

static int rockchip_fephy_probe(struct phy_device *phydev)
{
	struct rockchip_fephy_priv *priv;
	bool low_power_group_added = false;
	u32 variant;
	int ret, val;

	priv = devm_kzalloc(&phydev->mdio.dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->regs = syscon_regmap_lookup_by_phandle(phydev->mdio.dev.of_node, "rockchip,macphy");
	if (IS_ERR(priv->regs)) {
		phydev_err(phydev, "no macphy regmap found: %ld\n", PTR_ERR(priv->regs));
		return PTR_ERR(priv->regs);
	}

	/* Keep the default in sync with dwmac-rk, which programs the PHY
	 * clock to 50MHz when the "clock-frequency" property is absent.
	 */
	if (device_property_read_u32(&phydev->mdio.dev, "clock-frequency", &priv->clk_rate))
		priv->clk_rate = 50000000;

	priv->variant = FEPHY_VARIANT_DEFAULT;
	if (!device_property_read_u32(&phydev->mdio.dev,
				      "rockchip,fephy-variant", &variant)) {
		if (variant > FEPHY_VARIANT_1) {
			phydev_warn(phydev,
				    "unknown variant %u (valid 0..%d), use default\n",
				    variant, FEPHY_VARIANT_1);
			variant = FEPHY_VARIANT_DEFAULT;
		}
		priv->variant = variant;
	}

	priv->phydev = phydev;
	/* phydev->priv is only published further below, right before the
	 * sysfs groups are added: earlier failure paths return without
	 * clearing it and must never dereference or expose priv.
	 */

	mutex_init(&priv->lock);

	priv->wol_irq = of_irq_get_byname(phydev->mdio.dev.of_node, "wol_irq");
	if (priv->wol_irq == -EPROBE_DEFER)
		return priv->wol_irq;

	/* of_irq_get_byname() returns -EINVAL when "interrupt-names" is
	 * absent, which just means no wol interrupt is available.
	 */
	if (priv->wol_irq < 0 && priv->wol_irq != -ENOENT &&
	    priv->wol_irq != -ENODATA && priv->wol_irq != -EINVAL) {
		phydev_err(phydev, "failed to get wol_irq: %d\n", priv->wol_irq);
		return priv->wol_irq;
	}

	if (priv->wol_irq > 0) {
		/* IRQF_NO_AUTOEN keeps the irq masked from the request on,
		 * without touching the enable/disable depth: probe failure
		 * paths cannot leak an unbalanced disable_irq() into the
		 * devm irq release, and suspend()/resume() balance the
		 * enable/disable pairs themselves. A plain hardirq handler
		 * is enough: it must not touch MII registers (see the
		 * handler comment), so there is nothing to defer to a
		 * thread.
		 */
		ret = devm_request_irq(&phydev->mdio.dev, priv->wol_irq,
				       rockchip_fephy_wol_irq_handler,
				       IRQF_TRIGGER_RISING | IRQF_NO_AUTOEN,
				       "rockchip_fephy_wol_irq", priv);
		if (ret) {
			phydev_err(phydev, "request wol_irq failed: %d\n", ret);
			return ret;
		}
	}

	priv->pclk = devm_clk_get_enabled(&phydev->mdio.dev, "pclk");
	if (IS_ERR(priv->pclk))
		return PTR_ERR(priv->pclk);

	ret = rockchip_fephy_get_txamp_from_nvmem(phydev, priv);
	if (ret || !priv->txamp)
		priv->txamp = (priv->variant == FEPHY_VARIANT_1) ?
			      DEFAULT_TXAMP_VARIANT_1 : DEFAULT_TXAMP;

	ret = rockchip_fephy_get_adc_offset_from_nvmem(phydev, priv);
	if (ret) {
		priv->mdi_offset = 0;
		priv->mdix_offset = 0;
	}

	/* The version register must be readable; guessing V0 on a read
	 * failure would program the wrong register set on V1 hardware.
	 */
	ret = regmap_read(priv->regs, 0xfc, &val);
	if (ret) {
		phydev_err(phydev, "failed to read fephy version: %d\n", ret);
		return ret;
	}

	if (val == 0x100) {
		priv->version = RK_FEPHY_VERSION1;
		INIT_DELAYED_WORK(&priv->service_task, rockchip_fephy_service_task);
	} else {
		priv->version = RK_FEPHY_VERSION0;
	}

	priv->low_power_enable = true;

	/* Sysfs callbacks need phydev->priv as soon as their group is visible.
	 * Clear it again on every failure path because a failed probe never
	 * reaches .remove() and devm will release priv.
	 */
	phydev->priv = priv;

	if (priv->version == RK_FEPHY_VERSION1) {
		ret = device_add_group(&phydev->mdio.dev,
				       &rockchip_fephy_low_power_group);
		if (ret)
			goto err_clear_priv;
		low_power_group_added = true;
	}

#ifdef CONFIG_DEBUG_KERNEL
	/* Not devm: the group must be removable in .remove() *before*
	 * mutex_destroy(), otherwise userspace can still reach
	 * phy_param_show/store after the lock is gone.
	 */
	ret = device_add_group(&phydev->mdio.dev, &rockchip_fephy_phy_param_group);
	if (ret)
		/* The low-power group tear-down is shared with
		 * err_clear_priv below.
		 */
		goto err_clear_priv;
#endif

	return 0;

err_clear_priv:
	if (priv->version == RK_FEPHY_VERSION1) {
		/* Take the sysfs group down first: kernfs drains in-flight
		 * show/store callbacks before returning, so neither
		 * interface can start a new re-arm afterwards. Then block
		 * re-arming before the synchronous cancel: a store racing
		 * the teardown could otherwise re-queue the work after
		 * cancel_delayed_work_sync() returned, and the work would
		 * then run on priv freed by devm when probe fails.
		 */
		if (low_power_group_added)
			device_remove_group(&phydev->mdio.dev,
					    &rockchip_fephy_low_power_group);
		mutex_lock(&priv->lock);
		priv->low_power_enable = false;
		priv->suspending = true;
		priv->phydev = NULL;
		mutex_unlock(&priv->lock);
		cancel_delayed_work_sync(&priv->service_task);
	}
	phydev->priv = NULL;
	return ret;
}

static void rockchip_fephy_remove(struct phy_device *phydev)
{
	struct rockchip_fephy_priv *priv = phydev->priv;

	if (!priv)
		return;

	/* Take the sysfs groups down first: kernfs drains in-flight
	 * show/store callbacks before returning, so neither interface can
	 * race with the teardown below (priv, its mutex and phydev->drv
	 * all stay valid until this returns).
	 */
	if (priv->version == RK_FEPHY_VERSION1)
		device_remove_group(&phydev->mdio.dev,
				    &rockchip_fephy_low_power_group);
#ifdef CONFIG_DEBUG_KERNEL
	device_remove_group(&phydev->mdio.dev, &rockchip_fephy_phy_param_group);
#endif

	if (priv->version == RK_FEPHY_VERSION1) {
		/* Synchronous on purpose: a work firing after the
		 * mutex_destroy() below would touch a destroyed lock.
		 * Deadlock-free for the same reasons as the cancel in
		 * config_init().
		 *
		 * This is airtight because every kick is delivered by
		 * rockchip_fephy_queue_service_task() *inside* priv->lock
		 * from within a sysfs callback: the group removal above
		 * drains whole callbacks (queueing included), so once it
		 * returns no future re-arm can happen. Disarm the state
		 * under the lock, then wait for any already-queued work.
		 */
		mutex_lock(&priv->lock);
		priv->low_power_enable = false;
		priv->suspending = true;
		priv->phydev = NULL;
		mutex_unlock(&priv->lock);
		cancel_delayed_work_sync(&priv->service_task);
	}

	if (priv->wol_irq > 0 && priv->wol_irq_enabled) {
		disable_irq_wake(priv->wol_irq);
		disable_irq(priv->wol_irq);
		priv->wol_irq_enabled = false;
	}

	/* Drop the back-pointer: priv is devm-owned and freed right after
	 * .remove() returns, so a stale phydev->priv would survive a later
	 * re-probe that fails before publishing its own priv. The worker is
	 * already cancelled above, so nobody reads priv through phydev.
	 */
	mutex_lock(&priv->lock);
	priv->phydev = NULL;
	phydev->priv = NULL;
	mutex_unlock(&priv->lock);

	mutex_destroy(&priv->lock);
}

static int rockchip_fephy_suspend(struct phy_device *phydev)
{
	struct rockchip_fephy_priv *priv = phydev->priv;
	int ret;

	if (priv->version == RK_FEPHY_VERSION1) {
		/* Block re-arming of the low-power polling before the
		 * synchronous cancel: with the flag set, neither
		 * link_change_notify() nor service_task itself can queue
		 * the work again, so a state machine callback firing
		 * during the late suspend stages cannot revive the polling
		 * (and its periodic GRF writes) after the cancel.
		 */
		mutex_lock(&priv->lock);
		priv->suspending = true;
		mutex_unlock(&priv->lock);

		/* Synchronous on purpose: a pending work firing after
		 * genphy_suspend() would re-enable the low-power polling
		 * and defeat the suspend. Deadlock-free for the same
		 * reasons as the cancel in config_init().
		 */
		cancel_delayed_work_sync(&priv->service_task);
	}

	/* wol_irq_enabled is only set once both the irq and its wake source
	 * are on, so a suspend called twice without an intervening resume
	 * cannot unbalance the enable/disable counts. A WOL setup failure
	 * only means WOL is unavailable; the PHY still goes into low power
	 * below.
	 */
	if (priv->wol_irq > 0 && !priv->wol_irq_enabled) {
		ret = rockchip_fephy_wol_enable(phydev);
		if (ret) {
			phydev_err(phydev, "failed to enable WOL: %d\n", ret);
		} else {
			enable_irq(priv->wol_irq);
			ret = enable_irq_wake(priv->wol_irq);
			if (ret) {
				phydev_err(phydev,
					   "failed to enable wake source: %d\n", ret);
				/* Roll back the irq enable to keep the
				 * enable/disable count balanced: without a
				 * wake source the irq cannot wake the
				 * system anyway. wol_irq_enabled stays
				 * false, so the next suspend retries.
				 */
				disable_irq(priv->wol_irq);
			} else {
				priv->wol_irq_enabled = true;
			}
		}
	} else if (priv->wol_irq > 0) {
		/* The irq was left enabled by a resume whose wol_disable()
		 * failed: the PHY may still have WOL armed. Reprogram the
		 * pattern in case the MAC address changed in between.
		 */
		ret = rockchip_fephy_wol_enable(phydev);
		if (ret)
			phydev_err(phydev, "failed to refresh WOL: %d\n", ret);
	}

	return genphy_suspend(phydev);
}

static int rockchip_fephy_resume(struct phy_device *phydev)
{
	struct rockchip_fephy_priv *priv = phydev->priv;
	int ret;

	/* Only touch the irq if suspend() enabled it, so the counts stay
	 * balanced. If disabling WOL on the PHY fails, keep the irq
	 * unmasked: the PHY may still raise it, and masking it here would
	 * silently drop wakeup events. suspend() refreshes the pattern and
	 * the next resume retries the disable.
	 */
	if (priv->wol_irq > 0 && priv->wol_irq_enabled) {
		/* Ack a WOL event that may have fired while the MDIO bus
		 * was still asleep: reading MII_INT_STATUS clears it. The
		 * irq handler itself never touches MII registers.
		 */
		ret = phy_read(phydev, MII_INT_STATUS);
		if (ret < 0)
			phydev_err(phydev, "failed to ack WOL interrupt: %d\n", ret);

		ret = rockchip_fephy_wol_disable(phydev);
		if (ret) {
			phydev_err(phydev,
				   "failed to disable WOL: %d, irq left enabled\n", ret);
		} else {
			disable_irq_wake(priv->wol_irq);
			disable_irq(priv->wol_irq);
			priv->wol_irq_enabled = false;
		}
	}

	ret = genphy_resume(phydev);
	if (ret) {
		/* config_init() ran under the suspend block via
		 * phy_init_hw(), so the low-power polling is currently
		 * stopped. Lift the block anyway (later stores and PM
		 * cycles must keep working) and schedule one retry so the
		 * switch-on case cannot leave the polling permanently
		 * disarmed.
		 */
		if (priv->version == RK_FEPHY_VERSION1) {
			mutex_lock(&priv->lock);
			priv->suspending = false;
			if (priv->low_power_enable)
				rockchip_fephy_queue_service_task(priv,
								  msecs_to_jiffies(2000));
			else
				/* The switch was turned off during suspend:
				 * config_init() may still have applied the
				 * old (enabled) value, and nobody else would
				 * fix it up on this failure path.
				 */
				rockchip_fephy_enable_low_power_state(phydev,
								      false);
			mutex_unlock(&priv->lock);
		}
		return ret;
	}

	if (priv->version == RK_FEPHY_VERSION1) {
		/* Lift the suspend block only after the PHY is known to
		 * be back up: config_init() ran before this callback via
		 * phy_init_hw() and may have skipped arming the polling
		 * because of it. Reconcile the low-power state in the
		 * same critical section: a disable/enable pair arriving
		 * during suspend skips the re-evaluation in
		 * low_power_enable_store(). Use the fixed 2000ms delay:
		 * phydev->link still holds the pre-resume value here (the
		 * state machine has not renegotiated yet), so an
		 * immediate kick based on it could race a just-dropped
		 * link.
		 */
		mutex_lock(&priv->lock);
		priv->suspending = false;
		if (priv->low_power_enable)
			rockchip_fephy_queue_service_task(priv,
							  msecs_to_jiffies(2000));
		else
			/* The switch was turned off during suspend: the
			 * store skipped its kick, so reconcile the hardware
			 * here or the PHY would stay in low-power mode with
			 * no polling left to fix it.
			 */
			rockchip_fephy_enable_low_power_state(phydev, false);
		mutex_unlock(&priv->lock);
	}

	return 0;
}

static struct phy_driver rockchip_fephy_driver[] = {
{
	.phy_id			= INTERNAL_FEPHY_ID,
	.phy_id_mask		= 0xffffffff,
	.name			= "Rockchip integrated FEPHY",
	.features		= PHY_BASIC_FEATURES,
	.flags			= 0,
	.link_change_notify	= rockchip_fephy_link_change_notify,
	.soft_reset		= genphy_soft_reset,
	.config_init		= rockchip_fephy_config_init,
	.config_aneg		= rockchip_fephy_config_aneg,
	.probe			= rockchip_fephy_probe,
	.remove			= rockchip_fephy_remove,
	.suspend		= rockchip_fephy_suspend,
	.resume			= rockchip_fephy_resume,
},
};

module_phy_driver(rockchip_fephy_driver);

static struct mdio_device_id __maybe_unused rockchip_fephy_tbl[] = {
	{ INTERNAL_FEPHY_ID, 0xffffffff },
	{ }
};

MODULE_DEVICE_TABLE(mdio, rockchip_fephy_tbl);

MODULE_AUTHOR("David Wu <david.wu@rock-chips.com>");
MODULE_DESCRIPTION("Rockchip integrated FEPHYs driver");
MODULE_LICENSE("GPL");
