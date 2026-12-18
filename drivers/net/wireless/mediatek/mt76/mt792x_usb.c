// SPDX-License-Identifier: BSD-3-Clause-Clear
/* Copyright (C) 2023 MediaTek Inc.
 *
 * Author: Lorenzo Bianconi <lorenzo@kernel.org>
 */

#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/rtnetlink.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/timekeeping.h>
#include <linux/usb.h>

#include "mt792x.h"
#include "mt76_connac2_mac.h"

#define MT792X_USB_TX_TIMEOUT_LIMIT	50000
#define MT792X_USB_UDMA_IDLE_TIMEOUT	1000
#define MT792X_USB_RESET_OK_TIME	600	/* s */

/* How long the device must have been bound before the next USB reset,
 * indexed by the number of resets counted. After the last one the driver
 * stops resetting the device.
 */
static const unsigned long mt792xu_reset_wait[] = {
	10 * HZ, 10 * HZ, 60 * HZ,
};

/* A USB reset unbinds the driver and probes the device again, so the
 * resets are counted here, in a record keyed by the name of the USB
 * device. The record is cleared when the USB core reports the device
 * removed, unless this driver asked for a reset that no probe has
 * followed yet: a reset that fails makes the USB core enumerate the
 * device again, and the next probe counts it. Records are freed when
 * the module is unloaded: there is one per device name.
 */
struct mt792xu_reset_rec {
	struct list_head list;
	time64_t reset_time;
	unsigned int count;
	bool issued;
	char name[];
};

static LIST_HEAD(mt792xu_reset_recs);
static DEFINE_MUTEX(mt792xu_reset_lock);

static struct mt792xu_reset_rec *mt792xu_reset_rec_find(const char *name)
{
	struct mt792xu_reset_rec *rec;

	list_for_each_entry(rec, &mt792xu_reset_recs, list) {
		if (!strcmp(rec->name, name))
			return rec;
	}

	return NULL;
}

static struct mt792xu_reset_rec *mt792xu_reset_rec_get(struct usb_device *udev)
{
	const char *name = dev_name(&udev->dev);
	struct mt792xu_reset_rec *rec, *new;
	size_t len = strlen(name) + 1;

	/* Allocated before the lock is taken: nothing waits for memory
	 * under it.
	 */
	new = kzalloc(struct_size(new, name, len), GFP_KERNEL);

	mutex_lock(&mt792xu_reset_lock);

	rec = mt792xu_reset_rec_find(name);
	if (!rec && new) {
		memcpy(new->name, name, len);
		list_add(&new->list, &mt792xu_reset_recs);
		rec = new;
		new = NULL;
	}

	/* This driver asked for a reset that no probe has followed yet: the
	 * next probe counts it. A stuck device can take a long time to be
	 * enumerated again. The count is forgotten at the first error that
	 * comes MT792X_USB_RESET_OK_TIME or more after the request. A
	 * request that the USB core dropped counts the same way.
	 */
	if (rec && rec->issued) {
		rec->issued = false;
		if (rec->count < ARRAY_SIZE(mt792xu_reset_wait))
			rec->count++;
	}

	mutex_unlock(&mt792xu_reset_lock);

	kfree(new);

	return rec;
}

static int mt792xu_usb_notify(struct notifier_block *nb, unsigned long action,
			      void *data)
{
	struct usb_device *udev = data;
	struct mt792xu_reset_rec *rec;

	if (action != USB_DEVICE_REMOVE)
		return NOTIFY_DONE;

	/* The next device bound under this name starts from zero, unless a
	 * reset asked for by this driver is still to be counted.
	 */
	mutex_lock(&mt792xu_reset_lock);
	rec = mt792xu_reset_rec_find(dev_name(&udev->dev));
	if (rec && !rec->issued)
		rec->count = 0;
	mutex_unlock(&mt792xu_reset_lock);

	return NOTIFY_OK;
}

static struct notifier_block mt792xu_usb_nb = {
	.notifier_call = mt792xu_usb_notify,
};

static unsigned int mt792xu_reset_count(struct mt792x_dev *dev)
{
	struct mt792xu_reset_rec *rec = dev->usb_reset_rec;
	unsigned int count;

	if (!rec)
		return 0;

	mutex_lock(&mt792xu_reset_lock);

	/* An error MT792X_USB_RESET_OK_TIME or more after the last reset was
	 * asked for is a new failure: the earlier resets are forgotten. Time
	 * asleep counts.
	 */
	if (ktime_get_boottime_seconds() - rec->reset_time >=
	    MT792X_USB_RESET_OK_TIME)
		rec->count = 0;
	count = rec->count;

	mutex_unlock(&mt792xu_reset_lock);

	return count;
}

static int mt792xu_read32(struct mt76_dev *dev, u32 addr, void *buf)
{
	return __mt76u_vendor_request(dev, MT_VEND_READ_EXT,
				      USB_DIR_IN | MT_USB_TYPE_VENDOR,
				      (u16)(addr >> 16), (u16)addr,
				      buf, sizeof(__le32));
}

static void mt792xu_reset_work(struct work_struct *work)
{
	struct mt792x_dev *dev =
		container_of(work, struct mt792x_dev, usb_reset_work.work);
	struct usb_interface *usb_intf = to_usb_interface(dev->mt76.dev);

	/* usb_reset_pending stays set: the device is reset at most once for
	 * each binding. The USB core does not cancel the interface's reset
	 * when the driver is unbound, so a second request could reset the
	 * device that is probed next. Once the driver has given up, it
	 * prints that and closes the interfaces instead, but only for a
	 * device that is still attached; closing them also ends a scan in
	 * flight.
	 */
	if (dev->usb_reset_stop) {
		if (interface_to_usbdev(usb_intf)->state ==
		    USB_STATE_NOTATTACHED)
			return;

		dev_err(dev->mt76.dev,
			"USB transport access failed (%d) after %u device resets, giving up; replug the device to try again\n",
			dev->usb_reset_err,
			(unsigned int)ARRAY_SIZE(mt792xu_reset_wait));
		rtnl_lock();
		cfg80211_shutdown_all_interfaces(mt76_hw(dev)->wiphy);
		rtnl_unlock();
		return;
	}

	if (usb_intf && usb_get_intfdata(usb_intf) == dev &&
	    usb_intf->condition != USB_INTERFACE_UNBINDING &&
	    usb_intf->condition != USB_INTERFACE_UNBOUND &&
	    interface_to_usbdev(usb_intf)->state != USB_STATE_NOTATTACHED) {
		if (dev->usb_reset_rec) {
			mutex_lock(&mt792xu_reset_lock);
			dev->usb_reset_rec->reset_time =
				ktime_get_boottime_seconds();
			dev->usb_reset_rec->issued = true;
			mutex_unlock(&mt792xu_reset_lock);
		}
		dev_warn(dev->mt76.dev,
			 "USB transport access failed (%d), queueing device reset\n",
			 dev->usb_reset_err);
		usb_queue_reset_device(usb_intf);
	}
}

static void mt792xu_queue_usb_reset(struct mt792x_dev *dev, int err)
{
	u64 up = get_jiffies_64() - dev->usb_probe_jiffies;
	unsigned long delay = 0;
	unsigned int count;

	might_sleep();

	if (atomic_xchg(&dev->usb_reset_pending, 1))
		return;

	dev->usb_reset_err = err;

	/* A USB reset probes the device again. If the error comes back each
	 * time, wait before each reset, longest before the last, and then
	 * stop. usb_reset_pending stays set, so the driver asks for the reset,
	 * or gives up, once.
	 */
	count = mt792xu_reset_count(dev);
	if (count >= ARRAY_SIZE(mt792xu_reset_wait)) {
		/* Close the interfaces from the work: this caller may hold
		 * the wiphy lock or the device mutex.
		 */
		dev->usb_reset_stop = true;
		queue_delayed_work(system_freezable_wq, &dev->usb_reset_work,
				   HZ);
		return;
	}

	if (up < mt792xu_reset_wait[count])
		delay = mt792xu_reset_wait[count] - up;

	/* An unplug can show up as a failed transfer before the USB core
	 * sees it. Wait at least a second, so that the disconnect cancels
	 * the work first.
	 */
	delay = max_t(unsigned long, delay, HZ);

	/* Use the freezable workqueue so that the reset does not run during
	 * a system sleep: a suspended device is not reset, and until the
	 * resume is over, the PM core holds the locks that the reset and its
	 * unbind need. queue_delayed_work() fails once the teardown has
	 * disabled the work.
	 */
	queue_delayed_work(system_freezable_wq, &dev->usb_reset_work, delay);
}

static u32 mt792xu_bus_hung_rr(struct mt76_dev *mdev, u32 offset)
{
	return 0;
}

static void mt792xu_bus_hung_wr(struct mt76_dev *mdev, u32 offset, u32 val)
{
}

static u32 mt792xu_bus_hung_rmw(struct mt76_dev *mdev, u32 offset,
				u32 mask, u32 val)
{
	return 0;
}

static void mt792xu_bus_hung_write_copy(struct mt76_dev *mdev, u32 offset,
					const void *data, int len)
{
}

static void mt792xu_bus_hung_read_copy(struct mt76_dev *mdev, u32 offset,
				       void *data, int len)
{
	memset(data, 0, len);
}

static const struct mt76_bus_ops mt792xu_bus_hung_ops = {
	.rr = mt792xu_bus_hung_rr,
	.wr = mt792xu_bus_hung_wr,
	.rmw = mt792xu_bus_hung_rmw,
	.write_copy = mt792xu_bus_hung_write_copy,
	.read_copy = mt792xu_bus_hung_read_copy,
	.type = MT76_BUS_USB,
};

static void mt792xu_set_bus_hung(struct mt792x_dev *dev)
{
	atomic_set(&dev->mt76.bus_hung, true);

	if (READ_ONCE(dev->mt76.bus) == &mt792xu_bus_hung_ops)
		return;

	WRITE_ONCE(dev->mt76.bus, &mt792xu_bus_hung_ops);
}

void mt792xu_bus_error(struct mt792x_dev *dev, int err)
{
	mt792xu_set_bus_hung(dev);
	mt792xu_queue_usb_reset(dev, err);
}
EXPORT_SYMBOL_GPL(mt792xu_bus_error);

static void mt792xu_ctrl_timeout(struct mt76_dev *mdev, int err)
{
	mt792xu_bus_error(container_of(mdev, struct mt792x_dev, mt76), err);
}

void mt792xu_reset_work_init(struct mt792x_dev *dev)
{
	struct usb_interface *usb_intf = to_usb_interface(dev->mt76.dev);

	INIT_DELAYED_WORK(&dev->usb_reset_work, mt792xu_reset_work);
	dev->usb_probe_jiffies = get_jiffies_64();
	/* Without the record the resets are not counted, only spaced out. */
	dev->usb_reset_rec =
		mt792xu_reset_rec_get(interface_to_usbdev(usb_intf));
	atomic_set(&dev->usb_reset_pending, 0);
	dev->mt76.usb.ctrl_timeout = mt792xu_ctrl_timeout;
	dev->mt76.usb.ctrl_eproto = true;
}
EXPORT_SYMBOL_GPL(mt792xu_reset_work_init);

void mt792xu_reset_work_cleanup(struct mt792x_dev *dev)
{
	struct usb_interface *usb_intf = to_usb_interface(dev->mt76.dev);

	/* Every caller is tearing the device down. A control request that
	 * fails from here on must not queue the work again.
	 */
	atomic_set(&dev->usb_reset_pending, 1);
	disable_delayed_work_sync(&dev->usb_reset_work);

	/* An unplugged device: a reset asked for just before is not counted,
	 * so the device plugged in next starts from zero.
	 */
	if (dev->usb_reset_rec &&
	    interface_to_usbdev(usb_intf)->state == USB_STATE_NOTATTACHED) {
		mutex_lock(&mt792xu_reset_lock);
		dev->usb_reset_rec->issued = false;
		mutex_unlock(&mt792xu_reset_lock);
	}
}
EXPORT_SYMBOL_GPL(mt792xu_reset_work_cleanup);

int mt792xu_check_bus(struct mt792x_dev *dev)
{
	int ret;

	mutex_lock(&dev->mt76.usb.usb_ctrl_mtx);
	ret = mt792xu_read32(&dev->mt76, MT_HW_CHIPID, dev->mt76.usb.data);
	mutex_unlock(&dev->mt76.usb.usb_ctrl_mtx);

	if (ret == sizeof(__le32))
		return 0;

	return ret < 0 ? ret : -EIO;
}
EXPORT_SYMBOL_GPL(mt792xu_check_bus);

int mt792xu_reset_on_bus_error(struct mt792x_dev *dev)
{
	int err;

	/* Once hung, the no-op bus ops stay installed until the queued USB
	 * reset re-probes the device. Do not clear bus_hung here, or the caller
	 * would run a full reset over dropped register I/O and report success.
	 */
	if (atomic_read(&dev->mt76.bus_hung))
		return -EIO;

	err = mt792xu_check_bus(dev);
	if (err) {
		mt792xu_bus_error(dev, err);

		return err;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(mt792xu_reset_on_bus_error);

u32 mt792xu_rr(struct mt76_dev *dev, u32 addr)
{
	u32 ret;

	mutex_lock(&dev->usb.usb_ctrl_mtx);
	ret = ___mt76u_rr(dev, MT_VEND_READ_EXT,
			  USB_DIR_IN | MT_USB_TYPE_VENDOR, addr);
	mutex_unlock(&dev->usb.usb_ctrl_mtx);

	return ret;
}
EXPORT_SYMBOL_GPL(mt792xu_rr);

void mt792xu_wr(struct mt76_dev *dev, u32 addr, u32 val)
{
	mutex_lock(&dev->usb.usb_ctrl_mtx);
	___mt76u_wr(dev, MT_VEND_WRITE_EXT,
		    USB_DIR_OUT | MT_USB_TYPE_VENDOR, addr, val);
	mutex_unlock(&dev->usb.usb_ctrl_mtx);
}
EXPORT_SYMBOL_GPL(mt792xu_wr);

u32 mt792xu_rmw(struct mt76_dev *dev, u32 addr, u32 mask, u32 val)
{
	mutex_lock(&dev->usb.usb_ctrl_mtx);
	val |= ___mt76u_rr(dev, MT_VEND_READ_EXT,
			   USB_DIR_IN | MT_USB_TYPE_VENDOR, addr) & ~mask;
	___mt76u_wr(dev, MT_VEND_WRITE_EXT,
		    USB_DIR_OUT | MT_USB_TYPE_VENDOR, addr, val);
	mutex_unlock(&dev->usb.usb_ctrl_mtx);

	return val;
}
EXPORT_SYMBOL_GPL(mt792xu_rmw);

void mt792xu_copy(struct mt76_dev *dev, u32 offset, const void *data, int len)
{
	struct mt76_usb *usb = &dev->usb;
	int ret, i = 0, batch_len;
	const u8 *val = data;

	len = round_up(len, 4);

	mutex_lock(&usb->usb_ctrl_mtx);
	while (i < len) {
		batch_len = min_t(int, usb->data_len, len - i);
		memcpy(usb->data, val + i, batch_len);
		ret = __mt76u_vendor_request(dev, MT_VEND_WRITE_EXT,
					     USB_DIR_OUT | MT_USB_TYPE_VENDOR,
					     (offset + i) >> 16, offset + i,
					     usb->data, batch_len);
		if (ret < 0)
			break;

		i += batch_len;
	}
	mutex_unlock(&usb->usb_ctrl_mtx);
}
EXPORT_SYMBOL_GPL(mt792xu_copy);

int mt792xu_mcu_power_on(struct mt792x_dev *dev)
{
	int ret;

	ret = mt76u_vendor_request(&dev->mt76, MT_VEND_POWER_ON,
				   USB_DIR_OUT | MT_USB_TYPE_VENDOR,
				   0x0, 0x1, NULL, 0);
	if (ret)
		return ret;

	if (!mt76_poll_msec(dev, MT_CONN_ON_MISC, MT_TOP_MISC2_FW_PWR_ON,
			    MT_TOP_MISC2_FW_PWR_ON, 500)) {
		dev_err(dev->mt76.dev, "Timeout for power on\n");
		ret = -EIO;
	}

	return ret;
}
EXPORT_SYMBOL_GPL(mt792xu_mcu_power_on);

static void mt792xu_cleanup(struct mt792x_dev *dev)
{
	clear_bit(MT76_STATE_INITIALIZED, &dev->mphy.state);
	skb_queue_purge(&dev->mt76.mcu.res_q);
	mt76u_queues_deinit(&dev->mt76);
	mt792xu_wfsys_reset(dev);
}

static u32 mt792xu_uhw_rr(struct mt76_dev *dev, u32 addr)
{
	u32 ret;

	mutex_lock(&dev->usb.usb_ctrl_mtx);
	ret = ___mt76u_rr(dev, MT_VEND_DEV_MODE,
			  USB_DIR_IN | MT_USB_TYPE_UHW_VENDOR, addr);
	mutex_unlock(&dev->usb.usb_ctrl_mtx);

	return ret;
}

static void mt792xu_uhw_wr(struct mt76_dev *dev, u32 addr, u32 val)
{
	mutex_lock(&dev->usb.usb_ctrl_mtx);
	___mt76u_wr(dev, MT_VEND_WRITE,
		    USB_DIR_OUT | MT_USB_TYPE_UHW_VENDOR, addr, val);
	mutex_unlock(&dev->usb.usb_ctrl_mtx);
}

static void mt792xu_dma_prefetch(struct mt792x_dev *dev)
{
#define DMA_PREFETCH_CONF(_idx_, _cnt_, _base_) \
	mt76_rmw(dev, MT_UWFDMA0_TX_RING_EXT_CTRL((_idx_)), \
		 MT_WPDMA0_MAX_CNT_MASK | MT_WPDMA0_BASE_PTR_MASK, \
		 FIELD_PREP(MT_WPDMA0_MAX_CNT_MASK, (_cnt_)) | \
		 FIELD_PREP(MT_WPDMA0_BASE_PTR_MASK, (_base_)))

	DMA_PREFETCH_CONF(0, 4, 0x080);
	DMA_PREFETCH_CONF(1, 4, 0x0c0);
	DMA_PREFETCH_CONF(2, 4, 0x100);
	DMA_PREFETCH_CONF(3, 4, 0x140);
	DMA_PREFETCH_CONF(4, 4, 0x180);
	DMA_PREFETCH_CONF(16, 4, 0x280);
	DMA_PREFETCH_CONF(17, 4, 0x2c0);
}

static void mt792xu_wfdma_init(struct mt792x_dev *dev)
{
	int i;

	mt792xu_dma_prefetch(dev);

	mt76_clear(dev, MT_UWFDMA0_GLO_CFG, MT_WFDMA0_GLO_CFG_OMIT_RX_INFO);
	mt76_set(dev, MT_UWFDMA0_GLO_CFG,
		 MT_WFDMA0_GLO_CFG_OMIT_TX_INFO |
		 MT_WFDMA0_GLO_CFG_OMIT_RX_INFO_PFET2 |
		 MT_WFDMA0_GLO_CFG_FW_DWLD_BYPASS_DMASHDL |
		 MT_WFDMA0_GLO_CFG_TX_DMA_EN |
		 MT_WFDMA0_GLO_CFG_RX_DMA_EN);

	mt76_rmw(dev, MT_DMASHDL_REFILL, MT_DMASHDL_REFILL_MASK, 0xffe00000);
	mt76_clear(dev, MT_DMASHDL_PAGE, MT_DMASHDL_GROUP_SEQ_ORDER);
	mt76_rmw(dev, MT_DMASHDL_PKT_MAX_SIZE,
		 MT_DMASHDL_PKT_MAX_SIZE_PLE | MT_DMASHDL_PKT_MAX_SIZE_PSE,
		 FIELD_PREP(MT_DMASHDL_PKT_MAX_SIZE_PLE, 1) |
		 FIELD_PREP(MT_DMASHDL_PKT_MAX_SIZE_PSE, 0));
	for (i = 0; i < 5; i++)
		mt76_wr(dev, MT_DMASHDL_GROUP_QUOTA(i),
			FIELD_PREP(MT_DMASHDL_GROUP_QUOTA_MIN, 0x3) |
			FIELD_PREP(MT_DMASHDL_GROUP_QUOTA_MAX, 0xfff));
	for (i = 5; i < 16; i++)
		mt76_wr(dev, MT_DMASHDL_GROUP_QUOTA(i),
			FIELD_PREP(MT_DMASHDL_GROUP_QUOTA_MIN, 0x0) |
			FIELD_PREP(MT_DMASHDL_GROUP_QUOTA_MAX, 0x0));
	mt76_wr(dev, MT_DMASHDL_Q_MAP(0), 0x32013201);
	mt76_wr(dev, MT_DMASHDL_Q_MAP(1), 0x32013201);
	mt76_wr(dev, MT_DMASHDL_Q_MAP(2), 0x55555444);
	mt76_wr(dev, MT_DMASHDL_Q_MAP(3), 0x55555444);

	mt76_wr(dev, MT_DMASHDL_SCHED_SET(0), 0x76540132);
	mt76_wr(dev, MT_DMASHDL_SCHED_SET(1), 0xFEDCBA98);

	mt76_set(dev, MT_WFDMA_DUMMY_CR, MT_WFDMA_NEED_REINIT);
}

static int mt792xu_dma_rx_evt_ep4(struct mt792x_dev *dev)
{
	if (!mt76_poll(dev, MT_UWFDMA0_GLO_CFG,
		       MT_WFDMA0_GLO_CFG_RX_DMA_BUSY, 0, 1000))
		return -ETIMEDOUT;

	mt76_clear(dev, MT_UWFDMA0_GLO_CFG, MT_WFDMA0_GLO_CFG_RX_DMA_EN);
	mt76_set(dev, MT_WFDMA_HOST_CONFIG,
		 MT_WFDMA_HOST_CONFIG_USB_RXEVT_EP4_EN);
	mt76_set(dev, MT_UWFDMA0_GLO_CFG, MT_WFDMA0_GLO_CFG_RX_DMA_EN);

	return 0;
}

static void mt792xu_epctl_rst_opt(struct mt792x_dev *dev, bool reset)
{
	u32 val;

	/* usb endpoint reset opt
	 * bits[4,9]: out blk ep 4-9
	 * bits[20,21]: in blk ep 4-5
	 * bits[22]: in int ep 6
	 */
	val = mt792xu_uhw_rr(&dev->mt76, MT_SSUSB_EPCTL_CSR_EP_RST_OPT);
	if (reset)
		val |= GENMASK(9, 4) | GENMASK(22, 20);
	else
		val &= ~(GENMASK(9, 4) | GENMASK(22, 20));
	mt792xu_uhw_wr(&dev->mt76, MT_SSUSB_EPCTL_CSR_EP_RST_OPT, val);
}

static void mt792xu_wait_udma_idle(struct mt792x_dev *dev)
{
	u32 mask = MT_WL_RX_BUSY | MT_WL_TX_BUSY;
	u32 val;

	mt76_set(dev, MT_UDMA_WLCFG_0, MT_WL_RX_FLUSH);

	/* After mt76_set() above, a device that is gone is marked removed.
	 * One that got -EPROTO has its bus marked hung: the poll below then
	 * reads 0 and returns at once.
	 */
	if (test_bit(MT76_REMOVED, &dev->mphy.state))
		return;

	if (mt76_poll_msec(dev, MT_UDMA_WLCFG_0, mask, 0,
			   MT792X_USB_UDMA_IDLE_TIMEOUT))
		return;

	val = mt76_rr(dev, MT_UDMA_WLCFG_0);

	dev_warn(dev->mt76.dev,
		 "UDMA busy before WFSYS reset: WLCFG0=0x%08x\n", val);
}

struct mt792xu_wfsys_desc {
	u32 rst_reg;
	u32 done_reg;
	u32 done_mask;
	u32 done_val;
	u32 delay_ms;
	bool need_status_sel;
};

static const struct mt792xu_wfsys_desc mt7921_wfsys_desc = {
	.rst_reg = MT_CBTOP_RGU_WF_SUBSYS_RST,
	.done_reg = MT_UDMA_CONN_INFRA_STATUS,
	.done_mask = MT_UDMA_CONN_WFSYS_INIT_DONE,
	.done_val = MT_UDMA_CONN_WFSYS_INIT_DONE,
	.delay_ms = 0,
	.need_status_sel = true,
};

static const struct mt792xu_wfsys_desc mt7925_wfsys_desc = {
	.rst_reg = MT7925_CBTOP_RGU_WF_SUBSYS_RST,
	.done_reg = MT7925_WFSYS_INIT_DONE_ADDR,
	.done_mask = U32_MAX,
	.done_val = MT7925_WFSYS_INIT_DONE,
	.delay_ms = 20,
	.need_status_sel = false,
};

int mt792xu_dma_init(struct mt792x_dev *dev, bool resume)
{
	int err;

	mt792xu_wfdma_init(dev);

	mt76_clear(dev, MT_UDMA_WLCFG_0, MT_WL_RX_FLUSH);

	mt76_set(dev, MT_UDMA_WLCFG_0,
		 MT_WL_RX_EN | MT_WL_TX_EN |
		 MT_WL_RX_MPSZ_PAD0 | MT_TICK_1US_EN);
	mt76_rmw(dev, MT_UDMA_WLCFG_1, MT_WL_TX_TMOUT_LMT,
		 FIELD_PREP(MT_WL_TX_TMOUT_LMT,
			    MT792X_USB_TX_TIMEOUT_LIMIT));
	mt76_set(dev, MT_UDMA_WLCFG_0, MT_WL_TX_TMOUT_FUNC_EN);
	mt76_clear(dev, MT_UDMA_WLCFG_0,
		   MT_WL_RX_AGG_TO | MT_WL_RX_AGG_LMT);
	mt76_clear(dev, MT_UDMA_WLCFG_1, MT_WL_RX_AGG_PKT_LMT);

	if (resume)
		return 0;

	err = mt792xu_dma_rx_evt_ep4(dev);
	if (err)
		return err;

	mt792xu_epctl_rst_opt(dev, false);

	return 0;
}
EXPORT_SYMBOL_GPL(mt792xu_dma_init);

int mt792xu_wfsys_reset(struct mt792x_dev *dev)
{
	const struct mt792xu_wfsys_desc *desc = is_connac3(&dev->mt76) ?
						&mt7925_wfsys_desc :
						&mt7921_wfsys_desc;
	u32 val;
	int i;

	if (atomic_read(&dev->mt76.bus_hung))
		return -EIO;

	mt792xu_wait_udma_idle(dev);
	mt792xu_epctl_rst_opt(dev, false);

	val = mt792xu_uhw_rr(&dev->mt76, desc->rst_reg);
	val |= MT_CBTOP_RGU_WF_SUBSYS_RST_WF_WHOLE_PATH;
	mt792xu_uhw_wr(&dev->mt76, desc->rst_reg, val);

	if (desc->delay_ms)
		msleep(desc->delay_ms);
	else
		usleep_range(10, 20);

	val = mt792xu_uhw_rr(&dev->mt76, desc->rst_reg);
	val &= ~MT_CBTOP_RGU_WF_SUBSYS_RST_WF_WHOLE_PATH;
	mt792xu_uhw_wr(&dev->mt76, desc->rst_reg, val);

	if (desc->need_status_sel)
		mt792xu_uhw_wr(&dev->mt76, MT_UDMA_CONN_INFRA_STATUS_SEL, 0);

	for (i = 0; i < MT792x_WFSYS_INIT_RETRY_COUNT; i++) {
		val = mt792xu_uhw_rr(&dev->mt76, desc->done_reg);
		if ((val & desc->done_mask) == desc->done_val)
			break;

		msleep(100);
	}

	if (i == MT792x_WFSYS_INIT_RETRY_COUNT)
		return -ETIMEDOUT;

	return 0;
}
EXPORT_SYMBOL_GPL(mt792xu_wfsys_reset);

int mt792xu_init_reset(struct mt792x_dev *dev)
{
	set_bit(MT76_RESET, &dev->mphy.state);

	wake_up(&dev->mt76.mcu.wait);
	skb_queue_purge(&dev->mt76.mcu.res_q);

	mt76u_stop_rx(&dev->mt76);
	mt76u_stop_tx(&dev->mt76);

	mt792xu_wfsys_reset(dev);

	clear_bit(MT76_RESET, &dev->mphy.state);

	return mt76u_resume_rx(&dev->mt76);
}
EXPORT_SYMBOL_GPL(mt792xu_init_reset);

void mt792xu_stop(struct ieee80211_hw *hw, bool suspend)
{
	struct mt792x_dev *dev = mt792x_hw_dev(hw);

	mt76u_stop_tx(&dev->mt76);
	mt792x_stop(hw, false);
}
EXPORT_SYMBOL_GPL(mt792xu_stop);

void mt792xu_disconnect(struct usb_interface *usb_intf)
{
	struct mt792x_dev *dev = usb_get_intfdata(usb_intf);

	/* The callers have disabled the USB reset work:
	 * mt792xu_reset_work_cleanup().
	 */
	if (!dev)
		return;

	/* A chip reset that succeeds during the teardown would start mac_work
	 * again, and nothing else would cancel it before the device is freed.
	 * Wait for a running reset and reject the resets that an MCU timeout
	 * queues from here on.
	 */
	disable_work_sync(&dev->reset_work);
	disable_delayed_work_sync(&dev->mphy.mac_work);

	mutex_lock(&dev->mt76.mutex);
	set_bit(MT76_RESET, &dev->mphy.state);
	mutex_unlock(&dev->mt76.mutex);
	clear_bit(MT76_STATE_RUNNING, &dev->mphy.state);

	cancel_work_sync(&dev->init_work);
	mt76_worker_disable(&dev->mt76.tx_worker);

	/* Even if the init work did not run, probe has submitted the RX
	 * URBs, so the queues have to be torn down.
	 */
	mt76_unregister_device(&dev->mt76);

	set_bit(MT76_MCU_RESET, &dev->mphy.state);
	wake_up(&dev->mt76.mcu.wait);
	skb_queue_purge(&dev->mt76.mcu.res_q);
	if (!is_connac2(&dev->mt76))
		mt792x_reset_vif_work_cancel(dev);
	mt792xu_cleanup(dev);

	/* The RX path is stopped, so no coredump event can queue the work
	 * again.
	 */
	cancel_delayed_work_sync(&dev->coredump.work);
	skb_queue_purge(&dev->coredump.msg_list);

	set_bit(MT76_REMOVED, &dev->mphy.state);

	usb_set_intfdata(usb_intf, NULL);

	mt76_free_device(&dev->mt76);
}
EXPORT_SYMBOL_GPL(mt792xu_disconnect);

static int __init mt792xu_init(void)
{
	usb_register_notify(&mt792xu_usb_nb);

	return 0;
}
module_init(mt792xu_init);

static void __exit mt792xu_exit(void)
{
	struct mt792xu_reset_rec *rec, *tmp;

	usb_unregister_notify(&mt792xu_usb_nb);

	list_for_each_entry_safe(rec, tmp, &mt792xu_reset_recs, list) {
		list_del(&rec->list);
		kfree(rec);
	}
}
module_exit(mt792xu_exit);

MODULE_DESCRIPTION("MediaTek MT792x USB helpers");
MODULE_LICENSE("Dual BSD/GPL");
MODULE_AUTHOR("Lorenzo Bianconi <lorenzo@kernel.org>");
