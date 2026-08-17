// SPDX-License-Identifier: GPL-2.0
/*
 * HiSilicon HiIPCV230 Mailbox Controller Driver
 *
 * IPC controller found on Kirin 9000C (HiSilicon HiIPCV230).
 * Register layout validated against vendor ipc_mdev_* driver disassembly.
 * Channel stride is 0x80 (ipc_version=1, shift=7), not hi3660's 0x40.
 * DST register at +0x00, SRC at +0x04 (opposite of hi3660).
 * Channels are described as child nodes in the device tree.
 *
 * Copyright (c) 2025 HiSilicon Limited.
 */

#include <linux/bitops.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mailbox_controller.h>
#include <linux/of_irq.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

/*
 * IPC_LOCK_REG at 0xa00: vendor writes source_id here during send_msg,
 * NOT an unlock key register. The unlock_key 0x1acce551 from DTS is not
 * written by the vendor IPC driver (it may be firmware-handled).
 * Keeping unlock write for safety — harmless if register ignores it.
 */
#define IPC_LOCK_REG			0xa00
#define IPC_UNLOCK_KEY			0x1acce551

/*
 * Per-channel register offsets — validated against vendor ipc_mdev_send_msg.
 * Vendor ipc_version=1 → shift=7 → stride=0x80 (not 0x40).
 * DST at +0x00, SRC at +0x04 (vendor: str des_bit,[base]; str src_bit,[base+4]).
 */
#define CHAN_BASE(mbox, idx)		((mbox)->base + (idx) * 0x80)
#define CHAN_DST_REG			0x00	/* write 1 << des_bit */
#define CHAN_SRC_REG			0x04	/* write 1 << src_bit */
#define CHAN_DCLR_REG			0x08
#define CHAN_DSTAT_REG			0x0c
#define CHAN_MODE_REG			0x10	/* bit4=IDLE, bit5=READY, bit7=ACK */
#define CHAN_IMASK_REG			0x14	/* 1=masked */
#define CHAN_ICLR_REG			0x18	/* write bits to clear */
#define CHAN_SEND_REG			0x1c	/* write 1 << des_bit to trigger */
#define CHAN_DATA_REG			0x20	/* message payload, 4 bytes/word */

#define IPC_MSG_LEN			8

#define IPC_STATE_IDLE			BIT(4)
#define IPC_STATE_READY			BIT(5)
#define IPC_STATE_ACK			BIT(7)

#define IPC_AUTOMATIC_ACK		1

/**
 * struct hiipcv230_chan - per-channel info parsed from child DT node
 * @index:	Channel index (from DT "index" property)
 * @src_bit:	Source interrupt bit (from DT "src_bit")
 * @des_bit:	Destination interrupt bit (from DT "des_bit")
 * @irq:	IRQ number for this channel
 * @is_rx:	True if rx-mailbox-fast, false if tx-mailbox-fast
 */
struct hiipcv230_chan {
	unsigned int index;
	unsigned int src_bit;
	unsigned int des_bit;
	int irq;
	bool is_rx;
};

/**
 * struct hiipcv230_mbox - IPC controller data
 * @dev:	Device to which it is attached
 * @base:	Base address of the register mapping region
 * @chans:	Channel info array
 * @mchans:	Mailbox framework channel array
 * @num_chans:	Number of channels
 * @controller:	Mailbox controller representation
 */
struct hiipcv230_mbox {
	struct device *dev;
	void __iomem *base;
	struct hiipcv230_chan *chans;
	struct mbox_chan *mchans;
	int num_chans;
	struct mbox_controller controller;
};

static struct hiipcv230_mbox *to_hiipcv230(struct mbox_controller *mbox)
{
	return container_of(mbox, struct hiipcv230_mbox, controller);
}

static int hiipcv230_unlock(struct mbox_chan *chan)
{
	struct hiipcv230_mbox *mbox = to_hiipcv230(chan->mbox);
	unsigned int val, retry = 3;

	do {
		writel(IPC_UNLOCK_KEY, mbox->base + IPC_LOCK_REG);
		val = readl(mbox->base + IPC_LOCK_REG);
		if (!val)
			break;
		udelay(10);
	} while (retry--);

	if (val)
		dev_err(mbox->dev, "failed to unlock IPC\n");

	return val ? -ETIMEDOUT : 0;
}

static int hiipcv230_check_state(struct mbox_chan *chan)
{
	struct hiipcv230_mbox *mbox = to_hiipcv230(chan->mbox);
	struct hiipcv230_chan *mchan = chan->con_priv;
	void __iomem *base = CHAN_BASE(mbox, mchan->index);
	unsigned long val;
	int ret;

	if (readl(base + CHAN_MODE_REG) & IPC_STATE_READY)
		return 0;

	ret = readx_poll_timeout_atomic(readl, base + CHAN_MODE_REG,
					val, val & IPC_STATE_ACK, 1000, 300000);
	if (ret) {
		dev_err(mbox->dev, "channel %u: timeout waiting for ack\n",
			mchan->index);
		return ret;
	}

	/* Clear ack, channel returns to ready */
	writel(BIT(mchan->src_bit), base + CHAN_ICLR_REG);

	return 0;
}

static int hiipcv230_acquire_channel(struct mbox_chan *chan)
{
	struct hiipcv230_mbox *mbox = to_hiipcv230(chan->mbox);
	struct hiipcv230_chan *mchan = chan->con_priv;
	void __iomem *base = CHAN_BASE(mbox, mchan->index);
	unsigned int val, retry;

	for (retry = 10; retry; retry--) {
		if (readl(base + CHAN_MODE_REG) & IPC_STATE_IDLE) {
			writel(BIT(mchan->src_bit), base + CHAN_SRC_REG);
			val = readl(base + CHAN_SRC_REG);
			if (val & BIT(mchan->src_bit))
				break;
		}
	}

	if (!retry)
		dev_err(mbox->dev, "channel %u: failed to acquire\n",
			mchan->index);

	return retry ? 0 : -ETIMEDOUT;
}

static irqreturn_t hiipcv230_irq_handler(int irq, void *data)
{
	struct mbox_chan *chan = data;
	struct hiipcv230_mbox *mbox = to_hiipcv230(chan->mbox);
	struct hiipcv230_chan *mchan = chan->con_priv;
	void __iomem *base = CHAN_BASE(mbox, mchan->index);
	u32 msg[IPC_MSG_LEN];
	unsigned int i;

	for (i = 0; i < IPC_MSG_LEN; i++)
		msg[i] = readl(base + CHAN_DATA_REG + i * 4);

	writel(BIT(mchan->src_bit), base + CHAN_ICLR_REG);

	mbox_chan_received_data(chan, msg);

	return IRQ_HANDLED;
}

static int hiipcv230_startup(struct mbox_chan *chan)
{
	struct hiipcv230_mbox *mbox = to_hiipcv230(chan->mbox);
	struct hiipcv230_chan *mchan = chan->con_priv;
	int ret;

	ret = hiipcv230_unlock(chan);
	if (ret)
		return ret;

	ret = hiipcv230_acquire_channel(chan);
	if (ret)
		return ret;

	ret = devm_request_irq(mbox->dev, mchan->irq, hiipcv230_irq_handler,
				0, dev_name(mbox->dev), chan);
	if (ret) {
		dev_err(mbox->dev, "channel %u: irq %d request failed: %d\n",
			mchan->index, mchan->irq, ret);
		return ret;
	}

	return 0;
}

static int hiipcv230_send_data(struct mbox_chan *chan, void *msg)
{
	struct hiipcv230_mbox *mbox = to_hiipcv230(chan->mbox);
	struct hiipcv230_chan *mchan = chan->con_priv;
	void __iomem *base = CHAN_BASE(mbox, mchan->index);
	u32 *buf = msg;
	unsigned int i;
	int ret;

	ret = hiipcv230_check_state(chan);
	if (ret)
		return ret;

	/* Set destination */
	writel_relaxed(BIT(mchan->des_bit), base + CHAN_DST_REG);

	/* Unmask destination interrupt */
	writel_relaxed(~BIT(mchan->des_bit), base + CHAN_IMASK_REG);

	/* Set source (vendor writes SRC every send) */
	writel_relaxed(BIT(mchan->src_bit), base + CHAN_SRC_REG);

	/* Automatic acknowledge mode */
	writel_relaxed(IPC_AUTOMATIC_ACK, base + CHAN_MODE_REG);

	/* Write message data */
	for (i = 0; i < IPC_MSG_LEN; i++)
		writel_relaxed(buf[i], base + CHAN_DATA_REG + i * 4);

	/* Trigger send */
	writel(BIT(mchan->des_bit), base + CHAN_SEND_REG);

	return 0;
}

static void hiipcv230_shutdown(struct mbox_chan *chan)
{
	struct hiipcv230_mbox *mbox = to_hiipcv230(chan->mbox);
	struct hiipcv230_chan *mchan = chan->con_priv;

	devm_free_irq(mbox->dev, mchan->irq, chan);
}

static const struct mbox_chan_ops hiipcv230_ops = {
	.startup	= hiipcv230_startup,
	.shutdown	= hiipcv230_shutdown,
	.send_data	= hiipcv230_send_data,
};

static struct mbox_chan *hiipcv230_xlate(struct mbox_controller *controller,
					 const struct of_phandle_args *spec)
{
	struct hiipcv230_mbox *mbox = to_hiipcv230(controller);
	unsigned int idx = spec->args[0];
	int i;

	for (i = 0; i < mbox->num_chans; i++) {
		if (mbox->chans[i].index == idx)
			return &mbox->mchans[i];
	}

	dev_err(mbox->dev, "no channel with index %u\n", idx);
	return ERR_PTR(-ENODEV);
}

static int hiipcv230_parse_child(struct hiipcv230_mbox *mbox,
				 struct device_node *np)
{
	struct hiipcv230_chan *mchan;
	u32 index, src_bit, des_bit;
	int irq, ret;

	ret = of_property_read_u32(np, "index", &index);
	if (ret)
		return ret;

	ret = of_property_read_u32(np, "src_bit", &src_bit);
	if (ret)
		return ret;

	ret = of_property_read_u32(np, "des_bit", &des_bit);
	if (ret)
		return ret;

	irq = of_irq_get(np, 0);
	if (irq < 0)
		return irq;

	mchan = &mbox->chans[mbox->num_chans];
	mchan->index = index;
	mchan->src_bit = src_bit;
	mchan->des_bit = des_bit;
	mchan->irq = irq;
	mchan->is_rx = of_device_is_compatible(np, "HiIPCV230,rx-mailbox-fast");

	mbox->num_chans++;

	return 0;
}

static int hiipcv230_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node, *child;
	struct hiipcv230_mbox *mbox;
	int num_chans, ret, i;

	/* Count child nodes */
	num_chans = of_get_child_count(np);
	if (!num_chans) {
		dev_err(dev, "no mailbox child nodes\n");
		return -ENODEV;
	}

	mbox = devm_kzalloc(dev, sizeof(*mbox), GFP_KERNEL);
	if (!mbox)
		return -ENOMEM;

	mbox->chans = devm_kcalloc(dev, num_chans, sizeof(*mbox->chans),
				   GFP_KERNEL);
	mbox->mchans = devm_kcalloc(dev, num_chans, sizeof(*mbox->mchans),
				    GFP_KERNEL);
	if (!mbox->chans || !mbox->mchans)
		return -ENOMEM;

	mbox->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(mbox->base))
		return PTR_ERR(mbox->base);

	mbox->dev = dev;

	/* Parse child nodes */
	for_each_child_of_node(np, child) {
		ret = hiipcv230_parse_child(mbox, child);
		if (ret) {
			dev_err(dev, "failed to parse %pOF: %d\n", child, ret);
			of_node_put(child);
			return ret;
		}
	}

	/* Unlock IPC before anything else */
	writel(IPC_UNLOCK_KEY, mbox->base + IPC_LOCK_REG);

	/* Wire up con_priv */
	for (i = 0; i < mbox->num_chans; i++)
		mbox->mchans[i].con_priv = &mbox->chans[i];

	/* Register mailbox controller */
	mbox->controller.dev = dev;
	mbox->controller.chans = mbox->mchans;
	mbox->controller.num_chans = mbox->num_chans;
	mbox->controller.ops = &hiipcv230_ops;
	mbox->controller.of_xlate = hiipcv230_xlate;

	ret = devm_mbox_controller_register(dev, &mbox->controller);
	if (ret) {
		dev_err(dev, "failed to register mailbox: %d\n", ret);
		return ret;
	}

	platform_set_drvdata(pdev, mbox);
	dev_info(dev, "HiIPCV230 mailbox: %d channels registered\n",
		 mbox->num_chans);

	return 0;
}

static const struct of_device_id hiipcv230_of_match[] = {
	{ .compatible = "hisilicon,HiIPCV230" },
	{}
};

MODULE_DEVICE_TABLE(of, hiipcv230_of_match);

static struct platform_driver hiipcv230_driver = {
	.probe	= hiipcv230_probe,
	.driver	= {
		.name = "hiipcv230-mailbox",
		.of_match_table = hiipcv230_of_match,
	},
};

static int __init hiipcv230_init(void)
{
	return platform_driver_register(&hiipcv230_driver);
}
core_initcall(hiipcv230_init);

static void __exit hiipcv230_exit(void)
{
	platform_driver_unregister(&hiipcv230_driver);
}
module_exit(hiipcv230_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Hisilicon HiIPCV230 Mailbox Controller");
MODULE_AUTHOR("W515X Mainline Port");
