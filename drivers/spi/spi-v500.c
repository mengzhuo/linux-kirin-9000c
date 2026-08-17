// SPDX-License-Identifier: GPL-2.0-only
/*
 * HiSilicon V500 SPI controller driver
 *
 * SPI master driver for the HiSilicon V500 SPI controller found on
 * Kirin 9000C SoCs.  PIO mode only; DMA support can be added later.
 */

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/dmaengine.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/spi/spi.h>

/*
 * V500 SPI register offsets (from vendor hs_spi_master reverse engineering,
 * reverse-kernel-report/spi-v500.md — NOT PL022 compatible)
 */
#define V500_SPI_CTRL0		0x000	/* Control register 0 */
#define V500_SPI_CTRL1		0x004	/* Control register 1: mode/width */
#define V500_SPI_EN		0x008	/* Controller enable (bit0) */
#define V500_SPI_SER		0x00C	/* Slave enable (0x6ED: multi-CS) */
#define V500_SPI_BAUDR		0x010	/* Baud rate divider */
#define V500_SPI_TXFIFO		0x014	/* TX FIFO (write data) */
#define V500_SPI_RXFIFO		0x018	/* RX FIFO (read data) */
#define V500_SPI_INT_STATUS	0x01C	/* Interrupt status */
#define V500_SPI_INT_RAW	0x024	/* Raw interrupt status */
#define V500_SPI_INT_MASK	0x028	/* Interrupt mask */
#define V500_SPI_DMA_CTRL	0x030	/* DMA control */
#define V500_SPI_INT_CLR	0x058	/* Interrupt clear (0x1FFF) */
#define V500_SPI_INT_CLR2	0x05C	/* Interrupt clear 2 */

/* CTRL1 (+0x04) bit fields */
#define V500_SPI_CTRL1_DSS_SHIFT	20	/* data width - 1 */
#define V500_SPI_CTRL1_DSS_MASK		GENMASK(23, 20)
#define V500_SPI_CTRL1_COMODE_SHIFT	12	/* com mode from DT */
#define V500_SPI_CTRL1_COMODE_MASK	GENMASK(15, 12)
#define V500_SPI_CTRL1_CTRLLEN_SHIFT	4	/* ctrl len from DT */
#define V500_SPI_CTRL1_CTRLLEN_MASK	GENMASK(7, 4)
#define V500_SPI_CTRL1_CPOL		BIT(2)
#define V500_SPI_CTRL1_CPHA		BIT(3)
#define V500_SPI_CTRL1_LOOPBACK		BIT(1)

/* EN (+0x08) */
#define V500_SPI_EN_ENABLE		BIT(0)

/* INT_RAW (+0x24) */
#define V500_SPI_IR_TXFIFO_EMPTY	BIT(0)
#define V500_SPI_IR_RXFIFO_NONEMPTY	BIT(2)
#define V500_SPI_IR_XFER_DONE		BIT(12)

/* SER/BAUDR magic values (vendor hs_spi_transfer_one_message) */
#define V500_SPI_SER_DEFAULT		0x6ED
#define V500_SPI_BAUDR_DEFAULT		0x3FF
#define V500_SPI_BAUDR_CS_RELEASE	0x004	/* CS release value */
#define V500_SPI_INT_CLR_ALL		0x1FFF

#define V500_SPI_TIMEOUT_MS	100

struct spi_v500 {
	void __iomem		*base;
	dma_addr_t		mapbase;
	struct spi_controller	*ctrl;
	struct clk		*spi_clk;
	struct clk		*pclk;
	int			irq;
	int			bus_id;
	u32			clock_rate;
	bool			hw_mutex;
	bool			enable_dma;
	struct dma_chan		*dma_rx;
	struct dma_chan		*dma_tx;
	struct completion	dma_rx_complete;
	struct completion	dma_tx_complete;
};

static inline u32 spi_v500_read(struct spi_v500 *sv, unsigned int reg)
{
	return readl(sv->base + reg);
}

static inline void spi_v500_write(struct spi_v500 *sv, unsigned int reg, u32 val)
{
	writel(val, sv->base + reg);
}

static void spi_v500_init_hw(struct spi_v500 *sv)
{
	/* Vendor hs_spi_transfer_one_message init sequence:
	 * CTRL0, CTRL1, EN, SER(0x6ED), BAUDR(0x3FF), INT_MASK(0x3FF),
	 * each write followed by dmb oshst.
	 */
	spi_v500_write(sv, V500_SPI_CTRL0, 0);
	spi_v500_write(sv, V500_SPI_CTRL1, 0);
	spi_v500_write(sv, V500_SPI_EN, 0);
	spi_v500_write(sv, V500_SPI_SER, V500_SPI_SER_DEFAULT);
	spi_v500_write(sv, V500_SPI_BAUDR, V500_SPI_BAUDR_DEFAULT);
	spi_v500_write(sv, V500_SPI_INT_MASK, V500_SPI_BAUDR_DEFAULT);
	spi_v500_write(sv, V500_SPI_INT_CLR, V500_SPI_INT_CLR_ALL);
}

static int spi_v500_setup(struct spi_device *spi)
{
	struct spi_v500 *sv = spi_controller_get_devdata(spi->controller);
	u32 cr1;
	int bits;

	bits = spi->bits_per_word;
	if (bits < 4 || bits > 32)
		return -EINVAL;

	/* CTRL1: data_width-1 << 20, CPOL << 2, CPHA << 3 (vendor layout) */
	cr1 = ((bits - 1) << V500_SPI_CTRL1_DSS_SHIFT) &
	      V500_SPI_CTRL1_DSS_MASK;
	if (spi->mode & SPI_CPOL)
		cr1 |= V500_SPI_CTRL1_CPOL;
	if (spi->mode & SPI_CPHA)
		cr1 |= V500_SPI_CTRL1_CPHA;

	/* Disable while configuring */
	spi_v500_write(sv, V500_SPI_EN, 0);

	spi_v500_write(sv, V500_SPI_CTRL1, cr1);

	/* Re-enable */
	spi_v500_write(sv, V500_SPI_EN, V500_SPI_EN_ENABLE);

	return 0;
}

static void spi_v500_dma_rx_callback(void *data)
{
	complete(data);
}

static void spi_v500_dma_tx_callback(void *data)
{
	complete(data);
}

static bool spi_v500_can_dma(struct spi_controller *ctrl,
			     struct spi_device *spi,
			     struct spi_transfer *tfr)
{
	struct spi_v500 *sv = spi_controller_get_devdata(ctrl);

	if (!sv->dma_tx || !sv->dma_rx)
		return false;
	return tfr->len > 16;
}

static int spi_v500_pio_xfer(struct spi_v500 *sv, struct spi_transfer *tfr)
{
	struct spi_controller *ctrl = sv->ctrl;
	const u8 *tx_buf = tfr->tx_buf;
	u8 *rx_buf = tfr->rx_buf;
	unsigned int len = tfr->len;
	unsigned int timeout;
	u32 ir, data;

	/* Vendor init sequence before each transfer */
	spi_v500_write(sv, V500_SPI_CTRL0, 0);
	spi_v500_write(sv, V500_SPI_CTRL1, 0);
	spi_v500_write(sv, V500_SPI_EN, 0);
	spi_v500_write(sv, V500_SPI_SER, V500_SPI_SER_DEFAULT);
	spi_v500_write(sv, V500_SPI_BAUDR, V500_SPI_BAUDR_DEFAULT);
	spi_v500_write(sv, V500_SPI_INT_MASK, V500_SPI_BAUDR_DEFAULT);
	dmb(oshst);

	/* Enable SPI */
	spi_v500_write(sv, V500_SPI_EN, V500_SPI_EN_ENABLE);

	while (len) {
		if (tx_buf) {
			/* TX FIFO empty (INT_RAW bit0) */
			timeout = V500_SPI_TIMEOUT_MS;
			do {
				ir = spi_v500_read(sv, V500_SPI_INT_RAW);
				if (!timeout--) {
					dev_err(&ctrl->dev,
						"TX FIFO timeout on bus %d\n",
						sv->bus_id);
					return -ETIMEDOUT;
				}
				cpu_relax();
			} while (!(ir & V500_SPI_IR_TXFIFO_EMPTY));

			spi_v500_write(sv, V500_SPI_TXFIFO, *tx_buf++);
			len--;
		} else {
			spi_v500_write(sv, V500_SPI_TXFIFO, 0);
			len--;
		}

		if (rx_buf) {
			/* RX FIFO non-empty (INT_RAW bit2) */
			timeout = V500_SPI_TIMEOUT_MS;
			do {
				ir = spi_v500_read(sv, V500_SPI_INT_RAW);
				if (!timeout--) {
					dev_err(&ctrl->dev,
						"RX FIFO timeout on bus %d\n",
						sv->bus_id);
					return -ETIMEDOUT;
				}
				cpu_relax();
			} while (!(ir & V500_SPI_IR_RXFIFO_NONEMPTY));

			data = spi_v500_read(sv, V500_SPI_RXFIFO);
			*rx_buf++ = (u8)data;
		} else {
			timeout = V500_SPI_TIMEOUT_MS;
			do {
				ir = spi_v500_read(sv, V500_SPI_INT_RAW);
				if (!timeout--)
					break;
				cpu_relax();
			} while (!(ir & V500_SPI_IR_RXFIFO_NONEMPTY));

			if (ir & V500_SPI_IR_RXFIFO_NONEMPTY)
				(void)spi_v500_read(sv, V500_SPI_RXFIFO);
		}
	}

	/* Vendor CS release: write 4 to BAUDR */
	spi_v500_write(sv, V500_SPI_BAUDR, V500_SPI_BAUDR_CS_RELEASE);

	return 0;
}

static int spi_v500_dma_xfer(struct spi_v500 *sv, struct spi_transfer *tfr)
{
	struct spi_controller *ctrl = sv->ctrl;
	struct dma_slave_config txconf = {}, rxconf = {};
	struct dma_async_tx_descriptor *txdesc, *rxdesc;
	int ret;

	memset(&txconf, 0, sizeof(txconf));
	txconf.direction = DMA_MEM_TO_DEV;
	txconf.dst_addr = (dma_addr_t)(sv->mapbase + V500_SPI_TXFIFO);
	txconf.dst_addr_width = DMA_SLAVE_BUSWIDTH_1_BYTE;
	txconf.dst_maxburst = 4;
	ret = dmaengine_slave_config(sv->dma_tx, &txconf);
	if (ret)
		return ret;

	memset(&rxconf, 0, sizeof(rxconf));
	rxconf.direction = DMA_DEV_TO_MEM;
	rxconf.src_addr = (dma_addr_t)(sv->mapbase + V500_SPI_RXFIFO);
	rxconf.src_addr_width = DMA_SLAVE_BUSWIDTH_1_BYTE;
	rxconf.src_maxburst = 4;
	ret = dmaengine_slave_config(sv->dma_rx, &rxconf);
	if (ret)
		return ret;

	reinit_completion(&sv->dma_tx_complete);
	txdesc = dmaengine_prep_slave_sg(sv->dma_tx, tfr->tx_sg.sgl,
					 tfr->tx_sg.nents, DMA_MEM_TO_DEV,
					 DMA_PREP_INTERRUPT | DMA_CTRL_ACK);
	if (!txdesc)
		return -ENOMEM;
	txdesc->callback = spi_v500_dma_tx_callback;
	txdesc->callback_param = &sv->dma_tx_complete;
	dmaengine_submit(txdesc);
	dma_async_issue_pending(sv->dma_tx);

	if (tfr->rx_buf) {
		reinit_completion(&sv->dma_rx_complete);
		rxdesc = dmaengine_prep_slave_sg(sv->dma_rx, tfr->rx_sg.sgl,
						 tfr->rx_sg.nents, DMA_DEV_TO_MEM,
						 DMA_PREP_INTERRUPT | DMA_CTRL_ACK);
		if (!rxdesc) {
			dmaengine_terminate_sync(sv->dma_tx);
			return -ENOMEM;
		}
		rxdesc->callback = spi_v500_dma_rx_callback;
		rxdesc->callback_param = &sv->dma_rx_complete;
		dmaengine_submit(rxdesc);
		dma_async_issue_pending(sv->dma_rx);
	}

	spi_v500_write(sv, V500_SPI_DMA_CTRL, 0x3);

	if (!wait_for_completion_timeout(&sv->dma_tx_complete,
					 msecs_to_jiffies(V500_SPI_TIMEOUT_MS))) {
		dev_err(&ctrl->dev, "DMA TX timeout\n");
		dmaengine_terminate_sync(sv->dma_tx);
		if (tfr->rx_buf)
			dmaengine_terminate_sync(sv->dma_rx);
		spi_v500_write(sv, V500_SPI_DMA_CTRL, 0);
		return -ETIMEDOUT;
	}

	if (tfr->rx_buf) {
		if (!wait_for_completion_timeout(&sv->dma_rx_complete,
						 msecs_to_jiffies(V500_SPI_TIMEOUT_MS))) {
			dev_err(&ctrl->dev, "DMA RX timeout\n");
			dmaengine_terminate_sync(sv->dma_rx);
			spi_v500_write(sv, V500_SPI_DMA_CTRL, 0);
			return -ETIMEDOUT;
		}
	}

	spi_v500_write(sv, V500_SPI_DMA_CTRL, 0);
	return 0;
}

static int spi_v500_transfer_one(struct spi_controller *ctrl,
				 struct spi_device *spi,
				 struct spi_transfer *tfr)
{
	struct spi_v500 *sv = spi_controller_get_devdata(ctrl);
	int ret;

	if (spi_v500_can_dma(ctrl, spi, tfr)) {
		ret = spi_v500_dma_xfer(sv, tfr);
		if (!ret)
			return 0;
		/* DMA setup failed, fall through to PIO */
	}

	return spi_v500_pio_xfer(sv, tfr);
}

static int spi_v500_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct spi_controller *ctrl;
	struct spi_v500 *sv;
	int ret;

	ctrl = devm_spi_alloc_host(dev, sizeof(*sv));
	if (!ctrl)
		return -ENOMEM;

	sv = spi_controller_get_devdata(ctrl);
	sv->ctrl = ctrl;
	platform_set_drvdata(pdev, ctrl);

	sv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(sv->base))
		return PTR_ERR(sv->base);
	{
		struct resource *res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
		if (res)
			sv->mapbase = res->start;
	}

	/* Get clocks: first is SPI functional clock, second is APB bus clock */
	sv->spi_clk = devm_clk_get(dev, NULL);
	if (IS_ERR(sv->spi_clk))
		return dev_err_probe(dev, PTR_ERR(sv->spi_clk),
				     "failed to get spi clock\n");

	sv->pclk = devm_clk_get_optional(dev, "apb_pclk");
	if (IS_ERR(sv->pclk))
		return dev_err_probe(dev, PTR_ERR(sv->pclk),
				     "failed to get apb_pclk\n");

	/* IRQ is optional for PIO mode */
	sv->irq = platform_get_irq_optional(pdev, 0);

	/* Parse DT properties */
	of_property_read_u32(dev->of_node, "bus-id", &sv->bus_id);
	/* clock-rate may be <freq> (1 cell) or <0 freq> (2-cell addr format) */
	if (of_property_read_u32(dev->of_node, "clock-rate", &sv->clock_rate)) {
		u32 rate[2];

		if (!of_property_read_u32_array(dev->of_node, "clock-rate",
						rate, 2))
			sv->clock_rate = rate[1];
	}
	{
		u32 num_cs;
		if (!of_property_read_u32(dev->of_node, "num-cs", &num_cs))
			ctrl->num_chipselect = num_cs;
	}
	sv->hw_mutex = of_property_read_bool(dev->of_node, "hardware-mutex");
	sv->enable_dma = of_property_read_bool(dev->of_node, "enable-dma");

	if (sv->enable_dma) {
		sv->dma_rx = dma_request_chan(dev, "rx");
		if (IS_ERR(sv->dma_rx)) {
			dev_dbg(dev, "no RX DMA channel: %ld\n",
				PTR_ERR(sv->dma_rx));
			sv->dma_rx = NULL;
		}
		sv->dma_tx = dma_request_chan(dev, "tx");
		if (IS_ERR(sv->dma_tx)) {
			dev_dbg(dev, "no TX DMA channel: %ld\n",
				PTR_ERR(sv->dma_tx));
			sv->dma_tx = NULL;
		}
		if (sv->dma_rx && sv->dma_tx) {
			init_completion(&sv->dma_rx_complete);
			init_completion(&sv->dma_tx_complete);
			ctrl->can_dma = spi_v500_can_dma;
			dev_info(dev, "DMA enabled\n");
		} else {
			if (sv->dma_rx)
				dma_release_channel(sv->dma_rx);
			if (sv->dma_tx)
				dma_release_channel(sv->dma_tx);
			sv->dma_rx = sv->dma_tx = NULL;
		}
	}

	/* Enable clocks */
	ret = clk_prepare_enable(sv->spi_clk);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable spi clock\n");

	ret = clk_prepare_enable(sv->pclk);
	if (ret) {
		clk_disable_unprepare(sv->spi_clk);
		return dev_err_probe(dev, ret, "failed to enable apb_pclk\n");
	}

	/* Configure controller defaults */
	ctrl->mode_bits = SPI_CPOL | SPI_CPHA | SPI_CS_HIGH | SPI_NO_CS;
	ctrl->bits_per_word_mask = SPI_BPW_RANGE_MASK(4, 32);
	ctrl->num_chipselect = 4;
	ctrl->setup = spi_v500_setup;
	ctrl->transfer_one = spi_v500_transfer_one;
	ctrl->dev.of_node = dev->of_node;

	if (sv->clock_rate)
		ctrl->max_speed_hz = sv->clock_rate;

	spi_v500_init_hw(sv);

	ret = devm_spi_register_controller(dev, ctrl);
	if (ret) {
		dev_err(dev, "failed to register SPI controller (bus %d): %d\n",
			sv->bus_id, ret);
		goto err_clk;
	}

	dev_info(dev, "V500 SPI bus %d registered (rate %u Hz%s)\n",
		 sv->bus_id, sv->clock_rate,
		 sv->hw_mutex ? ", hw-mutex" : "");

	return 0;

err_clk:
	clk_disable_unprepare(sv->pclk);
	clk_disable_unprepare(sv->spi_clk);
	return ret;
}

static void spi_v500_remove(struct platform_device *pdev)
{
	struct spi_controller *ctrl = platform_get_drvdata(pdev);
	struct spi_v500 *sv = spi_controller_get_devdata(ctrl);

	if (sv->dma_rx)
		dma_release_channel(sv->dma_rx);
	if (sv->dma_tx)
		dma_release_channel(sv->dma_tx);
}

static const struct of_device_id spi_v500_of_match[] = {
	{ .compatible = "spi-v500-master" },
	{},
};
MODULE_DEVICE_TABLE(of, spi_v500_of_match);

static struct platform_driver spi_v500_driver = {
	.probe = spi_v500_probe,
	.remove = spi_v500_remove,
	.driver = {
		.name = "spi-v500",
		.of_match_table = spi_v500_of_match,
	},
};
module_platform_driver(spi_v500_driver);

MODULE_DESCRIPTION("HiSilicon V500 SPI controller driver");
MODULE_LICENSE("GPL");
