// SPDX-License-Identifier: GPL-2.0+
/*
 * HiSilicon UART V500 serial driver (Kirin 9000C / Charlotte)
 *
 * Non-standard 16550 variant register layout:
 *   0x00 - DR   (Data Register / Receive Buffer)
 *   0x04 - IER  (Interrupt Enable Register)
 *   0x08 - IIR  (read) / FCR (write)
 *   0x0c - THR  (Transmit Holding Register)
 *   0x10 - LCR  (Line Control Register)
 *   0x14 - LSR  (Line Status Register)
 *   0x18 - MSR  (Modem Status Register)
 *   0x1c - DLL  (Divisor Latch Low, DLAB=1)
 *   0x20 - DLM  (Divisor Latch High, DLAB=1)
 *   0x24 - MCR  (Modem Control Register, extended)
 */
#include <linux/module.h>
#include <linux/console.h>
#include <linux/serial_core.h>
#include <linux/serial_reg.h>
#include <linux/tty.h>
#include <linux/of_irq.h>
#include <linux/tty_flip.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/interrupt.h>

#define V500_PORT_TYPE		"v500"
#define V500_NR_PORTS		1
#define V500_NAME		"ttyHW"

/* Vendor V500 register layout (uart_v500_reg.h) — NOT 16550 compatible */
#define V500_BAUD_CFG		0x000
#define V500_FRAME_CFG		0x004
#define V500_FIFO_CFG		0x008
#define V500_TX_FIFO		0x00c	/* TX data (writeb) */
#define V500_RX_FIFO		0x010	/* RX data (readl) */
#define V500_STAT		0x014	/* status: bit0=TX_busy(1=busy) */
#define V500_INT_CLR		0x018	/* write-1-clear (build285/291 verified: no storm) */
#define V500_INT_MSK		0x01c	/* mask (build285/291 verified: irq fires) */
#define V500_INT_RAW		0x020	/* raw status; vendor writes 0x7fa = clear */
#define V500_INT_STAT		0x028	/* vendor int_handler READS this (status) */
#define V500_CONFIG		0x028	/* read=status, write=UART enable (same addr) */
#define V500_FIFO_CFG		0x100	/* vendor table[10]: FIFO+UART enable 0x04070407
					 * (cold boot REQUIRED - kexec happened to work
					 * because firmware already wrote it) */

#define V500_STAT_TX_BUSY	BIT(3)	/* build194: vendor uart_v500_write
					 * waits for STATUS bit3 (fifo space)
					 * before THR, bit0 (shift done) after */
#define V500_STAT_RXEMPTY	BIT(4)	/* build201: vendor uart_v500_fifo_to_tty
					 * (0x158c5b8) tbnz w0,#4 exits RX loop
					 * when set = RX FIFO empty (was BIT(6)) */
#define V500_STAT_TXFF		BIT(5)
#define V500_STAT_RXFF		BIT(7)

#define V500_INT_RXS		0x780	/* vendor int_handler tst w20,#0x780
					 * (bits[10:7]) -> uart_v500_dma_rx_chars.
					 * RX is DMA-driven, NOT bit2. */
#define V500_INT_TXS		BIT(1)	/* vendor bit1 -> uart_v500_stop_tx */
#define V500_INT_RTS		BIT(0)
#define V500_INT_FES		BIT(3)
#define V500_INT_PES		BIT(4)
#define V500_INT_BES		BIT(5)
#define V500_INT_OES		BIT(6)
#define V500_MSK_INT_ALL		0x7FA	/* vendor startup writes 0x7fa to
					 * INT_MSK(0x20): enable bits[10:1] except
					 * bit0. RX = bits[10:7] (0x780) is enabled.
					 * (0x7d/0x5 go to INT_CLR 0x1c = clear.) */

#define V500_CFG_FIFO_EN	0x04000400
#define V500_CFG_UART_EN	0x00010001
#define V500_CFG_RX_EN		0x00040004
#define V500_CFG_TX_EN		0x00020002
#define V500_CFG_DIS_ALL		0xFFFF0000

#define V500_UART0_ADDR		0xff894000
#define V500_UART_CLK		19200000

static struct uart_driver v500_driver;
static struct uart_port v500_ports[V500_NR_PORTS];

static void v500_rx_chars(struct uart_port *port)
{
	unsigned int status;

	while (1) {
		status = readl(port->membase + V500_STAT);
		if (status & V500_STAT_RXEMPTY)
			break;

		unsigned char ch = readl(port->membase + V500_RX_FIFO) & 0xff;
		unsigned int flag = TTY_NORMAL;

		port->icount.rx++;

		if (unlikely(status & (V500_INT_BES | V500_INT_PES | V500_INT_FES))) {
			if (status & V500_INT_BES) {
				flag = TTY_BREAK;
				port->icount.brk++;
			} else if (status & V500_INT_PES) {
				flag = TTY_PARITY;
				port->icount.parity++;
			} else if (status & V500_INT_FES) {
				flag = TTY_FRAME;
				port->icount.frame++;
			}
			if (status & V500_INT_OES)
				port->icount.overrun++;
		}

		if (uart_handle_sysrq_char(port, ch))
			continue;
		uart_insert_char(port, status, V500_INT_OES, ch, flag);
	}
	tty_flip_buffer_push(&port->state->port);
}

static void v500_tx_chars(struct uart_port *port)
{
	unsigned int status;
	int count = 64;

	while (count-- > 0) {
		status = readl(port->membase + V500_STAT);
		/* build191 REVERTED: don't wait on TX_BUSY here — this runs
		 * in irq context (v500_int_handler -> tx_chars) and the wait
		 * stalls the CPU before /init. break + retry like build190. */
		if (status & V500_STAT_TX_BUSY)
			break;
		if (kfifo_is_empty(&port->state->port.xmit_fifo))
			break;

		unsigned char ch;

		kfifo_get(&port->state->port.xmit_fifo, &ch);
		writeb(ch, port->membase + V500_TX_FIFO);
		port->icount.tx++;
	}

	if (kfifo_is_empty(&port->state->port.xmit_fifo)) {
		unsigned int msk = readl(port->membase + V500_INT_MSK);

		msk &= ~V500_INT_TXS;
		writel(msk, port->membase + V500_INT_MSK);
	}
}

static irqreturn_t v500_int_handler(int irq, void *dev_id)
{
	struct uart_port *port = dev_id;
	unsigned long flags;
	unsigned int status;
	unsigned int pass_counter = 256;
	int handled = 0;
	unsigned int int_clr;

	spin_lock_irqsave(&port->lock, flags);
	/* build292: vendor int_handler (0x158d928) polls table[9]=0x28
	 * (INT_STAT) for pending interrupts; table[6]=0x1c (INT_CLR) is
	 * the write-to-clear reg. RX interrupt = bits[10:7] (0x780) ->
	 * uart_v500_dma_rx_chars; bit0|bit2 = TX-DMA-complete; bit1 = stop_tx.
	 * Mainline uses PIO RX (v500_rx_chars reads RX_FIFO), so only
	 * handle bits[10:7] as RX. */
	status = readl(port->membase + V500_INT_STAT);
	if (status) {
		do {
			int_clr = status;
			writel(int_clr, port->membase + V500_INT_CLR);

			if (status & V500_INT_RXS)
				v500_rx_chars(port);

			if (status & V500_INT_TXS)
				v500_tx_chars(port);

			if (pass_counter-- == 0)
				break;

			status = readl(port->membase + V500_INT_STAT);
		} while (status != 0);
		handled = 1;
	}

	spin_unlock_irqrestore(&port->lock, flags);

	return IRQ_RETVAL(handled);
}

static unsigned int v500_tx_empty(struct uart_port *port)
{
	unsigned int stat = readl(port->membase + V500_STAT);

	/* TX empty = not busy (bit3=0), vendor uart_v500_write semantics */
	return (stat & V500_STAT_TX_BUSY) ? 0 : TIOCSER_TEMT;
}

static unsigned int v500_get_mctrl(struct uart_port *port)
{
	unsigned int stat = readl(port->membase + V500_STAT);
	unsigned int mctrl = 0;

	/* V500 STAT bit6=CTS */
	if (stat & BIT(6)) mctrl |= TIOCM_CTS;
	return mctrl;
}

static void v500_set_mctrl(struct uart_port *port, unsigned int mctrl)
{
	unsigned int cfg;

	/* V500 CONFIG register: loopback + RTS control */
	if (mctrl & TIOCM_LOOP)
		cfg = V500_CFG_FIFO_EN | V500_CFG_UART_EN | V500_CFG_RX_EN | V500_CFG_TX_EN | 0x02000200;
	else
		cfg = V500_CFG_FIFO_EN | V500_CFG_UART_EN | V500_CFG_RX_EN | V500_CFG_TX_EN;
	writel(cfg, port->membase + V500_CONFIG);
}

static void v500_stop_tx(struct uart_port *port)
{
	unsigned int msk = readl(port->membase + V500_INT_MSK);

	msk &= ~V500_INT_TXS;
	writel(msk, port->membase + V500_INT_MSK);
}

static void v500_start_tx(struct uart_port *port)
{
	/* build193: polled TX only — V500_INT_TXS is level-triggered (fires
	 * whenever TX FIFO has space); empty FIFO => infinite storm starves
	 * /init. Drain xmit fifo here in process/console context (TXS irq
	 * off => never entered from irq context, so busy-wait is safe). */
	unsigned int status;
	int guard = 1000000;

	while (!kfifo_is_empty(&port->state->port.xmit_fifo) && guard--) {
		status = readl(port->membase + V500_STAT);
		if (status & V500_STAT_TX_BUSY)
			continue;
		v500_tx_chars(port);
	}
}

static void v500_stop_rx(struct uart_port *port)
{
	unsigned int msk = readl(port->membase + V500_INT_MSK);

	msk &= ~(V500_INT_RXS | V500_INT_RTS);
	writel(msk, port->membase + V500_INT_MSK);
}

static void v500_break_ctl(struct uart_port *port, int break_state)
{
	unsigned int cfg = readl(port->membase + V500_CONFIG);

	if (break_state)
		cfg |= 0x00800080;	/* BRK_EN */
	else
		cfg &= ~0x00800080;
	writel(cfg, port->membase + V500_CONFIG);
}

static void v500_enable_ms(struct uart_port *port)
{
	/* V500 has no modem-status interrupt; CTS handled via STAT bit6 */
}

static void v500_putchar(struct uart_port *port, unsigned char ch)
{
	unsigned int retries = 10000;	/* ~2ms: drop char if TX wedged */

	/* build210: unbounded wait froze the console. build213: bound 2M -> 10K
	 * (drop fast). build217: the bound only fixed the WAIT - the writeb
	 * into a still-full FIFO then STALLED the APB bus permanently (2M hid
	 * the transient wedge by waiting it out; 10K hit the full FIFO). Skip
	 * the write entirely on timeout - dropping console chars beats hanging. */
	while ((readl(port->membase + V500_STAT) & V500_STAT_TX_BUSY)) {
		if (!--retries)
			return;
		cpu_relax();
	}
	writeb(ch, port->membase + V500_TX_FIFO);
}

static void v500_set_termios(struct uart_port *port, struct ktermios *new,
			     const struct ktermios *old)
{
	unsigned int baud, frame = 0;
	unsigned long flags;

	baud = uart_get_baud_rate(port, new, old, 0, port->uartclk);

	/* V500 FRAME_CFG: data bits (0=5,1=6,2=7,3=8), stop bit bit5, parity bits 2-4 */
	switch (new->c_cflag & CSIZE) {
	case CS5: frame |= 0x00; break;
	case CS6: frame |= 0x01; break;
	case CS7: frame |= 0x02; break;
	default:
	case CS8: frame |= 0x03; break;
	}

	if (new->c_cflag & CSTOPB)
		frame |= 0x20;	/* 2 stop bits */

	if (new->c_cflag & PARENB) {
		if (new->c_cflag & PARODD)
			frame |= 0x14;	/* parity enable + odd */
		else
			frame |= 0x10;	/* parity enable + even */
	}

	spin_lock_irqsave(&port->lock, flags);

	port->read_status_mask = V500_INT_OES;
	if (new->c_iflag & INPCK)
		port->read_status_mask |= V500_INT_FES | V500_INT_PES;
	if (new->c_iflag & (BRKINT | PARMRK))
		port->read_status_mask |= V500_INT_BES;

	port->ignore_status_mask = 0;
	if (new->c_iflag & IGNPAR)
		port->ignore_status_mask |= V500_INT_FES | V500_INT_PES;
	if (new->c_iflag & IGNBRK) {
		port->ignore_status_mask |= V500_INT_BES;
		if (new->c_iflag & IGNPAR)
			port->ignore_status_mask |= V500_INT_OES;
	}

	/* BAUD_CFG: integer divisor in low 16 bits, fraction in bits 16-21 */
	writel(baud, port->membase + V500_BAUD_CFG);
	/* FRAME_CFG */
	writel(frame, port->membase + V500_FRAME_CFG);
	/* enable UART: FIFO + UART + RX + TX */
	writel(V500_CFG_FIFO_EN | V500_CFG_UART_EN | V500_CFG_RX_EN | V500_CFG_TX_EN,
	       port->membase + V500_CONFIG);
	writel(V500_CFG_FIFO_EN | V500_CFG_UART_EN | V500_CFG_RX_EN | V500_CFG_TX_EN,
	       port->membase + V500_FIFO_CFG);
	/* enable RX + RX-timeout interrupts */
	writel(V500_MSK_INT_ALL, port->membase + V500_INT_MSK);
	uart_update_timeout(port, new->c_cflag, baud);

	spin_unlock_irqrestore(&port->lock, flags);
}

static int v500_startup(struct uart_port *port)
{
	int ret;

	/* build188: log tty open (startup) */
	if (port->irq <= 0)
		return port->irq ? port->irq : -EINVAL;

	ret = request_irq(port->irq, v500_int_handler, 0, "v500-uart", port);
	if (ret)
		return ret;

	/* enable UART + RX interrupts */
	writel(V500_CFG_FIFO_EN | V500_CFG_UART_EN | V500_CFG_RX_EN | V500_CFG_TX_EN,
	       port->membase + V500_CONFIG);
	writel(V500_CFG_FIFO_EN | V500_CFG_UART_EN | V500_CFG_RX_EN | V500_CFG_TX_EN,
	       port->membase + V500_FIFO_CFG);
	writel(V500_MSK_INT_ALL, port->membase + V500_INT_MSK);
	return 0;
}

static void v500_shutdown(struct uart_port *port)
{
	writel(0, port->membase + V500_INT_MSK);
	writel(V500_CFG_DIS_ALL, port->membase + V500_CONFIG);

	if (port->irq > 0)
		free_irq(port->irq, port);
}

static void v500_console_write(struct console *co, const char *s, unsigned int count)
{
	struct uart_port *port = &v500_ports[co->index];

	uart_console_write(port, s, count, v500_putchar);
}

static int v500_console_setup(struct console *co, char *options)
{
	struct uart_port *port = &v500_ports[co->index];
	int baud = 115200;
	int bits = 8;
	int parity = 'n';
	int flow = 'n';

	if (!port->membase)
		return -ENODEV;
	if (options)
		uart_parse_options(options, &baud, &parity, &bits, &flow);
	return uart_set_options(port, co, baud, parity, bits, flow);
}

static struct console v500_console = {
	.name	= V500_NAME,
	.write	= v500_console_write,
	.device	= uart_console_device,
	.setup	= v500_console_setup,
	.flags	= CON_PRINTBUFFER,
	.index	= -1,
	.data	= &v500_driver,
};

static struct uart_driver v500_driver = {
	.owner		= THIS_MODULE,
	.driver_name	= V500_PORT_TYPE,
	.dev_name	= V500_NAME,
	.nr		= V500_NR_PORTS,
	.cons		= &v500_console,
};

static const char *v500_type(struct uart_port *port) { return V500_PORT_TYPE; }
static void v500_config_port(struct uart_port *port, int flags) { port->type = PORT_16550A; }
static int v500_verify_port(struct uart_port *port, struct serial_struct *ser) { return 0; }

static const struct uart_ops v500_ops = {
	.tx_empty	= v500_tx_empty,
	.set_mctrl	= v500_set_mctrl,
	.get_mctrl	= v500_get_mctrl,
	.stop_tx	= v500_stop_tx,
	.start_tx	= v500_start_tx,
	.stop_rx	= v500_stop_rx,
	.break_ctl	= v500_break_ctl,
	.enable_ms	= v500_enable_ms,
	.startup	= v500_startup,
	.shutdown	= v500_shutdown,
	.set_termios	= v500_set_termios,
	.type		= v500_type,
	.config_port	= v500_config_port,
	.verify_port	= v500_verify_port,
};

static int v500_probe(struct platform_device *pdev)
{
	struct uart_port *port = &v500_ports[0];
	struct resource *res;
	int ret;


	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (res) {
		port->mapbase = res->start;
		port->membase = devm_ioremap(&pdev->dev, res->start, resource_size(res));
	} else {
		port->mapbase = V500_UART0_ADDR;
		port->membase = ioremap(V500_UART0_ADDR, 0x1000);
	}

	if (!port->membase)
		return -ENOMEM;

	port->irq = platform_get_irq(pdev, 0);
	port->line	= 0;
	port->type	= PORT_16550A;
	port->iotype	= UPIO_MEM;
	port->ops	= &v500_ops;
	port->flags	= UPF_BOOT_AUTOCONF | UPF_FIXED_TYPE;
	port->uartclk	= V500_UART_CLK;
	port->dev	= &pdev->dev;

	ret = uart_add_one_port(&v500_driver, port);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, port);
	return 0;
}

static void v500_remove(struct platform_device *pdev)
{
	uart_remove_one_port(&v500_driver, &v500_ports[0]);
}

static const struct of_device_id v500_match[] = {
	{ .compatible = "hisilicon,uart" },
	{}
};
MODULE_DEVICE_TABLE(of, v500_match);

static struct platform_driver v500_platform_driver = {
	.probe  = v500_probe,
	.remove = v500_remove,
	.driver = {
		.name = V500_PORT_TYPE,
		.of_match_table = v500_match,
	},
};

static int __init v500_init(void)
{
	int ret;

	ret = uart_register_driver(&v500_driver);
	if (ret)
		return ret;

	return platform_driver_register(&v500_platform_driver);
}

arch_initcall(v500_init);

static void __exit v500_exit(void)
{
	platform_driver_unregister(&v500_platform_driver);
	uart_unregister_driver(&v500_driver);
}
module_exit(v500_exit);

MODULE_AUTHOR("W515X Porting");
MODULE_DESCRIPTION("HiSilicon UART V500 serial driver");
MODULE_LICENSE("GPL");
