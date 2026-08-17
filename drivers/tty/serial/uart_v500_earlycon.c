// SPDX-License-Identifier: GPL-2.0+
/*
 * Early console driver for HiSilicon UART V500 (Kirin 9000C)
 *
 * Register layout (16550-compatible variant):
 *   0x0c - THR (Transmit Holding Register)
 *   0x14 - LSR (Line Status Register), bit 0: TX busy
 */

#include <linux/module.h>
#include <linux/init.h>
#include <linux/serial_core.h>
#include <linux/io.h>

#define V500_THR	0x0c
#define V500_LSR	0x14
#define V500_LSR_TX_BUSY	BIT(0)

static void v500_console_early_putchar(struct uart_port *port, unsigned char ch)
{
	while (readl(port->membase + V500_LSR) & V500_LSR_TX_BUSY)
		cpu_relax();

	writeb(ch, port->membase + V500_THR);
}

static void v500_console_early_write(struct console *con, const char *s,
				     unsigned int count)
{
	struct earlycon_device *dev = con->data;

	uart_console_write(&dev->port, s, count, v500_console_early_putchar);
}

static int __init v500_early_console_setup(struct earlycon_device *dev,
					   const char *opt)
{
	if (!dev->port.membase)
		return -ENODEV;

	dev->con->write = v500_console_early_write;
	return 0;
}
OF_EARLYCON_DECLARE(v500, "hisilicon,uart", v500_early_console_setup);

MODULE_AUTHOR("Huawei W515X Porting");
MODULE_DESCRIPTION("HiSilicon UART V500 earlycon driver");
MODULE_LICENSE("GPL");
