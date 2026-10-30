// SPDX-License-Identifier: GPL-2.0
/*
 * TTY driver for the RS-232 UARTs of the Polycom HDX FPGAs.
 *
 * The HDX has ten RS-232 ports: the main camera port, three PTZ camera
 * ports and four standard serial ports in the control FPGA (PCI
 * 0123:0001), and two more in the Brio FPGA (PCI 0123:0003) for the BRIO
 * conferencing camera.  The vendor's fpgaserial_mod.ko (firmware
 * 3.0.2.1, kernel 2.6.33) drove them through a sparse register file in
 * BAR0 of each FPGA and exposed them twice: as a character device
 * (major 121, "/dev/fpgaserial0" .. "/dev/fpgaserial255") and as a tty
 * (major 123, "/dev/ttyFPGAS0" .. "/dev/ttyFPGAS9").
 *
 * This driver is the mainline version of that driver:
 *
 *   - the ports are exposed through the serial core (uart_driver), so
 *     they show up as /dev/ttyFPGAS0 .. /dev/ttyFPGAS9 and everything
 *     that talks to a tty (stty, minicom, socat, ...) works with them;
 *   - the two ioctls of the vendor driver are gone: the line settings
 *     are programmed from the termios (uart_ops.set_termios) and the line
 *     is enabled and disabled when the port is opened and closed
 *     (uart_ops.startup / .shutdown);
 *   - the statistics of /proc/fpgaserial are gone too: the serial core
 *     keeps them in /proc/tty/driver/serial and in the port's icount.
 *
 * The register layout of every port is described in hdx-fpga-uart.h.
 *
 * Copyright (C) 2026 Polycom HDX clean-room reimplementation
 */

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/platform_device.h>
#include <linux/serial_core.h>
#include <linux/serial.h>
#include <linux/spinlock.h>
#include <linux/tty_flip.h>
#include <linux/tty_port.h>
#include <linux/wait.h>

#include "hdx-fpga-uart.h"

#define HDX_FPGA_UART_DRIVER_NAME	"hdx-fpga-uart"
#define HDX_FPGA_UART_TTY_NAME		"ttyFPGAS"

/*
 * The FPGA's UART block is a device of its own: the register window of the
 * control FPGA (where the vendor's driver looks for it) and the one of the
 * Brio FPGA, and the interrupt the block raises.
 */
#define HDX_FPGA_UART_VENDOR_ID		0x0123
#define HDX_FPGA_UART_DEVICE_ID		0x0004

/* Size of BAR0 and BAR1. */
#define HDX_FPGA_UART_BAR_SIZE		0x100000

/* How long to wait for the FPGA to accept a byte, in microseconds. */
#define HDX_FPGA_UART_TX_TIMEOUT	1000

/* Depth of the buffer of the bytes that arrive while the port is claimed. */
#define HDX_FPGA_UART_FIFO_DEPTH	64

struct hdx_fpga_uart;

/*
 * One of the ten UARTs.  "regs" is the register table of the port, which
 * says where in the register file of its FPGA everything lives.
 */
struct hdx_fpga_uart_port {
	struct hdx_fpga_uart *uart;
	struct uart_port port;
	const struct hdx_fpga_uart_regs *regs;
	void __iomem *mmio;		/* register window of the FPGA */
	unsigned int index;
	bool opened;

	/* the bytes that arrive while the port is claimed by somebody else */
	struct mutex claim_lock;
	spinlock_t rx_lock;
	bool claimed;
	u8 fifo[HDX_FPGA_UART_FIFO_DEPTH];
	unsigned int fifo_head;
	unsigned int fifo_tail;
	wait_queue_head_t fifo_wait;
};

struct hdx_fpga_uart {
	struct device *dev;
	struct hdx_fpga_uart_port ports[HDX_FPGA_UART_NR_PORTS];
	void __iomem *ctrl;		/* the control FPGA's registers */
	void __iomem *brio;		/* the Brio FPGA's registers */
	/*
	 * Either one interrupt for the whole block (irq[0], nr_irqs = 1) or
	 * the receive interrupt of every port of the control FPGA (irq[i]
	 * for the port i), when the interrupt controller of the FPGA is
	 * described.
	 */
	int irq[HDX_FPGA_UART_NR_PORTS];
	unsigned int nr_irqs;
	/*
	 * The status, baud and line control registers hold fields of several
	 * ports (and of both FPGAs' ports in the same layout), so every
	 * read-modify-write of them goes under this one lock.
	 */
	spinlock_t reg_lock;
};

/* There is only one of these blocks in a system. */
static struct hdx_fpga_uart *hdx_fpga_uart_instance;

/*
 * The FPGA's registers are 32 bit words in the little endian byte order
 * the PCI bus uses, which is what the vendor driver's read_fpga_reg() and
 * write_fpga_reg() do (re/out/fpga.c:35-63).  readl() and writel() are
 * exactly that: they convert between the little endian value of the bus
 * and the byte order of the CPU.
 */
static u32 hdx_fpga_uart_read(struct hdx_fpga_uart_port *port, u32 offset)
{
	return readl(port->mmio + offset);
}

static void hdx_fpga_uart_write(struct hdx_fpga_uart_port *port, u32 offset,
				u32 value)
{
	writel(value, port->mmio + offset);
}

/*
 * Enable or disable the line.  This is what the vendor driver did with
 * its ioctl 0x80260002 (argument 0 to enable, anything else to disable);
 * the "enabled" bit lives in the status register of the port
 * (re/out/fpgaserial_mod.c:351-480, 1630-1644).
 */
static void hdx_fpga_uart_set_enable(struct hdx_fpga_uart_port *port, bool on)
{
	const struct hdx_fpga_uart_regs *regs = port->regs;
	unsigned long flags;
	u32 status;

	spin_lock_irqsave(&port->uart->reg_lock, flags);
	status = hdx_fpga_uart_read(port, regs->status);
	if (on)
		status |= regs->enable;
	else
		status &= ~regs->enable;

	hdx_fpga_uart_write(port, regs->status, status);
	spin_unlock_irqrestore(&port->uart->reg_lock, flags);
}

/*
 * The divisor of the baud rate of the FPGA.  The divisor is a three bit
 * value, so only five rates exist.  Pick the fastest one that is not
 * faster than the rate that was asked for and tell the caller what it
 * really got.
 */
static unsigned int hdx_fpga_uart_divisor(unsigned int baud,
					   unsigned int *rate)
{
	unsigned int divisor, i;

	for (i = 0; i < ARRAY_SIZE(hdx_fpga_uart_baud_table); i++) {
		if (hdx_fpga_uart_baud_table[i].baud == baud) {
			*rate = baud;
			return hdx_fpga_uart_baud_table[i].divisor;
		}
	}

	divisor = 0;
	*rate = baud;
	for (i = 0; i < ARRAY_SIZE(hdx_fpga_uart_baud_table); i++) {
		if (hdx_fpga_uart_baud_table[i].baud > baud)
			break;
		divisor = hdx_fpga_uart_baud_table[i].divisor;
		*rate = hdx_fpga_uart_baud_table[i].baud;
	}

	return divisor;
}

/*
 * Program the line of a port: the baud divisor, the parity, the number of
 * data bits and the number of stop bits.
 */
static void hdx_fpga_uart_apply_line(struct hdx_fpga_uart_port *p,
				     unsigned int divisor,
				     unsigned int parity,
				     unsigned int databits,
				     unsigned int stopbits)
{
	const struct hdx_fpga_uart_regs *regs = p->regs;
	unsigned long flags;
	u32 value;

	spin_lock_irqsave(&p->uart->reg_lock, flags);

	/* Baud divisor: a three bit field of a per port register. */
	value = hdx_fpga_uart_read(p, regs->baud_reg);
	value &= ~regs->baud_mask;
	value |= ((u32)divisor << regs->baud_shift) & regs->baud_mask;
	hdx_fpga_uart_write(p, regs->baud_reg, value);

	/* Parity: two 2 bit fields of the global line control register. */
	value = hdx_fpga_uart_read(p, HDX_FPGA_UART_REG_PARITY);
	value &= ~regs->parity_mask;
	value |= regs->parity_a[parity] | regs->parity_b[parity];
	hdx_fpga_uart_write(p, HDX_FPGA_UART_REG_PARITY, value);

	/* Stop bits: the other line control register. */
	value = hdx_fpga_uart_read(p, HDX_FPGA_UART_REG_LINECTL);
	value &= ~regs->stopbits_mask;
	value |= stopbits > 1 ? regs->stopbits_two : regs->stopbits_one;
	hdx_fpga_uart_write(p, HDX_FPGA_UART_REG_LINECTL, value);

	spin_unlock_irqrestore(&p->uart->reg_lock, flags);
}

/*
 * The line settings.  The vendor driver had a single ioctl (0x80260001)
 * with a six word argument; here the termios is translated into the
 * registers directly, the way the vendor driver's tty layer did
 * (re/out/fpgaserial_mod.c:1648-1720).
 */
static void hdx_fpga_uart_set_termios(struct uart_port *port,
				      struct ktermios *termios,
				      const struct ktermios *old)
{
	struct hdx_fpga_uart_port *p = container_of(port, struct hdx_fpga_uart_port, port);
	unsigned int baud, divisor, rate, parity, databits;

	baud = uart_get_baud_rate(port, termios, old, 0, 4000000);

	divisor = hdx_fpga_uart_divisor(baud, &rate);
	if (rate != baud)
		dev_warn(p->uart->dev,
			 "port %u: %u baud is not available, using %u baud\n",
			 p->index, baud, rate);

	/*
	 * Only force what the FPGA cannot do: the characters are always
	 * eight bits (the vendor driver has no register for the size), and
	 * there is no mark/space parity and no hardware flow control.
	 */
	termios->c_cflag &= ~(CSIZE | CMSPAR | CRTSCTS);
	termios->c_cflag |= CS8;
	tty_termios_encode_baud_rate(termios, rate, rate);

	/* The parity of a port is a two bit field of register 0x70. */
	if (termios->c_cflag & PARENB)
		parity = (termios->c_cflag & PARODD) ? 1 : 2;
	else
		parity = 0;

	switch (termios->c_cflag & CSIZE) {
	case CS5:
		databits = 0;
		break;
	case CS6:
		databits = 1;
		break;
	case CS7:
		databits = 2;
		break;
	default:
		databits = 3;
		break;
	}

	hdx_fpga_uart_apply_line(p, divisor, parity, databits,
				 (termios->c_cflag & CSTOPB) ? 2 : 1);

	uart_update_timeout(port, termios->c_cflag, rate);
}

static int hdx_fpga_uart_verify_port(struct uart_port *port,
				     struct serial_struct *ser)
{
	if (ser->type != PORT_UNKNOWN && ser->type != PORT_GENERIC)
		return -EINVAL;
	if (ser->irq != port->irq)
		return -EINVAL;

	return 0;
}

/*
 * The ioctls of the standard serial API (TIOCGSERIAL and TIOCSSERIAL) are
 * implemented by the serial core, which takes the data of the port from the
 * fields of the uart_port.  The firmware of the HDX uses them with the
 * ports of the PixelWorks chips: the daemon of the chips reads the
 * information of the port and writes it back before it talks to them
 * [re/out/PWDaemon.c:125-137 (the ioctls 0x541e and 0x541f, which are
 * TIOCGSERIAL and TIOCSSERIAL in PowerPC)].
 *
 * The core refuses a TIOCSSERIAL whose "baud_base" is less than 9600, so
 * the clock of the port has to be there (the base of the rate divided by
 * sixteen is the fastest rate that the divisor of the FPGA can produce).
 */

/*
 * Transmit.  The FPGA's transmit FIFO always has room, so the bytes go
 * out as they come; the wait is only there for the hardware that needs it.
 */
static void hdx_fpga_uart_start_tx(struct uart_port *port)
{
	struct hdx_fpga_uart_port *p = container_of(port, struct hdx_fpga_uart_port, port);
	unsigned char ch;

	/* The serial core calls this with the port lock held. */
	while (uart_fifo_get(port, &ch)) {
		unsigned int timeout = HDX_FPGA_UART_TX_TIMEOUT;

		while (timeout--) {
			u32 status = hdx_fpga_uart_read(p, p->regs->status);

			if ((status & p->regs->tx_ready) == p->regs->tx_ready)
				break;
			udelay(1);
		}
		hdx_fpga_uart_write(p, p->regs->data, ch);
	}
}

static void hdx_fpga_uart_stop_tx(struct uart_port *port)
{
}

static unsigned int hdx_fpga_uart_tx_empty(struct uart_port *port)
{
	return TIOCSER_TEMT;
}

/*
 * The FPGA has no way of stopping the reception of a port, so the two
 * operations only have to exist.
 */
static void hdx_fpga_uart_start_rx(struct uart_port *port)
{
}

static void hdx_fpga_uart_stop_rx(struct uart_port *port)
{
}

/*
 * The ports of the FPGA are always there, so there is nothing to claim.
 */
static int hdx_fpga_uart_request_port(struct uart_port *port)
{
	return 0;
}

static void hdx_fpga_uart_release_port(struct uart_port *port)
{
}

static void hdx_fpga_uart_config_port(struct uart_port *port, int flags)
{
	/*
	 * The serial core clears the type of a port that is autoconfigured
	 * and expects the driver to set it again here.
	 */
	port->type = PORT_GENERIC;
}

/*
 * Receive: empty the FIFO of one port.  Returns whether there was anything
 * in it.
 */
static bool hdx_fpga_uart_rx(struct hdx_fpga_uart_port *p)
{
	unsigned long flags;
	u32 status, value;
	bool claimed, opened;

	/* the ports of the Brio FPGA, when its window is absent */
	if (!p->mmio)
		return false;

	status = hdx_fpga_uart_read(p, p->regs->status);
	if (!(status & p->regs->rx_avail))
		return false;

	/*
	 * A port that is open belongs to the tty; a port that is
	 * claimed belongs to somebody else (the PTZ layer), and the
	 * bytes go to its own buffer.  A port that is neither gets
	 * its bytes dropped, but they have to be read all the same:
	 * the interrupt of the block is level triggered and it only
	 * goes away when the FIFO of the port is empty.
	 */
	claimed = READ_ONCE(p->claimed);
	opened = READ_ONCE(p->opened);

	/*
	 * The lock of the port cannot be used here: the
	 * transmission holds it while it writes, and an interrupt
	 * that arrives in the middle of that would deadlock.
	 */
	spin_lock_irqsave(&p->rx_lock, flags);
	do {
		value = hdx_fpga_uart_read(p, p->regs->data);
		if (claimed) {
			unsigned int next = (p->fifo_head + 1) %
					    HDX_FPGA_UART_FIFO_DEPTH;

			if (next != p->fifo_tail) {
				p->fifo[p->fifo_head] = value & 0xff;
				p->fifo_head = next;
			}
		} else if (opened) {
			uart_insert_char(&p->port, 0, 0, value & 0xff,
					 TTY_NORMAL);
			p->port.icount.rx++;
		}
	} while (value & p->regs->rx_more);
	spin_unlock_irqrestore(&p->rx_lock, flags);

	if (claimed)
		wake_up_interruptible(&p->fifo_wait);
	else if (opened)
		tty_flip_buffer_push(&p->port.state->port);

	return true;
}

/*
 * The interrupt of the whole block: all the ports share it, so the handler
 * looks at every one of them.
 */
static irqreturn_t hdx_fpga_uart_irq(int irq, void *data)
{
	struct hdx_fpga_uart *uart = data;
	int i;

	for (i = 0; i < HDX_FPGA_UART_NR_PORTS; i++)
		hdx_fpga_uart_rx(&uart->ports[i]);

	/*
	 * The interrupt of the block is level triggered and the interrupt
	 * controller of the machine may dispatch it once more after the data
	 * has been read, so it is always reported as handled.
	 */
	return IRQ_HANDLED;
}

/* The receive interrupt of one port. */
static irqreturn_t hdx_fpga_uart_port_irq(int irq, void *data)
{
	return hdx_fpga_uart_rx(data) ? IRQ_HANDLED : IRQ_NONE;
}

static int hdx_fpga_uart_startup(struct uart_port *port)
{
	struct hdx_fpga_uart_port *p = container_of(port, struct hdx_fpga_uart_port, port);

	if (!p->mmio)
		return -ENODEV;

	mutex_lock(&p->claim_lock);
	hdx_fpga_uart_set_enable(p, true);
	WRITE_ONCE(p->opened, true);
	mutex_unlock(&p->claim_lock);

	return 0;
}

static void hdx_fpga_uart_shutdown(struct uart_port *port)
{
	struct hdx_fpga_uart_port *p = container_of(port, struct hdx_fpga_uart_port, port);

	/* the line stays on while somebody else has the port claimed */
	mutex_lock(&p->claim_lock);
	WRITE_ONCE(p->opened, false);
	if (!p->claimed)
		hdx_fpga_uart_set_enable(p, false);
	mutex_unlock(&p->claim_lock);
}

static unsigned int hdx_fpga_uart_get_mctrl(struct uart_port *port)
{
	return port->mctrl;
}

static void hdx_fpga_uart_set_mctrl(struct uart_port *port, unsigned int mctrl)
{
	port->mctrl = mctrl;
}

static const char *hdx_fpga_uart_type(struct uart_port *port)
{
	return HDX_FPGA_UART_TTY_NAME;
}

static const struct uart_ops hdx_fpga_uart_ops = {
	.startup = hdx_fpga_uart_startup,
	.shutdown = hdx_fpga_uart_shutdown,
	.set_termios = hdx_fpga_uart_set_termios,
	.start_tx = hdx_fpga_uart_start_tx,
	.stop_tx = hdx_fpga_uart_stop_tx,
	.tx_empty = hdx_fpga_uart_tx_empty,
	.start_rx = hdx_fpga_uart_start_rx,
	.stop_rx = hdx_fpga_uart_stop_rx,
	.get_mctrl = hdx_fpga_uart_get_mctrl,
	.set_mctrl = hdx_fpga_uart_set_mctrl,
	.request_port = hdx_fpga_uart_request_port,
	.release_port = hdx_fpga_uart_release_port,
	.config_port = hdx_fpga_uart_config_port,
	.verify_port = hdx_fpga_uart_verify_port,
	.type = hdx_fpga_uart_type,
};

static struct uart_driver hdx_fpga_uart_driver = {
	.owner = THIS_MODULE,
	.driver_name = HDX_FPGA_UART_DRIVER_NAME,
	.dev_name = HDX_FPGA_UART_TTY_NAME,
	.nr = HDX_FPGA_UART_NR_PORTS,
};

/* ------------------------------------------------------------------ */
/* The interface of the PTZ layer                                      */
/* ------------------------------------------------------------------ */

/**
 * hdx_fpga_uart_get_camera_port - the n-th port with a camera behind it
 * @n: the number of the camera port, starting at one
 *
 * The first four ports of the control FPGA have a camera behind them: the
 * main camera and the three PTZ cameras.
 *
 * Return: the port, or NULL if there is no such camera.
 */
struct hdx_fpga_uart_port *hdx_fpga_uart_get_camera_port(unsigned int n)
{
	struct hdx_fpga_uart *uart = hdx_fpga_uart_instance;

	if (!uart || !n || n > HDX_FPGA_UART_NR_CTRL)
		return NULL;

	return &uart->ports[n - 1];
}
EXPORT_SYMBOL_GPL(hdx_fpga_uart_get_camera_port);

/**
 * hdx_fpga_uart_port_claim - take a port over
 * @port: the port
 *
 * From now on the bytes that arrive on the port go to its own buffer and
 * not to the tty, and the line is on (a close of the tty turns it off).
 * The owner of the port must give it back with hdx_fpga_uart_port_release().
 */
void hdx_fpga_uart_port_claim(struct hdx_fpga_uart_port *port)
{
	mutex_lock(&port->claim_lock);
	port->claimed = true;
	hdx_fpga_uart_set_enable(port, true);
	mutex_unlock(&port->claim_lock);
}
EXPORT_SYMBOL_GPL(hdx_fpga_uart_port_claim);

/**
 * hdx_fpga_uart_port_release - give a port back to the tty
 * @port: the port
 */
void hdx_fpga_uart_port_release(struct hdx_fpga_uart_port *port)
{
	mutex_lock(&port->claim_lock);
	/*
	 * The line stays on: switching it off between two commands would
	 * lose the late bytes of an answer.  The next close of the tty turns
	 * it off.
	 */
	port->claimed = false;
	mutex_unlock(&port->claim_lock);
}
EXPORT_SYMBOL_GPL(hdx_fpga_uart_port_release);

/**
 * hdx_fpga_uart_port_write - send bytes to a port
 * @port: the port
 * @buf: the bytes
 * @len: how many
 *
 * Return: the number of bytes sent, or a negative error.
 */
int hdx_fpga_uart_port_write(struct hdx_fpga_uart_port *port, const u8 *buf,
			     size_t len)
{
	size_t i;

	for (i = 0; i < len; i++) {
		unsigned int timeout = HDX_FPGA_UART_TX_TIMEOUT;
		u32 status;

		while (timeout--) {
			status = hdx_fpga_uart_read(port, port->regs->status);
			if ((status & port->regs->tx_ready) == port->regs->tx_ready)
				break;
			udelay(1);
		}
		hdx_fpga_uart_write(port, port->regs->data, buf[i]);
	}

	return len;
}
EXPORT_SYMBOL_GPL(hdx_fpga_uart_port_write);

/**
 * hdx_fpga_uart_port_read - read the bytes that arrived on a port
 * @port: the port
 * @buf: where to put them
 * @len: how many bytes to read at most
 * @timeout_ms: how long to wait for the first byte
 *
 * Return: the number of bytes read, zero if nothing arrived in time.
 */
int hdx_fpga_uart_port_read(struct hdx_fpga_uart_port *port, u8 *buf,
			    size_t len, unsigned int timeout_ms)
{
	unsigned int count = 0;
	long timeout;

	mutex_lock(&port->claim_lock);
	timeout = wait_event_interruptible_timeout(port->fifo_wait,
			port->fifo_head != port->fifo_tail,
			msecs_to_jiffies(timeout_ms));
	if (!timeout && port->fifo_head == port->fifo_tail) {
		mutex_unlock(&port->claim_lock);
		return 0;
	}

	while (count < len && port->fifo_head != port->fifo_tail) {
		buf[count++] = port->fifo[port->fifo_tail];
		port->fifo_tail = (port->fifo_tail + 1) %
				  HDX_FPGA_UART_FIFO_DEPTH;
	}
	mutex_unlock(&port->claim_lock);

	return count;
}
EXPORT_SYMBOL_GPL(hdx_fpga_uart_port_read);

/**
 * hdx_fpga_uart_port_set_line - program the line of a port
 * @port: the port
 * @baud: the baud rate
 * @parity: the parity: zero is none, one is odd and two is even
 * @databits: the number of data bits: the index of the table of the vendor
 *	driver, so three is eight bits
 * @stopbits: the number of stop bits
 *
 * The PTZ layer talks to the camera through the registers of the FPGA, so
 * it cannot use the termios of the tty, and the camera of the HDX needs
 * 9600 baud and even parity, which the tty does not have by default.
 *
 * Return: zero on success, a negative error otherwise.
 */
int hdx_fpga_uart_port_set_line(struct hdx_fpga_uart_port *port,
				 unsigned int baud, unsigned int parity,
				 unsigned int databits, unsigned int stopbits)
{
	unsigned int divisor, rate;

	if (!port || parity > 2 || databits > 3 || !stopbits || stopbits > 2)
		return -EINVAL;

	divisor = hdx_fpga_uart_divisor(baud, &rate);
	if (rate != baud)
		dev_warn(port->uart->dev,
			 "port %u: %u baud is not available, using %u baud\n",
			 port->index, baud, rate);

	hdx_fpga_uart_apply_line(port, divisor, parity, databits, stopbits);

	return 0;
}
EXPORT_SYMBOL_GPL(hdx_fpga_uart_port_set_line);

/* ------------------------------------------------------------------ */
/* The platform device                                                 */
/* ------------------------------------------------------------------ */

/*
 * The control FPGA's registers are in the BAR0 of the control FPGA, which
 * the PCI core also owns, so the resource cannot be claimed exclusively:
 * fall back to a plain mapping when it is already taken.
 */
static void __iomem *hdx_fpga_uart_map(struct platform_device *pdev,
				      unsigned int index)
{
	struct device *dev = &pdev->dev;
	struct resource *res;
	void __iomem *map;

	map = devm_platform_get_and_ioremap_resource(pdev, index, &res);
	if (!IS_ERR(map))
		return map;

	if (PTR_ERR(map) != -EBUSY)
		return map;

	dev_warn(dev, "the register window %pR is owned by another driver, mapping it anyway\n",
		 res);

	return devm_ioremap(dev, res->start, resource_size(res));
}

static int hdx_fpga_uart_probe(struct platform_device *pdev)
{
	struct hdx_fpga_uart *uart;
	struct device *dev = &pdev->dev;
	int nr_irqs, ret, i;

	uart = devm_kzalloc(dev, sizeof(*uart), GFP_KERNEL);
	if (!uart)
		return -ENOMEM;

	uart->dev = dev;
	spin_lock_init(&uart->reg_lock);
	platform_set_drvdata(pdev, uart);

	if (!platform_get_resource(pdev, IORESOURCE_MEM, 0)) {
		dev_err(dev, "no register window\n");
		return -ENODEV;
	}
	uart->ctrl = hdx_fpga_uart_map(pdev, 0);
	if (IS_ERR(uart->ctrl))
		return PTR_ERR(uart->ctrl);

	/*
	 * The Brio FPGA, which has the two ports of the BRIO camera, is not
	 * on the PCI bus: its window is optional.
	 */
	if (platform_get_resource(pdev, IORESOURCE_MEM, 1)) {
		uart->brio = hdx_fpga_uart_map(pdev, 1);
		if (IS_ERR(uart->brio))
			return PTR_ERR(uart->brio);
	}

	/*
	 * One interrupt for the whole block, or one receive interrupt per
	 * port of the control FPGA (in the order of the ports) when the
	 * device tree describes the FPGA's interrupt controller.
	 */
	nr_irqs = platform_irq_count(pdev);
	if (nr_irqs < 0)
		return nr_irqs;
	if (nr_irqs != 1 && nr_irqs != HDX_FPGA_UART_NR_CTRL)
		return dev_err_probe(dev, -EINVAL,
				     "%d interrupts: need 1 or %d\n",
				     nr_irqs, HDX_FPGA_UART_NR_CTRL);
	uart->nr_irqs = nr_irqs;
	for (i = 0; i < nr_irqs; i++) {
		uart->irq[i] = platform_get_irq(pdev, i);
		if (uart->irq[i] < 0)
			return uart->irq[i];
	}

	for (i = 0; i < HDX_FPGA_UART_NR_PORTS; i++) {
		struct hdx_fpga_uart_port *port = &uart->ports[i];

		port->uart = uart;
		port->index = i;
		port->regs = &hdx_fpga_uart_regs[i];
		port->mmio = i < HDX_FPGA_UART_NR_CTRL ? uart->ctrl : uart->brio;

		mutex_init(&port->claim_lock);
		spin_lock_init(&port->rx_lock);
		init_waitqueue_head(&port->fifo_wait);

		port->port.dev = dev;
		port->port.line = i;
		port->port.type = PORT_GENERIC;
		port->port.iotype = UPIO_MEM;
		port->port.iobase = 0;
		port->port.membase = port->mmio;
		port->port.irq = uart->irq[i < uart->nr_irqs ? i : 0];
		/*
		 * The clock of the port: the serial core divides it by
		 * sixteen to get the "baud base" of the standard serial API
		 * (the base divided by the custom divisor is the rate).
		 * The five rates of hdx_fpga_uart_baud_table are the only
		 * ones that the port can do, and the fastest one is the
		 * divisor 0, so the base is that one.
		 */
		port->port.uartclk = 16 * HDX_FPGA_UART_BAUD_BASE;
		port->port.flags = UPF_BOOT_AUTOCONF | UPF_SKIP_TEST;
		port->port.ops = &hdx_fpga_uart_ops;
	}

	ret = uart_register_driver(&hdx_fpga_uart_driver);
	if (ret) {
		dev_err(dev, "failed to register the tty driver\n");
		return ret;
	}

	for (i = 0; i < HDX_FPGA_UART_NR_PORTS; i++) {
		ret = uart_add_one_port(&hdx_fpga_uart_driver,
					&uart->ports[i].port);
		if (ret) {
			dev_err(dev, "failed to add the port %u\n", i);
			goto err_ports;
		}
	}

	if (uart->nr_irqs == 1) {
		ret = request_irq(uart->irq[0], hdx_fpga_uart_irq, IRQF_SHARED,
				  HDX_FPGA_UART_DRIVER_NAME, uart);
	} else {
		for (i = 0; i < uart->nr_irqs; i++) {
			const char *name = devm_kasprintf(dev, GFP_KERNEL,
							  HDX_FPGA_UART_TTY_NAME "%d",
							  i);

			ret = name ? request_irq(uart->irq[i],
						 hdx_fpga_uart_port_irq, 0,
						 name, &uart->ports[i]) :
				     -ENOMEM;
			if (ret) {
				while (--i >= 0)
					free_irq(uart->irq[i], &uart->ports[i]);
				break;
			}
		}
	}
	if (ret) {
		dev_err(dev, "failed to request the interrupts\n");
		goto err_ports;
	}

	hdx_fpga_uart_instance = uart;

	dev_info(dev, "ten RS-232 ports of the HDX FPGAs, %u interrupt%s\n",
		 uart->nr_irqs, uart->nr_irqs == 1 ? "" : "s");

	return 0;

err_ports:
	for (i = HDX_FPGA_UART_NR_PORTS - 1; i >= 0; i--)
		uart_remove_one_port(&hdx_fpga_uart_driver, &uart->ports[i].port);
	uart_unregister_driver(&hdx_fpga_uart_driver);

	return ret;
}

static void hdx_fpga_uart_remove(struct platform_device *pdev)
{
	struct hdx_fpga_uart *uart = platform_get_drvdata(pdev);
	int i;

	hdx_fpga_uart_instance = NULL;

	if (uart->nr_irqs == 1)
		free_irq(uart->irq[0], uart);
	else
		for (i = 0; i < uart->nr_irqs; i++)
			free_irq(uart->irq[i], &uart->ports[i]);

	for (i = HDX_FPGA_UART_NR_PORTS - 1; i >= 0; i--)
		uart_remove_one_port(&hdx_fpga_uart_driver, &uart->ports[i].port);
	uart_unregister_driver(&hdx_fpga_uart_driver);
}

static const struct of_device_id hdx_fpga_uart_of_match[] = {
	{ .compatible = "polycom,hdx-fpga-uart" },
	{ }
};

static struct platform_driver hdx_fpga_uart_pdrv = {
	.probe = hdx_fpga_uart_probe,
	.remove = hdx_fpga_uart_remove,
	.driver = {
		.name = HDX_FPGA_UART_DRIVER_NAME,
		.of_match_table = hdx_fpga_uart_of_match,
	},
};

module_platform_driver(hdx_fpga_uart_pdrv);

MODULE_AUTHOR("Polycom HDX clean-room reimplementation");
MODULE_DESCRIPTION("Tty driver for the RS-232 UARTs of the Polycom HDX FPGAs");
MODULE_LICENSE("GPL");
