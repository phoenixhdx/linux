/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Register map of the RS-232 UARTs of the Polycom HDX control FPGA.
 *
 * The layout below is a transcription of the register tables that the
 * vendor's fpgaserial_mod.ko (firmware 3.0.2.1, kernel 2.6.33) keeps in
 * its .data section, one 21-word table per port:
 *
 *	re/out/fpgaserial_mod.c:701-786	fpgaserial_open_hwport()
 *	  case 0: maincamera0_regvalues
 *	  case 1: ptzcamera1_regvalues
 *	  case 2: ptzcamera2_regvalues
 *	  case 3: ptzcamera3_regvalues
 *	  case 4: serial0_regvalues
 *	  case 5: serial1_regvalues
 *	  case 6: serial2_regvalues
 *	  case 7: serial3_regvalues
 *	  case 8: BrioSerial0_regvalues
 *	  case 9: BrioSerial1_regvalues
 *
 * The tables themselves are in the .data section of
 * firmware/3.0.2.1-17007/filesystem/polycom/bin/fpgaserial_mod.ko and are
 * reproduced verbatim below.
 *
 * Two FPGAs are involved:
 *
 *   - the *control* FPGA (PCI 0123:0001) holds ports 0..7: the main camera
 *     port, the three PTZ camera ports and the four standard serial ports;
 *   - the *Brio* FPGA (PCI 0123:0003) holds ports 8..9, the two serial
 *     ports of the BRIO conferencing camera.
 *
 * Copyright (C) 2026 Polycom HDX clean-room reimplementation
 */

#ifndef _HDX_FPGA_UART_H
#define _HDX_FPGA_UART_H

#include <linux/bitops.h>
#include <linux/types.h>

/* Number of UARTs of the HDX: 8 on the control FPGA, 2 on the Brio FPGA. */
#define HDX_FPGA_UART_NR_PORTS	10
#define HDX_FPGA_UART_NR_CTRL	8
#define HDX_FPGA_UART_NR_BRIO	2

/* Which of the two FPGAs a port belongs to. */
enum hdx_fpga_uart_fpga {
	HDX_FPGA_UART_CTRL = 0,	/* control FPGA, PCI 0123:0001 */
	HDX_FPGA_UART_BRIO = 1,	/* Brio FPGA,    PCI 0123:0003 */
};

/*
 * One entry of the per-port register table of the vendor driver.
 *
 * The register file of an FPGA is a sparse array of 32-bit little-endian
 * words (the byte order of the PCI bus, see re/out/fpga.c:35-63) addressed by
 * byte offset from the base of BAR0.  All the registers of a
 * port live in that array; the table only says where.
 */
struct hdx_fpga_uart_regs {
	u32 magic;		/* [0]  'ctrl' or 'brio', identifies the FPGA */
	u32 status;		/* [1]  status register (also holds 'enable') */
	u32 tx_ready;		/* [2]  mask: all bits set => TX FIFO has room */
	u32 rx_avail;		/* [3]  mask: any bit set => a byte is waiting */
	u32 enable;		/* [4]  mask of the "port enabled" bit */
	u32 parity_mask;	/* [5]|[8]  bits cleared before writing parity */
	u32 parity_a[3];	/* 0,[7],[6]  value for none/odd/even */
	u32 parity_b[3];	/* 0,[10],[9]  value for none/odd/even */
	u32 baud_reg;		/* [11] register holding the baud divisor */
	u32 baud_shift;		/* [12] bit position of the divisor */
	u32 baud_mask;		/* [13] mask of the divisor */
	u32 data;		/* [14] data register (RX byte / TX byte) */
	u32 rx_more;		/* [16] "more data waiting" bit in the data reg */
	u32 stopbits_mask;	/* [17] mask of the stop-bits field */
	u32 stopbits_two;	/* [18] value of the field with CSTOPB set */
	u32 stopbits_one;	/* [19] value of the field with CSTOPB clear */
	u32 aux;		/* [20] mask of the "auxiliary" flag bit */
};

/* 'ctrl' / 'brio' magic values of the vendor tables. */
#define HDX_FPGA_UART_MAGIC_CTRL	0x6374726cUL
#define HDX_FPGA_UART_MAGIC_BRIO	0x6272696fUL

/*
 * Global line-control registers.  The vendor driver writes the parity of a
 * port into register 0x70 and the stop-bits plus the auxiliary flag into
 * register 0x1c of the *same* FPGA, with a per-port bit field inside.
 * (re/out/fpgaserial_mod.c:155-301, fpgaserial_config_hwport())
 */
#define HDX_FPGA_UART_REG_PARITY	0x70
#define HDX_FPGA_UART_REG_LINECTL	0x1c

/*
 * The per-port tables, transcribed from the .data section of
 * fpgaserial_mod.ko.  Index order: main camera, PTZ camera 1..3,
 * standard serial 0..3, BRIO serial 0..1.
 */
static const struct hdx_fpga_uart_regs hdx_fpga_uart_regs[HDX_FPGA_UART_NR_PORTS] = {
	/* 0: FPGA Main Camera Port */
	{
		.magic = HDX_FPGA_UART_MAGIC_CTRL,
		.status = 0x0000, .tx_ready = 0x00000010, .rx_avail = 0x00000020,
		.enable = 0x00001000,
		.parity_mask = 0x000f0000,
		.parity_a = { 0x00000000, 0x00010000, 0x00020000 },
		.parity_b = { 0x00000000, 0x00040000, 0x00080000 },
		.baud_reg = 0x0020, .baud_shift = 0, .baud_mask = 0x00000007,
		.data = 0x1004, .rx_more = 0x00000100,
		.stopbits_mask = 0x00010000,
		.stopbits_two = 0x00000000, .stopbits_one = 0x00010000,
		.aux = 0x01000000,
	},
	/* 1: FPGA PTZ Camera Port 1 */
	{
		.magic = HDX_FPGA_UART_MAGIC_CTRL,
		.status = 0x9000, .tx_ready = 0x00000010, .rx_avail = 0x00000020,
		.enable = 0x00100000,
		.parity_mask = 0x00f00000,
		.parity_a = { 0x00000000, 0x00100000, 0x00200000 },
		.parity_b = { 0x00000000, 0x00400000, 0x00800000 },
		.baud_reg = 0x0020, .baud_shift = 3, .baud_mask = 0x00000038,
		.data = 0x1014, .rx_more = 0x00000100,
		.stopbits_mask = 0x00020000,
		.stopbits_two = 0x00000000, .stopbits_one = 0x00020000,
		.aux = 0x02000000,
	},
	/* 2: FPGA PTZ Camera Port 2 */
	{
		.magic = HDX_FPGA_UART_MAGIC_CTRL,
		.status = 0x9000, .tx_ready = 0x00000040, .rx_avail = 0x00000080,
		.enable = 0x00200000,
		.parity_mask = 0x0f000000,
		.parity_a = { 0x00000000, 0x01000000, 0x02000000 },
		.parity_b = { 0x00000000, 0x04000000, 0x08000000 },
		.baud_reg = 0x0020, .baud_shift = 6, .baud_mask = 0x000001c0,
		.data = 0x1018, .rx_more = 0x00000100,
		.stopbits_mask = 0x00040000,
		.stopbits_two = 0x00000000, .stopbits_one = 0x00040000,
		.aux = 0x04000000,
	},
	/* 3: FPGA PTZ Camera Port 3 */
	{
		.magic = HDX_FPGA_UART_MAGIC_CTRL,
		.status = 0x9000, .tx_ready = 0x00000100, .rx_avail = 0x00000200,
		.enable = 0x00400000,
		.parity_mask = 0xf0000000,
		.parity_a = { 0x00000000, 0x10000000, 0x20000000 },
		.parity_b = { 0x00000000, 0x40000000, 0x80000000 },
		.baud_reg = 0x0020, .baud_shift = 9, .baud_mask = 0x00000e00,
		.data = 0x101c, .rx_more = 0x00000100,
		.stopbits_mask = 0x00080000,
		.stopbits_two = 0x00000000, .stopbits_one = 0x00080000,
		.aux = 0x08000000,
	},
	/* 4: FPGA Standard Serial Port 0 */
	{
		.magic = HDX_FPGA_UART_MAGIC_CTRL,
		.status = 0x0000, .tx_ready = 0x00000004, .rx_avail = 0x00000008,
		.enable = 0x00010000,
		.parity_mask = 0x0000000f,
		.parity_a = { 0x00000000, 0x00000001, 0x00000002 },
		.parity_b = { 0x00000000, 0x00000004, 0x00000008 },
		.baud_reg = 0x0000, .baud_shift = 24, .baud_mask = 0x07000000,
		.data = 0x1000, .rx_more = 0x00000100,
		.stopbits_mask = 0x00000001,
		.stopbits_two = 0x00000000, .stopbits_one = 0x00000001,
		.aux = 0x00000100,
	},
	/* 5: FPGA Standard Serial Port 1 */
	{
		.magic = HDX_FPGA_UART_MAGIC_CTRL,
		.status = 0x9000, .tx_ready = 0x00000004, .rx_avail = 0x00000008,
		.enable = 0x00010000,
		.parity_mask = 0x000000f0,
		.parity_a = { 0x00000000, 0x00000010, 0x00000020 },
		.parity_b = { 0x00000000, 0x00000040, 0x00000080 },
		.baud_reg = 0x9000, .baud_shift = 24, .baud_mask = 0x07000000,
		.data = 0x1010, .rx_more = 0x00000100,
		.stopbits_mask = 0x00000002,
		.stopbits_two = 0x00000000, .stopbits_one = 0x00000002,
		.aux = 0x00000200,
	},
	/* 6: FPGA Standard Serial Port 2 */
	{
		.magic = HDX_FPGA_UART_MAGIC_CTRL,
		.status = 0x9000, .tx_ready = 0x00000001, .rx_avail = 0x00000002,
		.enable = 0x00020000,
		.parity_mask = 0x00000f00,
		.parity_a = { 0x00000000, 0x00000100, 0x00000200 },
		.parity_b = { 0x00000000, 0x00000400, 0x00000800 },
		.baud_reg = 0x9000, .baud_shift = 29, .baud_mask = 0xe0000000,
		.data = 0x1008, .rx_more = 0x00000100,
		.stopbits_mask = 0x00000004,
		.stopbits_two = 0x00000000, .stopbits_one = 0x00000004,
		.aux = 0x00000400,
	},
	/* 7: FPGA Standard Serial Port 3 */
	{
		.magic = HDX_FPGA_UART_MAGIC_CTRL,
		.status = 0x0004, .tx_ready = 0x00000010, .rx_avail = 0x00000020,
		.enable = 0x00000040,
		.parity_mask = 0x0000f000,
		.parity_a = { 0x00000000, 0x00001000, 0x00002000 },
		.parity_b = { 0x00000000, 0x00004000, 0x00008000 },
		.baud_reg = 0x0004, .baud_shift = 7, .baud_mask = 0x00000380,
		.data = 0x100c, .rx_more = 0x00000100,
		.stopbits_mask = 0x00000008,
		.stopbits_two = 0x00000000, .stopbits_one = 0x00000008,
		.aux = 0x00000800,
	},
	/* 8: BRIO Serial Port 0 (Brio FPGA) */
	{
		.magic = HDX_FPGA_UART_MAGIC_BRIO,
		.status = 0x0018, .tx_ready = 0x00000001, .rx_avail = 0x00000002,
		.enable = 0x00000010,
		.parity_mask = 0x0000000f,
		.parity_a = { 0x00000000, 0x00000001, 0x00000002 },
		.parity_b = { 0x00000000, 0x00000004, 0x00000008 },
		.baud_reg = 0x0018, .baud_shift = 8, .baud_mask = 0x00000700,
		.data = 0x1000, .rx_more = 0x00000100,
		.stopbits_mask = 0x00000001,
		.stopbits_two = 0x00000000, .stopbits_one = 0x00000001,
		.aux = 0x00000100,
	},
	/* 9: BRIO Serial Port 1 (Brio FPGA) */
	{
		.magic = HDX_FPGA_UART_MAGIC_BRIO,
		.status = 0x0018, .tx_ready = 0x00000004, .rx_avail = 0x00000008,
		.enable = 0x00000020,
		.parity_mask = 0x000000f0,
		.parity_a = { 0x00000000, 0x00000010, 0x00000020 },
		.parity_b = { 0x00000000, 0x00000040, 0x00000080 },
		.baud_reg = 0x0018, .baud_shift = 12, .baud_mask = 0x00007000,
		.data = 0x1004, .rx_more = 0x00000100,
		.stopbits_mask = 0x00000002,
		.stopbits_two = 0x00000000, .stopbits_one = 0x00000002,
		.aux = 0x00000200,
	},
};

/*
 * The baud rates the FPGA's divisor can produce, and the divisor itself.
 *
 * fpgaserial_get_hwbaudrate() (re/out/fpgaserial_mod.c:34-59) maps a baud
 * rate to a 3-bit divisor; anything else is rejected with EINVAL:
 *
 *	115200 -> 0	57600 -> 1	38400 -> 2
 *	 19200 -> 3	 14400 -> 4	  9600 -> 5
 *
 * The tty layer of the vendor driver only ever offered the five rates in
 * hdx_fpga_uart_baud_table below (fpgaserial_tty_configport(),
 * re/out/fpgaserial_mod.c:1648-1662 and the jump table at .rodata+0x98).
 */
struct hdx_fpga_uart_baud {
	unsigned int baud;
	unsigned int divisor;
};

/*
 * The base of the baud rate of the ports: the fastest rate that the
 * divisor of the FPGA can produce (the divisor 0).  It is the "baud_base"
 * of the standard serial API: the rate is the base divided by the custom
 * divisor.
 */
#define HDX_FPGA_UART_BAUD_BASE	115200

static const struct hdx_fpga_uart_baud hdx_fpga_uart_baud_table[] = {
	{   9600, 5 },
	{  19200, 3 },
	{  38400, 2 },
	{  57600, 1 },
	{ 115200, 0 },
};

/* ------------------------------------------------------------------ */
/* The port interface of the PTZ layer                                 */
/* ------------------------------------------------------------------ */

/*
 * The JCCP+ layer of the cameras (drivers/media/platform/hdx/hdx-jccp.c)
 * talks to the camera ports of this driver.  It cannot open the tty of a
 * port from the kernel side (the tty layer does not export a way to read
 * from a tty), so the transactions are done here, on the registers of the
 * FPGA.
 */
struct hdx_fpga_uart_port;

/* The n-th port that has a camera behind it, or NULL. */
struct hdx_fpga_uart_port *hdx_fpga_uart_get_camera_port(unsigned int n);

/*
 * Take the port over: from now on the bytes the camera sends go to the
 * port's own buffer and not to the tty.  The owner of the port must give it
 * back with hdx_fpga_uart_port_release().
 */
void hdx_fpga_uart_port_claim(struct hdx_fpga_uart_port *port);

/* Give the port back to the tty. */
void hdx_fpga_uart_port_release(struct hdx_fpga_uart_port *port);

/* Send bytes to the port. */
int hdx_fpga_uart_port_write(struct hdx_fpga_uart_port *port, const u8 *buf,
			     size_t len);

/*
 * Read the bytes the camera sent.  Returns the number of bytes read, which
 * is zero if nothing arrived before the timeout (in milliseconds).
 */
int hdx_fpga_uart_port_read(struct hdx_fpga_uart_port *port, u8 *buf,
			    size_t len, unsigned int timeout_ms);

/*
 * Program the line of a port without going through the tty.
 *
 * The PTZ layer (drivers/media/platform/hdx/hdx-jccp.c) talks to the
 * camera through the registers of the FPGA, so it cannot use the termios
 * of the tty, and the camera needs a parity that the tty does not have by
 * default.
 *
 * The parity is the index of the table of the vendor driver: zero is no
 * parity, one is odd and two is even.  The data bits are the index of the
 * same table: 3 is eight bits.  The stop bits are the number of them.
 */
int hdx_fpga_uart_port_set_line(struct hdx_fpga_uart_port *port,
				 unsigned int baud, unsigned int parity,
				 unsigned int databits, unsigned int stopbits);

#endif /* _HDX_FPGA_UART_H */
