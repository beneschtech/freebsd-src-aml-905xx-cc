/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Chris Benesch
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR AND CONTRIBUTORS ``AS IS'' AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED.  IN NO EVENT SHALL THE AUTHOR OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 * OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 * OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 */

/*
 * Amlogic Meson GX (S905/S905X/S912) UART.
 *
 * Register layout follows Linux drivers/tty/serial/meson_uart.c.
 * The baud clock is assumed to be the 24 MHz crystal, which is true for
 * the AO UART (the debug header) on GXBB/GXL.  The EE UARTs (uart_A/B/C)
 * additionally need their pclk gate and pinmux, which requires the Meson
 * clock and pinctrl drivers; until those exist only the AO UART is usable.
 *
 * Early printf (before the driver attaches), for the AO UART on GXL:
 *   options SOCDEV_PA=0xc8100000
 *   options EARLY_PRINTF=meson
 */

#include <sys/param.h>
#include <sys/bus.h>
#include <sys/conf.h>
#include <sys/kernel.h>
#include <sys/systm.h>

#include <machine/bus.h>
#include <machine/machdep.h>

#include <dev/ofw/ofw_bus_subr.h>
#include <dev/uart/uart.h>
#include <dev/uart/uart_bus.h>
#include <dev/uart/uart_cpu.h>
#include <dev/uart/uart_cpu_fdt.h>

#include "uart_if.h"

#define	MESON_UART_WFIFO	0x00
#define	MESON_UART_RFIFO	0x04

#define	MESON_UART_CONTROL	0x08
#define	 CTRL_TX_EN		(1u << 12)
#define	 CTRL_RX_EN		(1u << 13)
#define	 CTRL_TWO_WIRE_EN	(1u << 15)
#define	 CTRL_STOP_MASK		(3u << 16)
#define	 CTRL_STOP_1		(0u << 16)
#define	 CTRL_STOP_2		(1u << 16)
#define	 CTRL_PARITY_ODD	(1u << 18)
#define	 CTRL_PARITY_EN		(1u << 19)
#define	 CTRL_DATA_MASK		(3u << 20)
#define	 CTRL_DATA_8		(0u << 20)
#define	 CTRL_DATA_7		(1u << 20)
#define	 CTRL_DATA_6		(2u << 20)
#define	 CTRL_DATA_5		(3u << 20)
#define	 CTRL_TX_RST		(1u << 22)
#define	 CTRL_RX_RST		(1u << 23)
#define	 CTRL_CLEAR_ERR		(1u << 24)
#define	 CTRL_RX_INT_EN		(1u << 27)
#define	 CTRL_TX_INT_EN		(1u << 28)

#define	MESON_UART_STATUS	0x0c
#define	 STAT_PARITY_ERR	(1u << 16)
#define	 STAT_FRAME_ERR		(1u << 17)
#define	 STAT_TX_FIFO_WERR	(1u << 18)
#define	 STAT_RX_EMPTY		(1u << 20)
#define	 STAT_TX_FULL		(1u << 21)
#define	 STAT_TX_EMPTY		(1u << 22)
#define	 STAT_XMIT_BUSY		(1u << 25)
#define	 STAT_ERR		(STAT_PARITY_ERR | STAT_FRAME_ERR | \
				 STAT_TX_FIFO_WERR)

#define	MESON_UART_MISC		0x10
#define	 MISC_RECV_IRQ(n)	((n) & 0xff)
#define	 MISC_XMIT_IRQ(n)	(((n) & 0xff) << 8)

#define	MESON_UART_REG5		0x14
#define	 REG5_BAUD_MASK		0x7fffff
#define	 REG5_BAUD_USE		(1u << 23)
#define	 REG5_BAUD_XTAL		(1u << 24)

#define	MESON_UART_FIFOSZ	64
#define	MESON_XTAL_HZ		24000000

/* Offset of the AO UART inside the AO bus at SOCDEV_PA (0xc8100000). */
#define	MESON_AO_UART_OFFSET	0x4c0

#if CHECK_EARLY_PRINTF(meson)
static void
uart_meson_early_putc(int c)
{
	volatile uint32_t *stat, *wfifo;

	stat = (uint32_t *)(socdev_va + MESON_AO_UART_OFFSET +
	    MESON_UART_STATUS);
	wfifo = (uint32_t *)(socdev_va + MESON_AO_UART_OFFSET +
	    MESON_UART_WFIFO);

	while ((*stat & STAT_TX_FULL) != 0)
		continue;
	*wfifo = c & 0xff;
}
early_putc_t *early_putc = uart_meson_early_putc;
#endif

/*
 * Low-level UART interface.
 */
static int uart_meson_probe(struct uart_bas *);
static void uart_meson_init(struct uart_bas *, int, int, int, int);
static void uart_meson_term(struct uart_bas *);
static void uart_meson_putc(struct uart_bas *, int);
static int uart_meson_rxready(struct uart_bas *);
static int uart_meson_getc(struct uart_bas *, struct mtx *);

static struct uart_ops uart_meson_ops = {
	.probe = uart_meson_probe,
	.init = uart_meson_init,
	.term = uart_meson_term,
	.putc = uart_meson_putc,
	.rxready = uart_meson_rxready,
	.getc = uart_meson_getc,
};

static int
uart_meson_probe(struct uart_bas *bas)
{

	return (0);
}

static int
uart_meson_param(struct uart_bas *bas, int baudrate, int databits,
    int stopbits, int parity)
{
	uint32_t ctrl, val;

	ctrl = uart_getreg(bas, MESON_UART_CONTROL);

	ctrl &= ~CTRL_DATA_MASK;
	switch (databits) {
	case 5:
		ctrl |= CTRL_DATA_5;
		break;
	case 6:
		ctrl |= CTRL_DATA_6;
		break;
	case 7:
		ctrl |= CTRL_DATA_7;
		break;
	case 8:
	default:
		ctrl |= CTRL_DATA_8;
		break;
	}

	ctrl &= ~CTRL_STOP_MASK;
	ctrl |= (stopbits == 2) ? CTRL_STOP_2 : CTRL_STOP_1;

	ctrl &= ~(CTRL_PARITY_EN | CTRL_PARITY_ODD);
	switch (parity) {
	case UART_PARITY_ODD:
		ctrl |= CTRL_PARITY_EN | CTRL_PARITY_ODD;
		break;
	case UART_PARITY_EVEN:
		ctrl |= CTRL_PARITY_EN;
		break;
	case UART_PARITY_NONE:
	default:
		break;
	}

	/* No RTS/CTS on the debug header. */
	ctrl |= CTRL_TWO_WIRE_EN;

	uart_setreg(bas, MESON_UART_CONTROL, ctrl);
	uart_barrier(bas);

	if (baudrate <= 0)
		return (0);

	/* Only the crystal-fed baud clock is supported for now. */
	if (bas->rclk != MESON_XTAL_HZ)
		return (EINVAL);

	/* Wait for anything already queued (e.g. from U-Boot) to drain. */
	while ((uart_getreg(bas, MESON_UART_STATUS) & STAT_XMIT_BUSY) != 0)
		continue;

	val = ((bas->rclk / 3) / baudrate) - 1;
	if (val > REG5_BAUD_MASK)
		return (EINVAL);
	uart_setreg(bas, MESON_UART_REG5,
	    (val & REG5_BAUD_MASK) | REG5_BAUD_USE | REG5_BAUD_XTAL);
	uart_barrier(bas);

	return (0);
}

static void
uart_meson_init(struct uart_bas *bas, int baudrate, int databits,
    int stopbits, int parity)
{
	uint32_t ctrl;

	if (bas->rclk == 0)
		bas->rclk = MESON_XTAL_HZ;

	/* Mask interrupts, make sure both directions are enabled. */
	ctrl = uart_getreg(bas, MESON_UART_CONTROL);
	ctrl &= ~(CTRL_RX_INT_EN | CTRL_TX_INT_EN);
	ctrl |= CTRL_TX_EN | CTRL_RX_EN;
	uart_setreg(bas, MESON_UART_CONTROL, ctrl);
	uart_barrier(bas);

	uart_meson_param(bas, baudrate, databits, stopbits, parity);
}

static void
uart_meson_term(struct uart_bas *bas)
{

	/* Leave the UART enabled; it is shared with firmware. */
}

static void
uart_meson_putc(struct uart_bas *bas, int c)
{

	while ((uart_getreg(bas, MESON_UART_STATUS) & STAT_TX_FULL) != 0)
		continue;
	uart_setreg(bas, MESON_UART_WFIFO, c & 0xff);
	uart_barrier(bas);
}

static int
uart_meson_rxready(struct uart_bas *bas)
{

	return ((uart_getreg(bas, MESON_UART_STATUS) & STAT_RX_EMPTY) == 0);
}

static int
uart_meson_getc(struct uart_bas *bas, struct mtx *hwmtx)
{
	int c;

	uart_lock(hwmtx);
	while ((uart_getreg(bas, MESON_UART_STATUS) & STAT_RX_EMPTY) != 0) {
		uart_unlock(hwmtx);
		DELAY(4);
		uart_lock(hwmtx);
	}
	c = uart_getreg(bas, MESON_UART_RFIFO) & 0xff;
	uart_unlock(hwmtx);

	return (c);
}

/*
 * High-level UART interface.
 */
struct uart_meson_softc {
	struct uart_softc	base;
	uint32_t		saved_ints;	/* for grab/ungrab */
};

static int uart_meson_bus_attach(struct uart_softc *);
static int uart_meson_bus_detach(struct uart_softc *);
static int uart_meson_bus_flush(struct uart_softc *, int);
static int uart_meson_bus_getsig(struct uart_softc *);
static int uart_meson_bus_ioctl(struct uart_softc *, int, intptr_t);
static int uart_meson_bus_ipend(struct uart_softc *);
static int uart_meson_bus_param(struct uart_softc *, int, int, int, int);
static int uart_meson_bus_probe(struct uart_softc *);
static int uart_meson_bus_receive(struct uart_softc *);
static int uart_meson_bus_setsig(struct uart_softc *, int);
static int uart_meson_bus_transmit(struct uart_softc *);
static void uart_meson_bus_grab(struct uart_softc *);
static void uart_meson_bus_ungrab(struct uart_softc *);

static kobj_method_t uart_meson_methods[] = {
	KOBJMETHOD(uart_attach,		uart_meson_bus_attach),
	KOBJMETHOD(uart_detach,		uart_meson_bus_detach),
	KOBJMETHOD(uart_flush,		uart_meson_bus_flush),
	KOBJMETHOD(uart_getsig,		uart_meson_bus_getsig),
	KOBJMETHOD(uart_ioctl,		uart_meson_bus_ioctl),
	KOBJMETHOD(uart_ipend,		uart_meson_bus_ipend),
	KOBJMETHOD(uart_param,		uart_meson_bus_param),
	KOBJMETHOD(uart_probe,		uart_meson_bus_probe),
	KOBJMETHOD(uart_receive,	uart_meson_bus_receive),
	KOBJMETHOD(uart_setsig,		uart_meson_bus_setsig),
	KOBJMETHOD(uart_transmit,	uart_meson_bus_transmit),
	KOBJMETHOD(uart_grab,		uart_meson_bus_grab),
	KOBJMETHOD(uart_ungrab,		uart_meson_bus_ungrab),
	KOBJMETHOD_END
};

struct uart_class uart_meson_class = {
	"meson-uart",
	uart_meson_methods,
	sizeof(struct uart_meson_softc),
	.uc_ops = &uart_meson_ops,
	.uc_range = 0x18,
	.uc_rclk = MESON_XTAL_HZ,
	.uc_rshift = 0,
	.uc_riowidth = 4,
};

static struct ofw_compat_data compat_data[] = {
	{ "amlogic,meson-gx-uart",	(uintptr_t)&uart_meson_class },
	{ "amlogic,meson-ao-uart",	(uintptr_t)&uart_meson_class },
	{ NULL,				(uintptr_t)NULL },
};
UART_FDT_CLASS_AND_DEVICE(compat_data);

static int
uart_meson_bus_attach(struct uart_softc *sc)
{
	struct uart_bas *bas = &sc->sc_bas;
	uint32_t ctrl;

	uart_lock(sc->sc_hwmtx);

	/*
	 * RX interrupt as soon as one byte is waiting.  The TX interrupt is
	 * not used: the line is edge-triggered and the TX condition never
	 * gave us a usable edge (see uart_meson_bus_transmit()).
	 */
	uart_setreg(bas, MESON_UART_MISC,
	    MISC_RECV_IRQ(1) | MISC_XMIT_IRQ(MESON_UART_FIFOSZ / 2));

	ctrl = uart_getreg(bas, MESON_UART_CONTROL);
	ctrl |= CTRL_TX_EN | CTRL_RX_EN | CTRL_RX_INT_EN;
	ctrl &= ~CTRL_TX_INT_EN;
	uart_setreg(bas, MESON_UART_CONTROL, ctrl);
	uart_barrier(bas);

	uart_unlock(sc->sc_hwmtx);

	return (0);
}

static int
uart_meson_bus_detach(struct uart_softc *sc)
{
	struct uart_bas *bas = &sc->sc_bas;
	uint32_t ctrl;

	uart_lock(sc->sc_hwmtx);
	ctrl = uart_getreg(bas, MESON_UART_CONTROL);
	uart_setreg(bas, MESON_UART_CONTROL,
	    ctrl & ~(CTRL_RX_INT_EN | CTRL_TX_INT_EN));
	uart_barrier(bas);
	uart_unlock(sc->sc_hwmtx);

	return (0);
}

static int
uart_meson_bus_flush(struct uart_softc *sc, int what)
{
	struct uart_bas *bas = &sc->sc_bas;
	uint32_t ctrl, rst;

	rst = 0;
	if (what & UART_FLUSH_TRANSMITTER)
		rst |= CTRL_TX_RST;
	if (what & UART_FLUSH_RECEIVER)
		rst |= CTRL_RX_RST;

	uart_lock(sc->sc_hwmtx);
	ctrl = uart_getreg(bas, MESON_UART_CONTROL);
	uart_setreg(bas, MESON_UART_CONTROL, ctrl | rst);
	uart_barrier(bas);
	uart_setreg(bas, MESON_UART_CONTROL, ctrl & ~rst);
	uart_barrier(bas);
	uart_unlock(sc->sc_hwmtx);

	return (0);
}

static int
uart_meson_bus_getsig(struct uart_softc *sc)
{

	/* No modem control lines; report them asserted. */
	return (SER_CTS | SER_DSR | SER_DCD);
}

static int
uart_meson_bus_ioctl(struct uart_softc *sc, int request, intptr_t data)
{
	struct uart_bas *bas = &sc->sc_bas;
	uint32_t val;
	int error = 0;

	uart_lock(sc->sc_hwmtx);
	switch (request) {
	case UART_IOCTL_BAUD:
		val = uart_getreg(bas, MESON_UART_REG5);
		if ((val & REG5_BAUD_USE) != 0 && (val & REG5_BAUD_XTAL) != 0)
			*(int *)data = (MESON_XTAL_HZ / 3) /
			    ((val & REG5_BAUD_MASK) + 1);
		else
			error = ENXIO;
		break;
	default:
		error = ENOTTY;
		break;
	}
	uart_unlock(sc->sc_hwmtx);

	return (error);
}

static int
uart_meson_bus_ipend(struct uart_softc *sc)
{
	struct uart_bas *bas = &sc->sc_bas;
	uint32_t ctrl, stat;
	int ipend = 0;

	uart_lock(sc->sc_hwmtx);
	stat = uart_getreg(bas, MESON_UART_STATUS);
	ctrl = uart_getreg(bas, MESON_UART_CONTROL);

	if ((stat & STAT_RX_EMPTY) == 0)
		ipend |= SER_INT_RXREADY;

	/* Never leave a TX interrupt armed (see bus_transmit). */
	if ((ctrl & CTRL_TX_INT_EN) != 0) {
		uart_setreg(bas, MESON_UART_CONTROL, ctrl & ~CTRL_TX_INT_EN);
		uart_barrier(bas);
	}

	uart_unlock(sc->sc_hwmtx);

	return (ipend);
}

static int
uart_meson_bus_param(struct uart_softc *sc, int baudrate, int databits,
    int stopbits, int parity)
{
	int error;

	uart_lock(sc->sc_hwmtx);
	error = uart_meson_param(&sc->sc_bas, baudrate, databits, stopbits,
	    parity);
	uart_unlock(sc->sc_hwmtx);

	return (error);
}

static int
uart_meson_bus_probe(struct uart_softc *sc)
{

	if (!ofw_bus_status_okay(sc->sc_dev))
		return (ENXIO);
	if (ofw_bus_search_compatible(sc->sc_dev, compat_data)->ocd_data == 0)
		return (ENXIO);

	device_set_desc(sc->sc_dev, "Amlogic Meson UART");

	sc->sc_txfifosz = MESON_UART_FIFOSZ;
	sc->sc_rxfifosz = MESON_UART_FIFOSZ;
	sc->sc_hwiflow = 0;
	sc->sc_hwoflow = 0;

	return (0);
}

static int
uart_meson_bus_receive(struct uart_softc *sc)
{
	struct uart_bas *bas = &sc->sc_bas;
	uint32_t ctrl, stat;
	int c;

	uart_lock(sc->sc_hwmtx);
	for (;;) {
		stat = uart_getreg(bas, MESON_UART_STATUS);
		if ((stat & STAT_RX_EMPTY) != 0)
			break;
		if (uart_rx_full(sc)) {
			sc->sc_rxbuf[sc->sc_rxput] = UART_STAT_OVERRUN;
			break;
		}
		c = uart_getreg(bas, MESON_UART_RFIFO) & 0xff;
		if (stat & STAT_FRAME_ERR)
			c |= UART_STAT_FRAMERR;
		if (stat & STAT_PARITY_ERR)
			c |= UART_STAT_PARERR;
		uart_rx_put(sc, c);
	}

	/* Error bits are sticky until CLEAR_ERR is pulsed. */
	if ((stat & STAT_ERR) != 0) {
		ctrl = uart_getreg(bas, MESON_UART_CONTROL);
		uart_setreg(bas, MESON_UART_CONTROL, ctrl | CTRL_CLEAR_ERR);
		uart_barrier(bas);
		uart_setreg(bas, MESON_UART_CONTROL, ctrl & ~CTRL_CLEAR_ERR);
		uart_barrier(bas);
	}
	uart_unlock(sc->sc_hwmtx);

	return (0);
}

static int
uart_meson_bus_setsig(struct uart_softc *sc, int sig)
{

	return (0);
}

/*
 * Polled transmit.  The UART's interrupt is edge-triggered and the TX
 * "FIFO below threshold" condition never produced an edge we could use
 * (userland output stalled until an RX interrupt came along).  So, like
 * ns8250 with broken_txfifo: push the bytes into the 64-byte FIFO,
 * waiting only when it is full, and tell the core we are idle right away
 * via a software interrupt.  At most one FIFO's worth is queued per call,
 * so the wait is bounded (~5.5 ms at 115200 baud).
 */
static int
uart_meson_bus_transmit(struct uart_softc *sc)
{
	struct uart_bas *bas = &sc->sc_bas;
	int i;

	uart_lock(sc->sc_hwmtx);
	for (i = 0; i < sc->sc_txdatasz; i++) {
		while ((uart_getreg(bas, MESON_UART_STATUS) &
		    STAT_TX_FULL) != 0)
			DELAY(4);
		uart_setreg(bas, MESON_UART_WFIFO, sc->sc_txbuf[i] & 0xff);
	}
	uart_barrier(bas);
	uart_unlock(sc->sc_hwmtx);

	uart_sched_softih(sc, SER_INT_TXIDLE);

	return (0);
}

static void
uart_meson_bus_grab(struct uart_softc *sc)
{
	struct uart_meson_softc *msc = (struct uart_meson_softc *)sc;
	struct uart_bas *bas = &sc->sc_bas;
	uint32_t ctrl;

	uart_lock(sc->sc_hwmtx);
	ctrl = uart_getreg(bas, MESON_UART_CONTROL);
	msc->saved_ints = ctrl & (CTRL_RX_INT_EN | CTRL_TX_INT_EN);
	uart_setreg(bas, MESON_UART_CONTROL,
	    ctrl & ~(CTRL_RX_INT_EN | CTRL_TX_INT_EN));
	uart_barrier(bas);
	uart_unlock(sc->sc_hwmtx);
}

static void
uart_meson_bus_ungrab(struct uart_softc *sc)
{
	struct uart_meson_softc *msc = (struct uart_meson_softc *)sc;
	struct uart_bas *bas = &sc->sc_bas;
	uint32_t ctrl;

	uart_lock(sc->sc_hwmtx);
	ctrl = uart_getreg(bas, MESON_UART_CONTROL);
	uart_setreg(bas, MESON_UART_CONTROL, ctrl | msc->saved_ints);
	uart_barrier(bas);
	uart_unlock(sc->sc_hwmtx);
}
