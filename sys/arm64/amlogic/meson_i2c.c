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
 * Amlogic Meson GXBB/GXL I2C master, "amlogic,meson-gxbb-i2c".
 *
 * The controller runs a small "token list": up to 16 four-bit tokens
 * (START, address+write, address+read, DATA, DATA_LAST, STOP, END) in two
 * 32-bit registers, moving up to 8 data bytes per run through two 32-bit
 * data registers.  We build a token list for each chunk of a message, set
 * START in the control register and poll until the controller is idle.
 * The ERROR bit means the slave did not ACK; the controller then sends a
 * STOP by itself.
 *
 * Polled on purpose: the interrupt is edge-triggered (like the AO UART's)
 * and I2C sensors are slow, so busy-waiting a few hundred microseconds per
 * chunk is simpler and costs nothing that matters.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/module.h>
#include <sys/mutex.h>
#include <sys/rman.h>

#include <machine/bus.h>

#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/fdt/fdt_pinctrl.h>

#include <dev/iicbus/iiconf.h>
#include <dev/iicbus/iicbus.h>

#include <dev/clk/clk.h>

#include "iicbus_if.h"

#define	I2C_CTRL		0x00
#define	 CTRL_START		(1u << 0)
#define	 CTRL_ACK_IGNORE	(1u << 1)
#define	 CTRL_BUSY		(1u << 2)	/* token list running */
#define	 CTRL_ERROR		(1u << 3)	/* no ACK from the slave */
#define	 CTRL_CLKDIV_SHIFT	12		/* divider bits 9:0 */
#define	 CTRL_CLKDIV_MASK	(0x3ffu << CTRL_CLKDIV_SHIFT)
#define	 CTRL_CLKDIVEXT_SHIFT	28		/* divider bits 11:10 */
#define	 CTRL_CLKDIVEXT_MASK	(0x3u << CTRL_CLKDIVEXT_SHIFT)
#define	I2C_SLAVE_ADDR		0x04
#define	 SLV_ADDR_MASK		0xffu		/* 8-bit form, R/W bit 0 */
#define	 SLV_SCL_LOW_SHIFT	16
#define	 SLV_SCL_LOW_MASK	(0xfffu << SLV_SCL_LOW_SHIFT)
#define	 SLV_SCL_LOW_EN		(1u << 28)
#define	I2C_TOK_LIST0		0x08
#define	I2C_TOK_LIST1		0x0c
#define	I2C_TOK_WDATA0		0x10
#define	I2C_TOK_WDATA1		0x14
#define	I2C_TOK_RDATA0		0x18
#define	I2C_TOK_RDATA1		0x1c

enum {
	TOK_END = 0,
	TOK_START,
	TOK_ADDR_WRITE,
	TOK_ADDR_READ,
	TOK_DATA,
	TOK_DATA_LAST,		/* last byte of a read: master NACKs it */
	TOK_STOP,
};

#define	I2C_CHUNK		8	/* data bytes per token-list run */
#define	I2C_TIMEOUT_US		500000
#define	I2C_FILTER_DELAY	15	/* input filter cycles, per Amlogic */
#define	I2C_DEFAULT_FREQ	100000
#define	I2C_FALLBACK_CLK	166666667	/* clk81 */

struct meson_i2c_softc {
	device_t		dev;
	device_t		iicbus;
	struct resource		*res;
	struct mtx		mtx;
	clk_t			clk;
	uint64_t		clk_freq;
	uint32_t		bus_freq;
	bool			clock_reported;
	uint32_t		tokens[2];
	u_int			ntokens;
};

static struct ofw_compat_data compat_data[] = {
	{ "amlogic,meson-gxbb-i2c",	1 },
	{ NULL,				0 }
};

#define	RD4(sc, r)		bus_read_4((sc)->res, (r))
#define	WR4(sc, r, v)		bus_write_4((sc)->res, (r), (v))

static void
meson_i2c_modify(struct meson_i2c_softc *sc, bus_size_t reg, uint32_t mask,
    uint32_t val)
{

	WR4(sc, reg, (RD4(sc, reg) & ~mask) | (val & mask));
}

/*
 * Program SCL.  The GXBB-style controller has separate high and low
 * counts (in input clock cycles).  Standard mode: high = half a period
 * minus the filter delay, low = a quarter period (the hardware stretches
 * it).  Fast mode: 40% high, 60% low, as the I2C spec's minimum times need.
 */
static void
meson_i2c_set_clock(struct meson_i2c_softc *sc)
{
	uint64_t rate = sc->clk_freq;
	uint32_t freq = sc->bus_freq;
	uint32_t div_h, div_l;

	if (freq <= 100000) {
		div_h = howmany(rate, freq);
		div_l = howmany(div_h, 4);
		div_h = howmany(div_h, 2) - I2C_FILTER_DELAY;
	} else {
		div_h = howmany(rate * 2, (uint64_t)freq * 5) -
		    I2C_FILTER_DELAY;
		div_l = howmany(rate * 3, (uint64_t)freq * 10);
	}
	if (div_h > 0xfff)
		div_h = 0xfff;
	if (div_l > 0xfff)
		div_l = 0xfff;

	meson_i2c_modify(sc, I2C_CTRL, CTRL_CLKDIV_MASK,
	    (div_h & 0x3ff) << CTRL_CLKDIV_SHIFT);
	meson_i2c_modify(sc, I2C_CTRL, CTRL_CLKDIVEXT_MASK,
	    (div_h >> 10) << CTRL_CLKDIVEXT_SHIFT);
	meson_i2c_modify(sc, I2C_SLAVE_ADDR, SLV_SCL_LOW_MASK | SLV_SCL_LOW_EN,
	    (div_l << SLV_SCL_LOW_SHIFT) | SLV_SCL_LOW_EN);

	if (bootverbose && !sc->clock_reported) {
		device_printf(sc->dev, "input %ju Hz, bus %u Hz, high %u low %u\n",
		    (uintmax_t)rate, freq, div_h, div_l);
		sc->clock_reported = true;
	}
}

static void
meson_i2c_tok(struct meson_i2c_softc *sc, u_int tok)
{

	KASSERT(sc->ntokens < 16, ("meson_i2c: token list overflow"));
	sc->tokens[sc->ntokens / 8] |= (tok & 0xf) << ((sc->ntokens % 8) * 4);
	sc->ntokens++;
}

/* Run the current token list; returns an IIC_* code. */
static int
meson_i2c_run(struct meson_i2c_softc *sc)
{
	uint32_t ctrl;
	int t;

	WR4(sc, I2C_TOK_LIST0, sc->tokens[0]);
	WR4(sc, I2C_TOK_LIST1, sc->tokens[1]);

	meson_i2c_modify(sc, I2C_CTRL, CTRL_START, 0);
	meson_i2c_modify(sc, I2C_CTRL, CTRL_START, CTRL_START);

	DELAY(2);
	for (t = 0; t < I2C_TIMEOUT_US / 5; t++) {
		ctrl = RD4(sc, I2C_CTRL);
		if ((ctrl & CTRL_BUSY) == 0)
			break;
		DELAY(5);
	}
	meson_i2c_modify(sc, I2C_CTRL, CTRL_START, 0);

	if (ctrl & CTRL_BUSY)
		return (IIC_ETIMEOUT);
	if (ctrl & CTRL_ERROR)
		return (IIC_ENOACK);
	return (IIC_NOERR);
}

/* One iic_msg, in chunks of up to 8 bytes. */
static int
meson_i2c_xfer_msg(struct meson_i2c_softc *sc, struct iic_msg *msg,
    bool stop)
{
	bool rd = (msg->flags & IIC_M_RD) != 0;
	bool first = true;
	uint32_t w[2], r[2];
	u_int pos, count, i;
	int err;

	meson_i2c_modify(sc, I2C_CTRL, CTRL_ACK_IGNORE, 0);
	/* FreeBSD passes the 8-bit address form, which is what we need. */
	meson_i2c_modify(sc, I2C_SLAVE_ADDR, SLV_ADDR_MASK,
	    msg->slave & 0xfe);

	pos = 0;
	do {
		sc->tokens[0] = sc->tokens[1] = 0;
		sc->ntokens = 0;

		if (first && (msg->flags & IIC_M_NOSTART) == 0) {
			meson_i2c_tok(sc, TOK_START);
			meson_i2c_tok(sc, rd ? TOK_ADDR_READ : TOK_ADDR_WRITE);
		}

		count = MIN(msg->len - pos, I2C_CHUNK);
		for (i = 0; i < count; i++) {
			if (rd && i == count - 1 && pos + count == msg->len)
				meson_i2c_tok(sc, TOK_DATA_LAST);
			else
				meson_i2c_tok(sc, TOK_DATA);
		}

		if (!rd && count > 0) {
			w[0] = w[1] = 0;
			for (i = 0; i < count; i++)
				w[i / 4] |= (uint32_t)msg->buf[pos + i] <<
				    ((i % 4) * 8);
			WR4(sc, I2C_TOK_WDATA0, w[0]);
			WR4(sc, I2C_TOK_WDATA1, w[1]);
		}

		if (stop && pos + count >= msg->len)
			meson_i2c_tok(sc, TOK_STOP);

		err = meson_i2c_run(sc);
		if (err != IIC_NOERR)
			return (err);

		if (rd && count > 0) {
			r[0] = RD4(sc, I2C_TOK_RDATA0);
			r[1] = RD4(sc, I2C_TOK_RDATA1);
			for (i = 0; i < count; i++)
				msg->buf[pos + i] = r[i / 4] >> ((i % 4) * 8);
		}

		pos += count;
		first = false;
	} while (pos < msg->len);

	return (IIC_NOERR);
}

static int
meson_i2c_transfer(device_t dev, struct iic_msg *msgs, uint32_t nmsgs)
{
	struct meson_i2c_softc *sc = device_get_softc(dev);
	uint32_t i;
	bool stop;
	int err;

	err = IIC_NOERR;
	mtx_lock(&sc->mtx);
	for (i = 0; i < nmsgs; i++) {
		/* Always finish the transfer with a STOP. */
		stop = (msgs[i].flags & IIC_M_NOSTOP) == 0 || i == nmsgs - 1;
		err = meson_i2c_xfer_msg(sc, &msgs[i], stop);
		if (err != IIC_NOERR)
			break;
	}
	mtx_unlock(&sc->mtx);

	return (err);
}

static int
meson_i2c_reset(device_t dev, u_char speed, u_char addr, u_char *oldaddr)
{
	struct meson_i2c_softc *sc = device_get_softc(dev);

	/* The bus speed comes from the device tree; just reprogram it. */
	mtx_lock(&sc->mtx);
	meson_i2c_modify(sc, I2C_CTRL, CTRL_START, 0);
	meson_i2c_set_clock(sc);
	mtx_unlock(&sc->mtx);

	return (IIC_NOERR);
}

static phandle_t
meson_i2c_get_node(device_t bus, device_t dev)
{

	return (ofw_bus_get_node(bus));
}

static int
meson_i2c_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev))
		return (ENXIO);
	if (ofw_bus_search_compatible(dev, compat_data)->ocd_data == 0)
		return (ENXIO);

	device_set_desc(dev, "Amlogic Meson I2C");
	return (BUS_PROBE_DEFAULT);
}

static int
meson_i2c_detach(device_t dev)
{
	struct meson_i2c_softc *sc = device_get_softc(dev);
	int error;

	error = bus_generic_detach(dev);
	if (error != 0)
		return (error);
	if (sc->clk != NULL)
		clk_release(sc->clk);
	if (sc->res != NULL)
		bus_release_resource(dev, SYS_RES_MEMORY, 0, sc->res);
	mtx_destroy(&sc->mtx);
	return (0);
}

static int
meson_i2c_attach(device_t dev)
{
	struct meson_i2c_softc *sc = device_get_softc(dev);
	phandle_t node = ofw_bus_get_node(dev);
	int rid;

	sc->dev = dev;
	mtx_init(&sc->mtx, device_get_nameunit(dev), "meson_i2c", MTX_DEF);

	rid = 0;
	sc->res = bus_alloc_resource_any(dev, SYS_RES_MEMORY, &rid, RF_ACTIVE);
	if (sc->res == NULL) {
		device_printf(dev, "cannot map registers\n");
		meson_i2c_detach(dev);
		return (ENXIO);
	}

	/* Route the SCL/SDA pins to this controller. */
	fdt_pinctrl_configure_by_name(dev, "default");

	sc->clk_freq = 0;
	if (clk_get_by_ofw_index(dev, node, 0, &sc->clk) == 0) {
		if (clk_enable(sc->clk) != 0)
			device_printf(dev, "cannot enable clock\n");
		clk_get_freq(sc->clk, &sc->clk_freq);
	} else
		device_printf(dev, "no clock, assuming clk81\n");
	if (sc->clk_freq == 0)
		sc->clk_freq = I2C_FALLBACK_CLK;

	if (OF_getencprop(node, "clock-frequency", &sc->bus_freq,
	    sizeof(sc->bus_freq)) <= 0 || sc->bus_freq == 0)
		sc->bus_freq = I2C_DEFAULT_FREQ;

	meson_i2c_modify(sc, I2C_CTRL, CTRL_START | CTRL_ACK_IGNORE, 0);
	meson_i2c_set_clock(sc);

	sc->iicbus = device_add_child(dev, "iicbus", DEVICE_UNIT_ANY);
	if (sc->iicbus == NULL) {
		device_printf(dev, "cannot add iicbus\n");
		meson_i2c_detach(dev);
		return (ENXIO);
	}
	bus_attach_children(dev);

	return (0);
}

static device_method_t meson_i2c_methods[] = {
	DEVMETHOD(device_probe,		meson_i2c_probe),
	DEVMETHOD(device_attach,	meson_i2c_attach),
	DEVMETHOD(device_detach,	meson_i2c_detach),

	DEVMETHOD(ofw_bus_get_node,	meson_i2c_get_node),

	DEVMETHOD(iicbus_callback,	iicbus_null_callback),
	DEVMETHOD(iicbus_reset,		meson_i2c_reset),
	DEVMETHOD(iicbus_transfer,	meson_i2c_transfer),

	DEVMETHOD_END
};

static driver_t meson_i2c_driver = {
	"meson_i2c",
	meson_i2c_methods,
	sizeof(struct meson_i2c_softc),
};

/* After the clock controller (BUS_PASS_TIMER) and pin controllers. */
DRIVER_MODULE(meson_i2c, simplebus, meson_i2c_driver, 0, 0);
DRIVER_MODULE(ofw_iicbus, meson_i2c, ofw_iicbus_driver, 0, 0);
MODULE_DEPEND(meson_i2c, iicbus, 1, 1, 1);
