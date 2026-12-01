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
 * Amlogic Meson GXL (S905X/S905D/S905W) main clock controller,
 * "amlogic,gxl-clkc".
 *
 * WHAT A CLOCK CONTROLLER IS
 *
 * Every block in the SoC (Ethernet, SD, USB, ...) runs from a clock.
 * Those clocks are derived from a few PLLs by dividers and muxes, and each
 * block has an enable bit ("gate") so unused blocks can be switched off
 * to save power.  This driver tells FreeBSD what that tree looks like.
 * Other drivers then ask for "the clock named stmmaceth in my DT node",
 * get a handle, and call clk_enable()/clk_get_freq() on it.
 *
 * HOW FREEBSD MODELS IT (sys/dev/clk/)
 *
 *   clkdom   - a "clock domain": all clocks one provider exports.
 *   clknode  - one clock in the tree.  Has an id, a name, parent name(s).
 *   *_def    - a struct describing a clock to create: clk_fixed_def
 *              (fixed rate, or parent * mult / div), clk_gate_def (one
 *              enable bit), clk_div_def, clk_mux_def.
 *
 * Gates/dividers/muxes don't touch hardware themselves; they call back
 * into this driver through the clkdev interface (read_4/write_4/
 * modify_4/device_lock/unlock) with a register offset.  We implement
 * those on top of the parent's syscon.
 *
 * Device trees refer to clocks as <&clkc N>.  With the default mapper,
 * N is looked up as the clknode id, so every id here must equal the
 * number in dt-bindings/clock/gxbb-clkc.h.
 *
 * WHERE IT SITS
 *
 *   simplebus (0xc883c000, "HHI" registers)
 *     simple_mfd "amlogic,meson-gx-hhi-sysctrl"   <- owns the registers,
 *       clock-controller "amlogic,gxl-clkc"        <- this driver
 *
 * The node has no "reg" of its own; register access goes through the
 * parent's syscon.  All offsets below are relative to 0xc883c000.
 *
 * SCOPE (v1)
 *
 * Only what MMC, Ethernet and (later) USB need.  PLLs are treated as
 * fixed-rate: the boot firmware programmed them and we never write PLL
 * registers.  clk81 (the peripheral bus clock) is likewise fixed at the
 * firmware's rate.  Register layout from Linux drivers/clk/meson/gxbb.c,
 * which covers GXL too.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/module.h>
#include <sys/mutex.h>

#include <machine/bus.h>

#include <dev/fdt/simplebus.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>

#include <dev/clk/clk.h>
#include <dev/clk/clk_fixed.h>
#include <dev/clk/clk_gate.h>

#include <dev/syscon/syscon.h>

#include <dt-bindings/clock/gxbb-clkc.h>	/* CLKID_* = the DT ids */

#include "clkdev_if.h"
#include "syscon_if.h"

/* HHI register offsets (from 0xc883c000) */
#define	HHI_GCLK_MPEG0		0x140	/* peripheral clock gates */
#define	HHI_GCLK_MPEG1		0x144
#define	HHI_GCLK_MPEG2		0x148
#define	HHI_GCLK_AO		0x154	/* always-on domain gates */
#define	HHI_MPLL_CNTL6		0x294	/* fclk_divN enables */

struct meson_gxl_clkc_softc {
	device_t		dev;
	struct syscon		*syscon;
	struct mtx		mtx;
};

#define	RD4(sc, reg)		SYSCON_READ_4((sc)->syscon, (reg))
#define	WR4(sc, reg, val)	SYSCON_WRITE_4((sc)->syscon, (reg), (val))

/*
 * ------------------------------------------------------------------------
 * The clock tree
 * ------------------------------------------------------------------------
 */

/*
 * The fixed PLL runs at 2 GHz and feeds the "fclk" dividers that most of
 * the chip uses.  Firmware sets it up; we just declare its rate.
 */
static struct clk_fixed_def fixed_pll = {
	.clkdef.id = CLKID_FIXED_PLL,
	.clkdef.name = "fixed_pll",
	.freq = 2000000000,
};

static const char *fixed_pll_parent[] = { "fixed_pll" };

/* Fixed-factor dividers: rate = parent * mult / div. */
#define	FCLK_DIV(_id, _name, _div)				\
	{							\
		.clkdef.id = (_id),				\
		.clkdef.name = (_name),				\
		.clkdef.parent_names = fixed_pll_parent,	\
		.clkdef.parent_cnt = 1,				\
		.mult = 1,					\
		.div = (_div),					\
	}

static struct clk_fixed_def fclk_divs[] = {
	FCLK_DIV(CLKID_FCLK_DIV2_DIV, "fclk_div2_div", 2),	/* 1 GHz */
	FCLK_DIV(CLKID_FCLK_DIV3_DIV, "fclk_div3_div", 3),	/* 666 MHz */
	FCLK_DIV(CLKID_FCLK_DIV4_DIV, "fclk_div4_div", 4),	/* 500 MHz */
	FCLK_DIV(CLKID_FCLK_DIV5_DIV, "fclk_div5_div", 5),	/* 400 MHz */
	FCLK_DIV(CLKID_FCLK_DIV7_DIV, "fclk_div7_div", 7),	/* 285 MHz */
};

/*
 * clk81: the peripheral bus clock that clocks the register interfaces of
 * most blocks.  In hardware it is a mux/divider/gate at HHI_MPEG_CLK_CNTL
 * (0x174); firmware sets it to fclk_div3 / 4 = 166.67 MHz and nothing may
 * ever turn it off, so v1 declares it as fixed.
 */
static struct clk_fixed_def clk81 = {
	.clkdef.id = CLKID_CLK81,
	.clkdef.name = "clk81",
	.clkdef.flags = CLK_NODE_CANNOT_STOP,
	.freq = 166666667,
};

/*
 * Gates: one enable bit each.  "critical" ones feed things we must never
 * switch off (the fclk dividers clock the CPU's peripherals and memory
 * paths), so the framework refuses to disable them.
 */
struct meson_gate {
	int		id;
	const char	*name;
	const char	*parent;
	uint32_t	offset;
	uint32_t	shift;
	bool		critical;
};

static struct meson_gate meson_gates[] = {
	/* fclk_divN enables */
	{ CLKID_FCLK_DIV2, "fclk_div2", "fclk_div2_div", HHI_MPLL_CNTL6, 27, true },
	{ CLKID_FCLK_DIV3, "fclk_div3", "fclk_div3_div", HHI_MPLL_CNTL6, 28, true },
	{ CLKID_FCLK_DIV4, "fclk_div4", "fclk_div4_div", HHI_MPLL_CNTL6, 29, true },
	{ CLKID_FCLK_DIV5, "fclk_div5", "fclk_div5_div", HHI_MPLL_CNTL6, 30, true },
	{ CLKID_FCLK_DIV7, "fclk_div7", "fclk_div7_div", HHI_MPLL_CNTL6, 31, true },

	/* Peripheral gates, all clocked from clk81 */
	{ CLKID_I2C,       "i2c",       "clk81", HHI_GCLK_MPEG0,  9, false },
	{ CLKID_SD_EMMC_A, "sd_emmc_a", "clk81", HHI_GCLK_MPEG0, 24, false },
	{ CLKID_SD_EMMC_B, "sd_emmc_b", "clk81", HHI_GCLK_MPEG0, 25, false },
	{ CLKID_SD_EMMC_C, "sd_emmc_c", "clk81", HHI_GCLK_MPEG0, 26, false },
	{ CLKID_ETH,       "eth",       "clk81", HHI_GCLK_MPEG1,  3, false },
	{ CLKID_USB0,      "usb0",      "clk81", HHI_GCLK_MPEG1, 21, false },
	{ CLKID_USB1,      "usb1",      "clk81", HHI_GCLK_MPEG1, 22, false },
	{ CLKID_USB,       "usb",       "clk81", HHI_GCLK_MPEG1, 26, false },
	{ CLKID_USB1_DDR_BRIDGE, "usb1_ddr_bridge", "clk81", HHI_GCLK_MPEG2, 8,
	    false },
	{ CLKID_USB0_DDR_BRIDGE, "usb0_ddr_bridge", "clk81", HHI_GCLK_MPEG2, 9,
	    false },
	{ CLKID_AO_I2C,    "ao_i2c",    "clk81", HHI_GCLK_AO,     4, false },
};

/*
 * ------------------------------------------------------------------------
 * clkdev interface: how the generic gate/div/mux code reaches registers
 * ------------------------------------------------------------------------
 */

static int
meson_gxl_clkc_write_4(device_t dev, bus_addr_t addr, uint32_t val)
{
	struct meson_gxl_clkc_softc *sc = device_get_softc(dev);

	WR4(sc, addr, val);
	return (0);
}

static int
meson_gxl_clkc_read_4(device_t dev, bus_addr_t addr, uint32_t *val)
{
	struct meson_gxl_clkc_softc *sc = device_get_softc(dev);

	*val = RD4(sc, addr);
	return (0);
}

static int
meson_gxl_clkc_modify_4(device_t dev, bus_addr_t addr, uint32_t clr,
    uint32_t set)
{
	struct meson_gxl_clkc_softc *sc = device_get_softc(dev);
	uint32_t reg;

	reg = RD4(sc, addr);
	reg &= ~clr;
	reg |= set;
	WR4(sc, addr, reg);

	return (0);
}

static void
meson_gxl_clkc_device_lock(device_t dev)
{
	struct meson_gxl_clkc_softc *sc = device_get_softc(dev);

	mtx_lock(&sc->mtx);
}

static void
meson_gxl_clkc_device_unlock(device_t dev)
{
	struct meson_gxl_clkc_softc *sc = device_get_softc(dev);

	mtx_unlock(&sc->mtx);
}

/*
 * ------------------------------------------------------------------------
 * newbus
 * ------------------------------------------------------------------------
 */

static int
meson_gxl_clkc_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev))
		return (ENXIO);
	if (!ofw_bus_is_compatible(dev, "amlogic,gxl-clkc"))
		return (ENXIO);

	device_set_desc(dev, "Amlogic GXL clock controller");

	return (BUS_PROBE_DEFAULT);
}

static int
meson_gxl_clkc_attach(device_t dev)
{
	struct meson_gxl_clkc_softc *sc = device_get_softc(dev);
	struct clkdom *clkdom;
	struct clk_gate_def def;
	int i;

	sc->dev = dev;

	/* Our registers belong to the parent simple-mfd; borrow its syscon. */
	if (SYSCON_GET_HANDLE(dev, &sc->syscon) != 0 || sc->syscon == NULL) {
		device_printf(dev, "cannot get syscon from parent\n");
		return (ENXIO);
	}

	mtx_init(&sc->mtx, device_get_nameunit(dev), NULL, MTX_DEF);

	clkdom = clkdom_create(dev);

	/* Parents must be registered before their children. */
	clknode_fixed_register(clkdom, &fixed_pll);
	for (i = 0; i < nitems(fclk_divs); i++)
		clknode_fixed_register(clkdom, &fclk_divs[i]);
	clknode_fixed_register(clkdom, &clk81);

	for (i = 0; i < nitems(meson_gates); i++) {
		memset(&def, 0, sizeof(def));
		def.clkdef.id = meson_gates[i].id;
		def.clkdef.name = meson_gates[i].name;
		def.clkdef.parent_names = &meson_gates[i].parent;
		def.clkdef.parent_cnt = 1;
		if (meson_gates[i].critical)
			def.clkdef.flags = CLK_NODE_CANNOT_STOP;
		def.offset = meson_gates[i].offset;
		def.shift = meson_gates[i].shift;
		def.mask = 1;
		def.on_value = 1;
		def.off_value = 0;
		clknode_gate_register(clkdom, &def);
	}

	/* Resolves parent links; fails if a parent name doesn't exist. */
	if (clkdom_finit(clkdom) != 0) {
		device_printf(dev, "cannot finalize clock domain\n");
		mtx_destroy(&sc->mtx);
		return (ENXIO);
	}

	if (bootverbose)
		clkdom_dump(clkdom);

	return (0);
}

static device_method_t meson_gxl_clkc_methods[] = {
	/* Device interface */
	DEVMETHOD(device_probe,		meson_gxl_clkc_probe),
	DEVMETHOD(device_attach,	meson_gxl_clkc_attach),

	/* Clock device interface */
	DEVMETHOD(clkdev_write_4,	meson_gxl_clkc_write_4),
	DEVMETHOD(clkdev_read_4,	meson_gxl_clkc_read_4),
	DEVMETHOD(clkdev_modify_4,	meson_gxl_clkc_modify_4),
	DEVMETHOD(clkdev_device_lock,	meson_gxl_clkc_device_lock),
	DEVMETHOD(clkdev_device_unlock,	meson_gxl_clkc_device_unlock),

	DEVMETHOD_END
};

static driver_t meson_gxl_clkc_driver = {
	"meson_gxl_clkc",
	meson_gxl_clkc_methods,
	sizeof(struct meson_gxl_clkc_softc),
};

/*
 * Attach early (BUS_PASS_TIMER, before ordinary devices) so the clocks
 * exist by the time the MMC and Ethernet drivers ask for them.
 */
EARLY_DRIVER_MODULE(meson_gxl_clkc, simple_mfd, meson_gxl_clkc_driver,
    NULL, NULL, BUS_PASS_TIMER + BUS_PASS_ORDER_MIDDLE);
