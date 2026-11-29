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
 * Amlogic GXL Ethernet PHY selector, "amlogic,gxl-mdio-mux".
 *
 * GXL SoCs contain a 10/100 Ethernet PHY on the chip itself.  It is off
 * after reset.  These three registers power it up, give it an MDIO address
 * and an ID, and route the MAC (and its MDIO bus) either to that internal
 * PHY or out to pins for an external PHY.
 *
 * The DT describes it as an MDIO multiplexer with two children:
 *     mdio@0  external PHY
 *     mdio@1  internal PHY  (Le Potato: ethernet-phy@8)
 * FreeBSD has no MDIO-mux framework, so this driver just makes the choice
 * once at boot: if the internal branch has an enabled PHY node, switch to
 * the internal PHY; otherwise route to the external one.  The MAC driver
 * (dwc) then finds the PHY by scanning its own MDIO bus.
 *
 * It attaches early so the PHY is running before the MAC comes out of
 * reset: in RMII mode the MAC's reset only completes when the PHY supplies
 * its reference clock.
 *
 * Register values from Linux drivers/net/mdio/mdio-mux-meson-gxl.c.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/module.h>
#include <sys/rman.h>

#include <machine/bus.h>

#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/ofw/openfirm.h>

#include <dev/clk/clk.h>

#define	ETH_REG2		0x0
#define	 REG2_PHYID_MASK	0x3fffff	/* bits 21:0 */
#define	 EPHY_GXL_ID		0x110181	/* reads back as 0181:4400 */
#define	 REG2_REVERSED		(1u << 28)
#define	ETH_REG3		0x4
#define	 REG3_ENH		(1u << 3)
#define	 REG3_CFGMODE(x)	(((x) & 0x7) << 4)
#define	 REG3_AUTOMDIX		(1u << 7)
#define	 REG3_PHYADDR(x)	(((x) & 0x1f) << 8)
#define	 REG3_LEDPOL		(1u << 23)
#define	 REG3_PHYMDI		(1u << 26)
#define	 REG3_CLKINEN		(1u << 29)
#define	 REG3_PHYIP		(1u << 30)
#define	 REG3_PHYEN		(1u << 31)
#define	ETH_REG4		0x8
#define	 REG4_PWRUPRSTSIG	(1u << 0)

#define	INTERNAL_PHY_ADDR	8	/* matches ethernet-phy@8 in the DT */

struct meson_mdio_mux_softc {
	device_t		dev;
	struct resource		*res;
};

static int
meson_mdio_mux_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev))
		return (ENXIO);
	if (!ofw_bus_is_compatible(dev, "amlogic,gxl-mdio-mux"))
		return (ENXIO);

	device_set_desc(dev, "Amlogic GXL Ethernet PHY selector");

	return (BUS_PROBE_DEFAULT);
}

/* Is there an enabled PHY under the "mdio@1" (internal) branch? */
static bool
meson_mdio_mux_want_internal(phandle_t node)
{
	phandle_t child, phy;
	pcell_t reg;

	for (child = OF_child(node); child != 0; child = OF_peer(child)) {
		if (OF_getencprop(child, "reg", &reg, sizeof(reg)) <= 0 ||
		    reg != 1)
			continue;
		for (phy = OF_child(child); phy != 0; phy = OF_peer(phy))
			if (ofw_bus_node_status_okay(phy))
				return (true);
	}

	return (false);
}

static void
meson_mdio_mux_enable_internal(struct meson_mdio_mux_softc *sc)
{
	uint32_t val;

	val = REG3_ENH | REG3_CFGMODE(7) | REG3_AUTOMDIX |
	    REG3_PHYADDR(INTERNAL_PHY_ADDR) | REG3_LEDPOL | REG3_PHYMDI |
	    REG3_CLKINEN | REG3_PHYIP;

	/* Hold the PHY in power-up reset while configuring it. */
	bus_write_4(sc->res, ETH_REG4, REG4_PWRUPRSTSIG);
	bus_write_4(sc->res, ETH_REG3, val);
	DELAY(10000);

	/*
	 * The PHY ID is programmable; use the vendor's value so it reads
	 * back as the 0181:4400 the DT (and Linux's PHY driver) expect.
	 */
	bus_write_4(sc->res, ETH_REG2,
	    REG2_REVERSED | (EPHY_GXL_ID & REG2_PHYID_MASK));

	/* Enable the PHY and release it from reset. */
	bus_write_4(sc->res, ETH_REG3, val | REG3_PHYEN);
	bus_write_4(sc->res, ETH_REG4, 0);

	/* The PHY needs a moment to power up. */
	DELAY(10000);
}

static int
meson_mdio_mux_attach(device_t dev)
{
	struct meson_mdio_mux_softc *sc = device_get_softc(dev);
	phandle_t node = ofw_bus_get_node(dev);
	clk_t clk;
	int rid = 0;

	sc->dev = dev;

	sc->res = bus_alloc_resource_any(dev, SYS_RES_MEMORY, &rid, RF_ACTIVE);
	if (sc->res == NULL) {
		device_printf(dev, "cannot map registers\n");
		return (ENXIO);
	}

	/* "ref" is the PHY's reference clock (fclk_div4). */
	if (clk_get_by_ofw_name(dev, node, "ref", &clk) == 0)
		clk_enable(clk);
	else
		device_printf(dev, "no ref clock, relying on firmware\n");

	if (meson_mdio_mux_want_internal(node)) {
		meson_mdio_mux_enable_internal(sc);
		device_printf(dev, "internal PHY enabled at address %d\n",
		    INTERNAL_PHY_ADDR);
	} else {
		bus_write_4(sc->res, ETH_REG3, 0);
		device_printf(dev, "routed to external PHY\n");
	}

	return (0);
}

static device_method_t meson_mdio_mux_methods[] = {
	DEVMETHOD(device_probe,		meson_mdio_mux_probe),
	DEVMETHOD(device_attach,	meson_mdio_mux_attach),

	DEVMETHOD_END
};

static driver_t meson_mdio_mux_driver = {
	"meson_mdio_mux",
	meson_mdio_mux_methods,
	sizeof(struct meson_mdio_mux_softc),
};

/* After clocks and resets (BUS_PASS_TIMER), before the MAC. */
EARLY_DRIVER_MODULE(meson_mdio_mux, simplebus, meson_mdio_mux_driver, NULL,
    NULL, BUS_PASS_TIMER + BUS_PASS_ORDER_LATE);
