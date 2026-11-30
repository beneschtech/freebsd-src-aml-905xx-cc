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
 * Amlogic Meson GXL/GXM USB2 PHY, "amlogic,meson-gxl-usb2-phy".
 *
 * A PHY is the analog part of a USB port: the line drivers and receivers
 * on D+/D-.  GXL has two, each with four 32-bit registers.  This driver
 * registers them with FreeBSD's PHY framework (sys/dev/phy) so the USB
 * glue driver can phy_enable() them.
 *
 * Enabling a PHY in host mode means: take it out of power-on reset, turn on
 * the D+/D- pull-down resistors (a host pulls both lines low so it can see
 * a device's pull-up when one is plugged in), pull the ID pin up (we are
 * the A/host side), then pulse the power-on reset so the settings latch.
 *
 * Both PHYs share the controller's reset line (RESET_USB_OTG), so the
 * reset is pulsed once by meson_gxl_usb_ctrl.c before it enables the PHYs;
 * this driver leaves the reset alone.
 *
 * Register layout from Linux drivers/phy/amlogic/phy-meson-gxl-usb2.c.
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

#include <dev/clk/clk.h>
#include <dev/regulator/regulator.h>
#include <dev/phy/phy_usb.h>

#include "phynode_if.h"

#define	U2P_R0				0x0
#define	 U2P_R0_DM_PULLDOWN		(1u << 5)
#define	 U2P_R0_DP_PULLDOWN		(1u << 6)
#define	 U2P_R0_ID_PULLUP		(1u << 13)
#define	 U2P_R0_POWER_ON_RESET		(1u << 22)

#define	RESET_COMPLETE_TIME		500	/* microseconds */

struct meson_usb2_phy_softc {
	device_t		dev;
	struct resource		*res;
	clk_t			clk;
	regulator_t		supply;	/* VBUS, optional */
	bool			supply_on;
};

static struct ofw_compat_data compat_data[] = {
	{ "amlogic,meson-gxl-usb2-phy",	1 },
	{ NULL,				0 }
};

static int meson_usb2_phy_enable(struct phynode *, bool);

static phynode_usb_method_t meson_usb2_phy_phynode_methods[] = {
	PHYNODEMETHOD(phynode_enable,	meson_usb2_phy_enable),

	PHYNODEMETHOD_END
};
DEFINE_CLASS_1(meson_usb2_phy_phynode, meson_usb2_phy_phynode_class,
    meson_usb2_phy_phynode_methods, sizeof(struct phynode_usb_sc),
    phynode_usb_class);

#define	RD4(sc, r)		bus_read_4((sc)->res, (r))
#define	WR4(sc, r, v)		bus_write_4((sc)->res, (r), (v))

static void
meson_usb2_phy_modify(struct meson_usb2_phy_softc *sc, uint32_t clr,
    uint32_t set)
{
	uint32_t val;

	val = RD4(sc, U2P_R0);
	val &= ~clr;
	val |= set;
	WR4(sc, U2P_R0, val);
}

static int
meson_usb2_phy_enable(struct phynode *phynode, bool enable)
{
	struct meson_usb2_phy_softc *sc;
	device_t dev;

	dev = phynode_get_device(phynode);
	sc = device_get_softc(dev);

	if (!enable) {
		/* Power off = hold in power-on reset. */
		meson_usb2_phy_modify(sc, 0, U2P_R0_POWER_ON_RESET);
		if (sc->supply_on && regulator_disable(sc->supply) == 0)
			sc->supply_on = false;
		return (0);
	}

	if (sc->supply != NULL && !sc->supply_on &&
	    regulator_enable(sc->supply) == 0)
		sc->supply_on = true;

	if (sc->clk != NULL)
		clk_enable(sc->clk);

	/* Out of power-on reset, host-mode line termination. */
	meson_usb2_phy_modify(sc, U2P_R0_POWER_ON_RESET,
	    U2P_R0_DM_PULLDOWN | U2P_R0_DP_PULLDOWN | U2P_R0_ID_PULLUP);

	/* Pulse the power-on reset so the new settings take effect. */
	meson_usb2_phy_modify(sc, 0, U2P_R0_POWER_ON_RESET);
	DELAY(RESET_COMPLETE_TIME);
	meson_usb2_phy_modify(sc, U2P_R0_POWER_ON_RESET, 0);
	DELAY(RESET_COMPLETE_TIME);

	if (bootverbose)
		device_printf(dev, "enabled in host mode, U2P_R0 = %#x\n",
		    RD4(sc, U2P_R0));

	return (0);
}

static int
meson_usb2_phy_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev))
		return (ENXIO);
	if (ofw_bus_search_compatible(dev, compat_data)->ocd_data == 0)
		return (ENXIO);

	device_set_desc(dev, "Amlogic GXL USB2 PHY");

	return (BUS_PROBE_DEFAULT);
}

static int
meson_usb2_phy_attach(device_t dev)
{
	struct meson_usb2_phy_softc *sc = device_get_softc(dev);
	struct phynode_init_def phy_init;
	struct phynode *phynode;
	phandle_t node = ofw_bus_get_node(dev);
	int rid = 0;

	sc->dev = dev;

	sc->res = bus_alloc_resource_any(dev, SYS_RES_MEMORY, &rid, RF_ACTIVE);
	if (sc->res == NULL) {
		device_printf(dev, "cannot map registers\n");
		return (ENXIO);
	}

	if (clk_get_by_ofw_name(dev, node, "phy", &sc->clk) != 0)
		sc->clk = NULL;

	/*
	 * VBUS supply (Le Potato: HDMI_5V, a GPIO regulator).  Optional:
	 * until GPIO works the firmware's setting stands.
	 */
	if (regulator_get_by_ofw_property(dev, node, "phy-supply",
	    &sc->supply) != 0)
		sc->supply = NULL;

	phy_init.id = 0;
	phy_init.ofw_node = node;
	phynode = phynode_create(dev, &meson_usb2_phy_phynode_class,
	    &phy_init);
	if (phynode == NULL || phynode_register(phynode) == NULL) {
		device_printf(dev, "cannot register PHY\n");
		bus_release_resource(dev, SYS_RES_MEMORY, rid, sc->res);
		return (ENXIO);
	}

	OF_device_register_xref(OF_xref_from_node(node), dev);

	return (0);
}

static device_method_t meson_usb2_phy_methods[] = {
	DEVMETHOD(device_probe,		meson_usb2_phy_probe),
	DEVMETHOD(device_attach,	meson_usb2_phy_attach),

	DEVMETHOD_END
};

static driver_t meson_usb2_phy_driver = {
	"meson_usb2_phy",
	meson_usb2_phy_methods,
	sizeof(struct meson_usb2_phy_softc),
};

/* Must be registered before the USB glue (default pass) asks for it. */
EARLY_DRIVER_MODULE(meson_usb2_phy, simplebus, meson_usb2_phy_driver, NULL,
    NULL, BUS_PASS_SUPPORTDEV + BUS_PASS_ORDER_MIDDLE);
