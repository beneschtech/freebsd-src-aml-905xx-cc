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
 * Amlogic Meson GXL/GXM USB control glue, "amlogic,meson-gxl-usb-ctrl".
 *
 * The DT node wraps two USB controllers:
 *     usb@c9000000  "snps,dwc3"  host controller (xHCI), all ports
 *     usb@c9100000  "snps,dwc2"  device-only (gadget) controller
 * plus two USB2 PHYs referenced by phandle.  Like aw_dwc3.c this driver is
 * a simplebus subclass: it does the SoC setup, then attaches the child
 * controllers, which FreeBSD's existing dwc3 driver handles.
 *
 * Host-only setup (from Linux drivers/usb/dwc3/dwc3-meson-g12a.c, GXL path
 * with the OTG dance removed, since Le Potato's ports are host-only):
 *   1. clocks "usb_ctrl" and "ddr" on, pulse the shared USB reset
 *   2. enable both PHYs in host mode (meson_gxl_usb2_phy.c)
 *   3. glue registers: frame-length adjust, ID detection, connect the
 *      OTG PHY's port to the host controller, keep the device side idle
 *   4. attach the dwc3 child (the dwc2 device controller is skipped)
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/module.h>
#include <sys/rman.h>
#include <sys/sbuf.h>
#include <sys/sysctl.h>

#include <machine/bus.h>

#include <dev/fdt/simplebus.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>

#include <dev/clk/clk.h>
#include <dev/hwreset/hwreset.h>
#include <dev/phy/phy_usb.h>

#define	USB_R0				0x00
#define	 USB_R0_U2D_ACT			(1u << 31)
#define	USB_R1				0x04
#define	 USB_R1_U2_PORT_DISABLE_MASK	(0x3u << 12)
#define	 USB_R1_FLADJ_30MHZ_SHIFT	19
#define	 USB_R1_FLADJ_30MHZ_MASK	(0x3fu << USB_R1_FLADJ_30MHZ_SHIFT)
#define	USB_R4				0x10
#define	 USB_R4_P21_SLEEP_M0		(1u << 1)
#define	USB_R5				0x14
#define	 USB_R5_ID_DIG_EN_0		(1u << 4)
#define	 USB_R5_ID_DIG_EN_1		(1u << 5)
#define	 USB_R5_ID_DIG_TH_SHIFT		8
#define	 USB_R5_ID_DIG_TH_MASK		(0xffu << USB_R5_ID_DIG_TH_SHIFT)

static const char *meson_usb_phy_names[] = { "usb2-phy0", "usb2-phy1" };

struct meson_usb_ctrl_softc {
	struct simplebus_softc	sc;	/* must be first */
	device_t		dev;
	struct resource		*res;
	phy_t			phys[nitems(meson_usb_phy_names)];
};

static struct ofw_compat_data compat_data[] = {
	{ "amlogic,meson-gxl-usb-ctrl",	1 },
	{ "amlogic,meson-gxm-usb-ctrl",	1 },
	{ NULL,				0 }
};

static void
meson_usb_ctrl_modify(struct meson_usb_ctrl_softc *sc, bus_size_t reg,
    uint32_t clr, uint32_t set)
{
	uint32_t val;

	val = bus_read_4(sc->res, reg);
	val &= ~clr;
	val |= set;
	bus_write_4(sc->res, reg, val);
}

/*
 * Debug: dump the USB PHY, glue and dwc3 global registers by physical
 * address (same list as the Linux comparison dump), so the two setups can
 * be diffed.  sysctl dev.meson_usb_ctrl.0.regs
 */
static const bus_addr_t meson_usb_dbg_regs[] = {
	0xd0078000, 0xd0078004, 0xd0078008, 0xd007800c,	/* PHY0 U2P_R0..R3 */
	0xd0078020, 0xd0078024, 0xd0078028, 0xd007802c,	/* PHY1 U2P_R0..R3 */
	0xd0078080, 0xd0078084, 0xd0078088, 0xd007808c,	/* glue USB_R0..R5 */
	0xd0078090, 0xd0078094,
	0xc900c100, 0xc900c104, 0xc900c108, 0xc900c10c,	/* GSBUSCFG0/1, GTX/GRXTHRCFG */
	0xc900c110, 0xc900c11c, 0xc900c120, 0xc900c12c,	/* GCTL, GUCTL1, GSNPSID, GUCTL */
	0xc900c200, 0xc900c630,				/* GUSB2PHYCFG0, GFLADJ */
};

static int
meson_usb_ctrl_regs_sysctl(SYSCTL_HANDLER_ARGS)
{
	struct meson_usb_ctrl_softc *sc = arg1;
	bus_space_tag_t bst = rman_get_bustag(sc->res);
	bus_space_handle_t bsh;
	struct sbuf *sb;
	bus_addr_t pa;
	int error, i;

	error = sysctl_wire_old_buffer(req, 0);
	if (error != 0)
		return (error);
	sb = sbuf_new_for_sysctl(NULL, NULL, 1024, req);
	for (i = 0; i < nitems(meson_usb_dbg_regs); i++) {
		pa = meson_usb_dbg_regs[i];
		if (bus_space_map(bst, pa & ~(bus_addr_t)PAGE_MASK, PAGE_SIZE,
		    0, &bsh) != 0) {
			sbuf_printf(sb, "\n%#010jx (map failed)", (uintmax_t)pa);
			continue;
		}
		sbuf_printf(sb, "\n%#010jx %#010x", (uintmax_t)pa,
		    bus_space_read_4(bst, bsh, pa & PAGE_MASK));
		bus_space_unmap(bst, bsh, PAGE_SIZE);
	}
	error = sbuf_finish(sb);
	sbuf_delete(sb);
	return (error);
}

static int
meson_usb_ctrl_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev))
		return (ENXIO);
	if (ofw_bus_search_compatible(dev, compat_data)->ocd_data == 0)
		return (ENXIO);

	device_set_desc(dev, "Amlogic GXL USB control");

	return (BUS_PROBE_DEFAULT);
}

static void
meson_usb_ctrl_clocks(device_t dev, phandle_t node)
{
	static const char *names[] = { "usb_ctrl", "ddr" };
	clk_t clk;
	int i;

	for (i = 0; i < nitems(names); i++) {
		if (clk_get_by_ofw_name(dev, node, names[i], &clk) != 0) {
			device_printf(dev, "no \"%s\" clock\n", names[i]);
			continue;
		}
		if (clk_enable(clk) != 0)
			device_printf(dev, "cannot enable \"%s\" clock\n",
			    names[i]);
	}
}

static int
meson_usb_ctrl_attach(device_t dev)
{
	struct meson_usb_ctrl_softc *sc = device_get_softc(dev);
	phandle_t node = ofw_bus_get_node(dev);
	phandle_t child;
	device_t cdev;
	hwreset_t rst;
	int i, rid;

	sc->dev = dev;

	rid = 0;
	sc->res = bus_alloc_resource_any(dev, SYS_RES_MEMORY, &rid, RF_ACTIVE);
	if (sc->res == NULL) {
		device_printf(dev, "cannot map registers\n");
		return (ENXIO);
	}

	/* 1. Clocks on, pulse the shared reset (also resets the PHYs). */
	meson_usb_ctrl_clocks(dev, node);
	if (hwreset_get_by_ofw_idx(dev, node, 0, &rst) == 0) {
		hwreset_assert(rst);
		DELAY(10);
		hwreset_deassert(rst);
		DELAY(10);
	} else
		device_printf(dev, "no reset, relying on firmware\n");

	/* 2. Both PHYs in host mode. */
	for (i = 0; i < nitems(meson_usb_phy_names); i++) {
		if (phy_get_by_ofw_name(dev, node,
		    __DECONST(char *, meson_usb_phy_names[i]),
		    &sc->phys[i]) != 0) {
			device_printf(dev, "no %s\n", meson_usb_phy_names[i]);
			sc->phys[i] = NULL;
			continue;
		}
		if (phy_enable(sc->phys[i]) != 0)
			device_printf(dev, "cannot enable %s\n",
			    meson_usb_phy_names[i]);
	}

	/* 3. Glue registers for host-only operation. */
	meson_usb_ctrl_modify(sc, USB_R1, USB_R1_FLADJ_30MHZ_MASK,
	    0x20u << USB_R1_FLADJ_30MHZ_SHIFT);
	meson_usb_ctrl_modify(sc, USB_R5, USB_R5_ID_DIG_TH_MASK,
	    USB_R5_ID_DIG_EN_0 | USB_R5_ID_DIG_EN_1 |
	    (0xffu << USB_R5_ID_DIG_TH_SHIFT));
	/* Both PHY ports belong to the host controller. */
	meson_usb_ctrl_modify(sc, USB_R1, USB_R1_U2_PORT_DISABLE_MASK, 0);
	/* Device side inactive, PHY 0 not asleep. */
	meson_usb_ctrl_modify(sc, USB_R0, USB_R0_U2D_ACT, 0);
	meson_usb_ctrl_modify(sc, USB_R4, USB_R4_P21_SLEEP_M0, 0);

	if (bootverbose)
		device_printf(dev, "R0 %#x R1 %#x R4 %#x R5 %#x\n",
		    bus_read_4(sc->res, USB_R0), bus_read_4(sc->res, USB_R1),
		    bus_read_4(sc->res, USB_R4), bus_read_4(sc->res, USB_R5));

	SYSCTL_ADD_PROC(device_get_sysctl_ctx(dev),
	    SYSCTL_CHILDREN(device_get_sysctl_tree(dev)), OID_AUTO, "regs",
	    CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_MPSAFE, sc, 0,
	    meson_usb_ctrl_regs_sysctl, "A",
	    "debug: USB PHY, glue and dwc3 register dump");

	/* 4. Attach the host controller child; skip the device-only one. */
	simplebus_init(dev, node);
	if (simplebus_fill_ranges(node, &sc->sc) < 0) {
		device_printf(dev, "cannot parse ranges\n");
		return (ENXIO);
	}

	for (child = OF_child(node); child > 0; child = OF_peer(child)) {
		if (ofw_bus_node_is_compatible(child, "snps,dwc2"))
			continue;
		cdev = simplebus_add_device(dev, child, 0, NULL, -1, NULL);
		if (cdev != NULL)
			device_probe_and_attach(cdev);
	}

	bus_attach_children(dev);

	return (0);
}

static device_method_t meson_usb_ctrl_methods[] = {
	DEVMETHOD(device_probe,		meson_usb_ctrl_probe),
	DEVMETHOD(device_attach,	meson_usb_ctrl_attach),

	DEVMETHOD_END
};

DEFINE_CLASS_1(meson_usb_ctrl, meson_usb_ctrl_driver, meson_usb_ctrl_methods,
    sizeof(struct meson_usb_ctrl_softc), simplebus_driver);
DRIVER_MODULE(meson_usb_ctrl, simplebus, meson_usb_ctrl_driver, 0, 0);
