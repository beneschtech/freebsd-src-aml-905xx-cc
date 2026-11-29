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
 * Amlogic Meson GX glue for the Synopsys DesignWare Ethernet MAC (dwc).
 *
 * HOW GLUE DRIVERS WORK
 *
 * sys/dev/dwc/if_dwc.c drives the MAC itself; the same IP block appears in
 * Rockchip, Allwinner, Intel FPGA and Amlogic chips.  What differs is the
 * wiring around it.  A glue driver is a subclass of dwc (DEFINE_CLASS_1)
 * that overrides a few if_dwc_if methods; dwc_attach() calls them:
 *     IF_DWC_INIT     - SoC-specific setup before the MAC is reset
 *     IF_DWC_MII_CLK  - MDIO clock divider for the MAC's bus clock
 *
 * WHAT AMLOGIC NEEDS (in IF_DWC_INIT)
 *
 *  1. Power to the MAC's FIFO memories.  The DT says
 *     power-domains = <&pwrc PWRC_GXBB_ETHERNET_MEM_ID>; that "domain" is
 *     two bits in HHI_MEM_PD_REG0 (bits 3:2, 0 = powered).  There is no
 *     power-domain driver yet, so we clear the bits directly through the
 *     HHI syscon (the power controller's parent).
 *  2. PRG_ETH0, a glue register at the MAC node's second "reg" entry
 *     (0xc8834540): select RMII vs RGMII and start the TX/PHY reference
 *     clock generator.
 *
 * The internal PHY itself is powered up by meson_gxl_mdio_mux.c, which
 * attaches before us.
 *
 * Scope: RMII (internal PHY, as on Le Potato).  RGMII boards would also
 * need the RGMII TX clock (mpll2) configured; not supported yet.
 *
 * Register layout from Linux drivers/net/ethernet/stmicro/stmmac/
 * dwmac-meson8b.c and drivers/pmdomain/amlogic/meson-ee-pwrc.c.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/module.h>
#include <sys/rman.h>
#include <sys/socket.h>

#include <machine/bus.h>

#include <net/if.h>
#include <net/if_media.h>

#include <dev/mii/miivar.h>

#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/ofw/openfirm.h>

#include <dev/clk/clk.h>
#include <dev/hwreset/hwreset.h>
#include <dev/syscon/syscon.h>

#include <dev/dwc/if_dwcvar.h>
#include <dev/dwc/dwc1000_reg.h>

#include "if_dwc_if.h"
#include "syscon_if.h"

/* PRG_ETH0, relative to the MAC node's second reg entry */
#define	PRG_ETH0			0x0
#define	 PRG_ETH0_RGMII_MODE		(1u << 0)	/* 0 = RMII */
#define	 PRG_ETH0_INVERTED_RMII_CLK	(1u << 11)
#define	 PRG_ETH0_TX_AND_PHY_REF_CLK	(1u << 12)

/* HHI register (via the HHI syscon) holding memory power-down bits */
#define	HHI_MEM_PD_REG0			0x100
#define	 HHI_MEM_PD_ETH			(3u << 2)	/* bits 3:2, 0 = on */

static int
meson_dwc_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev))
		return (ENXIO);
	if (!ofw_bus_is_compatible(dev, "amlogic,meson-gxbb-dwmac"))
		return (ENXIO);

	device_set_desc(dev, "Amlogic Meson Gigabit Ethernet Controller");

	/*
	 * The node is also compatible with "snps,dwmac", which the generic
	 * dwc driver claims at BUS_PROBE_DEFAULT.  Bid higher so we win.
	 */
	return (BUS_PROBE_VENDOR);
}

/*
 * Power up the Ethernet memories.  power-domains = <&pwrc N>: the pwrc node
 * is a child of the HHI system controller, whose syscon gives us register
 * access.  Best effort: if anything is missing, assume firmware did it.
 */
static void
meson_dwc_power_on_mem(device_t dev)
{
	struct syscon *syscon;
	phandle_t node, pwrc, hhi;
	pcell_t cells[2];
	uint32_t before;

	node = ofw_bus_get_node(dev);
	if (OF_getencprop(node, "power-domains", cells, sizeof(cells)) <= 0) {
		device_printf(dev, "no power-domains property\n");
		return;
	}
	pwrc = OF_node_from_xref(cells[0]);
	hhi = OF_parent(pwrc);
	if (pwrc == 0 || hhi == 0 ||
	    syscon_get_by_ofw_node(dev, hhi, &syscon) != 0) {
		device_printf(dev, "cannot reach HHI syscon; assuming the "
		    "Ethernet memories are already powered\n");
		return;
	}

	before = SYSCON_READ_4(syscon, HHI_MEM_PD_REG0);
	SYSCON_MODIFY_4(syscon, HHI_MEM_PD_REG0, HHI_MEM_PD_ETH, 0);
	if (bootverbose || (before & HHI_MEM_PD_ETH) != 0)
		device_printf(dev, "Ethernet memory power: %s\n",
		    (before & HHI_MEM_PD_ETH) != 0 ? "was off, enabled" :
		    "already on");
}

static int
meson_dwc_init(device_t dev)
{
	struct dwc_softc *sc = device_get_softc(dev);
	struct resource *prg;
	uint32_t val;
	int rid;

	meson_dwc_power_on_mem(dev);

	switch (sc->phy_mode) {
	case MII_CONTYPE_RMII:
		break;
	default:
		device_printf(dev, "unsupported phy-mode %d (only RMII so "
		    "far)\n", sc->phy_mode);
		return (ENXIO);
	}

	/* The glue register is the second "reg" entry; dwc maps only the
	 * first, so map it here just for setup. */
	rid = 1;
	prg = bus_alloc_resource_any(dev, SYS_RES_MEMORY, &rid, RF_ACTIVE);
	if (prg == NULL) {
		device_printf(dev, "cannot map PRG_ETH0\n");
		return (ENXIO);
	}

	val = bus_read_4(prg, PRG_ETH0);
	val &= ~PRG_ETH0_RGMII_MODE;		/* RMII */
	val |= PRG_ETH0_INVERTED_RMII_CLK;	/* derive 25/2.5 MHz tx/rx */
	val |= PRG_ETH0_TX_AND_PHY_REF_CLK;	/* start the clock generator */
	bus_write_4(prg, PRG_ETH0, val);
	if (bootverbose)
		device_printf(dev, "PRG_ETH0 = %#x\n", val);

	bus_release_resource(dev, SYS_RES_MEMORY, rid, prg);

	return (0);
}

static int
meson_dwc_mii_clk(device_t dev)
{

	/* MAC bus clock is clk81, 166.67 MHz: MDC = 166.67 / 102 = 1.6 MHz */
	return (GMAC_MII_CLK_150_250M_DIV102);
}

static device_method_t meson_dwc_methods[] = {
	DEVMETHOD(device_probe,		meson_dwc_probe),

	DEVMETHOD(if_dwc_init,		meson_dwc_init),
	DEVMETHOD(if_dwc_mii_clk,	meson_dwc_mii_clk),

	DEVMETHOD_END
};

extern driver_t dwc_driver;

DEFINE_CLASS_1(dwc, meson_dwc_driver, meson_dwc_methods,
    sizeof(struct dwc_softc), dwc_driver);
DRIVER_MODULE(meson_dwc, simplebus, meson_dwc_driver, 0, 0);
MODULE_DEPEND(meson_dwc, dwc, 1, 1, 1);
