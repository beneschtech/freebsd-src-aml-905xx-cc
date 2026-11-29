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
 * Amlogic Meson GXL internal 10/100 Ethernet PHY.
 *
 * The PHY's ID is programmable (meson_gxl_mdio_mux.c sets it) and the
 * vendor value, 0181:4400, collides with the Quality Semiconductor QS6612,
 * so without this driver qsphy(4) claims it.  This PHY needs two things a
 * generic driver doesn't do:
 *
 *  1. Program its fractional PLL after reset.  These registers live in a
 *     hidden "BIST" bank reached through test-mode registers 20/21/23.
 *  2. Work around an autonegotiation bug: the PHY sometimes reports
 *     autoneg complete while the link-partner ability register holds
 *     garbage.  A magic bit in the WOL bank (reg 12, bit 12) tells us
 *     whether the result is real; if not, restart autoneg.
 *
 * Register layout and values from Linux drivers/net/phy/meson-gxl.c.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <sys/socket.h>
#include <sys/errno.h>
#include <sys/module.h>
#include <sys/bus.h>

#include <net/if.h>
#include <net/if_media.h>

#include <dev/mii/mii.h>
#include <dev/mii/miivar.h>

#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>

#include "miibus_if.h"

#define	MESON_GXL_PHY_ID1	0x0181
#define	MESON_GXL_PHY_ID2	0x4400

/* Test-mode access to the hidden register banks */
#define	TSTCNTL			20
#define	 TSTCNTL_READ		(1u << 15)
#define	 TSTCNTL_WRITE		(1u << 14)
#define	 TSTCNTL_BANK(b)	(((b) & 0x3) << 11)
#define	 TSTCNTL_TEST_MODE	(1u << 10)
#define	 TSTCNTL_RADDR(r)	(((r) & 0x1f) << 5)
#define	 TSTCNTL_WADDR(r)	((r) & 0x1f)
#define	TSTREAD1		21
#define	TSTWRITE		23

#define	BANK_WOL		1
#define	BANK_BIST		3

#define	WOL_LPI_STATUS		0x0c
#define	 LPI_STATUS_RSV12	(1u << 12)	/* autoneg result is valid */

#define	BIST_FR_PLL_CONTROL	0x1b
#define	BIST_FR_PLL_DIV0	0x1c
#define	BIST_FR_PLL_DIV1	0x1d

static int	meson_gxlphy_probe(device_t);
static int	meson_gxlphy_attach(device_t);
static int	meson_gxlphy_service(struct mii_softc *, struct mii_data *, int);
static void	meson_gxlphy_reset(struct mii_softc *);

static device_method_t meson_gxlphy_methods[] = {
	DEVMETHOD(device_probe,		meson_gxlphy_probe),
	DEVMETHOD(device_attach,	meson_gxlphy_attach),
	DEVMETHOD(device_detach,	mii_phy_detach),
	DEVMETHOD(device_shutdown,	bus_generic_shutdown),
	DEVMETHOD_END
};

static driver_t meson_gxlphy_driver = {
	"meson_gxlphy",
	meson_gxlphy_methods,
	sizeof(struct mii_softc)
};

DRIVER_MODULE(meson_gxlphy, miibus, meson_gxlphy_driver, 0, 0);

static const struct mii_phy_funcs meson_gxlphy_funcs = {
	meson_gxlphy_service,
	ukphy_status,		/* standard registers are enough for status */
	meson_gxlphy_reset
};

/* Unlock the hidden banks: toggle TEST_MODE twice (vendor sequence). */
static void
meson_gxlphy_open_banks(struct mii_softc *sc)
{

	PHY_WRITE(sc, TSTCNTL, 0);
	PHY_WRITE(sc, TSTCNTL, TSTCNTL_TEST_MODE);
	PHY_WRITE(sc, TSTCNTL, 0);
	PHY_WRITE(sc, TSTCNTL, TSTCNTL_TEST_MODE);
}

static void
meson_gxlphy_close_banks(struct mii_softc *sc)
{

	PHY_WRITE(sc, TSTCNTL, 0);
}

static int
meson_gxlphy_bank_read(struct mii_softc *sc, int bank, int reg)
{
	int val;

	meson_gxlphy_open_banks(sc);
	PHY_WRITE(sc, TSTCNTL, TSTCNTL_READ | TSTCNTL_BANK(bank) |
	    TSTCNTL_TEST_MODE | TSTCNTL_RADDR(reg));
	val = PHY_READ(sc, TSTREAD1);
	meson_gxlphy_close_banks(sc);

	return (val);
}

static void
meson_gxlphy_bank_write(struct mii_softc *sc, int bank, int reg, int val)
{

	meson_gxlphy_open_banks(sc);
	PHY_WRITE(sc, TSTWRITE, val);
	PHY_WRITE(sc, TSTCNTL, TSTCNTL_WRITE | TSTCNTL_BANK(bank) |
	    TSTCNTL_TEST_MODE | TSTCNTL_WADDR(reg));
	meson_gxlphy_close_banks(sc);
}

static int
meson_gxlphy_probe(device_t dev)
{
	struct mii_attach_args *ma = device_get_ivars(dev);
	device_t mac;

	if (ma->mii_id1 != MESON_GXL_PHY_ID1 ||
	    ma->mii_id2 != MESON_GXL_PHY_ID2)
		return (ENXIO);

	/*
	 * Same ID as a real QS6612: only claim it when the MAC above us
	 * (miibus -> dwc) is an Amlogic one.
	 */
	mac = device_get_parent(device_get_parent(dev));
	if (mac == NULL || ofw_bus_get_node(mac) <= 0 ||
	    !ofw_bus_is_compatible(mac, "amlogic,meson-gxbb-dwmac"))
		return (ENXIO);

	device_set_desc(dev, "Amlogic Meson GXL internal 10/100 PHY");

	/* Beat qsphy(4), which probes at BUS_PROBE_DEFAULT. */
	return (BUS_PROBE_VENDOR);
}

static int
meson_gxlphy_attach(device_t dev)
{
	struct mii_softc *sc = device_get_softc(dev);

	mii_phy_dev_attach(dev, MIIF_NOMANPAUSE, &meson_gxlphy_funcs, 1);
	sc->mii_anegticks = MII_ANEGTICKS;	/* 10/100 only */

	return (0);
}

static void
meson_gxlphy_reset(struct mii_softc *sc)
{

	mii_phy_reset(sc);

	/* Fractional PLL setup (vendor values). */
	meson_gxlphy_bank_write(sc, BANK_BIST, BIST_FR_PLL_CONTROL, 0x5);
	meson_gxlphy_bank_write(sc, BANK_BIST, BIST_FR_PLL_DIV1, 0x029a);
	meson_gxlphy_bank_write(sc, BANK_BIST, BIST_FR_PLL_DIV0, 0xaaaa);
}

/*
 * If autoneg claims to be done but the result is bogus, restart it.
 * Returns true if a restart was issued.
 */
static bool
meson_gxlphy_check_aneg(struct mii_softc *sc)
{
	int bmsr, wol, lpa, aner;

	bmsr = PHY_READ(sc, MII_BMSR) | PHY_READ(sc, MII_BMSR);
	if ((bmsr & BMSR_ACOMP) == 0)
		return (false);

	wol = meson_gxlphy_bank_read(sc, BANK_WOL, WOL_LPI_STATUS);
	lpa = PHY_READ(sc, MII_ANLPAR);
	aner = PHY_READ(sc, MII_ANER);

	if ((wol & LPI_STATUS_RSV12) == 0 ||
	    ((aner & ANER_LPAN) != 0 && (lpa & ANLPAR_ACK) == 0)) {
		if (bootverbose)
			device_printf(sc->mii_dev,
			    "PHY %d: bad autoneg result, restarting\n",
			    sc->mii_phy);
		mii_phy_auto(sc);
		return (true);
	}

	return (false);
}

static int
meson_gxlphy_service(struct mii_softc *sc, struct mii_data *mii, int cmd)
{
	struct ifmedia_entry *ife = mii->mii_media.ifm_cur;

	switch (cmd) {
	case MII_POLLSTAT:
		break;

	case MII_MEDIACHG:
		mii_phy_setmedia(sc);
		break;

	case MII_TICK:
		if (IFM_SUBTYPE(ife->ifm_media) == IFM_AUTO &&
		    meson_gxlphy_check_aneg(sc))
			return (0);
		if (mii_phy_tick(sc) == EJUSTRETURN)
			return (0);
		break;
	}

	PHY_STATUS(sc);
	mii_phy_update(sc, cmd);

	return (0);
}
