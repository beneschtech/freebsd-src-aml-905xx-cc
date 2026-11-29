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
 * Amlogic Meson GX reset controller.
 *
 * WHAT IT DOES
 *
 * Every hardware block can be held "in reset": frozen in its power-on
 * state.  A block only runs once its reset is released ("deasserted").
 * Drivers ask for a reset by name from their DT node, e.g. the Ethernet
 * node says  resets = <&reset 11>;  reset-names = "stmmaceth";
 * and if_dwc.c calls hwreset_get_by_ofw_name(dev, 0, "stmmaceth", ...)
 * then hwreset_deassert().  This driver answers those calls.
 *
 * THE HARDWARE (your boot log: reset-controller@4404, mem 0x4404-0x449f)
 *
 * Reset ids are numbered 0..255 and packed 32 per 32-bit register
 * ("bank"): id 11 is bank 0 bit 11, id 37 is bank 1 bit 5, and so on.
 * There are two sets of 8 bank registers:
 *
 *   offset 0x00 + bank*4   "pulse" registers: writing a 1 resets the
 *                          block briefly and releases it again by itself.
 *   offset 0x7c + bank*4   "level" registers: hold a block in reset for as
 *                          long as you like.  ACTIVE LOW:
 *                              bit = 0  ->  block held in reset
 *                              bit = 1  ->  block running
 *
 * FreeBSD's hwreset interface wants "assert" (hold in reset) and
 * "deassert" (release), so we use the level registers.
 *
 * Offsets are relative to the start of our register window, which newbus
 * maps for us from the DT "reg" property.
 *
 * Register layout from Linux drivers/reset/amlogic/reset-meson.c
 * (meson8b_param, which GXBB/GXL use).
 *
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

#include <dev/hwreset/hwreset.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>

#include "hwreset_if.h"

#define	MESON_RESET_NBANKS	8	/* 8 registers x 32 bits = 256 ids */
#define	MESON_RESET_PULSE_BASE	0x00	/* not used yet */
#define	MESON_RESET_LEVEL_BASE	0x7c

struct meson_reset_softc {
  device_t		dev;
  struct resource		*res;	/* our register window */
  struct mtx		mtx;	/* read-modify-write of level regs */
};

static int
meson_reset_probe(device_t dev)
{

  if (!ofw_bus_status_okay(dev))
    return (ENXIO);

  /*
  * The compatible string this reset controller driver handles
  */
  if (!ofw_bus_is_compatible(dev, "amlogic,meson-gxbb-reset"))
    return (ENXIO);

  device_set_desc(dev, "Amlogic Meson reset controller");

  return (BUS_PROBE_DEFAULT);
}

static int
meson_reset_attach(device_t dev)
{
  struct meson_reset_softc *sc = device_get_softc(dev);
  int rid = 0;

  sc->dev = dev;

  /* Map the registers listed in our DT "reg" property. */
  sc->res = bus_alloc_resource_any(dev, SYS_RES_MEMORY, &rid, RF_ACTIVE);
  if (sc->res == NULL) {
    device_printf(dev, "cannot map registers\n");
    return (ENXIO);
  }

  mtx_init(&sc->mtx, device_get_nameunit(dev), NULL, MTX_DEF);
  hwreset_register_ofw_provider(dev);
  return (0);
}

/* Turn a reset id into (register offset within a bank set, bit mask). */
static void
meson_reset_locate(intptr_t id, bus_size_t *offset, uint32_t *mask)
{
  *offset = (id/32) * 4;
  *mask = 1u << (id % 32);
}

/* hwreset_assert: reset == true means "hold in reset", false "release". */
static int
meson_reset_assert(device_t dev, intptr_t id, bool reset)
{
  struct meson_reset_softc *sc = device_get_softc(dev);
  bus_size_t offset;
  uint32_t mask, val;

  if (id < 0 || id >= MESON_RESET_NBANKS * 32)
    return (EINVAL);

  meson_reset_locate(id, &offset, &mask);
  offset += MESON_RESET_LEVEL_BASE;

  mtx_lock(&sc->mtx);
  val = bus_read_4(sc->res, offset);

  /*
  * Level registers are ACTIVE LOW (see the comment at the top).
  * To hold in reset you clear the bit; to release it you set it.
  *   clear a bit:  val &= ~mask;
  *   set a bit:    val |= mask;
  */
   if (reset) 
  {
    val &= ~mask;
  } else {
    val |= mask;
  }
  bus_write_4(sc->res, offset, val);
  mtx_unlock(&sc->mtx);

  return (0);
}

/* hwreset_is_asserted: report whether `id` is currently held in reset. */
static int
meson_reset_is_asserted(device_t dev, intptr_t id, bool *reset)
{
  struct meson_reset_softc *sc = device_get_softc(dev);
  bus_size_t offset;
  uint32_t mask,val;

  if (id < 0 || id >= MESON_RESET_NBANKS * 32)
    return (EINVAL);

  meson_reset_locate(id, &offset, &mask);
  offset += MESON_RESET_LEVEL_BASE;

  /*
  * Set *reset to true if the block is held in reset.
  * read the register with bus_read_4(sc->res, offset), test the
  * bit with  & mask , and remember: active low.
  */
  // Bail if nullptr 
  if (!reset)
    return EINVAL;

  val = bus_read_4(sc->res,offset); 
  if (val & mask) 
  {
    *reset = false;	
  } else {
    *reset = true;
  }

  return (0);
}

static device_method_t meson_reset_methods[] = {
  /* Device interface */
  DEVMETHOD(device_probe,		meson_reset_probe),
  DEVMETHOD(device_attach,	meson_reset_attach),

  /* Reset interface */
  DEVMETHOD(hwreset_assert,	meson_reset_assert),
  DEVMETHOD(hwreset_is_asserted,	meson_reset_is_asserted),

  DEVMETHOD_END
};

static driver_t meson_reset_driver = {
  "meson_reset",
  meson_reset_methods,
  sizeof(struct meson_reset_softc),
};

/*
 * Attach early, alongside the clock controller, so resets exist before
 * the Ethernet and MMC drivers ask for them.
 */
EARLY_DRIVER_MODULE(meson_reset, simplebus, meson_reset_driver, NULL, NULL,
    BUS_PASS_TIMER + BUS_PASS_ORDER_MIDDLE);
