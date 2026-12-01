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
 * Amlogic Meson GX (S905/S905X/S912) SD/eMMC host controller.
 *
 * Hardware reference: Linux drivers/mmc/host/meson-gx-mmc.c and OpenBSD
 * sys/dev/fdt/amlmmc.c.  FreeBSD structure follows arm/allwinner/aw_mmc.c.
 *
 * How a FreeBSD MMC host ("bridge") driver fits together:
 *
 *   simplebus --> meson_gx_mmc (this file) --> mmc (bus) --> mmcsd (disk)
 *
 *   - newbus calls probe/attach when it finds a DT node whose compatible
 *     string matches.  attach maps registers, hooks the interrupt and adds
 *     an "mmc" child once a card is present.
 *   - The mmc bus driver (dev/mmc/mmc.c) runs the SD/MMC protocol.  It talks
 *     to us only through the mmcbr_* methods and "ivars":
 *       * it writes ios settings (clock, bus width, power) into our
 *         struct mmc_host via bus_write_ivar, then calls mmcbr_update_ios
 *         so we push them to the hardware;
 *       * it calls mmcbr_request with one command (plus an optional stop
 *         command) and sleeps until we call req->done(req).
 *   - mmcsd sits on top and turns block I/O into READ/WRITE_MULTIPLE
 *     requests no larger than MMCBR_IVAR_MAX_DATA sectors.
 *
 * Bring-up simplifications (see XXX comments):
 *   - Clocks, resets and pinctrl are used when a provider exists, but are
 *     optional: until the Meson clock/pinctrl drivers exist we rely on the
 *     state U-Boot left behind (core clock gate on, pins muxed, clkin0
 *     at 24 MHz, clkin1 = fclk_div2 = 1 GHz).
 *   - Card detect needs GPIO; without it the card is assumed present.
 *   - Data goes through one physically contiguous bounce buffer instead of
 *     the descriptor chain engine.  Simple and fast enough for now.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/module.h>
#include <sys/mutex.h>
#include <sys/resource.h>
#include <sys/rman.h>
#include <sys/sysctl.h>
#include <sys/taskqueue.h>

#include <machine/bus.h>

#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>

#include <dev/mmc/bridge.h>
#include <dev/mmc/mmcbrvar.h>
#include <dev/mmc/mmcreg.h>
#include <dev/mmc/mmc_fdt_helpers.h>

#include <dev/clk/clk.h>
#include <dev/hwreset/hwreset.h>
#include <dev/regulator/regulator.h>

#include "mmcbr_if.h"
#include "mmc_pwrseq_if.h"

/* Registers */
#define	SD_EMMC_CLOCK		0x00
#define	 CLK_DIV_MASK		0x3f
#define	 CLK_DIV_MAX		63
#define	 CLK_SRC_SHIFT		6
#define	 CLK_SRC_XTAL		(0u << CLK_SRC_SHIFT)	/* clkin0, 24 MHz */
#define	 CLK_SRC_FCLK		(1u << CLK_SRC_SHIFT)	/* clkin1, 1 GHz */
#define	 CLK_CORE_PHASE_SHIFT	8
#define	 CLK_TX_PHASE_SHIFT	10
#define	 CLK_RX_PHASE_SHIFT	12
#define	 CLK_PHASE_0		0
#define	 CLK_PHASE_180		2
#define	 CLK_V2_ALWAYS_ON	(1u << 24)	/* GX ("v2") layout */
#define	SD_EMMC_DELAY		0x04
#define	SD_EMMC_ADJUST		0x08
#define	SD_EMMC_START		0x40
#define	 START_DESC_BUSY	(1u << 1)
#define	SD_EMMC_CFG		0x44
#define	 CFG_BUS_WIDTH_MASK	0x3
#define	 CFG_BUS_WIDTH_1	0x0
#define	 CFG_BUS_WIDTH_4	0x1
#define	 CFG_BUS_WIDTH_8	0x2
#define	 CFG_DDR		(1u << 2)
#define	 CFG_BLK_LEN_SHIFT	4
#define	 CFG_BLK_LEN_MASK	(0xfu << CFG_BLK_LEN_SHIFT)
#define	 CFG_RESP_TIMEOUT_SHIFT	8
#define	 CFG_RC_CC_SHIFT	12
#define	 CFG_STOP_CLOCK		(1u << 22)
#define	 CFG_ERR_ABORT		(1u << 27)
#define	SD_EMMC_STATUS		0x48
#define	 STATUS_RXD_ERR_MASK	0xff
#define	 STATUS_TXD_ERR		(1u << 8)
#define	 STATUS_DESC_ERR	(1u << 9)
#define	 STATUS_RESP_ERR	(1u << 10)
#define	 STATUS_CRC_ERR		(STATUS_RXD_ERR_MASK | STATUS_TXD_ERR | \
				 STATUS_DESC_ERR | STATUS_RESP_ERR)
#define	 STATUS_RESP_TIMEOUT	(1u << 11)
#define	 STATUS_DESC_TIMEOUT	(1u << 12)
#define	 STATUS_TIMEOUTS	(STATUS_RESP_TIMEOUT | STATUS_DESC_TIMEOUT)
#define	 STATUS_END_OF_CHAIN	(1u << 13)
#define	 STATUS_IRQ_MASK	(STATUS_CRC_ERR | STATUS_TIMEOUTS | \
				 STATUS_END_OF_CHAIN)
#define	 STATUS_DESC_BUSY	(1u << 30)
#define	 STATUS_BUSY		(1u << 31)
#define	SD_EMMC_IRQ_EN		0x4c
#define	SD_EMMC_CMD_CFG		0x50
#define	 CMD_CFG_LENGTH_MASK	0x1ff
#define	 CMD_CFG_BLOCK_MODE	(1u << 9)
#define	 CMD_CFG_R1B		(1u << 10)
#define	 CMD_CFG_END_OF_CHAIN	(1u << 11)
#define	 CMD_CFG_TIMEOUT_SHIFT	12		/* log2(milliseconds) */
#define	 CMD_CFG_NO_RESP	(1u << 16)
#define	 CMD_CFG_DATA_IO	(1u << 18)
#define	 CMD_CFG_DATA_WR	(1u << 19)
#define	 CMD_CFG_RESP_NOCRC	(1u << 20)
#define	 CMD_CFG_RESP_128	(1u << 21)
#define	 CMD_CFG_RESP_NUM	(1u << 22)
#define	 CMD_CFG_CMD_INDEX_SHIFT 24
#define	 CMD_CFG_OWNER		(1u << 31)
#define	SD_EMMC_CMD_ARG		0x54
#define	SD_EMMC_CMD_DAT		0x58
#define	SD_EMMC_CMD_RSP		0x5c
#define	SD_EMMC_CMD_RSP1	0x60
#define	SD_EMMC_CMD_RSP2	0x64
#define	SD_EMMC_CMD_RSP3	0x68

#define	MESON_MMC_XTAL_HZ	24000000	/* clkin0, set by U-Boot/DT */
#define	MESON_MMC_FCLK_HZ	1000000000	/* clkin1, fclk_div2 */
#define	MESON_MMC_BOUNCE_SIZE	(128 * 1024)	/* 256 sectors per request */
#define	MESON_MMC_TIMEOUT_DATA	12		/* 2^12 = 4096 ms */
#define	MESON_MMC_TIMEOUT_CMD	10		/* 2^10 = 1024 ms */

struct meson_mmc_softc {
	device_t		dev;
	device_t		child;		/* the "mmc" bus */
	struct resource		*res[2];	/* registers, interrupt */
	void			*intrhand;
	struct mtx		mtx;
	struct callout		timeout_c;
	int			timeout_sec;
	int			debug;

	struct mmc_host		host;		/* ivars live here */
	struct mmc_helper	helper;		/* DT props, cd/wp, regulators */
	int			bus_busy;
	bool			vmmc_on;
	bool			vqmmc_on;
	uint32_t		req_clock;	/* last requested, for caching */
	bool			req_ddr;
	uint32_t		cur_clock;	/* actually generated */

	/* Request in progress. */
	struct mmc_request	*req;
	struct mmc_command	*cmd;		/* req->cmd or req->stop */

	/* Bounce buffer. */
	bus_dma_tag_t		dma_tag;
	bus_dmamap_t		dma_map;
	void			*dma_buf;
	bus_addr_t		dma_phys;

	uint32_t		clkin0_hz;
	uint32_t		clkin1_hz;
};

static struct resource_spec meson_mmc_res_spec[] = {
	{ SYS_RES_MEMORY,	0,	RF_ACTIVE },
	{ SYS_RES_IRQ,		0,	RF_ACTIVE | RF_SHAREABLE },
	{ -1, 0 }
};

static struct ofw_compat_data compat_data[] = {
	{ "amlogic,meson-gx-mmc",	1 },
	{ "amlogic,meson-gxbb-mmc",	1 },
	{ "amlogic,meson-gxl-mmc",	1 },
	{ "amlogic,meson-gxm-mmc",	1 },
	{ NULL,				0 }
};

#define	RD4(sc, reg)		bus_read_4((sc)->res[0], (reg))
#define	WR4(sc, reg, val)	bus_write_4((sc)->res[0], (reg), (val))
#define	LOCK(sc)		mtx_lock(&(sc)->mtx)
#define	UNLOCK(sc)		mtx_unlock(&(sc)->mtx)
#define	LOCK_ASSERT(sc)		mtx_assert(&(sc)->mtx, MA_OWNED)

static void meson_mmc_start_cmd(struct meson_mmc_softc *,
    struct mmc_command *);

/*
 * ------------------------------------------------------------------------
 * Hardware helpers
 * ------------------------------------------------------------------------
 */

/* Wait (briefly) for the command engine to go idle. */
static void
meson_mmc_wait_idle(struct meson_mmc_softc *sc)
{
	int i;

	for (i = 0; i < 50; i++) {
		if ((RD4(sc, SD_EMMC_STATUS) &
		    (STATUS_BUSY | STATUS_DESC_BUSY)) == 0)
			return;
		DELAY(100);
	}
	device_printf(sc->dev, "controller still busy, status %#x\n",
	    RD4(sc, SD_EMMC_STATUS));
}

static void
meson_mmc_hw_init(struct meson_mmc_softc *sc)
{
	uint32_t val;

	/* Stop anything U-Boot may have left running, mask and ack IRQs. */
	WR4(sc, SD_EMMC_START, 0);
	WR4(sc, SD_EMMC_IRQ_EN, 0);
	WR4(sc, SD_EMMC_STATUS, STATUS_IRQ_MASK);

	/* Slowest clock from the crystal until update_ios says otherwise. */
	val = CLK_V2_ALWAYS_ON | CLK_SRC_XTAL | CLK_DIV_MAX;
	val |= CLK_PHASE_180 << CLK_CORE_PHASE_SHIFT;
	val |= CLK_PHASE_0 << CLK_TX_PHASE_SHIFT;
	val |= CLK_PHASE_0 << CLK_RX_PHASE_SHIFT;
	WR4(sc, SD_EMMC_CLOCK, val);
	sc->req_clock = sc->cur_clock = 0;
	sc->req_ddr = false;

	/*
	 * Response timeout 256 clocks (log2 = 8), 16 clocks between commands
	 * (log2 = 4), 512-byte blocks (log2 = 9), abort the chain on errors.
	 * 1-bit bus.
	 */
	val = (8u << CFG_RESP_TIMEOUT_SHIFT) | (4u << CFG_RC_CC_SHIFT) |
	    (9u << CFG_BLK_LEN_SHIFT) | CFG_ERR_ABORT | CFG_BUS_WIDTH_1;
	WR4(sc, SD_EMMC_CFG, val);

	WR4(sc, SD_EMMC_IRQ_EN, STATUS_IRQ_MASK);
}

static int
meson_mmc_set_clock(struct meson_mmc_softc *sc, uint32_t freq, bool ddr)
{
	uint32_t cfg, clk, div, src, src_hz;

	if (freq == sc->req_clock && ddr == sc->req_ddr)
		return (0);
	sc->req_clock = freq;
	sc->req_ddr = ddr;

	cfg = RD4(sc, SD_EMMC_CFG);

	if (freq == 0) {
		WR4(sc, SD_EMMC_CFG, cfg | CFG_STOP_CLOCK);
		sc->cur_clock = 0;
		return (0);
	}

	/* DDR modes clock the controller at twice the bus rate. */
	if (ddr)
		freq *= 2;

	/*
	 * Slow clocks (card identification, 400 kHz) come from the 24 MHz
	 * crystal; anything the 1 GHz source can reach with a <= 63 divider
	 * comes from there.
	 */
	if (freq < howmany(sc->clkin1_hz, CLK_DIV_MAX)) {
		src = CLK_SRC_XTAL;
		src_hz = sc->clkin0_hz;
	} else {
		src = CLK_SRC_FCLK;
		src_hz = sc->clkin1_hz;
	}
	div = howmany(src_hz, freq);
	if (div == 0)
		div = 1;
	if (div > CLK_DIV_MAX)
		div = CLK_DIV_MAX;

	/* Stop the clock while changing it to avoid glitches on the bus. */
	WR4(sc, SD_EMMC_CFG, cfg | CFG_STOP_CLOCK);

	clk = RD4(sc, SD_EMMC_CLOCK);
	clk &= ~(CLK_DIV_MASK | (0x3u << CLK_SRC_SHIFT));
	clk |= src | div | CLK_V2_ALWAYS_ON;
	WR4(sc, SD_EMMC_CLOCK, clk);

	if (ddr)
		cfg |= CFG_DDR;
	else
		cfg &= ~CFG_DDR;
	WR4(sc, SD_EMMC_CFG, cfg & ~CFG_STOP_CLOCK);

	sc->cur_clock = src_hz / div / (ddr ? 2 : 1);
	if (bootverbose || sc->debug)
		device_printf(sc->dev, "clock %u Hz (src %s, div %u)\n",
		    sc->cur_clock, src == CLK_SRC_XTAL ? "xtal" : "fclk", div);

	return (0);
}

/*
 * ------------------------------------------------------------------------
 * Request handling
 *
 * mmcbr_request() starts sc->req->cmd.  The interrupt handler finishes it,
 * then either starts req->stop (for multi-block transfers) or calls
 * req->done().  Everything runs under sc->mtx.
 * ------------------------------------------------------------------------
 */

static void
meson_mmc_req_done(struct meson_mmc_softc *sc)
{
	struct mmc_request *req;

	LOCK_ASSERT(sc);

	callout_stop(&sc->timeout_c);
	req = sc->req;
	sc->req = NULL;
	sc->cmd = NULL;
	req->done(req);		/* wakes the mmc bus thread */
}

/* The command in sc->cmd has finished (or failed); decide what's next. */
static void
meson_mmc_cmd_done(struct meson_mmc_softc *sc, uint32_t status)
{
	struct mmc_command *cmd = sc->cmd;
	struct mmc_data *data = cmd->data;

	LOCK_ASSERT(sc);

	if (status & STATUS_CRC_ERR)
		cmd->error = MMC_ERR_BADCRC;
	else if (status & STATUS_TIMEOUTS)
		cmd->error = MMC_ERR_TIMEOUT;
	else
		cmd->error = MMC_ERR_NONE;

	if (cmd->error != MMC_ERR_NONE) {
		/* Make sure the engine stops before we touch anything. */
		WR4(sc, SD_EMMC_START, RD4(sc, SD_EMMC_START) &
		    ~START_DESC_BUSY);
		meson_mmc_wait_idle(sc);
		if (sc->debug)
			device_printf(sc->dev, "CMD%u error %d status %#x\n",
			    cmd->opcode, cmd->error, status);
	}

	/* Response.  For R2 the hardware stores the 128 bits LSW first. */
	if (cmd->flags & MMC_RSP_136) {
		cmd->resp[0] = RD4(sc, SD_EMMC_CMD_RSP3);
		cmd->resp[1] = RD4(sc, SD_EMMC_CMD_RSP2);
		cmd->resp[2] = RD4(sc, SD_EMMC_CMD_RSP1);
		cmd->resp[3] = RD4(sc, SD_EMMC_CMD_RSP);
	} else if (cmd->flags & MMC_RSP_PRESENT) {
		cmd->resp[0] = RD4(sc, SD_EMMC_CMD_RSP);
	}

	if (data != NULL) {
		if (data->flags & MMC_DATA_READ) {
			bus_dmamap_sync(sc->dma_tag, sc->dma_map,
			    BUS_DMASYNC_POSTREAD);
			if (cmd->error == MMC_ERR_NONE)
				memcpy(data->data, sc->dma_buf, data->len);
		} else {
			bus_dmamap_sync(sc->dma_tag, sc->dma_map,
			    BUS_DMASYNC_POSTWRITE);
		}
		if (cmd->error == MMC_ERR_NONE)
			data->xfer_len = data->len;
	}

	/*
	 * Multi-block transfers end with CMD12 (STOP_TRANSMISSION), which the
	 * mmc layer hands us as req->stop.  Send it even after an error so
	 * the card leaves the data state; the original error is kept in
	 * req->cmd->error.
	 */
	if (cmd == sc->req->cmd && sc->req->stop != NULL && data != NULL &&
	    (data->flags & MMC_DATA_MULTI) != 0) {
		meson_mmc_start_cmd(sc, sc->req->stop);
		return;
	}

	meson_mmc_req_done(sc);
}

static void
meson_mmc_intr(void *arg)
{
	struct meson_mmc_softc *sc = arg;
	uint32_t status;

	LOCK(sc);
	status = RD4(sc, SD_EMMC_STATUS) & STATUS_IRQ_MASK;
	if (status == 0) {
		UNLOCK(sc);
		return;
	}
	WR4(sc, SD_EMMC_STATUS, status);	/* write-1-to-clear */

	if (sc->cmd == NULL) {
		device_printf(sc->dev, "spurious interrupt, status %#x\n",
		    status);
		UNLOCK(sc);
		return;
	}

	/* Errors end the command early; otherwise wait for END_OF_CHAIN. */
	if ((status & (STATUS_CRC_ERR | STATUS_TIMEOUTS)) != 0 ||
	    (status & STATUS_END_OF_CHAIN) != 0)
		meson_mmc_cmd_done(sc, status);

	UNLOCK(sc);
}

static void
meson_mmc_timeout(void *arg)
{
	struct meson_mmc_softc *sc = arg;

	LOCK_ASSERT(sc);	/* callout_init_mtx() took the lock for us */

	if (sc->req == NULL)
		return;

	device_printf(sc->dev, "CMD%u timed out, status %#x\n",
	    sc->cmd->opcode, RD4(sc, SD_EMMC_STATUS));
	WR4(sc, SD_EMMC_START, 0);
	meson_mmc_wait_idle(sc);
	sc->cmd->error = MMC_ERR_TIMEOUT;
	if (sc->cmd != sc->req->cmd)
		sc->req->cmd->error = MMC_ERR_TIMEOUT;
	meson_mmc_req_done(sc);
}

static void
meson_mmc_start_cmd(struct meson_mmc_softc *sc, struct mmc_command *cmd)
{
	struct mmc_data *data = cmd->data;
	uint32_t cfg, cmd_cfg, cmd_dat, blocks;

	LOCK_ASSERT(sc);

	sc->cmd = cmd;
	cmd->error = MMC_ERR_NONE;

	if (sc->debug)
		device_printf(sc->dev, "CMD%u arg %#x flags %#x len %zu\n",
		    cmd->opcode, cmd->arg, cmd->flags,
		    data != NULL ? data->len : 0);

	cmd_cfg = (cmd->opcode << CMD_CFG_CMD_INDEX_SHIFT) | CMD_CFG_OWNER;

	if (cmd->flags & MMC_RSP_PRESENT) {
		cmd_cfg |= CMD_CFG_RESP_NUM;	/* response into CMD_RSP regs */
		if (cmd->flags & MMC_RSP_136)
			cmd_cfg |= CMD_CFG_RESP_128;
		if ((cmd->flags & MMC_RSP_CRC) == 0)
			cmd_cfg |= CMD_CFG_RESP_NOCRC;
		if (cmd->flags & MMC_RSP_BUSY)
			cmd_cfg |= CMD_CFG_R1B;	/* hw waits for DAT0 busy */
	} else {
		cmd_cfg |= CMD_CFG_NO_RESP;
	}

	cmd_dat = 0;
	if (data != NULL) {
		KASSERT(data->len <= MESON_MMC_BOUNCE_SIZE,
		    ("%s: transfer of %zu bytes too large", __func__,
		    data->len));

		cmd_cfg |= CMD_CFG_DATA_IO;
		cmd_cfg |= MESON_MMC_TIMEOUT_DATA << CMD_CFG_TIMEOUT_SHIFT;

		if (data->len >= MMC_SECTOR_SIZE) {
			/* Block mode: length field counts 512-byte blocks. */
			blocks = data->len / MMC_SECTOR_SIZE;
			cmd_cfg |= CMD_CFG_BLOCK_MODE |
			    (blocks & CMD_CFG_LENGTH_MASK);
			cfg = RD4(sc, SD_EMMC_CFG) & ~CFG_BLK_LEN_MASK;
			WR4(sc, SD_EMMC_CFG, cfg | (9u << CFG_BLK_LEN_SHIFT));
		} else {
			/* Byte mode for short reads (SCR, CMD6 status...). */
			cmd_cfg |= data->len & CMD_CFG_LENGTH_MASK;
		}

		if (data->flags & MMC_DATA_WRITE) {
			cmd_cfg |= CMD_CFG_DATA_WR;
			memcpy(sc->dma_buf, data->data, data->len);
			bus_dmamap_sync(sc->dma_tag, sc->dma_map,
			    BUS_DMASYNC_PREWRITE);
		} else {
			bus_dmamap_sync(sc->dma_tag, sc->dma_map,
			    BUS_DMASYNC_PREREAD);
		}
		cmd_dat = (uint32_t)sc->dma_phys;
	} else {
		cmd_cfg |= MESON_MMC_TIMEOUT_CMD << CMD_CFG_TIMEOUT_SHIFT;
	}

	/* A single descriptor written straight into the registers. */
	cmd_cfg |= CMD_CFG_END_OF_CHAIN;
	WR4(sc, SD_EMMC_CMD_CFG, cmd_cfg);
	WR4(sc, SD_EMMC_CMD_DAT, cmd_dat);
	WR4(sc, SD_EMMC_CMD_RSP, 0);
	bus_barrier(sc->res[0], SD_EMMC_CMD_CFG, 0x10,
	    BUS_SPACE_BARRIER_WRITE);
	WR4(sc, SD_EMMC_CMD_ARG, cmd->arg);	/* writing ARG starts it */
}

static int
meson_mmc_request(device_t bus, device_t child, struct mmc_request *req)
{
	struct meson_mmc_softc *sc = device_get_softc(bus);

	LOCK(sc);
	if (sc->req != NULL) {
		UNLOCK(sc);
		return (EBUSY);
	}
	sc->req = req;

	WR4(sc, SD_EMMC_START, 0);		/* make sure the engine is idle */
	WR4(sc, SD_EMMC_STATUS, STATUS_IRQ_MASK);
	meson_mmc_start_cmd(sc, req->cmd);

	callout_reset(&sc->timeout_c, sc->timeout_sec * hz,
	    meson_mmc_timeout, sc);
	UNLOCK(sc);

	return (0);
}

/*
 * ------------------------------------------------------------------------
 * mmcbr interface
 * ------------------------------------------------------------------------
 */

/*
 * Drive the card's power sequence provider, if the DT names one.  The
 * eMMC module's reset line is held asserted by mmc_pwrseq until this
 * says "on".  Look the provider up again here in case it attached after
 * us.
 */
static void
meson_mmc_pwrseq(struct meson_mmc_softc *sc, bool on)
{
	phandle_t xref;

	if (sc->helper.mmc_pwrseq == NULL &&
	    OF_getencprop(ofw_bus_get_node(sc->dev), "mmc-pwrseq", &xref,
	    sizeof(xref)) > 0)
		sc->helper.mmc_pwrseq = OF_device_from_xref(xref);
	if (sc->helper.mmc_pwrseq != NULL)
		MMC_PWRSEQ_SET_POWER(sc->helper.mmc_pwrseq, on);
}

static int
meson_mmc_update_ios(device_t bus, device_t child)
{
	struct meson_mmc_softc *sc = device_get_softc(bus);
	struct mmc_ios *ios = &sc->host.ios;
	uint32_t cfg;
	bool ddr;

	/*
	 * Regulator calls take an sx lock and may sleep, so they must not
	 * run with our mutex held.  The mmc bus serialises update_ios calls
	 * (acquire_host), so the vmmc_on/vqmmc_on flags need no lock.
	 */
	switch (ios->power_mode) {
	case power_off:
		/* Regulators are refcounted: only drop what we took. */
		if (sc->vmmc_on &&
		    regulator_disable(sc->helper.vmmc_supply) == 0)
			sc->vmmc_on = false;
		if (sc->vqmmc_on &&
		    regulator_disable(sc->helper.vqmmc_supply) == 0)
			sc->vqmmc_on = false;
		meson_mmc_pwrseq(sc, false);
		break;
	case power_up:
		if (sc->helper.vmmc_supply != NULL && !sc->vmmc_on &&
		    regulator_enable(sc->helper.vmmc_supply) == 0)
			sc->vmmc_on = true;
		if (sc->helper.vqmmc_supply != NULL && !sc->vqmmc_on &&
		    regulator_enable(sc->helper.vqmmc_supply) == 0)
			sc->vqmmc_on = true;
		/* eMMC: release the RST_n line (mmc-pwrseq-emmc). */
		meson_mmc_pwrseq(sc, true);
		break;
	case power_on:
		break;
	}

	LOCK(sc);

	cfg = RD4(sc, SD_EMMC_CFG) & ~CFG_BUS_WIDTH_MASK;
	switch (ios->bus_width) {
	case bus_width_8:
		cfg |= CFG_BUS_WIDTH_8;
		break;
	case bus_width_4:
		cfg |= CFG_BUS_WIDTH_4;
		break;
	case bus_width_1:
	default:
		cfg |= CFG_BUS_WIDTH_1;
		break;
	}
	WR4(sc, SD_EMMC_CFG, cfg);

	ddr = (ios->timing == bus_timing_uhs_ddr50 ||
	    ios->timing == bus_timing_mmc_ddr52);
	meson_mmc_set_clock(sc, ios->clock, ddr);

	UNLOCK(sc);

	return (0);
}

static int
meson_mmc_switch_vccq(device_t bus, device_t child)
{
	struct meson_mmc_softc *sc = device_get_softc(bus);
	int cur, uvolt;

	switch (sc->host.ios.vccq) {
	case vccq_180:
		uvolt = 1800000;
		break;
	case vccq_330:
		uvolt = 3300000;
		break;
	default:
		return (EINVAL);
	}

	/* No I/O regulator described: assume the board's default 3.3 V. */
	if (sc->helper.vqmmc_supply == NULL)
		return (uvolt == 3300000 ? 0 : EOPNOTSUPP);

	if (regulator_set_voltage(sc->helper.vqmmc_supply, uvolt, uvolt) == 0)
		return (0);

	/*
	 * Fixed I/O supply.  On Le Potato the eMMC's vqmmc is VDDIO_BOOT,
	 * hard-wired to 1.8 V.  The mmc layer asks for "3.3 V" for the
	 * default and high-speed (SDR) timings, but eMMC devices run those
	 * timings at 1.8 V I/O just as well, so accept the request as long
	 * as the supply is at 1.8 V.  (SD cards need a real 3.3 V supply,
	 * so this only helps eMMC.)
	 */
	if (regulator_get_voltage(sc->helper.vqmmc_supply, &cur) == 0) {
		if (cur == uvolt)
			return (0);
		if (uvolt == 3300000 && cur == 1800000) {
			if (bootverbose)
				device_printf(sc->dev, "I/O supply fixed at "
				    "1.8 V; using it for non-UHS timings\n");
			return (0);
		}
	}

	return (EOPNOTSUPP);
}

static int
meson_mmc_get_ro(device_t bus, device_t child)
{
	struct meson_mmc_softc *sc = device_get_softc(bus);

	return (mmc_fdt_gpio_get_readonly(&sc->helper));
}

static int
meson_mmc_acquire_host(device_t bus, device_t child)
{
	struct meson_mmc_softc *sc = device_get_softc(bus);
	int error;

	LOCK(sc);
	while (sc->bus_busy) {
		error = msleep(sc, &sc->mtx, PCATCH, "mmchw", 0);
		if (error != 0) {
			UNLOCK(sc);
			return (error);
		}
	}
	sc->bus_busy++;
	UNLOCK(sc);

	return (0);
}

static int
meson_mmc_release_host(device_t bus, device_t child)
{
	struct meson_mmc_softc *sc = device_get_softc(bus);

	LOCK(sc);
	sc->bus_busy--;
	wakeup(sc);
	UNLOCK(sc);

	return (0);
}

/*
 * ivars: the mmc bus reads our capabilities and writes the ios it wants
 * through these.  They are just accessors for sc->host.
 */
static int
meson_mmc_read_ivar(device_t bus, device_t child, int which,
    uintptr_t *result)
{
	struct meson_mmc_softc *sc = device_get_softc(bus);

	switch (which) {
	case MMCBR_IVAR_BUS_MODE:
		*(int *)result = sc->host.ios.bus_mode;
		break;
	case MMCBR_IVAR_BUS_WIDTH:
		*(int *)result = sc->host.ios.bus_width;
		break;
	case MMCBR_IVAR_CHIP_SELECT:
		*(int *)result = sc->host.ios.chip_select;
		break;
	case MMCBR_IVAR_CLOCK:
		*(int *)result = sc->host.ios.clock;
		break;
	case MMCBR_IVAR_F_MIN:
		*(int *)result = sc->host.f_min;
		break;
	case MMCBR_IVAR_F_MAX:
		*(int *)result = sc->host.f_max;
		break;
	case MMCBR_IVAR_HOST_OCR:
		*(int *)result = sc->host.host_ocr;
		break;
	case MMCBR_IVAR_MODE:
		*(int *)result = sc->host.mode;
		break;
	case MMCBR_IVAR_OCR:
		*(int *)result = sc->host.ocr;
		break;
	case MMCBR_IVAR_POWER_MODE:
		*(int *)result = sc->host.ios.power_mode;
		break;
	case MMCBR_IVAR_VDD:
		*(int *)result = sc->host.ios.vdd;
		break;
	case MMCBR_IVAR_VCCQ:
		*(int *)result = sc->host.ios.vccq;
		break;
	case MMCBR_IVAR_CAPS:
		*(int *)result = sc->host.caps;
		break;
	case MMCBR_IVAR_TIMING:
		*(int *)result = sc->host.ios.timing;
		break;
	case MMCBR_IVAR_MAX_DATA:
		*(int *)result = MESON_MMC_BOUNCE_SIZE / MMC_SECTOR_SIZE;
		break;
	case MMCBR_IVAR_RETUNE_REQ:
		*(int *)result = retune_req_none;
		break;
	default:
		return (EINVAL);
	}

	return (0);
}

static int
meson_mmc_write_ivar(device_t bus, device_t child, int which,
    uintptr_t value)
{
	struct meson_mmc_softc *sc = device_get_softc(bus);

	switch (which) {
	case MMCBR_IVAR_BUS_MODE:
		sc->host.ios.bus_mode = value;
		break;
	case MMCBR_IVAR_BUS_WIDTH:
		sc->host.ios.bus_width = value;
		break;
	case MMCBR_IVAR_CHIP_SELECT:
		sc->host.ios.chip_select = value;
		break;
	case MMCBR_IVAR_CLOCK:
		sc->host.ios.clock = value;
		break;
	case MMCBR_IVAR_MODE:
		sc->host.mode = value;
		break;
	case MMCBR_IVAR_OCR:
		sc->host.ocr = value;
		break;
	case MMCBR_IVAR_POWER_MODE:
		sc->host.ios.power_mode = value;
		break;
	case MMCBR_IVAR_VDD:
		sc->host.ios.vdd = value;
		break;
	case MMCBR_IVAR_VCCQ:
		sc->host.ios.vccq = value;
		break;
	case MMCBR_IVAR_TIMING:
		sc->host.ios.timing = value;
		break;
	/* Read-only. */
	case MMCBR_IVAR_CAPS:
	case MMCBR_IVAR_HOST_OCR:
	case MMCBR_IVAR_F_MIN:
	case MMCBR_IVAR_F_MAX:
	case MMCBR_IVAR_MAX_DATA:
	default:
		return (EINVAL);
	}

	return (0);
}

/*
 * ------------------------------------------------------------------------
 * Card detect, probe, attach, detach
 * ------------------------------------------------------------------------
 */

/* Called from the mmc_fdt_helpers taskqueue when card presence changes. */
static void
meson_mmc_cd_handler(device_t dev, bool present)
{
	struct meson_mmc_softc *sc = device_get_softc(dev);

	bus_topo_lock();
	if (present && sc->child == NULL) {
		sc->child = device_add_child(dev, "mmc", DEVICE_UNIT_ANY);
		if (sc->child != NULL) {
			device_set_ivars(sc->child, sc);
			(void)device_probe_and_attach(sc->child);
		}
	} else if (!present && sc->child != NULL) {
		device_delete_child(dev, sc->child);
		sc->child = NULL;
	}
	bus_topo_unlock();
}

static void
meson_mmc_dma_cb(void *arg, bus_dma_segment_t *segs, int nsegs, int error)
{

	if (error == 0)
		*(bus_addr_t *)arg = segs[0].ds_addr;
}

static int
meson_mmc_setup_dma(struct meson_mmc_softc *sc)
{
	int error;

	/*
	 * One contiguous, 32-bit addressable buffer.  The controller takes
	 * a 32-bit DMA address (bits 1:0 are flags), so keep it below 4 GB
	 * and 8-byte aligned.
	 */
	error = bus_dma_tag_create(bus_get_dma_tag(sc->dev),
	    8, 0,				/* alignment, boundary */
	    BUS_SPACE_MAXADDR_32BIT,		/* lowaddr */
	    BUS_SPACE_MAXADDR,			/* highaddr */
	    NULL, NULL,				/* filter (unused) */
	    MESON_MMC_BOUNCE_SIZE, 1,		/* maxsize, nsegments */
	    MESON_MMC_BOUNCE_SIZE,		/* maxsegsize */
	    0, NULL, NULL,			/* flags, lockfunc */
	    &sc->dma_tag);
	if (error != 0)
		return (error);

	error = bus_dmamem_alloc(sc->dma_tag, &sc->dma_buf,
	    BUS_DMA_WAITOK | BUS_DMA_ZERO, &sc->dma_map);
	if (error != 0)
		return (error);

	error = bus_dmamap_load(sc->dma_tag, sc->dma_map, sc->dma_buf,
	    MESON_MMC_BOUNCE_SIZE, meson_mmc_dma_cb, &sc->dma_phys,
	    BUS_DMA_NOWAIT);
	if (error != 0)
		return (error);
	if (sc->dma_phys == 0)
		return (ENOMEM);

	return (0);
}

static void
meson_mmc_teardown_dma(struct meson_mmc_softc *sc)
{

	if (sc->dma_phys != 0)
		bus_dmamap_unload(sc->dma_tag, sc->dma_map);
	if (sc->dma_buf != NULL)
		bus_dmamem_free(sc->dma_tag, sc->dma_buf, sc->dma_map);
	if (sc->dma_tag != NULL)
		bus_dma_tag_destroy(sc->dma_tag);
}

/* Use a clock/reset if a provider exists; carry on without it if not. */
static void
meson_mmc_optional_resources(struct meson_mmc_softc *sc)
{
	clk_t clk;
	hwreset_t rst;
	uint64_t freq;

	sc->clkin0_hz = MESON_MMC_XTAL_HZ;
	sc->clkin1_hz = MESON_MMC_FCLK_HZ;

	if (hwreset_get_by_ofw_idx(sc->dev, 0, 0, &rst) == 0)
		hwreset_deassert(rst);
	else if (bootverbose)
		device_printf(sc->dev, "no reset provider, assuming "
		    "U-Boot released reset\n");

	if (clk_get_by_ofw_name(sc->dev, 0, "core", &clk) == 0)
		clk_enable(clk);
	else
		device_printf(sc->dev, "no clock provider, using U-Boot's "
		    "clock setup (xtal %u Hz, fclk %u Hz)\n",
		    sc->clkin0_hz, sc->clkin1_hz);

	if (clk_get_by_ofw_name(sc->dev, 0, "clkin0", &clk) == 0) {
		clk_enable(clk);
		if (clk_get_freq(clk, &freq) == 0 && freq != 0)
			sc->clkin0_hz = freq;
	}
	if (clk_get_by_ofw_name(sc->dev, 0, "clkin1", &clk) == 0) {
		clk_enable(clk);
		if (clk_get_freq(clk, &freq) == 0 && freq != 0)
			sc->clkin1_hz = freq;
	}
}

static int
meson_mmc_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev))
		return (ENXIO);
	if (ofw_bus_search_compatible(dev, compat_data)->ocd_data == 0)
		return (ENXIO);

	device_set_desc(dev, "Amlogic Meson GX SD/eMMC controller");

	return (BUS_PROBE_DEFAULT);
}

static int meson_mmc_detach(device_t dev);

static int
meson_mmc_attach(device_t dev)
{
	struct meson_mmc_softc *sc = device_get_softc(dev);
	struct sysctl_ctx_list *ctx;
	struct sysctl_oid_list *tree;
	phandle_t node;
	int error;

	sc->dev = dev;
	node = ofw_bus_get_node(dev);

	if (bus_alloc_resources(dev, meson_mmc_res_spec, sc->res) != 0) {
		device_printf(dev, "cannot allocate resources\n");
		return (ENXIO);
	}

	mtx_init(&sc->mtx, device_get_nameunit(dev), "meson_mmc", MTX_DEF);
	callout_init_mtx(&sc->timeout_c, &sc->mtx, 0);
	sc->timeout_sec = 10;

	ctx = device_get_sysctl_ctx(dev);
	tree = SYSCTL_CHILDREN(device_get_sysctl_tree(dev));
	SYSCTL_ADD_INT(ctx, tree, OID_AUTO, "req_timeout", CTLFLAG_RW,
	    &sc->timeout_sec, 0, "Request timeout in seconds");
	SYSCTL_ADD_INT(ctx, tree, OID_AUTO, "debug", CTLFLAG_RWTUN,
	    &sc->debug, 0, "Log every command");

	meson_mmc_optional_resources(sc);

	error = meson_mmc_setup_dma(sc);
	if (error != 0) {
		device_printf(dev, "cannot set up DMA bounce buffer: %d\n",
		    error);
		goto fail;
	}

	meson_mmc_hw_init(sc);

	if (bus_setup_intr(dev, sc->res[1], INTR_TYPE_BIO | INTR_MPSAFE,
	    NULL, meson_mmc_intr, sc, &sc->intrhand) != 0) {
		device_printf(dev, "cannot set up interrupt handler\n");
		goto fail;
	}

	/* Defaults; the DT (bus-width, max-frequency, cap-*) refines them. */
	sc->host.f_min = 400000;
	sc->host.f_max = 50000000;
	sc->host.host_ocr = MMC_OCR_320_330 | MMC_OCR_330_340;
	sc->host.caps = MMC_CAP_SIGNALING_330;
	mmc_fdt_parse(dev, node, &sc->helper, &sc->host);

	/*
	 * XXX Until a UHS-capable I/O regulator and tuning are supported,
	 * keep to 3.3 V signalling and the default/high speed modes.
	 */
	sc->host.caps &= ~(MMC_CAP_SIGNALING_180 | MMC_CAP_SIGNALING_120 |
	    MMC_CAP_UHS_SDR12 | MMC_CAP_UHS_SDR25 | MMC_CAP_UHS_SDR50 |
	    MMC_CAP_UHS_SDR104 | MMC_CAP_UHS_DDR50 | MMC_CAP_MMC_DDR52 |
	    MMC_CAP_MMC_HS200 | MMC_CAP_MMC_HS400);

	mmc_fdt_gpio_setup(dev, node, &sc->helper, meson_mmc_cd_handler);

	/*
	 * The controller has no card-detect of its own.  With no cd-gpios
	 * (the eMMC slot, which the Le Potato DT doesn't mark
	 * non-removable) or one we can't read, assume a card is present,
	 * as Linux's meson-gx-mmc does.
	 */
	if (sc->helper.cd_pin == NULL && !sc->helper.cd_disabled) {
		if (OF_hasprop(node, "cd-gpios"))
			device_printf(dev, "card-detect GPIO unavailable, "
			    "assuming card present\n");
		else if (bootverbose)
			device_printf(dev, "no card detect, assuming card "
			    "present\n");
		sc->helper.cd_disabled = true;
	}

	return (0);

fail:
	meson_mmc_detach(dev);
	return (ENXIO);
}

static int
meson_mmc_detach(device_t dev)
{
	struct meson_mmc_softc *sc = device_get_softc(dev);
	int error;

	error = bus_generic_detach(dev);
	if (error != 0)
		return (error);
	sc->child = NULL;

	if (sc->helper.dev != NULL)
		mmc_fdt_gpio_teardown(&sc->helper);

	if (sc->intrhand != NULL) {
		WR4(sc, SD_EMMC_IRQ_EN, 0);
		bus_teardown_intr(dev, sc->res[1], sc->intrhand);
	}
	callout_drain(&sc->timeout_c);
	meson_mmc_teardown_dma(sc);
	if (mtx_initialized(&sc->mtx))
		mtx_destroy(&sc->mtx);
	bus_release_resources(dev, meson_mmc_res_spec, sc->res);

	return (0);
}

static device_method_t meson_mmc_methods[] = {
	/* Device interface */
	DEVMETHOD(device_probe,		meson_mmc_probe),
	DEVMETHOD(device_attach,	meson_mmc_attach),
	DEVMETHOD(device_detach,	meson_mmc_detach),

	/* Bus interface */
	DEVMETHOD(bus_read_ivar,	meson_mmc_read_ivar),
	DEVMETHOD(bus_write_ivar,	meson_mmc_write_ivar),
	DEVMETHOD(bus_add_child,	bus_generic_add_child),

	/* MMC bridge interface */
	DEVMETHOD(mmcbr_update_ios,	meson_mmc_update_ios),
	DEVMETHOD(mmcbr_request,	meson_mmc_request),
	DEVMETHOD(mmcbr_get_ro,		meson_mmc_get_ro),
	DEVMETHOD(mmcbr_switch_vccq,	meson_mmc_switch_vccq),
	DEVMETHOD(mmcbr_acquire_host,	meson_mmc_acquire_host),
	DEVMETHOD(mmcbr_release_host,	meson_mmc_release_host),

	DEVMETHOD_END
};

static driver_t meson_mmc_driver = {
	"meson_mmc",
	meson_mmc_methods,
	sizeof(struct meson_mmc_softc),
};

DRIVER_MODULE(meson_mmc, simplebus, meson_mmc_driver, NULL, NULL);
MMC_DECLARE_BRIDGE(meson_mmc);
SIMPLEBUS_PNP_INFO(compat_data);
