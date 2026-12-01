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
 * Amlogic Meson GXL pin controller and GPIO driver.
 *
 * The GXL has two pin controllers, each a node with one "bank" child that
 * holds the registers and is the GPIO controller other nodes point at:
 *
 *   pinctrl@4b0 "amlogic,meson-gxl-periphs-pinctrl"  (100 pins: Z H BOOT
 *        CARD DV X CLK), bank regs "mux", "pull", "pull-enable", "gpio"
 *   pinctrl@14  "amlogic,meson-gxl-aobus-pinctrl"    (GPIOAO_0..9, TEST_N),
 *        bank regs "mux", "pull" (pull and pull-enable share it), "gpio"
 *
 * Pin muxing: every peripheral function is a "group" of pins enabled by a
 * single bit in a mux register.  A pin with no group bit set is a GPIO.
 * To select a group we first clear the bits of every other group using the
 * same pins, then set the group's bit.
 *
 * GPIO: per bank, one bit per pin in each of the pull-enable, pull, dir
 * (1 = input), out and in registers, starting at a per-bank register/bit.
 *
 * Device tree pin configs look like
 *     i2c_ao_pins: i2c_ao { mux { groups = "i2c_sck_ao", "i2c_sda_ao";
 *                                 function = "i2c_ao"; bias-disable; }; };
 * and are applied through fdt_pinctrl(4).  The group tables below are the
 * hardware's mux bit assignments (group name, register, bit, pins).
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/gpio.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/module.h>
#include <sys/mutex.h>
#include <sys/rman.h>

#include <machine/bus.h>

#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/ofw/ofw_subr.h>
#include <dev/fdt/fdt_pinctrl.h>
#include <dev/gpio/gpiobusvar.h>

#include "fdt_pinctrl_if.h"
#include "gpio_if.h"

#define	MESON_GROUP_MAXPINS	8

struct meson_pmx_group {
	const char	*name;
	uint8_t		reg;		/* mux register index (32-bit words) */
	uint8_t		bit;
	uint8_t		npins;
	uint8_t		pins[MESON_GROUP_MAXPINS];
};

#define	GRP(n, r, b, ...)						\
	{ .name = (n), .reg = (r), .bit = (b),				\
	  .npins = nitems(((const uint8_t[]){ __VA_ARGS__ })),		\
	  .pins = { __VA_ARGS__ } }

/* Register kinds within a bank, and which register block holds each. */
enum {
	MESON_REG_PULLEN,
	MESON_REG_PULL,
	MESON_REG_DIR,
	MESON_REG_OUT,
	MESON_REG_IN,
	MESON_NREGS
};

enum {
	MESON_BLK_MUX,
	MESON_BLK_PULL,
	MESON_BLK_PULLEN,
	MESON_BLK_GPIO,
	MESON_NBLKS
};

static const int meson_reg_blk[MESON_NREGS] = {
	[MESON_REG_PULLEN] =	MESON_BLK_PULLEN,
	[MESON_REG_PULL] =	MESON_BLK_PULL,
	[MESON_REG_DIR] =	MESON_BLK_GPIO,
	[MESON_REG_OUT] =	MESON_BLK_GPIO,
	[MESON_REG_IN] =	MESON_BLK_GPIO,
};

struct meson_bank {
	const char	*name;
	u_int		first;		/* first and last pin number */
	u_int		last;
	struct {
		uint8_t	reg;		/* register index of the first pin */
		uint8_t	bit;		/* bit of the first pin */
	} regs[MESON_NREGS];
};

/* name, first, last, then (reg, bit) for pullen, pull, dir, out, in */
#define	BANK(n, f, l, per, peb, pr, pb, dr, db, or, ob, ir, ib)	\
	{ .name = (n), .first = (f), .last = (l), .regs = {		\
	  [MESON_REG_PULLEN] = { (per), (peb) },			\
	  [MESON_REG_PULL] =   { (pr), (pb) },				\
	  [MESON_REG_DIR] =    { (dr), (db) },				\
	  [MESON_REG_OUT] =    { (or), (ob) },				\
	  [MESON_REG_IN] =     { (ir), (ib) } } }

static const char *meson_gxl_periphs_pin_names[] = {
	"GPIOZ_0", "GPIOZ_1", "GPIOZ_2", "GPIOZ_3", "GPIOZ_4", "GPIOZ_5",
	"GPIOZ_6", "GPIOZ_7", "GPIOZ_8", "GPIOZ_9", "GPIOZ_10", "GPIOZ_11",
	"GPIOZ_12", "GPIOZ_13", "GPIOZ_14", "GPIOZ_15", "GPIOH_0", "GPIOH_1",
	"GPIOH_2", "GPIOH_3", "GPIOH_4", "GPIOH_5", "GPIOH_6", "GPIOH_7",
	"GPIOH_8", "GPIOH_9", "BOOT_0", "BOOT_1", "BOOT_2", "BOOT_3",
	"BOOT_4", "BOOT_5", "BOOT_6", "BOOT_7", "BOOT_8", "BOOT_9",
	"BOOT_10", "BOOT_11", "BOOT_12", "BOOT_13", "BOOT_14", "BOOT_15",
	"CARD_0", "CARD_1", "CARD_2", "CARD_3", "CARD_4", "CARD_5", "CARD_6",
	"GPIODV_0", "GPIODV_1", "GPIODV_2", "GPIODV_3", "GPIODV_4",
	"GPIODV_5", "GPIODV_6", "GPIODV_7", "GPIODV_8", "GPIODV_9",
	"GPIODV_10", "GPIODV_11", "GPIODV_12", "GPIODV_13", "GPIODV_14",
	"GPIODV_15", "GPIODV_16", "GPIODV_17", "GPIODV_18", "GPIODV_19",
	"GPIODV_20", "GPIODV_21", "GPIODV_22", "GPIODV_23", "GPIODV_24",
	"GPIODV_25", "GPIODV_26", "GPIODV_27", "GPIODV_28", "GPIODV_29",
	"GPIOX_0", "GPIOX_1", "GPIOX_2", "GPIOX_3", "GPIOX_4", "GPIOX_5",
	"GPIOX_6", "GPIOX_7", "GPIOX_8", "GPIOX_9", "GPIOX_10", "GPIOX_11",
	"GPIOX_12", "GPIOX_13", "GPIOX_14", "GPIOX_15", "GPIOX_16",
	"GPIOX_17", "GPIOX_18", "GPIOCLK_0", "GPIOCLK_1",
};

static const char *meson_gxl_aobus_pin_names[] = {
	"GPIOAO_0", "GPIOAO_1", "GPIOAO_2", "GPIOAO_3", "GPIOAO_4",
	"GPIOAO_5", "GPIOAO_6", "GPIOAO_7", "GPIOAO_8", "GPIOAO_9",
	"GPIO_TEST_N",
};

static const struct meson_pmx_group meson_gxl_periphs_groups[] = {
	GRP("i2c_sda_d", 5,  5, 89),
	GRP("i2c_sck_d", 5,  4, 90),
	GRP("sdio_d0", 5, 31, 79),
	GRP("sdio_d1", 5, 30, 80),
	GRP("sdio_d2", 5, 29, 81),
	GRP("sdio_d3", 5, 28, 82),
	GRP("sdio_clk", 5, 27, 83),
	GRP("sdio_cmd", 5, 26, 84),
	GRP("sdio_irq", 5, 24, 86),
	GRP("uart_tx_a", 5, 19, 91),
	GRP("uart_rx_a", 5, 18, 92),
	GRP("uart_cts_a", 5, 17, 93),
	GRP("uart_rts_a", 5, 16, 94),
	GRP("uart_tx_c", 5, 13, 87),
	GRP("uart_rx_c", 5, 12, 88),
	GRP("uart_cts_c", 5, 11, 89),
	GRP("uart_rts_c", 5, 10, 90),
	GRP("pwm_a", 5, 25, 85),
	GRP("pwm_e", 5, 15, 95),
	GRP("pwm_f_x", 5, 14, 86),
	GRP("spi_mosi", 5,  3, 87),
	GRP("spi_miso", 5,  2, 88),
	GRP("spi_ss0", 5,  1, 89),
	GRP("spi_sclk", 5,  0, 90),
	GRP("eth_mdio", 4, 23, 0),
	GRP("eth_mdc", 4, 22, 1),
	GRP("eth_clk_rx_clk", 4, 21, 2),
	GRP("eth_rx_dv", 4, 20, 3),
	GRP("eth_rxd0", 4, 19, 4),
	GRP("eth_rxd1", 4, 18, 5),
	GRP("eth_rxd2", 4, 17, 6),
	GRP("eth_rxd3", 4, 16, 7),
	GRP("eth_rgmii_tx_clk", 4, 15, 8),
	GRP("eth_tx_en", 4, 14, 9),
	GRP("eth_txd0", 4, 13, 10),
	GRP("eth_txd1", 4, 12, 11),
	GRP("eth_txd2", 4, 11, 12),
	GRP("eth_txd3", 4, 10, 13),
	GRP("tsin_b_fail_z4", 3, 15, 4),
	GRP("tsin_b_clk_z3", 3, 16, 3),
	GRP("tsin_b_d0_z2", 3, 17, 2),
	GRP("tsin_b_sop_z1", 3, 18, 1),
	GRP("tsin_b_d_valid_z0", 3, 19, 0),
	GRP("pwm_c", 3, 20, 15),
	GRP("i2s_out_ch23_z", 3, 26, 5),
	GRP("i2s_out_ch45_z", 3, 25, 6),
	GRP("i2s_out_ch67_z", 3, 24, 7),
	GRP("eth_link_led", 4, 25, 14),
	GRP("eth_act_led", 4, 24, 15),
	GRP("hdmi_hpd", 6, 31, 16),
	GRP("hdmi_sda", 6, 30, 17),
	GRP("hdmi_scl", 6, 29, 18),
	GRP("i2s_am_clk", 6, 26, 22),
	GRP("i2s_out_ao_clk", 6, 25, 23),
	GRP("i2s_out_lr_clk", 6, 24, 24),
	GRP("i2s_out_ch01", 6, 23, 25),
	GRP("spdif_out_h", 6, 28, 20),
	GRP("tsin_b_d0", 6, 17, 23),
	GRP("tsin_b_sop", 6, 18, 24),
	GRP("tsin_b_d_valid", 6, 19, 25),
	GRP("tsin_b_clk", 6, 20, 22),
	GRP("uart_tx_b", 2, 16, 73),
	GRP("uart_rx_b", 2, 15, 74),
	GRP("uart_cts_b", 2, 14, 75),
	GRP("uart_rts_b", 2, 13, 76),
	GRP("i2c_sda_c_dv18", 1, 17, 67),
	GRP("i2c_sck_c_dv19", 1, 16, 68),
	GRP("i2c_sda_a", 1, 15, 73),
	GRP("i2c_sck_a", 1, 14, 74),
	GRP("i2c_sda_b", 1, 13, 75),
	GRP("i2c_sck_b", 1, 12, 76),
	GRP("i2c_sda_c", 1, 11, 77),
	GRP("i2c_sck_c", 1, 10, 78),
	GRP("pwm_b", 2, 11, 78),
	GRP("pwm_d", 2, 12, 77),
	GRP("tsin_a_d0", 2,  4, 49),
	GRP("tsin_a_dp", 2,  3, 50, 51, 52, 53, 54, 55, 56),
	GRP("tsin_a_clk", 2,  2, 57),
	GRP("tsin_a_sop", 2,  1, 58),
	GRP("tsin_a_d_valid", 2,  0, 59),
	GRP("tsin_a_fail", 1, 31, 60),
	GRP("emmc_nand_d07", 7, 31, 26, 27, 28, 29, 30, 31, 32, 33),
	GRP("emmc_clk", 7, 30, 34),
	GRP("emmc_cmd", 7, 29, 36),
	GRP("emmc_ds", 7, 28, 41),
	GRP("nor_d", 7, 13, 37),
	GRP("nor_q", 7, 12, 38),
	GRP("nor_c", 7, 11, 39),
	GRP("nor_cs", 7, 10, 41),
	GRP("nand_ce0", 7,  7, 34),
	GRP("nand_ce1", 7,  6, 35),
	GRP("nand_rb0", 7,  5, 36),
	GRP("nand_ale", 7,  4, 37),
	GRP("nand_cle", 7,  3, 38),
	GRP("nand_wen_clk", 7,  2, 39),
	GRP("nand_ren_wr", 7,  1, 40),
	GRP("nand_dqs", 7,  0, 41),
	GRP("sdcard_d1", 6,  5, 42),
	GRP("sdcard_d0", 6,  4, 43),
	GRP("sdcard_d3", 6,  1, 46),
	GRP("sdcard_d2", 6,  0, 47),
	GRP("sdcard_cmd", 6,  2, 45),
	GRP("sdcard_clk", 6,  3, 44),
	GRP("pwm_f_clk", 8, 30, 99),
};

static const struct meson_pmx_group meson_gxl_aobus_groups[] = {
	GRP("uart_tx_ao_b_0", 0, 26, 0),
	GRP("uart_rx_ao_b_1", 0, 25, 1),
	GRP("uart_tx_ao_b", 0, 24, 4),
	GRP("uart_rx_ao_b", 0, 23, 5),
	GRP("uart_tx_ao_a", 0, 12, 0),
	GRP("uart_rx_ao_a", 0, 11, 1),
	GRP("uart_cts_ao_a", 0, 10, 2),
	GRP("uart_rts_ao_a", 0,  9, 3),
	GRP("uart_cts_ao_b", 0,  8, 2),
	GRP("uart_rts_ao_b", 0,  7, 3),
	GRP("i2c_sck_ao", 0,  6, 4),
	GRP("i2c_sda_ao", 0,  5, 5),
	GRP("i2c_slave_sck_ao", 0,  2, 4),
	GRP("i2c_slave_sda_ao", 0,  1, 5),
	GRP("remote_input_ao", 0,  0, 7),
	GRP("pwm_ao_a_3", 0, 22, 3),
	GRP("pwm_ao_b_6", 0, 18, 6),
	GRP("pwm_ao_a_8", 0, 17, 8),
	GRP("pwm_ao_b", 0,  3, 9),
	GRP("i2s_out_ch23_ao", 1,  0, 8),
	GRP("i2s_out_ch45_ao", 1,  1, 9),
	GRP("spdif_out_ao_6", 0, 16, 6),
	GRP("spdif_out_ao_9", 0,  4, 9),
	GRP("ao_cec", 0, 15, 8),
	GRP("ee_cec", 0, 14, 8),
	GRP("i2s_out_ch67_ao", 1,  2, 10),
};

static const struct meson_bank meson_gxl_periphs_banks[] = {
	BANK("X", 79, 97, 4, 0, 4, 0, 12, 0, 13, 0, 14, 0),
	BANK("DV", 49, 78, 0, 0, 0, 0, 0, 0, 1, 0, 2, 0),
	BANK("H", 16, 25, 1, 20, 1, 20, 3, 20, 4, 20, 5, 20),
	BANK("Z", 0, 15, 3, 0, 3, 0, 9, 0, 10, 0, 11, 0),
	BANK("CARD", 42, 48, 2, 20, 2, 20, 6, 20, 7, 20, 8, 20),
	BANK("BOOT", 26, 41, 2, 0, 2, 0, 6, 0, 7, 0, 8, 0),
	BANK("CLK", 98, 99, 3, 28, 3, 28, 9, 28, 10, 28, 11, 28),
};

static const struct meson_bank meson_gxl_aobus_banks[] = {
	BANK("AO", 0, 9, 0, 16, 0, 0, 0, 0, 0, 16, 1, 0),
};

struct meson_pinctrl_conf {
	const char			**pin_names;
	u_int				npins;	/* pins known to the mux */
	u_int				ngpio;	/* pins usable as GPIO */
	const struct meson_pmx_group	*groups;
	u_int				ngroups;
	const struct meson_bank		*banks;
	u_int				nbanks;
	bool				ao;	/* pull-enable shares "pull" */
};

static const struct meson_pinctrl_conf meson_gxl_periphs_conf = {
	.pin_names =	meson_gxl_periphs_pin_names,
	.npins =	nitems(meson_gxl_periphs_pin_names),
	.ngpio =	nitems(meson_gxl_periphs_pin_names),
	.groups =	meson_gxl_periphs_groups,
	.ngroups =	nitems(meson_gxl_periphs_groups),
	.banks =	meson_gxl_periphs_banks,
	.nbanks =	nitems(meson_gxl_periphs_banks),
	.ao =		false,
};

static const struct meson_pinctrl_conf meson_gxl_aobus_conf = {
	.pin_names =	meson_gxl_aobus_pin_names,
	.npins =	nitems(meson_gxl_aobus_pin_names),
	.ngpio =	10,	/* GPIOAO_0..9; GPIO_TEST_N has no GPIO bits */
	.groups =	meson_gxl_aobus_groups,
	.ngroups =	nitems(meson_gxl_aobus_groups),
	.banks =	meson_gxl_aobus_banks,
	.nbanks =	nitems(meson_gxl_aobus_banks),
	.ao =		true,
};

static struct ofw_compat_data compat_data[] = {
	{ "amlogic,meson-gxl-periphs-pinctrl",	(uintptr_t)&meson_gxl_periphs_conf },
	{ "amlogic,meson-gxl-aobus-pinctrl",	(uintptr_t)&meson_gxl_aobus_conf },
	{ NULL,					0 }
};

static const char *meson_blk_names[MESON_NBLKS] = {
	[MESON_BLK_MUX] =	"mux",
	[MESON_BLK_PULL] =	"pull",
	[MESON_BLK_PULLEN] =	"pull-enable",
	[MESON_BLK_GPIO] =	"gpio",
};

#define	MESON_GPIO_CAPS	(GPIO_PIN_INPUT | GPIO_PIN_OUTPUT |		\
			 GPIO_PIN_PULLUP | GPIO_PIN_PULLDOWN)

struct meson_pinctrl_softc {
	device_t			dev;
	device_t			busdev;
	phandle_t			bank_node;
	struct mtx			mtx;
	const struct meson_pinctrl_conf	*conf;
	struct resource			*res[MESON_NBLKS];
	bus_space_tag_t			bst[MESON_NBLKS];
	bus_space_handle_t		bsh[MESON_NBLKS];
};

#define	MESON_LOCK(sc)		mtx_lock_spin(&(sc)->mtx)
#define	MESON_UNLOCK(sc)	mtx_unlock_spin(&(sc)->mtx)

static int meson_pinctrl_no_tree;
TUNABLE_INT("hw.meson_pinctrl.no_configure_tree", &meson_pinctrl_no_tree);

/* ------------------------------------------------------------------ */
/* Register access                                                     */

static uint32_t
meson_read(struct meson_pinctrl_softc *sc, int blk, u_int reg)
{

	return (bus_space_read_4(sc->bst[blk], sc->bsh[blk], reg * 4));
}

static void
meson_modify(struct meson_pinctrl_softc *sc, int blk, u_int reg,
    uint32_t mask, uint32_t val)
{
	uint32_t v;

	v = bus_space_read_4(sc->bst[blk], sc->bsh[blk], reg * 4);
	v = (v & ~mask) | (val & mask);
	bus_space_write_4(sc->bst[blk], sc->bsh[blk], reg * 4, v);
}

/* Find the bank that holds a pin and the register/bit for one function. */
static int
meson_pin_reg(struct meson_pinctrl_softc *sc, u_int pin, int type,
    u_int *reg, u_int *bit)
{
	const struct meson_bank *bank;
	u_int i, b;

	for (i = 0; i < sc->conf->nbanks; i++) {
		bank = &sc->conf->banks[i];
		if (pin < bank->first || pin > bank->last)
			continue;
		b = bank->regs[type].bit + (pin - bank->first);
		*reg = bank->regs[type].reg + b / 32;
		*bit = b % 32;
		return (0);
	}
	return (EINVAL);
}

static uint32_t
meson_pin_read(struct meson_pinctrl_softc *sc, u_int pin, int type)
{
	u_int reg, bit;

	if (meson_pin_reg(sc, pin, type, &reg, &bit) != 0)
		return (0);
	return ((meson_read(sc, meson_reg_blk[type], reg) >> bit) & 1);
}

static void
meson_pin_write(struct meson_pinctrl_softc *sc, u_int pin, int type,
    bool on)
{
	u_int reg, bit;

	if (meson_pin_reg(sc, pin, type, &reg, &bit) != 0)
		return;
	meson_modify(sc, meson_reg_blk[type], reg, 1u << bit,
	    on ? 1u << bit : 0);
}

/* ------------------------------------------------------------------ */
/* Pin muxing                                                          */

/* Clear the mux bit of every group that uses "pin", except "keep". */
static void
meson_pmx_release_pin(struct meson_pinctrl_softc *sc, u_int pin,
    const struct meson_pmx_group *keep)
{
	const struct meson_pmx_group *g;
	u_int i, j;

	for (i = 0; i < sc->conf->ngroups; i++) {
		g = &sc->conf->groups[i];
		if (g == keep)
			continue;
		for (j = 0; j < g->npins; j++) {
			if (g->pins[j] == pin) {
				meson_modify(sc, MESON_BLK_MUX, g->reg,
				    1u << g->bit, 0);
				break;
			}
		}
	}
}

static const struct meson_pmx_group *
meson_pmx_find_group(struct meson_pinctrl_softc *sc, const char *name)
{
	u_int i;

	for (i = 0; i < sc->conf->ngroups; i++)
		if (strcmp(sc->conf->groups[i].name, name) == 0)
			return (&sc->conf->groups[i]);
	return (NULL);
}

static int
meson_pmx_find_pin(struct meson_pinctrl_softc *sc, const char *name)
{
	u_int i;

	for (i = 0; i < sc->conf->npins; i++)
		if (strcmp(sc->conf->pin_names[i], name) == 0)
			return (i);
	return (-1);
}

/* Select a group; "gpio" functions just release the pins to GPIO. */
static void
meson_pmx_set_group(struct meson_pinctrl_softc *sc,
    const struct meson_pmx_group *g, bool gpio)
{
	u_int i;

	for (i = 0; i < g->npins; i++)
		meson_pmx_release_pin(sc, g->pins[i], g);
	meson_modify(sc, MESON_BLK_MUX, g->reg, 1u << g->bit,
	    gpio ? 0 : 1u << g->bit);
}

enum meson_bias { BIAS_NONE, BIAS_DISABLE, BIAS_PULL_UP, BIAS_PULL_DOWN };

static void
meson_pin_set_bias(struct meson_pinctrl_softc *sc, u_int pin,
    enum meson_bias bias)
{

	if (pin >= sc->conf->ngpio)
		return;
	switch (bias) {
	case BIAS_DISABLE:
		meson_pin_write(sc, pin, MESON_REG_PULLEN, false);
		break;
	case BIAS_PULL_UP:
	case BIAS_PULL_DOWN:
		meson_pin_write(sc, pin, MESON_REG_PULL, bias == BIAS_PULL_UP);
		meson_pin_write(sc, pin, MESON_REG_PULLEN, true);
		break;
	default:
		break;
	}
}

/* Apply one config node: "groups" + "function" and/or "pins", and bias. */
static void
meson_pinctrl_configure_node(struct meson_pinctrl_softc *sc, phandle_t node)
{
	const struct meson_pmx_group *g;
	enum meson_bias bias;
	char *groups, *pins, *function, *p;
	ssize_t glen, plen;
	bool gpio;
	u_int i;
	int pin;

	groups = pins = NULL;
	bias = BIAS_NONE;
	if (OF_hasprop(node, "bias-disable"))
		bias = BIAS_DISABLE;
	else if (OF_hasprop(node, "bias-pull-up"))
		bias = BIAS_PULL_UP;
	else if (OF_hasprop(node, "bias-pull-down"))
		bias = BIAS_PULL_DOWN;

	function = NULL;
	gpio = false;
	if (OF_getprop_alloc(node, "function", (void **)&function) > 0)
		gpio = strncmp(function, "gpio", 4) == 0;

	glen = OF_getprop_alloc(node, "groups", (void **)&groups);
	for (p = groups; glen > 0 && p < groups + glen; p += strlen(p) + 1) {
		g = meson_pmx_find_group(sc, p);
		if (g == NULL) {
			/* Single-pin GPIO groups are named after the pin. */
			pin = meson_pmx_find_pin(sc, p);
			if (pin < 0) {
				device_printf(sc->dev,
				    "unknown pin group \"%s\"\n", p);
				continue;
			}
			MESON_LOCK(sc);
			meson_pmx_release_pin(sc, pin, NULL);
			meson_pin_set_bias(sc, pin, bias);
			MESON_UNLOCK(sc);
			continue;
		}
		MESON_LOCK(sc);
		if (function != NULL)
			meson_pmx_set_group(sc, g, gpio);
		for (i = 0; i < g->npins; i++)
			meson_pin_set_bias(sc, g->pins[i], bias);
		MESON_UNLOCK(sc);
	}

	plen = OF_getprop_alloc(node, "pins", (void **)&pins);
	for (p = pins; plen > 0 && p < pins + plen; p += strlen(p) + 1) {
		pin = meson_pmx_find_pin(sc, p);
		if (pin < 0) {
			device_printf(sc->dev, "unknown pin \"%s\"\n", p);
			continue;
		}
		MESON_LOCK(sc);
		meson_pin_set_bias(sc, pin, bias);
		MESON_UNLOCK(sc);
	}

	OF_prop_free(function);
	OF_prop_free(groups);
	OF_prop_free(pins);
}

static int
meson_pinctrl_configure(device_t dev, phandle_t cfgxref)
{
	struct meson_pinctrl_softc *sc = device_get_softc(dev);
	phandle_t node, child;

	node = OF_node_from_xref(cfgxref);

	/* Properties are read unlocked (they allocate); registers locked. */
	if (OF_hasprop(node, "groups") || OF_hasprop(node, "pins"))
		meson_pinctrl_configure_node(sc, node);
	for (child = OF_child(node); child != 0; child = OF_peer(child))
		meson_pinctrl_configure_node(sc, child);

	return (0);
}

/* ------------------------------------------------------------------ */
/* GPIO                                                                */

static device_t
meson_gpio_get_bus(device_t dev)
{
	struct meson_pinctrl_softc *sc = device_get_softc(dev);

	return (sc->busdev);
}

static int
meson_gpio_pin_max(device_t dev, int *maxpin)
{
	struct meson_pinctrl_softc *sc = device_get_softc(dev);

	*maxpin = sc->conf->ngpio - 1;
	return (0);
}

static int
meson_gpio_pin_getname(device_t dev, uint32_t pin, char *name)
{
	struct meson_pinctrl_softc *sc = device_get_softc(dev);

	if (pin >= sc->conf->ngpio)
		return (EINVAL);
	strlcpy(name, sc->conf->pin_names[pin], GPIOMAXNAME);
	return (0);
}

static int
meson_gpio_pin_getcaps(device_t dev, uint32_t pin, uint32_t *caps)
{
	struct meson_pinctrl_softc *sc = device_get_softc(dev);

	if (pin >= sc->conf->ngpio)
		return (EINVAL);
	*caps = MESON_GPIO_CAPS;
	return (0);
}

static int
meson_gpio_pin_getflags(device_t dev, uint32_t pin, uint32_t *flags)
{
	struct meson_pinctrl_softc *sc = device_get_softc(dev);

	if (pin >= sc->conf->ngpio)
		return (EINVAL);

	MESON_LOCK(sc);
	*flags = meson_pin_read(sc, pin, MESON_REG_DIR) ?
	    GPIO_PIN_INPUT : GPIO_PIN_OUTPUT;
	if (meson_pin_read(sc, pin, MESON_REG_PULLEN))
		*flags |= meson_pin_read(sc, pin, MESON_REG_PULL) ?
		    GPIO_PIN_PULLUP : GPIO_PIN_PULLDOWN;
	MESON_UNLOCK(sc);

	return (0);
}

static int
meson_gpio_pin_setflags(device_t dev, uint32_t pin, uint32_t flags)
{
	struct meson_pinctrl_softc *sc = device_get_softc(dev);

	if (pin >= sc->conf->ngpio)
		return (EINVAL);
	if ((flags & ~MESON_GPIO_CAPS) != 0)
		return (EINVAL);

	MESON_LOCK(sc);
	/* Taking a pin as GPIO takes it away from any peripheral. */
	meson_pmx_release_pin(sc, pin, NULL);
	if (flags & GPIO_PIN_OUTPUT)
		meson_pin_write(sc, pin, MESON_REG_DIR, false);
	else if (flags & GPIO_PIN_INPUT)
		meson_pin_write(sc, pin, MESON_REG_DIR, true);
	if (flags & GPIO_PIN_PULLUP)
		meson_pin_set_bias(sc, pin, BIAS_PULL_UP);
	else if (flags & GPIO_PIN_PULLDOWN)
		meson_pin_set_bias(sc, pin, BIAS_PULL_DOWN);
	else
		meson_pin_set_bias(sc, pin, BIAS_DISABLE);
	MESON_UNLOCK(sc);

	return (0);
}

static int
meson_gpio_pin_get(device_t dev, uint32_t pin, unsigned int *val)
{
	struct meson_pinctrl_softc *sc = device_get_softc(dev);

	if (pin >= sc->conf->ngpio)
		return (EINVAL);

	MESON_LOCK(sc);
	*val = meson_pin_read(sc, pin, MESON_REG_IN);
	MESON_UNLOCK(sc);

	return (0);
}

static int
meson_gpio_pin_set(device_t dev, uint32_t pin, unsigned int val)
{
	struct meson_pinctrl_softc *sc = device_get_softc(dev);

	if (pin >= sc->conf->ngpio)
		return (EINVAL);

	MESON_LOCK(sc);
	meson_pin_write(sc, pin, MESON_REG_OUT, val != 0);
	MESON_UNLOCK(sc);

	return (0);
}

static int
meson_gpio_pin_toggle(device_t dev, uint32_t pin)
{
	struct meson_pinctrl_softc *sc = device_get_softc(dev);

	if (pin >= sc->conf->ngpio)
		return (EINVAL);

	MESON_LOCK(sc);
	meson_pin_write(sc, pin, MESON_REG_OUT,
	    meson_pin_read(sc, pin, MESON_REG_OUT) == 0);
	MESON_UNLOCK(sc);

	return (0);
}

/* gpiobus asks us for the node with gpio-line-names: the bank node. */
static phandle_t
meson_pinctrl_get_node(device_t dev, device_t child)
{
	struct meson_pinctrl_softc *sc = device_get_softc(dev);

	return (sc->bank_node);
}

/* ------------------------------------------------------------------ */
/* Newbus                                                              */

static int
meson_pinctrl_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev))
		return (ENXIO);
	if (ofw_bus_search_compatible(dev, compat_data)->ocd_data == 0)
		return (ENXIO);

	device_set_desc(dev, "Amlogic GXL pin controller");
	return (BUS_PROBE_DEFAULT);
}

/* arm64's memory-mapped bus space tag (arm64/arm64/bus_machdep.c). */
extern bus_space_tag_t fdtbus_bs_tag;

/*
 * Map the bank's register blocks.  The bank's "reg" is in our own address
 * space (the pinctrl node has an identity "ranges"), so hand the raw values
 * to simplebus as our resources and let it translate them.
 *
 * The AO bank's registers sit inside the AO "sys-ctrl" syscon, which has
 * already claimed that range, so a resource allocation conflicts there.
 * In that case map the physical address directly, as a regmap would.
 */
static int
meson_pinctrl_map_blocks(struct meson_pinctrl_softc *sc)
{
	pcell_t acells, scells, *reg;
	uint64_t addr, size;
	bus_addr_t pa;
	bus_size_t psz;
	ssize_t ncells;
	int blk, idx, rid, src;
	u_int i, c;

	if (OF_getencprop(ofw_bus_get_node(sc->dev), "#address-cells", &acells,
	    sizeof(acells)) <= 0)
		acells = 2;
	if (OF_getencprop(ofw_bus_get_node(sc->dev), "#size-cells", &scells,
	    sizeof(scells)) <= 0)
		scells = 2;
	ncells = OF_getencprop_alloc_multi(sc->bank_node, "reg", sizeof(*reg),
	    (void **)&reg);
	if (ncells <= 0)
		return (ENXIO);

	for (blk = 0; blk < MESON_NBLKS; blk++) {
		src = blk;
		/* On the AO bank pull-enable lives in the "pull" registers. */
		if (blk == MESON_BLK_PULLEN && sc->conf->ao) {
			sc->res[blk] = sc->res[MESON_BLK_PULL];
			sc->bst[blk] = sc->bst[MESON_BLK_PULL];
			sc->bsh[blk] = sc->bsh[MESON_BLK_PULL];
			continue;
		}
		if (ofw_bus_find_string_index(sc->bank_node, "reg-names",
		    meson_blk_names[src], &idx) != 0 ||
		    (idx + 1) * (acells + scells) > ncells) {
			device_printf(sc->dev, "no \"%s\" registers\n",
			    meson_blk_names[src]);
			OF_prop_free(reg);
			return (ENXIO);
		}
		i = idx * (acells + scells);
		for (addr = 0, c = 0; c < acells; c++)
			addr = (addr << 32) | reg[i++];
		for (size = 0, c = 0; c < scells; c++)
			size = (size << 32) | reg[i++];

		rid = blk;
		bus_set_resource(sc->dev, SYS_RES_MEMORY, rid, addr, size);
		sc->res[blk] = bus_alloc_resource_any(sc->dev, SYS_RES_MEMORY,
		    &rid, RF_ACTIVE);
		if (sc->res[blk] != NULL) {
			sc->bst[blk] = rman_get_bustag(sc->res[blk]);
			sc->bsh[blk] = rman_get_bushandle(sc->res[blk]);
			continue;
		}
		bus_delete_resource(sc->dev, SYS_RES_MEMORY, rid);
		if (ofw_reg_to_paddr(sc->bank_node, idx, &pa, &psz, NULL) != 0 ||
		    bus_space_map(fdtbus_bs_tag, pa, psz, 0, &sc->bsh[blk]) != 0) {
			device_printf(sc->dev, "cannot map \"%s\" registers\n",
			    meson_blk_names[src]);
			OF_prop_free(reg);
			return (ENXIO);
		}
		sc->bst[blk] = fdtbus_bs_tag;
	}
	OF_prop_free(reg);
	return (0);
}

static int
meson_pinctrl_attach(device_t dev)
{
	struct meson_pinctrl_softc *sc = device_get_softc(dev);
	phandle_t node, child;

	sc->dev = dev;
	sc->conf = (const struct meson_pinctrl_conf *)
	    ofw_bus_search_compatible(dev, compat_data)->ocd_data;
	mtx_init(&sc->mtx, device_get_nameunit(dev), NULL, MTX_SPIN);

	/* The registers and the GPIO controller live on the bank child. */
	node = ofw_bus_get_node(dev);
	sc->bank_node = 0;
	for (child = OF_child(node); child != 0; child = OF_peer(child)) {
		if (OF_hasprop(child, "gpio-controller")) {
			sc->bank_node = child;
			break;
		}
	}
	if (sc->bank_node == 0) {
		device_printf(dev, "no GPIO bank node\n");
		return (ENXIO);
	}
	if (meson_pinctrl_map_blocks(sc) != 0)
		return (ENXIO);

	/* Pin configs are this node's children; GPIO users point at the bank. */
	fdt_pinctrl_register(dev, NULL);
	OF_device_register_xref(OF_xref_from_node(sc->bank_node), dev);

	if (meson_pinctrl_no_tree)
		device_printf(dev, "not applying device tree pin configs\n");
	else
		fdt_pinctrl_configure_tree(dev);

	sc->busdev = gpiobus_add_bus(dev);
	if (sc->busdev == NULL) {
		device_printf(dev, "cannot add gpiobus\n");
		return (ENXIO);
	}
	bus_attach_children(dev);

	return (0);
}

static device_method_t meson_pinctrl_methods[] = {
	DEVMETHOD(device_probe,		meson_pinctrl_probe),
	DEVMETHOD(device_attach,	meson_pinctrl_attach),

	/* GPIO */
	DEVMETHOD(gpio_get_bus,		meson_gpio_get_bus),
	DEVMETHOD(gpio_pin_max,		meson_gpio_pin_max),
	DEVMETHOD(gpio_pin_getname,	meson_gpio_pin_getname),
	DEVMETHOD(gpio_pin_getcaps,	meson_gpio_pin_getcaps),
	DEVMETHOD(gpio_pin_getflags,	meson_gpio_pin_getflags),
	DEVMETHOD(gpio_pin_setflags,	meson_gpio_pin_setflags),
	DEVMETHOD(gpio_pin_get,		meson_gpio_pin_get),
	DEVMETHOD(gpio_pin_set,		meson_gpio_pin_set),
	DEVMETHOD(gpio_pin_toggle,	meson_gpio_pin_toggle),

	/* OFW bus, for the gpiobus child */
	DEVMETHOD(ofw_bus_get_node,	meson_pinctrl_get_node),

	/* fdt_pinctrl */
	DEVMETHOD(fdt_pinctrl_configure, meson_pinctrl_configure),

	DEVMETHOD_END
};

static driver_t meson_pinctrl_driver = {
	"gpio",
	meson_pinctrl_methods,
	sizeof(struct meson_pinctrl_softc),
};

EARLY_DRIVER_MODULE(meson_pinctrl, simplebus, meson_pinctrl_driver, 0, 0,
    BUS_PASS_INTERRUPT + BUS_PASS_ORDER_LATE);
