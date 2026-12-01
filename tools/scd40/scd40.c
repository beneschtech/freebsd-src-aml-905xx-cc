/*
 * scd40 - read a Sensirion SCD40/SCD41 CO2 sensor over FreeBSD iic(4).
 *
 *   cc -O2 -o scd40 scd40.c
 *   ./scd40 [-f /dev/iic0] [-1]
 *
 * Prints the serial number, then CO2 (ppm), temperature (C) and relative
 * humidity (%) every 5 seconds.  -1 prints one reading and exits.
 *
 * The SCD4x protocol: 16-bit commands, big-endian; every 16-bit word the
 * sensor returns is followed by a CRC-8 (poly 0x31, init 0xff).
 */

#include <sys/types.h>
#include <sys/ioctl.h>

#include <dev/iicbus/iic.h>

#include <err.h>
#include <fcntl.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#define	SCD40_ADDR		0x62

#define	CMD_START_PERIODIC	0x21b1
#define	CMD_READ_MEASUREMENT	0xec05
#define	CMD_STOP_PERIODIC	0x3f86
#define	CMD_GET_SERIAL		0x3682
#define	CMD_DATA_READY		0xe4b8

static int fd;

static uint8_t
crc8(const uint8_t *p, int n)
{
	uint8_t crc = 0xff;
	int i, b;

	for (i = 0; i < n; i++) {
		crc ^= p[i];
		for (b = 0; b < 8; b++)
			crc = (crc & 0x80) ? (crc << 1) ^ 0x31 : crc << 1;
	}
	return (crc);
}

static int
xfer(uint8_t *buf, int len, bool rd)
{
	struct iic_msg msg;
	struct iic_rdwr_data rw;

	msg.slave = SCD40_ADDR << 1;
	msg.flags = rd ? IIC_M_RD : IIC_M_WR;
	msg.len = len;
	msg.buf = buf;
	rw.msgs = &msg;
	rw.nmsgs = 1;
	return (ioctl(fd, I2CRDWR, &rw));
}

static int
command(uint16_t cmd)
{
	uint8_t b[2] = { cmd >> 8, cmd & 0xff };

	return (xfer(b, 2, false));
}

/* Send a command, wait, read nwords 16-bit words (CRC-checked). */
static int
read_words(uint16_t cmd, int delay_ms, uint16_t *words, int nwords)
{
	uint8_t b[3 * 9];
	int i;

	if (command(cmd) != 0)
		return (-1);
	usleep(delay_ms * 1000);
	if (xfer(b, 3 * nwords, true) != 0)
		return (-1);
	for (i = 0; i < nwords; i++) {
		if (crc8(&b[3 * i], 2) != b[3 * i + 2]) {
			warnx("CRC error in word %d", i);
			return (-1);
		}
		words[i] = (b[3 * i] << 8) | b[3 * i + 1];
	}
	return (0);
}

int
main(int argc, char **argv)
{
	const char *dev = "/dev/iic0";
	uint16_t w[3];
	bool once = false;
	int ch;

	while ((ch = getopt(argc, argv, "f:1")) != -1) {
		switch (ch) {
		case 'f':
			dev = optarg;
			break;
		case '1':
			once = true;
			break;
		default:
			fprintf(stderr, "usage: scd40 [-f /dev/iicN] [-1]\n");
			return (1);
		}
	}

	if ((fd = open(dev, O_RDWR)) < 0)
		err(1, "%s", dev);

	/* In case a previous run left it measuring; it ignores
	 * most commands while in periodic mode. */
	(void)command(CMD_STOP_PERIODIC);
	usleep(500 * 1000);

	if (read_words(CMD_GET_SERIAL, 1, w, 3) != 0)
		err(1, "no answer from SCD40 at 0x%02x", SCD40_ADDR);
	printf("SCD40 serial %04x%04x%04x\n", w[0], w[1], w[2]);

	if (command(CMD_START_PERIODIC) != 0)
		err(1, "start_periodic_measurement");
	printf("measuring (first result in ~5 s)\n");

	for (;;) {
		sleep(5);
		if (read_words(CMD_DATA_READY, 1, w, 1) != 0) {
			warn("data ready");
			continue;
		}
		if ((w[0] & 0x7ff) == 0)
			continue;
		if (read_words(CMD_READ_MEASUREMENT, 1, w, 3) != 0) {
			warn("read_measurement");
			continue;
		}
		printf("CO2 %4u ppm  T %5.1f C  RH %5.1f %%\n", w[0],
		    -45.0 + 175.0 * w[1] / 65535.0, 100.0 * w[2] / 65535.0);
		fflush(stdout);
		if (once)
			break;
	}
	(void)command(CMD_STOP_PERIODIC);
	close(fd);
	return (0);
}
