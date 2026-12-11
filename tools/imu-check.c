/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * imu-check: checks the I2C bus and the INT2 pin the driver uses,
 * through the driver's own QNX platform layer, before and after the
 * ASM330LHH is wired, and reads and writes the chip's registers. See
 * docs/testing.md.
 *
 * Every check prints one "pass:" or "FAIL:" line. The exit status is 0
 * only if every check passed, 1 if one failed and 2 for a usage error or
 * a refused write.
 */

#include <errno.h>
#include <getopt.h>
#include <hw/i2c.h>
#include <signal.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "asm330lhh_reg.h"
#include "imu_qnx.h"
#include "version.h"

/* ST gives the 8-bit read addresses; I2C clients use 7-bit ones. */
#define ADDR_L		(ASM330LHH_I2C_ADD_L >> 1)
#define ADDR_H		(ASM330LHH_I2C_ADD_H >> 1)

#define DEFAULT_I2C	"/dev/i2c1"
#define DEFAULT_ADDR	ADDR_H
#define DEFAULT_GPIO	22u
#define OPTSTRING	"d:a:g:f"
#define GPIO_EVENT_PATH "/dev/gpio/msg"
#define MISSING_PATH	"/dev/imu-check-missing"

/* The highest register address (ASM330LHH datasheet, register map). */
#define REG_LAST ASM330LHH_FIFO_DATA_OUT_Z_H
/* One FIFO word: the tag and six data bytes (AN5296 §7). */
#define FIFO_WORD_LEN \
	(ASM330LHH_FIFO_DATA_OUT_Z_H - ASM330LHH_FIFO_DATA_OUT_TAG + 1)
/* The FIFO holds at most this many words (AN5296 §7). */
#define FIFO_WORDS_MAX 512u
/*
 * Writing this to TIMESTAMP2 resets the timestamp counter, the only
 * write that register takes (AN5296 §6).
 */
#define TIMESTAMP_RESET 0xaa
/* TAG_SENSOR is five bits (FIFO_DATA_OUT_TAG). */
#define TAG_SENSORS 32

/* Pull changes each way the gpio check makes. */
#define GPIO_FLIPS 10
/*
 * Longest wait for an event that should come at once, and how long to
 * watch for one that should not come at all. Generous, since they only
 * bound the wait.
 */
#define EVENT_WAIT_MS 100
#define QUIET_WAIT_MS 20
/* Timer period for the events check, and how long to wait for a path. */
#define TIMER_MS     10
#define PATH_WAIT_MS 300

enum reg_kind {
	REG_RESERVED,
	REG_RW,
	REG_RO,
	REG_FIFO, /* read-only, and reading it takes words out of the FIFO */
};

/* The register map (ASM330LHH datasheet, register address map). */
static const struct {
	uint8_t first;
	uint8_t last;
	enum reg_kind kind;
} reg_map[] = {
	{ ASM330LHH_PIN_CTRL, ASM330LHH_PIN_CTRL, REG_RW },
	{ ASM330LHH_FIFO_CTRL1, ASM330LHH_INT2_CTRL, REG_RW },
	{ ASM330LHH_WHO_AM_I, ASM330LHH_WHO_AM_I, REG_RO },
	{ ASM330LHH_CTRL1_XL, ASM330LHH_CTRL10_C, REG_RW },
	{ ASM330LHH_ALL_INT_SRC, ASM330LHH_WAKE_UP_SRC, REG_RO },
	{ ASM330LHH_D6D_SRC, ASM330LHH_STATUS_REG, REG_RO },
	{ ASM330LHH_OUT_TEMP_L, ASM330LHH_OUTZ_H_A, REG_RO },
	{ ASM330LHH_FIFO_STATUS1, ASM330LHH_FIFO_STATUS2, REG_RO },
	{ ASM330LHH_TIMESTAMP0, ASM330LHH_TIMESTAMP3, REG_RO },
	{ ASM330LHH_INT_CFG0, ASM330LHH_INT_CFG0, REG_RW },
	{ ASM330LHH_INT_CFG1, ASM330LHH_THS_6D, REG_RW },
	{ ASM330LHH_WAKE_UP_THS, ASM330LHH_MD2_CFG, REG_RW },
	{ ASM330LHH_INTERNAL_FREQ_FINE, ASM330LHH_INTERNAL_FREQ_FINE, REG_RO },
	{ ASM330LHH_X_OFS_USR, ASM330LHH_Z_OFS_USR, REG_RW },
	{ ASM330LHH_FIFO_DATA_OUT_TAG, ASM330LHH_FIFO_DATA_OUT_Z_H, REG_FIFO },
};
#define NREG_MAP (sizeof(reg_map) / sizeof(reg_map[0]))

struct opts {
	const char *i2c;
	unsigned int addr;
	unsigned int gpio;
	bool fifo; /* dump: read the FIFO output registers too */
};

static int failures;

static void check(bool ok, const char *fmt, ...)
    __attribute__((format(printf, 2, 3)));

static void
check(bool ok, const char *fmt, ...)
{
	va_list ap;

	printf("%s: ", ok ? "pass" : "FAIL");
	va_start(ap, fmt);
	vprintf(fmt, ap);
	va_end(ap);
	putchar('\n');
	if (!ok)
		failures++;
}

static const char *
err_str(int error)
{
	return (error == 0 ? "ok" : strerror(error));
}

static _Noreturn void usage(void);

static unsigned long
number(const char *s, unsigned long min, unsigned long max)
{
	unsigned long v;
	char *end;

	errno = 0;
	v = strtoul(s, &end, 0);
	if (errno != 0 || end == s || *end != '\0' || v < min || v > max)
		usage();
	return (v);
}

static enum reg_kind
reg_kind(unsigned int reg)
{
	size_t i;

	for (i = 0; i < NREG_MAP; i++)
		if (reg >= reg_map[i].first && reg <= reg_map[i].last)
			return (reg_map[i].kind);
	return (REG_RESERVED);
}

static struct imu_qnx *
create(void)
{
	struct imu_qnx *q;
	int error;

	error = imu_qnx_create(&q, SIGEV_PULSE_PRIO_INHERIT);
	if (error != 0) {
		fprintf(stderr, "imu-check: %s\n", strerror(error));
		exit(1);
	}
	return (q);
}

static bool
i2c_open(struct imu_qnx *q, const struct opts *o)
{
	int error;

	error = imu_qnx_i2c_open(q, o->i2c, (uint8_t)o->addr);
	check(error == 0, "open %s: %s", o->i2c, err_str(error));
	return (error == 0);
}

/* A failed transfer, with what the I2C driver said about it. */
static void
bus_fail(struct imu_qnx *q, const struct opts *o, const char *what, int error)
{
	check(false, "%s at 0x%02x on %s: %s (errno %d, I2C status 0x%x)", what,
	    o->addr, o->i2c, strerror(error), error, imu_qnx_i2c_status(q));
}

static void
print_bytes(const uint8_t *buf, size_t len)
{
	size_t i;

	for (i = 0; i < len; i++)
		printf("%s%02x", i % 16 == 0 ? (i == 0 ? "" : "\n") : " ",
		    buf[i]);
	if (len > 0)
		putchar('\n');
}

static void
print_bits(uint32_t v, const uint32_t *bits, const char *const *names, size_t n)
{
	size_t i;

	for (i = 0; i < n; i++)
		if ((v & bits[i]) != 0)
			printf(" %s", names[i]);
}

static int
cmd_info(const struct opts *o, int argc, char **argv)
{
	static const uint32_t speed_bits[] = { I2C_SPEED_STANDARD,
		I2C_SPEED_FAST, I2C_SPEED_HIGH };
	static const char *const speed_names[] = { "standard", "fast", "high" };
	static const uint32_t addr_bits[] = { I2C_ADDRFMT_7BIT,
		I2C_ADDRFMT_10BIT };
	static const char *const addr_names[] = { "7-bit", "10-bit" };
	struct imu_qnx_i2c_info info;
	struct imu_qnx *q;
	int error;

	(void)argv;
	if (argc != 0)
		usage();
	q = create();
	if (!i2c_open(q, o))
		goto out;
	error = imu_qnx_i2c_info(q, &info);
	if (error == 0) {
		printf("speed modes: 0x%x", info.speed_mode);
		print_bits(info.speed_mode, speed_bits, speed_names, 3);
		printf("\naddress modes: 0x%x", info.addr_mode);
		print_bits(info.addr_mode, addr_bits, addr_names, 2);
		printf("\ncapabilities: 0x%x, stop forced between messages: "
		       "%s\n",
		    info.caps,
		    (info.caps & I2C_CAPS_FORCE_STOP) != 0 ? "yes" : "no");
		printf("verbosity: %u\n", info.verbosity);
	}
	check(error == 0, "read I2C driver information: %s", err_str(error));
out:
	imu_qnx_destroy(q);
	return (0);
}

static int
cmd_probe(const struct opts *o, int argc, char **argv)
{
	struct imu_qnx *q;
	uint8_t id;
	int error;

	(void)argv;
	if (argc != 0)
		usage();
	q = create();
	if (!i2c_open(q, o))
		goto out;
	error = imu_qnx_bus_ops.read(q, ASM330LHH_WHO_AM_I, &id, 1);
	if (error != 0) {
		bus_fail(q, o, error == EIO ? "no answer" : "read WHO_AM_I",
		    error);
		goto out;
	}
	/*
	 * Other ST parts answer with the same WHO_AM_I value, so this
	 * proves an ST IMU of this family, not the part.
	 */
	check(id == ASM330LHH_ID,
	    "WHO_AM_I at 0x%02x on %s: 0x%02x, want 0x%02x", o->addr, o->i2c,
	    id, ASM330LHH_ID);
out:
	imu_qnx_destroy(q);
	return (0);
}

/*
 * Reads every register in the map one at a time, so that the dump does
 * not depend on the address increment (ASM330LHH datasheet, CTRL3_C
 * IF_INC). The FIFO output registers are read as one word with -f only:
 * reading them takes a word out of the FIFO.
 */
static int
cmd_dump(const struct opts *o, int argc, char **argv)
{
	uint8_t regs[REG_LAST + 1];
	bool have[REG_LAST + 1];
	enum reg_kind kind;
	struct imu_qnx *q;
	unsigned int n, reg;
	int error;

	(void)argv;
	if (argc != 0)
		usage();
	q = create();
	if (!i2c_open(q, o))
		goto out;
	memset(have, 0, sizeof(have));
	n = 0;
	for (reg = 0; reg <= REG_LAST; reg++) {
		kind = reg_kind(reg);
		if (kind == REG_RESERVED || (kind == REG_FIFO && !o->fifo))
			continue;
		if (kind == REG_FIFO) {
			if (reg != ASM330LHH_FIFO_DATA_OUT_TAG)
				continue;
			error = imu_qnx_bus_ops.read(q, (uint8_t)reg,
			    &regs[reg], FIFO_WORD_LEN);
			if (error == 0)
				memset(&have[reg], 1, FIFO_WORD_LEN);
			n += FIFO_WORD_LEN;
		} else {
			error = imu_qnx_bus_ops.read(q, (uint8_t)reg,
			    &regs[reg], 1);
			have[reg] = true;
			n++;
		}
		if (error != 0) {
			bus_fail(q, o, "read the registers", error);
			goto out;
		}
	}
	printf("    ");
	for (reg = 0; reg < 16; reg++)
		printf(" %x ", reg);
	for (reg = 0; reg <= REG_LAST; reg++) {
		if (reg % 16 == 0)
			printf("\n%02x: ", reg);
		kind = reg_kind(reg);
		if (have[reg])
			printf("%02x ", regs[reg]);
		else if (kind == REG_FIFO)
			printf("-- ");
		else
			printf(".. ");
	}
	printf("\n(.. reserved, -- FIFO output, read with -f)\n");
	check(true, "read %u registers at 0x%02x on %s", n, o->addr, o->i2c);
out:
	imu_qnx_destroy(q);
	return (0);
}

static int
cmd_read(const struct opts *o, int argc, char **argv)
{
	unsigned int len, reg;
	struct imu_qnx *q;
	uint8_t *buf;
	char what[48];
	int error;

	if (argc < 1 || argc > 2)
		usage();
	reg = (unsigned int)number(argv[0], 0, REG_LAST);
	len = argc == 2 ? (unsigned int)number(argv[1], 1, IMU_QNX_XFER_MAX) :
			  1;
	buf = malloc(len);
	if (buf == NULL) {
		fprintf(stderr, "imu-check: %s\n", strerror(ENOMEM));
		exit(1);
	}
	q = create();
	if (!i2c_open(q, o))
		goto out;
	snprintf(what, sizeof(what), "read %u byte%s from 0x%02x", len,
	    len == 1 ? "" : "s", reg);
	error = imu_qnx_bus_ops.read(q, (uint8_t)reg, buf, len);
	if (error != 0) {
		bus_fail(q, o, what, error);
		goto out;
	}
	print_bytes(buf, len);
	check(true, "%s at 0x%02x on %s", what, o->addr, o->i2c);
out:
	imu_qnx_destroy(q);
	free(buf);
	return (0);
}

/*
 * Writes one register of the map that takes writes. Reserved registers
 * must not be written (ASM330LHH datasheet, register map), and writes to
 * output registers have no use, so those are refused before the bus.
 */
static int
cmd_write(const struct opts *o, int argc, char **argv)
{
	struct imu_qnx *q;
	unsigned int reg;
	uint8_t back, val;
	char what[32];
	int error;

	if (argc != 2)
		usage();
	reg = (unsigned int)number(argv[0], 0, REG_LAST);
	val = (uint8_t)number(argv[1], 0, 0xff);
	if (reg_kind(reg) != REG_RW &&
	    !(reg == ASM330LHH_TIMESTAMP2 && val == TIMESTAMP_RESET)) {
		fprintf(stderr, "imu-check: 0x%02x is %s; not written\n", reg,
		    reg_kind(reg) == REG_RESERVED ? "reserved" : "read-only");
		exit(2);
	}
	q = create();
	if (!i2c_open(q, o))
		goto out;
	snprintf(what, sizeof(what), "write 0x%02x to 0x%02x", val, reg);
	error = imu_qnx_bus_ops.write(q, (uint8_t)reg, &val, 1);
	if (error != 0) {
		bus_fail(q, o, what, error);
		goto out;
	}
	check(true, "%s at 0x%02x on %s", what, o->addr, o->i2c);
	/* Some bits clear themselves (CTRL3_C BOOT and SW_RESET). */
	if (imu_qnx_bus_ops.read(q, (uint8_t)reg, &back, 1) == 0)
		printf("read back: 0x%02x\n", back);
out:
	imu_qnx_destroy(q);
	return (0);
}

static const char *
tag_name(unsigned int tag)
{
	switch (tag) {
	case ASM330LHH_GYRO_NC_TAG:
		return ("gyro");
	case ASM330LHH_XL_NC_TAG:
		return ("accel");
	case ASM330LHH_TEMPERATURE_TAG:
		return ("temperature");
	case ASM330LHH_TIMESTAMP_TAG:
		return ("timestamp");
	case ASM330LHH_CFG_CHANGE_TAG:
		return ("config change");
	default:
		return (NULL);
	}
}

/* Counts the words of each sensor tag (AN5296 §7, FIFO_DATA_OUT_TAG). */
static void
print_tags(const uint8_t *buf, unsigned int words)
{
	asm330lhh_fifo_data_out_tag_t tag;
	unsigned int count[TAG_SENSORS], i;
	const char *name;

	memset(count, 0, sizeof(count));
	for (i = 0; i < words; i++) {
		memcpy(&tag, &buf[i * FIFO_WORD_LEN], 1);
		count[tag.tag_sensor]++;
	}
	for (i = 0; i < TAG_SENSORS; i++) {
		if (count[i] == 0)
			continue;
		name = tag_name(i);
		if (name != NULL)
			printf("%s: %u\n", name, count[i]);
		else
			printf("tag 0x%02x: %u\n", i, count[i]);
	}
}

/*
 * Reads words FIFO words in one transfer, as the driver's drain does. A
 * transfer longer than the I2C framework takes must be refused by the
 * platform layer before anything is sent.
 */
static int
cmd_burst(const struct opts *o, int argc, char **argv)
{
	unsigned int words;
	struct imu_qnx *q;
	uint8_t *buf;
	size_t len;
	char what[48];
	int error;

	if (argc != 1)
		usage();
	words = (unsigned int)number(argv[0], 1, IMU_QNX_XFER_MAX);
	len = (size_t)words * FIFO_WORD_LEN;
	buf = malloc(len);
	if (buf == NULL) {
		fprintf(stderr, "imu-check: %s\n", strerror(ENOMEM));
		exit(1);
	}
	q = create();
	if (!i2c_open(q, o))
		goto out;
	printf("%u words: %zu bytes, %s the %d bytes of one transfer%s\n",
	    words, len, len <= IMU_QNX_XFER_MAX ? "within" : "more than",
	    IMU_QNX_XFER_MAX,
	    words > FIFO_WORDS_MAX ? "; more than the FIFO holds" : "");
	error = imu_qnx_bus_ops.read(q, ASM330LHH_FIFO_DATA_OUT_TAG, buf, len);
	if (len > IMU_QNX_XFER_MAX) {
		check(error == EMSGSIZE, "%zu bytes refused before the bus: %s",
		    len, error == 0 ? "it was sent" : strerror(error));
		goto out;
	}
	snprintf(what, sizeof(what), "read %u FIFO word%s", words,
	    words == 1 ? "" : "s");
	if (error != 0) {
		bus_fail(q, o, what, error);
		goto out;
	}
	print_tags(buf, words);
	check(true, "%s at 0x%02x on %s", what, o->addr, o->i2c);
out:
	imu_qnx_destroy(q);
	free(buf);
	return (0);
}

/* Throws away events that are left over. */
static void
drain(struct imu_qnx *q)
{
	enum imu_qnx_event ev;

	while (imu_qnx_wait(q, QUIET_WAIT_MS, &ev) == 0)
		;
}

/*
 * Sets the pull on INT2 and counts in *events the INT events that arrive
 * within wait_ms, and in *levels a read of INT2 that follows the pull.
 */
static int
flip(struct imu_qnx *q, enum imu_qnx_pull pull, uint32_t wait_ms,
    unsigned int *events, unsigned int *levels)
{
	enum imu_qnx_event ev;
	bool high;
	int error;

	error = imu_qnx_pull(q, pull);
	if (error != 0)
		return (error);
	while (imu_qnx_wait(q, wait_ms, &ev) == 0) {
		if (ev == IMU_QNX_EV_INT) {
			(*events)++;
			break;
		}
	}
	error = imu_qnx_int_level(q, &high);
	if (error != 0)
		return (error);
	if (high == (pull == IMU_QNX_PULL_UP))
		(*levels)++;
	return (0);
}

/*
 * With nothing driving the pin, its pull sets its level, so a change of
 * the pull from down to up is a rising edge the event path must report,
 * and one from up to down a falling edge it must not.
 */
static int
cmd_gpio(const struct opts *o, int argc, char **argv)
{
	unsigned int down_ev, levels, up_ev;
	struct imu_qnx *q;
	bool high;
	int error, i;

	(void)argv;
	if (argc != 0)
		usage();
	q = create();
	error = imu_qnx_gpio_open(q, o->gpio);
	check(error == 0, "take GPIO%u as an input with a pull-down: %s",
	    o->gpio, err_str(error));
	if (error != 0)
		goto out;
	error = imu_qnx_int_level(q, &high);
	check(error == 0 && !high, "GPIO%u reads low: %s", o->gpio,
	    error != 0 ? strerror(error) :
		high   ? "high, something drives the pin" :
			 "ok");
	if (error != 0)
		goto out;

	error = imu_qnx_int_arm(q, true);
	check(error == 0, "arm rising edges on GPIO%u: %s", o->gpio,
	    error == EBUSY ? "another rpi_gpio client has the pin" :
			     err_str(error));
	if (error != 0)
		goto out;
	drain(q);
	up_ev = down_ev = levels = 0;
	for (i = 0; i < GPIO_FLIPS && error == 0; i++) {
		error = flip(q, IMU_QNX_PULL_UP, EVENT_WAIT_MS, &up_ev,
		    &levels);
		if (error == 0)
			error = flip(q, IMU_QNX_PULL_DOWN, QUIET_WAIT_MS,
			    &down_ev, &levels);
	}
	check(error == 0, "change the pull on GPIO%u: %s", o->gpio,
	    err_str(error));
	check(up_ev == GPIO_FLIPS, "GPIO%u rising edges seen: %u of %u",
	    o->gpio, up_ev, GPIO_FLIPS);
	check(down_ev == 0, "events on falling edges: %u", down_ev);
	check(levels == 2 * GPIO_FLIPS, "GPIO%u follows its pull: %u of %u",
	    o->gpio, levels, 2 * GPIO_FLIPS);
	if (error != 0)
		goto out;

	error = imu_qnx_int_arm(q, false);
	check(error == 0, "disarm GPIO%u: %s", o->gpio, err_str(error));
	if (error != 0)
		goto out;
	drain(q);
	up_ev = levels = 0;
	for (i = 0; i < GPIO_FLIPS && error == 0; i++) {
		error = flip(q, IMU_QNX_PULL_UP, QUIET_WAIT_MS, &up_ev,
		    &levels);
		if (error == 0)
			error = flip(q, IMU_QNX_PULL_DOWN, QUIET_WAIT_MS,
			    &up_ev, &levels);
	}
	check(error == 0 && up_ev == 0, "events while disarmed: %u (%s)", up_ev,
	    err_str(error));
out:
	/* Gives the pin back with its pull-down and its old function. */
	imu_qnx_destroy(q);
	return (0);
}

static void
expect_event(struct imu_qnx *q, enum imu_qnx_event want, const char *name)
{
	enum imu_qnx_event ev;
	int error;

	error = imu_qnx_wait(q, EVENT_WAIT_MS, &ev);
	check(error == 0 && ev == want, "%s event: %s", name,
	    error != 0	   ? strerror(error) :
		ev == want ? "ok" :
			     "wrong event");
}

static void
send_and_expect(struct imu_qnx *q, enum imu_qnx_event ev, const char *name)
{
	int error;

	error = imu_qnx_send(q, ev);
	check(error == 0, "send %s: %s", name, err_str(error));
	expect_event(q, ev, name);
}

static int
cmd_events(const struct opts *o, int argc, char **argv)
{
	enum imu_qnx_event ev;
	struct imu_qnx *q;
	int error;

	(void)argv;
	if (argc != 0)
		usage();
	error = imu_qnx_wait_path(o->i2c, PATH_WAIT_MS);
	check(error == 0, "wait for %s: %s", o->i2c, err_str(error));
	error = imu_qnx_wait_path(GPIO_EVENT_PATH, PATH_WAIT_MS);
	check(error == 0, "wait for " GPIO_EVENT_PATH ": %s", err_str(error));
	error = imu_qnx_wait_path(MISSING_PATH, PATH_WAIT_MS);
	check(error == ETIMEDOUT, "wait for a path that does not exist: %s",
	    err_str(error));

	q = create();
	error = imu_qnx_wait(q, QUIET_WAIT_MS, &ev);
	check(error == ETIMEDOUT, "wait with nothing sent: %s",
	    error == 0 ? "got an event" : strerror(error));

	send_and_expect(q, IMU_QNX_EV_STOP, "stop");
	send_and_expect(q, IMU_QNX_EV_INT, "INT");
	send_and_expect(q, IMU_QNX_EV_DRAIN, "drain");
	send_and_expect(q, IMU_QNX_EV_CMD, "command");
	error = imu_qnx_send(q, (enum imu_qnx_event)(IMU_QNX_EV_SIMTICK + 1));
	check(error == EINVAL, "send an event that does not exist: %s",
	    err_str(error));

	error = imu_qnx_poll_start(q, TIMER_MS);
	check(error == 0, "start poll timer: %s", err_str(error));
	expect_event(q, IMU_QNX_EV_POLL, "first poll");
	expect_event(q, IMU_QNX_EV_POLL, "second poll");
	error = imu_qnx_poll_stop(q);
	check(error == 0, "stop poll timer: %s", err_str(error));
	drain(q);
	error = imu_qnx_wait(q, 2 * TIMER_MS, &ev);
	check(error == ETIMEDOUT, "wait after the poll timer stopped: %s",
	    error == 0 ? "got an event" : strerror(error));

	error = imu_qnx_tick_start(q, TIMER_MS);
	check(error == 0, "start tick timer: %s", err_str(error));
	expect_event(q, IMU_QNX_EV_TICK, "first tick");
	expect_event(q, IMU_QNX_EV_TICK, "second tick");
	imu_qnx_destroy(q);

	q = create();
	error = imu_qnx_simtick_start(q, TIMER_MS);
	check(error == 0, "start simulator timer: %s", err_str(error));
	expect_event(q, IMU_QNX_EV_SIMTICK, "first simulator tick");
	expect_event(q, IMU_QNX_EV_SIMTICK, "second simulator tick");
	imu_qnx_destroy(q);
	return (0);
}

static const struct {
	const char *name;
	int (*fn)(const struct opts *, int, char **);
	const char *args;
	const char *help;
} cmds[] = {
	{ "info", cmd_info, "", "show what the I2C driver reports" },
	{ "probe", cmd_probe, "", "read WHO_AM_I" },
	{ "dump", cmd_dump, "", "print the registers (FIFO output with -f)" },
	{ "read", cmd_read, " reg [n]", "print n bytes from register reg on" },
	{ "write", cmd_write, " reg val", "write one register" },
	{ "burst", cmd_burst, " n", "read n FIFO words in one transfer" },
	{ "gpio", cmd_gpio, "", "nothing on INT2: pull changes raise events" },
	{ "events", cmd_events, "", "the driver's timer and sent events" },
};
#define NCMDS (sizeof(cmds) / sizeof(cmds[0]))

static _Noreturn void
usage(void)
{
	char name[24];
	size_t i;

	fprintf(stderr,
	    "imu-check %s\n"
	    "usage: imu-check [options] command [arguments]\n"
	    "  -d, --i2c path   I2C device (default " DEFAULT_I2C ")\n"
	    "  -a, --addr addr  ASM330LHH address, 0x%02x or 0x%02x "
	    "(default 0x%02x)\n"
	    "  -g, --gpio gpio  INT2 pin (default %u)\n"
	    "  -f, --fifo       dump: read one FIFO word too\n"
	    "commands:\n",
	    IMU_VERSION, ADDR_L, ADDR_H, DEFAULT_ADDR, DEFAULT_GPIO);
	for (i = 0; i < NCMDS; i++) {
		snprintf(name, sizeof(name), "%s%s", cmds[i].name,
		    cmds[i].args);
		fprintf(stderr, "  %-15s  %s\n", name, cmds[i].help);
	}
	exit(2);
}

int
main(int argc, char **argv)
{
	static const struct option longopts[] = {
		{ "i2c", required_argument, NULL, 'd' },
		{ "addr", required_argument, NULL, 'a' },
		{ "gpio", required_argument, NULL, 'g' },
		{ "fifo", no_argument, NULL, 'f' },
		{ NULL, 0, NULL, 0 },
	};
	struct opts o;
	size_t i;
	int c;

	o.i2c = DEFAULT_I2C;
	o.addr = DEFAULT_ADDR;
	o.gpio = DEFAULT_GPIO;
	o.fifo = false;
	while ((c = getopt_long(argc, argv, OPTSTRING, longopts, NULL)) != -1) {
		switch (c) {
		case 'd':
			o.i2c = optarg;
			break;
		case 'a':
			/*
			 * The bus is shared with other devices: only the two
			 * addresses the ASM330LHH can have are allowed.
			 */
			o.addr = (unsigned int)number(optarg, 0, 0x7f);
			if (o.addr != ADDR_L && o.addr != ADDR_H)
				usage();
			break;
		case 'g':
			o.gpio = (unsigned int)number(optarg, 0, UINT32_MAX);
			break;
		case 'f':
			o.fifo = true;
			break;
		default:
			usage();
		}
	}
	if (optind >= argc)
		usage();

	setvbuf(stdout, NULL, _IOLBF, 0);
	for (i = 0; i < NCMDS; i++) {
		if (strcmp(argv[optind], cmds[i].name) == 0) {
			cmds[i].fn(&o, argc - optind - 1, argv + optind + 1);
			return (failures == 0 ? 0 : 1);
		}
	}
	usage();
}
