/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Tests of the option parser (src/imu_opts.c): the defaults, every
 * option with good and bad values, grouping, and the checks across
 * options. Bad options must name themselves in the message.
 */

#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "imu.h"
#include "imu_log.h"
#include "imu_opts.h"
#include "t.h"

#define MAX_ARGS 40

static struct imu_opts o;
static char msg[160];

void
imu_log(int level, const char *fmt, ...)
{
	(void)level;
	(void)fmt;
}

/* Parses the words of line (split at spaces) after a program name. */
static int
parse(const char *line)
{
	static char buf[256];
	char *argv[MAX_ARGS + 1], *p;
	int argc;

	imu_opts_default(&o);
	(void)snprintf(buf, sizeof(buf), "%s", line);
	argc = 0;
	argv[argc++] = "imu-asm330lhh";
	for (p = strtok(buf, " "); p != NULL && argc < MAX_ARGS;
	     p = strtok(NULL, " "))
		argv[argc++] = p;
	argv[argc] = NULL;
	return (imu_opts_parse(&o, argc, argv, msg, sizeof(msg)));
}

static void
test_defaults(void)
{
	if (!T_EQ_U32(parse(""), 0))
		t_diag("%s", msg);
	T_ASSERT(strcmp(o.i2c_path, "/dev/i2c1") == 0);
	T_EQ_U32(o.addr, 0x6b);
	T_EQ_I64(o.gpio, 22);
	T_ASSERT(strcmp(o.path, "/dev/imu0") == 0);
	T_ASSERT(o.part == &imu_part_asm330lhh);
	T_EQ_U32(o.cfg.size, sizeof(struct imu_config));
	T_EQ_U32(o.cfg.odr_mhz, 104000);
	T_EQ_U32(o.cfg.accel_fs_g, 4);
	T_EQ_U32(o.cfg.gyro_fs_dps, 500);
	T_EQ_U32(o.cfg.watermark, 30);
	T_EQ_U32(o.cfg.temp_mhz, 1600);
	T_EQ_U32(o.cfg.ts_decimation, 1);
	T_EQ_U32(o.burst, 32);
	T_EQ_U32(o.ring, 1024);
	T_EQ_U32(o.mode, 0644);
	T_ASSERT(!o.drop);
	T_EQ_I64(o.prio, 21);
	T_EQ_U32(o.backend, IMU_BACKEND_I2C);
	T_ASSERT(o.script == NULL);
	T_ASSERT(o.ctl == NULL);
	T_EQ_I64(o.verbose, 0);
	T_EQ_U32(msg[0], 0);
}

static void
test_good_values(void)
{
	if (!T_EQ_U32(parse("-d /dev/i2c3 -a 0x6a -g none -n /dev/imu1 "
			    "-p asm330lhh -r 12.5 -A 16 -G 4000 -w 511 -T 0 "
			    "-t 32 -B 512 -q 65536 -m 0440 -P 63"),
		0)) {
		t_diag("%s", msg);
		return;
	}
	T_ASSERT(strcmp(o.i2c_path, "/dev/i2c3") == 0);
	T_EQ_U32(o.addr, 0x6a);
	T_EQ_I64(o.gpio, IMU_OPTS_NO_GPIO);
	T_ASSERT(strcmp(o.path, "/dev/imu1") == 0);
	T_EQ_U32(o.cfg.odr_mhz, 12500);
	T_EQ_U32(o.cfg.accel_fs_g, 16);
	T_EQ_U32(o.cfg.gyro_fs_dps, 4000);
	T_EQ_U32(o.cfg.watermark, 511);
	T_EQ_U32(o.cfg.temp_mhz, 0);
	T_EQ_U32(o.cfg.ts_decimation, 32);
	T_EQ_U32(o.burst, 512);
	T_EQ_U32(o.ring, 65536);
	T_EQ_U32(o.mode, 0440);
	T_EQ_I64(o.prio, 63);

	T_EQ_U32(parse("-r 416 -T 52 -g 0 -a 0x6B -q 64 -B 1 -w 1 -t 8"), 0);
	T_EQ_U32(o.cfg.odr_mhz, 416000);
	T_EQ_U32(o.cfg.temp_mhz, 52000);
	T_EQ_I64(o.gpio, 0);
	T_EQ_U32(o.addr, 0x6b);
	T_EQ_U32(o.ring, 64);
	T_EQ_U32(parse("-r 26.000 -T 12.5 -g 27"), 0);
	T_EQ_U32(o.cfg.odr_mhz, 26000);
	T_EQ_U32(o.cfg.temp_mhz, 12500);
	T_EQ_I64(o.gpio, 27);
	T_EQ_U32(parse("-r 52 -T 1.6"), 0);
	T_EQ_U32(o.cfg.temp_mhz, 1600);
}

/* Every bad value is refused with a message that names the option. */
static void
test_bad_values(void)
{
	static const struct {
		const char *line;
		const char *starts;
	} c[] = {
		{ "-d dev/i2c1", "-d dev/i2c1:" },
		{ "-d /", "-d /:" },
		{ "-d /dev/a-very-long-i2c-device-name", "-d /dev/a-very" },
		{ "-a 0x5d", "-a 0x5d: must be 0x6a or 0x6b" },
		{ "-a 107", "-a 107:" },
		{ "-g 28", "-g 28: must be 0 to 27, or none" },
		{ "-g -1", "-g -1:" },
		{ "-g 2x", "-g 2x:" },
		{ "-n imu0", "-n imu0: must be an absolute path" },
		{ "-p lsm6dso", "-p lsm6dso: must be asm330lhh" },
		{ "-r 100",
		    "-r 100: must be 12.5, 26, 52, 104, 208 or 416 (Hz)" },
		{ "-r 833", "-r 833:" },
		{ "-r 12.", "-r 12.:" },
		{ "-r .5", "-r .5:" },
		{ "-r 12.5.1", "-r 12.5.1:" },
		{ "-r 12.0001", "-r 12.0001:" },
		{ "-r 12.5000", "-r 12.5000:" },
		{ "-r 99999999999", "-r 99999999999:" },
		{ "-A 3", "-A 3: must be 2, 4, 8 or 16 (g)" },
		{ "-G 300",
		    "-G 300: must be 125, 250, 500, 1000, 2000 or 4000 (dps)" },
		{ "-w 0", "-w 0: must be 1 to 511" },
		{ "-w 512", "-w 512:" },
		{ "-T 26",
		    "-T 26: must be 0, 1.6, 12.5 or 52 (Hz, 0 for none)" },
		{ "-t 4", "-t 4: must be 1, 8 or 32 (time slots)" },
		{ "-B 0", "-B 0: must be 1 to 512" },
		{ "-B 513", "-B 513:" },
		{ "-q 1000", "-q 1000: must be a power of two, 64 to 65536" },
		{ "-q 32", "-q 32:" },
		{ "-q 131072", "-q 131072:" },
		{ "-m 999", "-m 999: must be octal, 0 to 0777" },
		{ "-m 1777", "-m 1777:" },
		{ "-U 0:0", "-U 0:0: must be uid:gid" },
		{ "-U 1000", "-U 1000:" },
		{ "-U 1000:", "-U 1000::" },
		{ "-U 1000:1000,abc", "-U 1000:1000,abc:" },
		{ "-U 1000:1000,", "-U 1000:1000,:" },
		{ "-U 1000:1000,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17",
		    "-U 1000:1000,1," },
		{ "-P 0", "-P 0: must be 1 to 255" },
		{ "-P 256", "-P 256:" },
		{ "-b spi", "-b spi: must be i2c or sim" },
		{ "-x", "unknown option -x" },
		{ "-vx", "unknown option -x" },
		{ "-r", "-r needs a value" },
		{ "-v extra", "unexpected argument extra" },
		{ "-s /tmp/s", "-s works only with -b sim" },
		{ "-c /tmp/c", "-c works only with -b sim" },
		{ "-r 26 -T 52",
		    "-T 52: must not be faster than the data rate, 26 Hz" },
		{ "-r 12.5 -T 52", "-T 52: must not be faster" },
	};
	size_t i;

	for (i = 0; i < T_NCASES(c); i++) {
		if (!T_EQ_U32(parse(c[i].line), EINVAL) ||
		    !T_ASSERT(
			strncmp(msg, c[i].starts, strlen(c[i].starts)) == 0))
			t_diag("case %zu \"%s\": \"%s\"", i, c[i].line, msg);
	}
}

static void
test_ids(void)
{
	T_EQ_U32(parse("-U 1000:1000,525,522"), 0);
	T_ASSERT(o.drop);
	T_EQ_U32(o.uid, 1000);
	T_EQ_U32(o.gid, 1000);
	T_EQ_U32(o.ngroups, 2);
	T_EQ_U32(o.groups[0], 525);
	T_EQ_U32(o.groups[1], 522);

	T_EQ_U32(parse("-U 1:0"), 0);
	T_EQ_U32(o.uid, 1);
	T_EQ_U32(o.gid, 0);
	T_EQ_U32(o.ngroups, 0);

	T_EQ_U32(parse("-U 5:6,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16"), 0);
	T_EQ_U32(o.ngroups, IMU_OPTS_MAX_GROUPS);
	T_EQ_U32(o.groups[15], 16);
}

/* getopt's word rules: grouped flags, attached values, "--". */
static void
test_words(void)
{
	T_EQ_U32(parse("-vvv"), 0);
	T_EQ_I64(o.verbose, 3);
	T_EQ_U32(parse("-v -v"), 0);
	T_EQ_I64(o.verbose, 2);
	T_EQ_U32(parse("-r208 -vA8"), 0);
	T_EQ_U32(o.cfg.odr_mhz, 208000);
	T_EQ_U32(o.cfg.accel_fs_g, 8);
	T_EQ_I64(o.verbose, 1);
	T_EQ_U32(parse("-vr 52"), 0);
	T_EQ_U32(o.cfg.odr_mhz, 52000);
	T_EQ_U32(parse("-v -- -r"), EINVAL);
	T_ASSERT(strcmp(msg, "unexpected argument -r") == 0);
	T_EQ_U32(parse("-v --"), 0);
	T_EQ_U32(parse("- -v"), EINVAL);
	T_ASSERT(strcmp(msg, "unexpected argument -") == 0);
	/* The last of a repeated option counts. */
	T_EQ_U32(parse("-r 26 -r 52"), 0);
	T_EQ_U32(o.cfg.odr_mhz, 52000);
}

static void
test_sim_backend(void)
{
	T_EQ_U32(parse("-b sim -s /data/s.txt -c /data/ctl"), 0);
	T_EQ_U32(o.backend, IMU_BACKEND_SIM);
	T_ASSERT(o.script != NULL && strcmp(o.script, "/data/s.txt") == 0);
	T_ASSERT(o.ctl != NULL && strcmp(o.ctl, "/data/ctl") == 0);
	T_EQ_U32(parse("-b i2c"), 0);
	T_EQ_U32(o.backend, IMU_BACKEND_I2C);
	/* The order does not matter. */
	T_EQ_U32(parse("-c ctl -b sim"), 0);
}

/* A message that does not fit is cut, still ending in a NUL. */
static void
test_short_message(void)
{
	char argv0[] = "imu", argv1[] = "-x";
	char *argv[] = { argv0, argv1, NULL };
	char small[8];

	imu_opts_default(&o);
	memset(small, 'z', sizeof(small));
	T_EQ_U32(imu_opts_parse(&o, 2, argv, small, sizeof(small)), EINVAL);
	T_ASSERT(strcmp(small, "unknown") == 0);
	T_EQ_U32(imu_opts_parse(&o, 2, argv, NULL, 0), EINVAL);
}

static void
test_hz(void)
{
	static const struct {
		uint32_t mhz;
		const char *hz;
	} c[] = {
		{ 12500, "12.5" },
		{ 104000, "104" },
		{ 1600, "1.6" },
		{ 0, "0" },
		{ 1, "0.001" },
		{ 416000, "416" },
		{ 4294967295u, "4294967.295" },
	};
	char buf[16], small[4];
	size_t i;

	for (i = 0; i < T_NCASES(c); i++) {
		imu_opts_hz(buf, sizeof(buf), c[i].mhz);
		if (!T_ASSERT(strcmp(buf, c[i].hz) == 0))
			t_diag("%u mHz: \"%s\"", (unsigned)c[i].mhz, buf);
	}
	imu_opts_hz(small, sizeof(small), 12500);
	T_ASSERT(strcmp(small, "12.") == 0);
}

static const struct t_case cases[] = {
	T_CASE(test_hz),
	T_CASE(test_defaults),
	T_CASE(test_good_values),
	T_CASE(test_bad_values),
	T_CASE(test_ids),
	T_CASE(test_words),
	T_CASE(test_sim_backend),
	T_CASE(test_short_message),
};

int
main(void)
{
	return (t_main(cases, T_NCASES(cases)));
}
