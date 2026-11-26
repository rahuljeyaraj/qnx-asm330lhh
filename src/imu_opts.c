/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Option parsing for imu-asm330lhh. See imu_opts.h. The getopt() of the
 * C library is not C99, so the few rules it follows are done here: grouped
 * flags, a value in the same word or the next, and "--".
 */

#include <errno.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "imu.h"
#include "imu_core.h"
#include "imu_opts.h"
#include "imu_part.h"

#define DEFAULT_RING 1024
#define DEFAULT_PRIO 21
#define DEFAULT_GPIO 22
#define DEFAULT_ADDR 0x6b /* SDO/SA0 high, as on the Click */
#define ALT_ADDR     0x6a /* SDO/SA0 low */
#define MAX_RATE_MHZ 1000000000u
#define LIST_LEN     96

/* Options that take a value; the rest are flags. */
static const char with_value[] = "dagnprAGwTtBqmUPbsc";

void
imu_opts_default(struct imu_opts *o)
{
	memset(o, 0, sizeof(*o));
	o->i2c_path = "/dev/i2c1";
	o->addr = DEFAULT_ADDR;
	o->gpio = DEFAULT_GPIO;
	o->path = "/dev/imu0";
	o->part = &imu_part_asm330lhh;
	imu_core_default_config(&o->cfg);
	o->burst = IMU_BURST_DEFAULT;
	o->ring = DEFAULT_RING;
	o->mode = 0644;
	o->prio = DEFAULT_PRIO;
	o->backend = IMU_BACKEND_I2C;
}

static int fail(char *msg, size_t msglen, const char *fmt, ...)
    __attribute__((format(printf, 3, 4)));

static int
fail(char *msg, size_t msglen, const char *fmt, ...)
{
	va_list ap;

	if (msglen > 0) {
		va_start(ap, fmt);
		(void)vsnprintf(msg, msglen, fmt, ap);
		va_end(ap);
	}
	return (EINVAL);
}

/* A decimal number from min to max, digits only. */
static bool
parse_u32(const char *s, uint32_t min, uint32_t max, uint32_t *out)
{
	uint32_t d, v;

	if (*s == '\0')
		return (false);
	for (v = 0; *s != '\0'; s++) {
		if (*s < '0' || *s > '9')
			return (false);
		d = (uint32_t)(*s - '0');
		if (v > (UINT32_MAX - d) / 10)
			return (false);
		v = v * 10 + d;
	}
	if (v < min || v > max)
		return (false);
	*out = v;
	return (true);
}

/* A rate in Hz with up to three decimals, such as 12.5, as mHz. */
static bool
parse_mhz(const char *s, uint32_t *mhz)
{
	uint32_t v, scale;
	bool dot;

	if (*s == '\0' || *s == '.')
		return (false);
	v = 0;
	scale = 1000;
	dot = false;
	for (; *s != '\0'; s++) {
		if (*s == '.' && !dot) {
			dot = true;
			if (s[1] == '\0')
				return (false);
			continue;
		}
		if (*s < '0' || *s > '9')
			return (false);
		if (dot) {
			if (scale == 1)
				return (false);
			scale /= 10;
			v += (uint32_t)(*s - '0') * scale;
		} else {
			if (v > (MAX_RATE_MHZ - 9000) / 10)
				return (false);
			v = v * 10 + (uint32_t)(*s - '0') * 1000;
		}
	}
	*mhz = v;
	return (true);
}

void
imu_opts_hz(char *buf, size_t len, uint32_t mhz)
{
	char r[16];
	size_t n;

	(void)snprintf(r, sizeof(r), "%u.%03u", (unsigned)(mhz / 1000),
	    (unsigned)(mhz % 1000));
	n = strlen(r);
	while (r[n - 1] == '0')
		r[--n] = '\0';
	if (r[n - 1] == '.')
		r[--n] = '\0';
	if (len > 0)
		(void)snprintf(buf, len, "%s", r);
}

/* Appends a rate in Hz to a list. */
static void
add_rate(char *buf, size_t len, uint32_t mhz, bool last)
{
	char r[16];
	size_t n;

	imu_opts_hz(r, sizeof(r), mhz);
	n = strlen(buf);
	(void)snprintf(buf + n, len - n, "%s%s",
	    n == 0   ? "" :
		last ? " or " :
		       ", ",
	    r);
}

static void
add_num(char *buf, size_t len, uint32_t v, bool last)
{
	size_t n;

	n = strlen(buf);
	(void)snprintf(buf + n, len - n, "%s%u",
	    n == 0   ? "" :
		last ? " or " :
		       ", ",
	    (unsigned)v);
}

static int
opt_rate(struct imu_opts *o, const char *arg, char *msg, size_t msglen)
{
	const struct imu_odr *odr;
	char list[LIST_LEN] = "";
	uint32_t mhz;
	size_t i;

	if (parse_mhz(arg, &mhz) && imu_part_odr(o->part, mhz, &odr) == 0) {
		o->cfg.odr_mhz = mhz;
		return (0);
	}
	for (i = 0; i < o->part->nodr; i++)
		add_rate(list, sizeof(list), o->part->odr[i].mhz,
		    i + 1 == o->part->nodr);
	return (fail(msg, msglen, "-r %s: must be %s (Hz)", arg, list));
}

static int
opt_temp(struct imu_opts *o, const char *arg, char *msg, size_t msglen)
{
	const struct imu_odr *odr;
	char list[LIST_LEN] = "";
	uint32_t mhz;
	size_t i;

	if (parse_mhz(arg, &mhz) &&
	    imu_part_temp_batch(o->part, mhz, &odr) == 0) {
		o->cfg.temp_mhz = mhz;
		return (0);
	}
	for (i = 0; i < o->part->ntemp_batch; i++)
		add_rate(list, sizeof(list), o->part->temp_batch[i].mhz,
		    i + 1 == o->part->ntemp_batch);
	return (
	    fail(msg, msglen, "-T %s: must be %s (Hz, 0 for none)", arg, list));
}

static int
opt_fs(struct imu_opts *o, int c, const char *arg, char *msg, size_t msglen)
{
	const struct imu_fs *fs, *tab;
	char list[LIST_LEN] = "";
	uint32_t v;
	size_t i, n;
	bool ok;

	ok = parse_u32(arg, 1, UINT32_MAX, &v);
	if (c == 'A') {
		ok = ok && imu_part_accel_fs(o->part, v, &fs) == 0;
		tab = o->part->accel_fs;
		n = o->part->naccel_fs;
	} else {
		ok = ok && imu_part_gyro_fs(o->part, v, &fs) == 0;
		tab = o->part->gyro_fs;
		n = o->part->ngyro_fs;
	}
	if (ok) {
		if (c == 'A')
			o->cfg.accel_fs_g = v;
		else
			o->cfg.gyro_fs_dps = v;
		return (0);
	}
	for (i = 0; i < n; i++)
		add_num(list, sizeof(list), tab[i].range, i + 1 == n);
	return (fail(msg, msglen, "-%c %s: must be %s (%s)", c, arg, list,
	    c == 'A' ? "g" : "dps"));
}

static int
opt_ts(struct imu_opts *o, const char *arg, char *msg, size_t msglen)
{
	const struct imu_ts_dec *dec;
	char list[LIST_LEN] = "";
	uint32_t v;
	size_t i;

	if (parse_u32(arg, 1, UINT32_MAX, &v) &&
	    imu_part_ts_dec(o->part, v, &dec) == 0) {
		o->cfg.ts_decimation = v;
		return (0);
	}
	for (i = 0; i < o->part->nts_dec; i++)
		add_num(list, sizeof(list), o->part->ts_dec[i].slots,
		    i + 1 == o->part->nts_dec);
	return (fail(msg, msglen, "-t %s: must be %s (time slots)", arg, list));
}

/* "uid:gid[,gid...]" for -U; uid 0 would not drop anything. */
static bool
parse_ids(struct imu_opts *o, const char *arg)
{
	char num[12];
	const char *p, *end;
	size_t len, field;
	uint32_t v;

	o->ngroups = 0;
	field = 0;
	for (p = arg;; p = end + 1) {
		end = p + strcspn(p, field == 0 ? ":" : ",");
		len = (size_t)(end - p);
		if (len == 0 || len >= sizeof(num))
			return (false);
		memcpy(num, p, len);
		num[len] = '\0';
		if (!parse_u32(num, 0, INT32_MAX, &v))
			return (false);
		if (field == 0) {
			if (v == 0 || *end != ':')
				return (false);
			o->uid = v;
		} else if (field == 1) {
			o->gid = v;
		} else {
			if (o->ngroups == IMU_OPTS_MAX_GROUPS)
				return (false);
			o->groups[o->ngroups++] = v;
		}
		field++;
		if (*end == '\0')
			break;
	}
	if (field < 2)
		return (false);
	o->drop = true;
	return (true);
}

static bool
parse_mode(const char *s, uint32_t *mode)
{
	uint32_t v;

	if (*s == '\0')
		return (false);
	for (v = 0; *s != '\0'; s++) {
		if (*s < '0' || *s > '7' || v > 0777)
			return (false);
		v = v * 8 + (uint32_t)(*s - '0');
	}
	if (v > 0777)
		return (false);
	*mode = v;
	return (true);
}

static bool
abs_path(const char *s, size_t max)
{
	return (s[0] == '/' && s[1] != '\0' && strlen(s) < max);
}

/* One option with its value (NULL for a flag). */
static int
opt(struct imu_opts *o, int c, const char *arg, char *msg, size_t msglen)
{
	uint32_t v;

	switch (c) {
	case 'd':
		if (!abs_path(arg, IMU_PATH_LEN))
			return (fail(msg, msglen,
			    "-d %s: must be an absolute path of at most %d "
			    "characters",
			    arg, IMU_PATH_LEN - 1));
		o->i2c_path = arg;
		return (0);
	case 'a':
		if (strcmp(arg, "0x6a") == 0 || strcmp(arg, "0x6A") == 0)
			o->addr = ALT_ADDR;
		else if (strcmp(arg, "0x6b") == 0 || strcmp(arg, "0x6B") == 0)
			o->addr = DEFAULT_ADDR;
		else
			return (fail(msg, msglen, "-a %s: must be 0x6a or 0x6b",
			    arg));
		return (0);
	case 'g':
		if (strcmp(arg, "none") == 0)
			o->gpio = IMU_OPTS_NO_GPIO;
		else if (parse_u32(arg, 0, IMU_OPTS_GPIO_MAX, &v))
			o->gpio = (int)v;
		else
			return (
			    fail(msg, msglen, "-g %s: must be 0 to %d, or none",
				arg, IMU_OPTS_GPIO_MAX));
		return (0);
	case 'n':
		if (!abs_path(arg, 256))
			return (fail(msg, msglen,
			    "-n %s: must be an absolute path", arg));
		o->path = arg;
		return (0);
	case 'p':
		if (strcmp(arg, imu_part_asm330lhh.name) != 0)
			return (fail(msg, msglen, "-p %s: must be %s", arg,
			    imu_part_asm330lhh.name));
		o->part = &imu_part_asm330lhh;
		return (0);
	case 'r':
		return (opt_rate(o, arg, msg, msglen));
	case 'A':
	case 'G':
		return (opt_fs(o, c, arg, msg, msglen));
	case 'w':
		if (!parse_u32(arg, 1, 511, &v))
			return (
			    fail(msg, msglen, "-w %s: must be 1 to 511", arg));
		o->cfg.watermark = v;
		return (0);
	case 'T':
		return (opt_temp(o, arg, msg, msglen));
	case 't':
		return (opt_ts(o, arg, msg, msglen));
	case 'B':
		if (!parse_u32(arg, 1, IMU_BURST_MAX, &v))
			return (fail(msg, msglen, "-B %s: must be 1 to %d", arg,
			    IMU_BURST_MAX));
		o->burst = v;
		return (0);
	case 'q':
		if (!parse_u32(arg, IMU_RING_MIN, IMU_RING_MAX, &v) ||
		    (v & (v - 1)) != 0)
			return (fail(msg, msglen,
			    "-q %s: must be a power of two, %d to %d", arg,
			    IMU_RING_MIN, IMU_RING_MAX));
		o->ring = v;
		return (0);
	case 'm':
		if (!parse_mode(arg, &o->mode))
			return (fail(msg, msglen,
			    "-m %s: must be octal, 0 to 0777", arg));
		return (0);
	case 'U':
		if (!parse_ids(o, arg))
			return (fail(msg, msglen,
			    "-U %s: must be uid:gid[,gid...], uid not 0, at "
			    "most %d groups",
			    arg, IMU_OPTS_MAX_GROUPS));
		return (0);
	case 'P':
		if (!parse_u32(arg, IMU_PRIO_MIN, IMU_PRIO_MAX, &v))
			return (fail(msg, msglen, "-P %s: must be %d to %d",
			    arg, IMU_PRIO_MIN, IMU_PRIO_MAX));
		o->prio = (int)v;
		return (0);
	case 'b':
		if (strcmp(arg, "i2c") == 0)
			o->backend = IMU_BACKEND_I2C;
		else if (strcmp(arg, "sim") == 0)
			o->backend = IMU_BACKEND_SIM;
		else
			return (fail(msg, msglen, "-b %s: must be i2c or sim",
			    arg));
		return (0);
	case 's':
	case 'c':
		if (arg[0] == '\0')
			return (fail(msg, msglen, "-%c needs a file name", c));
		if (c == 's')
			o->script = arg;
		else
			o->ctl = arg;
		return (0);
	case 'v':
		o->verbose++;
		return (0);
	default:
		return (fail(msg, msglen, "unknown option -%c", c));
	}
}

/* The checks that need more than one option. */
static int
check_all(const struct imu_opts *o, char *msg, size_t msglen)
{
	char rate[24] = "", temp[24] = "";

	if (o->backend != IMU_BACKEND_SIM &&
	    (o->script != NULL || o->ctl != NULL))
		return (fail(msg, msglen, "-%c works only with -b sim",
		    o->script != NULL ? 's' : 'c'));
	if (o->cfg.temp_mhz > o->cfg.odr_mhz) {
		add_rate(rate, sizeof(rate), o->cfg.odr_mhz, false);
		add_rate(temp, sizeof(temp), o->cfg.temp_mhz, false);
		return (fail(msg, msglen,
		    "-T %s: must not be faster than the data rate, %s Hz", temp,
		    rate));
	}
	if (imu_core_cfg_check(o->part, &o->cfg) != 0)
		return (fail(msg, msglen, "the sensor set-up is not valid"));
	return (0);
}

int
imu_opts_parse(struct imu_opts *o, int argc, char *const argv[], char *msg,
    size_t msglen)
{
	const char *w, *arg;
	int c, i, error;

	if (msglen > 0)
		msg[0] = '\0';
	for (i = 1; i < argc; i++) {
		w = argv[i];
		if (w[0] != '-' || w[1] == '\0')
			break;
		if (strcmp(w, "--") == 0) {
			i++;
			break;
		}
		for (w++; *w != '\0'; w++) {
			c = (unsigned char)*w;
			if (strchr(with_value, c) == NULL) {
				if ((error = opt(o, c, NULL, msg, msglen)) != 0)
					return (error);
				continue;
			}
			if (w[1] != '\0') {
				arg = w + 1;
			} else if (i + 1 < argc) {
				arg = argv[++i];
			} else {
				return (
				    fail(msg, msglen, "-%c needs a value", c));
			}
			if ((error = opt(o, c, arg, msg, msglen)) != 0)
				return (error);
			break;
		}
	}
	if (i < argc)
		return (fail(msg, msglen, "unexpected argument %s", argv[i]));
	return (check_all(o, msg, msglen));
}
