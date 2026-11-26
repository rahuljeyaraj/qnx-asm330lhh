/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The driver's command line options and their checks. Portable C99, so
 * the host tests check every option; the usage text that describes them
 * is in imu_main.c.
 */

#ifndef IMU_OPTS_H
#define IMU_OPTS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "imu.h"
#include "imu_part.h"

#define IMU_OPTS_MAX_GROUPS 16
#define IMU_OPTS_NO_GPIO    (-1) /* -g none: no interrupt pin, poll only */
#define IMU_OPTS_GPIO_MAX   27	 /* GPIO0..GPIO27 on the Pi's header */
#define IMU_RING_MIN	    64
#define IMU_RING_MAX	    65536
#define IMU_PRIO_MIN	    1
#define IMU_PRIO_MAX	    255

struct imu_opts {
	const char *i2c_path;	     /* -d: the I2C device */
	uint8_t addr;		     /* -a: 7-bit I2C address */
	int gpio;		     /* -g: INT2 GPIO, or IMU_OPTS_NO_GPIO */
	const char *path;	     /* -n: the path to attach */
	const struct imu_part *part; /* -p */
	struct imu_config cfg;	     /* -r, -A, -G, -w, -T, -t */
	uint32_t burst;		     /* -B: FIFO words per I2C read */
	uint32_t ring;		     /* -q: records kept, a power of two */
	uint32_t mode;		     /* -m: permission bits of the path */
	bool drop;		     /* -U given */
	uint32_t uid;
	uint32_t gid;
	size_t ngroups;
	uint32_t groups[IMU_OPTS_MAX_GROUPS];
	int prio;	    /* -P: chip thread priority */
	uint32_t backend;   /* -b: IMU_BACKEND_I2C or IMU_BACKEND_SIM */
	const char *script; /* -s: simulator script, or NULL */
	const char *ctl;    /* -c: simulator control file, or NULL */
	int verbose;	    /* -v, counted */
};

/* Fills o with the defaults of every option. */
void imu_opts_default(struct imu_opts *o);

/*
 * Parses argv[1..argc-1] into o, which holds the defaults. Options may be
 * grouped (-vv) and take their value in the same word (-r104) or the next
 * one; "--" ends the options. Strings in o point into argv.
 *
 * Returns 0, or EINVAL with a one-line message naming the bad option in
 * msg (msglen bytes, NUL-terminated). Start-up only.
 */
int imu_opts_parse(struct imu_opts *o, int argc, char *const argv[], char *msg,
    size_t msglen);

/*
 * Writes a rate given in mHz as Hz without trailing zeros, such as "12.5"
 * or "104", into buf (len bytes, NUL-terminated).
 */
void imu_opts_hz(char *buf, size_t len, uint32_t mhz);

#endif /* IMU_OPTS_H */
