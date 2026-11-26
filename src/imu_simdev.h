/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The simulated ASM330LHH as the driver's sensor, for "-b sim". The core's
 * bus operations go to a struct asm330lhh_sim instead of the I2C bus; the
 * simulator's clock follows the host's; a script and control lines change
 * what it senses and inject faults; and each rising edge of its INT2 pin
 * reaches the chip thread as an INT event, the way an edge reported by
 * rpi_gpio does.
 *
 * Portable C99. The host provides the clock, the sleep and the INT event
 * as hooks, so the host tests run this code on a clock of their own. Not
 * thread-safe: only the chip thread calls it.
 */

#ifndef IMU_SIMDEV_H
#define IMU_SIMDEV_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "asm330lhh_script.h"
#include "asm330lhh_sim.h"
#include "imu_bus.h"

/* What the host provides. Each function gets arg. */
struct imu_simdev_hooks {
	uint64_t (*now_us)(void *arg);		  /* a monotonic clock */
	void (*sleep_us)(void *arg, uint32_t us); /* waits at least us */
	void (*int_event)(void *arg); /* one INT event for the chip thread */
	void *arg;
};

struct imu_simdev {
	struct asm330lhh_sim sim;
	struct sim_script script; /* from imu_simdev_script() on */
	struct sim_script ctl;	  /* the last control lines */
	struct imu_simdev_hooks h;
	uint64_t start_us; /* host clock when the sim clock was 0 */
	uint32_t edges;	   /* INT2 edges already passed on or dropped */
	bool armed;	   /* INT2 edges become INT events */
	uint32_t events;   /* INT events sent */
};

/*
 * The bus operations for the core. Their argument is the struct
 * imu_simdev. now_ns() is the simulator's clock, which follows the host's.
 */
extern const struct imu_bus_ops imu_simdev_bus_ops;

/*
 * Sets up the simulated chip, powered and booted, with its clock at 0 now
 * and the default motion: +1 g on Z, no rotation.
 */
void imu_simdev_init(struct imu_simdev *sd, const struct imu_simdev_hooks *h);

/*
 * Parses a script (the format of asm330lhh_script.h) from the len bytes
 * of text and starts playing it now; lines due at once run here. Returns
 * 0, or the error of sim_script_parse() with the bad line's number in
 * *bad_line, and then the script playing before goes on.
 */
int imu_simdev_script(struct imu_simdev *sd, const char *text, size_t len,
    size_t *bad_line);

/*
 * Parses control lines (the script format) and starts playing them now,
 * next to the script. They replace the control lines before them, whose
 * mute, stuck or freeze period ends here. Returns as imu_simdev_script().
 */
int imu_simdev_ctl(struct imu_simdev *sd, const char *text, size_t len,
    size_t *bad_line);

/*
 * Starts (on) or stops passing INT2 edges on as INT events. Edges while
 * it is off are dropped, as rpi_gpio drops edges on a pin with no event.
 */
void imu_simdev_arm(struct imu_simdev *sd, bool on);

/*
 * The simulator's timer: brings its clock up to the host's, runs the
 * script and control lines that are due, and sends an INT event for each
 * new rising edge on INT2. The chip thread calls it every few
 * milliseconds.
 */
void imu_simdev_tick(struct imu_simdev *sd);

#endif /* IMU_SIMDEV_H */
