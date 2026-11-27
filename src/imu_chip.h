/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * What the chip thread does with each of its events: start the sensor,
 * read the FIFO on an INT2 edge, a poll timer or a tick, check the
 * sensor's set-up on each tick, and recover when the sensor stops
 * answering, loses its set-up or its interrupts stop arriving. The
 * decisions come from the state machine (imu_state.h); this file carries
 * them out with the core sequences (imu_core.h), keeps the counters and
 * logs each change of state once.
 *
 * Portable C99, so the host tests run it against the simulated chip. The
 * glue (imu_main.c) owns the threads, timers and the resource manager and
 * reaches them through the hooks. Not thread-safe: only the chip thread
 * calls these functions.
 */

#ifndef IMU_CHIP_H
#define IMU_CHIP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "imu.h"
#include "imu_bus.h"
#include "imu_core.h"
#include "imu_part.h"
#include "imu_state.h"

/* Ticks the glue sends, in milliseconds. */
#define IMU_CHIP_TICK_MS 1000

/* The shortest poll period, in milliseconds. */
#define IMU_CHIP_POLL_MIN_MS 10

/* Log lines of one kind per second, so a fault cannot flood the log. */
#define IMU_CHIP_LOG_BURST 5

/* What the glue provides. Each function gets arg; any may be NULL. */
struct imu_chip_hooks {
	void *arg;
	/* As the core's hooks (imu_core.h). */
	int (*int_arm)(void *arg, bool arm);
	void (*records)(void *arg, const struct imu_record *r, size_t n);
	/* Starts the poll timer with period_ms, or stops it. */
	int (*poll)(void *arg, bool on, uint32_t period_ms);
	/*
	 * The FIFO still holds words: call imu_chip_drain() soon, after
	 * the events already waiting. Without it the drain goes on at once.
	 */
	int (*more)(void *arg);
	/* For a failed transfer's log line: " (I2C status 0x10)". */
	void (*xfer_detail)(void *arg, char *buf, size_t len);
};

/* Lets at most IMU_CHIP_LOG_BURST lines through per second. */
struct imu_chip_rate {
	uint64_t sec;
	unsigned int n;
};

struct imu_chip {
	struct imu_core core;
	struct imu_sm sm;
	struct imu_chip_hooks h;
	struct imu_config cfg; /* the set-up of the first start */
	char where[48];	       /* "at 0x6b on /dev/i2c1", for log lines */
	bool started;	       /* a start has succeeded */
	bool polling;	       /* the poll timer runs */
	uint32_t poll_ms;      /* its period */
	int fatal;	       /* the error that stops the driver, or 0 */
	struct imu_stats st;   /* see imu_chip_stats() */
	struct imu_chip_rate rl_bus, rl_state;
};

/*
 * Sets the chip thread's state up. cfg is the set-up to start with;
 * have_int says whether an INT2 line is used (without one the FIFO is
 * polled); where names the sensor in log lines ("at 0x6b on /dev/i2c1").
 * Does no I/O.
 */
void imu_chip_init(struct imu_chip *c, const struct imu_part *part,
    const struct imu_bus_ops *ops, void *bus_arg, const struct imu_config *cfg,
    bool have_int, const char *where, const struct imu_chip_hooks *hooks);

/*
 * The first start. A sensor that does not answer is tried again on each
 * tick (RECOVERY). Returns ENODEV if the sensor is not this part, EINVAL
 * if the set-up is not valid: the driver must stop. Otherwise 0.
 */
int imu_chip_start(struct imu_chip *c);

/* An INT2 edge arrived. */
void imu_chip_int(struct imu_chip *c);

/* The poll timer fired. */
void imu_chip_poll(struct imu_chip *c);

/* The DRAIN event the more hook asked for. */
void imu_chip_drain(struct imu_chip *c);

/*
 * The tick, every IMU_CHIP_TICK_MS: the set-up check and the look for a
 * missed edge while reading, a new try in RECOVERY. Returns as
 * imu_chip_start() when a sensor that never started turns out to be the
 * wrong part.
 */
int imu_chip_tick(struct imu_chip *c);

/*
 * A client command has run on the core. error is what it returned (0 if
 * it worked); what names it in the log. A failed command counts as a
 * failed transfer, and if it left the sensors off they are set up again.
 * After a set-up change the poll timer gets the new period.
 */
void imu_chip_cmd_done(struct imu_chip *c, const char *what, int error);

/*
 * Shuts the sensor down (imu_core_stop()) and stops the poll timer.
 * Returns the first error of the shutdown.
 */
int imu_chip_stop(struct imu_chip *c);

/*
 * The counters for DCMD_IMU_GET_STATS, brought up to date. records,
 * configs and the per-descriptor fields are the caller's.
 */
struct imu_stats *imu_chip_stats(struct imu_chip *c);

/*
 * The poll period for cfg, in milliseconds: the time the FIFO takes to
 * fill with one and a half watermarks of words (at most 504 of its 512),
 * at least IMU_CHIP_POLL_MIN_MS. INT2 therefore still rises between two
 * polls, so its first edge ends polling, and the FIFO does not overrun.
 */
uint32_t imu_chip_poll_ms(const struct imu_config *cfg);

#endif /* IMU_CHIP_H */
