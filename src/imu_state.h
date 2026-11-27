/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The driver's state machine, as plain decisions: given the state and an
 * event, the next state and the actions the caller carries out. The chip
 * thread's code (imu_chip.c) owns the sensor, the timers and the log;
 * this file owns only the choice, so that the host tests can check every
 * transition.
 *
 *   INIT      not running: before the first start, and after a stop
 *   RUN       INT2 edges start the FIFO reads
 *   POLL      INT2 edges are being missed, or there is no INT2 line: a
 *             timer starts the FIFO reads
 *   REINIT    the sensor lost its set-up: set it up again
 *   RECOVERY  the sensor does not answer: try to set it up on every tick
 *             until it does
 *
 * Plain C99 with no OS headers, so the host tests can build it. Not
 * thread-safe: one thread calls it.
 */

#ifndef IMU_STATE_H
#define IMU_STATE_H

#include <stdbool.h>
#include <stdint.h>

#include "imu.h"

/* The same numbers as IMU_STATE_* in struct imu_stats. */
enum imu_sm_state {
	IMU_SM_INIT = IMU_STATE_INIT,
	IMU_SM_RUN = IMU_STATE_RUN,
	IMU_SM_POLL = IMU_STATE_POLL,
	IMU_SM_REINIT = IMU_STATE_REINIT,
	IMU_SM_RECOVERY = IMU_STATE_RECOVERY,
};

enum imu_sm_event {
	IMU_EV_START_OK,    /* the first start succeeded */
	IMU_EV_START_FAIL,  /* the sensor did not answer at the first start */
	IMU_EV_XFER_OK,	    /* a FIFO read was answered */
	IMU_EV_XFER_FAIL,   /* a FIFO read failed */
	IMU_EV_INT_SEEN,    /* an INT2 edge arrived */
	IMU_EV_TICK,	    /* the periodic tick */
	IMU_EV_WTM_SET,	    /* the tick found the watermark flag set */
	IMU_EV_WTM_CLEAR,   /* the tick found it clear */
	IMU_EV_CHECK_OK,    /* the control registers hold our set-up */
	IMU_EV_CHECK_BAD,   /* they do not: the sensor was reset */
	IMU_EV_CHECK_FAIL,  /* reading them failed */
	IMU_EV_SENSORS_OFF, /* a command failed and left the sensors off */
	IMU_EV_PROBE_OK,    /* the sensor is set up again */
	IMU_EV_PROBE_FAIL,  /* setting it up failed */
	IMU_EV_STOP,	    /* the driver stops */
};

/* Failed transfers in a row after which the sensor counts as gone. */
#define IMU_SM_FAILS 3
/*
 * Ticks in a row that found the watermark flag set with no INT2 edge
 * since the tick before, after which the FIFO is polled.
 */
#define IMU_SM_MISSED 3

/*
 * Actions, carried out in this order. DRAIN, CHECK, WATCH, REINIT and
 * PROBE_START end in an event of their own, and at most one of them is
 * returned at a time: DRAIN in XFER_OK or XFER_FAIL; CHECK in CHECK_OK,
 * CHECK_BAD or CHECK_FAIL; WATCH in WTM_SET, WTM_CLEAR or CHECK_FAIL;
 * REINIT and PROBE_START in PROBE_OK or PROBE_FAIL.
 */
#define IMU_ACT_LOG	    0x001 /* one line naming the change */
#define IMU_ACT_POLL_OFF    0x002 /* stop the poll timer */
#define IMU_ACT_MARK_LOST   0x004 /* the next record gets IMU_REC_LOST */
#define IMU_ACT_POLL_ON	    0x008 /* start the poll timer */
#define IMU_ACT_DRAIN	    0x010 /* read the FIFO */
#define IMU_ACT_CHECK	    0x020 /* compare the control registers */
#define IMU_ACT_WATCH	    0x040 /* read the watermark flag */
#define IMU_ACT_REINIT	    0x080 /* the bring-up again, same set-up */
#define IMU_ACT_PROBE_START 0x100 /* probe, then the bring-up */

struct imu_sm_counters {
	uint32_t recoveries;  /* RECOVERY entered */
	uint32_t chip_resets; /* REINIT entered because the set-up was lost */
	uint32_t polls;	      /* POLL entered because INT2 edges were missed */
	uint32_t int_missed;  /* ticks that found data and no INT2 edge */
};

struct imu_sm {
	enum imu_sm_state state;
	bool have_int;	     /* an INT2 line is wired and used */
	bool quiet;	     /* RECOVERY: failed tries are not logged */
	bool int_seen;	     /* an INT2 edge since the last tick */
	bool watch;	     /* this tick counts a set flag as a missed edge */
	unsigned int fails;  /* failed transfers in a row */
	unsigned int missed; /* missed edges with no INT2 edge between */
	struct imu_sm_counters cnt;
};

/*
 * Starts in INIT. Without an INT2 line (have_int false) the FIFO is
 * always polled.
 */
void imu_sm_init(struct imu_sm *sm, bool have_int);

/*
 * Moves sm on by one event and returns the actions (IMU_ACT_*) the caller
 * must carry out. An event a state does not expect changes nothing and
 * returns 0.
 */
unsigned int imu_sm_event(struct imu_sm *sm, enum imu_sm_event ev);

/* Whether the FIFO is being read: RUN or POLL. */
bool imu_sm_reading(const struct imu_sm *sm);

/*
 * Names for log lines: "RECOVERY", and the reason an event gives for a
 * change of state, such as "the sensor lost its set-up".
 */
const char *imu_sm_state_name(enum imu_sm_state st);
const char *imu_sm_event_text(enum imu_sm_event ev);

#endif /* IMU_STATE_H */
