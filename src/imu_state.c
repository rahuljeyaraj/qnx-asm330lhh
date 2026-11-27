/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The driver's state machine; see imu_state.h.
 *
 * The rules behind the table:
 * - One failed transfer can be noise on the bus; only IMU_SM_FAILS in a
 *   row mean the sensor is gone. Failed transfers count in every state
 *   and any answered one clears the count.
 * - A failed FIFO read may already have taken words out of the FIFO, so
 *   the next record is marked as following lost data. It is tried again
 *   at once: INT2 stays high after it, so no new edge would come.
 * - The tick's register check is the only transfer while no data comes
 *   (a sensor that stopped answering also stops raising INT2), so a
 *   failed check is tried again at once too: a sensor that is gone is
 *   found within one tick, and a single lost transfer still changes
 *   nothing.
 * - INT2 is a level and only its rising edge reaches the driver (design:
 *   FIFO drain). A tick that finds the watermark flag set with no edge
 *   since the tick before reads the FIFO itself; IMU_SM_MISSED such ticks
 *   in a row switch to polling. Polling ends with the first edge.
 * - A sensor that lost its set-up (reset, brown-out) still answers, so
 *   REINIT sets it up again at once. If that fails, RECOVERY takes over.
 * - In RECOVERY the probe and the whole bring-up are tried on entry and
 *   then on each tick. The first failed try after RUN or POLL is logged;
 *   the rest are quiet until the sensor is back.
 */

#include <stdbool.h>
#include <stdint.h>

#include "imu_state.h"

void
imu_sm_init(struct imu_sm *sm, bool have_int)
{
	sm->state = IMU_SM_INIT;
	sm->have_int = have_int;
	sm->quiet = false;
	sm->int_seen = false;
	sm->watch = false;
	sm->fails = 0;
	sm->missed = 0;
	sm->cnt = (struct imu_sm_counters) { 0 };
}

/*
 * Starts reading with every fault count cleared: RUN, or POLL with the
 * poll timer when there is no INT2 line.
 */
static unsigned int
enter_reading(struct imu_sm *sm)
{
	sm->quiet = false;
	sm->int_seen = false;
	sm->watch = false;
	sm->fails = 0;
	sm->missed = 0;
	if (sm->have_int) {
		sm->state = IMU_SM_RUN;
		return (IMU_ACT_LOG);
	}
	sm->state = IMU_SM_POLL;
	return (IMU_ACT_LOG | IMU_ACT_POLL_ON);
}

/*
 * Leaves RUN or POLL for RECOVERY and tries to set the sensor up at once:
 * a sensor that was only rebooting (a brown-out) answers within the
 * probe's wait and is back without waiting for a tick. The first failed
 * try is logged.
 */
static unsigned int
enter_recovery(struct imu_sm *sm)
{
	unsigned int act;

	act = IMU_ACT_LOG | IMU_ACT_PROBE_START;
	if (sm->state == IMU_SM_POLL)
		act |= IMU_ACT_POLL_OFF;
	sm->state = IMU_SM_RECOVERY;
	sm->quiet = false;
	sm->cnt.recoveries++;
	return (act);
}

/* Leaves RUN or POLL for REINIT, which sets the sensor up at once. */
static unsigned int
enter_reinit(struct imu_sm *sm)
{
	unsigned int act;

	act = IMU_ACT_LOG | IMU_ACT_REINIT;
	if (sm->state == IMU_SM_POLL)
		act |= IMU_ACT_POLL_OFF;
	sm->state = IMU_SM_REINIT;
	return (act);
}

/* RUN and POLL: the FIFO is read. */
static unsigned int
reading_event(struct imu_sm *sm, enum imu_sm_event ev)
{
	bool poll;

	poll = sm->state == IMU_SM_POLL;
	switch (ev) {
	case IMU_EV_XFER_OK:
		sm->fails = 0;
		return (0);
	case IMU_EV_XFER_FAIL:
		if (++sm->fails < IMU_SM_FAILS)
			return (IMU_ACT_MARK_LOST | IMU_ACT_DRAIN);
		return (IMU_ACT_MARK_LOST | enter_recovery(sm));
	case IMU_EV_CHECK_FAIL:
		if (++sm->fails < IMU_SM_FAILS)
			return (IMU_ACT_CHECK);
		return (enter_recovery(sm));
	case IMU_EV_CHECK_OK:
		sm->fails = 0;
		return (poll ? 0 : IMU_ACT_WATCH);
	case IMU_EV_CHECK_BAD:
		sm->fails = 0;
		sm->cnt.chip_resets++;
		return (enter_reinit(sm));
	case IMU_EV_SENSORS_OFF:
		return (enter_reinit(sm));
	case IMU_EV_INT_SEEN:
		/* Without an INT2 line, polling is all there is. */
		if (!sm->have_int)
			return (0);
		sm->int_seen = true;
		sm->missed = 0;
		if (!poll)
			return (IMU_ACT_DRAIN);
		sm->state = IMU_SM_RUN;
		return (IMU_ACT_LOG | IMU_ACT_POLL_OFF | IMU_ACT_DRAIN);
	case IMU_EV_TICK:
		sm->watch = !sm->int_seen;
		sm->int_seen = false;
		return (IMU_ACT_CHECK);
	case IMU_EV_WTM_CLEAR:
		/* No data waiting: this tick breaks a row of missed edges. */
		sm->fails = 0;
		sm->missed = 0;
		return (0);
	case IMU_EV_WTM_SET:
		sm->fails = 0;
		if (poll)
			return (0);
		/*
		 * With an edge since the last tick, the flag can be one whose
		 * edge waits behind the tick: read now, count nothing.
		 */
		if (!sm->watch)
			return (IMU_ACT_DRAIN);
		sm->cnt.int_missed++;
		if (++sm->missed < IMU_SM_MISSED)
			return (IMU_ACT_DRAIN);
		sm->state = IMU_SM_POLL;
		sm->cnt.polls++;
		return (IMU_ACT_LOG | IMU_ACT_POLL_ON | IMU_ACT_DRAIN);
	default:
		return (0);
	}
}

unsigned int
imu_sm_event(struct imu_sm *sm, enum imu_sm_event ev)
{
	unsigned int act;

	if (ev == IMU_EV_STOP) {
		act = sm->state == IMU_SM_POLL ? IMU_ACT_POLL_OFF : 0;
		sm->state = IMU_SM_INIT;
		return (act);
	}

	switch (sm->state) {
	case IMU_SM_INIT:
		if (ev == IMU_EV_START_OK)
			return (enter_reading(sm));
		if (ev == IMU_EV_START_FAIL) {
			/* The start has logged why already. */
			sm->state = IMU_SM_RECOVERY;
			sm->quiet = true;
			sm->cnt.recoveries++;
			return (IMU_ACT_LOG);
		}
		return (0);
	case IMU_SM_RUN:
	case IMU_SM_POLL:
		return (reading_event(sm, ev));
	case IMU_SM_REINIT:
	case IMU_SM_RECOVERY:
		break;
	}

	/* REINIT and RECOVERY: the FIFO is not read. */
	switch (ev) {
	case IMU_EV_XFER_OK:
		sm->fails = 0;
		return (0);
	case IMU_EV_XFER_FAIL:
	case IMU_EV_CHECK_FAIL:
		sm->fails++;
		return (0);
	case IMU_EV_TICK:
		return (sm->state == IMU_SM_RECOVERY ? IMU_ACT_PROBE_START : 0);
	case IMU_EV_PROBE_OK:
		return (enter_reading(sm));
	case IMU_EV_PROBE_FAIL:
		if (sm->state == IMU_SM_RECOVERY) {
			sm->quiet = true;
			return (0);
		}
		/* REINIT logged why on entry; the failed try says the rest. */
		sm->state = IMU_SM_RECOVERY;
		sm->quiet = true;
		sm->cnt.recoveries++;
		return (IMU_ACT_LOG);
	default:
		return (0);
	}
}

bool
imu_sm_reading(const struct imu_sm *sm)
{
	return (sm->state == IMU_SM_RUN || sm->state == IMU_SM_POLL);
}

const char *
imu_sm_state_name(enum imu_sm_state st)
{
	switch (st) {
	case IMU_SM_INIT:
		return ("INIT");
	case IMU_SM_RUN:
		return ("RUN");
	case IMU_SM_POLL:
		return ("POLL");
	case IMU_SM_REINIT:
		return ("REINIT");
	case IMU_SM_RECOVERY:
		return ("RECOVERY");
	}
	return ("?");
}

const char *
imu_sm_event_text(enum imu_sm_event ev)
{
	switch (ev) {
	case IMU_EV_START_OK:
		return ("sensor running");
	case IMU_EV_START_FAIL:
		return ("the sensor did not start");
	case IMU_EV_XFER_OK:
		return ("transfer answered");
	case IMU_EV_XFER_FAIL:
		return ("FIFO reads failed");
	case IMU_EV_INT_SEEN:
		return ("interrupts again");
	case IMU_EV_TICK:
		return ("tick");
	case IMU_EV_WTM_SET:
		return ("interrupt lost (3 ticks with data and no interrupt)");
	case IMU_EV_WTM_CLEAR:
		return ("no data waiting");
	case IMU_EV_CHECK_OK:
		return ("set-up checked");
	case IMU_EV_CHECK_BAD:
		return ("the sensor lost its set-up");
	case IMU_EV_CHECK_FAIL:
		return ("register checks failed");
	case IMU_EV_SENSORS_OFF:
		return ("a command left the sensor stopped");
	case IMU_EV_PROBE_OK:
		return ("sensor set up again");
	case IMU_EV_PROBE_FAIL:
		return ("setting the sensor up failed");
	case IMU_EV_STOP:
		return ("stopped");
	}
	return ("?");
}
