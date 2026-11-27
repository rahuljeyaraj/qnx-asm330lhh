/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Tests of the driver's state machine (src/imu_state.c): every row of the
 * design's state and fault tables, the counters, the thresholds and the
 * rule that at most one action that talks to the sensor is returned at a
 * time.
 */

#include <string.h>

#include "imu_state.h"
#include "t.h"

#define CHAINED                                                           \
	(IMU_ACT_DRAIN | IMU_ACT_CHECK | IMU_ACT_WATCH | IMU_ACT_REINIT | \
	    IMU_ACT_PROBE_START)

static struct imu_sm sm;

static void
in_run(void)
{
	imu_sm_init(&sm, true);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_START_OK), IMU_ACT_LOG);
	T_EQ_U32(sm.state, IMU_SM_RUN);
}

/* A tick with no INT2 edge since the last one, through the check. */
static unsigned int
quiet_tick(void)
{
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_TICK), IMU_ACT_CHECK);
	return (imu_sm_event(&sm, IMU_EV_CHECK_OK));
}

/* RUN -> POLL by three ticks that each find the flag set and no edge. */
static void
in_poll(void)
{
	int i;

	in_run();
	for (i = 0; i < IMU_SM_MISSED; i++) {
		T_EQ_U32(quiet_tick(), IMU_ACT_WATCH);
		(void)imu_sm_event(&sm, IMU_EV_WTM_SET);
	}
	T_EQ_U32(sm.state, IMU_SM_POLL);
}

static void
test_start(void)
{
	imu_sm_init(&sm, true);
	T_EQ_U32(sm.state, IMU_SM_INIT);
	T_ASSERT(!imu_sm_reading(&sm));
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_START_OK), IMU_ACT_LOG);
	T_EQ_U32(sm.state, IMU_SM_RUN);
	T_ASSERT(imu_sm_reading(&sm));
	T_EQ_U32(sm.cnt.recoveries, 0);
}

static void
test_start_no_int(void)
{
	imu_sm_init(&sm, false);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_START_OK),
	    IMU_ACT_LOG | IMU_ACT_POLL_ON);
	T_EQ_U32(sm.state, IMU_SM_POLL);
	/* There is no edge to end polling with. */
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_INT_SEEN), 0);
	T_EQ_U32(sm.state, IMU_SM_POLL);
	/* No set-flag counting either: the poll timer reads. */
	T_EQ_U32(quiet_tick(), 0);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_WTM_SET), 0);
	T_EQ_U32(sm.cnt.int_missed, 0);
}

static void
test_start_fail(void)
{
	imu_sm_init(&sm, true);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_START_FAIL), IMU_ACT_LOG);
	T_EQ_U32(sm.state, IMU_SM_RECOVERY);
	T_EQ_U32(sm.cnt.recoveries, 1);
	/* The start logged why: the tries that follow are quiet. */
	T_ASSERT(sm.quiet);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_TICK), IMU_ACT_PROBE_START);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_PROBE_FAIL), 0);
	T_EQ_U32(sm.state, IMU_SM_RECOVERY);
	T_EQ_U32(sm.cnt.recoveries, 1);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_TICK), IMU_ACT_PROBE_START);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_PROBE_OK), IMU_ACT_LOG);
	T_EQ_U32(sm.state, IMU_SM_RUN);
}

static void
test_init_ignores(void)
{
	static const enum imu_sm_event evs[] = { IMU_EV_XFER_OK,
		IMU_EV_XFER_FAIL, IMU_EV_INT_SEEN, IMU_EV_TICK, IMU_EV_WTM_SET,
		IMU_EV_CHECK_BAD, IMU_EV_CHECK_FAIL, IMU_EV_SENSORS_OFF,
		IMU_EV_PROBE_OK, IMU_EV_PROBE_FAIL };
	size_t i;

	imu_sm_init(&sm, true);
	for (i = 0; i < sizeof(evs) / sizeof(evs[0]); i++) {
		T_EQ_U32(imu_sm_event(&sm, evs[i]), 0);
		T_EQ_U32(sm.state, IMU_SM_INIT);
	}
}

/* Design: 3 failed transactions in a row -> RECOVERY. */
static void
test_xfer_fails(void)
{
	in_run();
	/* Marked, and read again at once: INT2 is still high. */
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_XFER_FAIL),
	    IMU_ACT_MARK_LOST | IMU_ACT_DRAIN);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_XFER_FAIL),
	    IMU_ACT_MARK_LOST | IMU_ACT_DRAIN);
	T_EQ_U32(sm.state, IMU_SM_RUN);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_XFER_FAIL),
	    IMU_ACT_MARK_LOST | IMU_ACT_LOG | IMU_ACT_PROBE_START);
	T_EQ_U32(sm.state, IMU_SM_RECOVERY);
	T_EQ_U32(sm.cnt.recoveries, 1);
	/* Entered from RUN: the first failed try is logged. */
	T_ASSERT(!sm.quiet);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_TICK), IMU_ACT_PROBE_START);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_PROBE_FAIL), 0);
	T_ASSERT(sm.quiet);
}

/* Only failures in a row count; any answer clears the count. */
static void
test_xfer_ok_clears(void)
{
	int i;

	in_run();
	for (i = 0; i < 5; i++) {
		(void)imu_sm_event(&sm, IMU_EV_XFER_FAIL);
		(void)imu_sm_event(&sm, IMU_EV_XFER_FAIL);
		T_EQ_U32(imu_sm_event(&sm, IMU_EV_XFER_OK), 0);
	}
	T_EQ_U32(sm.state, IMU_SM_RUN);
	(void)imu_sm_event(&sm, IMU_EV_CHECK_FAIL);
	(void)imu_sm_event(&sm, IMU_EV_CHECK_FAIL);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_CHECK_OK), IMU_ACT_WATCH);
	(void)imu_sm_event(&sm, IMU_EV_XFER_FAIL);
	(void)imu_sm_event(&sm, IMU_EV_XFER_FAIL);
	(void)imu_sm_event(&sm, IMU_EV_WTM_CLEAR);
	(void)imu_sm_event(&sm, IMU_EV_XFER_FAIL);
	(void)imu_sm_event(&sm, IMU_EV_XFER_FAIL);
	(void)imu_sm_event(&sm, IMU_EV_WTM_SET);
	(void)imu_sm_event(&sm, IMU_EV_XFER_FAIL);
	T_EQ_U32(sm.state, IMU_SM_RUN);
	T_EQ_U32(sm.cnt.recoveries, 0);
}

/* A failed check is tried again at once, up to the limit. */
static void
test_check_fails(void)
{
	in_run();
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_TICK), IMU_ACT_CHECK);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_CHECK_FAIL), IMU_ACT_CHECK);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_CHECK_FAIL), IMU_ACT_CHECK);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_CHECK_FAIL),
	    IMU_ACT_LOG | IMU_ACT_PROBE_START);
	T_EQ_U32(sm.state, IMU_SM_RECOVERY);
	T_EQ_U32(sm.cnt.recoveries, 1);
	/* FIFO reads and checks count together. */
	in_run();
	(void)imu_sm_event(&sm, IMU_EV_XFER_FAIL);
	(void)imu_sm_event(&sm, IMU_EV_XFER_FAIL);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_CHECK_FAIL),
	    IMU_ACT_LOG | IMU_ACT_PROBE_START);
	T_EQ_U32(sm.state, IMU_SM_RECOVERY);
}

/* Design: config check fails -> REINIT; OK -> RUN, fails -> RECOVERY. */
static void
test_check_bad(void)
{
	in_run();
	(void)imu_sm_event(&sm, IMU_EV_TICK);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_CHECK_BAD),
	    IMU_ACT_LOG | IMU_ACT_REINIT);
	T_EQ_U32(sm.state, IMU_SM_REINIT);
	T_EQ_U32(sm.cnt.chip_resets, 1);
	T_ASSERT(!imu_sm_reading(&sm));
	/* REINIT runs at once; a tick meanwhile does nothing. */
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_TICK), 0);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_PROBE_OK), IMU_ACT_LOG);
	T_EQ_U32(sm.state, IMU_SM_RUN);

	(void)imu_sm_event(&sm, IMU_EV_TICK);
	(void)imu_sm_event(&sm, IMU_EV_CHECK_BAD);
	T_EQ_U32(sm.cnt.chip_resets, 2);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_PROBE_FAIL), IMU_ACT_LOG);
	T_EQ_U32(sm.state, IMU_SM_RECOVERY);
	T_EQ_U32(sm.cnt.recoveries, 1);
	/* REINIT logged why: RECOVERY's tries are quiet. */
	T_ASSERT(sm.quiet);
}

static void
test_check_bad_in_poll(void)
{
	in_poll();
	(void)imu_sm_event(&sm, IMU_EV_TICK);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_CHECK_BAD),
	    IMU_ACT_LOG | IMU_ACT_REINIT | IMU_ACT_POLL_OFF);
	T_EQ_U32(sm.state, IMU_SM_REINIT);
	/* Back to RUN: a reset sensor raises INT2 again. */
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_PROBE_OK), IMU_ACT_LOG);
	T_EQ_U32(sm.state, IMU_SM_RUN);
}

/* A command that left the sensors off: set up again, not a chip reset. */
static void
test_sensors_off(void)
{
	in_run();
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_SENSORS_OFF),
	    IMU_ACT_LOG | IMU_ACT_REINIT);
	T_EQ_U32(sm.state, IMU_SM_REINIT);
	T_EQ_U32(sm.cnt.chip_resets, 0);
	in_poll();
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_SENSORS_OFF),
	    IMU_ACT_LOG | IMU_ACT_REINIT | IMU_ACT_POLL_OFF);
	/* Ignored where the FIFO is not read. */
	imu_sm_init(&sm, true);
	(void)imu_sm_event(&sm, IMU_EV_START_FAIL);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_SENSORS_OFF), 0);
	T_EQ_U32(sm.state, IMU_SM_RECOVERY);
}

/* Design: WTM_IA seen on 3 ticks in a row with no INT pulse -> POLL. */
static void
test_int_lost(void)
{
	in_run();
	T_EQ_U32(quiet_tick(), IMU_ACT_WATCH);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_WTM_SET), IMU_ACT_DRAIN);
	T_EQ_U32(sm.cnt.int_missed, 1);
	T_EQ_U32(quiet_tick(), IMU_ACT_WATCH);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_WTM_SET), IMU_ACT_DRAIN);
	T_EQ_U32(sm.state, IMU_SM_RUN);
	T_EQ_U32(quiet_tick(), IMU_ACT_WATCH);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_WTM_SET),
	    IMU_ACT_LOG | IMU_ACT_POLL_ON | IMU_ACT_DRAIN);
	T_EQ_U32(sm.state, IMU_SM_POLL);
	T_EQ_U32(sm.cnt.int_missed, 3);
	T_EQ_U32(sm.cnt.polls, 1);
	T_ASSERT(imu_sm_reading(&sm));
}

/*
 * A set flag after an edge since the last tick is read but not counted:
 * its own edge may wait behind the tick.
 */
static void
test_wtm_after_int(void)
{
	int i;

	in_run();
	for (i = 0; i < 5; i++) {
		T_EQ_U32(imu_sm_event(&sm, IMU_EV_INT_SEEN), IMU_ACT_DRAIN);
		(void)imu_sm_event(&sm, IMU_EV_XFER_OK);
		T_EQ_U32(imu_sm_event(&sm, IMU_EV_TICK), IMU_ACT_CHECK);
		T_EQ_U32(imu_sm_event(&sm, IMU_EV_CHECK_OK), IMU_ACT_WATCH);
		T_EQ_U32(imu_sm_event(&sm, IMU_EV_WTM_SET), IMU_ACT_DRAIN);
	}
	T_EQ_U32(sm.cnt.int_missed, 0);
	T_EQ_U32(sm.state, IMU_SM_RUN);
}

/* Only ticks in a row count: an edge or an empty tick breaks the row. */
static void
test_missed_row(void)
{
	in_run();
	(void)quiet_tick();
	(void)imu_sm_event(&sm, IMU_EV_WTM_SET);
	(void)quiet_tick();
	(void)imu_sm_event(&sm, IMU_EV_WTM_SET);
	(void)quiet_tick();
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_WTM_CLEAR), 0);
	(void)quiet_tick();
	(void)imu_sm_event(&sm, IMU_EV_WTM_SET);
	(void)quiet_tick();
	(void)imu_sm_event(&sm, IMU_EV_WTM_SET);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_INT_SEEN), IMU_ACT_DRAIN);
	(void)quiet_tick();
	(void)quiet_tick();
	(void)imu_sm_event(&sm, IMU_EV_WTM_SET);
	(void)quiet_tick();
	(void)imu_sm_event(&sm, IMU_EV_WTM_SET);
	T_EQ_U32(sm.state, IMU_SM_RUN);
	T_EQ_U32(sm.cnt.int_missed, 6);
	T_EQ_U32(sm.cnt.polls, 0);
}

/* Design: POLL -> RUN when an INT pulse is seen. */
static void
test_poll_to_run(void)
{
	in_poll();
	/* The tick in POLL checks the set-up but does not watch. */
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_TICK), IMU_ACT_CHECK);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_CHECK_OK), 0);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_WTM_SET), 0);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_INT_SEEN),
	    IMU_ACT_LOG | IMU_ACT_POLL_OFF | IMU_ACT_DRAIN);
	T_EQ_U32(sm.state, IMU_SM_RUN);
	/* The row starts again from 0. */
	(void)quiet_tick();
	(void)imu_sm_event(&sm, IMU_EV_WTM_SET);
	(void)quiet_tick();
	(void)imu_sm_event(&sm, IMU_EV_WTM_SET);
	T_EQ_U32(sm.state, IMU_SM_RUN);
}

/* Design: POLL -> RECOVERY on I2C failures. */
static void
test_poll_fails(void)
{
	in_poll();
	(void)imu_sm_event(&sm, IMU_EV_XFER_FAIL);
	(void)imu_sm_event(&sm, IMU_EV_XFER_FAIL);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_XFER_FAIL),
	    IMU_ACT_LOG | IMU_ACT_POLL_OFF | IMU_ACT_MARK_LOST |
		IMU_ACT_PROBE_START);
	T_EQ_U32(sm.state, IMU_SM_RECOVERY);
	T_EQ_U32(sm.cnt.recoveries, 1);
	/* Back in RUN, not POLL: the edges may be back too. */
	(void)imu_sm_event(&sm, IMU_EV_TICK);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_PROBE_OK), IMU_ACT_LOG);
	T_EQ_U32(sm.state, IMU_SM_RUN);
}

/* Without an INT2 line every way back to reading is POLL. */
static void
test_no_int_recovery(void)
{
	imu_sm_init(&sm, false);
	(void)imu_sm_event(&sm, IMU_EV_START_FAIL);
	(void)imu_sm_event(&sm, IMU_EV_TICK);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_PROBE_OK),
	    IMU_ACT_LOG | IMU_ACT_POLL_ON);
	T_EQ_U32(sm.state, IMU_SM_POLL);
	(void)imu_sm_event(&sm, IMU_EV_TICK);
	(void)imu_sm_event(&sm, IMU_EV_CHECK_BAD);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_PROBE_OK),
	    IMU_ACT_LOG | IMU_ACT_POLL_ON);
	T_EQ_U32(sm.state, IMU_SM_POLL);
}

/* REINIT and RECOVERY: no reading, failures still counted. */
static void
test_recovery_ignores(void)
{
	imu_sm_init(&sm, true);
	(void)imu_sm_event(&sm, IMU_EV_START_FAIL);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_INT_SEEN), 0);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_WTM_SET), 0);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_CHECK_BAD), 0);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_XFER_FAIL), 0);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_CHECK_FAIL), 0);
	T_EQ_U32(sm.fails, 2);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_XFER_OK), 0);
	T_EQ_U32(sm.fails, 0);
	T_EQ_U32(sm.state, IMU_SM_RECOVERY);
	T_EQ_U32(sm.cnt.recoveries, 1);
	/* Leaving it clears every count. */
	(void)imu_sm_event(&sm, IMU_EV_XFER_FAIL);
	(void)imu_sm_event(&sm, IMU_EV_XFER_FAIL);
	(void)imu_sm_event(&sm, IMU_EV_PROBE_OK);
	(void)imu_sm_event(&sm, IMU_EV_XFER_FAIL);
	T_EQ_U32(sm.state, IMU_SM_RUN);
}

static void
test_stop(void)
{
	in_run();
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_STOP), 0);
	T_EQ_U32(sm.state, IMU_SM_INIT);
	in_poll();
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_STOP), IMU_ACT_POLL_OFF);
	T_EQ_U32(sm.state, IMU_SM_INIT);
	imu_sm_init(&sm, true);
	(void)imu_sm_event(&sm, IMU_EV_START_FAIL);
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_STOP), 0);
	T_EQ_U32(sm.state, IMU_SM_INIT);
	/* Stopped: nothing moves it but a new start. */
	T_EQ_U32(imu_sm_event(&sm, IMU_EV_TICK), 0);
	T_EQ_U32(sm.state, IMU_SM_INIT);
}

/*
 * Every state and event, with and without INT2: at most one action that
 * ends in an event, POLL_ON only on the way into POLL, POLL_OFF only on
 * the way out of it, and a log line exactly when the state changes
 * (STOP excepted: shutdown is logged by the driver).
 */
static void
test_all_pairs(void)
{
	static const enum imu_sm_state states[] = { IMU_SM_INIT, IMU_SM_RUN,
		IMU_SM_POLL, IMU_SM_REINIT, IMU_SM_RECOVERY };
	enum imu_sm_state from;
	unsigned int act, chained;
	size_t i;
	int ev, have;

	for (have = 0; have < 2; have++) {
		for (i = 0; i < sizeof(states) / sizeof(states[0]); i++) {
			for (ev = IMU_EV_START_OK; ev <= IMU_EV_STOP; ev++) {
				imu_sm_init(&sm, have != 0);
				sm.state = states[i];
				from = sm.state;
				act = imu_sm_event(&sm, (enum imu_sm_event)ev);
				chained = act & CHAINED;
				if (!T_ASSERT((chained & (chained - 1)) == 0) ||
				    !T_ASSERT(((act & IMU_ACT_POLL_ON) != 0) ==
					(from != IMU_SM_POLL &&
					    sm.state == IMU_SM_POLL)) ||
				    !T_ASSERT(((act & IMU_ACT_POLL_OFF) != 0) ==
					(from == IMU_SM_POLL &&
					    sm.state != IMU_SM_POLL)) ||
				    !T_ASSERT(ev == IMU_EV_STOP ||
					((act & IMU_ACT_LOG) != 0) ==
					    (from != sm.state)))
					t_diag("state %s, event %d, int %d",
					    imu_sm_state_name(from), ev, have);
			}
		}
	}
}

static void
test_names(void)
{
	int ev;

	T_ASSERT(strcmp(imu_sm_state_name(IMU_SM_INIT), "INIT") == 0);
	T_ASSERT(strcmp(imu_sm_state_name(IMU_SM_RUN), "RUN") == 0);
	T_ASSERT(strcmp(imu_sm_state_name(IMU_SM_POLL), "POLL") == 0);
	T_ASSERT(strcmp(imu_sm_state_name(IMU_SM_REINIT), "REINIT") == 0);
	T_ASSERT(strcmp(imu_sm_state_name(IMU_SM_RECOVERY), "RECOVERY") == 0);
	T_ASSERT(strcmp(imu_sm_state_name((enum imu_sm_state)99), "?") == 0);
	for (ev = IMU_EV_START_OK; ev <= IMU_EV_STOP; ev++)
		T_ASSERT(
		    strcmp(imu_sm_event_text((enum imu_sm_event)ev), "?") != 0);
	/* The public counter's numbers. */
	T_EQ_U32(IMU_SM_RECOVERY, IMU_STATE_RECOVERY);
	T_EQ_U32(IMU_SM_POLL, IMU_STATE_POLL);
}

int
main(void)
{
	static const struct t_case cases[] = {
		T_CASE(test_start),
		T_CASE(test_start_no_int),
		T_CASE(test_start_fail),
		T_CASE(test_init_ignores),
		T_CASE(test_xfer_fails),
		T_CASE(test_xfer_ok_clears),
		T_CASE(test_check_fails),
		T_CASE(test_check_bad),
		T_CASE(test_check_bad_in_poll),
		T_CASE(test_sensors_off),
		T_CASE(test_int_lost),
		T_CASE(test_wtm_after_int),
		T_CASE(test_missed_row),
		T_CASE(test_poll_to_run),
		T_CASE(test_poll_fails),
		T_CASE(test_no_int_recovery),
		T_CASE(test_recovery_ignores),
		T_CASE(test_stop),
		T_CASE(test_all_pairs),
		T_CASE(test_names),
	};

	return (t_main(cases, T_NCASES(cases)));
}
