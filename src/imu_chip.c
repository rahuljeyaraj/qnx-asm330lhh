/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The chip thread's work; see imu_chip.h. Every event goes through the
 * state machine first, and run() carries out the actions it returns.
 * Actions that talk to the sensor end in an event of their own, which
 * goes round again, so one call follows a chain such as
 * TICK -> CHECK -> CHECK_BAD -> REINIT -> PROBE_OK to its end.
 */

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "imu.h"
#include "imu_chip.h"
#include "imu_log.h"

/*
 * The FIFO holds 512 words (AN5296 §7). The poll timer lets it fill up to
 * at most POLL_FILL_MAX, leaving a few words for a late timer.
 */
#define POLL_FILL_MAX 504

#define NS_PER_SEC    1000000000u

static bool
rate_ok(struct imu_chip *c, struct imu_chip_rate *rl)
{
	uint64_t sec;

	sec = c->core.st.ops->now_ns(c->core.st.arg) / NS_PER_SEC;
	if (sec != rl->sec) {
		rl->sec = sec;
		rl->n = 0;
	}
	return (rl->n++ < IMU_CHIP_LOG_BURST);
}

/*
 * Whether err comes from a transfer. A timeout (BOOT or SW_RESET did not
 * clear), a wrong WHO_AM_I or a bad set-up are answers, not bus errors.
 */
static bool
is_bus_error(int err)
{
	return (err != 0 && err != ETIMEDOUT && err != ENODEV && err != EINVAL);
}

/* Counts a failed transfer and logs it, at most a few lines a second. */
static void
bus_failed(struct imu_chip *c, const char *what, int err)
{
	char detail[48];

	if (is_bus_error(err))
		c->st.i2c_errors++;
	if (!rate_ok(c, &c->rl_bus))
		return;
	detail[0] = '\0';
	if (c->h.xfer_detail != NULL && is_bus_error(err))
		c->h.xfer_detail(c->h.arg, detail, sizeof(detail));
	imu_log(IMU_LOG_ERR, "%s: %s%s", what, strerror(err), detail);
}

/* The message for a sensor that is the wrong part or a bad set-up. */
static void
log_fatal(int err)
{
	imu_log(IMU_LOG_ERR, "%s",
	    err == ENODEV ? "the sensor is not an ASM330LHH" :
			    "the sensor set-up is not valid");
}

/*
 * One line for a change of state, such as "RUN -> RECOVERY: no answer at
 * 0x6b on /dev/i2c1 (3 failed transfers in a row)". err is the error
 * behind a failed start or set-up, else 0.
 */
static void
log_change(struct imu_chip *c, enum imu_sm_state from, enum imu_sm_event ev,
    int err)
{
	enum imu_sm_state to;
	char why[128];
	int level;

	to = c->sm.state;
	switch (ev) {
	case IMU_EV_XFER_FAIL:
	case IMU_EV_CHECK_FAIL:
		snprintf(why, sizeof(why),
		    "no answer %s (%u failed transfers in a row)", c->where,
		    (unsigned)IMU_SM_FAILS);
		break;
	case IMU_EV_START_FAIL:
		snprintf(why, sizeof(why),
		    "no answer %s (%s); trying again every second", c->where,
		    strerror(err));
		break;
	case IMU_EV_PROBE_FAIL:
		snprintf(why, sizeof(why), "%s (%s); trying again every second",
		    imu_sm_event_text(ev), strerror(err));
		break;
	default:
		snprintf(why, sizeof(why), "%s", imu_sm_event_text(ev));
		if (to == IMU_SM_POLL && !c->sm.have_int)
			snprintf(why + strlen(why), sizeof(why) - strlen(why),
			    "; no INT2 line: the FIFO is read on a timer");
		break;
	}
	level = imu_sm_reading(&c->sm) &&
		(to == IMU_SM_RUN || !c->sm.have_int) ?
	    IMU_LOG_INFO :
	    IMU_LOG_WARN;
	if (rate_ok(c, &c->rl_state))
		imu_log(level, "%s -> %s: %s", imu_sm_state_name(from),
		    imu_sm_state_name(to), why);
}

static void
poll_set(struct imu_chip *c, bool on)
{
	uint32_t ms;
	int err;

	if (!on && !c->polling)
		return;
	ms = on ? imu_chip_poll_ms(&c->core.cur.cfg) : 0;
	err = c->h.poll != NULL ? c->h.poll(c->h.arg, on, ms) : 0;
	if (err != 0) {
		imu_log(IMU_LOG_ERR, "poll timer: %s", strerror(err));
		return;
	}
	c->polling = on;
	c->poll_ms = ms;
}

/*
 * Reads the FIFO once. If words are left (a fast stream), the more hook
 * brings the chip thread back after the events already waiting; without
 * one the reads go on now.
 */
static int
drain_fifo(struct imu_chip *c)
{
	bool more;
	int err;

	do {
		err = imu_core_drain(&c->core, &more);
	} while (err == 0 && more && c->h.more == NULL);
	if (err == 0 && more && (err = c->h.more(c->h.arg)) != 0) {
		imu_log(IMU_LOG_ERR, "drain event: %s", strerror(err));
		err = 0;
	}
	return (err);
}

/*
 * DRAIN. Ends in XFER_OK or XFER_FAIL; with the sensors off there is
 * nothing to read and no event.
 */
static bool
act_drain(struct imu_chip *c, enum imu_sm_event *ev)
{
	int err;

	if (!c->core.running)
		return (false);
	err = drain_fifo(c);
	if (err != 0) {
		bus_failed(c, "FIFO read", err);
		*ev = IMU_EV_XFER_FAIL;
	} else {
		*ev = IMU_EV_XFER_OK;
	}
	return (true);
}

/* CHECK. Ends in CHECK_OK, CHECK_BAD or CHECK_FAIL. */
static bool
act_check(struct imu_chip *c, enum imu_sm_event *ev)
{
	bool match;
	int err;

	if (!c->core.running) {
		*ev = IMU_EV_SENSORS_OFF;
		return (true);
	}
	err = imu_core_check(&c->core, &match);
	if (err != 0) {
		bus_failed(c, "set-up check", err);
		*ev = IMU_EV_CHECK_FAIL;
	} else {
		*ev = match ? IMU_EV_CHECK_OK : IMU_EV_CHECK_BAD;
	}
	return (true);
}

/* WATCH. Ends in WTM_SET, WTM_CLEAR, or CHECK_FAIL if the read failed. */
static bool
act_watch(struct imu_chip *c, enum imu_sm_event *ev)
{
	bool set;
	int err;

	if (!c->core.running) {
		*ev = IMU_EV_SENSORS_OFF;
		return (true);
	}
	err = imu_core_wtm(&c->core, &set);
	if (err != 0) {
		bus_failed(c, "FIFO status", err);
		*ev = IMU_EV_CHECK_FAIL;
	} else {
		*ev = set ? IMU_EV_WTM_SET : IMU_EV_WTM_CLEAR;
	}
	return (true);
}

/*
 * REINIT and PROBE_START: the bring-up with the set-up the sensor had, or
 * the first start if it never started. Ends in PROBE_OK or PROBE_FAIL;
 * *err is the failure. A failed try is logged unless RECOVERY is quiet.
 */
static bool
act_setup(struct imu_chip *c, enum imu_sm_event *ev, int *err)
{
	if (c->started) {
		*err = imu_core_reinit(&c->core);
	} else {
		*err = imu_core_start(&c->core, &c->cfg);
		if (*err == ENODEV || *err == EINVAL) {
			log_fatal(*err);
			c->fatal = *err;
		}
	}
	if (*err == 0) {
		c->started = true;
		*ev = IMU_EV_PROBE_OK;
		return (true);
	}
	if (is_bus_error(*err))
		c->st.i2c_errors++;
	if (c->sm.state == IMU_SM_RECOVERY && !c->sm.quiet &&
	    rate_ok(c, &c->rl_state))
		imu_log(IMU_LOG_ERR,
		    "no answer %s yet (%s); trying again every second",
		    c->where, strerror(*err));
	*ev = IMU_EV_PROBE_FAIL;
	return (true);
}

/* Runs ev and every event the actions lead to. */
static void
run(struct imu_chip *c, enum imu_sm_event ev, int err)
{
	enum imu_sm_state from;
	unsigned int act;
	bool next;

	for (;;) {
		from = c->sm.state;
		act = imu_sm_event(&c->sm, ev);
		if ((act & IMU_ACT_LOG) != 0)
			log_change(c, from, ev, err);
		if ((act & IMU_ACT_POLL_OFF) != 0)
			poll_set(c, false);
		if ((act & IMU_ACT_MARK_LOST) != 0)
			imu_core_mark_lost(&c->core);
		if ((act & IMU_ACT_POLL_ON) != 0)
			poll_set(c, true);
		err = 0;
		if ((act & IMU_ACT_DRAIN) != 0)
			next = act_drain(c, &ev);
		else if ((act & IMU_ACT_CHECK) != 0)
			next = act_check(c, &ev);
		else if ((act & IMU_ACT_WATCH) != 0)
			next = act_watch(c, &ev);
		else if ((act & (IMU_ACT_REINIT | IMU_ACT_PROBE_START)) != 0)
			next = act_setup(c, &ev, &err);
		else
			next = false;
		if (!next)
			return;
	}
}

/*
 * The core's hooks. The drain hook runs inside the core's sequences
 * (reconfiguration, self-test, the catch-up at the end of a bring-up),
 * which report its errors themselves.
 */
static int
core_int_arm(void *arg, bool arm)
{
	struct imu_chip *c = arg;

	return (c->h.int_arm != NULL ? c->h.int_arm(c->h.arg, arm) : 0);
}

static int
core_drain(void *arg)
{
	return (drain_fifo(arg));
}

static void
core_records(void *arg, const struct imu_record *r, size_t n)
{
	struct imu_chip *c = arg;

	if (c->h.records != NULL)
		c->h.records(c->h.arg, r, n);
}

void
imu_chip_init(struct imu_chip *c, const struct imu_part *part,
    const struct imu_bus_ops *ops, void *bus_arg, const struct imu_config *cfg,
    bool have_int, const char *where, const struct imu_chip_hooks *hooks)
{
	struct imu_core_hooks ch = {
		.arg = c,
		.int_arm = core_int_arm,
		.drain = core_drain,
		.records = core_records,
	};

	memset(c, 0, sizeof(*c));
	if (hooks != NULL)
		c->h = *hooks;
	c->cfg = *cfg;
	snprintf(c->where, sizeof(c->where), "%s", where);
	imu_sm_init(&c->sm, have_int);
	c->st.size = sizeof(c->st);
	imu_core_init(&c->core, part, ops, bus_arg, &ch);
}

int
imu_chip_start(struct imu_chip *c)
{
	int err;

	err = imu_core_start(&c->core, &c->cfg);
	if (err == 0) {
		c->started = true;
		run(c, IMU_EV_START_OK, 0);
		return (0);
	}
	if (err == ENODEV || err == EINVAL) {
		log_fatal(err);
		c->fatal = err;
		return (err);
	}
	if (is_bus_error(err))
		c->st.i2c_errors++;
	run(c, IMU_EV_START_FAIL, err);
	return (0);
}

void
imu_chip_int(struct imu_chip *c)
{
	c->st.int_pulses++;
	run(c, IMU_EV_INT_SEEN, 0);
}

/* Reads the FIFO for the poll timer or a DRAIN event, while reading. */
static void
read_fifo(struct imu_chip *c)
{
	enum imu_sm_event ev;

	if (imu_sm_reading(&c->sm) && act_drain(c, &ev))
		run(c, ev, 0);
}

void
imu_chip_poll(struct imu_chip *c)
{
	/* A pulse the timer sent before it was stopped is dropped. */
	if (c->sm.state != IMU_SM_POLL)
		return;
	c->st.polls++;
	read_fifo(c);
}

void
imu_chip_drain(struct imu_chip *c)
{
	read_fifo(c);
}

int
imu_chip_tick(struct imu_chip *c)
{
	run(c, IMU_EV_TICK, 0);
	return (c->fatal);
}

void
imu_chip_cmd_done(struct imu_chip *c, const char *what, int error)
{
	uint32_t ms;

	if (error != 0) {
		bus_failed(c, what, error);
		if (is_bus_error(error))
			run(c, IMU_EV_XFER_FAIL, 0);
	}
	if (imu_sm_reading(&c->sm) && !c->core.running)
		run(c, IMU_EV_SENSORS_OFF, 0);
	if (c->polling) {
		ms = imu_chip_poll_ms(&c->core.cur.cfg);
		if (ms != c->poll_ms)
			poll_set(c, true);
	}
}

int
imu_chip_stop(struct imu_chip *c)
{
	run(c, IMU_EV_STOP, 0);
	if (!c->started)
		return (0);
	return (imu_core_stop(&c->core));
}

struct imu_stats *
imu_chip_stats(struct imu_chip *c)
{
	struct imu_stats *st = &c->st;

	st->state = (uint32_t)c->sm.state;
	st->fifo_words = c->core.stats.words;
	st->overruns = c->core.stats.overruns;
	st->drains = c->core.stats.drains;
	st->bad_words = c->core.fifo.stats.bad_words;
	st->t_est = c->core.fifo.stats.t_est;
	st->int_missed = c->sm.cnt.int_missed;
	st->recoveries = c->sm.cnt.recoveries;
	st->chip_resets = c->sm.cnt.chip_resets;
	return (st);
}

uint32_t
imu_chip_poll_ms(const struct imu_config *cfg)
{
	uint64_t words_milli, target, ms;

	/*
	 * Words a second, times 1000: an accelerometer and a gyroscope word
	 * per sample, a timestamp word every ts_decimation samples, and the
	 * temperature words.
	 */
	words_milli = 2 * (uint64_t)cfg->odr_mhz + cfg->temp_mhz;
	if (cfg->ts_decimation != 0)
		words_milli += cfg->odr_mhz / cfg->ts_decimation;
	if (words_milli == 0)
		return (IMU_CHIP_POLL_MIN_MS);
	target = cfg->watermark + cfg->watermark / 2;
	if (target > POLL_FILL_MAX)
		target = POLL_FILL_MAX;
	if (target <= cfg->watermark)
		target = cfg->watermark + 1;
	ms = target * 1000000u / words_milli;
	if (ms < IMU_CHIP_POLL_MIN_MS)
		ms = IMU_CHIP_POLL_MIN_MS;
	return ((uint32_t)ms);
}
