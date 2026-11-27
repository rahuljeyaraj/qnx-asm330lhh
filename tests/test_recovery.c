/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Recovery tests: the chip thread's code (src/imu_chip.c), with the state
 * machine and the core sequences, against the simulated ASM330LHH on
 * virtual time. A small loop stands in for the chip thread's events: an
 * INT event for each INT2 edge while armed, the poll timer while it runs,
 * the DRAIN events the more hook asks for, and the tick every second.
 *
 * The faults are those of design section 9: the sensor off the bus,
 * a power cycle, INT2 stuck low, NACK bursts, a drain held off until the
 * FIFO overruns, no INT2 line at all, and a command that fails half-way.
 * Every test also checks that records keep their order in time per kind
 * and that the simulator saw no rule violation.
 */

#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "asm330lhh_sim.h"
#include "imu.h"
#include "imu_chip.h"
#include "imu_log.h"
#include "imu_part.h"
#include "t.h"

#define MAX_RECS  32768
#define MAX_LOGS  64
#define LOG_LEN	  160
#define US_PER_MS 1000u

static struct asm330lhh_sim sim;
static struct imu_chip chip;

static struct env {
	bool armed;	   /* INT2 edges become INT events */
	bool hold;	   /* the chip thread is busy: no events at all */
	bool poll_on;	   /* the poll timer runs */
	uint32_t poll_ms;  /* its period */
	uint32_t poll_set; /* poll hook calls that started it */
	uint64_t next_poll_us;
	uint64_t next_tick_us;
	uint32_t edges;	  /* INT2 edges handled or dropped */
	uint32_t more;	  /* DRAIN events asked for */
	uint8_t who_am_i; /* nonzero: WHO_AM_I reads this */
	int tick_err;	  /* the last tick's return */

	struct imu_record rec[MAX_RECS];
	size_t nrec;
	uint64_t last_ns[4]; /* per kind */
	uint32_t backwards;  /* records older than the one before, per kind */

	char log[MAX_LOGS][LOG_LEN];
	size_t nlog;
} e;

void
imu_log(int level, const char *fmt, ...)
{
	va_list ap;

	/* What the driver shows without -v. */
	if (level > IMU_LOG_INFO || e.nlog >= MAX_LOGS)
		return;
	va_start(ap, fmt);
	(void)vsnprintf(e.log[e.nlog++], LOG_LEN, fmt, ap);
	va_end(ap);
}

/* Log lines containing s. */
static size_t
logged(const char *s)
{
	size_t i, n;

	for (i = n = 0; i < e.nlog; i++)
		if (strstr(e.log[i], s) != NULL)
			n++;
	return (n);
}

static void
dump_log(void)
{
	size_t i;

	for (i = 0; i < e.nlog; i++)
		t_diag("log: %s", e.log[i]);
}

static int
bus_read(void *arg, uint8_t reg, uint8_t *buf, size_t len)
{
	int err;

	(void)arg;
	err = sim_read(&sim, reg, buf, len);
	if (err == 0 && reg == SIM_REG_WHO_AM_I && e.who_am_i != 0)
		buf[0] = e.who_am_i;
	return (err);
}

static int
bus_write(void *arg, uint8_t reg, const uint8_t *buf, size_t len)
{
	(void)arg;
	return (sim_write(&sim, reg, buf, len));
}

static void
bus_delay_us(void *arg, uint32_t us)
{
	(void)arg;
	sim_delay_us(&sim, us);
}

static uint64_t
bus_now_ns(void *arg)
{
	(void)arg;
	return (sim_now_ns(&sim));
}

static const struct imu_bus_ops ops = {
	.read = bus_read,
	.write = bus_write,
	.delay_us = bus_delay_us,
	.now_ns = bus_now_ns,
};

static int
hook_arm(void *arg, bool arm)
{
	(void)arg;
	e.armed = arm;
	return (0);
}

static void
hook_records(void *arg, const struct imu_record *r, size_t n)
{
	size_t i;

	(void)arg;
	for (i = 0; i < n; i++) {
		if (r[i].kind < 4) {
			if (r[i].t_ns < e.last_ns[r[i].kind])
				e.backwards++;
			e.last_ns[r[i].kind] = r[i].t_ns;
		}
		if (e.nrec < MAX_RECS)
			e.rec[e.nrec++] = r[i];
	}
}

static int
hook_poll(void *arg, bool on, uint32_t period_ms)
{
	(void)arg;
	e.poll_on = on;
	e.poll_ms = period_ms;
	if (on) {
		e.poll_set++;
		e.next_poll_us = sim.now_us + (uint64_t)period_ms * US_PER_MS;
	}
	return (0);
}

static int
hook_more(void *arg)
{
	(void)arg;
	e.more++;
	return (0);
}

static const struct imu_chip_hooks hooks = {
	.int_arm = hook_arm,
	.records = hook_records,
	.poll = hook_poll,
	.more = hook_more,
};

/* Hands each new INT2 edge to the chip, while armed, and any DRAIN. */
static void
pump(void)
{
	while (e.edges != sim.cnt.int2_edges || e.more > 0) {
		if (e.more > 0) {
			e.more--;
			imu_chip_drain(&chip);
			continue;
		}
		e.edges++;
		if (e.armed)
			imu_chip_int(&chip);
	}
}

/* Lets ms of virtual time pass, with the chip thread's events. */
static void
run_ms(uint32_t ms)
{
	uint64_t end;

	end = sim.now_us + (uint64_t)ms * US_PER_MS;
	while (sim.now_us < end) {
		sim_advance_us(&sim, US_PER_MS);
		if (e.hold) {
			/* Nothing reaches the busy thread; edges are lost. */
			e.edges = sim.cnt.int2_edges;
			continue;
		}
		pump();
		if (e.poll_on && sim.now_us >= e.next_poll_us) {
			e.next_poll_us += (uint64_t)e.poll_ms * US_PER_MS;
			imu_chip_poll(&chip);
			pump();
		}
		if (sim.now_us >= e.next_tick_us) {
			e.next_tick_us += IMU_CHIP_TICK_MS * US_PER_MS;
			e.tick_err = imu_chip_tick(&chip);
			pump();
		}
	}
}

/* Runs until ms before the next tick. */
static void
to_tick(uint32_t ms)
{
	uint64_t at;

	at = e.next_tick_us - (uint64_t)ms * US_PER_MS;
	if (sim.now_us < at)
		run_ms((uint32_t)((at - sim.now_us) / US_PER_MS));
}

static void
setup_with(bool have_int, const struct imu_config *cfg)
{
	struct imu_config def;

	memset(&e, 0, sizeof(e));
	sim_init(&sim);
	if (cfg == NULL) {
		imu_core_default_config(&def);
		cfg = &def;
	}
	imu_chip_init(&chip, &imu_part_asm330lhh, &ops, NULL, cfg, have_int,
	    "from the simulated sensor", &hooks);
	e.next_tick_us = sim.now_us + IMU_CHIP_TICK_MS * US_PER_MS;
}

static void
setup(void)
{
	setup_with(true, NULL);
}

static size_t
count_flag(size_t from, uint8_t flags)
{
	size_t i, n;

	for (i = from, n = 0; i < e.nrec; i++)
		if ((e.rec[i].flags & flags) == flags)
			n++;
	return (n);
}

/* What every test ends with: time order per kind and no rule broken. */
static void
check_common(void)
{
	if (!T_EQ_U32(e.backwards, 0) ||
	    !T_EQ_U32(sim.cnt.rule_violations, 0)) {
		t_diag("rule: %s", sim.rule != NULL ? sim.rule : "-");
		dump_log();
	}
}

static void
test_run_clean(void)
{
	struct imu_stats *st;
	uint32_t drains;

	setup();
	T_EQ_U32(imu_chip_start(&chip), 0);
	T_EQ_U32(chip.sm.state, IMU_SM_RUN);
	T_ASSERT(logged("INIT -> RUN: sensor running") == 1);
	run_ms(5000);
	st = imu_chip_stats(&chip);
	T_EQ_U32(st->state, IMU_STATE_RUN);
	/* About 104 accelerometer and 104 gyroscope records a second. */
	T_ASSERT(e.nrec > 1000);
	T_EQ_U32(count_flag(0, IMU_REC_LOST), 0);
	T_EQ_U32(st->int_missed, 0);
	T_EQ_U32(st->recoveries, 0);
	T_EQ_U32(st->chip_resets, 0);
	T_EQ_U32(st->i2c_errors, 0);
	T_EQ_U32(st->polls, 0);
	T_EQ_U32(st->overruns, 0);
	T_ASSERT(st->int_pulses > 40);
	T_ASSERT(!e.poll_on);
	T_EQ_U32(e.nlog, 1);
	/* A poll pulse sent before the timer stopped: no read, no count. */
	drains = st->drains;
	imu_chip_poll(&chip);
	T_EQ_U32(imu_chip_stats(&chip)->polls, 0);
	T_EQ_U32(imu_chip_stats(&chip)->drains, drains);
	check_common();
}

/* Design: chip not answering -> RECOVERY; every TICK a probe -> RUN. */
static void
test_mute(void)
{
	size_t before;
	struct imu_stats *st;

	setup();
	T_EQ_U32(imu_chip_start(&chip), 0);
	run_ms(2300);
	sim_fault_mute(&sim, true);
	/* The next tick's check fails three times at once. */
	run_ms(1000);
	T_EQ_U32(chip.sm.state, IMU_SM_RECOVERY);
	T_EQ_U32(logged("RUN -> RECOVERY: no answer from the simulated "
			"sensor (3 failed transfers in a row)"),
	    1);
	run_ms(3000);
	T_EQ_U32(chip.sm.state, IMU_SM_RECOVERY);
	/* One line for the first failed try; the rest are quiet. */
	T_EQ_U32(logged("no answer from the simulated sensor yet (Input/output "
			"error); trying again every second"),
	    1);
	st = imu_chip_stats(&chip);
	T_EQ_U32(st->recoveries, 1);
	T_ASSERT(st->i2c_errors >= 3 + 3);
	T_EQ_U32(st->state, IMU_STATE_RECOVERY);

	before = e.nrec;
	sim_fault_mute(&sim, false);
	run_ms(1500);
	T_EQ_U32(chip.sm.state, IMU_SM_RUN);
	T_EQ_U32(logged("RECOVERY -> RUN: sensor set up again"), 1);
	T_ASSERT(e.nrec > before + 100);
	/* The first record after the outage says so. */
	if (T_ASSERT(e.nrec > before))
		T_EQ_U32(e.rec[before].flags & (IMU_REC_LOST | IMU_REC_RESTART),
		    IMU_REC_LOST | IMU_REC_RESTART);
	T_EQ_U32(count_flag(before, IMU_REC_RESTART), 1);
	T_EQ_U32(imu_chip_stats(&chip)->recoveries, 1);
	check_common();
}

/* Design: chip reset / brown-out -> REINIT, chip_resets. */
static void
test_power_cycle(void)
{
	size_t before;
	struct imu_stats *st;

	setup();
	T_EQ_U32(imu_chip_start(&chip), 0);
	run_ms(2500);
	before = e.nrec;
	sim_fault_power_cycle(&sim);
	run_ms(1500);
	st = imu_chip_stats(&chip);
	T_EQ_U32(chip.sm.state, IMU_SM_RUN);
	T_EQ_U32(st->chip_resets, 1);
	T_EQ_U32(st->recoveries, 0);
	T_EQ_U32(logged("RUN -> REINIT: the sensor lost its set-up"), 1);
	T_EQ_U32(logged("REINIT -> RUN: sensor set up again"), 1);
	T_EQ_U32(count_flag(before, IMU_REC_LOST | IMU_REC_RESTART), 1);
	T_ASSERT(e.nrec > before + 100);
	check_common();
}

/* Design: INT lost -> POLL; an INT pulse -> RUN. */
static void
test_int_stuck(void)
{
	size_t before;
	struct imu_stats *st;
	uint32_t pulses;

	setup();
	T_EQ_U32(imu_chip_start(&chip), 0);
	run_ms(1500);
	/*
	 * Stuck 200 ms after a tick. The next tick saw edges before it, so
	 * only the three after it count.
	 */
	to_tick(800);
	sim_fault_int_stuck(&sim, true);
	run_ms(2900);
	T_EQ_U32(chip.sm.state, IMU_SM_RUN);
	T_EQ_U32(imu_chip_stats(&chip)->int_missed, 2);
	run_ms(1000);
	st = imu_chip_stats(&chip);
	T_EQ_U32(chip.sm.state, IMU_SM_POLL);
	T_EQ_U32(st->int_missed, 3);
	T_EQ_U32(chip.sm.cnt.polls, 1);
	T_ASSERT(e.poll_on);
	T_EQ_U32(e.poll_ms, imu_chip_poll_ms(&chip.core.cur.cfg));
	T_EQ_U32(logged("RUN -> POLL: interrupt lost (3 ticks with data and "
			"no interrupt)"),
	    1);

	/* Polling keeps the records coming, without an overrun. */
	before = e.nrec;
	pulses = st->int_pulses;
	run_ms(3000);
	st = imu_chip_stats(&chip);
	T_EQ_U32(chip.sm.state, IMU_SM_POLL);
	T_ASSERT(e.nrec > before + 3 * 200);
	T_ASSERT(st->polls > 15);
	T_EQ_U32(st->int_pulses, pulses);
	T_EQ_U32(st->int_missed, 3);
	T_EQ_U32(st->overruns, 0);
	T_EQ_U32(count_flag(0, IMU_REC_LOST), 0);

	/* INT2 rises again between two polls: back to RUN. */
	sim_fault_int_stuck(&sim, false);
	run_ms(500);
	T_EQ_U32(chip.sm.state, IMU_SM_RUN);
	T_ASSERT(!e.poll_on);
	T_EQ_U32(logged("POLL -> RUN: interrupts again"), 1);
	run_ms(3000);
	T_EQ_U32(chip.sm.state, IMU_SM_RUN);
	T_EQ_U32(imu_chip_stats(&chip)->int_missed, 3);
	check_common();
}

/* Design: a few NACKs in a row stay below the threshold. */
static void
test_nack_bursts(void)
{
	static const uint32_t at_ms[] = { 7, 90, 333, 499, 998, 999 };
	struct imu_stats *st;
	size_t i;

	setup();
	T_EQ_U32(imu_chip_start(&chip), 0);
	run_ms(1500);
	for (i = 0; i < sizeof(at_ms) / sizeof(at_ms[0]); i++) {
		/* at_ms after a tick: on the check, or on a FIFO read. */
		to_tick(1000 - at_ms[i]);
		sim_fault_nack(&sim, IMU_SM_FAILS - 1);
		run_ms(1000);
		T_EQ_U32(chip.sm.state, IMU_SM_RUN);
	}
	st = imu_chip_stats(&chip);
	T_EQ_U32(st->recoveries, 0);
	T_EQ_U32(st->chip_resets, 0);
	T_EQ_U32(st->i2c_errors,
	    (uint32_t)(sizeof(at_ms) / sizeof(at_ms[0])) * (IMU_SM_FAILS - 1));
	check_common();
}

/*
 * The threshold itself: three NACKs at a tick. RECOVERY tries the sensor
 * at once, which answers again.
 */
static void
test_nack_threshold(void)
{
	size_t before;

	setup();
	T_EQ_U32(imu_chip_start(&chip), 0);
	run_ms(1500);
	to_tick(1);
	before = e.nrec;
	sim_fault_nack(&sim, IMU_SM_FAILS);
	run_ms(1);
	T_EQ_U32(chip.sm.state, IMU_SM_RUN);
	T_EQ_U32(imu_chip_stats(&chip)->recoveries, 1);
	T_EQ_U32(logged("RUN -> RECOVERY"), 1);
	T_EQ_U32(logged("RECOVERY -> RUN: sensor set up again"), 1);
	T_EQ_U32(logged(" yet ("), 0);
	run_ms(1000);
	T_EQ_U32(chip.sm.state, IMU_SM_RUN);
	T_EQ_U32(count_flag(before, IMU_REC_LOST | IMU_REC_RESTART), 1);
	check_common();
}

/*
 * A power cycle met by a FIFO read: the chip does not answer while it
 * boots, so three reads fail and RECOVERY sets it up at once, after the
 * probe has waited for the boot to end.
 */
static void
test_power_cycle_read(void)
{
	size_t before;
	struct imu_stats *st;

	setup();
	T_EQ_U32(imu_chip_start(&chip), 0);
	run_ms(1500);
	before = e.nrec;
	sim_fault_power_cycle(&sim);
	imu_chip_drain(&chip);
	st = imu_chip_stats(&chip);
	T_EQ_U32(chip.sm.state, IMU_SM_RUN);
	T_EQ_U32(st->recoveries, 1);
	T_EQ_U32(st->i2c_errors, IMU_SM_FAILS);
	T_EQ_U32(logged("FIFO read: "), IMU_SM_FAILS);
	run_ms(1500);
	T_EQ_U32(chip.sm.state, IMU_SM_RUN);
	T_EQ_U32(imu_chip_stats(&chip)->chip_resets, 0);
	T_EQ_U32(count_flag(before, IMU_REC_LOST | IMU_REC_RESTART), 1);
	T_ASSERT(e.nrec > before + 200);
	check_common();
}

/* A failed FIFO read marks the next record. */
static void
test_drain_fail_marks_lost(void)
{
	size_t before;

	setup();
	T_EQ_U32(imu_chip_start(&chip), 0);
	run_ms(1500);
	before = e.nrec;
	sim_fault_nack(&sim, 1);
	/* The next INT edge's status read fails; the one after works. */
	run_ms(400);
	T_EQ_U32(chip.sm.state, IMU_SM_RUN);
	T_EQ_U32(imu_chip_stats(&chip)->i2c_errors, 1);
	T_EQ_U32(count_flag(before, IMU_REC_LOST), 1);
	T_EQ_U32(logged("FIFO read: "), 1);
	check_common();
}

/* Design: FIFO overrun -> LOST, overruns; continuous mode keeps going. */
static void
test_overrun(void)
{
	size_t before;
	struct imu_stats *st;

	setup();
	T_EQ_U32(imu_chip_start(&chip), 0);
	run_ms(1200);
	before = e.nrec;
	/* The FIFO holds about 1.6 s at 104 Hz. */
	e.hold = true;
	run_ms(2000);
	e.hold = false;
	run_ms(2000);
	st = imu_chip_stats(&chip);
	T_EQ_U32(chip.sm.state, IMU_SM_RUN);
	T_ASSERT(st->overruns >= 1);
	T_ASSERT(count_flag(before, IMU_REC_LOST) >= 1);
	/*
	 * The edge came while the thread was busy. The late tick read the
	 * FIFO; edges had come in the second before it, so none is counted.
	 */
	T_EQ_U32(st->int_missed, 0);
	T_ASSERT(e.nrec > before + 400);
	check_common();
}

/* -g none: the FIFO is polled from the start. */
static void
test_no_int_line(void)
{
	struct imu_stats *st;

	setup_with(false, NULL);
	T_EQ_U32(imu_chip_start(&chip), 0);
	T_EQ_U32(chip.sm.state, IMU_SM_POLL);
	T_ASSERT(e.poll_on);
	T_EQ_U32(logged("INIT -> POLL: sensor running; no INT2 line"), 1);
	/* The core armed nothing real; edges would be dropped anyway. */
	e.armed = false;
	run_ms(5000);
	st = imu_chip_stats(&chip);
	T_EQ_U32(st->state, IMU_STATE_POLL);
	T_ASSERT(e.nrec > 4 * 200);
	T_EQ_U32(st->int_missed, 0);
	T_EQ_U32(st->overruns, 0);
	T_EQ_U32(count_flag(0, IMU_REC_LOST), 0);
	/*
	 * After a power cycle it polls again. A poll in the boot, when the
	 * chip does not answer, makes it RECOVERY instead of REINIT.
	 */
	sim_fault_power_cycle(&sim);
	run_ms(1500);
	T_EQ_U32(chip.sm.state, IMU_SM_POLL);
	T_ASSERT(e.poll_on);
	st = imu_chip_stats(&chip);
	T_EQ_U32(st->chip_resets + st->recoveries, 1);
	check_common();
}

/* Design: chip not answering at start: attach anyway, RECOVERY. */
static void
test_absent_at_start(void)
{
	setup();
	sim_fault_mute(&sim, true);
	T_EQ_U32(imu_chip_start(&chip), 0);
	T_EQ_U32(chip.sm.state, IMU_SM_RECOVERY);
	T_EQ_U32(logged("INIT -> RECOVERY: no answer from the simulated "
			"sensor (Input/output error); trying again every "
			"second"),
	    1);
	run_ms(3500);
	T_EQ_U32(chip.sm.state, IMU_SM_RECOVERY);
	T_EQ_U32(e.nlog, 1);
	T_EQ_U32(e.nrec, 0);
	sim_fault_mute(&sim, false);
	run_ms(1500);
	T_EQ_U32(chip.sm.state, IMU_SM_RUN);
	T_EQ_U32(logged("RECOVERY -> RUN"), 1);
	T_ASSERT(e.nrec > 100);
	/* A first start, not a restart. */
	T_EQ_U32(count_flag(0, IMU_REC_RESTART), 0);
	T_EQ_U32(imu_chip_stats(&chip)->recoveries, 1);
	check_common();
}

/* Design: not an ASM330LHH -> exit, at start or once it answers. */
static void
test_wrong_part(void)
{
	setup();
	e.who_am_i = 0x6a;
	T_EQ_U32(imu_chip_start(&chip), ENODEV);
	T_EQ_U32(logged("the sensor is not an ASM330LHH"), 1);

	setup();
	sim_fault_mute(&sim, true);
	T_EQ_U32(imu_chip_start(&chip), 0);
	run_ms(1500);
	T_EQ_U32(e.tick_err, 0);
	e.who_am_i = 0x6a;
	sim_fault_mute(&sim, false);
	run_ms(1000);
	T_EQ_U32(e.tick_err, ENODEV);

	/* Once it ran, another WHO_AM_I is one more failed try. */
	setup();
	T_EQ_U32(imu_chip_start(&chip), 0);
	run_ms(1500);
	sim_fault_power_cycle(&sim);
	e.who_am_i = 0x6a;
	run_ms(1000);
	T_EQ_U32(e.tick_err, 0);
	T_EQ_U32(chip.sm.state, IMU_SM_RECOVERY);
}

/* A command that failed half-way: the sensor is set up again. */
static void
test_cmd_fail(void)
{
	struct imu_config cfg;
	int err;

	setup();
	T_EQ_U32(imu_chip_start(&chip), 0);
	run_ms(1500);
	cfg = chip.core.cur.cfg;
	cfg.odr_mhz = 208000;
	/* A set-up change that works changes nothing else. */
	err = imu_core_reconfig(&chip.core, &cfg);
	T_EQ_U32(err, 0);
	imu_chip_cmd_done(&chip, "set-up change", err);
	T_EQ_U32(chip.sm.state, IMU_SM_RUN);
	T_EQ_U32(e.nlog, 1);

	cfg.odr_mhz = 52000;
	sim_fault_nack(&sim, 1);
	err = imu_core_reconfig(&chip.core, &cfg);
	T_EQ_U32(err, EIO);
	T_ASSERT(!chip.core.running);
	imu_chip_cmd_done(&chip, "set-up change", err);
	T_EQ_U32(chip.sm.state, IMU_SM_RUN);
	T_ASSERT(chip.core.running);
	T_EQ_U32(logged("set-up change: "), 1);
	T_EQ_U32(logged("RUN -> REINIT: a command left the sensor stopped"), 1);
	T_EQ_U32(logged("REINIT -> RUN"), 1);
	T_EQ_U32(imu_chip_stats(&chip)->chip_resets, 0);
	T_EQ_U32(imu_chip_stats(&chip)->i2c_errors, 1);
	/* The set-up from before the command. */
	T_EQ_U32(chip.core.cur.cfg.odr_mhz, 208000);
	run_ms(1500);
	T_EQ_U32(chip.sm.state, IMU_SM_RUN);
	check_common();
}

/* A set-up change while polling gives the poll timer the new period. */
static void
test_cmd_poll_period(void)
{
	struct imu_config cfg;
	uint32_t ms;

	setup_with(false, NULL);
	T_EQ_U32(imu_chip_start(&chip), 0);
	ms = e.poll_ms;
	cfg = chip.core.cur.cfg;
	cfg.odr_mhz = 416000;
	T_EQ_U32(imu_core_reconfig(&chip.core, &cfg), 0);
	imu_chip_cmd_done(&chip, "set-up change", 0);
	T_ASSERT(e.poll_on);
	T_EQ_U32(e.poll_ms, imu_chip_poll_ms(&cfg));
	T_ASSERT(e.poll_ms < ms);
	T_EQ_U32(e.poll_set, 2);
	/* The same period again is not set again. */
	imu_chip_cmd_done(&chip, "time sync", 0);
	T_EQ_U32(e.poll_set, 2);
	run_ms(2000);
	T_EQ_U32(imu_chip_stats(&chip)->overruns, 0);
	check_common();
}

static void
test_poll_ms(void)
{
	struct imu_config cfg;

	imu_core_default_config(&cfg);
	/* 45 words at 104 * 3 + 1.6 words a second. */
	T_EQ_U32(imu_chip_poll_ms(&cfg), 45u * 1000000u / 313600u);
	cfg.odr_mhz = 416000;
	cfg.watermark = 1;
	T_EQ_U32(imu_chip_poll_ms(&cfg), IMU_CHIP_POLL_MIN_MS);
	/* Most of the FIFO, not one and a half watermarks. */
	cfg.odr_mhz = 12500;
	cfg.watermark = 400;
	cfg.temp_mhz = 0;
	cfg.ts_decimation = 32;
	T_EQ_U32(imu_chip_poll_ms(&cfg), 504u * 1000000u / (25000u + 390u));
	/* Above 504 words: one word past the watermark. */
	cfg.watermark = 511;
	T_EQ_U32(imu_chip_poll_ms(&cfg), 512u * 1000000u / (25000u + 390u));
}

/* Stop: poll timer off, the sensor powered down. */
static void
test_stop(void)
{
	setup_with(false, NULL);
	T_EQ_U32(imu_chip_start(&chip), 0);
	run_ms(1000);
	T_EQ_U32(imu_chip_stop(&chip), 0);
	T_ASSERT(!e.poll_on);
	T_EQ_U32(chip.sm.state, IMU_SM_INIT);
	T_EQ_U32(sim.reg[SIM_REG_CTRL1_XL], 0);
	T_EQ_U32(sim.reg[SIM_REG_CTRL2_G], 0);
	T_EQ_U32(sim.reg[SIM_REG_INT2_CTRL], 0);
	T_ASSERT(!e.armed);

	/* Never started: nothing to shut down, no transfer. */
	setup();
	sim_fault_mute(&sim, true);
	T_EQ_U32(imu_chip_start(&chip), 0);
	sim_fault_mute(&sim, false);
	T_EQ_U32(imu_chip_stop(&chip), 0);
	T_EQ_U32(sim.cnt.xfers, 1);
}

/* No new samples for a while is no fault. */
static void
test_freeze(void)
{
	size_t before;
	struct imu_stats *st;

	setup();
	T_EQ_U32(imu_chip_start(&chip), 0);
	run_ms(1500);
	sim_fault_freeze(&sim, true);
	run_ms(4000);
	before = e.nrec;
	sim_fault_freeze(&sim, false);
	run_ms(2000);
	st = imu_chip_stats(&chip);
	T_EQ_U32(chip.sm.state, IMU_SM_RUN);
	T_EQ_U32(st->int_missed, 0);
	T_EQ_U32(st->recoveries, 0);
	T_ASSERT(e.nrec > before + 200);
	check_common();
}

/* Design: bad word -> dropped, bad_words. */
static void
test_parity(void)
{
	setup();
	T_EQ_U32(imu_chip_start(&chip), 0);
	run_ms(1500);
	sim_fault_bad_parity(&sim);
	run_ms(1500);
	T_EQ_U32(chip.sm.state, IMU_SM_RUN);
	T_EQ_U32(imu_chip_stats(&chip)->bad_words, 1);
	T_EQ_U32(imu_chip_stats(&chip)->recoveries, 0);
	check_common();
}

int
main(void)
{
	static const struct t_case cases[] = {
		T_CASE(test_run_clean),
		T_CASE(test_mute),
		T_CASE(test_power_cycle),
		T_CASE(test_int_stuck),
		T_CASE(test_nack_bursts),
		T_CASE(test_nack_threshold),
		T_CASE(test_power_cycle_read),
		T_CASE(test_drain_fail_marks_lost),
		T_CASE(test_overrun),
		T_CASE(test_no_int_line),
		T_CASE(test_absent_at_start),
		T_CASE(test_wrong_part),
		T_CASE(test_cmd_fail),
		T_CASE(test_cmd_poll_period),
		T_CASE(test_poll_ms),
		T_CASE(test_stop),
		T_CASE(test_freeze),
		T_CASE(test_parity),
	};

	return (t_main(cases, T_NCASES(cases)));
}
