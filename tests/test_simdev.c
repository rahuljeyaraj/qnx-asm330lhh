/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Tests of the simulated backend (src/imu_simdev.c): the sim clock that
 * follows the host's, waits, INT events from INT2 edges, the script and
 * control lines, and the core running on it the way the driver's chip
 * thread does with "-b sim".
 */

#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "asm330lhh_sim.h"
#include "imu.h"
#include "imu_core.h"
#include "imu_log.h"
#include "imu_simdev.h"
#include "t.h"

#define MAX_RECS 4096

static struct imu_simdev sd;
static struct imu_core core;

/* The host side: a clock the test moves, and the INT events it got. */
static uint64_t host_us;
static bool sleep_moves; /* sleep_us() moves the host clock */
static uint32_t slept_us;
static uint32_t int_events;

static struct imu_record rec[MAX_RECS];
static size_t nrec;

void
imu_log(int level, const char *fmt, ...)
{
	(void)level;
	(void)fmt;
}

static uint64_t
h_now_us(void *arg)
{
	(void)arg;
	return (host_us);
}

static void
h_sleep_us(void *arg, uint32_t us)
{
	(void)arg;
	slept_us += us;
	if (sleep_moves)
		host_us += us;
}

static void
h_int_event(void *arg)
{
	(void)arg;
	int_events++;
}

static const struct imu_simdev_hooks hooks = {
	.now_us = h_now_us,
	.sleep_us = h_sleep_us,
	.int_event = h_int_event,
};

static int
c_arm(void *arg, bool arm)
{
	imu_simdev_arm(arg, arm);
	return (0);
}

static int
c_drain(void *arg)
{
	bool more;
	int err;

	(void)arg;
	do {
		err = imu_core_drain(&core, &more);
	} while (err == 0 && more);
	return (err);
}

static void
c_records(void *arg, const struct imu_record *r, size_t n)
{
	(void)arg;
	while (n-- > 0 && nrec < MAX_RECS)
		rec[nrec++] = *r++;
}

static void
setup(uint64_t start_us)
{
	host_us = start_us;
	sleep_moves = true;
	slept_us = 0;
	int_events = 0;
	nrec = 0;
	imu_simdev_init(&sd, &hooks);
}

static int
start_core(void)
{
	struct imu_core_hooks ch = {
		.arg = &sd,
		.int_arm = c_arm,
		.drain = c_drain,
		.records = c_records,
	};
	struct imu_config cfg;

	imu_core_init(&core, &imu_part_asm330lhh, &imu_simdev_bus_ops, &sd,
	    &ch);
	imu_core_default_config(&cfg);
	return (imu_core_start(&core, &cfg));
}

/*
 * What the chip thread does for ms milliseconds: a simulator tick every
 * 10 ms, and a drain for each INT event.
 */
static uint32_t
run_ms(uint32_t ms)
{
	uint32_t drains, seen, t;

	drains = 0;
	for (t = 0; t < ms; t += 10) {
		host_us += 10000;
		seen = int_events;
		imu_simdev_tick(&sd);
		while (seen != int_events) {
			seen++;
			if (c_drain(NULL) == 0)
				drains++;
		}
	}
	return (drains);
}

static size_t
count_kind(uint8_t kind)
{
	size_t i, n;

	for (i = n = 0; i < nrec; i++)
		if (rec[i].kind == kind)
			n++;
	return (n);
}

/* The sim clock starts at 0 and follows the host clock, never back. */
static void
test_clock_follows_host(void)
{
	setup(5000000);
	T_EQ_U64(sd.sim.now_us, 0);
	host_us += 1234;
	imu_simdev_tick(&sd);
	T_EQ_U64(sd.sim.now_us, 1234);
	T_EQ_U64(imu_simdev_bus_ops.now_ns(&sd), 1234000);
	host_us -= 1000;
	imu_simdev_tick(&sd);
	T_EQ_U64(sd.sim.now_us, 1234);
	host_us += 3000;
	imu_simdev_tick(&sd);
	T_EQ_U64(sd.sim.now_us, 3234);
}

/*
 * A wait moves the sim clock by the full time even when the host clock
 * did not move (the sleep woke early); later the sim clock waits for the
 * host to catch up.
 */
static void
test_delay_counts_in_full(void)
{
	setup(0);
	sleep_moves = false;
	imu_simdev_bus_ops.delay_us(&sd, 10000);
	T_EQ_U32(slept_us, 10000);
	T_EQ_U64(sd.sim.now_us, 10000);
	host_us = 4000;
	imu_simdev_tick(&sd);
	T_EQ_U64(sd.sim.now_us, 10000);
	host_us = 12000;
	imu_simdev_tick(&sd);
	T_EQ_U64(sd.sim.now_us, 12000);

	sleep_moves = true;
	imu_simdev_bus_ops.delay_us(&sd, 500);
	T_EQ_U64(sd.sim.now_us, 12500);
}

/* The bus operations reach the simulated chip. */
static void
test_bus_ops(void)
{
	uint8_t v;

	setup(0);
	T_EQ_U32(imu_simdev_bus_ops.read(&sd, SIM_REG_WHO_AM_I, &v, 1), 0);
	T_EQ_U32(v, SIM_WHO_AM_I);
	v = 0x30;
	T_EQ_U32(imu_simdev_bus_ops.write(&sd, SIM_REG_FIFO_CTRL1, &v, 1), 0);
	v = 0;
	T_EQ_U32(imu_simdev_bus_ops.read(&sd, SIM_REG_FIFO_CTRL1, &v, 1), 0);
	T_EQ_U32(v, 0x30);
	sim_fault_nack(&sd.sim, 1);
	T_EQ_U32(imu_simdev_bus_ops.read(&sd, SIM_REG_WHO_AM_I, &v, 1), EIO);
}

/*
 * Every rising edge of INT2 while armed is one INT event; edges while
 * disarmed are dropped, also when the backend is armed again later.
 */
static void
test_int_events(void)
{
	setup(0);
	T_EQ_U32(start_core(), 0);
	T_ASSERT(sd.armed);
	T_ASSERT(run_ms(1000) > 0);
	T_EQ_U32(int_events, sd.sim.cnt.int2_edges);
	T_EQ_U32(sd.events, int_events);

	imu_simdev_arm(&sd, false);
	int_events = 0;
	run_ms(500);
	T_EQ_U32(int_events, 0);
	/* Drain so the line drops and can rise again. */
	T_EQ_U32(c_drain(NULL), 0);
	imu_simdev_arm(&sd, true);
	T_EQ_U32(int_events, 0);
	run_ms(500);
	T_ASSERT(int_events > 0);
}

/*
 * The core runs on the backend as on the chip: records arrive with the
 * default motion (+1 g on Z, no rotation), sequence numbers are left to
 * the ring, and the simulator sees no broken rule.
 */
static void
test_core_on_simdev(void)
{
	size_t i, settled;
	uint64_t last;

	setup(1000);
	T_EQ_U32(start_core(), 0);
	run_ms(2000);
	T_EQ_U32(sd.sim.cnt.rule_violations, 0);
	if (sd.sim.cnt.rule_violations != 0)
		t_diag("rule: %s", sd.sim.rule);
	/* 104 Hz for about 2 s, less what the last drain left. */
	T_ASSERT(count_kind(IMU_REC_ACCEL) > 150);
	T_ASSERT(count_kind(IMU_REC_GYRO) > 150);
	T_ASSERT(count_kind(IMU_REC_TEMP) >= 2);

	settled = 0;
	last = 0;
	for (i = 0; i < nrec; i++) {
		if (rec[i].kind == IMU_REC_ACCEL) {
			T_ASSERT(rec[i].t_ns > last || last == 0);
			last = rec[i].t_ns;
		}
		if ((rec[i].flags & IMU_REC_SETTLING) != 0)
			continue;
		if (rec[i].kind == IMU_REC_ACCEL) {
			settled++;
			T_ASSERT(rec[i].v[0] > -2000 && rec[i].v[0] < 2000);
			T_ASSERT(rec[i].v[2] > 998000 && rec[i].v[2] < 1002000);
		} else if (rec[i].kind == IMU_REC_GYRO) {
			T_ASSERT(rec[i].v[0] > -100 && rec[i].v[0] < 100);
		}
	}
	T_ASSERT(settled > 100);
}

/* A script starts at once; a bad one is refused and the old one plays on. */
static void
test_script(void)
{
	static const char good[] = "0 motion 0 1000000 0 0 0 0\n"
				   "100 temp 30000\n";
	static const char bad[] = "0 temp 1\n0 jump\n";
	size_t line;

	setup(0);
	T_EQ_U32(imu_simdev_script(&sd, good, strlen(good), &line), 0);
	T_EQ_I64(sd.sim.accel_ug[1], 1000000);
	T_EQ_I64(sd.sim.accel_ug[2], 0);
	host_us += 100000;
	imu_simdev_tick(&sd);
	T_EQ_I64(sd.sim.temp_mc, 30000);

	T_EQ_U32(imu_simdev_script(&sd, bad, strlen(bad), &line), EINVAL);
	T_EQ_U32(line, 2);
	T_EQ_U32(sd.script.n, 2);
}

/*
 * Control lines run next to the script, and new ones end the mute,
 * stuck or freeze period of the old ones.
 */
static void
test_ctl(void)
{
	static const char mute[] = "0 mute 60000\n0 stuck 60000\n"
				   "0 freeze 60000\n";
	static const char temp[] = "0 temp -5000\n";
	size_t line;

	setup(0);
	T_EQ_U32(imu_simdev_ctl(&sd, mute, strlen(mute), &line), 0);
	T_ASSERT(sd.sim.mute);
	T_ASSERT(sd.sim.int_stuck);
	T_ASSERT(sd.sim.freeze);
	T_EQ_U32(imu_simdev_ctl(&sd, temp, strlen(temp), &line), 0);
	T_ASSERT(!sd.sim.mute);
	T_ASSERT(!sd.sim.int_stuck);
	T_ASSERT(!sd.sim.freeze);
	T_EQ_I64(sd.sim.temp_mc, -5000);
	T_EQ_U32(imu_simdev_ctl(&sd, "x\n", 2, &line), EINVAL);
	T_EQ_U32(line, 1);
}

/* "freeze" stops the samples: no new records and no INT events. */
static void
test_freeze(void)
{
	static const char freeze[] = "0 freeze 3000\n";
	size_t line;
	uint32_t ev;

	setup(0);
	T_EQ_U32(start_core(), 0);
	run_ms(500);
	T_EQ_U32(imu_simdev_ctl(&sd, freeze, strlen(freeze), &line), 0);
	T_EQ_U32(c_drain(NULL), 0);
	nrec = 0;
	ev = int_events;
	run_ms(2000);
	T_EQ_U32(int_events, ev);
	T_EQ_U32(nrec, 0);
	run_ms(2000);
	T_ASSERT(nrec > 0);
}

/* A self-test offset set by a control line makes the self-test fail. */
static void
test_ctl_selftest(void)
{
	static const char small[] = "0 selftest 10000 10000\n";
	struct imu_selftest res;
	size_t line;

	setup(0);
	T_EQ_U32(start_core(), 0);
	memset(&res, 0, sizeof(res));
	res.size = sizeof(res);
	T_EQ_U32(imu_core_selftest(&core, &res), 0);
	T_EQ_U32(res.accel.result, IMU_SELFTEST_PASS);
	T_EQ_U32(res.gyro.result, IMU_SELFTEST_PASS);

	T_EQ_U32(imu_simdev_ctl(&sd, small, strlen(small), &line), 0);
	memset(&res, 0, sizeof(res));
	res.size = sizeof(res);
	T_EQ_U32(imu_core_selftest(&core, &res), 0);
	T_EQ_U32(res.accel.result, IMU_SELFTEST_FAIL);
	T_EQ_U32(res.gyro.result, IMU_SELFTEST_FAIL);
	T_EQ_U32(sd.sim.cnt.rule_violations, 0);
}

static const struct t_case cases[] = {
	T_CASE(test_clock_follows_host),
	T_CASE(test_delay_counts_in_full),
	T_CASE(test_bus_ops),
	T_CASE(test_int_events),
	T_CASE(test_core_on_simdev),
	T_CASE(test_script),
	T_CASE(test_ctl),
	T_CASE(test_freeze),
	T_CASE(test_ctl_selftest),
};

int
main(void)
{
	return (t_main(cases, T_NCASES(cases)));
}
