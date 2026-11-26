/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The simulated ASM330LHH behind the core's bus operations. See
 * imu_simdev.h. Everything runs on the chip thread, or at start-up before
 * the chip thread exists.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "imu_simdev.h"

static int simdev_read(void *arg, uint8_t reg, uint8_t *buf, size_t len);
static int simdev_write(void *arg, uint8_t reg, const uint8_t *buf, size_t len);
static void simdev_delay_us(void *arg, uint32_t us);
static uint64_t simdev_now_ns(void *arg);

const struct imu_bus_ops imu_simdev_bus_ops = {
	.read = simdev_read,
	.write = simdev_write,
	.delay_us = simdev_delay_us,
	.now_ns = simdev_now_ns,
};

/*
 * Moves the sim clock up to the host clock. The sim clock never goes
 * back: after a wait it may be ahead, and then stays put until the host
 * clock catches up.
 */
static void
sync_clock(struct imu_simdev *sd)
{
	uint64_t now, t;

	now = sd->h.now_us(sd->h.arg);
	t = now > sd->start_us ? now - sd->start_us : 0;
	if (sd->sim.now_us < t)
		sim_advance_us(&sd->sim, t - sd->sim.now_us);
}

/*
 * Passes the simulator's new INT2 edges on as INT events, one each, while
 * armed. Counting edges, not watching the level, sees every rising edge
 * even when the line fell and rose again between two looks.
 */
static void
pass_edges(struct imu_simdev *sd)
{
	uint32_t n;

	n = sd->sim.cnt.int2_edges - sd->edges;
	sd->edges = sd->sim.cnt.int2_edges;
	if (!sd->armed)
		return;
	while (n-- > 0) {
		sd->events++;
		sd->h.int_event(sd->h.arg);
	}
}

void
imu_simdev_init(struct imu_simdev *sd, const struct imu_simdev_hooks *h)
{
	memset(sd, 0, sizeof(*sd));
	sd->h = *h;
	sim_init(&sd->sim);
	sd->start_us = sd->h.now_us(sd->h.arg);
}

int
imu_simdev_script(struct imu_simdev *sd, const char *text, size_t len,
    size_t *bad_line)
{
	struct sim_script sc;
	int error;

	if ((error = sim_script_parse(&sc, text, len, bad_line)) != 0)
		return (error);
	sync_clock(sd);
	sd->script = sc;
	sim_script_start(&sd->script, &sd->sim);
	(void)sim_script_run(&sd->script, &sd->sim);
	return (0);
}

int
imu_simdev_ctl(struct imu_simdev *sd, const char *text, size_t len,
    size_t *bad_line)
{
	struct sim_script sc;
	int error;

	if ((error = sim_script_parse(&sc, text, len, bad_line)) != 0)
		return (error);
	if (sd->ctl.muting)
		sim_fault_mute(&sd->sim, false);
	if (sd->ctl.sticking)
		sim_fault_int_stuck(&sd->sim, false);
	if (sd->ctl.freezing)
		sim_fault_freeze(&sd->sim, false);
	sync_clock(sd);
	sd->ctl = sc;
	sim_script_start(&sd->ctl, &sd->sim);
	(void)sim_script_run(&sd->ctl, &sd->sim);
	return (0);
}

void
imu_simdev_arm(struct imu_simdev *sd, bool on)
{
	pass_edges(sd);
	sd->armed = on;
}

void
imu_simdev_tick(struct imu_simdev *sd)
{
	sync_clock(sd);
	(void)sim_script_run(&sd->script, &sd->sim);
	(void)sim_script_run(&sd->ctl, &sd->sim);
	pass_edges(sd);
}

static int
simdev_read(void *arg, uint8_t reg, uint8_t *buf, size_t len)
{
	struct imu_simdev *sd = arg;

	sync_clock(sd);
	return (sim_read(&sd->sim, reg, buf, len));
}

static int
simdev_write(void *arg, uint8_t reg, const uint8_t *buf, size_t len)
{
	struct imu_simdev *sd = arg;

	sync_clock(sd);
	return (sim_write(&sd->sim, reg, buf, len));
}

/*
 * Waits on the host clock, then makes sure the sim clock moved at least
 * us, so a wait the core makes counts in full against the times the
 * simulator checks (boot, reset, settling), even if the host woke early.
 */
static void
simdev_delay_us(void *arg, uint32_t us)
{
	struct imu_simdev *sd = arg;
	uint64_t want;

	want = sd->sim.now_us + us;
	sd->h.sleep_us(sd->h.arg, us);
	sync_clock(sd);
	if (sd->sim.now_us < want)
		sim_advance_us(&sd->sim, want - sd->sim.now_us);
}

static uint64_t
simdev_now_ns(void *arg)
{
	struct imu_simdev *sd = arg;

	sync_clock(sd);
	return (sim_now_ns(&sd->sim));
}
