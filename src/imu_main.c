/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * imu-asm330lhh: start-up, the chip thread and shutdown.
 *
 * main() parses the options, opens the sensor's backend (the I2C bus and
 * the INT2 pin, or the simulated chip), attaches the device path as root,
 * drops to the user given with -U, and starts two threads:
 *   - the chip thread, which owns the sensor: it brings it up, reads the
 *     FIFO on each INT2 edge, runs the clients' commands and the timers;
 *   - the signal thread, which turns SIGTERM, SIGINT and SIGHUP into a
 *     stop event for the chip thread.
 * The main thread then runs the resource manager until the chip thread,
 * having shut the sensor down, stops it.
 */

#ifdef __USAGE
%C - driver for the ST ASM330LHH 6-axis IMU

%C [options]

Sensor:
 -b backend i2c (default) or sim: a simulated ASM330LHH inside the
            driver, for testing without the sensor (-d, -a, -g ignored)
 -d path    I2C device (default /dev/i2c1)
 -a addr    I2C address, 0x6a or 0x6b (default 0x6b)
 -g gpio    GPIO of the INT2 line, 0 to 27, or none (default 22)
 -p part    sensor part: asm330lhh (the only one supported)
 -r hz      data rate of both sensors: 12.5, 26, 52, 104, 208 or 416
            (default 104)
 -A g       accelerometer full scale: 2, 4, 8 or 16 (default 4)
 -G dps     gyroscope full scale: 125, 250, 500, 1000, 2000 or 4000
            (default 500)
 -w words   FIFO words that raise the interrupt, 1 to 511 (default 30)
 -T hz      temperature records: 0 (none), 1.6, 12.5 or 52, at most
            the data rate (default 1.6)
 -t n       one timestamp word every 1, 8 or 32 time slots (default 1)
 -B words   most FIFO words per I2C read, 1 to 512 (default 32)
 -s file    sim: script of motions and faults, played from the start
 -c file    sim: control file, read once a second and then deleted

Device:
 -n path    path to attach (default /dev/imu0)
 -m mode    permissions of the path, octal, at most 0777 (default 0644).
            Changing the set-up or running the self-test needs write
            permission.
 -q n       records kept for the readers, a power of two, 64 to 65536
            (default 1024)
 -U uid:gid[,gid...]
            user ID, group ID and supplementary group IDs to run as
            once the path is attached. Attaching a path needs root, so
            start as root and give -U.
 -P prio    priority of the thread that reads the sensor, 1 to 255
            (default 21)
 -v         more log output (repeat for more)

The driver runs in the foreground and logs to the system log (slog2info)
and to standard error. It stops on SIGTERM, SIGINT or SIGHUP.
#endif

#include <sys/slog2.h>

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "imu.h"
#include "imu_core.h"
#include "imu_log.h"
#include "imu_opts.h"
#include "imu_qnx.h"
#include "imu_resmgr.h"
#include "imu_simdev.h"
#include "version.h"

#ifndef IMU_VERSION
#error "IMU_VERSION is not defined; see version.h"
#endif

#define IMU_NAME     "imu-asm330lhh"
#define IMU_LOG_LINE 256

/* Waiting for the I2C and GPIO resource managers at boot. */
#define PATH_WAIT_MS 10000
#define GPIO_PATH    "/dev/gpio/msg"

#define TICK_MS	     1000 /* checks, retries and the control file */
#define SIMTICK_MS   10	  /* the simulated chip's clock and its INT2 */

/* A script or control file is small: a few lines. */
#define SIM_FILE_MAX 8192

/* Lines of one kind per second, so a fault cannot flood the log. */
#define LOG_BURST 5

/* Lets at most LOG_BURST lines through per second. */
struct rate_limit {
	time_t sec;
	unsigned int n;
};

struct imu_drv {
	struct imu_opts o;
	struct imu_qnx *q;
	struct imu_simdev sd;
	struct imu_core core;
	struct imu_rm rm;
	const struct imu_bus_ops *ops;
	void *bus_arg;

	/* Chip thread only. */
	bool started;	      /* imu_core_start() succeeded */
	bool start_logged;    /* a failed start was logged */
	struct imu_stats st;  /* counters the core does not keep */
	struct imu_info info; /* what DCMD_IMU_GET_INFO returns */
	struct rate_limit rl_bus;
	char file_buf[SIM_FILE_MAX];

	atomic_int stop_signo; /* set by the signal thread */
	int exit_code;
};

static struct imu_drv drv;
static slog2_buffer_t log_buf;
static int log_level = IMU_LOG_INFO;
static sigset_t stop_signals;

void
imu_log(int level, const char *fmt, ...)
{
	static const uint8_t severity[] = {
		[IMU_LOG_ERR] = SLOG2_ERROR,
		[IMU_LOG_WARN] = SLOG2_WARNING,
		[IMU_LOG_INFO] = SLOG2_INFO,
		[IMU_LOG_DEBUG] = SLOG2_DEBUG1,
	};
	static bool slog_failed;
	char line[IMU_LOG_LINE];
	va_list ap;
	int n;

	if (level < IMU_LOG_ERR || level > log_level)
		return;
	n = snprintf(line, sizeof(line), "%s: ", IMU_NAME);
	va_start(ap, fmt);
	vsnprintf(line + n, sizeof(line) - n, fmt, ap);
	va_end(ap);

	fprintf(stderr, "%s\n", line);
	if (log_buf != NULL &&
	    slog2c(log_buf, 0, severity[level], line) == -1 && !slog_failed) {
		slog_failed = true;
		fprintf(stderr, "%s: slog2c: %s\n", IMU_NAME, strerror(errno));
	}
}

/*
 * Registers the slog2 buffer. Without one (no slogger2 running) the
 * driver still logs to standard error.
 */
static void
log_open(int verbose)
{
	slog2_buffer_set_config_t cfg;

	memset(&cfg, 0, sizeof(cfg));
	cfg.buffer_set_name = IMU_NAME;
	cfg.num_buffers = 1;
	cfg.verbosity_level = SLOG2_DEBUG1;
	cfg.buffer_config[0].buffer_name = IMU_NAME;
	cfg.buffer_config[0].num_pages = 4;
	if (slog2_register(&cfg, &log_buf, 0) == -1) {
		log_buf = NULL;
		fprintf(stderr, "%s: slog2_register: %s\n", IMU_NAME,
		    strerror(errno));
	}
	log_level = IMU_LOG_INFO + verbose;
	if (log_level > IMU_LOG_DEBUG)
		log_level = IMU_LOG_DEBUG;
}

static bool
rate_ok(struct rate_limit *rl)
{
	time_t now;

	now = time(NULL);
	if (now != rl->sec) {
		rl->sec = now;
		rl->n = 0;
	}
	return (rl->n++ < LOG_BURST);
}

static uint64_t
mono_ns(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ((uint64_t)ts.tv_sec * 1000000000u + (uint64_t)ts.tv_nsec);
}

/*
 * Gives up root for good: supplementary groups first, then the group,
 * then the user, because each later call needs the privilege the earlier
 * ones still have. setuid() as root sets the real, effective and saved
 * user IDs, so getting root back must fail afterwards.
 */
static int
drop_privileges(const struct imu_opts *o)
{
	gid_t groups[IMU_OPTS_MAX_GROUPS];
	size_t i;
	int error;

	for (i = 0; i < o->ngroups; i++)
		groups[i] = (gid_t)o->groups[i];
	if (setgroups((int)o->ngroups, groups) == -1) {
		error = errno;
		imu_log(IMU_LOG_ERR, "setgroups: %s", strerror(error));
		return (error);
	}
	if (setgid((gid_t)o->gid) == -1) {
		error = errno;
		imu_log(IMU_LOG_ERR, "setgid %u: %s", (unsigned)o->gid,
		    strerror(error));
		return (error);
	}
	if (setuid((uid_t)o->uid) == -1) {
		error = errno;
		imu_log(IMU_LOG_ERR, "setuid %u: %s", (unsigned)o->uid,
		    strerror(error));
		return (error);
	}
	if (setuid(0) != -1) {
		imu_log(IMU_LOG_ERR, "root privileges are still available");
		return (EPERM);
	}
	return (0);
}

/*
 * Reads the whole of a small file into d->file_buf. Returns its length,
 * or -1 with errno set (EFBIG if it does not fit).
 */
static ssize_t
read_file(struct imu_drv *d, const char *path)
{
	ssize_t n, total;
	int fd;

	fd = open(path, O_RDONLY);
	if (fd == -1)
		return (-1);
	total = 0;
	for (;;) {
		n = read(fd, d->file_buf + total,
		    sizeof(d->file_buf) - (size_t)total);
		if (n == -1 && errno == EINTR)
			continue;
		if (n <= 0)
			break;
		total += n;
		if ((size_t)total == sizeof(d->file_buf)) {
			n = -1;
			errno = EFBIG;
			break;
		}
	}
	if (n == -1) {
		n = errno;
		close(fd);
		errno = (int)n;
		return (-1);
	}
	close(fd);
	return (total);
}

/* The -s script: read and started once, at start-up. */
static int
load_script(struct imu_drv *d)
{
	size_t line;
	ssize_t len;
	int error;

	len = read_file(d, d->o.script);
	if (len == -1) {
		error = errno;
		imu_log(IMU_LOG_ERR, "-s %s: %s", d->o.script, strerror(error));
		return (error);
	}
	error = imu_simdev_script(&d->sd, d->file_buf, (size_t)len, &line);
	if (error != 0) {
		imu_log(IMU_LOG_ERR, "-s %s: line %zu: %s", d->o.script, line,
		    error == E2BIG ? "too many lines" : "not a command");
		return (error);
	}
	imu_log(IMU_LOG_INFO, "script %s: %zu line%s", d->o.script,
	    d->sd.script.n, d->sd.script.n == 1 ? "" : "s");
	return (0);
}

/*
 * The -c control file: if it exists, its lines run now and it is deleted,
 * so the next lines can be written to it. Chip thread, each tick.
 */
static void
poll_ctl(struct imu_drv *d)
{
	size_t line;
	ssize_t len;
	int error;

	len = read_file(d, d->o.ctl);
	if (len == -1) {
		error = errno;
		if (error == ENOENT)
			return;
		imu_log(IMU_LOG_WARN, "-c %s: %s", d->o.ctl, strerror(error));
	}
	if (unlink(d->o.ctl) == -1)
		imu_log(IMU_LOG_WARN, "-c %s: delete: %s", d->o.ctl,
		    strerror(errno));
	if (len == -1)
		return;
	error = imu_simdev_ctl(&d->sd, d->file_buf, (size_t)len, &line);
	if (error != 0)
		imu_log(IMU_LOG_WARN, "-c %s: line %zu: %s; not run", d->o.ctl,
		    line, error == E2BIG ? "too many lines" : "not a command");
	else
		imu_log(IMU_LOG_INFO, "control file: %zu line%s", d->sd.ctl.n,
		    d->sd.ctl.n == 1 ? "" : "s");
}

/* The simulated chip's hooks. */
static uint64_t
sim_now_us(void *arg)
{
	(void)arg;
	return (mono_ns() / 1000);
}

static void
sim_sleep_us(void *arg, uint32_t us)
{
	struct timespec ts;

	(void)arg;
	ts.tv_sec = us / 1000000u;
	ts.tv_nsec = (long)(us % 1000000u) * 1000;
	while (nanosleep(&ts, &ts) == -1 && errno == EINTR)
		;
}

static void
sim_int_event(void *arg)
{
	struct imu_drv *d = arg;
	int error;

	error = imu_qnx_send(d->q, IMU_QNX_EV_INT);
	if (error != 0 && rate_ok(&d->rl_bus))
		imu_log(IMU_LOG_ERR, "INT event: %s", strerror(error));
}

/* The core's hooks; chip thread. */
static int
core_int_arm(void *arg, bool arm)
{
	struct imu_drv *d = arg;

	if (d->o.backend == IMU_BACKEND_SIM) {
		imu_simdev_arm(&d->sd, arm);
		return (0);
	}
	if (d->o.gpio == IMU_OPTS_NO_GPIO)
		return (0);
	return (imu_qnx_int_arm(d->q, arm));
}

static void
bus_error(struct imu_drv *d, const char *what, int error)
{
	d->st.i2c_errors++;
	if (!rate_ok(&d->rl_bus))
		return;
	if (d->o.backend == IMU_BACKEND_I2C)
		imu_log(IMU_LOG_ERR, "%s: %s (I2C status 0x%x)", what,
		    strerror(error), (unsigned)imu_qnx_i2c_status(d->q));
	else
		imu_log(IMU_LOG_ERR, "%s: %s", what, strerror(error));
}

/*
 * Reads the FIFO once. If words are left (a fast stream), a DRAIN event
 * brings the chip thread back here after the events already queued.
 */
static int
drain(struct imu_drv *d)
{
	bool more;
	int error;

	error = imu_core_drain(&d->core, &more);
	if (error == 0 && more)
		error = imu_qnx_send(d->q, IMU_QNX_EV_DRAIN);
	return (error);
}

static int
core_drain(void *arg)
{
	return (drain(arg));
}

static void
core_records(void *arg, const struct imu_record *r, size_t n)
{
	struct imu_drv *d = arg;

	imu_rm_records(&d->rm, r, n);
}

/* What DCMD_IMU_GET_INFO returns for the set-up the chip runs now. */
static void
update_info(struct imu_drv *d)
{
	const struct imu_core_setup *s = &d->core.cur;

	if (s->odr == NULL)
		return;
	d->info.who_am_i = d->core.part->who_am_i;
	d->info.config = s->cfg;
	d->info.accel_ug_per_lsb = s->accel_fs->per_lsb;
	d->info.gyro_udps_per_lsb = s->gyro_fs->per_lsb;
}

static void
publish(struct imu_drv *d, bool info)
{
	struct imu_stats *st = &d->st;

	st->fifo_words = d->core.stats.words;
	st->overruns = d->core.stats.overruns;
	st->drains = d->core.stats.drains;
	st->bad_words = d->core.fifo.stats.bad_words;
	st->t_est = d->core.fifo.stats.t_est;
	if (info)
		update_info(d);
	imu_rm_publish(&d->rm, info ? &d->info : NULL, st);
}

static void
describe(char *buf, size_t len, const struct imu_config *c)
{
	char hz[16];

	imu_opts_hz(hz, sizeof(hz), c->odr_mhz);
	snprintf(buf, len, "%s Hz, +-%u g, +-%u dps, watermark %u", hz,
	    (unsigned)c->accel_fs_g, (unsigned)c->gyro_fs_dps,
	    (unsigned)c->watermark);
}

/*
 * Brings the sensor up. A sensor that does not answer is tried again on
 * each tick; one that is not an ASM330LHH stops the driver. Returns false
 * if the driver must stop.
 */
static bool
chip_start(struct imu_drv *d)
{
	int error;

	error = imu_core_start(&d->core, &d->o.cfg);
	if (error == 0) {
		d->started = true;
		d->st.state = IMU_STATE_RUN;
		imu_log(IMU_LOG_INFO, "sensor running");
		publish(d, true);
		return (true);
	}
	if (error == ENODEV || error == EINVAL) {
		imu_log(IMU_LOG_ERR, "%s",
		    error == ENODEV ? "the sensor is not an ASM330LHH" :
				      "the sensor set-up is not valid");
		return (false);
	}
	if (!d->start_logged) {
		d->start_logged = true;
		d->st.recoveries++;
		if (d->o.backend == IMU_BACKEND_I2C)
			imu_log(IMU_LOG_ERR,
			    "no ASM330LHH at 0x%02x on %s: %s; trying again "
			    "every second",
			    d->o.addr, d->o.i2c_path, strerror(error));
		else
			imu_log(IMU_LOG_ERR,
			    "the simulated sensor does not start: %s; trying "
			    "again every second",
			    strerror(error));
	}
	d->st.state = IMU_STATE_RECOVERY;
	return (true);
}

/*
 * The tick: a sensor that has not started is tried again; a running one
 * is checked for a lost set-up (a reset or brown-out) and read, which
 * catches data whose INT2 edge did not arrive.
 */
static bool
tick(struct imu_drv *d)
{
	bool match;
	int error;

	if (d->o.ctl != NULL)
		poll_ctl(d);
	if (!d->started)
		return (chip_start(d));
	if (!d->core.running)
		return (true);
	error = imu_core_check(&d->core, &match);
	if (error != 0) {
		bus_error(d, "check", error);
		return (true);
	}
	if (!match) {
		d->st.chip_resets++;
		imu_log(IMU_LOG_WARN,
		    "the sensor lost its set-up: starting "
		    "it again");
		error = imu_core_reinit(&d->core);
		if (error != 0)
			bus_error(d, "re-init", error);
		publish(d, true);
	}
	if (d->core.running && (error = drain(d)) != 0)
		bus_error(d, "FIFO read", error);
	return (true);
}

static void
cmd_set_config(struct imu_drv *d, struct imu_rm_cmd *cmd)
{
	char what[80];
	int error;

	if (!d->core.running) {
		cmd->error = EAGAIN;
		return;
	}
	cmd->error = imu_core_cfg_check(d->core.part, &cmd->u.cfg);
	if (cmd->error != 0)
		return;
	cmd->error = imu_core_reconfig(&d->core, &cmd->u.cfg);
	d->st.configs++;
	if (cmd->error == 0) {
		describe(what, sizeof(what), &cmd->u.cfg);
		imu_log(IMU_LOG_INFO, "set-up changed: %s", what);
		return;
	}
	bus_error(d, "set-up change", cmd->error);
	/* The sensors are off: start again with the set-up from before. */
	error = imu_core_reinit(&d->core);
	if (error != 0)
		bus_error(d, "re-init", error);
}

static const char *
st_result(uint32_t r)
{
	switch (r) {
	case IMU_SELFTEST_PASS:
		return ("pass");
	case IMU_SELFTEST_FAIL:
		return ("fail");
	default:
		return ("error");
	}
}

static void
cmd_selftest(struct imu_drv *d, struct imu_rm_cmd *cmd)
{
	struct imu_selftest *res = &cmd->u.st;
	int error;

	memset(res, 0, sizeof(*res));
	if (!d->core.running) {
		cmd->error = EAGAIN;
		return;
	}
	res->size = sizeof(*res);
	cmd->error = imu_core_selftest(&d->core, res);
	d->st.configs++;
	if (res->accel.result == 0 && res->gyro.result == 0) {
		/* Nothing ran: there is no result to return. */
		res->size = 0;
	} else {
		imu_log(IMU_LOG_INFO,
		    "self-test: accelerometer %s (%d %d %d ug), gyroscope %s "
		    "(%d %d %d mdps)",
		    st_result(res->accel.result), (int)res->accel.delta[0],
		    (int)res->accel.delta[1], (int)res->accel.delta[2],
		    st_result(res->gyro.result), (int)res->gyro.delta[0],
		    (int)res->gyro.delta[1], (int)res->gyro.delta[2]);
	}
	if (cmd->error != 0) {
		bus_error(d, "self-test", cmd->error);
		if (!d->core.running &&
		    (error = imu_core_reinit(&d->core)) != 0)
			bus_error(d, "re-init", error);
	}
}

static void
cmd_time_sync(struct imu_drv *d, struct imu_rm_cmd *cmd)
{
	struct imu_time_sync *ts = &cmd->u.sync;
	uint32_t ticks;

	memset(ts, 0, sizeof(*ts));
	if (!d->core.running) {
		cmd->error = EAGAIN;
		return;
	}
	ts->mono_before_ns = mono_ns();
	cmd->error = imu_core_time_now(&d->core, &ticks);
	ts->mono_after_ns = mono_ns();
	if (cmd->error != 0) {
		bus_error(d, "time sync", cmd->error);
		return;
	}
	ts->size = sizeof(*ts);
	ts->sensor_ns = imu_fifo_time_ns(&d->core.fifo, ticks);
}

static void
run_cmd(struct imu_drv *d)
{
	struct imu_rm_cmd cmd;

	if (!imu_rm_cmd_take(&d->rm, &cmd))
		return;
	switch (cmd.kind) {
	case IMU_RM_CMD_SET_CONFIG:
		cmd_set_config(d, &cmd);
		break;
	case IMU_RM_CMD_SELFTEST:
		cmd_selftest(d, &cmd);
		break;
	case IMU_RM_CMD_TIME_SYNC:
		cmd_time_sync(d, &cmd);
		break;
	}
	publish(d, true);
	imu_rm_cmd_done(&d->rm, &cmd);
}

/*
 * The chip thread: the only thread that talks to the sensor. It waits for
 * one event at a time on the platform layer's channel (design: threads
 * and the pulse path).
 */
static void *
chip_thread(void *arg)
{
	struct imu_drv *d = arg;
	enum imu_qnx_event ev;
	bool run;
	int error;

	run = chip_start(d);
	while (run) {
		error = imu_qnx_wait(d->q, 0, &ev);
		if (error != 0) {
			imu_log(IMU_LOG_ERR, "wait: %s", strerror(error));
			run = false;
			break;
		}
		switch (ev) {
		case IMU_QNX_EV_SIMTICK:
			imu_simdev_tick(&d->sd);
			break;
		case IMU_QNX_EV_INT:
		case IMU_QNX_EV_POLL:
		case IMU_QNX_EV_DRAIN:
			if (ev == IMU_QNX_EV_INT)
				d->st.int_pulses++;
			else if (ev == IMU_QNX_EV_POLL)
				d->st.polls++;
			if (d->core.running && (error = drain(d)) != 0)
				bus_error(d, "FIFO read", error);
			break;
		case IMU_QNX_EV_TICK:
			run = tick(d);
			break;
		case IMU_QNX_EV_CMD:
			run_cmd(d);
			break;
		case IMU_QNX_EV_STOP:
			goto out_stop;
		}
		publish(d, false);
	}
	/* Not from a signal: the driver cannot go on. */
	d->exit_code = 1;

out_stop:
	if (d->started && (error = imu_core_stop(&d->core)) != 0)
		imu_log(IMU_LOG_WARN, "sensor shutdown: %s", strerror(error));
	error = imu_rm_stop(&d->rm, atomic_load(&d->stop_signo));
	if (error != 0) {
		imu_log(IMU_LOG_ERR, "stop pulse: %s", strerror(error));
		exit(1);
	}
	return (NULL);
}

/* Waits for a stop signal and passes it on to the chip thread. */
static void *
signal_thread(void *arg)
{
	struct imu_drv *d = arg;
	siginfo_t info;
	int error, signo;

	for (;;) {
		signo = sigwaitinfo(&stop_signals, &info);
		if (signo == -1) {
			if (errno == EINTR)
				continue;
			imu_log(IMU_LOG_ERR, "sigwaitinfo: %s",
			    strerror(errno));
			exit(1);
		}
		atomic_store(&d->stop_signo, signo);
		error = imu_qnx_send(d->q, IMU_QNX_EV_STOP);
		if (error != 0) {
			imu_log(IMU_LOG_ERR, "stop event: %s", strerror(error));
			exit(1);
		}
		return (NULL);
	}
}

static int
rm_cmd_hook(void *arg)
{
	struct imu_drv *d = arg;

	return (imu_qnx_send(d->q, IMU_QNX_EV_CMD));
}

/* Opens what the backend needs. Start-up, as root. */
static int
open_backend(struct imu_drv *d)
{
	struct imu_simdev_hooks sh = {
		.now_us = sim_now_us,
		.sleep_us = sim_sleep_us,
		.int_event = sim_int_event,
		.arg = d,
	};
	int error;

	if (d->o.backend == IMU_BACKEND_SIM) {
		imu_simdev_init(&d->sd, &sh);
		d->ops = &imu_simdev_bus_ops;
		d->bus_arg = &d->sd;
		if (d->o.script != NULL && (error = load_script(d)) != 0)
			return (error);
		return (0);
	}

	if ((error = imu_qnx_wait_path(d->o.i2c_path, PATH_WAIT_MS)) != 0) {
		imu_log(IMU_LOG_ERR, "%s: %s", d->o.i2c_path, strerror(error));
		return (error);
	}
	if (d->o.gpio != IMU_OPTS_NO_GPIO &&
	    (error = imu_qnx_wait_path(GPIO_PATH, PATH_WAIT_MS)) != 0) {
		imu_log(IMU_LOG_ERR, "%s: %s (is rpi_gpio running?)", GPIO_PATH,
		    strerror(error));
		return (error);
	}
	if ((error = imu_qnx_i2c_open(d->q, d->o.i2c_path, d->o.addr)) != 0) {
		imu_log(IMU_LOG_ERR, "open %s: %s", d->o.i2c_path,
		    strerror(error));
		return (error);
	}
	if (d->o.gpio != IMU_OPTS_NO_GPIO &&
	    (error = imu_qnx_gpio_open(d->q, (unsigned)d->o.gpio)) != 0) {
		imu_log(IMU_LOG_ERR, "GPIO%d: %s", d->o.gpio, strerror(error));
		return (error);
	}
	d->ops = &imu_qnx_bus_ops;
	d->bus_arg = d->q;
	return (0);
}

static void
init_info(struct imu_drv *d)
{
	struct imu_info *in = &d->info;

	memset(in, 0, sizeof(*in));
	in->size = sizeof(*in);
	snprintf(in->part, sizeof(in->part), "%s", d->o.part->name);
	snprintf(in->version, sizeof(in->version), "%s", IMU_VERSION);
	in->backend = d->o.backend;
	if (d->o.backend == IMU_BACKEND_I2C) {
		snprintf(in->bus, sizeof(in->bus), "%s", d->o.i2c_path);
		in->addr = d->o.addr;
		in->gpio = d->o.gpio;
	} else {
		in->gpio = IMU_OPTS_NO_GPIO;
	}
	in->config = d->o.cfg;
	in->record_size = sizeof(struct imu_record);
	in->ring_size = d->o.ring;
}

static int
start_chip_thread(struct imu_drv *d, pthread_t *tid)
{
	struct sched_param sp;
	pthread_attr_t attr;
	int error;

	pthread_attr_init(&attr);
	pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
	pthread_attr_setschedpolicy(&attr, SCHED_RR);
	memset(&sp, 0, sizeof(sp));
	sp.sched_priority = d->o.prio;
	pthread_attr_setschedparam(&attr, &sp);
	error = pthread_create(tid, &attr, chip_thread, d);
	pthread_attr_destroy(&attr);
	if (error != 0) {
		imu_log(IMU_LOG_ERR, "chip thread at priority %d: %s",
		    d->o.prio, strerror(error));
		return (error);
	}
	pthread_setname_np(*tid, "imu-chip");
	return (0);
}

static void
log_start(struct imu_drv *d)
{
	char what[80];

	describe(what, sizeof(what), &d->o.cfg);
	if (d->o.backend == IMU_BACKEND_SIM)
		imu_log(IMU_LOG_INFO, "simulated ASM330LHH, %s, %s, driver %s",
		    what, d->o.path, IMU_VERSION);
	else if (d->o.gpio == IMU_OPTS_NO_GPIO)
		imu_log(IMU_LOG_INFO,
		    "ASM330LHH at 0x%02x on %s, no INT2, %s, %s, driver %s",
		    d->o.addr, d->o.i2c_path, what, d->o.path, IMU_VERSION);
	else
		imu_log(IMU_LOG_INFO,
		    "ASM330LHH at 0x%02x on %s, INT2 on GPIO%d, %s, %s, "
		    "driver %s",
		    d->o.addr, d->o.i2c_path, d->o.gpio, what, d->o.path,
		    IMU_VERSION);
	imu_log(IMU_LOG_INFO, "%s mode %04o, running as uid %d gid %d",
	    d->o.path, (unsigned)d->o.mode, (int)getuid(), (int)getgid());
}

int
main(int argc, char *argv[])
{
	struct imu_drv *d = &drv;
	struct imu_rm_hooks rh = { .arg = d, .cmd = rm_cmd_hook };
	struct imu_core_hooks ch = {
		.arg = d,
		.int_arm = core_int_arm,
		.drain = core_drain,
		.records = core_records,
	};
	pthread_t chip_tid, sig_tid;
	char msg[160];
	int error;

	imu_opts_default(&d->o);
	if (imu_opts_parse(&d->o, argc, argv, msg, sizeof(msg)) != 0) {
		fprintf(stderr, "%s: %s\n", IMU_NAME, msg);
		fprintf(stderr, "%s: see \"use %s\"\n", IMU_NAME, IMU_NAME);
		return (1);
	}
	log_open(d->o.verbose);

	/*
	 * Blocked before any thread exists, so that every thread inherits
	 * the mask and only the signal thread takes these signals.
	 */
	sigemptyset(&stop_signals);
	sigaddset(&stop_signals, SIGTERM);
	sigaddset(&stop_signals, SIGINT);
	sigaddset(&stop_signals, SIGHUP);
	error = pthread_sigmask(SIG_BLOCK, &stop_signals, NULL);
	if (error != 0) {
		imu_log(IMU_LOG_ERR, "pthread_sigmask: %s", strerror(error));
		return (1);
	}

	if ((error = imu_qnx_create(&d->q)) != 0) {
		imu_log(IMU_LOG_ERR, "channel: %s", strerror(error));
		return (1);
	}
	if (open_backend(d) != 0)
		goto out_destroy;
	init_info(d);
	if (imu_rm_attach(&d->rm, d->o.path, (mode_t)d->o.mode, d->o.ring,
		&d->info, &rh) != 0)
		goto out_destroy;
	if (d->o.drop) {
		if (drop_privileges(&d->o) != 0)
			goto out_detach;
	} else if (geteuid() == 0) {
		imu_log(IMU_LOG_WARN,
		    "running as root; give -U to run as another user");
	}

	imu_core_init(&d->core, d->o.part, d->ops, d->bus_arg, &ch);
	imu_core_set_burst(&d->core, d->o.burst);
	if ((error = imu_qnx_tick_start(d->q, TICK_MS)) != 0) {
		imu_log(IMU_LOG_ERR, "tick timer: %s", strerror(error));
		goto out_detach;
	}
	if (d->o.backend == IMU_BACKEND_SIM &&
	    (error = imu_qnx_simtick_start(d->q, SIMTICK_MS)) != 0) {
		imu_log(IMU_LOG_ERR, "simulator timer: %s", strerror(error));
		goto out_detach;
	}

	log_start(d);
	if (start_chip_thread(d, &chip_tid) != 0)
		goto out_detach;
	error = pthread_create(&sig_tid, NULL, signal_thread, d);
	if (error != 0) {
		imu_log(IMU_LOG_ERR, "pthread_create: %s", strerror(error));
		/* Stops the chip thread, which then stops the dispatch loop. */
		if (imu_qnx_send(d->q, IMU_QNX_EV_STOP) == 0)
			(void)imu_rm_run(&d->rm);
		pthread_join(chip_tid, NULL);
		goto out_detach;
	}
	pthread_setname_np(sig_tid, "imu-signal");

	if (imu_rm_run(&d->rm) != 0) {
		/* The chip thread still runs: stop it before waiting. */
		d->exit_code = 1;
		(void)imu_qnx_send(d->q, IMU_QNX_EV_STOP);
	}
	pthread_join(chip_tid, NULL);
	if (d->rm.stop_signo != 0)
		imu_log(IMU_LOG_INFO, "%s: stopped",
		    strsignal(d->rm.stop_signo));
	else
		imu_log(IMU_LOG_INFO, "stopped");
	imu_rm_detach(&d->rm);
	imu_qnx_destroy(d->q);
	return (d->exit_code);

out_detach:
	imu_rm_detach(&d->rm);
out_destroy:
	imu_qnx_destroy(d->q);
	return (1);
}
