/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * imu-asm330lhh: start-up and shutdown. Parses the options, attaches the
 * device path as root, then runs as the user given with -U. A signal
 * thread turns SIGTERM, SIGINT and SIGHUP into a stop pulse for the
 * resource manager thread, which is the main thread.
 */

#ifdef __USAGE
%C - driver for the ST ASM330LHH 6-axis IMU

%C [-n path] [-m mode] [-U uid:gid[,gid...]] [-v]

Options:
 -n path    path to attach (default /dev/imu0)
 -m mode    permissions of the path, octal, at most 0777 (default 0644)
 -U uid:gid[,gid...]
            user ID, group ID and supplementary group IDs to run as
            once the path is attached. Attaching a path needs root, so
            start as root and give -U.
 -v         more log output (repeat for more)

The driver runs in the foreground and logs to the system log (slog2info)
and to standard error. It stops on SIGTERM, SIGINT or SIGHUP.

This version does not access the sensor: read() blocks until the client
is interrupted.
#endif

#include <sys/slog2.h>

#include <ctype.h>
#include <errno.h>
#include <limits.h>
#include <pthread.h>
#include <signal.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "imu_log.h"
#include "imu_resmgr.h"
#include "version.h"

#ifndef IMU_VERSION
#error "IMU_VERSION is not defined; see version.h"
#endif

#define IMU_NAME       "imu-asm330lhh"
#define IMU_MAX_GROUPS 16
#define IMU_LOG_LINE   256

struct imu_opts {
	const char *path;
	mode_t mode;
	bool drop;
	uid_t uid;
	gid_t gid;
	int ngroups;
	gid_t groups[IMU_MAX_GROUPS];
	int verbose;
};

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

/*
 * Parses a decimal ID at s and stores the character after it in *end.
 * Returns 0 or EINVAL.
 */
static int
parse_id(const char *s, char **end, unsigned long *id)
{
	if (!isdigit((unsigned char)*s))
		return (EINVAL);
	errno = 0;
	*id = strtoul(s, end, 10);
	if (errno != 0 || *id > INT_MAX)
		return (EINVAL);
	return (0);
}

/* Parses "uid:gid[,gid...]" for -U. Returns 0 or EINVAL. */
static int
parse_ids(const char *arg, struct imu_opts *o)
{
	unsigned long id;
	char *end;

	if (parse_id(arg, &end, &id) != 0 || *end != ':' || id == 0)
		return (EINVAL);
	o->uid = (uid_t)id;
	if (parse_id(end + 1, &end, &id) != 0)
		return (EINVAL);
	o->gid = (gid_t)id;
	o->ngroups = 0;
	while (*end == ',') {
		if (o->ngroups == IMU_MAX_GROUPS ||
		    parse_id(end + 1, &end, &id) != 0)
			return (EINVAL);
		o->groups[o->ngroups++] = (gid_t)id;
	}
	if (*end != '\0')
		return (EINVAL);
	o->drop = true;
	return (0);
}

static int
parse_mode(const char *arg, mode_t *mode)
{
	unsigned long m;
	char *end;

	if (*arg < '0' || *arg > '7')
		return (EINVAL);
	errno = 0;
	m = strtoul(arg, &end, 8);
	if (errno != 0 || *end != '\0' || m > 0777)
		return (EINVAL);
	*mode = (mode_t)m;
	return (0);
}

static int
parse_opts(int argc, char *argv[], struct imu_opts *o)
{
	int c;

	opterr = 0;
	while ((c = getopt(argc, argv, ":m:n:U:v")) != -1) {
		switch (c) {
		case 'm':
			if (parse_mode(optarg, &o->mode) != 0) {
				imu_log(IMU_LOG_ERR,
				    "-m %s: must be octal, 0 to 0777", optarg);
				return (EINVAL);
			}
			break;
		case 'n':
			if (optarg[0] != '/') {
				imu_log(IMU_LOG_ERR,
				    "-n %s: must be an absolute path", optarg);
				return (EINVAL);
			}
			o->path = optarg;
			break;
		case 'U':
			if (parse_ids(optarg, o) != 0) {
				imu_log(IMU_LOG_ERR,
				    "-U %s: must be uid:gid[,gid...], uid not "
				    "0, at most %d groups",
				    optarg, IMU_MAX_GROUPS);
				return (EINVAL);
			}
			break;
		case 'v':
			o->verbose++;
			break;
		case ':':
			imu_log(IMU_LOG_ERR, "-%c needs a value", optopt);
			return (EINVAL);
		default:
			imu_log(IMU_LOG_ERR, "unknown option -%c", optopt);
			return (EINVAL);
		}
	}
	if (optind != argc) {
		imu_log(IMU_LOG_ERR, "unexpected argument %s", argv[optind]);
		return (EINVAL);
	}
	return (0);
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
	int error;

	if (setgroups(o->ngroups, o->groups) == -1) {
		error = errno;
		imu_log(IMU_LOG_ERR, "setgroups: %s", strerror(error));
		return (error);
	}
	if (setgid(o->gid) == -1) {
		error = errno;
		imu_log(IMU_LOG_ERR, "setgid %d: %s", (int)o->gid,
		    strerror(error));
		return (error);
	}
	if (setuid(o->uid) == -1) {
		error = errno;
		imu_log(IMU_LOG_ERR, "setuid %d: %s", (int)o->uid,
		    strerror(error));
		return (error);
	}
	if (setuid(0) != -1) {
		imu_log(IMU_LOG_ERR, "root privileges are still available");
		return (EPERM);
	}
	return (0);
}

/* Waits for a stop signal and passes it on as the stop pulse. */
static void *
signal_thread(void *arg)
{
	struct imu_rm *rm;
	siginfo_t info;
	int error, signo;

	rm = arg;
	for (;;) {
		signo = sigwaitinfo(&stop_signals, &info);
		if (signo == -1) {
			if (errno == EINTR)
				continue;
			imu_log(IMU_LOG_ERR, "sigwaitinfo: %s",
			    strerror(errno));
			exit(1);
		}
		error = imu_rm_stop(rm, signo);
		if (error != 0) {
			imu_log(IMU_LOG_ERR, "stop pulse: %s", strerror(error));
			exit(1);
		}
		return (NULL);
	}
}

int
main(int argc, char *argv[])
{
	struct imu_opts o = {
		.path = "/dev/imu0",
		.mode = 0644,
	};
	struct imu_rm rm;
	pthread_t sig_tid;
	int error;

	if (parse_opts(argc, argv, &o) != 0) {
		fprintf(stderr, "%s: see \"use %s\"\n", IMU_NAME, IMU_NAME);
		return (1);
	}
	log_open(o.verbose);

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

	if (imu_rm_attach(&rm, o.path, o.mode) != 0)
		return (1);
	if (o.drop) {
		if (drop_privileges(&o) != 0)
			goto out_detach;
	} else if (geteuid() == 0) {
		imu_log(IMU_LOG_WARN,
		    "running as root; give -U to run as another user");
	}

	error = pthread_create(&sig_tid, NULL, signal_thread, &rm);
	if (error != 0) {
		imu_log(IMU_LOG_ERR, "pthread_create: %s", strerror(error));
		goto out_detach;
	}
	pthread_setname_np(sig_tid, "imu-signal");

	imu_log(IMU_LOG_INFO,
	    "%s, mode %04o, uid %d, gid %d, no sensor access, driver %s",
	    o.path, (unsigned)o.mode, (int)getuid(), (int)getgid(),
	    IMU_VERSION);

	if (imu_rm_run(&rm) != 0)
		goto out_detach;
	pthread_join(sig_tid, NULL);
	imu_log(IMU_LOG_INFO, "%s: stopped", strsignal(rm.stop_signo));
	imu_rm_detach(&rm);
	return (0);

out_detach:
	imu_rm_detach(&rm);
	return (1);
}
