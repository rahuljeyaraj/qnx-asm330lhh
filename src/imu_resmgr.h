/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The resource manager behind /dev/imu0. One thread runs it: the main
 * thread, after start-up. The device has no data source yet: read()
 * blocks until the client is unblocked (a signal or a timeout), closes
 * the file descriptor from another thread, or the driver stops.
 */

#ifndef IMU_RESMGR_H
#define IMU_RESMGR_H

/*
 * <sys/iofunc.h> comes first: it makes the handler types of
 * <sys/dispatch.h> take the iofunc OCB instead of void.
 */
/* clang-format off */
#include <sys/iofunc.h>
#include <sys/dispatch.h>
/* clang-format on */

#include <stdbool.h>

struct imu_rm_waiter;

struct imu_rm {
	iofunc_attr_t attr; /* first: the handlers find the rest from it */
	dispatch_t *dpp;
	dispatch_context_t *ctp;
	resmgr_connect_funcs_t connect_funcs;
	resmgr_io_funcs_t io_funcs;
	int id;		/* resmgr_attach() link, or -1 */
	int stop_code;	/* pulse code that stops the dispatch loop */
	int stop_coid;	/* connection to our own channel, or -1 */
	bool stopping;	/* set by the stop pulse */
	int stop_signo; /* the signal that stopped us */
	struct imu_rm_waiter *waiters; /* blocked read() calls */
};

/*
 * Creates the dispatch structure and attaches path with the given
 * permission bits. Called at start-up, as root: attaching a path needs
 * it. Returns 0 or an errno; on failure nothing is left attached.
 */
int imu_rm_attach(struct imu_rm *rm, const char *path, mode_t mode);

/*
 * Asks the dispatch loop to stop: sends the stop pulse with the signal
 * number. Called from the signal thread. Returns 0 or an errno.
 */
int imu_rm_stop(struct imu_rm *rm, int signo);

/*
 * Runs the dispatch loop until the stop pulse arrives. Blocked readers
 * then get ENODEV. Returns 0 or an errno.
 */
int imu_rm_run(struct imu_rm *rm);

/* Detaches the path and frees what imu_rm_attach() made. */
void imu_rm_detach(struct imu_rm *rm);

#endif /* IMU_RESMGR_H */
