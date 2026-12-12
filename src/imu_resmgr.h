/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The resource manager behind /dev/imu0. One thread runs it: the main
 * thread, after start-up. It owns the clients: their file descriptors
 * (each with its own position in the record ring), blocked read() calls,
 * select() and ionotify() requests, and devctl() replies. It never
 * touches the sensor.
 *
 * The chip thread shares four things with it, all under one lock: the
 * record ring it appends to, the info and counters it publishes, and the
 * command slot through which a client's SET_CONFIG, SELFTEST or TIME_SYNC
 * reaches it. The chip thread tells the resource manager thread about new
 * records and finished commands with pulses on its channel, and is told
 * about a new command through a hook.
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

#include <pthread.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "imu.h"
#include "imu_ring.h"

/* Records one read() returns at most; fewer than asked is allowed. */
#define IMU_RM_READ_MAX 256

struct imu_rm_waiter;

/* Commands that need the chip thread. */
enum imu_rm_cmd_kind {
	IMU_RM_CMD_SET_CONFIG,
	IMU_RM_CMD_SELFTEST,
	IMU_RM_CMD_TIME_SYNC,
};

enum imu_rm_cmd_state {
	IMU_RM_CMD_IDLE,    /* the slot is free */
	IMU_RM_CMD_PENDING, /* filled in, the chip thread has not taken it */
	IMU_RM_CMD_RUNNING, /* the chip thread runs it */
	IMU_RM_CMD_DONE,    /* the result waits for the reply */
};

/* The one command at a time that the chip thread runs for a client. */
struct imu_rm_cmd {
	enum imu_rm_cmd_kind kind;
	enum imu_rm_cmd_state state;
	rcvid_t rcvid; /* the client waiting for the reply; 64 bits */
	bool orphaned; /* the client was unblocked: drop the result */
	int error;     /* the result: 0 or an errno */
	union {
		struct imu_config cfg;	   /* SET_CONFIG input */
		struct imu_selftest st;	   /* SELFTEST result */
		struct imu_time_sync sync; /* TIME_SYNC result */
	} u;
};

struct imu_rm_hooks {
	void *arg;
	/*
	 * Tells the chip thread that a command is waiting in the slot.
	 * Called by the resource manager thread; must not block. Returns 0
	 * or an errno.
	 */
	int (*cmd)(void *arg);
};

struct imu_rm {
	iofunc_attr_t attr; /* first: the handlers find the rest from it */
	iofunc_mount_t mount;
	iofunc_funcs_t ocb_funcs;
	iofunc_notify_t notify[3]; /* select() and ionotify() requests */
	dispatch_t *dpp;
	dispatch_context_t *ctp;
	resmgr_connect_funcs_t connect_funcs;
	resmgr_io_funcs_t io_funcs;
	int id;	       /* secpol_resmgr_attach() link, or -1 */
	int stop_code; /* pulse codes on our channel, or -1 */
	int data_code;
	int done_code;
	int coid;	/* connection to our own channel, or -1 */
	bool stopping;	/* set by the stop pulse */
	int stop_signo; /* the signal that stopped us, or 0 */
	struct imu_rm_waiter *waiters; /* blocked read() calls, oldest first */
	struct imu_rm_hooks hooks;

	/* Shared with the chip thread; lock held. */
	pthread_mutex_t lock;
	bool lock_made;
	struct imu_ring ring;
	struct imu_record *ring_buf;
	bool data_pending; /* a data pulse is on its way */
	struct imu_info info;
	struct imu_stats stats;
	struct imu_rm_cmd cmd;

	/* Resource manager thread only: what replies are copied from. */
	struct imu_record out[IMU_RM_READ_MAX];
	union {
		struct imu_info info;
		struct imu_config cfg;
		struct imu_stats stats;
	} reply;
};

/*
 * Creates the dispatch structure, the record ring of ring_size records (a
 * power of two) and attaches path with the given permission bits, unless a
 * security policy sets others. Called at start-up, as root or with a type
 * that the security policy allows to attach path. info is what
 * DCMD_IMU_GET_INFO returns until the chip thread publishes its own.
 * Returns 0 or an errno; on failure nothing is left attached.
 */
int imu_rm_attach(struct imu_rm *rm, const char *path, mode_t mode,
    uint32_t ring_size, const struct imu_info *info,
    const struct imu_rm_hooks *hooks);

/*
 * Asks the dispatch loop to stop: sends the stop pulse with the signal
 * number (0 when the driver stops for another reason). Any thread.
 * Returns 0 or an errno.
 */
int imu_rm_stop(struct imu_rm *rm, int signo);

/*
 * Runs the dispatch loop until the stop pulse arrives. Blocked readers
 * and a client waiting for a command then get ENODEV. Returns 0 or an
 * errno.
 */
int imu_rm_run(struct imu_rm *rm);

/* Detaches the path and frees what imu_rm_attach() made. */
void imu_rm_detach(struct imu_rm *rm);

/*
 * Appends n records to the ring and wakes the readers. Chip thread; takes
 * the lock, and must not be called with it held.
 */
void imu_rm_records(struct imu_rm *rm, const struct imu_record *r, size_t n);

/*
 * Publishes the counters (the per-descriptor fields are ignored) and, if
 * info is not NULL, the info. Chip thread; takes the lock.
 */
void imu_rm_publish(struct imu_rm *rm, const struct imu_info *info,
    const struct imu_stats *stats);

/*
 * Takes the waiting command, if there is one, into cmd and marks it
 * running. A command whose client gave up before it ran is dropped here.
 * Returns true if cmd holds a command to run. Chip thread.
 */
bool imu_rm_cmd_take(struct imu_rm *rm, struct imu_rm_cmd *cmd);

/*
 * Stores the result of the command taken with imu_rm_cmd_take() (error,
 * and the result structure) and tells the resource manager thread to
 * reply. Chip thread.
 */
void imu_rm_cmd_done(struct imu_rm *rm, const struct imu_rm_cmd *cmd);

#endif /* IMU_RESMGR_H */
