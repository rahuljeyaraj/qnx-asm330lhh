/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The /dev/imu0 resource manager. It answers open(), close() and a
 * read() that blocks, because nothing produces records yet. Blocked
 * reads are kept by their receive ID and answered later with MsgError():
 * EINTR when the client is unblocked, EBADF when the client closes the
 * file descriptor, ENODEV when the driver stops. Everything here runs in
 * the one resource manager thread, so the waiter list needs no lock.
 */

/*
 * <sys/iofunc.h> comes first: it makes the handler types of
 * <sys/dispatch.h> take the iofunc OCB instead of void.
 */
/* clang-format off */
#include <sys/iofunc.h>
#include <sys/dispatch.h>
/* clang-format on */
#include <sys/neutrino.h>

#include <errno.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "imu_log.h"
#include "imu_resmgr.h"

/* A read() that has not been answered. */
struct imu_rm_waiter {
	struct imu_rm_waiter *next;
	rcvid_t rcvid; /* 64 bits in QNX 8 */
	int scoid;     /* the client's connection, to match its close() */
	int coid;
};

/* The attribute structure is the first member of struct imu_rm. */
static struct imu_rm *
rm_of(iofunc_ocb_t *ocb)
{
	return ((struct imu_rm *)(void *)ocb->attr);
}

/*
 * Answers blocked reads with error: those of one connection (scoid and
 * coid), or all of them if scoid is -1.
 */
static void
rm_fail(struct imu_rm *rm, int scoid, int coid, int error)
{
	struct imu_rm_waiter **wp, *w;

	wp = &rm->waiters;
	while ((w = *wp) != NULL) {
		if (scoid != -1 && (w->scoid != scoid || w->coid != coid)) {
			wp = &w->next;
			continue;
		}
		*wp = w->next;
		MsgError(w->rcvid, error);
		imu_log(IMU_LOG_DEBUG, "read %lld: %s", (long long)w->rcvid,
		    strerror(error));
		free(w);
	}
}

static int
rm_read(resmgr_context_t *ctp, io_read_t *msg, iofunc_ocb_t *ocb)
{
	struct imu_rm *rm;
	struct imu_rm_waiter *w;
	int error, nonblock;

	rm = rm_of(ocb);
	error = iofunc_read_verify(ctp, msg, ocb, &nonblock);
	if (error != EOK)
		return (error);
	if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE)
		return (ENOSYS);
	/* Nothing produces records, so there is never data to return. */
	if (nonblock)
		return (EAGAIN);

	w = malloc(sizeof(*w));
	if (w == NULL)
		return (ENOMEM);
	w->rcvid = ctp->rcvid;
	w->scoid = ctp->info.scoid;
	w->coid = ctp->info.coid;
	w->next = rm->waiters;
	rm->waiters = w;
	imu_log(IMU_LOG_DEBUG, "read %lld: blocked", (long long)w->rcvid);
	return (_RESMGR_NOREPLY);
}

/*
 * A blocked client is being unblocked by a signal or a timeout. The
 * library calls this with the client's receive ID in ctp->rcvid.
 * Without the reply here the client would stay blocked (QNX "Writing a
 * Resource Manager", Handling client unblocking due to signals or
 * timeouts).
 */
static int
rm_unblock(resmgr_context_t *ctp, io_pulse_t *msg, iofunc_ocb_t *ocb)
{
	struct imu_rm *rm;
	struct imu_rm_waiter **wp, *w;
	struct _msg_info info;
	int status;

	rm = rm_of(ocb);
	status = iofunc_unblock_default(ctp, msg, ocb);
	if (status != _RESMGR_DEFAULT)
		return (status);

	for (wp = &rm->waiters; (w = *wp) != NULL; wp = &w->next) {
		if (w->rcvid == ctp->rcvid)
			break;
	}
	if (w == NULL)
		return (_RESMGR_NOREPLY);
	if (MsgInfo(w->rcvid, &info) == -1) {
		/* The client is gone; nothing to answer. */
		*wp = w->next;
		free(w);
		return (_RESMGR_NOREPLY);
	}
	if ((info.flags & _NTO_MI_UNBLOCK_REQ) == 0)
		return (_RESMGR_NOREPLY);
	*wp = w->next;
	MsgError(w->rcvid, EINTR);
	imu_log(IMU_LOG_DEBUG, "read %lld: unblocked", (long long)w->rcvid);
	free(w);
	return (_RESMGR_NOREPLY);
}

/*
 * One file descriptor of the client is closed, maybe while another of
 * its threads is blocked in read() on it.
 */
static int
rm_close_dup(resmgr_context_t *ctp, io_close_t *msg, iofunc_ocb_t *ocb)
{
	rm_fail(rm_of(ocb), ctp->info.scoid, ctp->info.coid, EBADF);
	return (iofunc_close_dup_default(ctp, msg, ocb));
}

/*
 * The stop pulse from the signal thread. Any client could send a pulse
 * with this code on its own connection, so only one from this process
 * counts.
 */
static int
rm_stop_pulse(message_context_t *ctp, int code, unsigned flags, void *handle)
{
	struct imu_rm *rm;
	struct _client_info info;

	(void)code;
	(void)flags;
	rm = handle;
	if (ConnectClientInfo(ctp->msg->pulse.scoid, &info, 0) == -1 ||
	    info.pid != getpid()) {
		imu_log(IMU_LOG_DEBUG,
		    "stop pulse from another process ignored");
		return (0);
	}
	rm->stopping = true;
	rm->stop_signo = ctp->msg->pulse.value.sival_int;
	return (0);
}

int
imu_rm_attach(struct imu_rm *rm, const char *path, mode_t mode)
{
	int error;

	memset(rm, 0, sizeof(*rm));
	rm->id = -1;
	rm->stop_code = -1;
	rm->stop_coid = -1;

	rm->dpp = dispatch_create();
	if (rm->dpp == NULL) {
		error = errno;
		imu_log(IMU_LOG_ERR, "dispatch_create: %s", strerror(error));
		return (error);
	}

	iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &rm->connect_funcs,
	    _RESMGR_IO_NFUNCS, &rm->io_funcs);
	rm->io_funcs.read = rm_read;
	rm->io_funcs.unblock = rm_unblock;
	rm->io_funcs.close_dup = rm_close_dup;

	/* The node belongs to the user that starts the driver: root. */
	iofunc_attr_init(&rm->attr, S_IFCHR | mode, NULL, NULL);
	rm->attr.uid = geteuid();
	rm->attr.gid = getegid();

	rm->id = resmgr_attach(rm->dpp, NULL, path, _FTYPE_ANY, 0,
	    &rm->connect_funcs, &rm->io_funcs, &rm->attr);
	if (rm->id == -1) {
		error = errno;
		imu_log(IMU_LOG_ERR, "attach %s: %s%s", path, strerror(error),
		    error == EPERM ? " (start as root)" : "");
		goto out_destroy;
	}

	rm->stop_code = pulse_attach(rm->dpp, MSG_FLAG_ALLOC_PULSE, 0,
	    rm_stop_pulse, rm);
	if (rm->stop_code == -1) {
		error = errno;
		imu_log(IMU_LOG_ERR, "pulse_attach: %s", strerror(error));
		goto out_detach;
	}

	rm->stop_coid = message_connect(rm->dpp, MSG_FLAG_SIDE_CHANNEL);
	if (rm->stop_coid == -1) {
		error = errno;
		imu_log(IMU_LOG_ERR, "message_connect: %s", strerror(error));
		goto out_pulse;
	}

	/* Last: the context is sized for every handler attached above. */
	rm->ctp = dispatch_context_alloc(rm->dpp);
	if (rm->ctp == NULL) {
		error = errno;
		imu_log(IMU_LOG_ERR, "dispatch_context_alloc: %s",
		    strerror(error));
		goto out_connect;
	}
	return (0);

out_connect:
	ConnectDetach(rm->stop_coid);
	rm->stop_coid = -1;
out_pulse:
	pulse_detach(rm->dpp, rm->stop_code, 0);
	rm->stop_code = -1;
out_detach:
	resmgr_detach(rm->dpp, rm->id, _RESMGR_DETACH_ALL);
	rm->id = -1;
out_destroy:
	dispatch_destroy(rm->dpp);
	rm->dpp = NULL;
	return (error);
}

int
imu_rm_stop(struct imu_rm *rm, int signo)
{
	if (MsgSendPulse(rm->stop_coid, -1, rm->stop_code, signo) == -1)
		return (errno);
	return (0);
}

int
imu_rm_run(struct imu_rm *rm)
{
	dispatch_context_t *ctp;
	int error;

	while (!rm->stopping) {
		ctp = dispatch_block(rm->ctp);
		if (ctp == NULL) {
			if (errno == EINTR)
				continue;
			error = errno;
			imu_log(IMU_LOG_ERR, "dispatch_block: %s",
			    strerror(error));
			rm_fail(rm, -1, -1, ENODEV);
			return (error);
		}
		rm->ctp = ctp;
		dispatch_handler(ctp);
	}
	rm_fail(rm, -1, -1, ENODEV);
	return (0);
}

void
imu_rm_detach(struct imu_rm *rm)
{
	if (rm->dpp == NULL)
		return;
	/* The path goes first, so no new client finds it. */
	if (rm->id != -1)
		resmgr_detach(rm->dpp, rm->id, _RESMGR_DETACH_ALL);
	if (rm->ctp != NULL)
		dispatch_context_free(rm->ctp);
	if (rm->stop_coid != -1)
		ConnectDetach(rm->stop_coid);
	if (rm->stop_code != -1)
		pulse_detach(rm->dpp, rm->stop_code, 0);
	dispatch_destroy(rm->dpp);
	memset(rm, 0, sizeof(*rm));
	rm->id = -1;
	rm->stop_code = -1;
	rm->stop_coid = -1;
}
