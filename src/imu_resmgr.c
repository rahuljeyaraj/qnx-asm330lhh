/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The /dev/imu0 resource manager. See imu_resmgr.h.
 *
 * Each open() gets its own OCB with a position in the record ring. A
 * read() with records waiting is answered at once; without, it is kept
 * by its receive ID and answered when the chip thread's data pulse comes
 * (QNX "Writing a Resource Manager", Returning directly from the handler:
 * a later reply uses MsgReply(), with the byte count as the status). A
 * kept read is answered with an error instead when the client is
 * unblocked (EINTR), closes the file descriptor (EBADF) or the driver
 * stops (ENODEV).
 *
 * All handlers run in the one resource manager thread, so the client
 * state (waiters, OCBs, notify lists) needs no lock. Only the ring, the
 * published info and counters and the command slot are shared with the
 * chip thread, under rm->lock; nothing blocks while it is held.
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

#include <devctl.h>
#include <errno.h>
#include <pthread.h>
#include <secpol/secpol.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "imu.h"
#include "imu_log.h"
#include "imu_resmgr.h"
#include "imu_ring.h"

#define REC_SIZE sizeof(struct imu_record)

/* An open file descriptor: the iofunc OCB, then our reader state. */
struct imu_rm_ocb {
	iofunc_ocb_t hdr; /* first: the library passes a pointer to it */
	struct imu_ring_reader rd;
	uint64_t nread; /* records read */
	uint64_t lost;	/* records missed by reading too slowly */
};

/* A read() that has not been answered. */
struct imu_rm_waiter {
	struct imu_rm_waiter *next;
	rcvid_t rcvid; /* 64 bits in QNX 8 */
	struct imu_rm_ocb *ocb;
	size_t max; /* records the client has room for */
	int scoid;  /* the client's connection, to match its close() */
	int coid;
};

/* The attribute structure is the first member of struct imu_rm. */
static struct imu_rm *
rm_of(iofunc_ocb_t *ocb)
{
	return ((struct imu_rm *)(void *)ocb->attr);
}

static struct imu_rm_ocb *
ocb_of(iofunc_ocb_t *ocb)
{
	return ((struct imu_rm_ocb *)(void *)ocb);
}

static void
lock(struct imu_rm *rm)
{
	pthread_mutex_lock(&rm->lock);
}

static void
unlock(struct imu_rm *rm)
{
	pthread_mutex_unlock(&rm->lock);
}

/*
 * Copies up to max records for ocb into rm->out and returns how many. A
 * reader that fell more than the ring behind moves on to the oldest
 * record, which is flagged IMU_REC_LOST in its copy only.
 */
static size_t
take(struct imu_rm *rm, struct imu_rm_ocb *ocb, size_t max)
{
	uint32_t lost;
	size_t n;

	if (max > IMU_RM_READ_MAX)
		max = IMU_RM_READ_MAX;
	lock(rm);
	n = imu_ring_read(&rm->ring, &ocb->rd, rm->out, max, &lost);
	unlock(rm);
	ocb->nread += n;
	ocb->lost += lost;
	return (n);
}

static void
drop_waiter(struct imu_rm_waiter **wp, int error)
{
	struct imu_rm_waiter *w = *wp;

	*wp = w->next;
	if (error != 0) {
		MsgError(w->rcvid, error);
		imu_log(IMU_LOG_DEBUG, "read %lld: %s", (long long)w->rcvid,
		    strerror(error));
	}
	free(w);
}

/*
 * Answers blocked reads with error: those of one connection (scoid and
 * coid), of one OCB, or all of them (scoid -1 and ocb NULL).
 */
static void
fail_waiters(struct imu_rm *rm, int scoid, int coid,
    const struct imu_rm_ocb *ocb, int error)
{
	struct imu_rm_waiter **wp, *w;

	wp = &rm->waiters;
	while ((w = *wp) != NULL) {
		if ((scoid != -1 && (w->scoid != scoid || w->coid != coid)) ||
		    (ocb != NULL && w->ocb != ocb)) {
			wp = &w->next;
			continue;
		}
		drop_waiter(wp, error);
	}
}

/*
 * Makes the OCB of a new open(). It starts at the newest record: a client
 * sees what the sensor measures from now on, not a backlog.
 */
static iofunc_ocb_t *
rm_ocb_calloc(resmgr_context_t *ctp, iofunc_attr_t *attr)
{
	struct imu_rm *rm = (struct imu_rm *)(void *)attr;
	struct imu_rm_ocb *ocb;

	(void)ctp;
	ocb = calloc(1, sizeof(*ocb));
	if (ocb == NULL)
		return (NULL);
	lock(rm);
	imu_ring_reader_init(&rm->ring, &ocb->rd);
	unlock(rm);
	return (&ocb->hdr);
}

/*
 * Frees an OCB when its last file descriptor is gone, also when the
 * client process died. Reads still kept for it are dropped first: their
 * client is gone, and they must not point at freed memory.
 */
static void
rm_ocb_free(iofunc_ocb_t *hdr)
{
	struct imu_rm_ocb *ocb = ocb_of(hdr);

	fail_waiters(rm_of(hdr), -1, -1, ocb, EBADF);
	free(ocb);
}

static int
rm_read(resmgr_context_t *ctp, io_read_t *msg, iofunc_ocb_t *hdr)
{
	struct imu_rm *rm = rm_of(hdr);
	struct imu_rm_ocb *ocb = ocb_of(hdr);
	struct imu_rm_waiter *w, **wp;
	size_t max, n;
	int error, nonblock;

	error = iofunc_read_verify(ctp, msg, hdr, &nonblock);
	if (error != EOK)
		return (error);
	if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE)
		return (ENOSYS);
	/* Records are never split: a buffer must hold at least one. */
	max = (size_t)(_IO_READ_GET_NBYTES(msg) / REC_SIZE);
	if (max == 0)
		return (EINVAL);

	n = take(rm, ocb, max);
	if (n > 0) {
		_IO_SET_READ_NBYTES(ctp, n * REC_SIZE);
		SETIOV(ctp->iov, rm->out, n * REC_SIZE);
		return (_RESMGR_NPARTS(1));
	}
	if (nonblock)
		return (EAGAIN);

	w = malloc(sizeof(*w));
	if (w == NULL)
		return (ENOMEM);
	w->rcvid = ctp->rcvid;
	w->ocb = ocb;
	w->max = max;
	w->scoid = ctp->info.scoid;
	w->coid = ctp->info.coid;
	w->next = NULL;
	for (wp = &rm->waiters; *wp != NULL; wp = &(*wp)->next)
		;
	*wp = w;
	imu_log(IMU_LOG_DEBUG, "read %lld: blocked", (long long)w->rcvid);
	return (_RESMGR_NOREPLY);
}

/*
 * select(), poll() and ionotify(). Input is ready when this descriptor
 * has unread records; the data pulse triggers the armed requests (QNX
 * "Writing a Resource Manager", Sample code for handling _IO_NOTIFY
 * messages). There is no output: write() is not supported.
 */
static int
rm_notify(resmgr_context_t *ctp, io_notify_t *msg, iofunc_ocb_t *hdr)
{
	struct imu_rm *rm = rm_of(hdr);
	uint32_t unread;
	int trig;

	lock(rm);
	unread = imu_ring_unread(&rm->ring, &ocb_of(hdr)->rd);
	unlock(rm);
	trig = unread > 0 ? _NOTIFY_COND_INPUT : 0;
	return (iofunc_notify(ctp, msg, rm->notify, trig, NULL, NULL));
}

/*
 * A blocked client is being unblocked by a signal or a timeout. The
 * library calls this with the client's receive ID in ctp->rcvid. Without
 * the reply here the client would stay blocked (QNX "Writing a Resource
 * Manager", Handling client unblocking due to signals or timeouts).
 */
static int
rm_unblock(resmgr_context_t *ctp, io_pulse_t *msg, iofunc_ocb_t *hdr)
{
	struct imu_rm *rm = rm_of(hdr);
	struct imu_rm_waiter **wp, *w;
	struct _msg_info info;
	bool cmd;
	int status;

	status = iofunc_unblock_default(ctp, msg, hdr);
	if (status != _RESMGR_DEFAULT)
		return (status);
	if (MsgInfo(ctp->rcvid, &info) == -1) {
		/* The client is gone; forget what we kept for it. */
		for (wp = &rm->waiters; (w = *wp) != NULL; wp = &w->next)
			if (w->rcvid == ctp->rcvid) {
				drop_waiter(wp, 0);
				break;
			}
		return (_RESMGR_NOREPLY);
	}
	if ((info.flags & _NTO_MI_UNBLOCK_REQ) == 0)
		return (_RESMGR_NOREPLY);

	for (wp = &rm->waiters; (w = *wp) != NULL; wp = &w->next)
		if (w->rcvid == ctp->rcvid) {
			drop_waiter(wp, EINTR);
			return (_RESMGR_NOREPLY);
		}

	/* A command keeps running; its result is dropped. */
	lock(rm);
	cmd = rm->cmd.state != IMU_RM_CMD_IDLE && !rm->cmd.orphaned &&
	    rm->cmd.rcvid == ctp->rcvid;
	if (cmd)
		rm->cmd.orphaned = true;
	unlock(rm);
	if (cmd) {
		MsgError(ctp->rcvid, EINTR);
		imu_log(IMU_LOG_DEBUG, "command %lld: unblocked",
		    (long long)ctp->rcvid);
	}
	return (_RESMGR_NOREPLY);
}

/*
 * One file descriptor of the client is closed, maybe while another of
 * its threads is blocked in read() on it.
 */
static int
rm_close_dup(resmgr_context_t *ctp, io_close_t *msg, iofunc_ocb_t *hdr)
{
	struct imu_rm *rm = rm_of(hdr);

	fail_waiters(rm, ctp->info.scoid, ctp->info.coid, NULL, EBADF);
	iofunc_notify_remove(ctp, rm->notify);
	return (iofunc_close_dup_default(ctp, msg, hdr));
}

/* The reply of a devctl(): the header, then len bytes of data. */
static int
devctl_reply(resmgr_context_t *ctp, io_devctl_t *msg, void *data, size_t len)
{
	memset(&msg->o, 0, sizeof(msg->o));
	msg->o.nbytes = (uint32_t)len;
	SETIOV(&ctp->iov[0], &msg->o, sizeof(msg->o));
	if (len == 0)
		return (_RESMGR_NPARTS(1));
	SETIOV(&ctp->iov[1], data, len);
	return (_RESMGR_NPARTS(2));
}

/*
 * Puts a command in the slot for the chip thread. The client stays
 * blocked until the chip thread is done (or the client is unblocked).
 */
static int
cmd_start(struct imu_rm *rm, resmgr_context_t *ctp, enum imu_rm_cmd_kind kind,
    const struct imu_config *cfg)
{
	int error;

	lock(rm);
	if (rm->cmd.state != IMU_RM_CMD_IDLE) {
		unlock(rm);
		return (EBUSY);
	}
	memset(&rm->cmd, 0, sizeof(rm->cmd));
	rm->cmd.kind = kind;
	rm->cmd.state = IMU_RM_CMD_PENDING;
	rm->cmd.rcvid = ctp->rcvid;
	if (cfg != NULL)
		rm->cmd.u.cfg = *cfg;
	unlock(rm);

	error = rm->hooks.cmd(rm->hooks.arg);
	if (error != 0) {
		lock(rm);
		rm->cmd.state = IMU_RM_CMD_IDLE;
		unlock(rm);
		return (error);
	}
	return (_RESMGR_NOREPLY);
}

/*
 * The DCMD_IMU_* commands (include/imu.h). Data from the client is read
 * with resmgr_msgget(), which also works when the message did not fit the
 * receive buffer; a command's nbytes must cover its structure. Changing
 * the sensor's set-up needs a descriptor opened for writing, so the
 * node's permission bits decide who may do it.
 */
static int
rm_devctl(resmgr_context_t *ctp, io_devctl_t *msg, iofunc_ocb_t *hdr)
{
	struct imu_rm *rm = rm_of(hdr);
	struct imu_rm_ocb *ocb = ocb_of(hdr);
	struct imu_config cfg;
	uint32_t nbytes;
	int status;

	status = iofunc_devctl_default(ctp, msg, hdr);
	if (status != _RESMGR_DEFAULT)
		return (status);
	nbytes = msg->i.nbytes;

	switch ((unsigned)msg->i.dcmd) {
	case (unsigned)DCMD_IMU_GET_INFO:
		if (nbytes < sizeof(rm->reply.info))
			return (EINVAL);
		lock(rm);
		rm->reply.info = rm->info;
		unlock(rm);
		return (devctl_reply(ctp, msg, &rm->reply.info,
		    sizeof(rm->reply.info)));
	case (unsigned)DCMD_IMU_GET_CONFIG:
		if (nbytes < sizeof(rm->reply.cfg))
			return (EINVAL);
		lock(rm);
		rm->reply.cfg = rm->info.config;
		unlock(rm);
		return (devctl_reply(ctp, msg, &rm->reply.cfg,
		    sizeof(rm->reply.cfg)));
	case (unsigned)DCMD_IMU_GET_STATS:
		if (nbytes < sizeof(rm->reply.stats))
			return (EINVAL);
		lock(rm);
		rm->reply.stats = rm->stats;
		unlock(rm);
		rm->reply.stats.size = sizeof(rm->reply.stats);
		rm->reply.stats.fd_records = ocb->nread;
		rm->reply.stats.fd_lost = ocb->lost;
		return (devctl_reply(ctp, msg, &rm->reply.stats,
		    sizeof(rm->reply.stats)));
	case (unsigned)DCMD_IMU_FLUSH:
		lock(rm);
		imu_ring_flush(&rm->ring, &ocb->rd);
		unlock(rm);
		return (devctl_reply(ctp, msg, NULL, 0));
	case (unsigned)DCMD_IMU_SET_CONFIG:
		if ((hdr->ioflag & _IO_FLAG_WR) == 0)
			return (EPERM);
		if (nbytes < sizeof(cfg) ||
		    resmgr_msgget(ctp, &cfg, sizeof(cfg), sizeof(msg->i)) !=
			(ssize_t)sizeof(cfg))
			return (EINVAL);
		/* The chip thread checks the values before any I/O. */
		return (cmd_start(rm, ctp, IMU_RM_CMD_SET_CONFIG, &cfg));
	case (unsigned)DCMD_IMU_SELFTEST:
		if ((hdr->ioflag & _IO_FLAG_WR) == 0)
			return (EPERM);
		if (nbytes < sizeof(struct imu_selftest))
			return (EINVAL);
		return (cmd_start(rm, ctp, IMU_RM_CMD_SELFTEST, NULL));
	case (unsigned)DCMD_IMU_TIME_SYNC:
		if (nbytes < sizeof(struct imu_time_sync))
			return (EINVAL);
		return (cmd_start(rm, ctp, IMU_RM_CMD_TIME_SYNC, NULL));
	default:
		return (ENOTTY);
	}
}

/*
 * The stop pulse from the chip thread. Any client could send a pulse with
 * this code on its own connection, so only one from this process counts.
 */
static int
rm_stop_pulse(message_context_t *ctp, int code, unsigned flags, void *handle)
{
	struct imu_rm *rm = handle;
	struct _client_info info;

	(void)code;
	(void)flags;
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

/*
 * New records are in the ring: answer the blocked reads that can now be
 * answered, oldest first, and trigger select() and ionotify(). A pulse
 * sent by a client instead only makes the ring be looked at.
 */
static int
rm_data_pulse(message_context_t *ctp, int code, unsigned flags, void *handle)
{
	struct imu_rm *rm = handle;
	struct imu_rm_waiter **wp, *w;
	size_t n;

	(void)ctp;
	(void)code;
	(void)flags;
	lock(rm);
	rm->data_pending = false;
	unlock(rm);

	wp = &rm->waiters;
	while ((w = *wp) != NULL) {
		n = take(rm, w->ocb, w->max);
		if (n == 0) {
			wp = &w->next;
			continue;
		}
		if (MsgReply(w->rcvid, (long)(n * REC_SIZE), rm->out,
			n * REC_SIZE) == -1)
			imu_log(IMU_LOG_DEBUG, "read %lld: reply: %s",
			    (long long)w->rcvid, strerror(errno));
		drop_waiter(wp, 0);
	}
	/* Every descriptor has unread records after an append. */
	iofunc_notify_trigger(rm->notify, 1, IOFUNC_NOTIFY_INPUT);
	return (0);
}

/* Replies to the client of a finished command, unless it gave up. */
static int
rm_done_pulse(message_context_t *ctp, int code, unsigned flags, void *handle)
{
	struct imu_rm *rm = handle;
	struct _io_devctl_reply o;
	struct imu_rm_cmd cmd;
	iov_t iov[2];
	size_t len;

	(void)ctp;
	(void)code;
	(void)flags;
	lock(rm);
	if (rm->cmd.state != IMU_RM_CMD_DONE) {
		unlock(rm);
		return (0);
	}
	cmd = rm->cmd;
	rm->cmd.state = IMU_RM_CMD_IDLE;
	unlock(rm);
	if (cmd.orphaned)
		return (0);

	/*
	 * A self-test that ran returns its results even if a step failed:
	 * they say which sensor could not be tested and why.
	 */
	if (cmd.kind == IMU_RM_CMD_SELFTEST && cmd.u.st.size != 0)
		cmd.error = 0;
	if (cmd.error != 0) {
		MsgError(cmd.rcvid, cmd.error);
		return (0);
	}
	switch (cmd.kind) {
	case IMU_RM_CMD_SELFTEST:
		len = sizeof(cmd.u.st);
		break;
	case IMU_RM_CMD_TIME_SYNC:
		len = sizeof(cmd.u.sync);
		break;
	default:
		len = 0;
		break;
	}
	memset(&o, 0, sizeof(o));
	o.nbytes = (uint32_t)len;
	SETIOV(&iov[0], &o, sizeof(o));
	SETIOV(&iov[1], &cmd.u, len);
	if (MsgReplyv(cmd.rcvid, EOK, iov, len == 0 ? 1 : 2) == -1)
		imu_log(IMU_LOG_DEBUG, "command %lld: reply: %s",
		    (long long)cmd.rcvid, strerror(errno));
	return (0);
}

static int
alloc_pulse(struct imu_rm *rm, int *code,
    int (*fn)(message_context_t *, int, unsigned, void *))
{
	*code = pulse_attach(rm->dpp, MSG_FLAG_ALLOC_PULSE, 0, fn, rm);
	if (*code == -1) {
		imu_log(IMU_LOG_ERR, "pulse_attach: %s", strerror(errno));
		return (errno);
	}
	return (0);
}

/* What to change when the attach fails with error, or an empty string. */
static const char *
attach_hint(int error)
{
	switch (error) {
	case EPERM:
		return (" (start as root, or with a security policy's type "
			"that has the pathspace ability)");
	case EACCES:
		return (" (the security policy has no allow_attach rule "
			"for it)");
	default:
		return ("");
	}
}

int
imu_rm_attach(struct imu_rm *rm, const char *path, mode_t mode,
    uint32_t ring_size, const struct imu_info *info,
    const struct imu_rm_hooks *hooks)
{
	resmgr_attr_t rattr;
	int error;

	memset(rm, 0, sizeof(*rm));
	rm->id = -1;
	rm->stop_code = rm->data_code = rm->done_code = -1;
	rm->coid = -1;
	rm->hooks = *hooks;
	rm->info = *info;
	rm->stats.size = sizeof(rm->stats);

	error = pthread_mutex_init(&rm->lock, NULL);
	if (error != 0) {
		imu_log(IMU_LOG_ERR, "pthread_mutex_init: %s", strerror(error));
		return (error);
	}
	rm->lock_made = true;
	rm->ring_buf = calloc(ring_size, sizeof(*rm->ring_buf));
	if (rm->ring_buf == NULL) {
		error = ENOMEM;
		imu_log(IMU_LOG_ERR, "ring of %u records: %s",
		    (unsigned)ring_size, strerror(error));
		goto out_free;
	}
	error = imu_ring_init(&rm->ring, rm->ring_buf, ring_size);
	if (error != 0)
		goto out_free;

	rm->dpp = dispatch_create();
	if (rm->dpp == NULL) {
		error = errno;
		imu_log(IMU_LOG_ERR, "dispatch_create: %s", strerror(error));
		goto out_free;
	}

	iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &rm->connect_funcs,
	    _RESMGR_IO_NFUNCS, &rm->io_funcs);
	rm->io_funcs.read = rm_read;
	rm->io_funcs.notify = rm_notify;
	rm->io_funcs.unblock = rm_unblock;
	rm->io_funcs.close_dup = rm_close_dup;
	rm->io_funcs.devctl = rm_devctl;

	/* Our OCBs carry the reader's position (iofunc_funcs_t). */
	rm->ocb_funcs.nfuncs = _IOFUNC_NFUNCS;
	rm->ocb_funcs.ocb_calloc = rm_ocb_calloc;
	rm->ocb_funcs.ocb_free = rm_ocb_free;
	rm->mount.funcs = &rm->ocb_funcs;
	/*
	 * Without this flag, an access control list that a security policy
	 * gives the path would make the attach fail with ENOTSUP.
	 */
	rm->mount.conf = IOFUNC_PC_ACL;

	/*
	 * The node belongs to the user that starts the driver. A security
	 * policy can set another owner, the permissions and an access
	 * control list for the path: secpol_resmgr_attach() applies them.
	 */
	iofunc_attr_init(&rm->attr, S_IFCHR | mode, NULL, NULL);
	rm->attr.uid = geteuid();
	rm->attr.gid = getegid();
	rm->attr.mount = &rm->mount;
	IOFUNC_NOTIFY_INIT(rm->notify);

	/* A devctl reply is a header and a structure: two parts. */
	memset(&rattr, 0, sizeof(rattr));
	rattr.nparts_max = 2;
	rm->id = secpol_resmgr_attach(NULL, rm->dpp, &rattr, path, _FTYPE_ANY,
	    0, &rm->connect_funcs, &rm->io_funcs, &rm->attr, NULL);
	if (rm->id == -1) {
		error = errno;
		imu_log(IMU_LOG_ERR, "attach %s: %s%s", path, strerror(error),
		    attach_hint(error));
		goto out_destroy;
	}

	if ((error = alloc_pulse(rm, &rm->stop_code, rm_stop_pulse)) != 0 ||
	    (error = alloc_pulse(rm, &rm->data_code, rm_data_pulse)) != 0 ||
	    (error = alloc_pulse(rm, &rm->done_code, rm_done_pulse)) != 0)
		goto out_pulses;

	rm->coid = message_connect(rm->dpp, MSG_FLAG_SIDE_CHANNEL);
	if (rm->coid == -1) {
		error = errno;
		imu_log(IMU_LOG_ERR, "message_connect: %s", strerror(error));
		goto out_pulses;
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
	ConnectDetach(rm->coid);
	rm->coid = -1;
out_pulses:
	if (rm->done_code != -1)
		pulse_detach(rm->dpp, rm->done_code, 0);
	if (rm->data_code != -1)
		pulse_detach(rm->dpp, rm->data_code, 0);
	if (rm->stop_code != -1)
		pulse_detach(rm->dpp, rm->stop_code, 0);
	rm->stop_code = rm->data_code = rm->done_code = -1;
	resmgr_detach(rm->dpp, rm->id, _RESMGR_DETACH_ALL);
	rm->id = -1;
out_destroy:
	dispatch_destroy(rm->dpp);
	rm->dpp = NULL;
out_free:
	free(rm->ring_buf);
	rm->ring_buf = NULL;
	pthread_mutex_destroy(&rm->lock);
	rm->lock_made = false;
	return (error);
}

int
imu_rm_stop(struct imu_rm *rm, int signo)
{
	if (MsgSendPulse(rm->coid, -1, rm->stop_code, signo) == -1)
		return (errno);
	return (0);
}

/*
 * Shutdown: every client still waiting gets ENODEV, and select() and
 * ionotify() requests fire, so those clients find out with their next
 * call instead of waiting for data that will not come.
 */
static void
fail_all(struct imu_rm *rm)
{
	struct imu_rm_cmd cmd;

	fail_waiters(rm, -1, -1, NULL, ENODEV);
	iofunc_notify_trigger(rm->notify, 1, IOFUNC_NOTIFY_INPUT);
	lock(rm);
	cmd = rm->cmd;
	rm->cmd.orphaned = true;
	unlock(rm);
	if (cmd.state != IMU_RM_CMD_IDLE && !cmd.orphaned)
		MsgError(cmd.rcvid, ENODEV);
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
			fail_all(rm);
			return (error);
		}
		rm->ctp = ctp;
		dispatch_handler(ctp);
	}
	fail_all(rm);
	return (0);
}

void
imu_rm_detach(struct imu_rm *rm)
{
	if (rm->dpp != NULL) {
		/* The path goes first, so no new client finds it. */
		if (rm->id != -1)
			resmgr_detach(rm->dpp, rm->id, _RESMGR_DETACH_ALL);
		if (rm->ctp != NULL)
			dispatch_context_free(rm->ctp);
		if (rm->coid != -1)
			ConnectDetach(rm->coid);
		if (rm->done_code != -1)
			pulse_detach(rm->dpp, rm->done_code, 0);
		if (rm->data_code != -1)
			pulse_detach(rm->dpp, rm->data_code, 0);
		if (rm->stop_code != -1)
			pulse_detach(rm->dpp, rm->stop_code, 0);
		dispatch_destroy(rm->dpp);
	}
	free(rm->ring_buf);
	if (rm->lock_made)
		pthread_mutex_destroy(&rm->lock);
	memset(rm, 0, sizeof(*rm));
	rm->id = -1;
	rm->stop_code = rm->data_code = rm->done_code = -1;
	rm->coid = -1;
}

void
imu_rm_records(struct imu_rm *rm, const struct imu_record *r, size_t n)
{
	bool send;

	if (n == 0)
		return;
	lock(rm);
	imu_ring_append(&rm->ring, r, n);
	rm->stats.records += n;
	send = !rm->data_pending;
	rm->data_pending = true;
	unlock(rm);
	/* One pulse at a time: the handler reads everything there is. */
	if (send && MsgSendPulse(rm->coid, -1, rm->data_code, 0) == -1) {
		imu_log(IMU_LOG_ERR, "data pulse: %s", strerror(errno));
		lock(rm);
		rm->data_pending = false;
		unlock(rm);
	}
}

void
imu_rm_publish(struct imu_rm *rm, const struct imu_info *info,
    const struct imu_stats *stats)
{
	uint64_t records;

	lock(rm);
	if (info != NULL)
		rm->info = *info;
	records = rm->stats.records;
	rm->stats = *stats;
	/* The ring counts the records; the chip thread need not. */
	rm->stats.records = records;
	unlock(rm);
}

bool
imu_rm_cmd_take(struct imu_rm *rm, struct imu_rm_cmd *cmd)
{
	bool ok;

	lock(rm);
	ok = rm->cmd.state == IMU_RM_CMD_PENDING;
	if (ok && rm->cmd.orphaned) {
		rm->cmd.state = IMU_RM_CMD_IDLE;
		ok = false;
	} else if (ok) {
		rm->cmd.state = IMU_RM_CMD_RUNNING;
		*cmd = rm->cmd;
	}
	unlock(rm);
	return (ok);
}

void
imu_rm_cmd_done(struct imu_rm *rm, const struct imu_rm_cmd *cmd)
{
	lock(rm);
	rm->cmd.error = cmd->error;
	rm->cmd.u = cmd->u;
	rm->cmd.state = IMU_RM_CMD_DONE;
	unlock(rm);
	if (MsgSendPulse(rm->coid, -1, rm->done_code, 0) == -1)
		imu_log(IMU_LOG_ERR, "command pulse: %s", strerror(errno));
}
