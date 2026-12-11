/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * QNX platform layer. See imu_qnx.h for what each function does and
 * which thread calls it.
 *
 * The I2C bus is a client connection to a QNX I2C master driver
 * (DCMD_I2C_* in <hw/i2c.h>). The INT2 pin belongs to the rpi_gpio
 * resource manager (gitlab.com/qnx/projects/rpi-gpio), which takes
 * _IO_MSG messages on /dev/gpio/msg and reports pin events as pulses.
 * Its header, <sys/rpi_gpio.h>, is not part of the QNX SDP; the Makefile
 * takes its directory in RPI_GPIO_INC.
 */

#include <sys/neutrino.h>
#include <sys/rpi_gpio.h>

#include <devctl.h>
#include <errno.h>
#include <fcntl.h>
#include <hw/i2c.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "imu_bus.h"
#include "imu_qnx.h"

#if IMU_QNX_XFER_MAX != MAX_I2C_DATA_LEN
#error "IMU_QNX_XFER_MAX must match MAX_I2C_DATA_LEN in <hw/i2c.h>"
#endif

#define IMU_QNX_GPIO_PATH "/dev/gpio/msg"

/* How often imu_qnx_wait_path() looks for the path. */
#define IMU_QNX_PATH_POLL_MS 100

/*
 * The I2C driver answers EAGAIN while another client's transfer holds
 * the bus, which is shared with other devices. Try again this many
 * times, this long apart, before giving up.
 */
#define IMU_QNX_EAGAIN_RETRIES 10
#define IMU_QNX_EAGAIN_WAIT_US 1000

/*
 * Waits shorter than this spin. A sleep lasts until the next clock tick
 * at the earliest, which is longer than such a wait needs to be.
 */
#define IMU_QNX_SPIN_MAX_US 100

/*
 * Each event has its own pulse code on the private channel: the event
 * number above the first code free for programs.
 */
#define IMU_QNX_PULSE_CODE(ev) (_PULSE_CODE_MINAVAIL + (int)(ev))
#define IMU_QNX_EV_LAST	       IMU_QNX_EV_SIMTICK

struct imu_qnx_timer {
	bool created;
	timer_t id;
};

struct imu_qnx {
	int chid; /* private channel the pulses arrive on */
	int coid; /* our own connection to it */
	int prio; /* priority of the INT2 and timer pulses */

	int i2c_fd;
	uint8_t i2c_addr;
	uint32_t i2c_status; /* status bits of the last failed transfer */
	/*
	 * The devctl message: an i2c_send_t or i2c_sendrecv_t header, then
	 * the data. Words, so that the header is aligned.
	 */
	uint32_t i2c_msg[(sizeof(i2c_sendrecv_t) + IMU_QNX_XFER_MAX + 3) / 4];

	int gpio_fd;
	unsigned int gpio;
	unsigned int gpio_func; /* the pin's function before gpio_open */
	struct sigevent int_ev; /* registered with the kernel for rpi_gpio */

	struct imu_qnx_timer tick;
	struct imu_qnx_timer poll;
	struct imu_qnx_timer simtick;
};

static int imu_qnx_read(void *arg, uint8_t reg, uint8_t *buf, size_t len);
static int imu_qnx_write(void *arg, uint8_t reg, const uint8_t *buf,
    size_t len);
static void imu_qnx_delay_us(void *arg, uint32_t us);
static uint64_t imu_qnx_now_ns(void *arg);

const struct imu_bus_ops imu_qnx_bus_ops = {
	.read = imu_qnx_read,
	.write = imu_qnx_write,
	.delay_us = imu_qnx_delay_us,
	.now_ns = imu_qnx_now_ns,
};

static uint64_t
imu_qnx_clock_ns(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ((uint64_t)ts.tv_sec * 1000000000u + (uint64_t)ts.tv_nsec);
}

static void
imu_qnx_sleep_us(uint32_t us)
{
	struct timespec ts;

	ts.tv_sec = us / 1000000u;
	ts.tv_nsec = (long)(us % 1000000u) * 1000;
	while (nanosleep(&ts, &ts) == -1 && errno == EINTR)
		;
}

int
imu_qnx_wait_path(const char *path, uint32_t timeout_ms)
{
	uint64_t deadline;

	deadline = imu_qnx_clock_ns() + (uint64_t)timeout_ms * 1000000u;
	for (;;) {
		if (access(path, F_OK) == 0)
			return (0);
		if (imu_qnx_clock_ns() >= deadline)
			return (ETIMEDOUT);
		imu_qnx_sleep_us(IMU_QNX_PATH_POLL_MS * 1000u);
	}
}

int
imu_qnx_create(struct imu_qnx **qp, int prio)
{
	struct imu_qnx *q;
	int error;

	q = calloc(1, sizeof(*q));
	if (q == NULL)
		return (ENOMEM);
	q->i2c_fd = -1;
	q->gpio_fd = -1;
	q->prio = prio;

	q->chid = ChannelCreate(_NTO_CHF_PRIVATE);
	if (q->chid == -1) {
		error = errno;
		goto out_free;
	}
	q->coid = ConnectAttach(0, 0, q->chid, _NTO_SIDE_CHANNEL, 0);
	if (q->coid == -1) {
		error = errno;
		goto out_channel;
	}
	*qp = q;
	return (0);

out_channel:
	ChannelDestroy(q->chid);
out_free:
	free(q);
	return (error);
}

static int
imu_qnx_gpio_msg(int fd, unsigned int subtype, unsigned int gpio,
    unsigned int value, unsigned int *reply)
{
	rpi_gpio_msg_t m;

	memset(&m, 0, sizeof(m));
	m.hdr.type = _IO_MSG;
	m.hdr.mgrid = RPI_GPIO_IOMGR;
	m.hdr.subtype = subtype;
	m.gpio = gpio;
	m.value = value;
	if (MsgSend(fd, &m, sizeof(m), &m, sizeof(m)) == -1)
		return (errno);
	if (reply != NULL)
		*reply = m.value;
	return (0);
}

static void
imu_qnx_gpio_close(struct imu_qnx *q)
{
	/*
	 * Back to the pull-down imu_qnx_gpio_open() set, which a check of
	 * the event path may have changed; it is also the BCM2711's reset
	 * pull for GPIO9 to GPIO27 (BCM2711 ARM Peripherals, alternative
	 * function assignments). Closing the connection makes rpi_gpio
	 * drop the event.
	 */
	(void)imu_qnx_gpio_msg(q->gpio_fd, RPI_GPIO_PUD, q->gpio,
	    RPI_GPIO_PUD_DOWN, NULL);
	(void)imu_qnx_gpio_msg(q->gpio_fd, RPI_GPIO_SET_SELECT, q->gpio,
	    q->gpio_func, NULL);
	(void)MsgUnregisterEvent(&q->int_ev);
	close(q->gpio_fd);
	q->gpio_fd = -1;
}

static void
imu_qnx_timer_delete(struct imu_qnx_timer *t)
{
	if (t->created)
		timer_delete(t->id);
	t->created = false;
}

void
imu_qnx_destroy(struct imu_qnx *q)
{
	if (q == NULL)
		return;
	imu_qnx_timer_delete(&q->tick);
	imu_qnx_timer_delete(&q->poll);
	imu_qnx_timer_delete(&q->simtick);
	if (q->gpio_fd != -1)
		imu_qnx_gpio_close(q);
	if (q->i2c_fd != -1)
		close(q->i2c_fd);
	ConnectDetach(q->coid);
	ChannelDestroy(q->chid);
	free(q);
}

int
imu_qnx_i2c_open(struct imu_qnx *q, const char *path, uint8_t addr)
{
	if (q->i2c_fd != -1 || addr > 0x7f)
		return (EINVAL);
	q->i2c_fd = open(path, O_RDWR);
	if (q->i2c_fd == -1)
		return (errno);
	q->i2c_addr = addr;
	q->i2c_status = 0;
	return (0);
}

int
imu_qnx_i2c_info(struct imu_qnx *q, struct imu_qnx_i2c_info *info)
{
	i2c_driver_info_t di;
	int error;

	if (q->i2c_fd == -1)
		return (ENXIO);
	memset(&di, 0, sizeof(di));
	error = devctl(q->i2c_fd, DCMD_I2C_DRIVER_INFO, &di, sizeof(di), NULL);
	if (error != EOK)
		return (error);
	info->speed_mode = di.speed_mode;
	info->addr_mode = di.addr_mode;
	info->verbosity = di.verbosity;
	info->caps = di.caps;
	return (0);
}

uint32_t
imu_qnx_i2c_status(const struct imu_qnx *q)
{
	return (q->i2c_status);
}

/*
 * Sends the devctl in q->i2c_msg, trying again while the driver answers
 * EAGAIN. On failure keeps the driver's account of it for the caller.
 */
static int
imu_qnx_i2c_devctl(struct imu_qnx *q, int cmd, size_t nbytes)
{
	i2c_status_t st;
	int error, tries;

	for (tries = 0;; tries++) {
		error = devctl(q->i2c_fd, cmd, q->i2c_msg, nbytes, NULL);
		if (error != EAGAIN || tries == IMU_QNX_EAGAIN_RETRIES)
			break;
		imu_qnx_sleep_us(IMU_QNX_EAGAIN_WAIT_US);
	}
	if (error == EOK)
		return (0);
	st = 0;
	if (devctl(q->i2c_fd, DCMD_I2C_STATUS, &st, sizeof(st), NULL) != EOK)
		st = 0;
	q->i2c_status = (uint32_t)st;
	return (error);
}

/*
 * One DCMD_I2C_SENDRECV: the register address, a repeated start, the
 * read and a stop (ASM330LHH datasheet, I2C operation). The driver puts
 * what it received after the header.
 */
static int
imu_qnx_read(void *arg, uint8_t reg, uint8_t *buf, size_t len)
{
	struct imu_qnx *q = arg;
	i2c_sendrecv_t *sr;
	int error;

	if (q->i2c_fd == -1)
		return (ENXIO);
	if (len == 0)
		return (EINVAL);
	if (len > IMU_QNX_XFER_MAX)
		return (EMSGSIZE);

	sr = (i2c_sendrecv_t *)q->i2c_msg;
	sr->slave.addr = q->i2c_addr;
	sr->slave.fmt = I2C_ADDRFMT_7BIT;
	sr->send_len = 1;
	sr->recv_len = (uint32_t)len;
	sr->stop = 1;
	*(uint8_t *)(sr + 1) = reg;
	error = imu_qnx_i2c_devctl(q, DCMD_I2C_SENDRECV, sizeof(*sr) + len);
	if (error != 0)
		return (error);
	memcpy(buf, sr + 1, len);
	return (0);
}

/*
 * One DCMD_I2C_SEND: the register address, the data and a stop
 * (ASM330LHH datasheet, I2C operation).
 */
static int
imu_qnx_write(void *arg, uint8_t reg, const uint8_t *buf, size_t len)
{
	struct imu_qnx *q = arg;
	uint8_t *data;
	i2c_send_t *s;

	if (q->i2c_fd == -1)
		return (ENXIO);
	if (len == 0)
		return (EINVAL);
	if (len + 1 > IMU_QNX_XFER_MAX)
		return (EMSGSIZE);

	s = (i2c_send_t *)q->i2c_msg;
	s->slave.addr = q->i2c_addr;
	s->slave.fmt = I2C_ADDRFMT_7BIT;
	s->len = (uint32_t)(len + 1);
	s->stop = 1;
	data = (uint8_t *)(s + 1);
	data[0] = reg;
	memcpy(data + 1, buf, len);
	return (imu_qnx_i2c_devctl(q, DCMD_I2C_SEND, sizeof(*s) + len + 1));
}

static void
imu_qnx_delay_us(void *arg, uint32_t us)
{
	(void)arg;
	if (us < IMU_QNX_SPIN_MAX_US)
		(void)nanospin_ns(us * 1000ul);
	else
		imu_qnx_sleep_us(us);
}

static uint64_t
imu_qnx_now_ns(void *arg)
{
	(void)arg;
	return (imu_qnx_clock_ns());
}

int
imu_qnx_gpio_open(struct imu_qnx *q, unsigned int gpio)
{
	int error, fd;

	if (q->gpio_fd != -1 || gpio >= RPI_GPIO_NUM)
		return (EINVAL);

	fd = open(IMU_QNX_GPIO_PATH, O_RDWR);
	if (fd == -1)
		return (errno);

	error = imu_qnx_gpio_msg(fd, RPI_GPIO_SET_SELECT, gpio,
	    RPI_GPIO_FUNC_IN, &q->gpio_func);
	if (error != 0)
		goto out_close;
	/*
	 * INT2 needs no pull-up: the chip drives it push-pull, active high
	 * (ASM330LHH datasheet, CTRL3_C PP_OD and H_LACTIVE at reset). The
	 * pull-down holds it low while the chip is not powered or not
	 * driving it.
	 */
	error = imu_qnx_gpio_msg(fd, RPI_GPIO_PUD, gpio, RPI_GPIO_PUD_DOWN,
	    NULL);
	if (error != 0)
		goto out_func;

	/*
	 * rpi_gpio delivers the event with MsgDeliverEvent(), which needs it
	 * registered, and stores the pin number and level in its value,
	 * which needs it updateable.
	 */
	SIGEV_PULSE_INIT(&q->int_ev, q->coid, q->prio,
	    IMU_QNX_PULSE_CODE(IMU_QNX_EV_INT), 0);
	SIGEV_MAKE_UPDATEABLE(&q->int_ev);
	if (MsgRegisterEvent(&q->int_ev, fd) == -1) {
		error = errno;
		goto out_func;
	}

	q->gpio_fd = fd;
	q->gpio = gpio;
	return (0);

out_func:
	(void)imu_qnx_gpio_msg(fd, RPI_GPIO_SET_SELECT, gpio, q->gpio_func,
	    NULL);
out_close:
	close(fd);
	return (error);
}

int
imu_qnx_int_arm(struct imu_qnx *q, bool on)
{
	rpi_gpio_event_t ev;

	if (q->gpio_fd == -1)
		return (ENXIO);
	memset(&ev, 0, sizeof(ev));
	ev.hdr.type = _IO_MSG;
	ev.hdr.mgrid = RPI_GPIO_IOMGR;
	ev.hdr.subtype = RPI_GPIO_ADD_EVENT;
	ev.gpio = q->gpio;
	/*
	 * The FIFO threshold line is a level that stays high until the FIFO
	 * is read below the watermark (ASM330LHH datasheet, INT2_CTRL and
	 * FIFO_STATUS2), so the edge into it starts a drain. With NONE
	 * rpi_gpio keeps the pin for this client, with no event.
	 */
	ev.detect = on ? RPI_EVENT_EDGE_RISING : RPI_EVENT_NONE;
	ev.match = 1;
	ev.event = q->int_ev;
	if (MsgSend(q->gpio_fd, &ev, sizeof(ev), NULL, 0) == -1)
		return (errno);
	return (0);
}

int
imu_qnx_int_level(struct imu_qnx *q, bool *high)
{
	unsigned int level;
	int error;

	if (q->gpio_fd == -1)
		return (ENXIO);
	error = imu_qnx_gpio_msg(q->gpio_fd, RPI_GPIO_READ, q->gpio, 0, &level);
	if (error != 0)
		return (error);
	*high = level != 0;
	return (0);
}

int
imu_qnx_pull(struct imu_qnx *q, enum imu_qnx_pull pull)
{
	unsigned int pud;

	if (q->gpio_fd == -1)
		return (ENXIO);
	switch (pull) {
	case IMU_QNX_PULL_DOWN:
		pud = RPI_GPIO_PUD_DOWN;
		break;
	case IMU_QNX_PULL_UP:
		pud = RPI_GPIO_PUD_UP;
		break;
	default:
		return (EINVAL);
	}
	return (imu_qnx_gpio_msg(q->gpio_fd, RPI_GPIO_PUD, q->gpio, pud, NULL));
}

/* Creates t on first use, then (re)starts it with period_ms. */
static int
imu_qnx_timer_start(struct imu_qnx *q, struct imu_qnx_timer *t,
    enum imu_qnx_event ev, uint32_t period_ms)
{
	struct itimerspec its;
	struct sigevent sev;

	if (period_ms == 0)
		return (EINVAL);
	if (!t->created) {
		SIGEV_PULSE_INIT(&sev, q->coid, q->prio, IMU_QNX_PULSE_CODE(ev),
		    0);
		if (timer_create(CLOCK_MONOTONIC, &sev, &t->id) == -1)
			return (errno);
		t->created = true;
	}
	its.it_value.tv_sec = period_ms / 1000u;
	its.it_value.tv_nsec = (long)(period_ms % 1000u) * 1000000;
	its.it_interval = its.it_value;
	if (timer_settime(t->id, 0, &its, NULL) == -1)
		return (errno);
	return (0);
}

int
imu_qnx_tick_start(struct imu_qnx *q, uint32_t period_ms)
{
	if (q->tick.created)
		return (EINVAL);
	return (imu_qnx_timer_start(q, &q->tick, IMU_QNX_EV_TICK, period_ms));
}

int
imu_qnx_simtick_start(struct imu_qnx *q, uint32_t period_ms)
{
	struct imu_qnx_timer *t = &q->simtick;

	if (t->created)
		return (EINVAL);
	return (imu_qnx_timer_start(q, t, IMU_QNX_EV_SIMTICK, period_ms));
}

int
imu_qnx_poll_start(struct imu_qnx *q, uint32_t period_ms)
{
	return (imu_qnx_timer_start(q, &q->poll, IMU_QNX_EV_POLL, period_ms));
}

int
imu_qnx_poll_stop(struct imu_qnx *q)
{
	struct itimerspec its;

	if (!q->poll.created)
		return (0);
	memset(&its, 0, sizeof(its));
	if (timer_settime(q->poll.id, 0, &its, NULL) == -1)
		return (errno);
	return (0);
}

int
imu_qnx_wait(struct imu_qnx *q, uint32_t timeout_ms, enum imu_qnx_event *ev)
{
	struct _pulse p;
	uint64_t deadline, left, now;

	deadline = imu_qnx_clock_ns() + (uint64_t)timeout_ms * 1000000u;
	for (;;) {
		if (timeout_ms != 0) {
			now = imu_qnx_clock_ns();
			if (now >= deadline)
				return (ETIMEDOUT);
			left = deadline - now;
			TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_RECEIVE,
			    NULL, &left, NULL);
		}
		if (MsgReceivePulse(q->chid, &p, sizeof(p), NULL) == -1) {
			if (errno == EINTR)
				continue;
			return (errno);
		}
		/* The kernel's own pulses have codes below ours. */
		if (p.code < IMU_QNX_PULSE_CODE(0) ||
		    p.code > IMU_QNX_PULSE_CODE(IMU_QNX_EV_LAST))
			continue;
		*ev = (enum imu_qnx_event)(p.code - IMU_QNX_PULSE_CODE(0));
		return (0);
	}
}

int
imu_qnx_send(struct imu_qnx *q, enum imu_qnx_event ev)
{
	if ((unsigned int)ev > IMU_QNX_EV_LAST)
		return (EINVAL);
	if (MsgSendPulse(q->coid, -1, IMU_QNX_PULSE_CODE(ev), 0) == -1)
		return (errno);
	return (0);
}
