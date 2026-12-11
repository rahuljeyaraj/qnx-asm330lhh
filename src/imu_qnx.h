/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * QNX platform layer: the I2C bus through the QNX I2C framework, the INT2
 * pin through the rpi_gpio resource manager, and the events the chip
 * thread waits for (an INT2 edge, the tick, poll and simulator timers,
 * and the requests other threads send it).
 *
 * This header uses no QNX types. Only imu_qnx.c includes the QNX headers
 * it needs. The layer logs nothing: functions return an errno value and,
 * where it helps, what the I2C driver reported, for the caller to log.
 *
 * Every function returns 0 or a positive errno value.
 */

#ifndef IMU_QNX_H
#define IMU_QNX_H

#include <stdbool.h>
#include <stdint.h>

#include "imu_bus.h"

struct imu_qnx;

/*
 * The most bytes one transfer moves: the I2C framework's limit for one
 * message (MAX_I2C_DATA_LEN in <hw/i2c.h>). A read moves len bytes; a
 * write moves the register address and len bytes. Longer transfers fail
 * with EMSGSIZE before anything is sent.
 */
#define IMU_QNX_XFER_MAX 4096

/* What imu_qnx_wait() returns in *ev. */
enum imu_qnx_event {
	IMU_QNX_EV_INT,	    /* a rising edge on INT2 */
	IMU_QNX_EV_TICK,    /* the periodic tick timer */
	IMU_QNX_EV_POLL,    /* the poll timer */
	IMU_QNX_EV_DRAIN,   /* sent: the FIFO still holds words */
	IMU_QNX_EV_CMD,	    /* sent: a client command is waiting */
	IMU_QNX_EV_STOP,    /* sent: the driver is stopping */
	IMU_QNX_EV_SIMTICK, /* the simulated chip's timer */
};

/* The pull imu_qnx_pull() puts on the INT2 pin. */
enum imu_qnx_pull {
	IMU_QNX_PULL_DOWN,
	IMU_QNX_PULL_UP,
};

/* What the I2C driver reports about itself (DCMD_I2C_DRIVER_INFO). */
struct imu_qnx_i2c_info {
	uint32_t speed_mode; /* I2C_SPEED_* bits from <hw/i2c.h> */
	uint32_t addr_mode;  /* I2C_ADDRFMT_* bits */
	uint32_t verbosity;
	uint32_t caps; /* I2C_CAPS_* bits */
};

/*
 * The bus operations for the sensor code. Their argument is the struct
 * imu_qnx; read and write need imu_qnx_i2c_open(). A failed transfer
 * returns the I2C driver's errno (EIO when the chip does not answer)
 * and keeps the driver's status bits for imu_qnx_i2c_status(). Chip
 * thread only.
 */
extern const struct imu_bus_ops imu_qnx_bus_ops;

/*
 * Waits until path exists, checking every 100 ms, for at most timeout_ms
 * milliseconds. Returns ETIMEDOUT if it does not appear: at boot the
 * driver can start before the I2C and GPIO resource managers. Start-up.
 */
int imu_qnx_wait_path(const char *path, uint32_t timeout_ms);

/*
 * Allocates the platform state and creates the private channel the
 * events arrive on. Touches no hardware. Start-up, before the chip
 * thread exists.
 *
 * prio is the priority of the INT2 and timer pulses, and so the
 * priority the chip thread runs at while it handles them: give the chip
 * thread's own. SIGEV_PULSE_PRIO_INHERIT makes the receiver run at the
 * process's start priority instead.
 */
int imu_qnx_create(struct imu_qnx **qp, int prio);

/*
 * Releases everything imu_qnx_create() and the _open() functions set up:
 * deletes the timers, closes the I2C device, and gives the INT2 pin back
 * with the pull-down imu_qnx_gpio_open() set and the function it had
 * before. Shutdown, after the chip thread has stopped. q may be NULL.
 */
void imu_qnx_destroy(struct imu_qnx *q);

/*
 * Opens the I2C master device at path (such as /dev/i2c1) for the chip
 * at the 7-bit address addr. The bus speed is left as the I2C driver was
 * started: other devices on the bus share it. Start-up.
 */
int imu_qnx_i2c_open(struct imu_qnx *q, const char *path, uint8_t addr);

/* Reads what the I2C driver reports about itself. Chip thread. */
int imu_qnx_i2c_info(struct imu_qnx *q, struct imu_qnx_i2c_info *info);

/*
 * Returns the I2C status bits (I2C_STATUS_* from <hw/i2c.h>) the driver
 * reported after the last failed transfer, or 0 if none failed or the
 * driver could not say. Chip thread, after a bus error.
 */
uint32_t imu_qnx_i2c_status(const struct imu_qnx *q);

/*
 * Takes GPIO gpio through rpi_gpio for INT2: an input with a pull-down,
 * which keeps the line low while nothing drives it (the chip drives
 * INT2 push-pull once it runs). No event is armed yet. rpi_gpio keeps
 * one event per pin, so EBUSY from imu_qnx_int_arm() means another
 * client has the pin. Start-up.
 */
int imu_qnx_gpio_open(struct imu_qnx *q, unsigned int gpio);

/*
 * Makes a rising edge on INT2 raise IMU_QNX_EV_INT (on) or no event
 * (off); the pin stays this client's either way. Edges arrive as
 * pulses, so one that came before a disarm can still be waiting in the
 * channel. Chip thread.
 */
int imu_qnx_int_arm(struct imu_qnx *q, bool on);

/* Sets *high to the level of INT2 now. Chip thread. */
int imu_qnx_int_level(struct imu_qnx *q, bool *high);

/*
 * Sets the pull on INT2. With nothing driving the pin, a change from
 * down to up makes a rising edge, which checks the event path without
 * the chip. Chip thread or a check tool.
 */
int imu_qnx_pull(struct imu_qnx *q, enum imu_qnx_pull pull);

/*
 * Starts a timer that sends IMU_QNX_EV_TICK every period_ms
 * milliseconds. Called once, at start-up.
 */
int imu_qnx_tick_start(struct imu_qnx *q, uint32_t period_ms);

/*
 * Starts a timer that sends IMU_QNX_EV_SIMTICK every period_ms
 * milliseconds, for the simulated chip. Called once, at start-up.
 */
int imu_qnx_simtick_start(struct imu_qnx *q, uint32_t period_ms);

/*
 * Starts or stops the timer that sends IMU_QNX_EV_POLL every period_ms
 * milliseconds, for reading the FIFO while INT2 edges do not arrive.
 * Starting it again changes the period. Chip thread.
 */
int imu_qnx_poll_start(struct imu_qnx *q, uint32_t period_ms);
int imu_qnx_poll_stop(struct imu_qnx *q);

/*
 * Blocks until an event arrives and stores it in *ev, or returns
 * ETIMEDOUT after timeout_ms milliseconds (0 waits forever). Only the
 * chip thread calls it.
 */
int imu_qnx_wait(struct imu_qnx *q, uint32_t timeout_ms,
    enum imu_qnx_event *ev);

/*
 * Queues ev for the chip thread as if it had happened: the resource
 * manager thread sends CMD, the signal thread STOP, the chip thread
 * itself DRAIN. Any thread; takes no lock and does not block.
 */
int imu_qnx_send(struct imu_qnx *q, enum imu_qnx_event ev);

#endif /* IMU_QNX_H */
