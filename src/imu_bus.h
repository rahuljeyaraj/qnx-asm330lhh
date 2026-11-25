/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The seam between the portable driver code and the bus. The QNX I2C
 * backend and the simulated chip each provide one set of these
 * operations; the code above them cannot tell which one it talks to.
 * Portable C99.
 */

#ifndef IMU_BUS_H
#define IMU_BUS_H

#include <stddef.h>
#include <stdint.h>

struct imu_bus_ops {
	/*
	 * Reads len bytes starting at register reg. The chip moves to the
	 * next register after each byte; a FIFO read wraps from 0x7E back
	 * to 0x78 (AN5296 §4.7.1). Returns 0 or an errno.
	 */
	int (*read)(void *arg, uint8_t reg, uint8_t *buf, size_t len);
	/* Writes len bytes starting at register reg. 0 or an errno. */
	int (*write)(void *arg, uint8_t reg, const uint8_t *buf, size_t len);
	/* Sleeps at least us microseconds (virtual time in the simulator). */
	void (*delay_us)(void *arg, uint32_t us);
	/* Monotonic time in ns (virtual time in the simulator). */
	uint64_t (*now_ns)(void *arg);
};

#endif /* IMU_BUS_H */
