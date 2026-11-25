/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Lets ST's register driver (st/asm330lhh_reg.c) talk through our bus
 * operations without losing the error code. Portable C99.
 *
 * ST's functions only tell zero from non-zero: several of them add the
 * results of two transfers. The adapter keeps the errno of the first
 * failed transfer, so a caller writes
 *
 *	if (asm330lhh_xxx(&st->ctx, ...) != 0)
 *		return (imu_st_take_err(st));
 *
 * Every failed ST call must be followed by imu_st_take_err(), so the
 * next failure does not report an old errno.
 */

#ifndef IMU_ST_H
#define IMU_ST_H

#include "asm330lhh_reg.h"
#include "imu_bus.h"

struct imu_st {
	stmdev_ctx_t ctx; /* passed to ST's functions */
	const struct imu_bus_ops *ops;
	void *arg; /* first argument of every ops call */
	int err;   /* first errno since the last imu_st_take_err() */
};

/* Sets up st to call ops with arg. Does no I/O. */
void imu_st_init(struct imu_st *st, const struct imu_bus_ops *ops, void *arg);
/*
 * Returns the errno of the first transfer that failed since the last
 * call, or EIO if none did (an ST function failed by itself), and
 * clears it.
 */
int imu_st_take_err(struct imu_st *st);

#endif /* IMU_ST_H */
