/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <stddef.h>
#include <stdint.h>

#include "imu_st.h"

/*
 * ST's interface wants 0 for success and any other value for an error.
 * The errno itself cannot go back through ST: functions that add two
 * results would turn two errnos into a third, meaningless one. So the
 * callbacks return -1 and keep the first errno in the handle.
 */
static int32_t
st_result(struct imu_st *st, int err)
{
	if (err == 0)
		return (0);
	if (st->err == 0)
		st->err = err;
	return (-1);
}

static int32_t
st_read(void *handle, uint8_t reg, uint8_t *buf, uint16_t len)
{
	struct imu_st *st = handle;

	return (st_result(st, st->ops->read(st->arg, reg, buf, len)));
}

static int32_t
st_write(void *handle, uint8_t reg, const uint8_t *buf, uint16_t len)
{
	struct imu_st *st = handle;

	return (st_result(st, st->ops->write(st->arg, reg, buf, len)));
}

/*
 * mdelay stays NULL: asm330lhh_reg.c never calls it, and it has no handle
 * to reach our bus. The driver's own waits use ops->delay_us.
 */
void
imu_st_init(struct imu_st *st, const struct imu_bus_ops *ops, void *arg)
{
	st->ctx.write_reg = st_write;
	st->ctx.read_reg = st_read;
	st->ctx.mdelay = NULL;
	st->ctx.handle = st;
	st->ctx.priv_data = NULL;
	st->ops = ops;
	st->arg = arg;
	st->err = 0;
}

int
imu_st_take_err(struct imu_st *st)
{
	int err;

	err = st->err;
	st->err = 0;
	return (err != 0 ? err : EIO);
}
