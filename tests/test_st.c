/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Tests of the ST adapter (src/imu_st.c) and of our part table against
 * ST's register driver.
 *
 * A recording mock bus stands in for the chip: plain register memory,
 * seeded with the reset values from the ASM330LHH datasheet register
 * map, and a log of every transfer. Each ST function the driver uses
 * must put the expected bytes on the bus, and a failing transfer must
 * come back to the caller as its own errno, also where ST adds two
 * results.
 */

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "asm330lhh_reg.h"
#include "imu_bus.h"
#include "imu_part.h"
#include "imu_st.h"
#include "t.h"

#define MAX_XFERS 16

/* One bus transfer: its first bytes, as read from or written to the chip. */
struct xfer {
	bool write;
	uint8_t reg;
	size_t len;
	uint8_t data[2];
};

static struct mock {
	uint8_t regs[256];
	struct xfer log[MAX_XFERS];
	size_t n;	     /* transfers seen */
	int fail[MAX_XFERS]; /* errno to return for transfer i, or 0 */
	unsigned bad_arg;    /* ops called with another arg */
	unsigned delays;     /* delay_us and now_ns calls */
} mock;

static struct imu_st st;

/* Returns the errno for this transfer and logs it. */
static int
mock_xfer(void *arg, bool write, uint8_t reg, const uint8_t *buf, size_t len)
{
	struct xfer *x;
	size_t i;
	int err;

	if (arg != &mock)
		mock.bad_arg++;
	if (mock.n >= MAX_XFERS) {
		mock.n++;
		return (0);
	}
	x = &mock.log[mock.n];
	err = mock.fail[mock.n];
	mock.n++;
	x->write = write;
	x->reg = reg;
	x->len = len;
	for (i = 0; i < len && i < sizeof(x->data); i++)
		x->data[i] = buf[i];
	return (err);
}

static int
mock_read(void *arg, uint8_t reg, uint8_t *buf, size_t len)
{
	size_t i;

	for (i = 0; i < len; i++)
		buf[i] = mock.regs[(reg + i) & 0xff];
	return (mock_xfer(arg, false, reg, buf, len));
}

static int
mock_write(void *arg, uint8_t reg, const uint8_t *buf, size_t len)
{
	size_t i;
	int err;

	err = mock_xfer(arg, true, reg, buf, len);
	if (err != 0)
		return (err);
	for (i = 0; i < len; i++)
		mock.regs[(reg + i) & 0xff] = buf[i];
	return (0);
}

static void
mock_delay_us(void *arg, uint32_t us)
{
	(void)arg;
	(void)us;
	mock.delays++;
}

static uint64_t
mock_now_ns(void *arg)
{
	(void)arg;
	mock.delays++;
	return (0);
}

static const struct imu_bus_ops mock_ops = {
	.read = mock_read,
	.write = mock_write,
	.delay_us = mock_delay_us,
	.now_ns = mock_now_ns,
};

/*
 * A fresh chip after power-up: reset values from the ASM330LHH datasheet
 * register map for the registers the tests touch; the rest read 0.
 */
static const stmdev_ctx_t *
setup(void)
{
	memset(&mock, 0, sizeof(mock));
	mock.regs[ASM330LHH_PIN_CTRL] = 0x3f;
	mock.regs[ASM330LHH_WHO_AM_I] = 0x6b;
	mock.regs[ASM330LHH_CTRL3_C] = 0x04;
	mock.regs[ASM330LHH_CTRL9_XL] = 0xe0;
	imu_st_init(&st, &mock_ops, &mock);
	return (&st.ctx);
}

#define R(reg, b)                \
	{                        \
		false, (reg), 1, \
		{                \
			(b)      \
		}                \
	}
#define W(reg, b)               \
	{                       \
		true, (reg), 1, \
		{               \
			(b)     \
		}               \
	}

/* The log holds exactly the transfers in want. */
static void
check_log(const struct xfer *want, size_t n)
{
	const struct xfer *got;
	size_t i, cmp;

	T_EQ_U32(mock.bad_arg, 0);
	T_EQ_U32(mock.delays, 0);
	if (!T_EQ_U32(mock.n, n))
		t_diag("transfer count differs");
	for (i = 0; i < n && i < mock.n && i < MAX_XFERS; i++) {
		got = &mock.log[i];
		cmp = want[i].len < sizeof(want[i].data) ? want[i].len :
							   sizeof(want[i].data);
		if (!T_EQ_U32(got->write, want[i].write) ||
		    !T_EQ_U32(got->reg, want[i].reg) ||
		    !T_EQ_U32(got->len, want[i].len) ||
		    !T_EQ_BYTES(got->data, want[i].data, cmp))
			t_diag("transfer %u", (unsigned)i);
	}
}

#define CHECK_LOG(want) check_log((want), T_NCASES(want))

static void
test_init(void)
{
	setup();
	T_ASSERT(st.ctx.read_reg != NULL);
	T_ASSERT(st.ctx.write_reg != NULL);
	T_ASSERT(st.ctx.mdelay == NULL);
	T_ASSERT(st.ctx.handle == &st);
	T_ASSERT(st.ops == &mock_ops);
	T_ASSERT(st.arg == &mock);
	T_EQ_U32(st.err, 0);
	T_EQ_U32(mock.n, 0);
}

static void
test_device_id(void)
{
	static const struct xfer want[] = { R(0x0f, 0x6b) };
	const stmdev_ctx_t *ctx = setup();
	uint8_t id = 0;

	T_EQ_U32(asm330lhh_device_id_get(ctx, &id), 0);
	T_EQ_U32(id, 0x6b);
	CHECK_LOG(want);
}

static void
test_reset(void)
{
	static const struct xfer want[] = { R(0x12, 0x04), W(0x12, 0x05),
		R(0x12, 0x05) };
	const stmdev_ctx_t *ctx = setup();
	uint8_t v = 0;

	T_EQ_U32(asm330lhh_reset_set(ctx, PROPERTY_ENABLE), 0);
	T_EQ_U32(asm330lhh_reset_get(ctx, &v), 0);
	T_EQ_U32(v, 1);
	CHECK_LOG(want);
}

static void
test_boot(void)
{
	static const struct xfer want[] = { R(0x12, 0x04), W(0x12, 0x84),
		R(0x12, 0x84) };
	const stmdev_ctx_t *ctx = setup();
	uint8_t v = 0;

	T_EQ_U32(asm330lhh_boot_set(ctx, PROPERTY_ENABLE), 0);
	T_EQ_U32(asm330lhh_boot_get(ctx, &v), 0);
	T_EQ_U32(v, 1);
	CHECK_LOG(want);
}

/* CTRL3_C ends at 44: BDU and IF_INC (IF_INC is already 1 after reset). */
static void
test_bdu(void)
{
	static const struct xfer want[] = { R(0x12, 0x04), W(0x12, 0x44),
		R(0x12, 0x44), W(0x12, 0x44) };
	const stmdev_ctx_t *ctx = setup();

	T_EQ_U32(asm330lhh_block_data_update_set(ctx, PROPERTY_ENABLE), 0);
	T_EQ_U32(asm330lhh_auto_increment_set(ctx, PROPERTY_ENABLE), 0);
	CHECK_LOG(want);
}

/* DEN_X/Y/Z are 1 after reset and must stay so. */
static void
test_device_conf(void)
{
	static const struct xfer want[] = { R(0x18, 0xe0), W(0x18, 0xe2) };
	const stmdev_ctx_t *ctx = setup();

	T_EQ_U32(asm330lhh_device_conf_set(ctx, PROPERTY_ENABLE), 0);
	CHECK_LOG(want);
}

static void
test_timestamp(void)
{
	static const struct xfer want[] = { R(0x19, 0x00), W(0x19, 0x20),
		W(0x42, 0xaa) };
	const stmdev_ctx_t *ctx = setup();
	uint8_t aa = 0xaa;

	T_EQ_U32(asm330lhh_timestamp_set(ctx, PROPERTY_ENABLE), 0);
	/* Writing AA to TIMESTAMP2 sets the counter to 0 (AN5296 §6). */
	T_EQ_U32(asm330lhh_write_reg(ctx, ASM330LHH_TIMESTAMP2, &aa, 1), 0);
	CHECK_LOG(want);
}

static void
test_watermark(void)
{
	static const struct xfer want[] = { R(0x07, 0x00), R(0x08, 0x00),
		W(0x07, 0x1e), W(0x08, 0x00) };
	/* 300 words need WTM8; the other FIFO_CTRL2 bits stay as they were. */
	static const struct xfer want300[] = { R(0x07, 0x00), R(0x08, 0x10),
		W(0x07, 0x2c), W(0x08, 0x11) };
	const stmdev_ctx_t *ctx = setup();

	T_EQ_U32(asm330lhh_fifo_watermark_set(ctx, 30), 0);
	CHECK_LOG(want);

	ctx = setup();
	mock.regs[ASM330LHH_FIFO_CTRL2] = 0x10;
	T_EQ_U32(asm330lhh_fifo_watermark_set(ctx, 300), 0);
	CHECK_LOG(want300);
}

/* 104 Hz both sensors, temperature at 1.6 Hz, a timestamp every slot. */
static void
test_fifo_setup(void)
{
	static const struct xfer want[] = { R(0x0a, 0x00), W(0x0a, 0x00),
		R(0x09, 0x00), W(0x09, 0x04), R(0x09, 0x04), W(0x09, 0x44),
		R(0x0a, 0x00), W(0x0a, 0x10), R(0x0a, 0x10), W(0x0a, 0x50),
		R(0x0a, 0x50), W(0x0a, 0x56) };
	const stmdev_ctx_t *ctx = setup();

	T_EQ_U32(asm330lhh_fifo_mode_set(ctx, ASM330LHH_BYPASS_MODE), 0);
	T_EQ_U32(asm330lhh_fifo_xl_batch_set(ctx,
		     ASM330LHH_XL_BATCHED_AT_104Hz),
	    0);
	T_EQ_U32(asm330lhh_fifo_gy_batch_set(ctx,
		     ASM330LHH_GY_BATCHED_AT_104Hz),
	    0);
	T_EQ_U32(asm330lhh_fifo_temp_batch_set(ctx,
		     ASM330LHH_TEMP_BATCHED_AT_1Hz6),
	    0);
	T_EQ_U32(asm330lhh_fifo_timestamp_decimation_set(ctx, ASM330LHH_DEC_1),
	    0);
	T_EQ_U32(asm330lhh_fifo_mode_set(ctx, ASM330LHH_STREAM_MODE), 0);
	CHECK_LOG(want);
}

/*
 * ST writes INT2_CTRL and MD2_CFG, then sets INTERRUPTS_ENABLE in
 * INT_CFG1 because a route bit is on (after reading the INT1 routes).
 */
static void
test_int2_route(void)
{
	static const struct xfer want[] = { W(0x0e, 0x08), W(0x5f, 0x00),
		R(0x58, 0x00), R(0x0d, 0x00), R(0x5e, 0x00), W(0x58, 0x80) };
	const stmdev_ctx_t *ctx = setup();
	asm330lhh_pin_int2_route_t route;

	memset(&route, 0, sizeof(route));
	route.int2_ctrl.int2_fifo_th = PROPERTY_ENABLE;
	T_EQ_U32(asm330lhh_pin_int2_route_set(ctx, &route), 0);
	CHECK_LOG(want);
}

/* +/-4 g at 104 Hz, then +/-500 dps at 104 Hz: CTRL1_XL 48, CTRL2_G 44. */
static void
test_accel_gyro_on(void)
{
	static const struct xfer want[] = { R(0x10, 0x00), W(0x10, 0x08),
		R(0x10, 0x08), W(0x10, 0x48), R(0x11, 0x00), W(0x11, 0x04),
		R(0x11, 0x04), W(0x11, 0x44) };
	const stmdev_ctx_t *ctx = setup();

	T_EQ_U32(asm330lhh_xl_full_scale_set(ctx, ASM330LHH_4g), 0);
	T_EQ_U32(asm330lhh_xl_data_rate_set(ctx, ASM330LHH_XL_ODR_104Hz), 0);
	T_EQ_U32(asm330lhh_gy_full_scale_set(ctx, ASM330LHH_500dps), 0);
	T_EQ_U32(asm330lhh_gy_data_rate_set(ctx, ASM330LHH_GY_ODR_104Hz), 0);
	CHECK_LOG(want);
}

/* CTRL5_C: ST_XL 01 positive, 10 negative; ST_G 01 positive, 11 negative. */
static void
test_self_test(void)
{
	static const struct xfer want[] = { R(0x14, 0x00), W(0x14, 0x01),
		R(0x14, 0x01), W(0x14, 0x02), R(0x14, 0x02), W(0x14, 0x00),
		R(0x14, 0x00), W(0x14, 0x04), R(0x14, 0x04), W(0x14, 0x0c),
		R(0x14, 0x0c), W(0x14, 0x00) };
	const stmdev_ctx_t *ctx = setup();

	T_EQ_U32(asm330lhh_xl_self_test_set(ctx, ASM330LHH_XL_ST_POSITIVE), 0);
	T_EQ_U32(asm330lhh_xl_self_test_set(ctx, ASM330LHH_XL_ST_NEGATIVE), 0);
	T_EQ_U32(asm330lhh_xl_self_test_set(ctx, ASM330LHH_XL_ST_DISABLE), 0);
	T_EQ_U32(asm330lhh_gy_self_test_set(ctx, ASM330LHH_GY_ST_POSITIVE), 0);
	T_EQ_U32(asm330lhh_gy_self_test_set(ctx, ASM330LHH_GY_ST_NEGATIVE), 0);
	T_EQ_U32(asm330lhh_gy_self_test_set(ctx, ASM330LHH_GY_ST_DISABLE), 0);
	CHECK_LOG(want);
}

/*
 * The status pair and a FIFO burst go through asm330lhh_read_reg()
 * directly. A full FIFO is 512 words of 7 bytes. Lengths must reach the
 * bus unchanged, for writes too.
 */
static void
test_raw_transfers(void)
{
	static const struct xfer want[] = { { false, 0x3a, 2, { 0 } },
		{ false, 0x78, 7, { 0 } }, { false, 0x78, 512 * 7, { 0 } },
		{ true, 0x07, 2, { 0x1e, 0x01 } } };
	static uint8_t buf[512 * 7];
	uint8_t wtm[2] = { 0x1e, 0x01 };
	const stmdev_ctx_t *ctx = setup();

	T_EQ_U32(asm330lhh_read_reg(ctx, ASM330LHH_FIFO_STATUS1, buf, 2), 0);
	T_EQ_U32(asm330lhh_read_reg(ctx, ASM330LHH_FIFO_DATA_OUT_TAG, buf, 7),
	    0);
	T_EQ_U32(asm330lhh_read_reg(ctx, ASM330LHH_FIFO_DATA_OUT_TAG, buf,
		     sizeof(buf)),
	    0);
	T_EQ_U32(asm330lhh_write_reg(ctx, ASM330LHH_FIFO_CTRL1, wtm, 2), 0);
	CHECK_LOG(want);
	T_EQ_U32(mock.regs[ASM330LHH_FIFO_CTRL2], 0x01);
}

static void
test_err_read(void)
{
	const stmdev_ctx_t *ctx = setup();
	uint8_t id = 0;

	mock.fail[0] = ETIMEDOUT;
	T_ASSERT(asm330lhh_device_id_get(ctx, &id) != 0);
	T_EQ_U32(imu_st_take_err(&st), ETIMEDOUT);
	T_EQ_U32(mock.n, 1);
}

/* A failed read stops ST's read-modify-write before the write. */
static void
test_err_rmw(void)
{
	const stmdev_ctx_t *ctx = setup();

	mock.fail[0] = ENXIO;
	T_ASSERT(asm330lhh_reset_set(ctx, PROPERTY_ENABLE) != 0);
	T_EQ_U32(imu_st_take_err(&st), ENXIO);
	T_EQ_U32(mock.n, 1);

	ctx = setup();
	mock.fail[1] = EAGAIN;
	T_ASSERT(asm330lhh_reset_set(ctx, PROPERTY_ENABLE) != 0);
	T_EQ_U32(imu_st_take_err(&st), EAGAIN);
	T_EQ_U32(mock.n, 2);
	T_EQ_U32(mock.regs[ASM330LHH_CTRL3_C], 0x04);
}

/* fifo_watermark_set() adds two reads, then two writes. */
static void
test_err_watermark(void)
{
	const stmdev_ctx_t *ctx = setup();

	mock.fail[0] = ETIMEDOUT;
	mock.fail[1] = EAGAIN;
	T_ASSERT(asm330lhh_fifo_watermark_set(ctx, 30) != 0);
	T_EQ_U32(imu_st_take_err(&st), ETIMEDOUT);
	T_EQ_U32(mock.n, 2);

	ctx = setup();
	mock.fail[1] = ENXIO;
	T_ASSERT(asm330lhh_fifo_watermark_set(ctx, 30) != 0);
	T_EQ_U32(imu_st_take_err(&st), ENXIO);
	T_EQ_U32(mock.n, 2);

	ctx = setup();
	mock.fail[2] = EMSGSIZE;
	mock.fail[3] = EAGAIN;
	T_ASSERT(asm330lhh_fifo_watermark_set(ctx, 30) != 0);
	T_EQ_U32(imu_st_take_err(&st), EMSGSIZE);
	T_EQ_U32(mock.n, 4);

	ctx = setup();
	mock.fail[3] = ETIMEDOUT;
	T_ASSERT(asm330lhh_fifo_watermark_set(ctx, 30) != 0);
	T_EQ_U32(imu_st_take_err(&st), ETIMEDOUT);
	T_EQ_U32(mock.n, 4);
}

/* pin_int2_route_set() adds the MD2_CFG write and the INT_CFG1 read. */
static void
test_err_int2_route(void)
{
	const stmdev_ctx_t *ctx = setup();
	asm330lhh_pin_int2_route_t route;

	memset(&route, 0, sizeof(route));
	route.int2_ctrl.int2_fifo_th = PROPERTY_ENABLE;
	mock.fail[1] = ENXIO;
	mock.fail[2] = ETIMEDOUT;
	T_ASSERT(asm330lhh_pin_int2_route_set(ctx, &route) != 0);
	T_EQ_U32(imu_st_take_err(&st), ENXIO);
	T_EQ_U32(mock.n, 3);

	ctx = setup();
	mock.fail[0] = EAGAIN;
	T_ASSERT(asm330lhh_pin_int2_route_set(ctx, &route) != 0);
	T_EQ_U32(imu_st_take_err(&st), EAGAIN);
	T_EQ_U32(mock.n, 1);
}

/* A taken errno is gone: the next failure reports its own. */
static void
test_err_take_clears(void)
{
	const stmdev_ctx_t *ctx = setup();
	uint8_t id = 0;

	mock.fail[0] = ETIMEDOUT;
	mock.fail[1] = EAGAIN;
	T_ASSERT(asm330lhh_device_id_get(ctx, &id) != 0);
	T_EQ_U32(imu_st_take_err(&st), ETIMEDOUT);
	T_ASSERT(asm330lhh_device_id_get(ctx, &id) != 0);
	T_EQ_U32(imu_st_take_err(&st), EAGAIN);
	T_EQ_U32(asm330lhh_device_id_get(ctx, &id), 0);
	T_EQ_U32(id, 0x6b);
	T_EQ_U32(st.err, 0);
}

/* ST fails without a transfer (here: no context): EIO. */
static void
test_err_st_alone(void)
{
	uint8_t id = 0;

	setup();
	T_ASSERT(asm330lhh_device_id_get(NULL, &id) != 0);
	T_EQ_U32(imu_st_take_err(&st), EIO);
	T_EQ_U32(mock.n, 0);
}

/*
 * Our part table is the one the driver uses; ST's enums must agree with
 * it. Rates: ST's 417Hz names are the 416 Hz setting.
 */
static void
test_part_odr_codes(void)
{
	static const struct {
		uint32_t mhz;
		int xl, g, bdr_xl, bdr_gy;
	} want[] = {
		{ 12500, ASM330LHH_XL_ODR_12Hz5, ASM330LHH_GY_ODR_12Hz5,
		    ASM330LHH_XL_BATCHED_AT_12Hz5,
		    ASM330LHH_GY_BATCHED_AT_12Hz5 },
		{ 26000, ASM330LHH_XL_ODR_26Hz, ASM330LHH_GY_ODR_26Hz,
		    ASM330LHH_XL_BATCHED_AT_26Hz,
		    ASM330LHH_GY_BATCHED_AT_26Hz },
		{ 52000, ASM330LHH_XL_ODR_52Hz, ASM330LHH_GY_ODR_52Hz,
		    ASM330LHH_XL_BATCHED_AT_52Hz,
		    ASM330LHH_GY_BATCHED_AT_52Hz },
		{ 104000, ASM330LHH_XL_ODR_104Hz, ASM330LHH_GY_ODR_104Hz,
		    ASM330LHH_XL_BATCHED_AT_104Hz,
		    ASM330LHH_GY_BATCHED_AT_104Hz },
		{ 208000, ASM330LHH_XL_ODR_208Hz, ASM330LHH_GY_ODR_208Hz,
		    ASM330LHH_XL_BATCHED_AT_208Hz,
		    ASM330LHH_GY_BATCHED_AT_208Hz },
		{ 416000, ASM330LHH_XL_ODR_417Hz, ASM330LHH_GY_ODR_417Hz,
		    ASM330LHH_XL_BATCHED_AT_417Hz,
		    ASM330LHH_GY_BATCHED_AT_417Hz },
	};
	const struct imu_part *part = &imu_part_asm330lhh;
	const struct imu_odr *odr;
	size_t i;

	T_EQ_U32(part->nodr, T_NCASES(want));
	for (i = 0; i < T_NCASES(want); i++) {
		if (!T_EQ_U32(imu_part_odr(part, want[i].mhz, &odr), 0)) {
			t_diag("%u mHz", (unsigned)want[i].mhz);
			continue;
		}
		if (!T_EQ_U32(odr->code, want[i].xl) ||
		    !T_EQ_U32(odr->code, want[i].g) ||
		    !T_EQ_U32(odr->code, want[i].bdr_xl) ||
		    !T_EQ_U32(odr->code, want[i].bdr_gy))
			t_diag("%u mHz", (unsigned)want[i].mhz);
	}
}

static void
test_part_fs_codes(void)
{
	struct fs_code {
		uint32_t range;
		int code;
	};
	static const struct fs_code accel[] = {
		{ 2, ASM330LHH_2g },
		{ 4, ASM330LHH_4g },
		{ 8, ASM330LHH_8g },
		{ 16, ASM330LHH_16g },
	};
	static const struct fs_code gyro[] = {
		{ 125, ASM330LHH_125dps },
		{ 250, ASM330LHH_250dps },
		{ 500, ASM330LHH_500dps },
		{ 1000, ASM330LHH_1000dps },
		{ 2000, ASM330LHH_2000dps },
		{ 4000, ASM330LHH_4000dps },
	};
	const struct imu_part *part = &imu_part_asm330lhh;
	const struct imu_fs *fs;
	size_t i;

	T_EQ_U32(part->naccel_fs, T_NCASES(accel));
	for (i = 0; i < T_NCASES(accel); i++) {
		if (!T_EQ_U32(imu_part_accel_fs(part, accel[i].range, &fs),
			0) ||
		    !T_EQ_U32(fs->code, accel[i].code))
			t_diag("+/-%u g", (unsigned)accel[i].range);
	}
	T_EQ_U32(part->ngyro_fs, T_NCASES(gyro));
	for (i = 0; i < T_NCASES(gyro); i++) {
		if (!T_EQ_U32(imu_part_gyro_fs(part, gyro[i].range, &fs), 0) ||
		    !T_EQ_U32(fs->code, gyro[i].code))
			t_diag("+/-%u dps", (unsigned)gyro[i].range);
	}
}

static void
test_part_fifo_codes(void)
{
	static const struct {
		uint32_t mhz;
		int code;
	} temp[] = {
		{ 0, ASM330LHH_TEMP_NOT_BATCHED },
		{ 1600, ASM330LHH_TEMP_BATCHED_AT_1Hz6 },
		{ 12500, ASM330LHH_TEMP_BATCHED_AT_12Hz5 },
		{ 52000, ASM330LHH_TEMP_BATCHED_AT_52Hz },
	};
	static const struct {
		uint32_t slots;
		int code;
	} dec[] = {
		{ 1, ASM330LHH_DEC_1 },
		{ 8, ASM330LHH_DEC_8 },
		{ 32, ASM330LHH_DEC_32 },
	};
	const struct imu_part *part = &imu_part_asm330lhh;
	const struct imu_odr *odr;
	const struct imu_ts_dec *d;
	size_t i;

	T_EQ_U32(part->ntemp_batch, T_NCASES(temp));
	for (i = 0; i < T_NCASES(temp); i++) {
		if (!T_EQ_U32(imu_part_temp_batch(part, temp[i].mhz, &odr),
			0) ||
		    !T_EQ_U32(odr->code, temp[i].code))
			t_diag("%u mHz", (unsigned)temp[i].mhz);
	}
	T_EQ_U32(part->nts_dec, T_NCASES(dec));
	for (i = 0; i < T_NCASES(dec); i++) {
		if (!T_EQ_U32(imu_part_ts_dec(part, dec[i].slots, &d), 0) ||
		    !T_EQ_U32(d->code, dec[i].code))
			t_diag("every %u slots", (unsigned)dec[i].slots);
	}
}

static void
test_part_who_am_i(void)
{
	T_EQ_U32(imu_part_asm330lhh.who_am_i, ASM330LHH_ID);
}

static const struct t_case cases[] = {
	T_CASE(test_init),
	T_CASE(test_device_id),
	T_CASE(test_reset),
	T_CASE(test_boot),
	T_CASE(test_bdu),
	T_CASE(test_device_conf),
	T_CASE(test_timestamp),
	T_CASE(test_watermark),
	T_CASE(test_fifo_setup),
	T_CASE(test_int2_route),
	T_CASE(test_accel_gyro_on),
	T_CASE(test_self_test),
	T_CASE(test_raw_transfers),
	T_CASE(test_err_read),
	T_CASE(test_err_rmw),
	T_CASE(test_err_watermark),
	T_CASE(test_err_int2_route),
	T_CASE(test_err_take_clears),
	T_CASE(test_err_st_alone),
	T_CASE(test_part_odr_codes),
	T_CASE(test_part_fs_codes),
	T_CASE(test_part_fifo_codes),
	T_CASE(test_part_who_am_i),
};

int
main(void)
{
	return (t_main(cases, T_NCASES(cases)));
}
