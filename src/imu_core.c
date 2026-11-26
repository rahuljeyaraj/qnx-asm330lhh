/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "asm330lhh_reg.h"
#include "imu.h"
#include "imu_core.h"
#include "imu_log.h"

/*
 * Waits. The chip needs up to 10 ms to boot after BOOT and up to 50 us to
 * reset (AN5296 §5.6); we poll the bit and allow three times the boot
 * time and 200 times the reset time before giving up. A chip that has
 * just lost power answers nothing for up to 10 ms (AN5296 §3).
 */
#define BOOT_POLL_US	2000
#define BOOT_POLL_MAX	15
#define RESET_POLL_US	1000
#define RESET_POLL_MAX	10
#define PROBE_RETRY_US	5000
#define PROBE_RETRY_MAX 10

/*
 * Turn-on times in timestamp ticks of 25 us: the accelerometer is stable
 * 35 ms after power-down mode (ASM330LHH datasheet, Table 4) and the
 * gyroscope up to 70 ms (AN5296 Table 45 note).
 */
#define XL_SETTLE_TICKS 1400
#define G_SETTLE_TICKS	2800

/* The temperature and FIFO watermark limits: WTM[8:0], AN5296 §7.2. */
#define WATERMARK_MAX 511

/*
 * Runs an ST function; on failure returns the errno of the transfer that
 * failed (imu_st.h).
 */
#define ST_TRY(core, call)                                     \
	do {                                                   \
		if ((call) != 0)                               \
			return (imu_st_take_err(&(core)->st)); \
	} while (0)

static void
delay_us(struct imu_core *c, uint32_t us)
{
	c->st.ops->delay_us(c->st.arg, us);
}

static int
write_u8(struct imu_core *c, uint8_t reg, uint8_t val)
{
	ST_TRY(c, asm330lhh_write_reg(&c->st.ctx, reg, &val, 1));
	return (0);
}

/* Keeps the first error of a series of best-effort steps. */
static void
keep_first(int *first, int err)
{
	if (*first == 0)
		*first = err;
}

void
imu_core_default_config(struct imu_config *cfg)
{
	memset(cfg, 0, sizeof(*cfg));
	cfg->size = sizeof(*cfg);
	cfg->odr_mhz = 104000;
	cfg->accel_fs_g = 4;
	cfg->gyro_fs_dps = 500;
	cfg->watermark = 30;
	cfg->temp_mhz = 1600;
	cfg->ts_decimation = 1;
}

/* Looks up every field of cfg in the part table. */
static int
resolve(const struct imu_part *part, const struct imu_config *cfg,
    struct imu_core_setup *s)
{
	if (cfg->size != sizeof(*cfg))
		return (EINVAL);
	if (imu_part_odr(part, cfg->odr_mhz, &s->odr) != 0 ||
	    imu_part_accel_fs(part, cfg->accel_fs_g, &s->accel_fs) != 0 ||
	    imu_part_gyro_fs(part, cfg->gyro_fs_dps, &s->gyro_fs) != 0 ||
	    imu_part_temp_batch(part, cfg->temp_mhz, &s->temp) != 0 ||
	    imu_part_ts_dec(part, cfg->ts_decimation, &s->ts_dec) != 0)
		return (EINVAL);
	if (cfg->watermark < 1 || cfg->watermark > WATERMARK_MAX)
		return (EINVAL);
	/* The temperature is batched at no more than the data rate. */
	if (s->temp->mhz > s->odr->mhz)
		return (EINVAL);
	s->cfg = *cfg;
	return (0);
}

int
imu_core_cfg_check(const struct imu_part *part, const struct imu_config *cfg)
{
	struct imu_core_setup s;

	return (resolve(part, cfg, &s));
}

void
imu_core_init(struct imu_core *c, const struct imu_part *part,
    const struct imu_bus_ops *ops, void *arg,
    const struct imu_core_hooks *hooks)
{
	memset(c, 0, sizeof(*c));
	imu_st_init(&c->st, ops, arg);
	c->part = part;
	if (hooks != NULL)
		c->hooks = *hooks;
}

static int
hook_drain(struct imu_core *c)
{
	if (c->hooks.drain == NULL)
		return (0);
	return (c->hooks.drain(c->hooks.arg));
}

static int
hook_arm(struct imu_core *c, bool arm)
{
	if (c->hooks.int_arm == NULL)
		return (0);
	return (c->hooks.int_arm(c->hooks.arg, arm));
}

/*
 * Step 1. Reads WHO_AM_I. With retry, a chip that has just lost power and
 * is still booting gets up to PROBE_RETRY_MAX more tries.
 */
static int
probe(struct imu_core *c, bool retry)
{
	uint8_t id;
	unsigned int tries;
	int err;

	for (tries = 0;; tries++) {
		err = 0;
		if (asm330lhh_device_id_get(&c->st.ctx, &id) != 0)
			err = imu_st_take_err(&c->st);
		if (err == 0)
			break;
		if (!retry || tries >= PROBE_RETRY_MAX) {
			imu_log(IMU_LOG_ERR, "no answer to WHO_AM_I: errno %d",
			    err);
			return (err);
		}
		delay_us(c, PROBE_RETRY_US);
	}
	if (id != c->part->who_am_i) {
		imu_log(IMU_LOG_ERR, "WHO_AM_I is 0x%02x, %s wants 0x%02x", id,
		    c->part->name, c->part->who_am_i);
		return (ENODEV);
	}
	return (0);
}

/*
 * Turns both sensors off. Both writes are tried even if the first one
 * fails; the first error is returned. The order only matters for turning
 * on (AN5296 §3), so the caller picks it.
 */
static int
power_down(struct imu_core *c, bool gyro_first)
{
	int err, first;

	first = 0;
	err = write_u8(c, gyro_first ? ASM330LHH_CTRL2_G : ASM330LHH_CTRL1_XL,
	    0);
	keep_first(&first, err);
	err = write_u8(c, gyro_first ? ASM330LHH_CTRL1_XL : ASM330LHH_CTRL2_G,
	    0);
	keep_first(&first, err);
	return (first);
}

/* Step 3: BOOT reloads the chip's trimming, 10 ms (AN5296 §5.6). */
static int
reboot(struct imu_core *c)
{
	uint8_t boot;
	int i;

	ST_TRY(c, asm330lhh_boot_set(&c->st.ctx, 1));
	for (i = 0; i < BOOT_POLL_MAX; i++) {
		delay_us(c, BOOT_POLL_US);
		ST_TRY(c, asm330lhh_boot_get(&c->st.ctx, &boot));
		if (boot == 0)
			return (0);
	}
	imu_log(IMU_LOG_ERR, "the chip did not finish rebooting");
	return (ETIMEDOUT);
}

/*
 * Step 4: SW_RESET puts the control registers back to their reset values,
 * 50 us (AN5296 §5.6). It is never set together with BOOT, so this runs
 * after reboot() has seen BOOT clear.
 */
static int
soft_reset(struct imu_core *c)
{
	uint8_t reset;
	int i;

	ST_TRY(c, asm330lhh_reset_set(&c->st.ctx, 1));
	for (i = 0; i < RESET_POLL_MAX; i++) {
		delay_us(c, RESET_POLL_US);
		ST_TRY(c, asm330lhh_reset_get(&c->st.ctx, &reset));
		if (reset == 0)
			return (0);
	}
	imu_log(IMU_LOG_ERR, "the chip did not finish its software reset");
	return (ETIMEDOUT);
}

/*
 * Step 8 of the bring-up and the middle of a reconfiguration: empty the
 * FIFO by selecting bypass, then set the watermark and what is batched,
 * then continuous mode, which overwrites the oldest word when the FIFO is
 * full (AN5296 §7.6.3). Each sensor is batched at its own data rate; a
 * batch rate above the data rate is not allowed (AN5296 §7.4). The
 * temperature and timestamp words are auxiliary: they ride along with the
 * data words (AN5296 §7.5).
 */
static int
fifo_setup(struct imu_core *c, const struct imu_core_setup *s)
{
	const stmdev_ctx_t *ctx = &c->st.ctx;

	ST_TRY(c, asm330lhh_fifo_mode_set(ctx, ASM330LHH_BYPASS_MODE));
	ST_TRY(c, asm330lhh_fifo_watermark_set(ctx, s->cfg.watermark));
	ST_TRY(c,
	    asm330lhh_fifo_xl_batch_set(ctx, (asm330lhh_bdr_xl_t)s->odr->code));
	ST_TRY(c,
	    asm330lhh_fifo_gy_batch_set(ctx, (asm330lhh_bdr_gy_t)s->odr->code));
	ST_TRY(c,
	    asm330lhh_fifo_temp_batch_set(ctx,
		(asm330lhh_odr_t_batch_t)s->temp->code));
	ST_TRY(c,
	    asm330lhh_fifo_timestamp_decimation_set(ctx,
		(asm330lhh_dec_ts_batch_t)s->ts_dec->code));
	ST_TRY(c, asm330lhh_fifo_mode_set(ctx, ASM330LHH_STREAM_MODE));
	return (0);
}

/*
 * Turns the accelerometer on, then the gyroscope. The accelerometer must
 * not be turned on while the gyroscope runs: that case needs a special
 * procedure (AN5296 §3) that this driver never uses. The full scales are
 * set first, while both sensors are off. Then reads the timestamp counter
 * to work out when each sensor has settled.
 */
static int
sensors_on(struct imu_core *c, const struct imu_core_setup *s)
{
	const stmdev_ctx_t *ctx = &c->st.ctx;
	uint32_t ticks;

	ST_TRY(c,
	    asm330lhh_xl_full_scale_set(ctx,
		(asm330lhh_fs_xl_t)s->accel_fs->code));
	ST_TRY(c,
	    asm330lhh_gy_full_scale_set(ctx,
		(asm330lhh_fs_g_t)s->gyro_fs->code));
	ST_TRY(c,
	    asm330lhh_xl_data_rate_set(ctx, (asm330lhh_odr_xl_t)s->odr->code));
	ST_TRY(c,
	    asm330lhh_gy_data_rate_set(ctx, (asm330lhh_odr_g_t)s->odr->code));
	c->on_host_ns = c->st.ops->now_ns(c->st.arg);
	ST_TRY(c, asm330lhh_timestamp_raw_get(ctx, &ticks));
	c->xl_settle_end = ticks + XL_SETTLE_TICKS;
	c->g_settle_end = ticks + G_SETTLE_TICKS;
	return (0);
}

/*
 * The expected control registers. They are built from ST's own bit-field
 * types, the ones its setters write, so the image cannot differ from what
 * was written.
 */
static void
set_images(struct imu_core *c, const struct imu_core_setup *s)
{
	asm330lhh_ctrl1_xl_t xl = { 0 };
	asm330lhh_ctrl2_g_t g = { 0 };
	asm330lhh_ctrl3_c_t ctrl3 = { 0 };
	asm330lhh_int2_ctrl_t int2 = { 0 };

	xl.fs_xl = s->accel_fs->code;
	xl.odr_xl = s->odr->code;
	g.fs_g = s->gyro_fs->code;
	g.odr_g = s->odr->code;
	ctrl3.bdu = 1;
	ctrl3.if_inc = 1;
	int2.int2_fifo_th = 1;
	memcpy(&c->exp_ctrl[0], &xl, 1);
	memcpy(&c->exp_ctrl[1], &g, 1);
	memcpy(&c->exp_ctrl[2], &ctrl3, 1);
	memcpy(&c->exp_int2, &int2, 1);
}

/*
 * The line from INT2 is a level, but only its rising edge reaches us. If
 * the watermark flag is already set when everything is running, the edge
 * came before we looked and will not come again, so drain now (ASM330LHH
 * datasheet, FIFO_STATUS2).
 */
static int
catch_up(struct imu_core *c)
{
	asm330lhh_fifo_status2_t status;

	ST_TRY(c, asm330lhh_fifo_status_get(&c->st.ctx, &status));
	if (status.fifo_wtm_ia != 0)
		return (hook_drain(c));
	return (0);
}

/*
 * The last step of a bring-up or reconfiguration. A failure here is
 * reported like any other: the sensors count as not running, and the
 * caller starts recovery.
 */
static int
finish(struct imu_core *c)
{
	int err;

	err = catch_up(c);
	if (err != 0)
		c->running = false;
	return (err);
}

/*
 * The bring-up of design section 5.1. With probe_first the chip is probed
 * first; retry lets the probe wait for a chip that is still booting.
 */
static int
bringup(struct imu_core *c, const struct imu_core_setup *s, bool probe_first,
    bool retry)
{
	const stmdev_ctx_t *ctx = &c->st.ctx;
	asm330lhh_pin_int2_route_t route = { { 0 }, { 0 } };
	uint8_t val;
	int err;

	c->running = false;
	if (probe_first) {
		err = probe(c, retry);
		if (err != 0)
			return (err);
	}

	/* Both sensors must be off for BOOT and SW_RESET (AN5296 §5.6). */
	err = power_down(c, false);
	if (err != 0)
		return (err);
	err = reboot(c);
	if (err != 0)
		return (err);
	err = soft_reset(c);
	if (err != 0)
		return (err);

	/*
	 * BDU keeps the two bytes of a sample together; IF_INC, on after
	 * reset, lets one read run over several registers, which the FIFO
	 * burst relies on (AN5296 §4.7.1).
	 */
	ST_TRY(c, asm330lhh_block_data_update_set(ctx, 1));
	/* Required in I2C mode (ASM330LHH datasheet, CTRL9_XL). */
	ST_TRY(c, asm330lhh_device_conf_set(ctx, 1));

	/* The counter runs while a sensor is on; start it at 0 (AN5296 §6). */
	ST_TRY(c, asm330lhh_timestamp_set(ctx, 1));
	ST_TRY(c, asm330lhh_timestamp_rst(ctx));
	ST_TRY(c,
	    asm330lhh_read_reg(ctx, ASM330LHH_INTERNAL_FREQ_FINE, &val, 1));
	c->freq_fine = (int8_t)val;

	err = fifo_setup(c, s);
	if (err != 0)
		return (err);

	/* Arm first: an edge between the route write and arming is lost. */
	err = hook_arm(c, true);
	if (err != 0)
		return (err);
	route.int2_ctrl.int2_fifo_th = 1;
	ST_TRY(c, asm330lhh_pin_int2_route_set(ctx, &route));

	err = sensors_on(c, s);
	if (err != 0)
		return (err);
	c->cur = *s;
	set_images(c, s);
	c->running = true;
	c->bringups++;
	return (finish(c));
}

int
imu_core_start(struct imu_core *c, const struct imu_config *cfg)
{
	struct imu_core_setup s;
	int err;

	err = resolve(c->part, cfg, &s);
	if (err != 0)
		return (err);
	err = bringup(c, &s, true, false);
	if (err == 0)
		c->next_flags = 0;
	return (err);
}

int
imu_core_reinit(struct imu_core *c)
{
	struct imu_core_setup s;
	int err;

	if (c->cur.odr == NULL)
		return (EINVAL);
	s = c->cur;
	err = bringup(c, &s, true, true);
	if (err == 0)
		c->next_flags = IMU_REC_LOST | IMU_REC_RESTART;
	return (err);
}

int
imu_core_reconfig(struct imu_core *c, const struct imu_config *cfg)
{
	struct imu_core_setup s;
	int err;

	err = resolve(c->part, cfg, &s);
	if (err != 0)
		return (err);
	if (c->cur.odr == NULL)
		return (EINVAL);

	c->running = false;
	/*
	 * Settings that change the data rate or the FIFO are only safe with
	 * both sensors off (AN5296 §3). What is left in the FIFO still
	 * belongs to the old set-up: deliver it first.
	 */
	err = power_down(c, true);
	if (err != 0)
		return (err);
	err = hook_drain(c);
	if (err != 0)
		return (err);
	err = fifo_setup(c, &s);
	if (err != 0)
		return (err);
	err = sensors_on(c, &s);
	if (err != 0)
		return (err);
	c->cur = s;
	set_images(c, &s);
	c->running = true;
	c->next_flags = IMU_REC_CONFIG;
	return (finish(c));
}

int
imu_core_stop(struct imu_core *c)
{
	const stmdev_ctx_t *ctx = &c->st.ctx;
	asm330lhh_pin_int2_route_t route = { { 0 }, { 0 } };
	int first;

	first = 0;
	c->running = false;
	if (asm330lhh_pin_int2_route_set(ctx, &route) != 0)
		keep_first(&first, imu_st_take_err(&c->st));
	keep_first(&first, power_down(c, true));
	if (asm330lhh_fifo_mode_set(ctx, ASM330LHH_BYPASS_MODE) != 0)
		keep_first(&first, imu_st_take_err(&c->st));
	keep_first(&first, hook_arm(c, false));
	if (first != 0)
		imu_log(IMU_LOG_WARN, "shutdown incomplete: errno %d", first);
	return (first);
}

int
imu_core_check(struct imu_core *c, bool *match)
{
	uint8_t ctrl[3], int2;

	if (!c->running)
		return (EINVAL);
	ST_TRY(c,
	    asm330lhh_read_reg(&c->st.ctx, ASM330LHH_CTRL1_XL, ctrl,
		sizeof(ctrl)));
	ST_TRY(c,
	    asm330lhh_read_reg(&c->st.ctx, ASM330LHH_INT2_CTRL, &int2, 1));
	*match = memcmp(ctrl, c->exp_ctrl, sizeof(ctrl)) == 0 &&
	    int2 == c->exp_int2;
	return (0);
}

int
imu_core_time_now(struct imu_core *c, uint32_t *ticks)
{
	ST_TRY(c, asm330lhh_timestamp_raw_get(&c->st.ctx, ticks));
	return (0);
}
