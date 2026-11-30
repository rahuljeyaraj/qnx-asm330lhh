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
 * The timestamp counter runs at 40 kHz and the data rates are the 6667 Hz
 * base rate divided by the ODR coefficient (AN5296 §6), so one sample
 * period is six ticks per unit of the coefficient.
 */
#define TICKS_PER_COEFF 6

/* Bursts per drain while the sensors run (design: drain loop). */
#define DRAIN_ROUNDS 4

/* FIFO_STATUS1 and FIFO_STATUS2, read together. */
#define FIFO_STATUS_LEN 2

/*
 * Self-test (AN5296 §9). The registers are those of Figures 25 and 26:
 * the sensor under test at 52 Hz and +-4 g (accelerometer) or 208 Hz and
 * +-2000 dps (gyroscope), BDU and IF_INC on, DEVICE_CONF set, everything
 * else zero. After the 100 ms the figures wait, one sample is discarded
 * and five are averaged, once with the self-test off and once with it on.
 */
#define ST_CTRL1_XL_RUN	  0x38
#define ST_CTRL2_G_RUN	  0x5c
#define ST_CTRL3_C	  0x44
#define ST_CTRL9_XL	  0x02
#define ST_SETTLE_US	  100000
#define ST_SAMPLES	  5
#define ST_POLL_US	  1000
#define ST_POLL_MAX	  100
#define ST_ACCEL_FS_G	  4
#define ST_GYRO_FS_DPS	  2000
#define ST_CTRL4_FIRST	  ASM330LHH_CTRL4_C
#define ST_CTRL4_TO_CTRL8 5 /* CTRL4_C, CTRL5_C, CTRL6_C, CTRL7_G, CTRL8_XL */

/*
 * Limits of the change in the output with self-test on (ASM330LHH
 * datasheet, Table 3): 40 to 1700 mg for the accelerometer at any full
 * scale; 150 to 700 dps for the gyroscope at +-2000 dps.
 */
#define ST_ACCEL_MIN_UG	 40000
#define ST_ACCEL_MAX_UG	 1700000
#define ST_GYRO_MIN_MDPS 150000
#define ST_GYRO_MAX_MDPS 700000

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
	c->burst = IMU_BURST_DEFAULT;
	imu_fifo_init(&c->fifo);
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
			/*
			 * The caller logs a sensor that does not answer once
			 * per outage, not on every retry.
			 */
			imu_log(IMU_LOG_DEBUG,
			    "no answer to WHO_AM_I: errno %d", err);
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
	c->on_ticks = ticks;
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

/* Hands the collected records to the records hook. */
static void
deliver(struct imu_core *c)
{
	if (c->nrecs > 0 && c->hooks.records != NULL)
		c->hooks.records(c->hooks.arg, c->recs, c->nrecs);
	c->nrecs = 0;
}

/* Room for the records of one decoder call. */
static struct imu_record *
rec_room(struct imu_core *c)
{
	if (c->nrecs + IMU_FIFO_OUT_MAX > IMU_CORE_RECS)
		deliver(c);
	return (&c->recs[c->nrecs]);
}

/* Hands on the words the decoder still holds, with estimated times. */
static void
fifo_flush(struct imu_core *c)
{
	c->nrecs += imu_fifo_flush(&c->fifo, rec_room(c));
	deliver(c);
}

/*
 * Tells the decoder about the run that has just started. restart says
 * whether the bring-up reset the timestamp counter. Words still held from
 * the last run are handed on first, timed by the last run's set-up.
 */
static void
fifo_begin(struct imu_core *c, bool restart)
{
	struct imu_fifo_setup fs;

	fifo_flush(c);
	memset(&fs, 0, sizeof(fs));
	fs.accel_ug_per_lsb = c->cur.accel_fs->per_lsb;
	fs.gyro_udps_per_lsb = c->cur.gyro_fs->per_lsb;
	/* Both sensors are batched at the data rate: one slot per sample. */
	fs.slot_ticks = TICKS_PER_COEFF * c->cur.odr->coeff;
	fs.freq_fine = c->freq_fine;
	fs.on_ticks = c->on_ticks;
	fs.xl_settle_end = c->xl_settle_end;
	fs.g_settle_end = c->g_settle_end;
	fs.on_host_ns = c->on_host_ns;
	fs.restart = restart;
	fs.flags = c->next_flags;
	imu_fifo_setup(&c->fifo, &fs);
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
 * flags are the IMU_REC_* flags of the first record afterwards.
 */
static int
bringup(struct imu_core *c, const struct imu_core_setup *s, bool probe_first,
    bool retry, uint8_t flags)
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

	/*
	 * The counter runs while a sensor is on (AN5296 §6). The SW_RESET
	 * above has set it to 0. On the chip that reset is what clears it:
	 * the AA key in TIMESTAMP2 did nothing while both sensors were off.
	 */
	ST_TRY(c, asm330lhh_timestamp_set(ctx, 1));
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
	c->next_flags = flags;
	/* The timestamp reset above restarted the counter. */
	fifo_begin(c, true);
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
	return (bringup(c, &s, true, false, 0));
}

int
imu_core_reinit(struct imu_core *c)
{
	struct imu_core_setup s;

	if (c->cur.odr == NULL)
		return (EINVAL);
	s = c->cur;
	return (bringup(c, &s, true, true, IMU_REC_LOST | IMU_REC_RESTART));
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
	/* The counter was frozen with both sensors off, not reset. */
	fifo_begin(c, false);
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
imu_core_wtm(struct imu_core *c, bool *set)
{
	asm330lhh_fifo_status2_t status;

	if (!c->running)
		return (EINVAL);
	ST_TRY(c, asm330lhh_fifo_status_get(&c->st.ctx, &status));
	*set = status.fifo_wtm_ia != 0;
	return (0);
}

void
imu_core_mark_lost(struct imu_core *c)
{
	c->nrecs += imu_fifo_lost(&c->fifo, rec_room(c));
	deliver(c);
}

int
imu_core_time_now(struct imu_core *c, uint32_t *ticks)
{
	ST_TRY(c, asm330lhh_timestamp_raw_get(&c->st.ctx, ticks));
	return (0);
}

int
imu_core_set_burst(struct imu_core *c, uint32_t words)
{
	if (words < 1 || words > IMU_BURST_MAX)
		return (EINVAL);
	c->burst = words;
	return (0);
}

/*
 * Reads k words in one transfer and decodes them. A read of the FIFO
 * output registers runs from 7Eh back to 78h, so many words come in one
 * read (AN5296 §4.7.1); each word read leaves the FIFO.
 */
static int
read_words(struct imu_core *c, uint32_t k)
{
	uint32_t i;

	ST_TRY(c,
	    asm330lhh_read_reg(&c->st.ctx, ASM330LHH_FIFO_DATA_OUT_TAG, c->buf,
		(uint16_t)(k * IMU_FIFO_WORD_LEN)));
	c->stats.bursts++;
	c->stats.words += k;
	for (i = 0; i < k; i++)
		c->nrecs += imu_fifo_word(&c->fifo,
		    &c->buf[i * IMU_FIFO_WORD_LEN], rec_room(c));
	return (0);
}

int
imu_core_drain(struct imu_core *c, bool *more)
{
	uint8_t status[FIFO_STATUS_LEN];
	asm330lhh_fifo_status2_t s2;
	uint32_t n, k, round, rounds;
	int err;

	*more = false;
	if (c->cur.odr == NULL)
		return (EINVAL);
	c->stats.drains++;
	imu_fifo_now(&c->fifo, c->st.ops->now_ns(c->st.arg));
	/* With the sensors off the FIFO only empties: read it all. */
	rounds = c->running ? DRAIN_ROUNDS : IMU_BURST_MAX + 1;
	err = 0;
	for (round = 0; round < rounds; round++) {
		/*
		 * DIFF_FIFO is the number of unread words. Reading
		 * FIFO_STATUS2 clears FIFO_OVR_LATCHED and reading a word
		 * clears FIFO_OVR_IA, so one overrun is seen once (AN5296
		 * §7.2.8).
		 */
		if (asm330lhh_read_reg(&c->st.ctx, ASM330LHH_FIFO_STATUS1,
			status, sizeof(status)) != 0) {
			err = imu_st_take_err(&c->st);
			break;
		}
		memcpy(&s2, &status[1], 1);
		n = status[0] | (uint32_t)s2.diff_fifo << 8;
		if (s2.over_run_latched != 0 || s2.fifo_ovr_ia != 0) {
			c->stats.overruns++;
			c->nrecs += imu_fifo_lost(&c->fifo, rec_room(c));
		}
		k = n < c->burst ? n : c->burst;
		if (k > 0) {
			err = read_words(c, k);
			if (err != 0)
				break;
		}
		/*
		 * Done when the status showed the line low and this read took
		 * every word it counted. Reading on below the watermark keeps
		 * the backlog short however small the bursts are. The FIFO
		 * held whole slots, so a held word's slot gets no timestamp
		 * word any more.
		 */
		if (k < n || s2.fifo_wtm_ia != 0)
			continue;
		fifo_flush(c);
		deliver(c);
		return (0);
	}
	deliver(c);
	if (err == 0)
		*more = true;
	return (err);
}

/*
 * Self-test (design section 7).
 */

/*
 * Takes the FIFO out of use: bypass mode, nothing batched. The self-test
 * runs the accelerometer at 52 Hz, and a batch rate above the data rate
 * is not allowed (AN5296 §7.4); the figures of AN5296 §9 assume the reset
 * values of the FIFO registers. The bring-up that follows sets the FIFO
 * up again.
 */
static int
fifo_off(struct imu_core *c)
{
	int err;

	err = write_u8(c, ASM330LHH_FIFO_CTRL3, 0);
	if (err != 0)
		return (err);
	return (write_u8(c, ASM330LHH_FIFO_CTRL4, 0));
}

/* Waits until STATUS_REG shows a new sample: XLDA, or GDA for the gyro. */
static int
st_wait_sample(struct imu_core *c, bool gyro)
{
	asm330lhh_status_reg_t status;
	int i;

	for (i = 0; i < ST_POLL_MAX; i++) {
		ST_TRY(c, asm330lhh_status_reg_get(&c->st.ctx, &status));
		if ((gyro ? status.gda : status.xlda) != 0)
			return (0);
		delay_us(c, ST_POLL_US);
	}
	return (ETIMEDOUT);
}

/* Waits for a sample and reads it. Reading clears the data-ready bit. */
static int
st_read_sample(struct imu_core *c, bool gyro, int16_t raw[3])
{
	int err;

	err = st_wait_sample(c, gyro);
	if (err != 0)
		return (err);
	if (gyro)
		ST_TRY(c, asm330lhh_angular_rate_raw_get(&c->st.ctx, raw));
	else
		ST_TRY(c, asm330lhh_acceleration_raw_get(&c->st.ctx, raw));
	return (0);
}

/* Discards one sample, then adds up ST_SAMPLES more, axis by axis. */
static int
st_sum_samples(struct imu_core *c, bool gyro, int32_t sum[3])
{
	int16_t raw[3];
	int err, i, k;

	err = st_read_sample(c, gyro, raw);
	if (err != 0)
		return (err);
	for (k = 0; k < 3; k++)
		sum[k] = 0;
	for (i = 0; i < ST_SAMPLES; i++) {
		err = st_read_sample(c, gyro, raw);
		if (err != 0)
			return (err);
		for (k = 0; k < 3; k++)
			sum[k] += raw[k];
	}
	return (0);
}

/*
 * Sets the registers of Figure 25 or 26 and turns the sensor under test
 * on. The figures list the sensor registers first; here the sensor goes on
 * last, after DEVICE_CONF is set, which the chip requires (ASM330LHH
 * datasheet, CTRL9_XL).
 */
static int
st_prepare(struct imu_core *c, bool gyro)
{
	uint8_t zeros[ST_CTRL4_TO_CTRL8] = { 0 };
	int err;

	err = write_u8(c, ASM330LHH_CTRL9_XL, ST_CTRL9_XL);
	if (err == 0)
		err = write_u8(c, ASM330LHH_CTRL3_C, ST_CTRL3_C);
	if (err == 0)
		ST_TRY(c,
		    asm330lhh_write_reg(&c->st.ctx, ST_CTRL4_FIRST, zeros,
			sizeof(zeros)));
	if (err == 0)
		err = write_u8(c, ASM330LHH_CTRL10_C, 0);
	if (err == 0)
		err = write_u8(c, gyro ? ASM330LHH_CTRL1_XL : ASM330LHH_CTRL2_G,
		    0);
	if (err == 0)
		err = write_u8(c, gyro ? ASM330LHH_CTRL2_G : ASM330LHH_CTRL1_XL,
		    gyro ? ST_CTRL2_G_RUN : ST_CTRL1_XL_RUN);
	return (err);
}

/* Sets the self-test of one sensor to positive or off. */
static int
st_set(struct imu_core *c, bool gyro, bool on)
{
	if (gyro)
		ST_TRY(c,
		    asm330lhh_gy_self_test_set(&c->st.ctx,
			on ? ASM330LHH_GY_ST_POSITIVE :
			     ASM330LHH_GY_ST_DISABLE));
	else
		ST_TRY(c,
		    asm330lhh_xl_self_test_set(&c->st.ctx,
			on ? ASM330LHH_XL_ST_POSITIVE :
			     ASM330LHH_XL_ST_DISABLE));
	return (0);
}

/*
 * Measures one sensor: the sum of five samples with self-test off and
 * with it on (positive sign). Always tries to switch the self-test and
 * the sensor off again, and returns the first error.
 */
static int
st_measure(struct imu_core *c, bool gyro, int32_t off[3], int32_t on[3])
{
	int err, err2;

	err = st_prepare(c, gyro);
	if (err == 0) {
		delay_us(c, ST_SETTLE_US);
		err = st_sum_samples(c, gyro, off);
	}
	if (err == 0)
		err = st_set(c, gyro, true);
	if (err == 0) {
		delay_us(c, ST_SETTLE_US);
		err = st_sum_samples(c, gyro, on);
	}
	err2 = st_set(c, gyro, false);
	if (err == 0)
		err = err2;
	err2 = write_u8(c, gyro ? ASM330LHH_CTRL2_G : ASM330LHH_CTRL1_XL, 0);
	if (err == 0)
		err = err2;
	return (err);
}

/*
 * Turns the sums into the change per axis, in micro-g or milli-dps, and
 * checks it against the limits. per_lsb is the sensitivity in micro-g or
 * micro-dps per LSB; the sums cover ST_SAMPLES samples; the gyroscope's
 * micro-dps are rounded to milli-dps.
 */
static void
st_grade(bool gyro, uint32_t per_lsb, const int32_t off[3], const int32_t on[3],
    struct imu_selftest_sensor *out)
{
	int64_t d, div, lo, hi;
	int k;

	div = ST_SAMPLES * (gyro ? 1000 : 1);
	lo = gyro ? ST_GYRO_MIN_MDPS : ST_ACCEL_MIN_UG;
	hi = gyro ? ST_GYRO_MAX_MDPS : ST_ACCEL_MAX_UG;
	out->result = IMU_SELFTEST_PASS;
	for (k = 0; k < 3; k++) {
		d = on[k] - off[k];
		if (d < 0)
			d = -d;
		d = (d * per_lsb + div / 2) / div;
		out->delta[k] = (int32_t)d;
		if (d < lo || d > hi)
			out->result = IMU_SELFTEST_FAIL;
	}
}

/* Runs the test of one sensor and stores its result. */
static int
st_one(struct imu_core *c, bool gyro, struct imu_selftest_sensor *out)
{
	const struct imu_fs *fs;
	int32_t off[3], on[3];
	int err;

	memset(out, 0, sizeof(*out));
	err = gyro ? imu_part_gyro_fs(c->part, ST_GYRO_FS_DPS, &fs) :
		     imu_part_accel_fs(c->part, ST_ACCEL_FS_G, &fs);
	if (err == 0)
		err = st_measure(c, gyro, off, on);
	if (err != 0) {
		out->result = IMU_SELFTEST_ERROR;
		out->error = err;
		return (err);
	}
	st_grade(gyro, fs->per_lsb, off, on, out);
	return (0);
}

int
imu_core_selftest(struct imu_core *c, struct imu_selftest *res)
{
	struct imu_core_setup s;
	int err, first;

	if (c->cur.odr == NULL)
		return (EINVAL);
	s = c->cur;
	memset(res, 0, sizeof(*res));
	res->size = sizeof(*res);
	first = 0;
	c->running = false;

	/*
	 * Stop streaming and deliver what is in the FIFO, as a reconfig,
	 * then take the FIFO out of use.
	 */
	err = power_down(c, true);
	if (err == 0)
		err = hook_drain(c);
	if (err == 0)
		err = fifo_off(c);
	if (err != 0) {
		res->gyro.result = res->accel.result = IMU_SELFTEST_ERROR;
		res->gyro.error = res->accel.error = err;
		first = err;
	} else {
		keep_first(&first, st_one(c, true, &res->gyro));
		keep_first(&first, st_one(c, false, &res->accel));
	}

	/*
	 * The tests changed most control registers. A reset and the whole
	 * bring-up put the chip back (AN5296 §5.6).
	 */
	err = bringup(c, &s, false, false, IMU_REC_CONFIG | IMU_REC_LOST);
	keep_first(&first, err);
	return (first);
}
