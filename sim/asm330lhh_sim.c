/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Simulated ASM330LHH. Every rule here comes from the ASM330LHH datasheet
 * (DS) or AN5296, cited by register or section; see asm330lhh_sim.h for
 * what the model covers and the choices it makes where they are silent.
 */

#include <errno.h>
#include <string.h>

#include "asm330lhh_sim.h"

/* Register bits (DS register descriptions). */
#define FIFO_CTRL2_WTM8	       0x01
#define FIFO_CTRL2_ODRCHG_EN   0x10
#define FIFO_CTRL2_STOP_ON_WTM 0x80
#define FIFO_CTRL4_MODE	       0x07
#define INT2_FIFO_TH	       0x08
#define INT2_FIFO_OVR	       0x10
#define INT2_FIFO_FULL	       0x20
#define CTRL3_SW_RESET	       0x01
#define CTRL3_IF_INC	       0x04
#define CTRL3_PP_OD	       0x10
#define CTRL3_H_LACTIVE	       0x20
#define CTRL3_BOOT	       0x80
#define CTRL4_I2C_DISABLE      0x04
#define CTRL4_INT2_ON_INT1     0x20
#define CTRL9_DEVICE_CONF      0x02
#define CTRL10_TIMESTAMP_EN    0x20
#define STATUS_XLDA	       0x01
#define STATUS_GDA	       0x02
#define STATUS_TDA	       0x04
#define FIFO_STATUS2_OVR_LATCH 0x08
#define FIFO_STATUS2_FULL_IA   0x20
#define FIFO_STATUS2_OVR_IA    0x40
#define FIFO_STATUS2_WTM_IA    0x80
#define MD1_CFG_FIXED	       0x4b

/* FIFO_MODE values (DS FIFO_CTRL4). */
#define MODE_BYPASS 0
#define MODE_FIFO   1
#define MODE_CONT   6

/* Writing this to TIMESTAMP2 clears the counter (AN5296 §6). */
#define TS_RESET_KEY 0xaa

/*
 * Rates. ODR and BDR codes 1..10 are 12.5..6667 Hz with ODR coefficients
 * 512..1 (DS Table 118); gyroscope BDR code 11 is 6.5 Hz (DS FIFO_CTRL3).
 */
#define ODR_CODE_MAX	10
#define BDR_XL_CODE_MAX 10
#define BDR_GY_CODE_MAX 11
#define BDR_GY_6HZ5	11
#define TEMP_OUT_COEFF	128 /* 52 Hz, DS Table 4 TODR */
#define TICKS_PER_COEFF 6   /* see the header: 40000 Hz / (40000/6 Hz) */
#define FULL_LEVEL	(SIM_FIFO_WORDS - 1)

/*
 * One tick is 25 us / (1 + 0.0015 * FREQ_FINE) (DS TIMESTAMP0..3,
 * INTERNAL_FREQ_FINE). In integers: ticks = us * (10^6 + 1500 * f) /
 * (25 * 10^6). Long advances go in steps small enough not to overflow.
 */
#define FINE_ONE    1000000
#define FINE_STEP   1500
#define TICK_SCALE  (25ULL * FINE_ONE)
#define MAX_STEP_US 1000000000ULL

/* The registers of DS Table 18; every other address is reserved. */
static const struct {
	uint8_t first;
	uint8_t last;
	bool rw;
} reg_map[] = {
	{ 0x02, 0x02, true },  /* PIN_CTRL */
	{ 0x07, 0x0e, true },  /* FIFO_CTRL1 .. INT2_CTRL */
	{ 0x0f, 0x0f, false }, /* WHO_AM_I */
	{ 0x10, 0x19, true },  /* CTRL1_XL .. CTRL10_C */
	{ 0x1a, 0x1b, false }, /* ALL_INT_SRC, WAKE_UP_SRC */
	{ 0x1d, 0x1e, false }, /* D6D_SRC, STATUS_REG */
	{ 0x20, 0x2d, false }, /* OUT_TEMP_L .. OUTZ_H_A */
	{ 0x3a, 0x3b, false }, /* FIFO_STATUS1, FIFO_STATUS2 */
	{ 0x40, 0x43, false }, /* TIMESTAMP0 .. TIMESTAMP3 */
	{ 0x56, 0x56, true },  /* INT_CFG0 */
	{ 0x58, 0x59, true },  /* INT_CFG1, THS_6D */
	{ 0x5b, 0x5f, true },  /* WAKE_UP_THS .. MD2_CFG */
	{ 0x63, 0x63, false }, /* INTERNAL_FREQ_FINE */
	{ 0x73, 0x75, true },  /* X_OFS_USR .. Z_OFS_USR */
	{ 0x78, 0x7e, false }, /* FIFO_DATA_OUT_TAG .. FIFO_DATA_OUT_Z_H */
};

#define NMAP (sizeof(reg_map) / sizeof(reg_map[0]))

/*
 * Bits the DS register descriptions fix: "must be set to 0" (zero) and,
 * in PIN_CTRL, "must be set to 1" (one).
 */
static const struct {
	uint8_t reg;
	uint8_t zero;
	uint8_t one;
} fixed_bits[] = {
	{ SIM_REG_PIN_CTRL, 0x80, 0x3f },
	{ SIM_REG_FIFO_CTRL2, 0x6e, 0 },
	{ SIM_REG_FIFO_CTRL4, 0x08, 0 },
	{ SIM_REG_COUNTER_BDR_REG1, 0x1c, 0 },
	{ SIM_REG_INT2_CTRL, 0x80, 0 },
	{ SIM_REG_CTRL1_XL, 0x01, 0 },
	{ SIM_REG_CTRL3_C, 0x02, 0 },
	{ SIM_REG_CTRL4_C, 0x91, 0 },
	{ SIM_REG_CTRL5_C, 0x90, 0 },
	{ SIM_REG_CTRL6_C, 0x10, 0 },
	{ SIM_REG_CTRL7_G, 0x8d, 0 },
	{ SIM_REG_CTRL8_XL, 0x02, 0 },
	{ SIM_REG_CTRL9_XL, 0x01, 0 },
	{ SIM_REG_CTRL10_C, 0xdf, 0 },
	{ SIM_REG_INT_CFG0, 0x8e, 0 },
	{ SIM_REG_INT_CFG1, 0x1f, 0 },
	{ SIM_REG_THS_6D, 0x1f, 0 },
	{ SIM_REG_WAKE_UP_THS, 0x80, 0 },
	{ SIM_REG_MD1_CFG, MD1_CFG_FIXED, 0 },
	{ SIM_REG_MD2_CFG, 0x4a, 0 },
};

#define NFIXED (sizeof(fixed_bits) / sizeof(fixed_bits[0]))

enum reg_kind { REG_RESERVED, REG_RW, REG_RO };

static enum reg_kind
reg_kind(uint8_t a)
{
	size_t i;

	for (i = 0; i < NMAP; i++)
		if (a >= reg_map[i].first && a <= reg_map[i].last)
			return (reg_map[i].rw ? REG_RW : REG_RO);
	return (REG_RESERVED);
}

/* Reset values (DS Table 18); every other register resets to 0. */
static uint8_t
reset_value(uint8_t a)
{
	switch (a) {
	case SIM_REG_PIN_CTRL:
		return (0x3f);
	case SIM_REG_WHO_AM_I:
		return (SIM_WHO_AM_I);
	case SIM_REG_CTRL3_C:
		return (CTRL3_IF_INC);
	case SIM_REG_CTRL9_XL:
		return (0xe0); /* DEN_X, DEN_Y, DEN_Z */
	default:
		return (0);
	}
}

static void
violation(struct asm330lhh_sim *s, const char *what)
{
	s->cnt.rule_violations++;
	s->rule = what;
}

static uint32_t
coeff(unsigned int code)
{
	if (code == BDR_GY_6HZ5)
		return (1024);
	return (1u << (ODR_CODE_MAX - code));
}

static uint64_t
period(uint32_t c)
{
	return ((uint64_t)c * TICKS_PER_COEFF);
}

/* ODR codes; a code that is not allowed counts as power-down. */
static unsigned int
odr_xl(const struct asm330lhh_sim *s)
{
	unsigned int c = s->reg[SIM_REG_CTRL1_XL] >> 4;

	return (c <= ODR_CODE_MAX ? c : 0);
}

static unsigned int
odr_g(const struct asm330lhh_sim *s)
{
	unsigned int c = s->reg[SIM_REG_CTRL2_G] >> 4;

	return (c <= ODR_CODE_MAX ? c : 0);
}

static unsigned int
bdr_xl(const struct asm330lhh_sim *s)
{
	unsigned int c = s->reg[SIM_REG_FIFO_CTRL3] & 0x0f;

	return (c <= BDR_XL_CODE_MAX ? c : 0);
}

static unsigned int
bdr_g(const struct asm330lhh_sim *s)
{
	unsigned int c = s->reg[SIM_REG_FIFO_CTRL3] >> 4;

	return (c <= BDR_GY_CODE_MAX ? c : 0);
}

/* The FIFO mode in effect; modes the model does not run act as bypass. */
static unsigned int
fifo_mode(const struct asm330lhh_sim *s)
{
	unsigned int m = s->reg[SIM_REG_FIFO_CTRL4] & FIFO_CTRL4_MODE;

	return (m == MODE_FIFO || m == MODE_CONT ? m : MODE_BYPASS);
}

/* ODR_T_BATCH 1.6, 12.5, 52 Hz as ODR coefficients; 0 = not batched. */
static uint32_t
temp_batch_coeff(const struct asm330lhh_sim *s)
{
	static const uint32_t c[4] = { 0, 4096, 512, 128 };

	return (c[(s->reg[SIM_REG_FIFO_CTRL4] >> 4) & 3]);
}

/* DEC_TS_BATCH: slots per timestamp word; 0 = not batched (AN5296 §7.5). */
static uint32_t
ts_decimation(const struct asm330lhh_sim *s)
{
	static const uint32_t d[4] = { 0, 1, 8, 32 };

	return (d[s->reg[SIM_REG_FIFO_CTRL4] >> 6]);
}

static uint32_t
watermark(const struct asm330lhh_sim *s)
{
	return (s->reg[SIM_REG_FIFO_CTRL1] |
	    (uint32_t)(s->reg[SIM_REG_FIFO_CTRL2] & FIFO_CTRL2_WTM8) << 8);
}

/* A watermark of 0 never set the flag on the chip (seen in M9). */
static bool
wtm_ia(const struct asm330lhh_sim *s)
{
	return (fifo_mode(s) != MODE_BYPASS && watermark(s) != 0 &&
	    s->count >= watermark(s));
}

static bool
full_ia(const struct asm330lhh_sim *s)
{
	return (fifo_mode(s) != MODE_BYPASS && s->count >= FULL_LEVEL);
}

/* The counter runs while enabled and either sensor is on (AN5296 §6). */
static bool
ts_running(const struct asm330lhh_sim *s)
{
	return ((s->reg[SIM_REG_CTRL10_C] & CTRL10_TIMESTAMP_EN) != 0 &&
	    (odr_xl(s) != 0 || odr_g(s) != 0));
}

static int64_t
div_round(int64_t n, int64_t d)
{
	return (n >= 0 ? (n + d / 2) / d : -((-n + d / 2) / d));
}

static int16_t
clamp16(int64_t v)
{
	if (v > INT16_MAX)
		return (INT16_MAX);
	if (v < INT16_MIN)
		return (INT16_MIN);
	return ((int16_t)v);
}

/* Accelerometer sensitivity for FS_XL (DS Table 3, CTRL1_XL). */
static uint32_t
xl_ug_per_lsb(const struct asm330lhh_sim *s)
{
	static const uint32_t ug[4] = { 61, 488, 122, 244 };

	return (ug[(s->reg[SIM_REG_CTRL1_XL] >> 2) & 3]);
}

/*
 * Gyroscope sensitivity (DS Table 3, CTRL2_G): FS_4000 overrides FS_125,
 * which overrides FS[1:0]_G.
 */
static uint32_t
g_udps_per_lsb(const struct asm330lhh_sim *s)
{
	static const uint32_t udps[4] = { 8750, 17500, 35000, 70000 };
	uint8_t fs = s->reg[SIM_REG_CTRL2_G] & 0x0f;

	if (fs & 0x01)
		return (140000);
	if (fs & 0x02)
		return (4375);
	return (udps[fs >> 2]);
}

/* Self-test sign from ST_XL (DS CTRL5_C): 01 positive, 10 negative. */
static int
xl_st_sign(const struct asm330lhh_sim *s)
{
	switch (s->reg[SIM_REG_CTRL5_C] & 3) {
	case 1:
		return (1);
	case 2:
		return (-1);
	default:
		return (0);
	}
}

/* Self-test sign from ST_G (DS CTRL5_C): 01 positive, 11 negative. */
static int
g_st_sign(const struct asm330lhh_sim *s)
{
	switch ((s->reg[SIM_REG_CTRL5_C] >> 2) & 3) {
	case 1:
		return (1);
	case 3:
		return (-1);
	default:
		return (0);
	}
}

static void
sample_xl(struct asm330lhh_sim *s, uint64_t t)
{
	int64_t v;
	int i;

	for (i = 0; i < 3; i++) {
		v = (int64_t)s->accel_ug[i] +
		    (int64_t)xl_st_sign(s) * s->st_accel_ug;
		s->xl_raw[i] = t - s->xl_on_osc < SIM_XL_SETTLE_TICKS ?
		    SIM_SETTLING_RAW :
		    clamp16(div_round(v, xl_ug_per_lsb(s)));
	}
	s->status |= STATUS_XLDA;
}

static void
sample_g(struct asm330lhh_sim *s, uint64_t t)
{
	int64_t v;
	int i;

	for (i = 0; i < 3; i++) {
		v = ((int64_t)s->gyro_mdps[i] +
			(int64_t)g_st_sign(s) * s->st_gyro_mdps) *
		    1000;
		s->g_raw[i] = t - s->g_on_osc < SIM_G_SETTLE_TICKS ?
		    SIM_SETTLING_RAW :
		    clamp16(div_round(v, g_udps_per_lsb(s)));
	}
	s->status |= STATUS_GDA;
}

/*
 * 256 LSB per degree C, 0 LSB at 25 degrees C (DS Table 4 notes). Right
 * after turn-on the output is not good yet; on the chip the first
 * temperature word read about 3 degrees C low (seen in M9).
 */
static void
sample_temp(struct asm330lhh_sim *s, uint64_t t)
{
	s->t_raw = t - s->xl_on_osc < SIM_XL_SETTLE_TICKS ?
	    SIM_SETTLING_RAW :
	    clamp16(div_round(((int64_t)s->temp_mc - 25000) * 256, 1000));
	s->status |= STATUS_TDA;
}

static void
put_le16(uint8_t *p, int16_t v)
{
	p[0] = (uint8_t)((uint16_t)v & 0xff);
	p[1] = (uint8_t)((uint16_t)v >> 8);
}

/* The tag byte is good when its number of 1 bits is even (AN5296 §7.2.9). */
static uint8_t
tag_byte(unsigned int sensor, unsigned int cnt)
{
	uint8_t tag, v;
	unsigned int ones;

	tag = (uint8_t)(sensor << 3 | (cnt & 3) << 1);
	ones = 0;
	for (v = tag; v != 0; v >>= 1)
		ones += v & 1;
	return (tag | (ones & 1));
}

static void
fifo_clear(struct asm330lhh_sim *s)
{
	s->head = 0;
	s->count = 0;
	s->ovr_ia = false;
}

/*
 * Writes one word. A full FIFO stops in FIFO mode; in continuous mode the
 * oldest word is overwritten and both overrun flags are set (AN5296
 * §7.2.8, §7.6).
 */
static void
fifo_push(struct asm330lhh_sim *s, unsigned int sensor, const uint8_t *data)
{
	uint8_t *w;

	if (s->count == SIM_FIFO_WORDS) {
		if (fifo_mode(s) == MODE_FIFO) {
			s->cnt.words_dropped++;
			return;
		}
		s->head = (s->head + 1) % SIM_FIFO_WORDS;
		s->count--;
		s->ovr_ia = true;
		s->ovr_latched = true;
		s->cnt.words_lost++;
	}
	w = s->fifo[(s->head + s->count) % SIM_FIFO_WORDS];
	w[0] = tag_byte(sensor, s->slot);
	if (s->bad_parity) {
		w[0] ^= 1;
		s->bad_parity = false;
	}
	memcpy(w + 1, data, SIM_WORD_LEN - 1);
	s->count++;
	s->cnt.words_in++;
}

/*
 * Reading the last output byte removes the word (AN5296 §7.6.7). The
 * output registers keep showing it: on the chip, reads of an empty FIFO
 * gave the last word again (seen in M9).
 */
static void
fifo_pop(struct asm330lhh_sim *s)
{
	if (s->count == 0)
		return;
	memcpy(s->fifo_out, s->fifo[s->head], SIM_WORD_LEN);
	s->head = (s->head + 1) % SIM_FIFO_WORDS;
	s->count--;
	s->ovr_ia = false;
	s->cnt.words_out++;
}

static void
push_xyz(struct asm330lhh_sim *s, unsigned int sensor, const int16_t *raw)
{
	uint8_t d[SIM_WORD_LEN - 1];
	int i;

	for (i = 0; i < 3; i++)
		put_le16(d + 2 * i, raw[i]);
	fifo_push(s, sensor, d);
}

/* Temperature in X_L/X_H, the rest 0 (AN5296 Table 43). */
static void
push_temp(struct asm330lhh_sim *s)
{
	uint8_t d[SIM_WORD_LEN - 1] = { 0 };

	put_le16(d, s->t_raw);
	fifo_push(s, SIM_TAG_TEMP, d);
}

/*
 * The counter in X_L..Y_H, LSB first, Z_L 0, Z_H the BDR fields as in
 * FIFO_CTRL3 (AN5296 Table 44).
 */
static void
push_ts(struct asm330lhh_sim *s)
{
	uint8_t d[SIM_WORD_LEN - 1];
	int i;

	for (i = 0; i < 4; i++)
		d[i] = (uint8_t)(s->ts >> (8 * i));
	d[4] = 0;
	d[5] = s->reg[SIM_REG_FIFO_CTRL3];
	fifo_push(s, SIM_TAG_TS, d);
}

/*
 * One FIFO step at tick t. Accelerometer and gyroscope are the main
 * sensors: the fastest batched one sets the time slots and TAG_CNT steps
 * once per slot. Temperature and timestamp words only ever come with a
 * slot (AN5296 §7.4, §7.5). Seen on the chip (M9): a slot holds the
 * timestamp, temperature, gyroscope and accelerometer words in that
 * order, and the first slot after the FIFO starts has a temperature word
 * whatever the temperature batch rate.
 */
static void
fifo_step(struct asm330lhh_sim *s, uint64_t t, bool xl, bool g)
{
	uint32_t cx, cg, cs, tb, dec;
	bool ts;

	tb = temp_batch_coeff(s);
	if (tb != 0 && (s->slot == 0 || t % period(tb) == 0))
		s->temp_due = true;
	cx = xl && bdr_xl(s) != 0 ? coeff(bdr_xl(s)) : 0;
	cg = g && bdr_g(s) != 0 ? coeff(bdr_g(s)) : 0;
	if (cx == 0 && cg == 0)
		return;
	cs = cx == 0 ? cg : cg == 0 ? cx : cx < cg ? cx : cg;
	if (t % period(cs) != 0)
		return;
	dec = ts_decimation(s);
	ts = (s->reg[SIM_REG_CTRL10_C] & CTRL10_TIMESTAMP_EN) != 0 &&
	    dec != 0 && s->slot % dec == 0;
	if (ts && !s->ts_last)
		push_ts(s);
	if (s->temp_due) {
		push_temp(s);
		s->temp_due = false;
	}
	if (cg != 0 && t % period(cg) == 0)
		push_xyz(s, SIM_TAG_GYRO, s->g_raw);
	if (cx != 0 && t % period(cx) == 0)
		push_xyz(s, SIM_TAG_ACCEL, s->xl_raw);
	if (ts && s->ts_last)
		push_ts(s);
	s->slot++;
}

/* INT2 follows the FIFO flags routed to it in INT2_CTRL (DS INT2_CTRL). */
static void
update_int2(struct asm330lhh_sim *s)
{
	uint8_t r = s->reg[SIM_REG_INT2_CTRL];
	bool level;

	level = ((r & INT2_FIFO_TH) && wtm_ia(s)) ||
	    ((r & INT2_FIFO_OVR) && s->ovr_ia) ||
	    ((r & INT2_FIFO_FULL) && full_ia(s));
	level = level && !s->mute && !s->int_stuck;
	if (level && !s->int2)
		s->cnt.int2_edges++;
	s->int2 = level;
}

/* Everything that happens at tick t. */
static void
events(struct asm330lhh_sim *s, uint64_t t)
{
	bool xl, g;

	xl = odr_xl(s) != 0;
	g = odr_g(s) != 0;
	if (xl && t % period(coeff(odr_xl(s))) == 0)
		sample_xl(s, t);
	if (g && t % period(coeff(odr_g(s))) == 0)
		sample_g(s, t);
	if ((xl || g) && t % period(TEMP_OUT_COEFF) == 0)
		sample_temp(s, t);
	if (fifo_mode(s) != MODE_BYPASS)
		fifo_step(s, t, xl, g);
	update_int2(s);
}

static uint32_t
min_coeff(uint32_t a, uint32_t b)
{
	return (a == 0 || b < a ? b : a);
}

/*
 * The finest grid, in ticks, on which something can happen, or 0. Every
 * coefficient is a power of two, so the finest grid holds all the others.
 */
static uint64_t
event_grid(const struct asm330lhh_sim *s)
{
	uint32_t c;
	bool xl, g;

	if (s->freeze)
		return (0);
	xl = odr_xl(s) != 0;
	g = odr_g(s) != 0;
	if (!xl && !g)
		return (0);
	c = TEMP_OUT_COEFF;
	if (xl)
		c = min_coeff(c, coeff(odr_xl(s)));
	if (g)
		c = min_coeff(c, coeff(odr_g(s)));
	if (fifo_mode(s) != MODE_BYPASS) {
		if (xl && bdr_xl(s) != 0)
			c = min_coeff(c, coeff(bdr_xl(s)));
		if (g && bdr_g(s) != 0)
			c = min_coeff(c, coeff(bdr_g(s)));
	}
	return (period(c));
}

/* Runs the chip for us microseconds, with no timer ending inside. */
static void
run(struct asm330lhh_sim *s, uint64_t us)
{
	uint64_t acc, grid, next, target;
	int8_t fine;

	fine = (int8_t)s->reg[SIM_REG_INTERNAL_FREQ_FINE];
	acc = s->osc_frac + us * (uint64_t)(FINE_ONE + FINE_STEP * fine);
	target = s->osc + acc / TICK_SCALE;
	s->osc_frac = acc % TICK_SCALE;
	while (s->osc < target) {
		grid = event_grid(s);
		next = grid == 0 ? target : (s->osc / grid + 1) * grid;
		if (next > target)
			next = target;
		if (ts_running(s))
			s->ts += (uint32_t)(next - s->osc);
		s->osc = next;
		if (grid != 0 && next % grid == 0)
			events(s, next);
	}
}

static void
end_timers(struct asm330lhh_sim *s)
{
	if (s->powering && s->now_us >= s->power_end_us) {
		s->powering = false;
		s->cnt.boots++;
	}
	if (s->rebooting && s->now_us >= s->reboot_end_us) {
		s->rebooting = false;
		s->reg[SIM_REG_CTRL3_C] &= ~CTRL3_BOOT;
		s->cnt.boots++;
	}
	if (s->resetting && s->now_us >= s->reset_end_us) {
		s->resetting = false;
		s->reg[SIM_REG_CTRL3_C] &= ~CTRL3_SW_RESET;
		s->cnt.sw_resets++;
	}
}

static uint64_t
until(bool active, uint64_t end_us, uint64_t now_us, uint64_t step)
{
	if (active && end_us - now_us < step)
		return (end_us - now_us);
	return (step);
}

void
sim_advance_us(struct asm330lhh_sim *s, uint64_t us)
{
	uint64_t step;

	end_timers(s);
	while (us > 0) {
		step = us < MAX_STEP_US ? us : MAX_STEP_US;
		step = until(s->powering, s->power_end_us, s->now_us, step);
		step = until(s->rebooting, s->reboot_end_us, s->now_us, step);
		step = until(s->resetting, s->reset_end_us, s->now_us, step);
		run(s, step);
		s->now_us += step;
		us -= step;
		end_timers(s);
	}
	update_int2(s);
}

void
sim_delay_us(struct asm330lhh_sim *s, uint32_t us)
{
	sim_advance_us(s, us);
}

uint64_t
sim_now_ns(const struct asm330lhh_sim *s)
{
	return (s->now_us * 1000);
}

static void
reset_regs(struct asm330lhh_sim *s, bool rw_only)
{
	unsigned int a;

	for (a = 0; a < sizeof(s->reg); a++)
		if (!rw_only || reg_kind((uint8_t)a) == REG_RW)
			s->reg[a] = reset_value((uint8_t)a);
}

/*
 * SW_RESET resets PIN_CTRL, FIFO_CTRL1..4, COUNTER_BDR_REG1/2, INT1/2_CTRL,
 * CTRL1_XL..CTRL10_C, FIFO_STATUS1/2, INT_CFG0..MD2_CFG and the user
 * offsets (AN5296 §5.6): every r/w register of DS Table 18, and the FIFO.
 * Seen on the chip (M9): DEVICE_CONF in CTRL9_XL keeps its value, and
 * the timestamp counter goes back to 0.
 */
static void
sw_reset(struct asm330lhh_sim *s)
{
	uint8_t conf;

	conf = s->reg[SIM_REG_CTRL9_XL] & CTRL9_DEVICE_CONF;
	reset_regs(s, true);
	s->reg[SIM_REG_CTRL9_XL] |= conf;
	s->ts = 0;
	fifo_clear(s);
	s->ovr_latched = false;
	s->slot = 0;
	s->temp_due = false;
}

static void
check_int1(struct asm330lhh_sim *s)
{
	if (s->reg[SIM_REG_INT1_CTRL] != 0 ||
	    (s->reg[SIM_REG_MD1_CFG] & ~MD1_CFG_FIXED) != 0 ||
	    (s->reg[SIM_REG_CTRL4_C] & CTRL4_INT2_ON_INT1) != 0)
		violation(s, "INT1 used; only INT2 is wired");
}

static void
check_bdr(struct asm330lhh_sim *s)
{
	if ((odr_xl(s) != 0 && bdr_xl(s) != 0 &&
		coeff(bdr_xl(s)) < coeff(odr_xl(s))) ||
	    (odr_g(s) != 0 && bdr_g(s) != 0 &&
		coeff(bdr_g(s)) < coeff(odr_g(s))))
		violation(s, "batch rate above the output rate (AN5296 §7.4)");
}

static void
sensor_written(struct asm330lhh_sim *s, uint8_t a, uint8_t old)
{
	unsigned int code, was;

	code = s->reg[a] >> 4;
	was = old >> 4;
	if (code > ODR_CODE_MAX)
		violation(s, "ODR value not allowed (DS CTRL1_XL, CTRL2_G)");
	if (code >= 1 && code <= ODR_CODE_MAX &&
	    !(was >= 1 && was <= ODR_CODE_MAX)) {
		if ((s->reg[SIM_REG_CTRL9_XL] & CTRL9_DEVICE_CONF) == 0)
			violation(s,
			    "sensor on with DEVICE_CONF 0 (DS CTRL9_XL)");
		if (a == SIM_REG_CTRL1_XL && odr_g(s) != 0)
			violation(s,
			    "accelerometer on while gyro runs (AN5296 §3)");
		if (a == SIM_REG_CTRL1_XL) {
			s->xl_on_osc = s->osc;
			s->t_raw = SIM_SETTLING_RAW;
		} else {
			s->g_on_osc = s->osc;
		}
	}
	check_bdr(s);
}

/* BOOT and SW_RESET clear themselves when done (DS CTRL3_C). */
static void
ctrl3_written(struct asm330lhh_sim *s, uint8_t v)
{
	if ((v & CTRL3_BOOT) && (v & CTRL3_SW_RESET))
		violation(s, "BOOT and SW_RESET set together (AN5296 §5.6)");
	if ((v & CTRL3_SW_RESET) && (odr_xl(s) != 0 || odr_g(s) != 0))
		violation(s, "SW_RESET with a sensor on (AN5296 §5.6)");
	if (v & (CTRL3_PP_OD | CTRL3_H_LACTIVE))
		violation(s, "INT pins open drain or active low: not modelled");
	if (v & CTRL3_SW_RESET) {
		sw_reset(s);
		s->resetting = true;
		s->reset_end_us = s->now_us + SIM_SW_RESET_US;
	}
	if (v & CTRL3_BOOT) {
		s->rebooting = true;
		s->reboot_end_us = s->now_us + SIM_BOOT_US;
	}
	s->reg[SIM_REG_CTRL3_C] &= ~(CTRL3_BOOT | CTRL3_SW_RESET);
	if (s->rebooting)
		s->reg[SIM_REG_CTRL3_C] |= CTRL3_BOOT;
	if (s->resetting)
		s->reg[SIM_REG_CTRL3_C] |= CTRL3_SW_RESET;
}

/* Bypass mode turns the FIFO off and empties it (AN5296 §7.6.1). */
static void
mode_written(struct asm330lhh_sim *s)
{
	unsigned int m = s->reg[SIM_REG_FIFO_CTRL4] & FIFO_CTRL4_MODE;

	if (m == 2 || m == 5)
		violation(s, "FIFO mode not allowed (DS FIFO_CTRL4)");
	else if (m != MODE_BYPASS && m != MODE_FIFO && m != MODE_CONT)
		violation(s, "FIFO trigger modes are not modelled");
	if (fifo_mode(s) == MODE_BYPASS) {
		fifo_clear(s);
		s->slot = 0;
		s->temp_due = false;
	}
}

static void
write_byte(struct asm330lhh_sim *s, uint8_t a, uint8_t v)
{
	uint8_t old;
	size_t i;

	switch (reg_kind(a)) {
	case REG_RESERVED:
		s->cnt.bad_access++;
		return;
	case REG_RO:
		/*
		 * The reset key works only while a sensor runs; with both
		 * off the chip ignored it (seen in M9).
		 */
		if (a == SIM_REG_TIMESTAMP2 && v == TS_RESET_KEY) {
			if (odr_xl(s) != 0 || odr_g(s) != 0)
				s->ts = 0;
		} else {
			s->cnt.bad_access++;
		}
		return;
	case REG_RW:
		break;
	}
	for (i = 0; i < NFIXED; i++)
		if (fixed_bits[i].reg == a &&
		    ((v & fixed_bits[i].zero) != 0 ||
			(v & fixed_bits[i].one) != fixed_bits[i].one))
			violation(s, "datasheet fixes this bit's value");
	old = s->reg[a];
	s->reg[a] = v;
	switch (a) {
	case SIM_REG_FIFO_CTRL2:
		if (v & (FIFO_CTRL2_STOP_ON_WTM | FIFO_CTRL2_ODRCHG_EN))
			violation(s,
			    "STOP_ON_WTM and ODRCHG_EN are not modelled");
		break;
	case SIM_REG_FIFO_CTRL3:
		if ((v & 0x0f) > BDR_XL_CODE_MAX || (v >> 4) > BDR_GY_CODE_MAX)
			violation(s, "BDR value not allowed (DS FIFO_CTRL3)");
		check_bdr(s);
		break;
	case SIM_REG_FIFO_CTRL4:
		mode_written(s);
		break;
	case SIM_REG_INT1_CTRL:
	case SIM_REG_MD1_CFG:
		check_int1(s);
		break;
	case SIM_REG_CTRL1_XL:
	case SIM_REG_CTRL2_G:
		sensor_written(s, a, old);
		break;
	case SIM_REG_CTRL3_C:
		ctrl3_written(s, v);
		break;
	case SIM_REG_CTRL4_C:
		if (v & CTRL4_I2C_DISABLE) {
			violation(s, "I2C_disable set (DS CTRL4_C)");
			s->i2c_off = true;
		}
		check_int1(s);
		break;
	case SIM_REG_CTRL5_C:
		if ((v & 3) == 3 || ((v >> 2) & 3) == 2)
			violation(s,
			    "self-test value not allowed (DS CTRL5_C)");
		break;
	default:
		break;
	}
}

static uint8_t
fifo_status2(const struct asm330lhh_sim *s)
{
	uint8_t v;

	v = (uint8_t)((s->count >> 8) & 3);
	if (s->ovr_latched)
		v |= FIFO_STATUS2_OVR_LATCH;
	if (full_ia(s))
		v |= FIFO_STATUS2_FULL_IA;
	if (s->ovr_ia)
		v |= FIFO_STATUS2_OVR_IA;
	if (wtm_ia(s))
		v |= FIFO_STATUS2_WTM_IA;
	return (v);
}

/* A byte of a 16-bit output; reading it clears the data-ready flag. */
static uint8_t
out_byte(struct asm330lhh_sim *s, uint8_t a)
{
	int16_t v;
	unsigned int i;

	if (a < SIM_REG_OUTX_L_G) {
		v = s->t_raw;
		s->status &= ~STATUS_TDA;
	} else if (a < SIM_REG_OUTX_L_A) {
		i = (unsigned int)(a - SIM_REG_OUTX_L_G) / 2;
		v = s->g_raw[i];
		s->status &= ~STATUS_GDA;
	} else {
		i = (unsigned int)(a - SIM_REG_OUTX_L_A) / 2;
		v = s->xl_raw[i];
		s->status &= ~STATUS_XLDA;
	}
	return ((a & 1) == 0 ? (uint8_t)((uint16_t)v & 0xff) :
			       (uint8_t)((uint16_t)v >> 8));
}

static uint8_t
read_byte(struct asm330lhh_sim *s, uint8_t a)
{
	uint8_t v;

	if (a >= SIM_REG_FIFO_DATA_OUT_TAG && a <= SIM_REG_FIFO_DATA_OUT_Z_H) {
		if (s->count == 0)
			return (s->fifo_out[a - SIM_REG_FIFO_DATA_OUT_TAG]);
		v = s->fifo[s->head][a - SIM_REG_FIFO_DATA_OUT_TAG];
		if (a == SIM_REG_FIFO_DATA_OUT_Z_H)
			fifo_pop(s);
		return (v);
	}
	if (a >= SIM_REG_OUT_TEMP_L && a <= SIM_REG_OUTZ_H_A)
		return (out_byte(s, a));
	if (a >= SIM_REG_TIMESTAMP0 && a <= SIM_REG_TIMESTAMP3)
		return ((uint8_t)(s->ts >> (8 * (a - SIM_REG_TIMESTAMP0))));
	switch (a) {
	case SIM_REG_STATUS_REG:
		return (s->status);
	case SIM_REG_FIFO_STATUS1:
		return ((uint8_t)(s->count & 0xff));
	case SIM_REG_FIFO_STATUS2:
		/* Reading it clears FIFO_OVR_LATCHED (AN5296 §7.2.8). */
		v = fifo_status2(s);
		s->ovr_latched = false;
		return (v);
	default:
		break;
	}
	if (reg_kind(a) == REG_RESERVED) {
		s->cnt.bad_access++;
		return (0);
	}
	return (s->reg[a]);
}

/* Counts the transfer; false if the chip does not acknowledge it. */
static bool
answers(struct asm330lhh_sim *s)
{
	s->cnt.xfers++;
	if (s->nack_next > 0) {
		s->nack_next--;
		s->cnt.nacks++;
		return (false);
	}
	if (s->powering || s->mute || s->i2c_off) {
		s->cnt.nacks++;
		return (false);
	}
	return (true);
}

/*
 * While BOOT or SW_RESET runs, the host may only poll CTRL3_C for the bit
 * to clear (AN5296 §5.6).
 */
static void
check_busy(struct asm330lhh_sim *s, bool write, uint8_t reg, size_t len)
{
	if ((s->rebooting || s->resetting) &&
	    (write || reg != SIM_REG_CTRL3_C || len != 1))
		violation(s, "register accessed during BOOT or SW_RESET");
}

/*
 * Reads len bytes from reg on. With IF_INC the address steps after each
 * byte, and from FIFO_DATA_OUT_Z_H back to FIFO_DATA_OUT_TAG, so one read
 * returns many FIFO words (AN5296 §4.7.1). Returns 0, or EIO when the
 * chip does not acknowledge.
 */
int
sim_read(struct asm330lhh_sim *s, uint8_t reg, uint8_t *buf, size_t len)
{
	uint8_t a;
	bool inc;
	size_t i;

	if (!answers(s))
		return (EIO);
	check_busy(s, false, reg, len);
	inc = (s->reg[SIM_REG_CTRL3_C] & CTRL3_IF_INC) != 0;
	a = reg;
	for (i = 0; i < len; i++) {
		buf[i] = read_byte(s, a);
		if (inc)
			a = a == SIM_REG_FIFO_DATA_OUT_Z_H ?
			    SIM_REG_FIFO_DATA_OUT_TAG :
			    (uint8_t)(a + 1);
	}
	update_int2(s);
	return (0);
}

/* Writes len bytes from reg on; 0, or EIO when not acknowledged. */
int
sim_write(struct asm330lhh_sim *s, uint8_t reg, const uint8_t *buf, size_t len)
{
	uint8_t a;
	bool inc;
	size_t i;

	if (!answers(s))
		return (EIO);
	check_busy(s, true, reg, len);
	inc = (s->reg[SIM_REG_CTRL3_C] & CTRL3_IF_INC) != 0;
	a = reg;
	for (i = 0; i < len; i++) {
		write_byte(s, a, buf[i]);
		if (inc)
			a++;
	}
	update_int2(s);
	return (0);
}

bool
sim_int2_level(const struct asm330lhh_sim *s)
{
	return (s->int2);
}

size_t
sim_fifo_level(const struct asm330lhh_sim *s)
{
	return (s->count);
}

/*
 * A chip that was powered long ago and has finished its boot: reset
 * values, both sensors off, +1 g on Z, no rotation, 25 degrees C.
 */
void
sim_init(struct asm330lhh_sim *s)
{
	memset(s, 0, sizeof(*s));
	reset_regs(s, false);
	s->accel_ug[2] = 1000000;
	s->temp_mc = 25000;
	s->st_accel_ug = SIM_ST_ACCEL_UG;
	s->st_gyro_mdps = SIM_ST_GYRO_MDPS;
}

void
sim_set_motion(struct asm330lhh_sim *s, const int32_t accel_ug[3],
    const int32_t gyro_mdps[3])
{
	memcpy(s->accel_ug, accel_ug, sizeof(s->accel_ug));
	memcpy(s->gyro_mdps, gyro_mdps, sizeof(s->gyro_mdps));
}

void
sim_set_temp(struct asm330lhh_sim *s, int32_t mc)
{
	s->temp_mc = mc;
}

/* The offset self-test adds on each axis; its sign comes from CTRL5_C. */
void
sim_set_selftest_delta(struct asm330lhh_sim *s, int32_t accel_ug,
    int32_t gyro_mdps)
{
	s->st_accel_ug = accel_ug;
	s->st_gyro_mdps = gyro_mdps;
}

void
sim_set_ts_last(struct asm330lhh_sim *s, bool on)
{
	s->ts_last = on;
}

/* INTERNAL_FREQ_FINE: 0.15 % per step, two's complement (DS 63h). */
void
sim_set_freq_fine(struct asm330lhh_sim *s, int8_t freq_fine)
{
	s->reg[SIM_REG_INTERNAL_FREQ_FINE] = (uint8_t)freq_fine;
}

void
sim_set_timestamp(struct asm330lhh_sim *s, uint32_t ticks)
{
	s->ts = ticks;
}

void
sim_fault_nack(struct asm330lhh_sim *s, uint32_t n)
{
	s->nack_next = n;
}

/* The sensor board is off the bus: no answer, INT2 low. */
void
sim_fault_mute(struct asm330lhh_sim *s, bool on)
{
	s->mute = on;
	update_int2(s);
}

/*
 * Power off and on: every register to its reset value, FIFO and counter
 * cleared, and a power-on boot during which the chip does not answer
 * (AN5296 §3). The trimming, INTERNAL_FREQ_FINE, stays.
 */
void
sim_fault_power_cycle(struct asm330lhh_sim *s)
{
	uint8_t fine;

	fine = s->reg[SIM_REG_INTERNAL_FREQ_FINE];
	reset_regs(s, false);
	s->reg[SIM_REG_INTERNAL_FREQ_FINE] = fine;
	fifo_clear(s);
	s->ovr_latched = false;
	s->slot = 0;
	s->temp_due = false;
	s->ts = 0;
	s->status = 0;
	memset(s->xl_raw, 0, sizeof(s->xl_raw));
	memset(s->g_raw, 0, sizeof(s->g_raw));
	s->t_raw = 0;
	s->i2c_off = false;
	s->rebooting = false;
	s->resetting = false;
	s->bad_parity = false;
	s->powering = true;
	s->power_end_us = s->now_us + SIM_BOOT_US;
	update_int2(s);
}

/* The next FIFO word gets a tag with a wrong parity bit. */
void
sim_fault_bad_parity(struct asm330lhh_sim *s)
{
	s->bad_parity = true;
}

/* INT2 never rises while on. */
void
sim_fault_int_stuck(struct asm330lhh_sim *s, bool on)
{
	s->int_stuck = on;
	update_int2(s);
}

/* No new samples while on; the timestamp counter keeps running. */
void
sim_fault_freeze(struct asm330lhh_sim *s, bool on)
{
	s->freeze = on;
}
