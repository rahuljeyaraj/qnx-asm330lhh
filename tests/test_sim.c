/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Tests for the simulated ASM330LHH on its own, against the ASM330LHH
 * datasheet (DS) and AN5296: the register map, boot and reset, outputs
 * and self-test, the tagged FIFO, the timestamp counter, INT2, the rule
 * checks and the faults. The expected bytes were worked out from the
 * documents, independently of the simulator.
 *
 * Unless a test says otherwise, INTERNAL_FREQ_FINE is 0, so one tick of
 * the timestamp counter is exactly 25 us and a 104 Hz slot is 384 ticks.
 */

#include <errno.h>
#include <string.h>

#include "asm330lhh_sim.h"
#include "t.h"

#define SLOT_104HZ 384 /* ticks per sample at ODR coefficient 64 */
#define TICK_US	   25

static struct asm330lhh_sim sim;
static struct asm330lhh_sim twin;

static void
wr(uint8_t reg, uint8_t v)
{
	if (!T_EQ_U32(sim_write(&sim, reg, &v, 1), 0))
		t_diag("write %02x %02x", reg, v);
}

static uint8_t
rd(uint8_t reg)
{
	uint8_t v = 0xee;

	if (!T_EQ_U32(sim_read(&sim, reg, &v, 1), 0))
		t_diag("read %02x", reg);
	return (v);
}

static void
rdn(uint8_t reg, uint8_t *buf, size_t len)
{
	if (!T_EQ_U32(sim_read(&sim, reg, buf, len), 0))
		t_diag("read %02x len %zu", reg, len);
}

static int16_t
rd16(uint8_t reg)
{
	uint8_t b[2];

	rdn(reg, b, 2);
	return ((int16_t)(uint16_t)(b[0] | b[1] << 8));
}

static void
advance_ticks(uint64_t n)
{
	sim_advance_us(&sim, n * TICK_US);
}

static void
advance_ms(uint32_t ms)
{
	sim_advance_us(&sim, (uint64_t)ms * 1000);
}

/* DIFF_FIFO and FIFO_STATUS2 from one two-byte read (AN5296 §7.6.7). */
static uint32_t
fifo_status(uint8_t *status2)
{
	uint8_t b[2];

	rdn(SIM_REG_FIFO_STATUS1, b, 2);
	*status2 = b[1];
	return (b[0] | (uint32_t)(b[1] & 3) << 8);
}

static bool
parity_good(uint8_t tag)
{
	unsigned int ones;

	for (ones = 0; tag != 0; tag >>= 1)
		ones += tag & 1;
	return ((ones & 1) == 0);
}

/*
 * The streaming set-up of design §5.1 as plain writes: BDU and IF_INC,
 * DEVICE_CONF, timestamp on and cleared, FIFO bypass, watermark, batch
 * rates, FIFO_CTRL4, INT2 routing, then accelerometer +-4 g 104 Hz and
 * gyroscope +-500 dps 104 Hz, both in the same tick.
 */
static void
stream(uint8_t ctrl3_bdr, uint8_t ctrl4, uint32_t wtm, uint8_t int2)
{
	wr(SIM_REG_CTRL3_C, 0x44);
	wr(SIM_REG_CTRL9_XL, 0xe2);
	wr(SIM_REG_CTRL10_C, 0x20);
	wr(SIM_REG_FIFO_CTRL4, 0x00);
	wr(SIM_REG_FIFO_CTRL1, (uint8_t)(wtm & 0xff));
	wr(SIM_REG_FIFO_CTRL2, (uint8_t)(wtm >> 8));
	wr(SIM_REG_FIFO_CTRL3, ctrl3_bdr);
	wr(SIM_REG_FIFO_CTRL4, ctrl4);
	wr(SIM_REG_INT2_CTRL, int2);
	wr(SIM_REG_CTRL1_XL, 0x48);
	wr(SIM_REG_CTRL2_G, 0x44);
}

/* Both sensors and the timestamp batched at 104 Hz, temperature 1.6 Hz. */
static void
stream_default(void)
{
	stream(0x44, 0x56, 30, 0x08);
}

/* Only the accelerometer batched: one word per slot, no timestamps. */
static void
stream_accel_only(uint8_t mode, uint8_t int2)
{
	stream(0x04, mode, 30, int2);
}

static void
setup(void)
{
	sim_init(&sim);
}

/* DS Table 18: reserved addresses read 0 and are counted. */
static bool
reserved(unsigned int a)
{
	static const struct {
		unsigned int first, last;
	} r[] = {
		{ 0x00, 0x01 },
		{ 0x03, 0x06 },
		{ 0x1c, 0x1c },
		{ 0x1f, 0x1f },
		{ 0x2e, 0x39 },
		{ 0x3c, 0x3f },
		{ 0x44, 0x55 },
		{ 0x57, 0x57 },
		{ 0x5a, 0x5a },
		{ 0x60, 0x62 },
		{ 0x64, 0x72 },
		{ 0x76, 0x77 },
		{ 0x7f, 0x7f },
	};
	size_t i;

	for (i = 0; i < T_NCASES(r); i++)
		if (a >= r[i].first && a <= r[i].last)
			return (true);
	return (a > 0x7f);
}

static void
test_reset_values(void)
{
	unsigned int a, nres;
	uint8_t want;

	setup();
	nres = 0;
	for (a = 0; a < 0x80; a++) {
		switch (a) {
		case 0x02:
			want = 0x3f; /* PIN_CTRL */
			break;
		case 0x0f:
			want = 0x6b; /* WHO_AM_I */
			break;
		case 0x12:
			want = 0x04; /* CTRL3_C: IF_INC */
			break;
		case 0x18:
			want = 0xe0; /* CTRL9_XL: DEN_X, DEN_Y, DEN_Z */
			break;
		default:
			want = 0x00;
			break;
		}
		if (!T_EQ_U32(rd((uint8_t)a), want))
			t_diag("register %02x", a);
		if (reserved(a))
			nres++;
	}
	T_EQ_U32(nres, 65);
	T_EQ_U32(sim.cnt.bad_access, 65);
	T_EQ_U32(sim.cnt.rule_violations, 0);
	T_ASSERT(!sim_int2_level(&sim));
}

static void
test_read_only_and_reserved(void)
{
	uint8_t b[4];

	setup();
	wr(SIM_REG_WHO_AM_I, 0x00);
	wr(SIM_REG_STATUS_REG, 0x07);
	wr(SIM_REG_FIFO_STATUS1, 0x10);
	wr(0x00, 0x01);
	wr(0x7f, 0x01);
	T_EQ_U32(sim.cnt.bad_access, 5);
	T_EQ_U32(rd(SIM_REG_WHO_AM_I), 0x6b);
	T_EQ_U32(rd(SIM_REG_STATUS_REG), 0x00);

	/*
	 * Only AA in TIMESTAMP2 clears the counter (AN5296 §6), and only
	 * while a sensor runs: with both off the chip ignored it (M9).
	 */
	sim_set_timestamp(&sim, 0x12345678);
	wr(SIM_REG_TIMESTAMP2, 0x55);
	wr(SIM_REG_TIMESTAMP0, 0xaa);
	T_EQ_U32(sim.cnt.bad_access, 7);
	rdn(SIM_REG_TIMESTAMP0, b, 4);
	T_EQ_BYTES(b, ((const uint8_t[]) { 0x78, 0x56, 0x34, 0x12 }), 4);
	wr(SIM_REG_TIMESTAMP2, 0xaa);
	rdn(SIM_REG_TIMESTAMP0, b, 4);
	T_EQ_BYTES(b, ((const uint8_t[]) { 0x78, 0x56, 0x34, 0x12 }), 4);
	wr(SIM_REG_CTRL9_XL, 0xe2);
	wr(SIM_REG_CTRL1_XL, 0x40);
	wr(SIM_REG_TIMESTAMP2, 0xaa);
	rdn(SIM_REG_TIMESTAMP0, b, 4);
	T_EQ_BYTES(b, ((const uint8_t[]) { 0, 0, 0, 0 }), 4);
	wr(SIM_REG_CTRL1_XL, 0x00);
	T_EQ_U32(sim.cnt.bad_access, 7);

	/* A burst into reserved space counts each reserved byte. */
	rdn(0x2c, b, 4);
	T_EQ_U32(sim.cnt.bad_access, 9);

	/* INTERNAL_FREQ_FINE is read-only too. */
	wr(SIM_REG_INTERNAL_FREQ_FINE, 0x10);
	T_EQ_U32(sim.cnt.bad_access, 10);
	T_EQ_U32(rd(SIM_REG_INTERNAL_FREQ_FINE), 0x00);
	T_EQ_U32(sim.cnt.rule_violations, 0);
}

static void
test_auto_increment(void)
{
	static const uint8_t two[2] = { 0x1e, 0x01 };
	uint8_t b[4];

	setup();
	rdn(SIM_REG_WHO_AM_I, b, 4);
	T_EQ_BYTES(b, ((const uint8_t[]) { 0x6b, 0x00, 0x00, 0x04 }), 4);
	T_EQ_U32(sim_write(&sim, SIM_REG_FIFO_CTRL1, two, 2), 0);
	T_EQ_U32(rd(SIM_REG_FIFO_CTRL1), 0x1e);
	T_EQ_U32(rd(SIM_REG_FIFO_CTRL2), 0x01);

	/* IF_INC 0: every byte goes to the same register (DS CTRL3_C). */
	wr(SIM_REG_CTRL3_C, 0x00);
	rdn(SIM_REG_WHO_AM_I, b, 3);
	T_EQ_BYTES(b, ((const uint8_t[]) { 0x6b, 0x6b, 0x6b }), 3);
	T_EQ_U32(sim_write(&sim, SIM_REG_FIFO_CTRL1,
		     (const uint8_t[]) { 0x22, 0x33 }, 2),
	    0);
	T_EQ_U32(rd(SIM_REG_FIFO_CTRL1), 0x33);
	T_EQ_U32(rd(SIM_REG_FIFO_CTRL2), 0x01);
	T_EQ_U32(sim.cnt.rule_violations, 0);
	T_EQ_U32(sim.cnt.xfers, 9);
}

static void
test_boot_bit(void)
{
	setup();
	wr(SIM_REG_FIFO_CTRL1, 0x1e);
	wr(SIM_REG_CTRL3_C, 0x84);
	T_EQ_U32(rd(SIM_REG_CTRL3_C), 0x84);
	sim_advance_us(&sim, SIM_BOOT_US - 1);
	T_EQ_U32(rd(SIM_REG_CTRL3_C), 0x84);
	T_EQ_U32(sim.cnt.boots, 0);
	sim_advance_us(&sim, 1);
	T_EQ_U32(rd(SIM_REG_CTRL3_C), 0x04);
	T_EQ_U32(sim.cnt.boots, 1);
	/* Control registers keep their values across BOOT (AN5296 §5.6). */
	T_EQ_U32(rd(SIM_REG_FIFO_CTRL1), 0x1e);
	T_EQ_U32(sim.cnt.rule_violations, 0);
}

static void
test_sw_reset(void)
{
	static const struct {
		uint8_t reg, v;
	} w[] = {
		{ 0x02, 0x7f },
		{ 0x07, 0x1e },
		{ 0x08, 0x01 },
		{ 0x09, 0x44 },
		{ 0x0a, 0x56 },
		{ 0x0b, 0x80 },
		{ 0x0c, 0x10 },
		{ 0x0e, 0x08 },
		{ 0x10, 0x08 },
		{ 0x11, 0x04 },
		{ 0x13, 0x08 },
		{ 0x14, 0x60 },
		{ 0x15, 0x01 },
		{ 0x16, 0x40 },
		{ 0x17, 0x20 },
		{ 0x18, 0xe2 },
		{ 0x19, 0x20 },
		{ 0x56, 0x01 },
		{ 0x58, 0x80 },
		{ 0x59, 0x20 },
		{ 0x5b, 0x01 },
		{ 0x5c, 0x01 },
		{ 0x5d, 0x01 },
		{ 0x5f, 0x04 },
		{ 0x73, 0x05 },
		{ 0x74, 0x06 },
		{ 0x75, 0x07 },
	};
	uint8_t s2;
	size_t i;

	setup();
	stream_accel_only(0x06, 0x08);
	advance_ticks(10 * SLOT_104HZ);
	T_EQ_U32(sim_fifo_level(&sim), 10);
	wr(SIM_REG_CTRL2_G, 0x00);
	wr(SIM_REG_CTRL1_XL, 0x00);
	for (i = 0; i < T_NCASES(w); i++)
		wr(w[i].reg, w[i].v);
	T_EQ_U32(sim.cnt.rule_violations, 0);
	sim_set_timestamp(&sim, 1234);
	sim_set_freq_fine(&sim, 5);

	/* SW_RESET by read-modify-write, as ST's driver sets it. */
	T_EQ_U32(rd(SIM_REG_CTRL3_C), 0x44);
	wr(SIM_REG_CTRL3_C, 0x45);
	T_EQ_U32(rd(SIM_REG_CTRL3_C), 0x05);
	sim_advance_us(&sim, SIM_SW_RESET_US - 1);
	T_EQ_U32(rd(SIM_REG_CTRL3_C), 0x05);
	sim_advance_us(&sim, 1);
	T_EQ_U32(rd(SIM_REG_CTRL3_C), 0x04);
	T_EQ_U32(sim.cnt.sw_resets, 1);
	for (i = 0; i < T_NCASES(w); i++)
		if (!T_EQ_U32(rd(w[i].reg),
			w[i].reg == 0x02     ? 0x3f :
			    w[i].reg == 0x18 ? 0xe2 :
					       0x00))
			t_diag("register %02x", w[i].reg);
	T_EQ_U32(fifo_status(&s2), 0);
	T_EQ_U32(s2, 0);
	/*
	 * Not in the AN5296 §5.6 list, but seen on the chip (M9): the
	 * counter goes to 0 and DEVICE_CONF (above, 0xe2) stays.
	 */
	T_EQ_U32(sim.ts, 0);
	T_EQ_U32(rd(SIM_REG_INTERNAL_FREQ_FINE), 5);
	T_EQ_U32(sim.cnt.rule_violations, 0);
}

static void
test_power_cycle(void)
{
	uint8_t v;

	setup();
	sim_set_freq_fine(&sim, -3);
	stream_default();
	advance_ms(100);
	T_ASSERT(sim_fifo_level(&sim) > 0);
	T_EQ_I64(rd16(SIM_REG_OUTX_L_A + 4), 8197);
	sim_fault_power_cycle(&sim);
	T_ASSERT(!sim_int2_level(&sim));
	sim_advance_us(&sim, SIM_BOOT_US - 1);
	T_EQ_U32(sim_read(&sim, SIM_REG_WHO_AM_I, &v, 1), EIO);
	T_EQ_U32(sim_write(&sim, SIM_REG_CTRL1_XL, &v, 1), EIO);
	T_EQ_U32(sim.cnt.nacks, 2);
	T_EQ_U32(sim.cnt.boots, 0);
	sim_advance_us(&sim, 1);
	T_EQ_U32(sim.cnt.boots, 1);
	T_EQ_U32(rd(SIM_REG_WHO_AM_I), 0x6b);
	T_EQ_U32(rd(SIM_REG_CTRL3_C), 0x04);
	T_EQ_U32(rd(SIM_REG_CTRL9_XL), 0xe0);
	T_EQ_U32(rd(SIM_REG_CTRL1_XL), 0x00);
	T_EQ_U32(rd(SIM_REG_FIFO_CTRL4), 0x00);
	T_EQ_U32(rd(SIM_REG_INTERNAL_FREQ_FINE), 0xfd);
	T_EQ_U32(rd(SIM_REG_STATUS_REG), 0x00);
	T_EQ_I64(rd16(SIM_REG_OUTX_L_A + 4), 0);
	T_EQ_U32(sim_fifo_level(&sim), 0);
	T_EQ_U32(sim.ts, 0);
	T_EQ_U32(sim.cnt.rule_violations, 0);
}

/* Accelerometer and gyroscope on at 104 Hz and past their settling. */
static void
sensors_on(void)
{
	wr(SIM_REG_CTRL9_XL, 0xe2);
	wr(SIM_REG_CTRL1_XL, 0x40);
	wr(SIM_REG_CTRL2_G, 0x40);
	advance_ms(100);
}

static void
test_accel_scale(void)
{
	/* DS Table 3 sensitivities; vectors from facts §5. */
	static const struct {
		uint8_t fs;
		int32_t ug;
		int64_t raw;
	} c[] = {
		{ 0x0, -61, -1 },	    /* +-2 g */
		{ 0x0, 1000000, 16393 },    /* 16393.4 */
		{ 0x0, 3000000, 32767 },    /* clamped */
		{ 0x0, -3000000, -32768 },  /* clamped */
		{ 0x2, 1998848, 16384 },    /* +-4 g */
		{ 0x2, 1000000, 8197 },	    /* 8196.7 */
		{ 0x3, -488000, -2000 },    /* +-8 g */
		{ 0x1, 488000, 1000 },	    /* +-16 g */
		{ 0x1, -15990000, -32766 }, /* -32766.4 */
	};
	int32_t a[3], g[3] = { 0, 0, 0 };
	size_t i;

	setup();
	sensors_on();
	for (i = 0; i < T_NCASES(c); i++) {
		wr(SIM_REG_CTRL1_XL, (uint8_t)(0x40 | c[i].fs << 2));
		a[0] = c[i].ug;
		a[1] = -c[i].ug;
		a[2] = 0;
		sim_set_motion(&sim, a, g);
		advance_ms(10);
		if (!T_EQ_I64(rd16(SIM_REG_OUTX_L_A), c[i].raw) ||
		    !T_EQ_I64(rd16(SIM_REG_OUTX_L_A + 2),
			c[i].raw == -32768    ? 32767 :
			    c[i].raw == 32767 ? -32768 :
						-c[i].raw) ||
		    !T_EQ_I64(rd16(SIM_REG_OUTX_L_A + 4), 0))
			t_diag("case %zu", i);
	}
	T_EQ_U32(sim.cnt.rule_violations, 0);
}

static void
test_gyro_scale(void)
{
	/* CTRL2_G FS bits and DS Table 3 sensitivities; facts §5 vectors. */
	static const struct {
		uint8_t fs;
		int32_t mdps;
		int64_t raw;
	} c[] = {
		{ 0x2, 4375, 1000 },	   /* +-125 dps */
		{ 0x0, 87500, 10000 },	   /* +-250 */
		{ 0x4, -52500, -3000 },	   /* +-500 */
		{ 0x8, 35000, 1000 },	   /* +-1000 */
		{ 0xc, -2293760, -32768 }, /* +-2000 */
		{ 0x1, 4587380, 32767 },   /* +-4000 */
		{ 0x3, 140000, 1000 },	   /* FS_4000 wins over FS_125 */
		{ 0x6, 4375, 1000 },	   /* FS_125 wins over FS[1:0] */
		{ 0xc, 105, 2 },	   /* 1.5 rounds away from zero */
		{ 0xc, -105, -2 },
	};
	int32_t a[3] = { 0, 0, 1000000 }, g[3];
	size_t i;

	setup();
	sensors_on();
	for (i = 0; i < T_NCASES(c); i++) {
		wr(SIM_REG_CTRL2_G, (uint8_t)(0x40 | c[i].fs));
		g[0] = 0;
		g[1] = 0;
		g[2] = c[i].mdps;
		sim_set_motion(&sim, a, g);
		advance_ms(10);
		if (!T_EQ_I64(rd16(SIM_REG_OUTX_L_G + 4), c[i].raw) ||
		    !T_EQ_I64(rd16(SIM_REG_OUTX_L_G), 0))
			t_diag("case %zu", i);
	}
	T_EQ_U32(sim.cnt.rule_violations, 0);
}

static void
test_temperature(void)
{
	/* 256 LSB per degree C, 0 at 25 degrees C (DS Table 4 notes). */
	static const struct {
		int32_t mc;
		int64_t raw;
	} c[] = {
		{ 25000, 0 },
		{ 26000, 256 },
		{ 23000, -512 },
		{ 25004, 1 },
		{ 24998, -1 }, /* -0.512 */
		{ 150000, 32000 },
		{ 200000, 32767 },
	};
	size_t i;

	setup();
	sensors_on();
	for (i = 0; i < T_NCASES(c); i++) {
		sim_set_temp(&sim, c[i].mc);
		advance_ms(20); /* 52 Hz */
		if (!T_EQ_I64(rd16(SIM_REG_OUT_TEMP_L), c[i].raw))
			t_diag("case %zu", i);
	}
}

static void
test_data_ready(void)
{
	uint8_t b[14];

	setup();
	T_EQ_U32(rd(SIM_REG_STATUS_REG), 0x00);
	sensors_on();
	/* XLDA, GDA, TDA set; each cleared by reading its data. */
	T_EQ_U32(rd(SIM_REG_STATUS_REG), 0x07);
	(void)rd16(SIM_REG_OUTX_L_A);
	T_EQ_U32(rd(SIM_REG_STATUS_REG), 0x06);
	(void)rd16(SIM_REG_OUTX_L_G);
	T_EQ_U32(rd(SIM_REG_STATUS_REG), 0x04);
	(void)rd16(SIM_REG_OUT_TEMP_L);
	T_EQ_U32(rd(SIM_REG_STATUS_REG), 0x00);
	advance_ticks(SLOT_104HZ);
	T_EQ_U32(rd(SIM_REG_STATUS_REG), 0x03);
	/* The whole output block in one burst, 1 g on Z at +-2 g. */
	rdn(SIM_REG_OUT_TEMP_L, b, 14);
	T_EQ_BYTES(b + 8, ((const uint8_t[]) { 0, 0, 0, 0, 0x09, 0x40 }), 6);
	T_EQ_U32(rd(SIM_REG_STATUS_REG), 0x00);
	/* Both sensors off: no new data. */
	wr(SIM_REG_CTRL2_G, 0x00);
	wr(SIM_REG_CTRL1_XL, 0x00);
	advance_ms(100);
	T_EQ_U32(rd(SIM_REG_STATUS_REG), 0x00);
	/* The gyroscope alone also runs the temperature sensor. */
	wr(SIM_REG_CTRL2_G, 0x40);
	advance_ms(100);
	T_EQ_U32(rd(SIM_REG_STATUS_REG), 0x06);
}

/*
 * Samples within 35 ms (accelerometer) and 70 ms (gyroscope) of turn-on
 * read SIM_SETTLING_RAW. Turned on at tick 0, 104 Hz samples come at
 * 384, 768, ...: 3 accelerometer and 7 gyroscope samples settle.
 */
static void
test_settling(void)
{
	unsigned int xl_settling, xl_good, g_settling, g_good;
	uint64_t t;
	int16_t v;
	uint8_t st;

	setup();
	wr(SIM_REG_CTRL9_XL, 0xe2);
	wr(SIM_REG_CTRL1_XL, 0x48);
	wr(SIM_REG_CTRL2_G, 0x44);
	xl_settling = xl_good = g_settling = g_good = 0;
	for (t = 1; t <= 4000; t++) {
		advance_ticks(1);
		st = rd(SIM_REG_STATUS_REG);
		if (st & 0x01) {
			v = rd16(SIM_REG_OUTX_L_A + 4);
			if (sim.osc < SIM_XL_SETTLE_TICKS) {
				T_EQ_I64(v, SIM_SETTLING_RAW);
				xl_settling++;
			} else {
				T_EQ_I64(v, 8197);
				xl_good++;
			}
		}
		if (st & 0x02) {
			v = rd16(SIM_REG_OUTX_L_G);
			if (sim.osc < SIM_G_SETTLE_TICKS) {
				T_EQ_I64(v, SIM_SETTLING_RAW);
				g_settling++;
			} else {
				T_EQ_I64(v, 0);
				g_good++;
			}
		}
	}
	T_EQ_U32(xl_settling, 3);
	T_EQ_U32(g_settling, 7);
	T_EQ_U32(xl_good, 10 - 3);
	T_EQ_U32(g_good, 10 - 7);

	/* Settling starts again at every turn-on. */
	wr(SIM_REG_CTRL2_G, 0x00);
	wr(SIM_REG_CTRL1_XL, 0x00);
	advance_ms(100);
	wr(SIM_REG_CTRL1_XL, 0x48);
	advance_ms(20);
	T_EQ_I64(rd16(SIM_REG_OUTX_L_A + 4), SIM_SETTLING_RAW);
	wr(SIM_REG_CTRL2_G, 0x44);
	advance_ms(30);
	T_EQ_I64(rd16(SIM_REG_OUTX_L_A + 4), 8197);
	T_EQ_I64(rd16(SIM_REG_OUTX_L_G), SIM_SETTLING_RAW);
	advance_ms(60);
	T_EQ_I64(rd16(SIM_REG_OUTX_L_G), 0);
	T_EQ_U32(sim.cnt.rule_violations, 0);
}

/*
 * Self-test (DS CTRL5_C): ST_G 01 positive, 11 negative; ST_XL 01
 * positive, 10 negative. The default offsets lie inside DS Table 3.
 */
static void
test_selftest(void)
{
	setup();
	wr(SIM_REG_CTRL9_XL, 0xe2);
	wr(SIM_REG_CTRL3_C, 0x44);
	wr(SIM_REG_CTRL2_G, 0x5c); /* 208 Hz, +-2000 dps (AN5296 §9) */
	advance_ms(100);
	T_EQ_I64(rd16(SIM_REG_OUTX_L_G), 0);
	wr(SIM_REG_CTRL5_C, 0x04);
	advance_ms(10);
	T_EQ_I64(rd16(SIM_REG_OUTX_L_G), 4286); /* 300 dps / 70 mdps */
	T_EQ_I64(rd16(SIM_REG_OUTX_L_G + 2), 4286);
	T_EQ_I64(rd16(SIM_REG_OUTX_L_G + 4), 4286);
	wr(SIM_REG_CTRL5_C, 0x0c);
	advance_ms(10);
	T_EQ_I64(rd16(SIM_REG_OUTX_L_G), -4286);
	wr(SIM_REG_CTRL5_C, 0x00);
	wr(SIM_REG_CTRL2_G, 0x00);

	wr(SIM_REG_CTRL1_XL, 0x38); /* 52 Hz, +-4 g */
	advance_ms(100);
	wr(SIM_REG_CTRL5_C, 0x01);
	advance_ms(30);
	T_EQ_I64(rd16(SIM_REG_OUTX_L_A), 4098);	     /* 0.5 g / 122 ug */
	T_EQ_I64(rd16(SIM_REG_OUTX_L_A + 4), 12295); /* 1.5 g */
	wr(SIM_REG_CTRL5_C, 0x02);
	advance_ms(30);
	T_EQ_I64(rd16(SIM_REG_OUTX_L_A), -4098);
	T_EQ_I64(rd16(SIM_REG_OUTX_L_A + 4), 4098);
	sim_set_selftest_delta(&sim, 30000, 10000);
	wr(SIM_REG_CTRL5_C, 0x01);
	advance_ms(30);
	T_EQ_I64(rd16(SIM_REG_OUTX_L_A), 246);
	wr(SIM_REG_CTRL5_C, 0x00);
	advance_ms(30);
	T_EQ_I64(rd16(SIM_REG_OUTX_L_A), 0);
	T_EQ_I64(rd16(SIM_REG_OUTX_L_A + 4), 8197);
	T_EQ_U32(sim.cnt.rule_violations, 0);
}

/*
 * One slot after another with timestamps every slot and temperature at
 * 52 Hz (every other 104 Hz slot, and the first slot): the chip's word
 * order and tags as seen in M9, TAG_CNT 0..3, the parity bit (AN5296
 * Table 41, §7.2.9, facts §5 tag vectors).
 */
static void
test_fifo_slots(void)
{
	static const uint8_t tags[] = {
		0x21, 0x18, 0x09, 0x11, /* slot 0, tick 384: temperature */
		0x22, 0x1b, 0x0a, 0x12, /* slot 1, tick 768: temperature */
		0x24, 0x0c, 0x14,	/* slot 2 */
		0x27, 0x1e, 0x0f, 0x17, /* slot 3 */
		0x21, 0x09, 0x11,	/* slot 4: TAG_CNT wraps */
	};
	uint8_t w[T_NCASES(tags) * SIM_WORD_LEN], s2;
	size_t i;

	setup();
	sim_set_temp(&sim, 26000);
	stream(0x44, 0x76, 30, 0x08);
	advance_ticks(5 * SLOT_104HZ);
	T_EQ_U32(fifo_status(&s2), T_NCASES(tags));
	rdn(SIM_REG_FIFO_DATA_OUT_TAG, w, sizeof(w));
	for (i = 0; i < T_NCASES(tags); i++) {
		if (!T_EQ_U32(w[i * SIM_WORD_LEN], tags[i]))
			t_diag("word %zu", i);
		T_ASSERT(parity_good(w[i * SIM_WORD_LEN]));
	}
	/* Timestamp at tick 384, BDR_GY | BDR_XL in Z_H (AN5296 Table 44). */
	T_EQ_BYTES(w, ((const uint8_t[]) { 0x21, 0x80, 0x01, 0, 0, 0, 0x44 }),
	    SIM_WORD_LEN);
	/* All three still settling. */
	T_EQ_BYTES(w + 7, ((const uint8_t[]) { 0x18, 0x5a, 0x5a, 0, 0, 0, 0 }),
	    SIM_WORD_LEN);
	T_EQ_BYTES(w + 2 * 7,
	    ((const uint8_t[]) { 0x09, 0x5a, 0x5a, 0x5a, 0x5a, 0x5a, 0x5a }),
	    SIM_WORD_LEN);
	/* Temperature in X_L/X_H only (AN5296 Table 43): 26 C is 256. */
	T_EQ_BYTES(w + 12 * 7, ((const uint8_t[]) { 0x1e, 0, 1, 0, 0, 0, 0 }),
	    SIM_WORD_LEN);
	T_EQ_U32(fifo_status(&s2), 0);
	T_EQ_U32(sim.cnt.words_in, T_NCASES(tags));
	T_EQ_U32(sim.cnt.words_out, T_NCASES(tags));
	T_EQ_U32(sim.cnt.rule_violations, 0);
}

/* The facts §5 word: TIMESTAMP 00012345, BDR 104 Hz both. */
static void
test_timestamp_word(void)
{
	uint8_t w[SIM_WORD_LEN];
	int32_t a[3] = { 0, -122, 1998848 }, g[3] = { 0, 0, 17500 };

	setup();
	stream_default();
	sim_set_timestamp(&sim, 0x12345 - SLOT_104HZ);
	advance_ticks(SLOT_104HZ);
	rdn(SIM_REG_FIFO_DATA_OUT_TAG, w, SIM_WORD_LEN);
	T_EQ_BYTES(w,
	    ((const uint8_t[]) { 0x21, 0x45, 0x23, 0x01, 0, 0, 0x44 }),
	    SIM_WORD_LEN);

	/* Data words after settling: little-endian X, Y, Z (AN5296 Table 42).
	 */
	sim_set_motion(&sim, a, g);
	advance_ms(100);
	wr(SIM_REG_FIFO_CTRL4, 0x00);
	wr(SIM_REG_FIFO_CTRL3, 0x44);
	wr(SIM_REG_FIFO_CTRL4, 0x06);
	advance_ticks(SLOT_104HZ);
	rdn(SIM_REG_FIFO_DATA_OUT_TAG, w, SIM_WORD_LEN);
	T_EQ_BYTES(w, ((const uint8_t[]) { 0x09, 0, 0, 0, 0, 0xe8, 0x03 }),
	    SIM_WORD_LEN);
	rdn(SIM_REG_FIFO_DATA_OUT_TAG, w, SIM_WORD_LEN);
	T_EQ_BYTES(w,
	    ((const uint8_t[]) { 0x11, 0, 0, 0xff, 0xff, 0x00, 0x40 }),
	    SIM_WORD_LEN);
	T_EQ_U32(sim.cnt.rule_violations, 0);
}

/* Counts the words in the FIFO by TAG_SENSOR and empties it. */
static void
drain(uint32_t count[8])
{
	uint8_t w[SIM_WORD_LEN], s2;
	uint32_t n;

	for (n = fifo_status(&s2); n > 0; n--) {
		rdn(SIM_REG_FIFO_DATA_OUT_TAG, w, SIM_WORD_LEN);
		count[(w[0] >> 3) & 7]++;
	}
}

/* DEC_TS_BATCH 1, 8, 32 and TIMESTAMP_EN (AN5296 §7.5). */
static void
test_ts_decimation(void)
{
	static const struct {
		uint8_t ctrl4;
		uint8_t ctrl10;
		uint32_t ts;
	} c[] = {
		{ 0x46, 0x20, 64 }, /* every slot */
		{ 0x86, 0x20, 8 },  /* every 8 */
		{ 0xc6, 0x20, 2 },  /* every 32 */
		{ 0x06, 0x20, 0 },  /* not batched */
		{ 0x46, 0x00, 0 },  /* counter off */
	};
	uint32_t n[8];
	size_t i;

	for (i = 0; i < T_NCASES(c); i++) {
		setup();
		stream(0x44, c[i].ctrl4, 30, 0x08);
		wr(SIM_REG_CTRL10_C, c[i].ctrl10);
		memset(n, 0, sizeof(n));
		advance_ticks(64 * SLOT_104HZ);
		drain(n);
		if (!T_EQ_U32(n[SIM_TAG_TS], c[i].ts) ||
		    !T_EQ_U32(n[SIM_TAG_GYRO], 64) ||
		    !T_EQ_U32(n[SIM_TAG_ACCEL], 64))
			t_diag("case %zu", i);
	}
}

/* Batch rates: each sensor at its own BDR on the fastest one's slots. */
static void
test_batch_rates(void)
{
	static const struct {
		uint8_t ctrl3;
		uint32_t gyro, accel, ts;
	} c[] = {
		{ 0x44, 64, 64, 64 }, /* both 104 Hz */
		{ 0x34, 32, 64, 64 }, /* gyro 52 Hz */
		{ 0x43, 64, 32, 64 }, /* accel 52 Hz */
		{ 0xb4, 4, 64, 64 },  /* gyro 6.5 Hz */
		{ 0x40, 64, 0, 64 },  /* accel not batched */
		{ 0x13, 8, 32, 32 },  /* slots at the faster, accel 52 Hz */
		{ 0x00, 0, 0, 0 },    /* nothing batched: no slots */
	};
	uint32_t n[8];
	size_t i;

	for (i = 0; i < T_NCASES(c); i++) {
		setup();
		stream(c[i].ctrl3, 0x46, 30, 0x08);
		memset(n, 0, sizeof(n));
		advance_ticks(64 * SLOT_104HZ);
		drain(n);
		if (!T_EQ_U32(n[SIM_TAG_GYRO], c[i].gyro) ||
		    !T_EQ_U32(n[SIM_TAG_ACCEL], c[i].accel) ||
		    !T_EQ_U32(n[SIM_TAG_TS], c[i].ts))
			t_diag("case %zu", i);
		T_EQ_U32(sim.cnt.rule_violations, 0);
	}
}

/*
 * A batch rate above the output rate counts a rule, and the model still
 * batches at the BDR, repeating samples.
 */
static void
test_bdr_above_odr(void)
{
	setup();
	wr(SIM_REG_CTRL9_XL, 0xe2);
	wr(SIM_REG_FIFO_CTRL3, 0x40); /* gyro 104 Hz */
	wr(SIM_REG_FIFO_CTRL4, 0x06);
	wr(SIM_REG_CTRL2_G, 0x34); /* gyro 52 Hz */
	T_EQ_U32(sim.cnt.rule_violations, 1);
	advance_ticks(64 * SLOT_104HZ);
	T_EQ_U32(sim.cnt.words_in, 64);
}

/*
 * Every ODR/BDR code at its own rate: code c is 6667 Hz / 2^(10 - c),
 * so 6 * 1024 ticks hold 2^c samples (DS Table 118).
 */
static void
test_odr_codes(void)
{
	unsigned int code;

	for (code = 1; code <= 10; code++) {
		setup();
		wr(SIM_REG_CTRL9_XL, 0xe2);
		wr(SIM_REG_FIFO_CTRL3, (uint8_t)code);
		wr(SIM_REG_FIFO_CTRL4, 0x06);
		wr(SIM_REG_CTRL1_XL, (uint8_t)(code << 4));
		advance_ticks(6 * 1024);
		if (!T_EQ_U32(sim.cnt.words_in, 1u << code))
			t_diag("accel code %u", code);
		T_EQ_U32(sim.cnt.rule_violations, 0);
	}
	/* Gyroscope BDR 6.5 Hz at ODR 12.5 Hz. */
	setup();
	wr(SIM_REG_CTRL9_XL, 0xe2);
	wr(SIM_REG_FIFO_CTRL3, 0xb0);
	wr(SIM_REG_FIFO_CTRL4, 0x06);
	wr(SIM_REG_CTRL2_G, 0x14);
	advance_ticks(4 * 6 * 1024);
	T_EQ_U32(sim.cnt.words_in, 4);
	T_EQ_U32(sim.cnt.rule_violations, 0);
}

/*
 * ODR_T_BATCH 1.6, 12.5, 52 Hz as ODR coefficients 4096, 512, 128, and
 * one more word in the first slot (seen on the chip, M9).
 */
static void
test_temp_batch(void)
{
	static const struct {
		uint8_t ctrl4;
		uint32_t temp;
	} c[] = {
		{ 0x16, 5 },   /* 4 * 4096 / 4096 + 1 */
		{ 0x26, 33 },  /* 4 * 4096 / 512 + 1 */
		{ 0x36, 129 }, /* 4 * 4096 / 128 + 1 */
		{ 0x06, 0 },
	};
	uint32_t n[8];
	size_t i;
	int k;

	for (i = 0; i < T_NCASES(c); i++) {
		setup();
		stream(0x04, c[i].ctrl4, 30, 0x08);
		memset(n, 0, sizeof(n));
		for (k = 0; k < 16; k++) {
			advance_ticks(6 * 1024);
			drain(n);
		}
		if (!T_EQ_U32(n[SIM_TAG_TEMP], c[i].temp) ||
		    !T_EQ_U32(n[SIM_TAG_ACCEL], 256))
			t_diag("case %zu", i);
	}
}

/* The oscillator, and so the ODR, follows INTERNAL_FREQ_FINE (DS 63h). */
static void
test_freq_fine_rate(void)
{
	static const struct {
		int8_t f;
		uint32_t ticks, words;
	} c[] = {
		{ 0, 40000, 104 },   /* 39936 / 384 */
		{ 10, 40600, 105 },  /* 1.015 */
		{ -10, 39400, 102 }, /* 0.985 */
		{ 127, 47620, 124 }, /* 1.1905 */
		{ -128, 32320, 84 }, /* 0.808 */
	};
	size_t i;

	for (i = 0; i < T_NCASES(c); i++) {
		setup();
		sim_set_freq_fine(&sim, c[i].f);
		stream_accel_only(0x06, 0x08);
		advance_ms(1000);
		if (!T_EQ_U32(sim.ts, c[i].ticks) ||
		    !T_EQ_U32(sim.cnt.words_in, c[i].words))
			t_diag("case %zu", i);
		T_EQ_U32(rd(SIM_REG_INTERNAL_FREQ_FINE), (uint8_t)c[i].f);
	}
}

/* Counter: 25 us ticks, frozen with both sensors off, AA, wrap (AN5296 §6). */
static void
test_timestamp_counter(void)
{
	uint8_t b[4];

	setup();
	stream_default();
	advance_ms(1000);
	rdn(SIM_REG_TIMESTAMP0, b, 4);
	T_EQ_BYTES(b, ((const uint8_t[]) { 0x40, 0x9c, 0x00, 0x00 }), 4);
	wr(SIM_REG_CTRL2_G, 0x00);
	advance_ms(500);
	T_EQ_U32(sim.ts, 60000); /* the accelerometer alone keeps it going */
	wr(SIM_REG_CTRL1_XL, 0x00);
	advance_ms(1000);
	T_EQ_U32(sim.ts, 60000);
	wr(SIM_REG_CTRL2_G, 0x44); /* the gyroscope alone too */
	advance_ms(500);
	T_EQ_U32(sim.ts, 80000);
	wr(SIM_REG_CTRL2_G, 0x00);
	wr(SIM_REG_CTRL1_XL, 0x48);
	advance_ms(500);
	T_EQ_U32(sim.ts, 100000);
	wr(SIM_REG_CTRL10_C, 0x00);
	advance_ms(500);
	T_EQ_U32(sim.ts, 100000);
	wr(SIM_REG_CTRL10_C, 0x20);
	wr(SIM_REG_TIMESTAMP2, 0xaa);
	T_EQ_U32(sim.ts, 0);
	sim_set_timestamp(&sim, 0xfffffff0);
	advance_ticks(32);
	rdn(SIM_REG_TIMESTAMP0, b, 4);
	T_EQ_BYTES(b, ((const uint8_t[]) { 0x10, 0x00, 0x00, 0x00 }), 4);
	T_EQ_U32(sim.cnt.rule_violations, 0);
}

/*
 * Reads in one burst: the address wraps from 7Eh to 78h, the word goes
 * when 7Eh is read, the tag alone does not take it (AN5296 §4.7.1).
 */
static void
test_fifo_burst(void)
{
	uint8_t a[10 * SIM_WORD_LEN], b[10 * SIM_WORD_LEN], s2, tag1, tag2;
	size_t i;

	setup();
	stream_default();
	advance_ticks(3 * SLOT_104HZ);
	twin = sim;
	rdn(SIM_REG_FIFO_DATA_OUT_TAG, a, sizeof(a));
	for (i = 0; i < 10; i++)
		T_EQ_U32(sim_read(&twin, SIM_REG_FIFO_DATA_OUT_TAG,
			     b + i * SIM_WORD_LEN, SIM_WORD_LEN),
		    0);
	T_EQ_BYTES(a, b, sizeof(a));
	T_EQ_U32(fifo_status(&s2), 0);
	T_EQ_U32(sim_fifo_level(&twin), 0);

	/* An empty FIFO reads as the last word again (seen in M9). */
	rdn(SIM_REG_FIFO_DATA_OUT_TAG, a, SIM_WORD_LEN);
	T_EQ_BYTES(a, b + 9 * SIM_WORD_LEN, SIM_WORD_LEN);
	T_EQ_U32(sim.cnt.words_out, 10);

	advance_ticks(SLOT_104HZ);
	twin = sim;
	tag1 = rd(SIM_REG_FIFO_DATA_OUT_TAG);
	tag2 = rd(SIM_REG_FIFO_DATA_OUT_TAG);
	T_EQ_U32(tag1, tag2);
	T_EQ_U32(sim_fifo_level(&sim), 3);
	rdn(SIM_REG_FIFO_DATA_OUT_TAG + 1, a, 13);
	T_EQ_U32(sim_fifo_level(&sim), 1);
	T_EQ_U32(sim_read(&twin, SIM_REG_FIFO_DATA_OUT_TAG, b, 21), 0);
	T_EQ_BYTES(a, b + 1, 13);
	T_EQ_U32(rd(SIM_REG_FIFO_DATA_OUT_TAG), b[14]);

	/* IF_INC 0: Z_H again and again takes one word each time. */
	wr(SIM_REG_CTRL3_C, 0x40);
	advance_ticks(SLOT_104HZ);
	T_EQ_U32(sim_fifo_level(&sim), 4);
	rdn(SIM_REG_FIFO_DATA_OUT_Z_H, a, 3);
	T_EQ_U32(sim_fifo_level(&sim), 1);
	T_EQ_U32(sim.cnt.rule_violations, 0);
}

/*
 * WTM_IA, DIFF_FIFO and INT2 as a level (AN5296 §7.2.1, §7.7; seen on
 * the chip in M9: the line stays up until a read leaves WTM - 1 words).
 */
static void
test_watermark(void)
{
	uint8_t w[16 * SIM_WORD_LEN], s2;

	setup();
	stream_default();
	/* 3 words a slot, and the first slot's temperature word. */
	advance_ticks(9 * SLOT_104HZ);
	T_EQ_U32(fifo_status(&s2), 28);
	T_EQ_U32(s2, 0x00);
	T_ASSERT(!sim_int2_level(&sim));
	advance_ticks(SLOT_104HZ);
	T_EQ_U32(fifo_status(&s2), 31);
	T_EQ_U32(s2, 0x80);
	T_ASSERT(sim_int2_level(&sim));
	T_EQ_U32(sim.cnt.int2_edges, 1);
	/* A level: it stays up while the host does not read. */
	advance_ticks(5 * SLOT_104HZ);
	T_ASSERT(sim_int2_level(&sim));
	T_EQ_U32(sim.cnt.int2_edges, 1);
	rdn(SIM_REG_FIFO_DATA_OUT_TAG, w, 16 * SIM_WORD_LEN);
	T_EQ_U32(fifo_status(&s2), 30);
	T_ASSERT(sim_int2_level(&sim));
	rdn(SIM_REG_FIFO_DATA_OUT_TAG, w, SIM_WORD_LEN);
	T_EQ_U32(fifo_status(&s2), 29);
	T_EQ_U32(s2, 0x00);
	T_ASSERT(!sim_int2_level(&sim));
	advance_ticks(SLOT_104HZ);
	T_ASSERT(sim_int2_level(&sim));
	T_EQ_U32(sim.cnt.int2_edges, 2);

	/* WTM8 and DIFF_FIFO_8: watermark 300 words. */
	setup();
	stream(0x04, 0x06, 300, 0x08);
	advance_ticks(299 * SLOT_104HZ);
	T_EQ_U32(fifo_status(&s2), 299);
	T_EQ_U32(s2, 0x01);
	T_ASSERT(!sim_int2_level(&sim));
	advance_ticks(SLOT_104HZ);
	T_EQ_U32(fifo_status(&s2), 300);
	T_EQ_U32(s2, 0x81);
	T_ASSERT(sim_int2_level(&sim));
	T_EQ_U32(sim.cnt.rule_violations, 0);

	/* A watermark of 0 never sets the flag (seen on the chip, M9). */
	setup();
	stream(0x44, 0x46, 0, 0x08);
	advance_ticks(10 * SLOT_104HZ);
	T_EQ_U32(fifo_status(&s2), 30);
	T_EQ_U32(s2, 0x00);
	T_ASSERT(!sim_int2_level(&sim));
	T_EQ_U32(sim.cnt.int2_edges, 0);
	T_EQ_U32(sim.cnt.rule_violations, 0);
}

/*
 * Continuous mode when full: the oldest word goes, OVR_IA until a word
 * is read, OVR_LATCHED until FIFO_STATUS2 is read; FULL_IA from 511
 * (AN5296 §7.2.8, DS FIFO_STATUS2).
 */
static void
test_overrun(void)
{
	uint8_t w[SIM_WORD_LEN], s2;

	setup();
	stream_accel_only(0x06, 0x08);
	advance_ticks(510 * SLOT_104HZ);
	T_EQ_U32(fifo_status(&s2), 510);
	T_EQ_U32(s2, 0x81);
	advance_ticks(SLOT_104HZ);
	T_EQ_U32(fifo_status(&s2), 511);
	T_EQ_U32(s2, 0xa1);
	advance_ticks(SLOT_104HZ);
	T_EQ_U32(fifo_status(&s2), 512);
	T_EQ_U32(s2, 0xa2);
	T_EQ_U32(sim.cnt.words_lost, 0);
	advance_ticks(SLOT_104HZ);
	T_EQ_U32(sim.cnt.words_lost, 1);
	T_EQ_U32(fifo_status(&s2), 512);
	T_EQ_U32(s2, 0xea);
	T_EQ_U32(fifo_status(&s2), 512);
	T_EQ_U32(s2, 0xe2);
	/* Word 0 is gone; word 1 (TAG_CNT 1) is the oldest. */
	rdn(SIM_REG_FIFO_DATA_OUT_TAG, w, SIM_WORD_LEN);
	T_EQ_U32(w[0], 0x12);
	T_EQ_U32(fifo_status(&s2), 511);
	T_EQ_U32(s2, 0xa1);
	T_EQ_U32(sim.cnt.rule_violations, 0);
}

/* FIFO mode stops collecting when full (DS FIFO_CTRL4). */
static void
test_fifo_mode(void)
{
	uint8_t w[SIM_WORD_LEN], s2;

	setup();
	stream_accel_only(0x01, 0x08);
	advance_ticks(520 * SLOT_104HZ);
	T_EQ_U32(fifo_status(&s2), 512);
	T_EQ_U32(s2, 0xa2);
	T_EQ_U32(sim.cnt.words_dropped, 8);
	T_EQ_U32(sim.cnt.words_lost, 0);
	rdn(SIM_REG_FIFO_DATA_OUT_TAG, w, SIM_WORD_LEN);
	T_EQ_U32(w[0], 0x11);
	T_EQ_U32(sim.cnt.rule_violations, 0);
}

/* Bypass mode turns the FIFO off and empties it (AN5296 §7.6). */
static void
test_bypass(void)
{
	uint8_t w[SIM_WORD_LEN], s2;

	setup();
	stream_accel_only(0x06, 0x08);
	advance_ticks(41 * SLOT_104HZ);
	T_ASSERT(sim_int2_level(&sim));
	wr(SIM_REG_FIFO_CTRL4, 0x00);
	T_EQ_U32(fifo_status(&s2), 0);
	T_EQ_U32(s2, 0x00);
	T_ASSERT(!sim_int2_level(&sim));
	advance_ticks(10 * SLOT_104HZ);
	T_EQ_U32(sim_fifo_level(&sim), 0);
	wr(SIM_REG_FIFO_CTRL4, 0x06);
	advance_ticks(SLOT_104HZ);
	rdn(SIM_REG_FIFO_DATA_OUT_TAG, w, SIM_WORD_LEN);
	T_EQ_U32(w[0], 0x11); /* TAG_CNT starts again at 0 */
	T_EQ_U32(sim.cnt.rule_violations, 0);
}

/* INT2 follows the flags routed in INT2_CTRL (DS INT2_CTRL). */
static void
test_int2_routes(void)
{
	uint8_t w[SIM_WORD_LEN];

	setup();
	stream_accel_only(0x06, 0x10); /* overrun only */
	advance_ticks(512 * SLOT_104HZ);
	T_ASSERT(!sim_int2_level(&sim));
	advance_ticks(SLOT_104HZ);
	T_ASSERT(sim_int2_level(&sim));
	T_EQ_U32(sim.cnt.int2_edges, 1);
	rdn(SIM_REG_FIFO_DATA_OUT_TAG, w, SIM_WORD_LEN);
	T_ASSERT(!sim_int2_level(&sim));

	setup();
	stream_accel_only(0x06, 0x20); /* full only */
	advance_ticks(510 * SLOT_104HZ);
	T_ASSERT(!sim_int2_level(&sim));
	advance_ticks(SLOT_104HZ);
	T_ASSERT(sim_int2_level(&sim));
	T_EQ_U32(sim.cnt.int2_edges, 1);

	setup();
	stream_accel_only(0x06, 0x00); /* nothing routed */
	advance_ticks(600 * SLOT_104HZ);
	T_ASSERT(!sim_int2_level(&sim));
	T_EQ_U32(sim.cnt.int2_edges, 0);
	T_EQ_U32(sim.cnt.rule_violations, 0);
}

static const struct rule_case {
	const char *what; /* part of the message */
	uint8_t n;
	struct {
		uint8_t reg, v;
		bool read;
	} op[3];
} rule_cases[] = {
	{ "BOOT and SW_RESET", 1, { { 0x12, 0x85, false } } },
	{ "SW_RESET with a sensor on", 3,
	    { { 0x18, 0xe2, false }, { 0x10, 0x40, false },
		{ 0x12, 0x05, false } } },
	{ "SW_RESET with a sensor on", 3,
	    { { 0x18, 0xe2, false }, { 0x11, 0x40, false },
		{ 0x12, 0x05, false } } },
	{ "during BOOT", 2, { { 0x12, 0x84, false }, { 0x0f, 0, true } } },
	{ "during BOOT", 2, { { 0x12, 0x84, false }, { 0x10, 0x00, false } } },
	{ "SW_RESET", 2, { { 0x12, 0x05, false }, { 0x0f, 0, true } } },
	{ "batch rate above", 3,
	    { { 0x18, 0xe2, false }, { 0x10, 0x40, false },
		{ 0x09, 0x05, false } } },
	{ "batch rate above", 3,
	    { { 0x18, 0xe2, false }, { 0x09, 0x50, false },
		{ 0x11, 0x40, false } } },
	{ "DEVICE_CONF", 1, { { 0x10, 0x40, false } } },
	{ "DEVICE_CONF", 1, { { 0x11, 0x40, false } } },
	{ "while gyro runs", 3,
	    { { 0x18, 0xe2, false }, { 0x11, 0x40, false },
		{ 0x10, 0x40, false } } },
	{ "datasheet fixes", 1, { { 0x15, 0x10, false } } }, /* CTRL6_C b4 */
	{ "datasheet fixes", 1, { { 0x18, 0xe3, false } } },
	{ "datasheet fixes", 1, { { 0x02, 0x3e, false } } },
	{ "datasheet fixes", 1, { { 0x0a, 0x08, false } } },
	{ "datasheet fixes", 1, { { 0x0e, 0x80, false } } },
	{ "datasheet fixes", 1, { { 0x19, 0x21, false } } },
	{ "INT1", 1, { { 0x0d, 0x08, false } } },
	{ "INT1", 1, { { 0x5e, 0x04, false } } },
	{ "INT1", 1, { { 0x13, 0x20, false } } },
	{ "I2C_disable", 1, { { 0x13, 0x04, false } } },
	{ "ODR value", 2, { { 0x18, 0xe2, false }, { 0x10, 0xb0, false } } },
	{ "ODR value", 2, { { 0x18, 0xe2, false }, { 0x11, 0xf0, false } } },
	{ "BDR value", 1, { { 0x09, 0x0b, false } } },
	{ "BDR value", 1, { { 0x09, 0xc0, false } } },
	{ "FIFO mode not allowed", 1, { { 0x0a, 0x02, false } } },
	{ "FIFO mode not allowed", 1, { { 0x0a, 0x05, false } } },
	{ "trigger modes", 1, { { 0x0a, 0x03, false } } },
	{ "trigger modes", 1, { { 0x0a, 0x04, false } } },
	{ "trigger modes", 1, { { 0x0a, 0x07, false } } },
	{ "STOP_ON_WTM", 1, { { 0x08, 0x80, false } } },
	{ "STOP_ON_WTM", 1, { { 0x08, 0x10, false } } },
	{ "self-test value", 1, { { 0x14, 0x03, false } } },
	{ "self-test value", 1, { { 0x14, 0x08, false } } },
	{ "open drain or active low", 1, { { 0x12, 0x24, false } } },
	{ "open drain or active low", 1, { { 0x12, 0x14, false } } },
};

/* Each rule counts once, with its message, from a fresh chip. */
static void
test_rules(void)
{
	const struct rule_case *c;
	uint8_t v, b2[2];
	size_t i, k;

	for (i = 0; i < T_NCASES(rule_cases); i++) {
		c = &rule_cases[i];
		setup();
		for (k = 0; k < c->n; k++) {
			v = c->op[k].v;
			if (c->op[k].read)
				(void)sim_read(&sim, c->op[k].reg, &v, 1);
			else
				(void)sim_write(&sim, c->op[k].reg, &v, 1);
		}
		if (!T_EQ_U32(sim.cnt.rule_violations, 1) ||
		    !T_ASSERT(
			sim.rule != NULL && strstr(sim.rule, c->what) != NULL))
			t_diag("case %zu: %s", i,
			    sim.rule != NULL ? sim.rule : "(none)");
	}

	/* I2C_disable takes the chip off the bus until power-on. */
	setup();
	wr(SIM_REG_CTRL4_C, 0x04);
	T_EQ_U32(sim_read(&sim, SIM_REG_WHO_AM_I, &v, 1), EIO);
	sim_fault_power_cycle(&sim);
	sim_advance_us(&sim, SIM_BOOT_US);
	T_EQ_U32(rd(SIM_REG_WHO_AM_I), 0x6b);

	/* Only a one-byte read of CTRL3_C: not two bytes, not a write. */
	setup();
	wr(SIM_REG_CTRL3_C, 0x84);
	rdn(SIM_REG_CTRL3_C, b2, 2);
	T_EQ_U32(sim.cnt.rule_violations, 1);
	wr(SIM_REG_CTRL3_C, 0x84);
	T_EQ_U32(sim.cnt.rule_violations, 2);

	/* Polling CTRL3_C during BOOT and SW_RESET is allowed. */
	setup();
	wr(SIM_REG_CTRL3_C, 0x84);
	for (k = 0; k < 10 && (rd(SIM_REG_CTRL3_C) & 0x80) != 0; k++)
		sim_delay_us(&sim, 2000);
	T_EQ_U32(k, 5);
	wr(SIM_REG_CTRL3_C, 0x05);
	for (k = 0; k < 10 && (rd(SIM_REG_CTRL3_C) & 0x01) != 0; k++)
		sim_delay_us(&sim, 10);
	T_EQ_U32(k, 5);
	T_EQ_U32(sim.cnt.rule_violations, 0);
	T_EQ_U32(sim.cnt.boots, 1);
	T_EQ_U32(sim.cnt.sw_resets, 1);
}

struct xfer {
	bool write;
	uint8_t reg;
	uint8_t len;
	uint8_t data[2]; /* written bytes, or the bytes a read must return */
};

/*
 * The bring-up bytes of facts §8 as ST's register driver puts them on the
 * bus (read-modify-write where ST does it), after power-down, BOOT and
 * SW_RESET (design §5.1): the chip must take them without a complaint.
 */
static void
test_bringup_bytes(void)
{
	static const struct xfer x[] = {
		{ false, 0x0f, 1, { 0x6b } },
		{ true, 0x10, 1, { 0x00 } },
		{ true, 0x11, 1, { 0x00 } },
		{ false, 0x12, 1, { 0x04 } },
		{ true, 0x12, 1, { 0x84 } },
		{ false, 0x12, 1, { 0x04 } }, /* after the BOOT wait */
		{ false, 0x12, 1, { 0x04 } },
		{ true, 0x12, 1, { 0x05 } },
		{ false, 0x12, 1, { 0x04 } }, /* after the SW_RESET wait */
		{ true, 0x12, 1, { 0x44 } },
		{ false, 0x18, 1, { 0xe0 } },
		{ true, 0x18, 1, { 0xe2 } },
		{ false, 0x19, 1, { 0x00 } },
		{ true, 0x19, 1, { 0x20 } },
		{ true, 0x42, 1, { 0xaa } },
		{ false, 0x0a, 1, { 0x00 } },
		{ true, 0x0a, 1, { 0x00 } },
		{ false, 0x07, 2, { 0x00, 0x00 } },
		{ true, 0x07, 1, { 0x1e } },
		{ true, 0x08, 1, { 0x00 } },
		{ true, 0x09, 1, { 0x44 } },
		{ true, 0x0a, 1, { 0x56 } },
		{ false, 0x0e, 1, { 0x00 } },
		{ true, 0x0e, 1, { 0x08 } },
		{ true, 0x5f, 1, { 0x00 } },
		{ false, 0x58, 1, { 0x00 } },
		{ true, 0x58, 1, { 0x80 } },
		{ false, 0x10, 1, { 0x00 } },
		{ true, 0x10, 1, { 0x48 } },
		{ false, 0x11, 1, { 0x00 } },
		{ true, 0x11, 1, { 0x44 } },
	};
	uint8_t b[2], s2;
	size_t i;

	setup();
	for (i = 0; i < T_NCASES(x); i++) {
		if (x[i].write) {
			T_EQ_U32(sim_write(&sim, x[i].reg, x[i].data, x[i].len),
			    0);
		} else {
			T_EQ_U32(sim_read(&sim, x[i].reg, b, x[i].len), 0);
			if (!T_EQ_BYTES(b, x[i].data, x[i].len))
				t_diag("transfer %zu", i);
		}
		if (i == 4)
			sim_delay_us(&sim, SIM_BOOT_US);
		if (i == 7)
			sim_delay_us(&sim, SIM_SW_RESET_US);
		if (!T_EQ_U32(sim.cnt.rule_violations, 0))
			t_diag("transfer %zu: %s", i, sim.rule);
	}
	advance_ms(1000);
	/*
	 * 104 slots of timestamp, gyro, accel; 2 temperature words, one in
	 * the first slot and one at 1.6 Hz.
	 */
	T_EQ_U32(fifo_status(&s2), 3 * 104 + 2);
	T_EQ_U32(sim.cnt.words_in, 3 * 104 + 2);
	T_EQ_U32(sim.cnt.int2_edges, 1);
	T_EQ_U32(sim.cnt.rule_violations, 0);
}

static void
test_fault_nack(void)
{
	uint8_t v;

	setup();
	sim_fault_nack(&sim, 2);
	T_EQ_U32(sim_read(&sim, SIM_REG_WHO_AM_I, &v, 1), EIO);
	T_EQ_U32(sim_write(&sim, SIM_REG_CTRL1_XL, &v, 1), EIO);
	T_EQ_U32(rd(SIM_REG_WHO_AM_I), 0x6b);
	T_EQ_U32(sim.cnt.nacks, 2);
	T_EQ_U32(sim.cnt.xfers, 3);
}

/* Off the bus: no answer, INT2 low; the chip keeps running. */
static void
test_fault_mute(void)
{
	uint8_t v, s2;

	setup();
	stream_default();
	advance_ticks(10 * SLOT_104HZ);
	T_ASSERT(sim_int2_level(&sim));
	sim_fault_mute(&sim, true);
	T_ASSERT(!sim_int2_level(&sim));
	T_EQ_U32(sim_read(&sim, SIM_REG_WHO_AM_I, &v, 1), EIO);
	advance_ms(2000);
	sim_fault_mute(&sim, false);
	T_ASSERT(sim_int2_level(&sim));
	T_EQ_U32(sim.cnt.int2_edges, 2);
	T_EQ_U32(fifo_status(&s2), 512);
	T_EQ_U32(s2 & 0x48, 0x48); /* overrun while away */
}

static void
test_fault_stuck(void)
{
	setup();
	sim_fault_int_stuck(&sim, true);
	stream_default();
	advance_ticks(20 * SLOT_104HZ);
	T_ASSERT(!sim_int2_level(&sim));
	T_EQ_U32(sim.cnt.int2_edges, 0);
	sim_fault_int_stuck(&sim, false);
	T_ASSERT(sim_int2_level(&sim));
	T_EQ_U32(sim.cnt.int2_edges, 1);
}

static void
test_fault_freeze(void)
{
	uint32_t ts;
	size_t n;

	setup();
	stream_default();
	advance_ticks(10 * SLOT_104HZ);
	n = sim_fifo_level(&sim);
	ts = sim.ts;
	sim_fault_freeze(&sim, true);
	advance_ticks(10 * SLOT_104HZ);
	T_EQ_U32(sim_fifo_level(&sim), n);
	T_EQ_U32(sim.ts, ts + 10 * SLOT_104HZ);
	sim_fault_freeze(&sim, false);
	advance_ticks(SLOT_104HZ);
	T_EQ_U32(sim_fifo_level(&sim), n + 3);
}

static void
test_fault_parity(void)
{
	uint8_t w[2 * SIM_WORD_LEN];

	setup();
	stream_accel_only(0x06, 0x08);
	sim_fault_bad_parity(&sim);
	advance_ticks(2 * SLOT_104HZ);
	rdn(SIM_REG_FIFO_DATA_OUT_TAG, w, sizeof(w));
	T_EQ_U32(w[0], 0x10);
	T_ASSERT(!parity_good(w[0]));
	T_EQ_U32(w[7], 0x12);
}

static void
test_clock(void)
{
	setup();
	T_EQ_U64(sim_now_ns(&sim), 0);
	sim_delay_us(&sim, 1500);
	T_EQ_U64(sim_now_ns(&sim), 1500000);
	sim_advance_us(&sim, 3000000000ULL); /* in several internal steps */
	T_EQ_U64(sim_now_ns(&sim), 3000001500000ULL);
	T_EQ_U64(sim.osc, (3000000000ULL + 1500) / TICK_US);
}

static const struct t_case cases[] = {
	T_CASE(test_reset_values),
	T_CASE(test_read_only_and_reserved),
	T_CASE(test_auto_increment),
	T_CASE(test_boot_bit),
	T_CASE(test_sw_reset),
	T_CASE(test_power_cycle),
	T_CASE(test_accel_scale),
	T_CASE(test_gyro_scale),
	T_CASE(test_temperature),
	T_CASE(test_data_ready),
	T_CASE(test_settling),
	T_CASE(test_selftest),
	T_CASE(test_fifo_slots),
	T_CASE(test_timestamp_word),
	T_CASE(test_ts_decimation),
	T_CASE(test_batch_rates),
	T_CASE(test_bdr_above_odr),
	T_CASE(test_odr_codes),
	T_CASE(test_temp_batch),
	T_CASE(test_freq_fine_rate),
	T_CASE(test_timestamp_counter),
	T_CASE(test_fifo_burst),
	T_CASE(test_watermark),
	T_CASE(test_overrun),
	T_CASE(test_fifo_mode),
	T_CASE(test_bypass),
	T_CASE(test_int2_routes),
	T_CASE(test_rules),
	T_CASE(test_bringup_bytes),
	T_CASE(test_fault_nack),
	T_CASE(test_fault_mute),
	T_CASE(test_fault_stuck),
	T_CASE(test_fault_freeze),
	T_CASE(test_fault_parity),
	T_CASE(test_clock),
};

int
main(void)
{
	return (t_main(cases, T_NCASES(cases)));
}
