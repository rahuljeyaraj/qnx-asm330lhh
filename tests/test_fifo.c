/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Tests of the FIFO word decoder (src/imu_fifo.c) with words built by
 * hand. The tag bytes, the timestamp word and the expected times and
 * values are worked out from AN5296 §6 and §7 and the ASM330LHH datasheet
 * (Table 3, Table 4 notes), not computed with the code under test.
 */

#include <string.h>

#include "imu.h"
#include "imu_fifo.h"
#include "t.h"

#define NS_PER_TICK 25000 /* nominal timestamp tick, AN5296 §6 */
#define SLOT_TICKS  384	  /* 104 Hz: 6 ticks x ODR coefficient 64 */
#define MAX_OUT	    256

/* TAG_SENSOR values (AN5296 Table 41). */
#define GYRO  0x01
#define ACCEL 0x02
#define TEMP  0x03
#define TS    0x04

static struct imu_fifo f;
static struct imu_record out[MAX_OUT];
static size_t nout;
static size_t last_n; /* records the last word gave */

/* Sensitivities: +-4 g (122 ug/LSB) and +-500 dps (17500 udps/LSB). */
static struct imu_fifo_setup
base_setup(void)
{
	struct imu_fifo_setup s;

	memset(&s, 0, sizeof(s));
	s.accel_ug_per_lsb = 122;
	s.gyro_udps_per_lsb = 17500;
	s.slot_ticks = SLOT_TICKS;
	s.restart = true;
	return (s);
}

/* The sensors came on at ticks and have settled already. */
static void
on_at(struct imu_fifo_setup *s, uint32_t ticks)
{
	s->on_ticks = ticks;
	s->xl_settle_end = ticks;
	s->g_settle_end = ticks;
}

static void
fresh_with(const struct imu_fifo_setup *s)
{
	imu_fifo_init(&f);
	imu_fifo_setup(&f, s);
	nout = 0;
}

static void
fresh(void)
{
	struct imu_fifo_setup s = base_setup();

	fresh_with(&s);
}

/* The tag byte, with the parity bit that makes the number of ones even. */
static uint8_t
tag(unsigned int sensor, unsigned int cnt)
{
	uint8_t t = (uint8_t)(sensor << 3 | (cnt & 3) << 1);
	unsigned int ones = 0;
	uint8_t v;

	for (v = t; v != 0; v >>= 1)
		ones += v & 1;
	return (t | (ones & 1));
}

static void
feed(const uint8_t w[IMU_FIFO_WORD_LEN])
{
	struct imu_record r[IMU_FIFO_OUT_MAX];
	size_t i;

	last_n = imu_fifo_word(&f, w, r);
	T_ASSERT(last_n <= IMU_FIFO_OUT_MAX);
	for (i = 0; i < last_n && nout < MAX_OUT; i++)
		out[nout++] = r[i];
}

static void
lost(void)
{
	struct imu_record r[IMU_FIFO_OUT_MAX];
	size_t i;

	last_n = imu_fifo_lost(&f, r);
	for (i = 0; i < last_n && nout < MAX_OUT; i++)
		out[nout++] = r[i];
}

static void
feed_flush(void)
{
	struct imu_record r[IMU_FIFO_OUT_MAX];
	size_t i;

	last_n = imu_fifo_flush(&f, r);
	for (i = 0; i < last_n && nout < MAX_OUT; i++)
		out[nout++] = r[i];
}

static void
word_ts(unsigned int cnt, uint32_t ticks)
{
	uint8_t w[IMU_FIFO_WORD_LEN] = { 0 };

	w[0] = tag(TS, cnt);
	w[1] = (uint8_t)ticks;
	w[2] = (uint8_t)(ticks >> 8);
	w[3] = (uint8_t)(ticks >> 16);
	w[4] = (uint8_t)(ticks >> 24);
	w[6] = 0x44;
	feed(w);
}

static void
word_xyz(unsigned int sensor, unsigned int cnt, int16_t x, int16_t y, int16_t z)
{
	uint8_t w[IMU_FIFO_WORD_LEN];

	w[0] = tag(sensor, cnt);
	w[1] = (uint8_t)((uint16_t)x & 0xff);
	w[2] = (uint8_t)((uint16_t)x >> 8);
	w[3] = (uint8_t)((uint16_t)y & 0xff);
	w[4] = (uint8_t)((uint16_t)y >> 8);
	w[5] = (uint8_t)((uint16_t)z & 0xff);
	w[6] = (uint8_t)((uint16_t)z >> 8);
	feed(w);
}

static void
word_gyro(unsigned int cnt)
{
	word_xyz(GYRO, cnt, 1, 2, 3);
}

static void
word_accel(unsigned int cnt)
{
	word_xyz(ACCEL, cnt, 4, 5, 6);
}

/* Checks record i: kind, time in ticks of 25 us, and flags. */
static void
rec_is(size_t i, uint8_t kind, uint64_t ticks, uint8_t flags)
{
	if (!T_ASSERT(i < nout))
		return;
	if (!T_EQ_U32(out[i].kind, kind) ||
	    !T_EQ_U64(out[i].t_ns, ticks * NS_PER_TICK) ||
	    !T_EQ_U32(out[i].flags, flags))
		t_diag("record %zu", i);
}

/* The tag byte vectors of facts: kinds, TAG_CNT, parity. */
static void
test_tag_vectors(void)
{
	static const struct {
		uint8_t tag;
		uint8_t kind; /* 0: dropped */
		unsigned int cnt;
	} v[] = {
		{ 0x09, IMU_REC_GYRO, 0 },  /* two 1 bits */
		{ 0x11, IMU_REC_ACCEL, 0 }, /* two */
		{ 0x12, IMU_REC_ACCEL, 1 }, /* two */
		{ 0x0f, IMU_REC_GYRO, 3 },  /* four */
		{ 0x18, IMU_REC_TEMP, 0 },  /* two */
		{ 0x10, 0, 0 }, /* accel, TAG_CNT 0, one 1 bit: bad parity */
		{ 0x30, 0, 0 }, /* TAG_SENSOR 6: not a sensor we batch */
		{ 0x31, 0, 0 },
		{ 0x28, 0, 0 }, /* CFG-change (5): not enabled */
		{ 0x00, 0, 0 }, /* an empty FIFO reads as zeros */
	};
	uint8_t w[IMU_FIFO_WORD_LEN] = { 0 };
	size_t i;

	for (i = 0; i < T_NCASES(v); i++) {
		fresh();
		/* A timestamp word of the same slot, so the time is known. */
		word_ts(v[i].cnt, 1000);
		w[0] = v[i].tag;
		feed(w);
		if (v[i].kind == 0) {
			if (!T_EQ_U32(nout, 0) ||
			    !T_EQ_U32(f.stats.bad_words, 1))
				t_diag("tag %02x", v[i].tag);
			continue;
		}
		if (!T_EQ_U32(nout, 1) || !T_EQ_U32(out[0].kind, v[i].kind) ||
		    !T_EQ_U32(f.stats.bad_words, 0))
			t_diag("tag %02x", v[i].tag);
	}
}

/* facts: TIMESTAMP 00012345 with BDR 104 Hz is 21 45 23 01 00 00 44. */
static void
test_timestamp_vector(void)
{
	static const uint8_t ts[IMU_FIFO_WORD_LEN] = { 0x21, 0x45, 0x23, 0x01,
		0x00, 0x00, 0x44 };

	fresh();
	feed(ts);
	T_EQ_U32(nout, 0);
	word_gyro(0);
	rec_is(0, IMU_REC_GYRO, 0x12345, 0);
	T_EQ_U64(out[0].t_ns, 1864125000);
}

/* facts §5: units for each full scale; raw kept as the chip gave it. */
static void
test_units(void)
{
	struct imu_fifo_setup s = base_setup();

	s.accel_ug_per_lsb = 122; /* +-4 g */
	fresh_with(&s);
	word_ts(0, 1000);
	word_xyz(ACCEL, 0, 16384, -1, 0);
	T_EQ_I64(out[0].v[0], 1998848);
	T_EQ_I64(out[0].v[1], -122);
	T_EQ_I64(out[0].raw[0], 16384);
	T_EQ_I64(out[0].raw[1], -1);

	s.accel_ug_per_lsb = 61; /* +-2 g */
	fresh_with(&s);
	word_ts(0, 1000);
	word_xyz(ACCEL, 0, -1, 0, 1);
	T_EQ_I64(out[0].v[0], -61);
	T_EQ_I64(out[0].v[2], 61);

	s.gyro_udps_per_lsb = 4375; /* +-125 dps */
	fresh_with(&s);
	word_ts(0, 1000);
	word_xyz(GYRO, 0, 1, 2, -2);
	T_EQ_I64(out[0].v[0], 4);
	T_EQ_I64(out[0].v[1], 9);
	T_EQ_I64(out[0].v[2], -9);

	s.gyro_udps_per_lsb = 140000; /* +-4000 dps */
	fresh_with(&s);
	word_ts(0, 1000);
	word_xyz(GYRO, 0, 32767, 0, 0);
	T_EQ_I64(out[0].v[0], 4587380);

	s.gyro_udps_per_lsb = 70000; /* +-2000 dps */
	fresh_with(&s);
	word_ts(0, 1000);
	word_xyz(GYRO, 0, -32768, 0, 0);
	T_EQ_I64(out[0].v[0], -2293760);

	/* Temperature in X only; Y and Z of the word are not data. */
	fresh();
	word_ts(0, 1000);
	word_xyz(TEMP, 0, 0, 0x1234, 0x5678);
	word_xyz(TEMP, 0, 256, 0, 0);
	word_xyz(TEMP, 0, -512, 0, 0);
	word_xyz(TEMP, 0, 1, 0, 0);
	if (T_EQ_U32(nout, 4)) {
		T_EQ_I64(out[0].v[0], 25000);
		T_EQ_I64(out[1].v[0], 26000);
		T_EQ_I64(out[2].v[0], 23000);
		T_EQ_I64(out[3].v[0], 25004);
		T_EQ_I64(out[0].v[1], 0);
		T_EQ_I64(out[0].v[2], 0);
		T_EQ_I64(out[0].raw[1], 0);
		T_EQ_I64(out[0].raw[2], 0);
	}
}

/*
 * Three slots, the timestamp word first in each. Each data word comes out
 * at once with its slot's time.
 */
static void
test_order_ts_first(void)
{
	unsigned int c;

	fresh();
	for (c = 0; c < 3; c++) {
		word_ts(c, 1000 + SLOT_TICKS * c);
		T_EQ_U32(last_n, 0);
		word_gyro(c);
		T_EQ_U32(last_n, 1);
		word_accel(c);
		T_EQ_U32(last_n, 1);
	}
	word_xyz(TEMP, 2, 0, 0, 0);
	T_EQ_U32(nout, 7);
	for (c = 0; c < 3; c++) {
		rec_is(2 * c, IMU_REC_GYRO, 1000 + SLOT_TICKS * c, 0);
		rec_is(2 * c + 1, IMU_REC_ACCEL, 1000 + SLOT_TICKS * c, 0);
	}
	rec_is(6, IMU_REC_TEMP, 1000 + 2 * SLOT_TICKS, 0);
	T_EQ_U32(f.stats.t_est, 0);
	T_EQ_U32(f.stats.records, 7);
	T_EQ_U32(f.stats.words, 10);
}

/*
 * The same slots with the timestamp word last: the data words wait for
 * it and come out with it, in FIFO order.
 */
static void
test_order_ts_last(void)
{
	unsigned int c;

	fresh();
	for (c = 0; c < 3; c++) {
		word_gyro(c);
		T_EQ_U32(last_n, 0);
		word_accel(c);
		T_EQ_U32(last_n, 0);
		if (c == 2) {
			word_xyz(TEMP, 2, 0, 0, 0);
			T_EQ_U32(last_n, 0);
		}
		word_ts(c, 1000 + SLOT_TICKS * c);
		T_EQ_U32(last_n, c == 2 ? 3 : 2);
	}
	T_EQ_U32(nout, 7);
	for (c = 0; c < 3; c++) {
		rec_is(2 * c, IMU_REC_GYRO, 1000 + SLOT_TICKS * c, 0);
		rec_is(2 * c + 1, IMU_REC_ACCEL, 1000 + SLOT_TICKS * c, 0);
	}
	rec_is(6, IMU_REC_TEMP, 1000 + 2 * SLOT_TICKS, 0);
	T_EQ_U32(f.stats.t_est, 0);
}

/* A word with a bad tag parity is dropped; its neighbours are not. */
static void
test_parity_error(void)
{
	uint8_t w[IMU_FIFO_WORD_LEN] = { 0 };

	fresh();
	word_ts(0, 1000);
	word_gyro(0);
	w[0] = tag(ACCEL, 0) ^ 1;
	feed(w);
	T_EQ_U32(last_n, 0);
	word_ts(1, 1000 + SLOT_TICKS);
	word_gyro(1);
	word_accel(1);
	T_EQ_U32(f.stats.bad_words, 1);
	T_EQ_U32(f.stats.words, 6);
	T_EQ_U32(nout, 3);
	rec_is(0, IMU_REC_GYRO, 1000, 0);
	rec_is(1, IMU_REC_GYRO, 1000 + SLOT_TICKS, 0);
	rec_is(2, IMU_REC_ACCEL, 1000 + SLOT_TICKS, 0);

	/* A bad timestamp word: its slot is timed from the last good one. */
	fresh();
	word_ts(0, 1000);
	word_gyro(0);
	w[0] = tag(TS, 1) ^ 1;
	feed(w);
	word_gyro(1);
	feed_flush();
	T_EQ_U32(nout, 2);
	rec_is(1, IMU_REC_GYRO, 1000 + SLOT_TICKS, IMU_REC_T_EST);
}

/* Unknown sensors do not move the slot either. */
static void
test_unknown_tag(void)
{
	uint8_t w[IMU_FIFO_WORD_LEN] = { 0 };

	fresh();
	word_ts(0, 1000);
	w[0] = tag(6, 1);
	feed(w);
	w[0] = tag(0x1f, 2);
	feed(w);
	word_gyro(0);
	T_EQ_U32(f.stats.bad_words, 2);
	T_EQ_U32(nout, 1);
	rec_is(0, IMU_REC_GYRO, 1000, 0);
}

/* facts §5: FFFFFF00 then 00000010 is 1_00000010 ticks. */
static void
test_wrap(void)
{
	struct imu_fifo_setup s = base_setup();

	on_at(&s, 0xfffffe00);
	fresh_with(&s);
	word_ts(0, 0xffffff00);
	word_gyro(0);
	word_ts(1, 0x00000010);
	word_gyro(1);
	T_EQ_U32(nout, 2);
	T_EQ_U64(out[0].t_ns, 0xffffff00ULL * NS_PER_TICK);
	T_EQ_U64(out[1].t_ns, 107374182800000ULL);
	T_EQ_U32(out[1].flags, 0);
}

/* facts §5: 40000 ticks with FREQ_FINE +10 and -10. */
static void
test_freq_fine(void)
{
	struct imu_fifo_setup s = base_setup();

	s.freq_fine = 10;
	fresh_with(&s);
	word_ts(0, 40000);
	word_gyro(0);
	T_EQ_U64(out[0].t_ns, 985221675);

	s.freq_fine = -10;
	fresh_with(&s);
	word_ts(0, 40000);
	word_gyro(0);
	T_EQ_U64(out[0].t_ns, 1015228426);

	s.freq_fine = 0;
	fresh_with(&s);
	word_ts(0, 40000);
	word_gyro(0);
	T_EQ_U64(out[0].t_ns, 1000000000);
}

/*
 * One timestamp word every 8 slots: the slots between are timed at the
 * batch rate and flagged, in either word order.
 */
static void
decimation(bool ts_last)
{
	unsigned int k;

	fresh();
	for (k = 0; k <= 8; k++) {
		if ((k == 0 || k == 8) && !ts_last)
			word_ts(k & 3, 1000 + SLOT_TICKS * k);
		word_gyro(k & 3);
		word_accel(k & 3);
		if ((k == 0 || k == 8) && ts_last)
			word_ts(k & 3, 1000 + SLOT_TICKS * k);
	}
	feed_flush();
	if (!T_EQ_U32(nout, 18))
		return;
	for (k = 0; k <= 8; k++) {
		uint8_t fl = k == 0 || k == 8 ? 0 : IMU_REC_T_EST;

		rec_is(2 * k, IMU_REC_GYRO, 1000 + SLOT_TICKS * k, fl);
		rec_is(2 * k + 1, IMU_REC_ACCEL, 1000 + SLOT_TICKS * k, fl);
	}
	T_EQ_U32(f.stats.t_est, 14);
}

static void
test_decimation_8(void)
{
	decimation(false);
	decimation(true);
}

/*
 * Settling: the accelerometer 1400 ticks (35 ms, DS Table 4) and the
 * gyroscope 2800 ticks (70 ms, AN5296 Table 45 note) after turn-on. The
 * temperature shares the accelerometer's time: on the chip its first
 * word read low (M9).
 */
static void
test_settling(void)
{
	static const struct {
		uint32_t ticks;
		uint8_t xl, g;
	} v[] = {
		{ 100, IMU_REC_SETTLING, IMU_REC_SETTLING },
		{ 1399, IMU_REC_SETTLING, IMU_REC_SETTLING },
		{ 1400, 0, IMU_REC_SETTLING },
		{ 2799, 0, IMU_REC_SETTLING },
		{ 2800, 0, 0 },
	};
	struct imu_fifo_setup s = base_setup();
	size_t i;

	s.on_ticks = 0;
	s.xl_settle_end = 1400;
	s.g_settle_end = 2800;
	fresh_with(&s);
	for (i = 0; i < T_NCASES(v); i++) {
		word_ts(i & 3, v[i].ticks);
		word_gyro(i & 3);
		word_accel(i & 3);
		word_xyz(TEMP, i & 3, 0, 0, 0);
		rec_is(3 * i, IMU_REC_GYRO, v[i].ticks, v[i].g);
		rec_is(3 * i + 1, IMU_REC_ACCEL, v[i].ticks, v[i].xl);
		rec_is(3 * i + 2, IMU_REC_TEMP, v[i].ticks, v[i].xl);
	}

	/* The ends are counter values: they may lie past a wrap. */
	s.on_ticks = 0xfffffc00;
	s.xl_settle_end = 0xfffffc00 + 1400;
	s.g_settle_end = 0xfffffc00 + 2800;
	fresh_with(&s);
	word_ts(0, 0xffffff00);
	word_accel(0);
	word_ts(1, 0x00000200);
	word_accel(1);
	rec_is(0, IMU_REC_ACCEL, 0xffffff00, IMU_REC_SETTLING);
	T_EQ_U32(out[1].flags, 0);
}

/* An overrun flags the next record only. */
static void
test_lost(void)
{
	fresh();
	word_ts(0, 1000);
	word_gyro(0);
	lost();
	T_EQ_U32(last_n, 0);
	word_ts(1, 1000 + SLOT_TICKS);
	word_accel(1);
	word_gyro(1);
	T_EQ_U32(nout, 3);
	T_EQ_U32(out[0].flags, 0);
	rec_is(1, IMU_REC_ACCEL, 1000 + SLOT_TICKS, IMU_REC_LOST);
	T_EQ_U32(out[2].flags, 0);
}

/*
 * After an overrun the words before the next timestamp word are timed
 * back from it, not on from the last one before the loss, however far
 * TAG_CNT went round. Words held from before the loss come out first,
 * without the flag.
 */
static void
test_lost_timed_back(void)
{
	fresh();
	word_ts(0, 1000);
	word_gyro(0);
	word_accel(1); /* held: slot 1 has no timestamp word yet */
	lost();
	T_EQ_U32(last_n, 1);
	rec_is(1, IMU_REC_ACCEL, 1000 + SLOT_TICKS, IMU_REC_T_EST);
	/* Many slots later; TAG_CNT shows two. */
	word_accel(3);
	T_EQ_U32(last_n, 0);
	word_xyz(TEMP, 3, 0, 0, 0);
	T_EQ_U32(last_n, 0);
	word_ts(0, 50000);
	T_EQ_U32(last_n, 2);
	word_gyro(0);
	word_accel(0);
	T_EQ_U32(nout, 6);
	rec_is(2, IMU_REC_ACCEL, 50000 - SLOT_TICKS,
	    IMU_REC_LOST | IMU_REC_T_EST);
	rec_is(3, IMU_REC_TEMP, 50000 - SLOT_TICKS, IMU_REC_T_EST);
	rec_is(4, IMU_REC_GYRO, 50000, 0);
	rec_is(5, IMU_REC_ACCEL, 50000, 0);

	/*
	 * A loss of a whole number of TAG_CNT rounds: the slot number looks
	 * the same as the last timestamp word's, but its time is not.
	 */
	fresh();
	word_ts(0, 1000);
	word_gyro(0);
	lost();
	word_accel(0);
	T_EQ_U32(last_n, 0);
	word_ts(1, 9000);
	T_EQ_U32(nout, 2);
	rec_is(1, IMU_REC_ACCEL, 9000 - SLOT_TICKS,
	    IMU_REC_LOST | IMU_REC_T_EST);

	/* Timed back past counter 0: 0, and then only up. */
	fresh();
	lost();
	word_gyro(0);
	word_gyro(1);
	word_ts(2, 100);
	T_EQ_U32(nout, 2);
	T_EQ_U64(out[0].t_ns, 0);
	T_EQ_U32(out[0].flags, IMU_REC_LOST | IMU_REC_T_EST);
	T_EQ_U64(out[1].t_ns, 1);
	T_EQ_U32(out[1].flags, IMU_REC_T_EST);
}

/*
 * After a re-init the counter starts again near 0. Sensor time goes on
 * from the last record plus the host time in between, and the first
 * record says what happened.
 */
static void
test_restart_offset(void)
{
	struct imu_fifo_setup s = base_setup();

	fresh();
	imu_fifo_now(&f, 5000000000ULL);
	word_ts(0, 40000);
	word_gyro(0);
	rec_is(0, IMU_REC_GYRO, 40000, 0); /* 1 s */

	/* Sensors on again 2 s of host time after that record was read. */
	on_at(&s, 100);
	s.on_host_ns = 7000000000ULL;
	s.flags = IMU_REC_LOST | IMU_REC_RESTART;
	imu_fifo_setup(&f, &s);
	imu_fifo_now(&f, 7100000000ULL);
	word_ts(0, 100 + SLOT_TICKS);
	word_gyro(0);
	word_accel(0);
	T_EQ_U32(nout, 3);
	T_EQ_U64(out[1].t_ns, 3000000000ULL + SLOT_TICKS * NS_PER_TICK);
	T_EQ_U32(out[1].flags, IMU_REC_LOST | IMU_REC_RESTART);
	T_EQ_U64(out[2].t_ns, out[1].t_ns);
	T_EQ_U32(out[2].flags, 0);

	/* A host clock that seems to go back counts as no time at all. */
	on_at(&s, 50);
	s.on_host_ns = 1000;
	s.flags = 0;
	imu_fifo_setup(&f, &s);
	word_ts(0, 50 + 10);
	word_accel(0);
	T_EQ_U64(out[3].t_ns, out[2].t_ns + 10 * NS_PER_TICK);

	/* The first run of all starts the time base at counter 0. */
	on_at(&s, 100);
	s.on_host_ns = 9000000000ULL;
	fresh_with(&s);
	word_ts(0, 500);
	word_gyro(0);
	rec_is(0, IMU_REC_GYRO, 500, 0);
}

/*
 * A counter value read now maps to the records' time base: after a
 * restart offset, across a wrap of the 32-bit counter, and before the
 * first word of a run.
 */
static void
test_time_now(void)
{
	struct imu_fifo_setup s = base_setup();

	fresh();
	imu_fifo_now(&f, 5000000000ULL);
	word_ts(0, 40000);
	word_gyro(0);
	T_EQ_U64(imu_fifo_time_ns(&f, 40010), 40010ULL * NS_PER_TICK);

	/* The restart of test_restart_offset: the base moved to +2 s. */
	on_at(&s, 100);
	s.on_host_ns = 7000000000ULL;
	imu_fifo_setup(&f, &s);
	T_EQ_U64(imu_fifo_time_ns(&f, 100), 3000000000ULL);
	imu_fifo_now(&f, 7100000000ULL);
	word_ts(0, 100 + SLOT_TICKS);
	word_gyro(0);
	T_EQ_U64(imu_fifo_time_ns(&f, 100 + SLOT_TICKS + 10),
	    out[1].t_ns + 10 * NS_PER_TICK);

	/* Near the top of the counter, a small value has wrapped. */
	on_at(&s, 0xfffffff0u);
	fresh_with(&s);
	word_ts(0, 0xfffffff8u);
	word_gyro(0);
	T_EQ_U64(imu_fifo_time_ns(&f, 8), (0x100000000ULL + 8) * NS_PER_TICK);
	T_EQ_U64(imu_fifo_time_ns(&f, 0xfffffffcu),
	    0xfffffffcULL * NS_PER_TICK);
}

/*
 * A reconfiguration keeps the counter: times go on unchanged, the slot
 * time follows the new rate, and the first record is flagged.
 */
static void
test_reconfig_continues(void)
{
	struct imu_fifo_setup s = base_setup();

	fresh();
	word_ts(0, 10000);
	word_gyro(0);
	s.restart = false;
	on_at(&s, 10500);
	s.slot_ticks = SLOT_TICKS / 2; /* 208 Hz */
	s.flags = IMU_REC_CONFIG;
	imu_fifo_setup(&f, &s);
	word_ts(0, 10700);
	word_gyro(0);
	word_gyro(1);
	feed_flush();
	T_EQ_U32(nout, 3);
	rec_is(1, IMU_REC_GYRO, 10700, IMU_REC_CONFIG);
	rec_is(2, IMU_REC_GYRO, 10700 + SLOT_TICKS / 2, IMU_REC_T_EST);

	/* Across a wrap of the counter. */
	s = base_setup();
	on_at(&s, 0xffffff00);
	fresh_with(&s);
	word_ts(0, 0xffffff80);
	word_gyro(0);
	s.restart = false;
	on_at(&s, 0x00000100);
	imu_fifo_setup(&f, &s);
	word_ts(0, 0x00000200);
	word_gyro(0);
	T_EQ_U64(out[1].t_ns, 0x100000200ULL * NS_PER_TICK);
}

/*
 * A new run starts the slots again, drops words still held, forgets an
 * old loss, and keeps flags no record has carried yet.
 */
static void
test_setup_between_runs(void)
{
	struct imu_fifo_setup s = base_setup();

	fresh();
	word_ts(0, 1000);
	word_gyro(0);
	word_gyro(1);
	feed_flush();
	T_EQ_U32(nout, 2);
	/* Held at the set-up: dropped. */
	word_accel(1);
	s.restart = false;
	on_at(&s, 20000);
	s.flags = IMU_REC_CONFIG;
	imu_fifo_setup(&f, &s);
	feed_flush();
	T_EQ_U32(last_n, 0);
	/* TAG_CNT 0 after TAG_CNT 1 is the first slot, not three on. */
	word_gyro(0);
	feed_flush();
	rec_is(2, IMU_REC_GYRO, 20000 + SLOT_TICKS,
	    IMU_REC_CONFIG | IMU_REC_T_EST);

	/* A loss just before the set-up: its flag stays, its hold does not. */
	lost();
	s.flags = IMU_REC_CONFIG;
	on_at(&s, 30000);
	imu_fifo_setup(&f, &s);
	word_gyro(0);
	word_gyro(1);
	T_EQ_U32(last_n, 1);
	rec_is(3, IMU_REC_GYRO, 30000 + SLOT_TICKS,
	    IMU_REC_LOST | IMU_REC_CONFIG | IMU_REC_T_EST);
}

/*
 * The re-init offset starts from the latest record of any kind, even when
 * a record timed back after a loss came out last.
 */
static void
test_restart_from_latest(void)
{
	struct imu_fifo_setup s = base_setup();

	fresh();
	imu_fifo_now(&f, 1000);
	word_ts(0, 5000);
	word_gyro(0);
	lost();
	word_accel(1);
	word_ts(3, 5100);
	T_EQ_U32(nout, 2);
	rec_is(1, IMU_REC_ACCEL, 5100 - 2 * SLOT_TICKS,
	    IMU_REC_LOST | IMU_REC_T_EST);
	/* The latest record is the gyroscope's at 5000, not this one. */
	on_at(&s, 0);
	s.on_host_ns = 1000;
	imu_fifo_setup(&f, &s);
	word_ts(0, 100);
	word_gyro(0);
	rec_is(2, IMU_REC_GYRO, 5000 + 100, 0);
}

/* Held words come out with an estimate when flushed. */
static void
test_flush(void)
{
	struct imu_fifo_setup s = base_setup();

	on_at(&s, 1000);
	fresh_with(&s);
	word_gyro(0);
	word_accel(0);
	T_EQ_U32(nout, 0);
	feed_flush();
	T_EQ_U32(last_n, 2);
	/* No timestamp word yet: the first slot is one slot after on. */
	rec_is(0, IMU_REC_GYRO, 1000 + SLOT_TICKS, IMU_REC_T_EST);
	rec_is(1, IMU_REC_ACCEL, 1000 + SLOT_TICKS, IMU_REC_T_EST);
	feed_flush();
	T_EQ_U32(last_n, 0);

	/* More words of one slot than can be held: the oldest go first. */
	fresh_with(&s);
	word_gyro(0);
	word_accel(0);
	word_xyz(TEMP, 0, 0, 0, 0);
	T_EQ_U32(last_n, 0);
	word_gyro(0);
	T_EQ_U32(last_n, 3);
	feed_flush();
	T_EQ_U32(nout, 4);
	T_EQ_U32(out[3].kind, IMU_REC_GYRO);
	T_ASSERT(out[3].t_ns > out[0].t_ns);
}

/*
 * An estimate that runs past the next timestamp word (a batch rate a
 * little slower than assumed) must not make time go back.
 */
static void
test_monotonic(void)
{
	fresh();
	word_ts(0, 1000);
	word_gyro(0);
	word_gyro(1); /* estimated at 1384 */
	word_ts(2, 1300);
	word_gyro(2);
	T_EQ_U32(nout, 3);
	rec_is(1, IMU_REC_GYRO, 1000 + SLOT_TICKS, IMU_REC_T_EST);
	T_EQ_U64(out[2].t_ns, out[1].t_ns + 1);
	T_EQ_U32(out[2].flags, IMU_REC_T_EST);
	/* Each kind keeps its own order. */
	word_accel(2);
	rec_is(3, IMU_REC_ACCEL, 1300, 0);
}

/* TAG_CNT steps by more than one after lost words. */
static void
test_slot_skip(void)
{
	fresh();
	word_ts(0, 1000);
	word_gyro(0);
	word_gyro(2);
	feed_flush();
	rec_is(1, IMU_REC_GYRO, 1000 + 2 * SLOT_TICKS, IMU_REC_T_EST);
	/* 3 -> 0 is one step. */
	fresh();
	word_ts(3, 1000);
	word_gyro(3);
	word_gyro(0);
	feed_flush();
	rec_is(1, IMU_REC_GYRO, 1000 + SLOT_TICKS, IMU_REC_T_EST);
}

static const struct t_case cases[] = {
	T_CASE(test_tag_vectors),
	T_CASE(test_timestamp_vector),
	T_CASE(test_units),
	T_CASE(test_order_ts_first),
	T_CASE(test_order_ts_last),
	T_CASE(test_parity_error),
	T_CASE(test_unknown_tag),
	T_CASE(test_wrap),
	T_CASE(test_freq_fine),
	T_CASE(test_decimation_8),
	T_CASE(test_settling),
	T_CASE(test_lost),
	T_CASE(test_lost_timed_back),
	T_CASE(test_restart_offset),
	T_CASE(test_time_now),
	T_CASE(test_reconfig_continues),
	T_CASE(test_setup_between_runs),
	T_CASE(test_restart_from_latest),
	T_CASE(test_flush),
	T_CASE(test_monotonic),
	T_CASE(test_slot_skip),
};

int
main(void)
{
	return (t_main(cases, T_NCASES(cases)));
}
