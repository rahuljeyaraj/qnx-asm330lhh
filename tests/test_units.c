/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Tests of the part table, the unit conversions and the record layout.
 * The expected values are worked out by hand from the register codes and
 * sensitivities in the ASM330LHH datasheet (CTRL1_XL, CTRL2_G,
 * FIFO_CTRL4, Table 3, Table 4 notes) and the timestamp formula in
 * AN5296 §6, not computed with the code under test.
 */

#include <errno.h>
#include <stddef.h>
#include <stdint.h>

#include "imu.h"
#include "imu_part.h"
#include "t.h"

static const struct imu_part *const part = &imu_part_asm330lhh;

static void
test_record_layout(void)
{
	T_EQ_U32(sizeof(struct imu_record), 32);
	T_EQ_U32(offsetof(struct imu_record, t_ns), 0);
	T_EQ_U32(offsetof(struct imu_record, seq), 8);
	T_EQ_U32(offsetof(struct imu_record, kind), 12);
	T_EQ_U32(offsetof(struct imu_record, flags), 13);
	T_EQ_U32(offsetof(struct imu_record, raw), 14);
	T_EQ_U32(offsetof(struct imu_record, v), 20);
}

/*
 * The devctl structures are part of the interface too: no padding the
 * compiler could place differently, 64-bit fields on 8-byte offsets.
 */
static void
test_devctl_layout(void)
{
	T_EQ_U32(sizeof(struct imu_config), 28);
	T_EQ_U32(sizeof(struct imu_selftest), 44);
	T_EQ_U32(sizeof(struct imu_info), 128);
	T_EQ_U32(offsetof(struct imu_info, backend), 68);
	T_EQ_U32(offsetof(struct imu_info, config), 84);
	T_EQ_U32(offsetof(struct imu_info, ring_size), 124);
	T_EQ_U32(sizeof(struct imu_stats), 80);
	T_EQ_U32(offsetof(struct imu_stats, records), 8);
	T_EQ_U32(offsetof(struct imu_stats, configs), 60);
	T_EQ_U32(offsetof(struct imu_stats, fd_records), 64);
	T_EQ_U32(offsetof(struct imu_stats, fd_lost), 72);
	T_EQ_U32(sizeof(struct imu_time_sync), 32);
	T_EQ_U32(offsetof(struct imu_time_sync, sensor_ns), 8);
	T_EQ_U32(offsetof(struct imu_time_sync, mono_after_ns), 24);
}

static void
test_odr_lookup(void)
{
	/* ODR coefficients: 6667 Hz / rate, a power of two (AN5296 §6). */
	static const struct {
		uint32_t mhz;
		uint8_t code;
		uint32_t coeff;
	} want[] = {
		{ 12500, 1, 512 },
		{ 26000, 2, 256 },
		{ 52000, 3, 128 },
		{ 104000, 4, 64 },
		{ 208000, 5, 32 },
		{ 416000, 6, 16 },
	};
	static const uint32_t bad[] = { 0, 1600, 12000, 100000, 104001, 833000,
		1667000, 6667000 };
	const struct imu_odr *odr;
	size_t i;

	T_EQ_U32(part->nodr, T_NCASES(want));
	for (i = 0; i < T_NCASES(want); i++) {
		odr = NULL;
		if (!T_EQ_U32(imu_part_odr(part, want[i].mhz, &odr), 0) ||
		    !T_ASSERT(odr != NULL)) {
			t_diag("%u mHz", (unsigned)want[i].mhz);
			continue;
		}
		T_EQ_U32(odr->mhz, want[i].mhz);
		T_EQ_U32(odr->code, want[i].code);
		T_EQ_U32(odr->coeff, want[i].coeff);
	}
	for (i = 0; i < T_NCASES(bad); i++) {
		odr = NULL;
		if (!T_EQ_U32(imu_part_odr(part, bad[i], &odr), EINVAL))
			t_diag("%u mHz", (unsigned)bad[i]);
		T_ASSERT(odr == NULL);
	}
}

static void
test_accel_fs_lookup(void)
{
	static const struct imu_fs want[] = {
		{ 2, 0, 61 },
		{ 4, 2, 122 },
		{ 8, 3, 244 },
		{ 16, 1, 488 },
	};
	static const uint32_t bad[] = { 0, 1, 3, 6, 32 };
	const struct imu_fs *fs;
	size_t i;

	T_EQ_U32(part->naccel_fs, T_NCASES(want));
	for (i = 0; i < T_NCASES(want); i++) {
		fs = NULL;
		if (!T_EQ_U32(imu_part_accel_fs(part, want[i].range, &fs), 0) ||
		    !T_ASSERT(fs != NULL)) {
			t_diag("+/-%u g", (unsigned)want[i].range);
			continue;
		}
		T_EQ_U32(fs->range, want[i].range);
		T_EQ_U32(fs->code, want[i].code);
		T_EQ_U32(fs->per_lsb, want[i].per_lsb);
	}
	for (i = 0; i < T_NCASES(bad); i++) {
		fs = NULL;
		if (!T_EQ_U32(imu_part_accel_fs(part, bad[i], &fs), EINVAL))
			t_diag("+/-%u g", (unsigned)bad[i]);
		T_ASSERT(fs == NULL);
	}
}

static void
test_gyro_fs_lookup(void)
{
	static const struct imu_fs want[] = {
		{ 125, 2, 4375 },
		{ 250, 0, 8750 },
		{ 500, 4, 17500 },
		{ 1000, 8, 35000 },
		{ 2000, 12, 70000 },
		{ 4000, 1, 140000 },
	};
	static const uint32_t bad[] = { 0, 1, 245, 400, 8000 };
	const struct imu_fs *fs;
	size_t i;

	T_EQ_U32(part->ngyro_fs, T_NCASES(want));
	for (i = 0; i < T_NCASES(want); i++) {
		fs = NULL;
		if (!T_EQ_U32(imu_part_gyro_fs(part, want[i].range, &fs), 0) ||
		    !T_ASSERT(fs != NULL)) {
			t_diag("+/-%u dps", (unsigned)want[i].range);
			continue;
		}
		T_EQ_U32(fs->range, want[i].range);
		T_EQ_U32(fs->code, want[i].code);
		T_EQ_U32(fs->per_lsb, want[i].per_lsb);
	}
	for (i = 0; i < T_NCASES(bad); i++) {
		fs = NULL;
		if (!T_EQ_U32(imu_part_gyro_fs(part, bad[i], &fs), EINVAL))
			t_diag("+/-%u dps", (unsigned)bad[i]);
		T_ASSERT(fs == NULL);
	}
}

static void
test_temp_batch_lookup(void)
{
	static const struct {
		uint32_t mhz;
		uint8_t code;
	} want[] = {
		{ 0, 0 },
		{ 1600, 1 },
		{ 12500, 2 },
		{ 52000, 3 },
	};
	static const uint32_t bad[] = { 1, 1000, 1500, 26000, 104000 };
	const struct imu_odr *odr;
	size_t i;

	T_EQ_U32(part->ntemp_batch, T_NCASES(want));
	for (i = 0; i < T_NCASES(want); i++) {
		odr = NULL;
		if (!T_EQ_U32(imu_part_temp_batch(part, want[i].mhz, &odr),
			0) ||
		    !T_ASSERT(odr != NULL)) {
			t_diag("%u mHz", (unsigned)want[i].mhz);
			continue;
		}
		T_EQ_U32(odr->mhz, want[i].mhz);
		T_EQ_U32(odr->code, want[i].code);
	}
	for (i = 0; i < T_NCASES(bad); i++) {
		odr = NULL;
		if (!T_EQ_U32(imu_part_temp_batch(part, bad[i], &odr), EINVAL))
			t_diag("%u mHz", (unsigned)bad[i]);
		T_ASSERT(odr == NULL);
	}
}

static void
test_ts_dec_lookup(void)
{
	static const struct imu_ts_dec want[] = {
		{ 1, 1 },
		{ 8, 2 },
		{ 32, 3 },
	};
	static const uint32_t bad[] = { 0, 2, 4, 16, 64 };
	const struct imu_ts_dec *dec;
	size_t i;

	T_EQ_U32(part->nts_dec, T_NCASES(want));
	for (i = 0; i < T_NCASES(want); i++) {
		dec = NULL;
		if (!T_EQ_U32(imu_part_ts_dec(part, want[i].slots, &dec), 0) ||
		    !T_ASSERT(dec != NULL)) {
			t_diag("every %u slots", (unsigned)want[i].slots);
			continue;
		}
		T_EQ_U32(dec->slots, want[i].slots);
		T_EQ_U32(dec->code, want[i].code);
	}
	for (i = 0; i < T_NCASES(bad); i++) {
		dec = NULL;
		if (!T_EQ_U32(imu_part_ts_dec(part, bad[i], &dec), EINVAL))
			t_diag("every %u slots", (unsigned)bad[i]);
		T_ASSERT(dec == NULL);
	}
}

static void
test_who_am_i(void)
{
	T_EQ_U32(part->who_am_i, 0x6b);
}

/* The scale factors come from the table, so a wrong entry shows here. */
static const struct imu_fs *
accel_fs(uint32_t g)
{
	const struct imu_fs *fs;

	if (imu_part_accel_fs(part, g, &fs) != 0)
		return (NULL);
	return (fs);
}

static const struct imu_fs *
gyro_fs(uint32_t dps)
{
	const struct imu_fs *fs;

	if (imu_part_gyro_fs(part, dps, &fs) != 0)
		return (NULL);
	return (fs);
}

static void
test_accel_ug(void)
{
	const struct imu_fs *fs4, *fs2, *fs16;

	fs4 = accel_fs(4);
	fs2 = accel_fs(2);
	fs16 = accel_fs(16);
	if (!T_ASSERT(fs4 != NULL && fs2 != NULL && fs16 != NULL))
		return;
	T_EQ_I64(imu_accel_ug(16384, fs4->per_lsb), 1998848);
	T_EQ_I64(imu_accel_ug(-1, fs2->per_lsb), -61);
	T_EQ_I64(imu_accel_ug(0, fs2->per_lsb), 0);
	/* The extremes fit in 32 bits. */
	T_EQ_I64(imu_accel_ug(32767, fs16->per_lsb), 15990296);
	T_EQ_I64(imu_accel_ug(-32768, fs16->per_lsb), -15990784);
}

static void
test_gyro_mdps(void)
{
	const struct imu_fs *fs125, *fs2000, *fs4000;

	fs125 = gyro_fs(125);
	fs2000 = gyro_fs(2000);
	fs4000 = gyro_fs(4000);
	if (!T_ASSERT(fs125 != NULL && fs2000 != NULL && fs4000 != NULL))
		return;
	/* 4.375 -> 4, 8.75 -> 9, -8.75 -> -9: half away from zero. */
	T_EQ_I64(imu_gyro_mdps(1, fs125->per_lsb), 4);
	T_EQ_I64(imu_gyro_mdps(2, fs125->per_lsb), 9);
	T_EQ_I64(imu_gyro_mdps(-2, fs125->per_lsb), -9);
	T_EQ_I64(imu_gyro_mdps(-1, fs125->per_lsb), -4);
	T_EQ_I64(imu_gyro_mdps(0, fs125->per_lsb), 0);
	/* 32767 * 140000 udps needs more than 32 bits. */
	T_EQ_I64(imu_gyro_mdps(32767, fs4000->per_lsb), 4587380);
	T_EQ_I64(imu_gyro_mdps(-32768, fs2000->per_lsb), -2293760);
}

static void
test_temp_mc(void)
{
	T_EQ_I64(imu_temp_mc(0), 25000);
	T_EQ_I64(imu_temp_mc(256), 26000);
	T_EQ_I64(imu_temp_mc(-512), 23000);
	/* 1000 / 256 = 3.906 -> 4. */
	T_EQ_I64(imu_temp_mc(1), 25004);
	T_EQ_I64(imu_temp_mc(-1), 24996);
	/* 16 * 1000 / 256 = 62.5: half away from 25 degrees. */
	T_EQ_I64(imu_temp_mc(16), 25063);
	T_EQ_I64(imu_temp_mc(-16), 24937);
}

static void
test_ts_unwrap(void)
{
	T_EQ_U64(imu_ts_unwrap(0xffffff00, 0x00000010), 0x100000010ULL);
	T_EQ_U64(imu_ts_unwrap(0x100000010ULL, 0x00000020), 0x100000020ULL);
	T_EQ_U64(imu_ts_unwrap(0, 0), 0);
	T_EQ_U64(imu_ts_unwrap(0x12345, 0x12345), 0x12345);
	T_EQ_U64(imu_ts_unwrap(0x2fffffffeULL, 0xffffffff), 0x2ffffffffULL);
	T_EQ_U64(imu_ts_unwrap(0x2ffffffffULL, 0), 0x300000000ULL);
}

static void
test_ts_ns(void)
{
	/* 40000 ticks of 25 us is one second. */
	T_EQ_U64(imu_ts_ns(40000, 0), 1000000000ULL);
	T_EQ_U64(imu_ts_ns(1, 0), 25000);
	T_EQ_U64(imu_ts_ns(0, 0), 0);
	/* One tick: 25e9 / 1015000 = 24630.5; 25e9 / 985000 = 25380.7. */
	T_EQ_U64(imu_ts_ns(1, 10), 24631);
	T_EQ_U64(imu_ts_ns(1, -10), 25381);
	T_EQ_U64(imu_ts_ns(40000, 10), 985221675ULL);
	T_EQ_U64(imu_ts_ns(1000000, 10), 24630541872ULL);
	T_EQ_U64(imu_ts_ns(1000000, -10), 25380710660ULL);
	/* The ends of the INTERNAL_FREQ_FINE range. */
	T_EQ_U64(imu_ts_ns(1, 127), 21000);
	T_EQ_U64(imu_ts_ns(1, -128), 30941);
	/* After the 32-bit counter wrapped once (the unwrap vector). */
	T_EQ_U64(imu_ts_ns(0x100000010ULL, 0), 107374182800000ULL);
	/* 1000 wraps, about 3.4 years: far past a 64-bit ticks * 25e9. */
	T_EQ_U64(imu_ts_ns(4294967296000ULL, -128), 132888839603960396ULL);
}

static const struct t_case cases[] = {
	T_CASE(test_record_layout),
	T_CASE(test_devctl_layout),
	T_CASE(test_odr_lookup),
	T_CASE(test_accel_fs_lookup),
	T_CASE(test_gyro_fs_lookup),
	T_CASE(test_temp_batch_lookup),
	T_CASE(test_ts_dec_lookup),
	T_CASE(test_who_am_i),
	T_CASE(test_accel_ug),
	T_CASE(test_gyro_mdps),
	T_CASE(test_temp_mc),
	T_CASE(test_ts_unwrap),
	T_CASE(test_ts_ns),
};

int
main(void)
{
	return (t_main(cases, T_NCASES(cases)));
}
