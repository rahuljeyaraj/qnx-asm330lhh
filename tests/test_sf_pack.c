/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Tests of the sensor service plug-in's packer (plugin/imu_sf_pack.c):
 * unit conversions, pairing of the two records of a slot in either
 * order and across calls, slots with one record, LOST, RESTART and
 * SETTLING records, and the wait for the first temperature.
 */

#include <string.h>

#include "imu.h"
#include "imu_sf_pack.h"
#include "t.h"

#define MAX_RECS 16

static struct imu_record recs[MAX_RECS];
static size_t nrecs;
static struct imu_sf_sample out[MAX_RECS / 2 + 1];
static struct imu_sf_pack pack;

static void
fresh(bool need_temp)
{
	memset(recs, 0, sizeof(recs));
	memset(out, 0, sizeof(out));
	nrecs = 0;
	imu_sf_pack_init(&pack, need_temp);
}

static void
rec(uint8_t kind, uint64_t t_ns, uint8_t flags, int32_t x, int32_t y, int32_t z)
{
	struct imu_record *r = &recs[nrecs++];

	memset(r, 0, sizeof(*r));
	r->t_ns = t_ns;
	r->seq = (uint32_t)nrecs;
	r->kind = kind;
	r->flags = flags;
	r->v[0] = x;
	r->v[1] = y;
	r->v[2] = z;
}

/* Feeds the records collected so far and starts a new batch. */
static size_t
feed(void)
{
	size_t n;

	n = imu_sf_pack_add(&pack, recs, nrecs, out);
	nrecs = 0;
	return (n);
}

static bool
near(double got, double want)
{
	double d = got - want;

	return (d < 1e-9 && d > -1e-9);
}

static void
test_accel_units(void)
{
	/* 1 g is 9806.65 mm/s^2. */
	T_EQ_I64(imu_sf_ug_to_mm_s2(1000000), 9807);
	T_EQ_I64(imu_sf_ug_to_mm_s2(-1000000), -9807);
	T_EQ_I64(imu_sf_ug_to_mm_s2(0), 0);
	/* 51 ug is 0.50014 mm/s^2, 50 ug 0.49033. */
	T_EQ_I64(imu_sf_ug_to_mm_s2(51), 1);
	T_EQ_I64(imu_sf_ug_to_mm_s2(50), 0);
	T_EQ_I64(imu_sf_ug_to_mm_s2(-51), -1);
	/* 16 g, the largest full scale. */
	T_EQ_I64(imu_sf_ug_to_mm_s2(16000000), 156906);
	T_EQ_I64(imu_sf_ug_to_mm_s2(INT32_MIN), -21059621);
}

static void
test_gyro_units(void)
{
	T_ASSERT(near(imu_sf_mdps_to_rad_s(0), 0.0));
	T_ASSERT(near(imu_sf_mdps_to_rad_s(180000), 3.14159265358979323846));
	T_ASSERT(near(imu_sf_mdps_to_rad_s(-90000), -1.57079632679489661923));
	T_ASSERT(near(imu_sf_mdps_to_rad_s(4000000), 69.8131700797731830));
	T_ASSERT(near(imu_sf_mdps_to_rad_s(1), 1.74532925199432957e-5));
}

static void
test_temp_units(void)
{
	T_EQ_I64(imu_sf_mc_to_c(25000), 25);
	T_EQ_I64(imu_sf_mc_to_c(25499), 25);
	T_EQ_I64(imu_sf_mc_to_c(25500), 26);
	T_EQ_I64(imu_sf_mc_to_c(-499), 0);
	T_EQ_I64(imu_sf_mc_to_c(-500), -1);
	T_EQ_I64(imu_sf_mc_to_c(-40000), -40);
}

static void
test_pair_accel_first(void)
{
	fresh(false);
	rec(IMU_REC_ACCEL, 1000, 0, 0, 0, 1000000);
	rec(IMU_REC_GYRO, 1000, 0, 0, 0, 90000);
	if (!T_EQ_U64(feed(), 1))
		return;
	T_EQ_U64(out[0].t_ns, 1000);
	T_EQ_I64(out[0].accel_mm_s2[0], 0);
	T_EQ_I64(out[0].accel_mm_s2[2], 9807);
	T_ASSERT(near(out[0].gyro_rad_s[2], 1.57079632679489661923));
	T_ASSERT(!out[0].gap);
	T_EQ_U32(pack.half_slots, 0);
}

static void
test_pair_gyro_first(void)
{
	fresh(false);
	rec(IMU_REC_GYRO, 2000, 0, 1000, 2000, 3000);
	rec(IMU_REC_ACCEL, 2000, 0, 10000, 20000, 30000);
	if (!T_EQ_U64(feed(), 1))
		return;
	T_EQ_I64(out[0].accel_mm_s2[0], 98);
	T_EQ_I64(out[0].accel_mm_s2[1], 196);
	T_EQ_I64(out[0].accel_mm_s2[2], 294);
	T_ASSERT(near(out[0].gyro_rad_s[0], imu_sf_mdps_to_rad_s(1000)));
	T_ASSERT(near(out[0].gyro_rad_s[1], imu_sf_mdps_to_rad_s(2000)));
	T_ASSERT(near(out[0].gyro_rad_s[2], imu_sf_mdps_to_rad_s(3000)));
}

/* A slot split over two read() calls still makes one sample. */
static void
test_pair_across_calls(void)
{
	fresh(false);
	rec(IMU_REC_ACCEL, 1000, 0, 0, 0, 1);
	rec(IMU_REC_GYRO, 1000, 0, 0, 0, 1);
	rec(IMU_REC_ACCEL, 2000, 0, 0, 0, 1000000);
	T_EQ_U64(feed(), 1);
	rec(IMU_REC_GYRO, 2000, 0, 0, 0, 0);
	if (!T_EQ_U64(feed(), 1))
		return;
	T_EQ_U64(out[0].t_ns, 2000);
	T_EQ_I64(out[0].accel_mm_s2[2], 9807);
	T_ASSERT(!out[0].gap);
}

/* Every pair of records completes one sample: out needs n / 2 + 1. */
static void
test_many_slots(void)
{
	size_t i;

	fresh(false);
	rec(IMU_REC_GYRO, 0, 0, 0, 0, 0);
	T_EQ_U64(feed(), 0);
	rec(IMU_REC_ACCEL, 0, 0, 0, 0, 0);
	for (i = 1; i < 8; i++) {
		rec(IMU_REC_ACCEL, i * 1000, 0, 0, 0, (int32_t)i);
		rec(IMU_REC_GYRO, i * 1000, 0, 0, 0, (int32_t)i);
	}
	if (!T_EQ_U64(feed(), 8))
		return;
	for (i = 0; i < 8; i++)
		T_EQ_U64(out[i].t_ns, i * 1000);
}

static void
test_half_slot(void)
{
	fresh(false);
	rec(IMU_REC_ACCEL, 1000, 0, 0, 0, 0);
	rec(IMU_REC_ACCEL, 2000, 0, 0, 0, 0);
	rec(IMU_REC_GYRO, 2000, 0, 0, 0, 0);
	rec(IMU_REC_ACCEL, 3000, 0, 0, 0, 0);
	rec(IMU_REC_GYRO, 3000, 0, 0, 0, 0);
	if (!T_EQ_U64(feed(), 2))
		return;
	T_EQ_U64(out[0].t_ns, 2000);
	T_ASSERT(out[0].gap);
	T_ASSERT(!out[1].gap);
	T_EQ_U32(pack.half_slots, 1);
}

static void
test_lost_and_restart(void)
{
	fresh(false);
	rec(IMU_REC_ACCEL, 1000, IMU_REC_LOST, 0, 0, 0);
	rec(IMU_REC_GYRO, 1000, 0, 0, 0, 0);
	rec(IMU_REC_ACCEL, 2000, 0, 0, 0, 0);
	rec(IMU_REC_GYRO, 2000, 0, 0, 0, 0);
	rec(IMU_REC_GYRO, 3000, IMU_REC_RESTART, 0, 0, 0);
	rec(IMU_REC_ACCEL, 3000, 0, 0, 0, 0);
	if (!T_EQ_U64(feed(), 3))
		return;
	T_ASSERT(out[0].gap);
	T_ASSERT(!out[1].gap);
	T_ASSERT(out[2].gap);
	/* A LOST temperature record marks the next sample too. */
	rec(IMU_REC_TEMP, 3500, IMU_REC_LOST, 25000, 0, 0);
	rec(IMU_REC_ACCEL, 4000, 0, 0, 0, 0);
	rec(IMU_REC_GYRO, 4000, 0, 0, 0, 0);
	if (T_EQ_U64(feed(), 1))
		T_ASSERT(out[0].gap);
}

static void
test_settling(void)
{
	fresh(false);
	rec(IMU_REC_ACCEL, 1000, IMU_REC_SETTLING, 0, 0, 0);
	rec(IMU_REC_GYRO, 1000, 0, 0, 0, 0);
	rec(IMU_REC_GYRO, 2000, IMU_REC_SETTLING, 0, 0, 0);
	rec(IMU_REC_ACCEL, 2000, IMU_REC_SETTLING, 0, 0, 0);
	rec(IMU_REC_ACCEL, 3000, 0, 0, 0, 0);
	rec(IMU_REC_GYRO, 3000, 0, 0, 0, 0);
	if (!T_EQ_U64(feed(), 1))
		return;
	T_EQ_U64(out[0].t_ns, 3000);
	T_ASSERT(out[0].gap);
	T_EQ_U32(pack.settling, 4);
	T_EQ_U32(pack.half_slots, 0);
}

static void
test_wait_for_temp(void)
{
	fresh(true);
	rec(IMU_REC_ACCEL, 1000, 0, 0, 0, 0);
	rec(IMU_REC_GYRO, 1000, 0, 0, 0, 0);
	T_EQ_U64(feed(), 0);
	T_EQ_U32(pack.no_temp, 1);
	rec(IMU_REC_TEMP, 1500, 0, 24600, 0, 0);
	rec(IMU_REC_ACCEL, 2000, 0, 0, 0, 0);
	rec(IMU_REC_GYRO, 2000, 0, 0, 0, 0);
	if (!T_EQ_U64(feed(), 1))
		return;
	T_EQ_I64(out[0].temp_c, 25);
	T_ASSERT(!out[0].gap);
	/* The last temperature stays until the next one. */
	rec(IMU_REC_ACCEL, 3000, 0, 0, 0, 0);
	rec(IMU_REC_GYRO, 3000, 0, 0, 0, 0);
	rec(IMU_REC_TEMP, 3500, 0, -1600, 0, 0);
	rec(IMU_REC_ACCEL, 4000, 0, 0, 0, 0);
	rec(IMU_REC_GYRO, 4000, 0, 0, 0, 0);
	if (!T_EQ_U64(feed(), 2))
		return;
	T_EQ_I64(out[0].temp_c, 25);
	T_EQ_I64(out[1].temp_c, -2);
}

/* Without need_temp samples go out at once, with temperature 0. */
static void
test_no_temp_needed(void)
{
	fresh(false);
	rec(IMU_REC_ACCEL, 1000, 0, 0, 0, 0);
	rec(IMU_REC_GYRO, 1000, 0, 0, 0, 0);
	if (T_EQ_U64(feed(), 1))
		T_EQ_I64(out[0].temp_c, 0);
	T_EQ_U32(pack.no_temp, 0);
}

static void
test_break(void)
{
	fresh(false);
	rec(IMU_REC_ACCEL, 1000, 0, 0, 0, 0);
	T_EQ_U64(feed(), 0);
	imu_sf_pack_break(&pack);
	/* The new driver's times start again. */
	rec(IMU_REC_GYRO, 1000, 0, 0, 0, 0);
	T_EQ_U64(feed(), 0);
	rec(IMU_REC_ACCEL, 1000, 0, 0, 0, 0);
	if (T_EQ_U64(feed(), 1))
		T_ASSERT(out[0].gap);
}

static void
test_unknown_kind(void)
{
	fresh(false);
	rec(IMU_REC_ACCEL, 1000, 0, 0, 0, 0);
	rec(99, 1000, 0, 0, 0, 0);
	rec(IMU_REC_GYRO, 1000, 0, 0, 0, 0);
	T_EQ_U64(feed(), 1);
}

static const struct t_case cases[] = {
	T_CASE(test_accel_units),
	T_CASE(test_gyro_units),
	T_CASE(test_temp_units),
	T_CASE(test_pair_accel_first),
	T_CASE(test_pair_gyro_first),
	T_CASE(test_pair_across_calls),
	T_CASE(test_many_slots),
	T_CASE(test_half_slot),
	T_CASE(test_lost_and_restart),
	T_CASE(test_settling),
	T_CASE(test_wait_for_temp),
	T_CASE(test_no_temp_needed),
	T_CASE(test_break),
	T_CASE(test_unknown_kind),
};

int
main(void)
{
	return (t_main(cases, T_NCASES(cases)));
}
