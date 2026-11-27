/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Turns records read from /dev/imu0 into the samples the sensor service
 * plug-in hands on: one accelerometer and one gyroscope record of the
 * same time slot make one sample, in the units of the sensor service's
 * IMU format (mm/s^2, rad/s, whole degrees Celsius). Portable C, no QNX
 * or Sensor Framework header, so the host tests build it.
 */

#ifndef IMU_SF_PACK_H
#define IMU_SF_PACK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "imu.h"

struct imu_sf_sample {
	uint64_t t_ns;		/* sensor time of the slot (imu_record.t_ns) */
	int32_t accel_mm_s2[3]; /* acceleration, mm/s^2 */
	double gyro_rad_s[3];	/* angular rate, rad/s */
	int32_t temp_c;		/* last temperature seen, whole degrees C */
	bool gap;		/* data is missing just before this sample */
};

struct imu_sf_pack {
	bool need_temp; /* hold samples back until a temperature is seen */
	bool have_temp;
	int32_t temp_c;
	bool gap; /* the next sample made gets .gap */
	/* The time slot being filled. */
	bool in_slot;
	bool bad; /* a record of this slot was settling: drop the slot */
	bool have_accel;
	bool have_gyro;
	uint64_t t_ns;
	int32_t accel_ug[3];
	int32_t gyro_mdps[3];
	/* Counters. */
	uint32_t half_slots; /* slots with only one of the two records */
	uint32_t settling;   /* records dropped because they were settling */
	uint32_t no_temp;    /* samples held back before the first
			      * temperature */
};

/*
 * Starts a packer. With need_temp, samples are dropped until the first
 * temperature record, so every sample handed on has a real temperature.
 */
void imu_sf_pack_init(struct imu_sf_pack *p, bool need_temp);

/*
 * Feeds n records, in the order read() returned them, and writes the
 * samples they complete to out, which must hold n / 2 + 1 of them (a
 * slot begun in an earlier call can be completed by the first record).
 * Returns the number of samples written. A record flagged LOST or
 * RESTART, or a slot that cannot be completed, marks the next sample
 * written with .gap.
 */
size_t imu_sf_pack_add(struct imu_sf_pack *p, const struct imu_record *recs,
    size_t n, struct imu_sf_sample *out);

/*
 * Marks the next sample with .gap and drops the slot being filled, for
 * when the reader lost its place in the stream, such as after the driver
 * restarted.
 */
void imu_sf_pack_break(struct imu_sf_pack *p);

/* Unit conversions, exposed for the tests. */
int32_t imu_sf_ug_to_mm_s2(int32_t ug);
double imu_sf_mdps_to_rad_s(int32_t mdps);
int32_t imu_sf_mc_to_c(int32_t mc);

#endif /* IMU_SF_PACK_H */
