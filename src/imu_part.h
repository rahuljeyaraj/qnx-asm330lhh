/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The sensor part table and the conversions from chip output to the
 * units of struct imu_record. Portable C99: built by qcc into the driver
 * and by the host tests.
 */

#ifndef IMU_PART_H
#define IMU_PART_H

#include <stddef.h>
#include <stdint.h>

/* An output data rate and the register code that selects it. */
struct imu_odr {
	uint32_t mhz; /* rate in mHz */
	uint8_t code; /* ODR_XL, ODR_G, BDR_XL and BDR_GY value */
};

/* A full-scale range and its sensitivity. */
struct imu_fs {
	uint32_t range;	  /* +/-range, in g or dps */
	uint8_t code;	  /* FS_XL or FS_G field value */
	uint32_t per_lsb; /* ug or micro-dps per LSB */
};

struct imu_part {
	const char *name;
	uint8_t who_am_i; /* WHO_AM_I value */
	const struct imu_odr *odr;
	size_t nodr;
	const struct imu_fs *accel_fs;
	size_t naccel_fs;
	const struct imu_fs *gyro_fs;
	size_t ngyro_fs;
};

extern const struct imu_part imu_part_asm330lhh;

/*
 * Table lookups for option and devctl checks. Each stores the matching
 * entry and returns 0, or returns EINVAL if the part has no such value.
 */
int imu_part_odr(const struct imu_part *part, uint32_t mhz,
    const struct imu_odr **odr);
int imu_part_accel_fs(const struct imu_part *part, uint32_t g,
    const struct imu_fs **fs);
int imu_part_gyro_fs(const struct imu_part *part, uint32_t dps,
    const struct imu_fs **fs);

/* Accelerometer output in ug; exact. */
int32_t imu_accel_ug(int16_t raw, uint32_t ug_per_lsb);
/* Gyroscope output in mdps, rounded half away from zero. */
int32_t imu_gyro_mdps(int16_t raw, uint32_t udps_per_lsb);
/* Temperature output in milli-degrees Celsius. */
int32_t imu_temp_mc(int16_t raw);

/*
 * Extends a 32-bit timestamp counter value to 64 bits, given the last
 * 64-bit value. The counter only counts up, so a smaller raw value means
 * it wrapped once.
 */
uint64_t imu_ts_unwrap(uint64_t last, uint32_t raw);
/*
 * Converts timestamp counter ticks to ns, corrected by the chip's
 * INTERNAL_FREQ_FINE value. Rounded to the nearest ns.
 */
uint64_t imu_ts_ns(uint64_t ticks, int8_t freq_fine);

#endif /* IMU_PART_H */
