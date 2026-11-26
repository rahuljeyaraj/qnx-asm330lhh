/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Interface of the imu-asm330lhh resource manager for applications.
 *
 * read() on the device (/dev/imu0 by default) returns whole records of
 * struct imu_record. Records are little-endian, like the only supported
 * target.
 */

#ifndef IMU_H
#define IMU_H

#include <stdint.h>

/* Record kinds (imu_record.kind). */
#define IMU_REC_ACCEL 1
#define IMU_REC_GYRO  2
#define IMU_REC_TEMP  3

/* Record flags (imu_record.flags). */
#define IMU_REC_LOST	 0x01 /* data was lost just before this record */
#define IMU_REC_T_EST	 0x02 /* time estimated from the batch rate */
#define IMU_REC_SETTLING 0x04 /* sensor still settling after power-up */
#define IMU_REC_CONFIG	 0x08 /* first record after a configuration change */
#define IMU_REC_RESTART	 0x10 /* first record after a chip re-init */

/*
 * One sample. The values in v[] are in micro-g for the accelerometer,
 * milli-degrees per second for the gyroscope and milli-degrees Celsius
 * for the temperature (v[0] only). raw[] holds the sensor's own output,
 * so an application can apply its own scale factor.
 */
struct imu_record {
	uint64_t t_ns;	/* sensor time, ns, monotonic per device */
	uint32_t seq;	/* +1 per record the driver made (all kinds) */
	uint8_t kind;	/* IMU_REC_ACCEL, _GYRO, _TEMP */
	uint8_t flags;	/* IMU_REC_LOST, ... */
	int16_t raw[3]; /* chip output (temp: raw[0] only) */
	int32_t v[3];	/* accel ug, gyro mdps, temp m-degC in v[0] */
};

/* The size is part of the interface: read() returns multiples of it. */
#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(struct imu_record) == 32,
    "struct imu_record must be 32 bytes");
#endif

/*
 * How the sensor is set up. Every struct that goes through devctl()
 * starts with its own size, so later versions can grow it.
 */
struct imu_config {
	uint32_t size;	      /* sizeof(struct imu_config) */
	uint32_t odr_mhz;     /* data rate of both sensors, in mHz */
	uint32_t accel_fs_g;  /* accelerometer full scale: 2, 4, 8 or 16 g */
	uint32_t gyro_fs_dps; /* gyroscope full scale: 125 ... 4000 dps */
	uint32_t watermark;   /* FIFO words that raise the interrupt, 1..511 */
	uint32_t temp_mhz;    /* temperature batch rate in mHz, 0 for none */
	uint32_t ts_decimation; /* time slots per timestamp word: 1, 8, 32 */
};

/* Self-test results (imu_selftest_sensor.result). */
#define IMU_SELFTEST_PASS  1 /* every axis inside the datasheet limits */
#define IMU_SELFTEST_FAIL  2 /* an axis outside the limits */
#define IMU_SELFTEST_ERROR 3 /* the test could not run; see .error */

/* Result for one sensor: how much each axis moved with self-test on. */
struct imu_selftest_sensor {
	uint32_t result;
	int32_t error;	  /* errno when result is IMU_SELFTEST_ERROR */
	int32_t delta[3]; /* |self-test on - off|: ug (accelerometer), mdps
			   * (gyroscope) */
};

struct imu_selftest {
	uint32_t size; /* sizeof(struct imu_selftest) */
	struct imu_selftest_sensor accel;
	struct imu_selftest_sensor gyro;
};

#endif /* IMU_H */
