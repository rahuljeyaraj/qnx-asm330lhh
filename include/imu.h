/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Interface of the imu-asm330lhh resource manager for applications.
 *
 * read() on the device (/dev/imu0 by default) returns whole records of
 * struct imu_record. Records are little-endian, like the only supported
 * target. devctl() reads the driver's state and changes the sensor's
 * set-up with the DCMD_IMU_* commands at the end of this file.
 *
 * The structures are plain C and need no QNX header; the commands need
 * <devctl.h> and are defined only when building for QNX.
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

/* Backends (imu_info.backend). */
#define IMU_BACKEND_I2C 1 /* the sensor on an I2C bus */
#define IMU_BACKEND_SIM 2 /* the simulated sensor inside the driver */

/* Driver states (imu_stats.state). */
#define IMU_STATE_INIT	   0 /* starting: the sensor is not set up yet */
#define IMU_STATE_RUN	   1 /* the interrupt drives the FIFO reads */
#define IMU_STATE_POLL	   2 /* no interrupt: a timer drives them */
#define IMU_STATE_REINIT   3 /* the sensor lost its set-up */
#define IMU_STATE_RECOVERY 4 /* the sensor does not answer */

#define IMU_NAME_LEN	   16
#define IMU_PATH_LEN	   32

/* What the driver runs on (DCMD_IMU_GET_INFO). Strings end in a NUL. */
struct imu_info {
	uint32_t size;		    /* sizeof(struct imu_info) */
	char part[IMU_NAME_LEN];    /* "asm330lhh" */
	char version[IMU_NAME_LEN]; /* driver version, such as "0.1.0" */
	char bus[IMU_PATH_LEN];	    /* I2C device, such as "/dev/i2c1" */
	uint32_t backend;	    /* IMU_BACKEND_I2C or IMU_BACKEND_SIM */
	uint32_t who_am_i;	    /* the sensor's WHO_AM_I value */
	uint32_t addr;		    /* 7-bit I2C address */
	int32_t gpio;		    /* INT2 GPIO, or -1 for none */
	struct imu_config config;   /* the set-up the sensor runs */
	uint32_t accel_ug_per_lsb;  /* accelerometer sensitivity */
	uint32_t gyro_udps_per_lsb; /* gyroscope sensitivity, micro-dps */
	uint32_t record_size;	    /* sizeof(struct imu_record) */
	uint32_t ring_size;	    /* records the driver keeps */
};

/*
 * Counters since the driver started (DCMD_IMU_GET_STATS). The last two
 * are for the file descriptor the command came on.
 */
struct imu_stats {
	uint32_t size;	      /* sizeof(struct imu_stats) */
	uint32_t state;	      /* IMU_STATE_* */
	uint64_t records;     /* records made */
	uint32_t fifo_words;  /* FIFO words read */
	uint32_t bad_words;   /* FIFO words dropped: bad tag or parity */
	uint32_t t_est;	      /* records with an estimated time */
	uint32_t overruns;    /* FIFO overruns: words were lost */
	uint32_t drains;      /* FIFO reads started */
	uint32_t i2c_errors;  /* failed bus transfers */
	uint32_t int_pulses;  /* INT2 interrupts */
	uint32_t int_missed;  /* ticks that found data and no interrupt */
	uint32_t polls;	      /* FIFO reads started by the poll timer */
	uint32_t recoveries;  /* times the sensor stopped answering */
	uint32_t chip_resets; /* times the sensor lost its set-up */
	uint32_t configs;     /* set-up changes and self-tests done */
	uint64_t fd_records;  /* records read on this file descriptor */
	uint64_t fd_lost;     /* records it missed by reading too slowly */
};

/*
 * Sensor time and the system's CLOCK_MONOTONIC, read close together
 * (DCMD_IMU_TIME_SYNC), so an application can map record times to its
 * own clock. The sensor time was read between the two monotonic times.
 */
struct imu_time_sync {
	uint32_t size; /* sizeof(struct imu_time_sync) */
	uint32_t reserved;
	uint64_t sensor_ns;	 /* sensor time now, as in imu_record.t_ns */
	uint64_t mono_before_ns; /* CLOCK_MONOTONIC before reading it */
	uint64_t mono_after_ns;	 /* and after */
};

#ifdef __QNX__
#include <devctl.h>

/*
 * devctl() commands. Each passes its structure with nbytes at least the
 * structure's size; the driver sets .size in what it returns, and refuses
 * a SET_CONFIG whose .size it does not know (EINVAL).
 *
 * SET_CONFIG and SELFTEST change the sensor's set-up, so they need a file
 * descriptor opened for writing (EPERM otherwise). The commands that talk
 * to the sensor (SET_CONFIG, SELFTEST, TIME_SYNC) run one at a time:
 * another one meanwhile gets EBUSY. A SET_CONFIG with values the sensor
 * does not support gets EINVAL.
 *
 * FLUSH moves this file descriptor to the newest record.
 */
#define DCMD_IMU_GET_INFO   __DIOF(_DCMD_MISC, 0x40, struct imu_info)
#define DCMD_IMU_GET_CONFIG __DIOF(_DCMD_MISC, 0x41, struct imu_config)
#define DCMD_IMU_SET_CONFIG __DIOT(_DCMD_MISC, 0x42, struct imu_config)
#define DCMD_IMU_SELFTEST   __DIOF(_DCMD_MISC, 0x43, struct imu_selftest)
#define DCMD_IMU_GET_STATS  __DIOF(_DCMD_MISC, 0x44, struct imu_stats)
#define DCMD_IMU_TIME_SYNC  __DIOF(_DCMD_MISC, 0x45, struct imu_time_sync)
#define DCMD_IMU_FLUSH	    __DION(_DCMD_MISC, 0x46)
#endif /* __QNX__ */

#endif /* IMU_H */
