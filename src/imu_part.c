/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <stddef.h>
#include <stdint.h>

#include "imu_part.h"

#define NELEM(a) (sizeof(a) / sizeof((a)[0]))

/*
 * Output data rate codes, the same for both sensors and for their FIFO
 * batch rates (ASM330LHH datasheet, CTRL1_XL, CTRL2_G and FIFO_CTRL3).
 * The chip goes up to 6667 Hz. With the accelerometer, the gyroscope and
 * a timestamp word in every time slot, 833 Hz would already need more
 * than a 100 kHz I2C bus can carry, so the table stops at 416 Hz.
 * Each rate is the chip's 6667 Hz base rate divided by a power of two,
 * the ODR coefficient (AN5296 §6), which also gives the time between two
 * FIFO time slots in timestamp ticks.
 */
static const struct imu_odr asm330lhh_odr[] = {
	{ 12500, 1, 512 },
	{ 26000, 2, 256 },
	{ 52000, 3, 128 },
	{ 104000, 4, 64 },
	{ 208000, 5, 32 },
	{ 416000, 6, 16 },
};

/*
 * Accelerometer full scale: FS_XL codes (ASM330LHH datasheet, CTRL1_XL)
 * and sensitivities (datasheet Table 3, mg/LSB given here in ug/LSB).
 */
static const struct imu_fs asm330lhh_accel_fs[] = {
	{ 2, 0, 61 },
	{ 4, 2, 122 },
	{ 8, 3, 244 },
	{ 16, 1, 488 },
};

/*
 * Gyroscope full scale: the four FS_G bits (ASM330LHH datasheet,
 * CTRL2_G: FS_4000 is bit 0, FS_125 bit 1, FS[1:0] bits 3:2) and
 * sensitivities (datasheet Table 3, mdps/LSB given here in micro-dps/LSB).
 */
static const struct imu_fs asm330lhh_gyro_fs[] = {
	{ 125, 2, 4375 },
	{ 250, 0, 8750 },
	{ 500, 4, 17500 },
	{ 1000, 8, 35000 },
	{ 2000, 12, 70000 },
	{ 4000, 1, 140000 },
};

/*
 * Temperature batch rates: ODR_T_BATCH codes (ASM330LHH datasheet,
 * FIFO_CTRL4). Code 0 keeps the temperature out of the FIFO.
 */
static const struct imu_odr asm330lhh_temp_batch[] = {
	{ 0, 0, 0 },
	{ 1600, 1, 0 },
	{ 12500, 2, 0 },
	{ 52000, 3, 0 },
};

/*
 * Timestamp batching: DEC_TS_BATCH codes (ASM330LHH datasheet,
 * FIFO_CTRL4). Code 0, no timestamps in the FIFO, is left out: the
 * driver times every sample from the timestamp words.
 */
static const struct imu_ts_dec asm330lhh_ts_dec[] = {
	{ 1, 1 },
	{ 8, 2 },
	{ 32, 3 },
};

const struct imu_part imu_part_asm330lhh = {
	.name = "asm330lhh",
	.who_am_i = 0x6b,
	.odr = asm330lhh_odr,
	.nodr = NELEM(asm330lhh_odr),
	.accel_fs = asm330lhh_accel_fs,
	.naccel_fs = NELEM(asm330lhh_accel_fs),
	.gyro_fs = asm330lhh_gyro_fs,
	.ngyro_fs = NELEM(asm330lhh_gyro_fs),
	.temp_batch = asm330lhh_temp_batch,
	.ntemp_batch = NELEM(asm330lhh_temp_batch),
	.ts_dec = asm330lhh_ts_dec,
	.nts_dec = NELEM(asm330lhh_ts_dec),
};

/*
 * Temperature: 256 LSB per degree Celsius, and 0 LSB is 25 degrees
 * Celsius (ASM330LHH datasheet, Table 4 notes).
 */
#define TEMP_LSB_PER_C 256
#define TEMP_ZERO_MC   25000

/*
 * Timestamp counter: nominally 25 us per tick, corrected by the signed
 * INTERNAL_FREQ_FINE value f as tick = 25 us / (1 + 0.0015 f)
 * (AN5296 §6). In integers: ns = ticks * TS_NUM / (TS_DEN + TS_FINE * f).
 */
#define TS_NUM	25000000000ULL
#define TS_DEN	1000000
#define TS_FINE 1500

static int
odr_find(const struct imu_odr *tab, size_t n, uint32_t mhz,
    const struct imu_odr **odr)
{
	size_t i;

	for (i = 0; i < n; i++) {
		if (tab[i].mhz == mhz) {
			*odr = &tab[i];
			return (0);
		}
	}
	return (EINVAL);
}

int
imu_part_odr(const struct imu_part *part, uint32_t mhz,
    const struct imu_odr **odr)
{
	return (odr_find(part->odr, part->nodr, mhz, odr));
}

static int
fs_find(const struct imu_fs *tab, size_t n, uint32_t range,
    const struct imu_fs **fs)
{
	size_t i;

	for (i = 0; i < n; i++) {
		if (tab[i].range == range) {
			*fs = &tab[i];
			return (0);
		}
	}
	return (EINVAL);
}

int
imu_part_accel_fs(const struct imu_part *part, uint32_t g,
    const struct imu_fs **fs)
{
	return (fs_find(part->accel_fs, part->naccel_fs, g, fs));
}

int
imu_part_gyro_fs(const struct imu_part *part, uint32_t dps,
    const struct imu_fs **fs)
{
	return (fs_find(part->gyro_fs, part->ngyro_fs, dps, fs));
}

int
imu_part_temp_batch(const struct imu_part *part, uint32_t mhz,
    const struct imu_odr **odr)
{
	return (odr_find(part->temp_batch, part->ntemp_batch, mhz, odr));
}

int
imu_part_ts_dec(const struct imu_part *part, uint32_t slots,
    const struct imu_ts_dec **dec)
{
	size_t i;

	for (i = 0; i < part->nts_dec; i++) {
		if (part->ts_dec[i].slots == slots) {
			*dec = &part->ts_dec[i];
			return (0);
		}
	}
	return (EINVAL);
}

/* n / d for d > 0, rounded half away from zero. */
static int64_t
div_round(int64_t n, int64_t d)
{
	if (n < 0)
		return (-((-n + d / 2) / d));
	return ((n + d / 2) / d);
}

int32_t
imu_accel_ug(int16_t raw, uint32_t ug_per_lsb)
{
	return ((int32_t)raw * (int32_t)ug_per_lsb);
}

/*
 * The product needs 64 bits: 32767 * 140000 micro-dps does not fit in
 * 32. The result does, at every full scale.
 */
int32_t
imu_gyro_mdps(int16_t raw, uint32_t udps_per_lsb)
{
	return ((int32_t)div_round((int64_t)raw * udps_per_lsb, 1000));
}

/* Rounded on the offset from 25 degrees, so the result is symmetric. */
int32_t
imu_temp_mc(int16_t raw)
{
	return (TEMP_ZERO_MC +
	    (int32_t)div_round((int64_t)raw * 1000, TEMP_LSB_PER_C));
}

uint64_t
imu_ts_unwrap(uint64_t last, uint32_t raw)
{
	uint64_t hi;

	hi = last & ~(uint64_t)UINT32_MAX;
	if (raw < (uint32_t)last)
		hi += (uint64_t)UINT32_MAX + 1;
	return (hi | raw);
}

/*
 * ticks * TS_NUM overflows 64 bits after a few hours of ticks, so the
 * whole periods of the divisor are scaled apart from the remainder. This
 * stays exact as long as the result fits in 64 bits.
 */
uint64_t
imu_ts_ns(uint64_t ticks, int8_t freq_fine)
{
	uint64_t d;

	d = (uint64_t)(TS_DEN + TS_FINE * (int32_t)freq_fine);
	return ((ticks / d) * TS_NUM + ((ticks % d) * TS_NUM + d / 2) / d);
}
