/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Pairs accelerometer and gyroscope records into samples for the sensor
 * service plug-in and converts their units. The driver gives both
 * records of one time slot the same t_ns, and both sensors run at the
 * same data rate (struct imu_config), so a slot normally holds exactly
 * one of each.
 */

#include <string.h>

#include "imu_sf_pack.h"

/* Standard gravity in mm/s^2 is 9806.65: ug * 980665 / 10^8. */
#define MM_S2_PER_G_X100 INT64_C(980665)
#define UG_PER_G_X100	 INT64_C(100000000)
#define PI		 3.14159265358979323846

/* num / den rounded to the nearest integer, halves away from zero. */
static int64_t
div_round(int64_t num, int64_t den)
{
	if (num >= 0)
		return ((num + den / 2) / den);
	return (-((-num + den / 2) / den));
}

int32_t
imu_sf_ug_to_mm_s2(int32_t ug)
{
	int64_t mm;

	/* |ug| <= 2^31 gives at most 21 059 621 mm/s^2: no overflow. */
	mm = div_round((int64_t)ug * MM_S2_PER_G_X100, UG_PER_G_X100);
	return ((int32_t)mm);
}

double
imu_sf_mdps_to_rad_s(int32_t mdps)
{
	return ((double)mdps * (PI / 180000.0));
}

int32_t
imu_sf_mc_to_c(int32_t mc)
{
	return ((int32_t)div_round(mc, 1000));
}

void
imu_sf_pack_init(struct imu_sf_pack *p, bool need_temp)
{
	memset(p, 0, sizeof(*p));
	p->need_temp = need_temp;
}

void
imu_sf_pack_break(struct imu_sf_pack *p)
{
	p->in_slot = false;
	p->gap = true;
}

/* Writes the completed slot to *out; returns 1, or 0 if held back. */
static size_t
emit(struct imu_sf_pack *p, struct imu_sf_sample *out)
{
	int i;

	if (p->need_temp && !p->have_temp) {
		p->no_temp++;
		return (0);
	}
	out->t_ns = p->t_ns;
	for (i = 0; i < 3; i++) {
		out->accel_mm_s2[i] = imu_sf_ug_to_mm_s2(p->accel_ug[i]);
		out->gyro_rad_s[i] = imu_sf_mdps_to_rad_s(p->gyro_mdps[i]);
	}
	out->temp_c = p->temp_c;
	out->gap = p->gap;
	p->gap = false;
	return (1);
}

/* Handles one accelerometer or gyroscope record. */
static size_t
add_motion(struct imu_sf_pack *p, const struct imu_record *r,
    struct imu_sf_sample *out)
{
	size_t made;

	if (p->in_slot && r->t_ns != p->t_ns) {
		/* The slot before never got its second record. */
		if (!p->bad)
			p->half_slots++;
		p->gap = true;
		p->in_slot = false;
	}
	if (!p->in_slot) {
		p->in_slot = true;
		p->bad = false;
		p->have_accel = false;
		p->have_gyro = false;
		p->t_ns = r->t_ns;
	}
	if ((r->flags & IMU_REC_SETTLING) != 0) {
		/* Not valid yet: the slot goes, and the stream has a hole. */
		p->bad = true;
		p->gap = true;
	}
	if (p->bad)
		p->settling++;
	if (r->kind == IMU_REC_ACCEL) {
		memcpy(p->accel_ug, r->v, sizeof(p->accel_ug));
		p->have_accel = true;
	} else {
		memcpy(p->gyro_mdps, r->v, sizeof(p->gyro_mdps));
		p->have_gyro = true;
	}
	if (!p->have_accel || !p->have_gyro)
		return (0);
	p->in_slot = false;
	made = 0;
	if (!p->bad)
		made = emit(p, out);
	return (made);
}

size_t
imu_sf_pack_add(struct imu_sf_pack *p, const struct imu_record *recs, size_t n,
    struct imu_sf_sample *out)
{
	const struct imu_record *r;
	size_t i, made;

	made = 0;
	for (i = 0; i < n; i++) {
		r = &recs[i];
		if ((r->flags & (IMU_REC_LOST | IMU_REC_RESTART)) != 0)
			p->gap = true;
		switch (r->kind) {
		case IMU_REC_ACCEL:
		case IMU_REC_GYRO:
			made += add_motion(p, r, &out[made]);
			break;
		case IMU_REC_TEMP:
			if ((r->flags & IMU_REC_SETTLING) != 0) {
				p->settling++;
				break;
			}
			p->temp_c = imu_sf_mc_to_c(r->v[0]);
			p->have_temp = true;
			break;
		default:
			/* A kind this plug-in does not know: skip it. */
			break;
		}
	}
	return (made);
}
