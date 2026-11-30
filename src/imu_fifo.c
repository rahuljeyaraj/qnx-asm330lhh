/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "asm330lhh_reg.h"
#include "imu.h"
#include "imu_fifo.h"
#include "imu_part.h"

/* Tag byte fields (AN5296 §7.2.9, Table 41). */
#define TAG_SENSOR_SHIFT 3
#define TAG_CNT_SHIFT	 1
#define TAG_CNT_MASK	 3

void
imu_fifo_init(struct imu_fifo *f)
{
	memset(f, 0, sizeof(*f));
	f->ref_slot = -1;
}

void
imu_fifo_setup(struct imu_fifo *f, const struct imu_fifo_setup *s)
{
	uint64_t on, elapsed;

	f->s = *s;
	if (s->restart) {
		/*
		 * The counter starts again from 0 (AN5296 §6), so the time
		 * base moves: the sensors came on at the last record's time
		 * plus the host time that has passed since it was read.
		 */
		on = s->on_ticks;
		if (f->have_last) {
			elapsed = s->on_host_ns > f->last_host_ns ?
			    s->on_host_ns - f->last_host_ns :
			    0;
			f->ns_base = (int64_t)(f->last_t_ns + elapsed) -
			    (int64_t)imu_ts_ns(on, s->freq_fine);
		}
	} else {
		/* The counter only stopped while both sensors were off. */
		on = imu_ts_unwrap(f->ticks, s->on_ticks);
	}
	f->ticks = on;
	f->xl_end = imu_ts_unwrap(on, s->xl_settle_end);
	f->g_end = imu_ts_unwrap(on, s->g_settle_end);

	/* The FIFO went through bypass: the slots start again. */
	f->started = false;
	f->slot = 0;
	f->ref_slot = -1;
	f->ref_ticks = on;
	f->lost_ts = false;
	f->nheld = 0;
	f->flags |= s->flags;
}

void
imu_fifo_now(struct imu_fifo *f, uint64_t host_ns)
{
	f->host_ns = host_ns;
}

/* A tag byte is good when its number of 1 bits is even (AN5296 §7.2.9). */
static bool
tag_parity_ok(uint8_t tag)
{
	unsigned int ones;

	for (ones = 0; tag != 0; tag >>= 1)
		ones += tag & 1;
	return ((ones & 1) == 0);
}

static int16_t
le16(const uint8_t *p)
{
	return ((int16_t)(uint16_t)(p[0] | (uint16_t)p[1] << 8));
}

static uint32_t
le32(const uint8_t *p)
{
	return ((uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 |
	    (uint32_t)p[3] << 24);
}

/*
 * The time of a slot in counter ticks. Exact when it is the slot of the
 * last timestamp word; otherwise counted on (or back) from that word at
 * the batch rate.
 */
static uint64_t
slot_time(const struct imu_fifo *f, int64_t slot, bool *est)
{
	int64_t d;

	if (f->ref_slot == slot) {
		*est = false;
		return (f->ref_ticks);
	}
	*est = true;
	d = (slot - f->ref_slot) * (int64_t)f->s.slot_ticks;
	if (d < 0 && (uint64_t)-d > f->ref_ticks)
		return (0);
	return (f->ref_ticks + (uint64_t)d);
}

/*
 * The temperature word of the first slot after turn-on read about 3
 * degrees C low on the chip, so temperature shares the accelerometer's
 * settling time.
 */
static bool
settling(const struct imu_fifo *f, uint8_t kind, uint64_t ticks)
{
	if (kind == IMU_REC_ACCEL || kind == IMU_REC_TEMP)
		return (ticks < f->xl_end);
	if (kind == IMU_REC_GYRO)
		return (ticks < f->g_end);
	return (false);
}

/* Makes the record of one data word of the given slot. */
static void
emit(struct imu_fifo *f, uint8_t kind, const int16_t raw[3], int64_t slot,
    struct imu_record *r)
{
	uint64_t ticks, t;
	bool est;
	int k;

	ticks = slot_time(f, slot, &est);
	t = (uint64_t)(f->ns_base + (int64_t)imu_ts_ns(ticks, f->s.freq_fine));
	/*
	 * An estimate can run past the next timestamp word if the chip's
	 * batch rate is a little off; sensor time must still only go up.
	 */
	if ((f->have_kind & 1 << kind) != 0 && t <= f->last_ns[kind]) {
		t = f->last_ns[kind] + 1;
		est = true;
	}

	memset(r, 0, sizeof(*r));
	r->t_ns = t;
	r->kind = kind;
	r->flags = f->flags;
	f->flags = 0;
	if (est)
		r->flags |= IMU_REC_T_EST;
	if (settling(f, kind, ticks))
		r->flags |= IMU_REC_SETTLING;
	switch (kind) {
	case IMU_REC_ACCEL:
		for (k = 0; k < 3; k++) {
			r->raw[k] = raw[k];
			r->v[k] = imu_accel_ug(raw[k], f->s.accel_ug_per_lsb);
		}
		break;
	case IMU_REC_GYRO:
		for (k = 0; k < 3; k++) {
			r->raw[k] = raw[k];
			r->v[k] = imu_gyro_mdps(raw[k], f->s.gyro_udps_per_lsb);
		}
		break;
	default:
		/* Temperature: X_L/X_H only (AN5296 Table 43). */
		r->raw[0] = raw[0];
		r->v[0] = imu_temp_mc(raw[0]);
		break;
	}

	f->last_ns[kind] = t;
	f->have_kind |= (uint8_t)(1 << kind);
	if (!f->have_last || t > f->last_t_ns)
		f->last_t_ns = t;
	f->have_last = true;
	f->last_host_ns = f->host_ns;
	f->stats.records++;
	if (est)
		f->stats.t_est++;
}

/* Releases the held words at their slots' times, in FIFO order. */
static size_t
release(struct imu_fifo *f, struct imu_record *out)
{
	size_t i, n;

	n = f->nheld;
	for (i = 0; i < n; i++)
		emit(f, f->held[i].kind, f->held[i].raw, f->held[i].slot,
		    &out[i]);
	f->nheld = 0;
	return (n);
}

size_t
imu_fifo_flush(struct imu_fifo *f, struct imu_record out[IMU_FIFO_OUT_MAX])
{
	return (release(f, out));
}

uint64_t
imu_fifo_time_ns(const struct imu_fifo *f, uint32_t ticks)
{
	int64_t t;

	t = f->ns_base +
	    (int64_t)imu_ts_ns(imu_ts_unwrap(f->ticks, ticks), f->s.freq_fine);
	return (t > 0 ? (uint64_t)t : 0);
}

size_t
imu_fifo_lost(struct imu_fifo *f, struct imu_record out[IMU_FIFO_OUT_MAX])
{
	size_t n;

	n = release(f, out);
	f->flags |= IMU_REC_LOST;
	f->lost_ts = true;
	return (n);
}

size_t
imu_fifo_word(struct imu_fifo *f, const uint8_t w[IMU_FIFO_WORD_LEN],
    struct imu_record out[IMU_FIFO_OUT_MAX])
{
	struct imu_fifo_held *h;
	int16_t raw[3];
	unsigned int sensor, cnt;
	uint8_t kind;
	size_t n;
	int k;

	f->stats.words++;
	if (!tag_parity_ok(w[0])) {
		f->stats.bad_words++;
		return (0);
	}
	sensor = w[0] >> TAG_SENSOR_SHIFT;
	cnt = (w[0] >> TAG_CNT_SHIFT) & TAG_CNT_MASK;
	switch (sensor) {
	case ASM330LHH_GYRO_NC_TAG:
		kind = IMU_REC_GYRO;
		break;
	case ASM330LHH_XL_NC_TAG:
		kind = IMU_REC_ACCEL;
		break;
	case ASM330LHH_TEMPERATURE_TAG:
		kind = IMU_REC_TEMP;
		break;
	case ASM330LHH_TIMESTAMP_TAG:
		kind = 0;
		break;
	default:
		/* CFG-change words are not enabled; anything else is noise. */
		f->stats.bad_words++;
		return (0);
	}

	/*
	 * A new TAG_CNT starts a new slot. Words held for the old slot get
	 * no timestamp word any more: release them with an estimate, unless
	 * words were lost and the last timestamp word cannot time them.
	 * TAG_CNT may have gone round more than once in a loss; the next
	 * timestamp word puts the time right again.
	 */
	n = 0;
	if (!f->started) {
		f->started = true;
		f->cnt = (uint8_t)cnt;
		f->slot = 0;
	} else if (cnt != f->cnt) {
		if (!f->lost_ts)
			n = release(f, out);
		f->slot += (int64_t)((cnt - f->cnt) & TAG_CNT_MASK);
		f->cnt = (uint8_t)cnt;
	}

	if (kind == 0) {
		/* TIMESTAMP[31:0] in X_L..Y_H, LSB first (AN5296 Table 44). */
		f->ticks = imu_ts_unwrap(f->ticks, le32(&w[1]));
		f->ref_ticks = f->ticks;
		f->ref_slot = f->slot;
		f->lost_ts = false;
		return (n + release(f, &out[n]));
	}

	for (k = 0; k < 3; k++)
		raw[k] = le16(&w[1 + 2 * k]);
	if (f->ref_slot == f->slot && !f->lost_ts) {
		emit(f, kind, raw, f->slot, &out[n]);
		return (n + 1);
	}
	if (f->nheld == IMU_FIFO_HOLD_MAX)
		n += release(f, &out[n]);
	h = &f->held[f->nheld++];
	h->kind = kind;
	memcpy(h->raw, raw, sizeof(h->raw));
	h->slot = f->slot;
	return (n);
}
