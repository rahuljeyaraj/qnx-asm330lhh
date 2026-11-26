/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <stddef.h>
#include <stdint.h>

#include "imu.h"
#include "imu_ring.h"

int
imu_ring_init(struct imu_ring *r, struct imu_record *buf, uint32_t size)
{
	if (size == 0 || (size & (size - 1)) != 0)
		return (EINVAL);
	r->rec = buf;
	r->size = size;
	r->head_seq = 0;
	return (0);
}

void
imu_ring_append(struct imu_ring *r, const struct imu_record *in, size_t n)
{
	struct imu_record *dst;
	size_t i;

	for (i = 0; i < n; i++) {
		dst = &r->rec[r->head_seq & (r->size - 1)];
		*dst = in[i];
		dst->seq = r->head_seq++;
	}
}

void
imu_ring_reader_init(const struct imu_ring *r, struct imu_ring_reader *rd)
{
	rd->next_seq = r->head_seq;
	rd->lost = 0;
}

/* Unsigned differences stay right when seq wraps at 2^32. */
static uint32_t
behind(const struct imu_ring *r, const struct imu_ring_reader *rd)
{
	return (r->head_seq - rd->next_seq);
}

size_t
imu_ring_read(const struct imu_ring *r, struct imu_ring_reader *rd,
    struct imu_record *out, size_t max, uint32_t *lost)
{
	uint32_t avail, missed;
	size_t i, n;

	/* Nothing moves when nothing can be copied, so LOST is not missed. */
	*lost = 0;
	if (max == 0)
		return (0);
	avail = behind(r, rd);
	missed = 0;
	if (avail > r->size) {
		missed = avail - r->size;
		rd->next_seq += missed;
		rd->lost += missed;
		avail = r->size;
	}
	*lost = missed;
	n = avail < max ? avail : max;
	for (i = 0; i < n; i++)
		out[i] = r->rec[(rd->next_seq + (uint32_t)i) & (r->size - 1)];
	if (n > 0 && missed != 0)
		out[0].flags |= IMU_REC_LOST;
	rd->next_seq += (uint32_t)n;
	return (n);
}

void
imu_ring_flush(const struct imu_ring *r, struct imu_ring_reader *rd)
{
	rd->next_seq = r->head_seq;
}

uint32_t
imu_ring_unread(const struct imu_ring *r, const struct imu_ring_reader *rd)
{
	uint32_t avail;

	avail = behind(r, rd);
	return (avail < r->size ? avail : r->size);
}
