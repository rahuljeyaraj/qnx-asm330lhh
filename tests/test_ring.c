/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Tests of the record ring (src/imu_ring.c): numbering, wrap, several
 * readers at different speeds, a reader that falls behind, flush and the
 * unread count.
 */

#include <errno.h>
#include <string.h>

#include "imu.h"
#include "imu_ring.h"
#include "t.h"

#define RING 8

static struct imu_record store[RING];
static struct imu_ring ring;

static void
fresh(void)
{
	memset(store, 0, sizeof(store));
	T_EQ_U32(imu_ring_init(&ring, store, RING), 0);
}

/* Appends n records whose v[0] counts on from *next. */
static void
append(uint32_t n, int32_t *next)
{
	struct imu_record r;
	uint32_t i;

	for (i = 0; i < n; i++) {
		memset(&r, 0, sizeof(r));
		r.kind = IMU_REC_ACCEL;
		r.v[0] = (*next)++;
		r.seq = 0xdeadbeef; /* the ring sets it */
		imu_ring_append(&ring, &r, 1);
	}
}

static void
test_init(void)
{
	static const uint32_t bad[] = { 0, 3, 6, 1000, 1023 };
	static const uint32_t good[] = { 1, 2, 4, 1024 };
	struct imu_ring r;
	size_t i;

	for (i = 0; i < T_NCASES(bad); i++)
		if (!T_EQ_U32(imu_ring_init(&r, store, bad[i]), EINVAL))
			t_diag("size %u", (unsigned)bad[i]);
	for (i = 0; i < T_NCASES(good); i++)
		if (!T_EQ_U32(imu_ring_init(&r, store, good[i]), 0))
			t_diag("size %u", (unsigned)good[i]);
}

/* A new reader sees only what comes after it; seq numbers every record. */
static void
test_append_read(void)
{
	struct imu_ring_reader rd;
	struct imu_record out[RING];
	uint32_t lost;
	int32_t v = 0;
	size_t n, i;

	fresh();
	append(3, &v);
	imu_ring_reader_init(&ring, &rd);
	T_EQ_U32(imu_ring_unread(&ring, &rd), 0);
	T_EQ_U32(imu_ring_read(&ring, &rd, out, RING, &lost), 0);
	append(5, &v);
	T_EQ_U32(imu_ring_unread(&ring, &rd), 5);
	n = imu_ring_read(&ring, &rd, out, RING, &lost);
	T_EQ_U32(n, 5);
	T_EQ_U32(lost, 0);
	for (i = 0; i < n; i++) {
		T_EQ_U32(out[i].seq, 3 + i);
		T_EQ_I64(out[i].v[0], 3 + (int64_t)i);
		T_EQ_U32(out[i].flags, 0);
	}
	T_EQ_U32(imu_ring_unread(&ring, &rd), 0);
	T_EQ_U32(ring.head_seq, 8);
}

/* Reading in small pieces across the end of the array. */
static void
test_wrap(void)
{
	struct imu_ring_reader rd;
	struct imu_record out[RING];
	uint32_t lost;
	int32_t v = 0, want = 5;
	size_t n, i;
	int round;

	fresh();
	append(5, &v);
	imu_ring_reader_init(&ring, &rd);
	for (round = 0; round < 10; round++) {
		append(6, &v);
		while ((n = imu_ring_read(&ring, &rd, out, 4, &lost)) > 0) {
			T_ASSERT(n <= 4);
			T_EQ_U32(lost, 0);
			for (i = 0; i < n; i++) {
				T_EQ_I64(out[i].v[0], want);
				T_EQ_U32(out[i].seq, (uint32_t)want);
				want++;
			}
		}
	}
	T_EQ_I64(want, v);
}

/*
 * Three readers: one keeps up, one reads every third append, one never
 * reads until the end. Only the last one loses records, and only its
 * own; it sees LOST once.
 */
static void
test_three_readers(void)
{
	struct imu_ring_reader fast, mid, slow;
	struct imu_record out[RING];
	int32_t v = 0, want_fast = 0, want_mid = 0;
	uint32_t lost, unread;
	size_t n, i;
	int k;

	fresh();
	imu_ring_reader_init(&ring, &fast);
	imu_ring_reader_init(&ring, &mid);
	imu_ring_reader_init(&ring, &slow);
	for (k = 0; k < 30; k++) {
		append(2, &v);
		n = imu_ring_read(&ring, &fast, out, RING, &lost);
		T_EQ_U32(n, 2);
		T_EQ_U32(lost, 0);
		for (i = 0; i < n; i++)
			T_EQ_I64(out[i].v[0], want_fast++);
		if (k % 3 == 2) {
			n = imu_ring_read(&ring, &mid, out, RING, &lost);
			T_EQ_U32(n, 6);
			T_EQ_U32(lost, 0);
			for (i = 0; i < n; i++) {
				T_EQ_I64(out[i].v[0], want_mid++);
				T_EQ_U32(out[i].flags, 0);
			}
		}
	}

	unread = imu_ring_unread(&ring, &slow);
	T_EQ_U32(unread, RING);
	n = imu_ring_read(&ring, &slow, out, 3, &lost);
	T_EQ_U32(n, 3);
	T_EQ_U32(lost, 60 - RING);
	T_EQ_U32(slow.lost, 60 - RING);
	T_EQ_I64(out[0].v[0], 60 - RING);
	T_EQ_U32(out[0].flags, IMU_REC_LOST);
	T_EQ_U32(out[1].flags, 0);
	/* The flag is on the copy only. */
	T_EQ_U32(store[out[0].seq % RING].flags, 0);
	n = imu_ring_read(&ring, &slow, out, RING, &lost);
	T_EQ_U32(n, RING - 3);
	T_EQ_U32(lost, 0);
	T_EQ_U32(out[0].flags, 0);
	T_EQ_I64(out[0].v[0], 60 - RING + 3);
	T_EQ_U32(fast.lost, 0);
	T_EQ_U32(mid.lost, 0);
}

/* A reader asking for nothing does not lose its LOST flag. */
static void
test_read_none(void)
{
	struct imu_ring_reader rd;
	struct imu_record out[RING];
	uint32_t lost;
	int32_t v = 0;

	fresh();
	imu_ring_reader_init(&ring, &rd);
	append(RING + 2, &v);
	T_EQ_U32(imu_ring_read(&ring, &rd, out, 0, &lost), 0);
	T_EQ_U32(lost, 0);
	T_EQ_U32(imu_ring_read(&ring, &rd, out, 1, &lost), 1);
	T_EQ_U32(lost, 2);
	T_EQ_U32(out[0].flags, IMU_REC_LOST);
}

/* Exactly one ring of records behind loses nothing. */
static void
test_full_not_lost(void)
{
	struct imu_ring_reader rd;
	struct imu_record out[RING];
	uint32_t lost;
	int32_t v = 0;

	fresh();
	imu_ring_reader_init(&ring, &rd);
	append(RING, &v);
	T_EQ_U32(imu_ring_read(&ring, &rd, out, RING, &lost), RING);
	T_EQ_U32(lost, 0);
	T_EQ_U32(out[0].flags, 0);
	T_EQ_I64(out[0].v[0], 0);
	append(RING + 1, &v);
	T_EQ_U32(imu_ring_read(&ring, &rd, out, RING, &lost), RING);
	T_EQ_U32(lost, 1);
	T_EQ_I64(out[0].v[0], RING + 1);
}

static void
test_flush_unread(void)
{
	struct imu_ring_reader rd;
	struct imu_record out[RING];
	uint32_t lost;
	int32_t v = 0;

	fresh();
	imu_ring_reader_init(&ring, &rd);
	append(3, &v);
	T_EQ_U32(imu_ring_unread(&ring, &rd), 3);
	append(20, &v);
	T_EQ_U32(imu_ring_unread(&ring, &rd), RING);
	imu_ring_flush(&ring, &rd);
	T_EQ_U32(imu_ring_unread(&ring, &rd), 0);
	T_EQ_U32(imu_ring_read(&ring, &rd, out, RING, &lost), 0);
	append(1, &v);
	T_EQ_U32(imu_ring_read(&ring, &rd, out, RING, &lost), 1);
	T_EQ_U32(lost, 0);
	T_EQ_I64(out[0].v[0], 23);
	T_EQ_U32(out[0].flags, 0);
}

/* seq wraps at 2^32 without a break in order or a false loss. */
static void
test_seq_wrap(void)
{
	struct imu_ring_reader rd;
	struct imu_record out[RING];
	uint32_t lost;
	int32_t v = 0;
	size_t n, i;

	fresh();
	ring.head_seq = UINT32_MAX - 2;
	imu_ring_reader_init(&ring, &rd);
	append(6, &v);
	T_EQ_U32(imu_ring_unread(&ring, &rd), 6);
	n = imu_ring_read(&ring, &rd, out, RING, &lost);
	T_EQ_U32(n, 6);
	T_EQ_U32(lost, 0);
	for (i = 0; i < n; i++) {
		T_EQ_I64(out[i].v[0], (int64_t)i);
		T_EQ_U32(out[i].seq, UINT32_MAX - 2 + (uint32_t)i);
	}
	append(RING + 4, &v);
	n = imu_ring_read(&ring, &rd, out, RING, &lost);
	T_EQ_U32(n, RING);
	T_EQ_U32(lost, 4);
	T_EQ_I64(out[0].v[0], 10);
}

static const struct t_case cases[] = {
	T_CASE(test_init),
	T_CASE(test_append_read),
	T_CASE(test_wrap),
	T_CASE(test_three_readers),
	T_CASE(test_read_none),
	T_CASE(test_full_not_lost),
	T_CASE(test_flush_unread),
	T_CASE(test_seq_wrap),
};

int
main(void)
{
	return (t_main(cases, T_NCASES(cases)));
}
