/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The record ring that every client reads from. One writer (the chip
 * thread) appends; each reader (an open file descriptor) has its own
 * position, so a slow reader loses only its own records and never holds
 * the others up. Portable C99.
 *
 * The ring has no lock of its own: the caller holds the ring lock around
 * every call (design: locking).
 *
 * Every record appended gets the next sequence number (imu_record.seq),
 * and is stored at seq modulo the ring size. The size is a power of two,
 * so that stays true when seq wraps at 2^32. A reader that falls 2^32
 * records or more behind cannot tell how far behind it is; at the
 * fastest rate that takes weeks without a read.
 */

#ifndef IMU_RING_H
#define IMU_RING_H

#include <stddef.h>
#include <stdint.h>

#include "imu.h"

struct imu_ring {
	struct imu_record *rec; /* size records, owned by the caller */
	uint32_t size;		/* a power of two */
	uint32_t head_seq;	/* seq of the next record to append */
};

struct imu_ring_reader {
	uint32_t next_seq; /* seq of the next record to read */
	uint32_t lost;	   /* records this reader has lost in all */
};

/*
 * Sets r up over buf, which holds size records. Returns EINVAL if size
 * is not a power of two, else 0.
 */
int imu_ring_init(struct imu_ring *r, struct imu_record *buf, uint32_t size);

/* Appends n records, numbering them. The oldest ones are overwritten. */
void imu_ring_append(struct imu_ring *r, const struct imu_record *in, size_t n);

/* Starts rd at the newest position: it sees only records appended later. */
void imu_ring_reader_init(const struct imu_ring *r, struct imu_ring_reader *rd);

/*
 * Copies up to max records for rd into out, oldest first, and returns how
 * many. If records were overwritten before rd read them, rd moves on to
 * the oldest record still in the ring, *lost is set to how many it missed
 * (else 0), and the first record copied gets IMU_REC_LOST in this copy
 * only.
 */
size_t imu_ring_read(const struct imu_ring *r, struct imu_ring_reader *rd,
    struct imu_record *out, size_t max, uint32_t *lost);

/* Moves rd to the newest position, dropping what it has not read. */
void imu_ring_flush(const struct imu_ring *r, struct imu_ring_reader *rd);

/* Records rd can still read (at most the ring size). */
uint32_t imu_ring_unread(const struct imu_ring *r,
    const struct imu_ring_reader *rd);

#endif /* IMU_RING_H */
