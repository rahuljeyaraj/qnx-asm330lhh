/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The FIFO word decoder: turns the 7-byte words of the ASM330LHH FIFO
 * into timestamped records (struct imu_record). Pure portable C99: no
 * I/O, no clock, no locks. Only the chip thread uses a decoder.
 *
 * A word is a tag byte and six data bytes (AN5296 §7.2.9). The tag names
 * the sensor and a 2-bit time-slot counter, TAG_CNT, which steps once per
 * batch event of the main sensors (AN5296 §7.4). Every word of one time
 * slot shares a sample time. A timestamp word gives that time as the
 * chip's 32-bit counter (AN5296 §6, Table 44); a slot without one gets
 * its time from the last timestamp word and the batch rate, and its
 * records are flagged IMU_REC_T_EST.
 *
 * Whether the timestamp word comes before or after the data words of its
 * slot is not documented, so the decoder holds the data words of a slot
 * whose time is not known yet until the slot's timestamp word or the
 * next slot arrives. The caller flushes held words at the end of each
 * drain, when the FIFO holds no part of a slot.
 *
 * After an overrun, an unknown number of slots is missing, so the last
 * timestamp word says nothing about the words that follow. They are held
 * until the next timestamp word and timed back from it.
 */

#ifndef IMU_FIFO_H
#define IMU_FIFO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "imu.h"

/* One FIFO word: tag, then X_L, X_H, Y_L, Y_H, Z_L, Z_H (AN5296 §7.2.9). */
#define IMU_FIFO_WORD_LEN 7

/*
 * Data words of one slot the decoder may hold: gyroscope, accelerometer
 * and temperature.
 */
#define IMU_FIFO_HOLD_MAX 3

/* The most records one call of imu_fifo_word() or imu_fifo_flush() makes. */
#define IMU_FIFO_OUT_MAX (IMU_FIFO_HOLD_MAX + 1)

/* What the decoder needs to know about a run of the sensors. */
struct imu_fifo_setup {
	uint32_t accel_ug_per_lsb;
	uint32_t gyro_udps_per_lsb;
	uint32_t slot_ticks; /* timestamp ticks from one slot to the next */
	int8_t freq_fine;    /* INTERNAL_FREQ_FINE */
	/*
	 * Timestamp counter values (modulo 2^32): when the sensors came on,
	 * and from when on each sensor has settled.
	 */
	uint32_t on_ticks;
	uint32_t xl_settle_end;
	uint32_t g_settle_end;
	uint64_t on_host_ns; /* host time when the sensors came on */
	/*
	 * The counter was reset since the last run (a bring-up), so its
	 * values start again near 0. Otherwise (a reconfiguration) it went
	 * on from where it stopped.
	 */
	bool restart;
	uint8_t flags; /* IMU_REC_* flags for the first record of the run */
};

struct imu_fifo_stats {
	uint32_t words;	    /* words decoded */
	uint32_t bad_words; /* dropped: bad tag parity or unknown tag */
	uint32_t records;   /* records made */
	uint32_t t_est;	    /* records whose time was estimated */
};

/* A data word whose slot time is not known yet. */
struct imu_fifo_held {
	uint8_t kind; /* IMU_REC_ACCEL, _GYRO, _TEMP */
	int16_t raw[3];
	int64_t slot;
};

/* Owned by the chip thread; the fields are private to imu_fifo.c. */
struct imu_fifo {
	struct imu_fifo_setup s;

	/* Sensor time = ns_base + the counter in ns. */
	int64_t ns_base;
	uint64_t ticks;	 /* last counter value seen, extended to 64 bits */
	uint64_t xl_end; /* settle ends, extended to 64 bits */
	uint64_t g_end;

	/* Time slots. */
	bool started; /* a word of this run has been seen */
	uint8_t cnt;  /* TAG_CNT of the current slot */
	int64_t slot; /* number of the current slot in this run */
	/*
	 * The slot of the last timestamp word and its time. Before the
	 * first one of a run, slot -1 at the turn-on time.
	 */
	int64_t ref_slot;
	uint64_t ref_ticks;
	bool lost_ts; /* words were lost since the last timestamp word */

	struct imu_fifo_held held[IMU_FIFO_HOLD_MAX];
	size_t nheld;

	uint8_t flags; /* flags still to put on the next record */

	/* The last record made, for the re-init offset and to keep order. */
	uint64_t last_ns[4]; /* per kind */
	uint8_t have_kind;   /* bit (1 << kind) set once last_ns[kind] is */
	bool have_last;
	uint64_t last_t_ns;
	uint64_t last_host_ns;
	uint64_t host_ns; /* host time of the words being decoded */

	struct imu_fifo_stats stats;
};

/* Sets f up with no run. Does no I/O. */
void imu_fifo_init(struct imu_fifo *f);

/*
 * Starts a run: called each time the sensors come on with a new set-up.
 * After a restart (bring-up) the first record's time is the last record's
 * time plus the host time that passed since then (design: re-init), so
 * sensor time never goes back. Held words of the last run must have been
 * flushed first; any left are dropped.
 */
void imu_fifo_setup(struct imu_fifo *f, const struct imu_fifo_setup *s);

/* The host time at which the words that follow were read. */
void imu_fifo_now(struct imu_fifo *f, uint64_t host_ns);

/*
 * Words were lost (FIFO overrun). Releases the words held from before the
 * loss into out and returns how many (at most IMU_FIFO_HOLD_MAX); the next
 * record after them gets IMU_REC_LOST.
 */
size_t imu_fifo_lost(struct imu_fifo *f,
    struct imu_record out[IMU_FIFO_OUT_MAX]);

/*
 * Decodes one word. Fills out with 0 to IMU_FIFO_OUT_MAX records, in FIFO
 * order, and returns how many: held words of an earlier slot come out
 * ahead of the word's own record. A bad word is dropped and counted.
 * Records have seq 0; the ring numbers them.
 */
size_t imu_fifo_word(struct imu_fifo *f, const uint8_t w[IMU_FIFO_WORD_LEN],
    struct imu_record out[IMU_FIFO_OUT_MAX]);

/*
 * Releases the held words with an estimated time. Returns how many
 * records it put in out (at most IMU_FIFO_HOLD_MAX).
 */
size_t imu_fifo_flush(struct imu_fifo *f,
    struct imu_record out[IMU_FIFO_OUT_MAX]);

/*
 * The sensor time, in the time base of the records, of a timestamp
 * counter value read now (TIMESTAMP0..3) during the current run. The
 * counter only counts up from the last value the decoder saw, so a
 * smaller value means it wrapped once. Changes nothing.
 */
uint64_t imu_fifo_time_ns(const struct imu_fifo *f, uint32_t ticks);

#endif /* IMU_FIFO_H */
