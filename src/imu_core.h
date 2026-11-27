/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The sequences that set the sensor up, change its set-up, shut it down
 * and test it, written against ST's register driver (st/) through the
 * bus operations of imu_bus.h. Portable C99: the host tests run the same
 * code against the simulated chip.
 *
 * Only the chip thread calls these functions; they are not thread-safe.
 * Each one blocks for the time the chip needs (boot, reset, settling),
 * up to about 100 ms, and returns 0 or a positive errno.
 *
 * The glue hands the core a drain hook, which the core calls where a
 * sequence must not lose the words already in the FIFO, an interrupt
 * hook, which arms the INT2 event before the chip is told to raise it, so
 * no edge is missed, and a records hook, which takes the records that
 * imu_core_drain() decodes. The drain hook normally calls
 * imu_core_drain().
 */

#ifndef IMU_CORE_H
#define IMU_CORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "imu.h"
#include "imu_bus.h"
#include "imu_fifo.h"
#include "imu_part.h"
#include "imu_st.h"

/*
 * Words read from the FIFO in one I2C transfer, so other devices on the
 * bus are not held off for long: 32 by default, at most the whole FIFO
 * (512 words, AN5296 §7).
 */
#define IMU_BURST_DEFAULT 32
#define IMU_BURST_MAX	  512

/* Records collected before they are handed to the records hook. */
#define IMU_CORE_RECS 64

struct imu_core_hooks {
	void *arg; /* first argument of both hooks */
	/*
	 * Arms (true) or disarms (false) the interrupt event for INT2.
	 * Called before the chip is told to drive INT2, and again, with
	 * false, when the chip is shut down. May be NULL.
	 */
	int (*int_arm)(void *arg, bool arm);
	/*
	 * Reads the FIFO until the watermark flag drops and hands the words
	 * on. Called with the sensors off in a reconfiguration or self-test,
	 * and at the end of a bring-up if the flag is already set. May be
	 * NULL.
	 */
	int (*drain)(void *arg);
	/*
	 * Takes n records that imu_core_drain() decoded, in order. Called
	 * from imu_core_drain() and from the sequences, which hand on words
	 * the decoder still held. The caller takes the ring lock here. May
	 * be NULL.
	 */
	void (*records)(void *arg, const struct imu_record *r, size_t n);
};

struct imu_core_stats {
	uint32_t drains;   /* imu_core_drain() calls */
	uint32_t bursts;   /* FIFO burst reads */
	uint32_t words;	   /* FIFO words read */
	uint32_t overruns; /* status reads that showed a FIFO overrun */
};

/* A configuration with the table entries it selects. */
struct imu_core_setup {
	struct imu_config cfg;
	const struct imu_odr *odr;
	const struct imu_odr *temp;
	const struct imu_fs *accel_fs;
	const struct imu_fs *gyro_fs;
	const struct imu_ts_dec *ts_dec;
};

/* Owned by the caller (the chip thread); fields are read-only for others. */
struct imu_core {
	struct imu_st st;
	const struct imu_part *part;
	struct imu_core_hooks hooks;
	struct imu_core_setup cur; /* the set-up the chip runs, or last ran */
	bool running;		   /* both sensors are on */

	/*
	 * What the chip registers must hold while it runs, for
	 * imu_core_check(): CTRL1_XL, CTRL2_G, CTRL3_C, then INT2_CTRL.
	 */
	uint8_t exp_ctrl[3];
	uint8_t exp_int2;

	/*
	 * For the FIFO decoder. freq_fine is INTERNAL_FREQ_FINE as read at
	 * the last bring-up. The settle ends are timestamp counter values
	 * (modulo 2^32) after which the accelerometer and the gyroscope
	 * have settled; samples before them get IMU_REC_SETTLING.
	 * on_host_ns is now_ns() when the sensors came on. next_flags are
	 * the IMU_REC_* flags the last sequence gave the decoder for its
	 * first record.
	 */
	int8_t freq_fine;
	uint32_t on_ticks; /* the counter when the sensors came on */
	uint32_t xl_settle_end;
	uint32_t g_settle_end;
	uint64_t on_host_ns;
	uint8_t next_flags;

	uint32_t bringups; /* bring-ups that reached the sensors-on step */

	/* The FIFO path. */
	struct imu_fifo fifo;
	uint32_t burst; /* words per burst read */
	struct imu_core_stats stats;
	uint8_t buf[IMU_BURST_MAX * IMU_FIFO_WORD_LEN];
	struct imu_record recs[IMU_CORE_RECS];
	size_t nrecs;
};

/* Fills cfg with the defaults: 104 Hz, +-4 g, +-500 dps, watermark 30. */
void imu_core_default_config(struct imu_config *cfg);

/*
 * Checks cfg against what the part can do and what the bus can carry
 * (design: ODR up to 416 Hz, one FIFO batch rate for both sensors,
 * temperature no faster than the data rate). Does no I/O. Returns 0 or
 * EINVAL.
 */
int imu_core_cfg_check(const struct imu_part *part,
    const struct imu_config *cfg);

/* Sets up core to use part through ops. Does no I/O. hooks may be NULL. */
void imu_core_init(struct imu_core *core, const struct imu_part *part,
    const struct imu_bus_ops *ops, void *arg,
    const struct imu_core_hooks *hooks);

/*
 * Brings the chip up with cfg: probe, power-down, reboot, reset, set-up,
 * sensors on, and a drain if the watermark flag is already set. Returns
 * EINVAL for a bad cfg before any I/O; the probe's errno if the chip does
 * not answer (nothing is written then); ENODEV if it is not this part;
 * ETIMEDOUT if a reboot or reset does not finish; otherwise the errno of
 * the failed transfer. A failed start leaves the sensors off or in a
 * state the next start repairs.
 */
int imu_core_start(struct imu_core *core, const struct imu_config *cfg);

/*
 * Runs the bring-up again with the set-up the chip had, after a chip
 * reset or a lost connection. The chip may be rebooting, so a missing
 * answer is retried for up to 50 ms. The first record afterwards gets
 * IMU_REC_LOST | IMU_REC_RESTART. EINVAL if start never succeeded.
 */
int imu_core_reinit(struct imu_core *core);

/*
 * Changes the set-up of a running chip: both sensors off, drain, new
 * set-up, both on. The timestamp counter keeps counting from where it
 * stopped. The first record afterwards gets IMU_REC_CONFIG. A failure
 * after the checks leaves the sensors off; the caller then calls
 * imu_core_reinit(), which uses the old set-up.
 */
int imu_core_reconfig(struct imu_core *core, const struct imu_config *cfg);

/*
 * Shuts the chip down on a best-effort basis: INT2 off, both sensors off,
 * FIFO bypass, event disarmed. Keeps going after an error and returns the
 * first one.
 */
int imu_core_stop(struct imu_core *core);

/*
 * Runs the accelerometer and gyroscope self-tests (AN5296 §9) and brings
 * the chip back up with the current set-up. Fills res with a result for
 * each sensor. Returns 0 if both tests ran (whatever they found), else
 * the first errno, so the caller can start recovery. The first record
 * afterwards gets IMU_REC_CONFIG | IMU_REC_LOST.
 */
int imu_core_selftest(struct imu_core *core, struct imu_selftest *res);

/*
 * Compares the control registers with what the core wrote. Sets *match
 * to false if the chip lost its set-up (reset, brown-out). Two reads.
 * EINVAL if the sensors are not running.
 */
int imu_core_check(struct imu_core *core, bool *match);

/*
 * Reads the FIFO watermark flag (FIFO_WTM_IA) into *set: whether INT2 is
 * high now. One read. EINVAL if the sensors are not running.
 */
int imu_core_wtm(struct imu_core *core, bool *set);

/*
 * Data may have been lost (a FIFO read failed part-way): hands on the
 * words the decoder holds, and the next record gets IMU_REC_LOST.
 */
void imu_core_mark_lost(struct imu_core *core);

/* Reads the 32-bit timestamp counter (TIMESTAMP0..3). */
int imu_core_time_now(struct imu_core *core, uint32_t *ticks);

/*
 * Sets the words per FIFO burst read (-B). EINVAL unless 1 to
 * IMU_BURST_MAX.
 */
int imu_core_set_burst(struct imu_core *core, uint32_t words);

/*
 * Reads the FIFO and hands the decoded records to the records hook. Called
 * by the chip thread on an INT2 pulse, on a timer tick that finds the
 * watermark flag set, and from the drain hook.
 *
 * The INT2 line is a level that only makes an edge when it rises, so the
 * drain goes on until a status read shows the watermark flag clear
 * (ASM330LHH datasheet, FIFO_STATUS2) and the words it counted have been
 * read. While the sensors run it does at most four bursts; if it is not
 * done then, *more is set and the caller calls again soon, so a fast
 * stream cannot keep the chip thread here. With the sensors off nothing
 * new arrives, and the FIFO is read until it is empty.
 *
 * Returns 0 or the errno of a failed transfer; the records decoded before
 * it are handed on either way.
 */
int imu_core_drain(struct imu_core *core, bool *more);

#endif /* IMU_CORE_H */
