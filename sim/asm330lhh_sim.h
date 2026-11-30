/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * A simulated ASM330LHH, for the host tests and for the driver's
 * simulated backend. It is written from the ASM330LHH datasheet (DS,
 * DocID031239) and AN5296 alone, not from ST's register driver or ours,
 * so that a register the driver misreads fails a test instead of being
 * matched by the same mistake. It includes no driver or ST header.
 *
 * The model covers the register map with its reset values, I2C access
 * with auto-increment, power-on boot, the BOOT and SW_RESET bits, the
 * accelerometer, gyroscope and temperature outputs, self-test, the
 * 512-word tagged FIFO with timestamps, the INT2 pin, a set of rules
 * the chip imposes on the host, and faults.
 *
 * Time is virtual: it moves only in sim_delay_us() and sim_advance_us().
 * All chip rates come from one oscillator. The timestamp counter ticks
 * every 25 us, scaled by INTERNAL_FREQ_FINE (DS INTERNAL_FREQ_FINE,
 * AN5296 §6). The model takes the 6667 Hz base rate as exactly 40000/6
 * Hz, so one sample at ODR coefficient c (DS Table 118) lasts 6 * c
 * ticks: 384 ticks at 104 Hz.
 *
 * Seen on the chip (M9), where the documents leave it open:
 *   - Words written in one FIFO time slot come in this order: timestamp,
 *     temperature, gyroscope, accelerometer (sim_set_ts_last() moves the
 *     timestamp to the end, to test the decoder). The first slot after
 *     the FIFO starts has a temperature word if temperature is batched.
 *   - A timestamp word carries the TAG_CNT of the data of its slot.
 *   - DIFF_FIFO counts the word shown in FIFO_DATA_OUT_TAG..Z_H; reading
 *     FIFO_DATA_OUT_Z_H (7Eh) removes it. An empty FIFO reads as the
 *     last word read.
 *   - TAG_CNT restarts at 0 when the FIFO leaves bypass mode.
 *   - FIFO_WTM_IA and the INT2 pin are set while unread words >= WTM; a
 *     watermark of 0 never sets them.
 *   - In continuous mode a full FIFO overwrites the oldest word and sets
 *     FIFO_FULL_IA and both overrun flags; reading words clears
 *     FIFO_OVR_IA, reading FIFO_STATUS2 clears FIFO_OVR_LATCHED.
 *   - SW_RESET keeps DEVICE_CONF in CTRL9_XL and sets the timestamp
 *     counter to 0. Writing AA to TIMESTAMP2 does nothing while both
 *     sensors are off.
 *   - The chip's own output swings after turn-on ended inside the windows
 *     below. Samples within 35 ms (accelerometer, DS Table 4 Ton) or
 *     70 ms (gyroscope, AN5296 Table 45 note) of turn-on read
 *     SIM_SETTLING_RAW on every axis, so a test can tell them apart.
 *   - The first temperature word after turn-on reads wrong; the model
 *     gives SIM_SETTLING_RAW for 35 ms after the accelerometer turns on.
 *
 * Choices the documents leave open, not checked on the chip:
 *   - The timestamp decimation count restarts at 0 when the FIFO leaves
 *     bypass mode.
 *   - FIFO_FULL_IA is set from 511 unread words on (DS FIFO_STATUS2: full
 *     at the next write).
 *   - In FIFO mode a full FIFO drops new words and sets no overrun flag.
 *   - Bypass mode clears FIFO_OVR_IA with the contents; FIFO_OVR_LATCHED
 *     stays until FIFO_STATUS2 is read.
 *   - The temperature output updates at 52 Hz while either sensor is on
 *     (DS Table 4, TODR); the temperature batch rate 1.6 Hz is taken as
 *     ODR coefficient 4096.
 *   - Power-on clears the timestamp counter.
 *   - During power-on boot the chip does not acknowledge; during a BOOT
 *     or SW_RESET in progress it answers, and any access other than a
 *     one-byte read of CTRL3_C counts as a rule violation.
 * Not modelled: BDU (a burst read is atomic here), the FIFO trigger modes
 * 3, 4 and 7, STOP_ON_WTM, the CFG-change sensor, COUNTER_BDR, data-ready
 * routing, the embedded functions, filters and user offsets, open-drain
 * and active-low INT pins. Setting one of these counts a rule violation
 * where the driver must never do it.
 *
 * Not thread-safe; one caller at a time.
 */

#ifndef ASM330LHH_SIM_H
#define ASM330LHH_SIM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Register addresses (DS Table 18). */
#define SIM_REG_PIN_CTRL	   0x02
#define SIM_REG_FIFO_CTRL1	   0x07
#define SIM_REG_FIFO_CTRL2	   0x08
#define SIM_REG_FIFO_CTRL3	   0x09
#define SIM_REG_FIFO_CTRL4	   0x0a
#define SIM_REG_COUNTER_BDR_REG1   0x0b
#define SIM_REG_COUNTER_BDR_REG2   0x0c
#define SIM_REG_INT1_CTRL	   0x0d
#define SIM_REG_INT2_CTRL	   0x0e
#define SIM_REG_WHO_AM_I	   0x0f
#define SIM_REG_CTRL1_XL	   0x10
#define SIM_REG_CTRL2_G		   0x11
#define SIM_REG_CTRL3_C		   0x12
#define SIM_REG_CTRL4_C		   0x13
#define SIM_REG_CTRL5_C		   0x14
#define SIM_REG_CTRL6_C		   0x15
#define SIM_REG_CTRL7_G		   0x16
#define SIM_REG_CTRL8_XL	   0x17
#define SIM_REG_CTRL9_XL	   0x18
#define SIM_REG_CTRL10_C	   0x19
#define SIM_REG_ALL_INT_SRC	   0x1a
#define SIM_REG_WAKE_UP_SRC	   0x1b
#define SIM_REG_D6D_SRC		   0x1d
#define SIM_REG_STATUS_REG	   0x1e
#define SIM_REG_OUT_TEMP_L	   0x20
#define SIM_REG_OUTX_L_G	   0x22
#define SIM_REG_OUTX_L_A	   0x28
#define SIM_REG_OUTZ_H_A	   0x2d
#define SIM_REG_FIFO_STATUS1	   0x3a
#define SIM_REG_FIFO_STATUS2	   0x3b
#define SIM_REG_TIMESTAMP0	   0x40
#define SIM_REG_TIMESTAMP2	   0x42
#define SIM_REG_TIMESTAMP3	   0x43
#define SIM_REG_INT_CFG0	   0x56
#define SIM_REG_INT_CFG1	   0x58
#define SIM_REG_THS_6D		   0x59
#define SIM_REG_WAKE_UP_THS	   0x5b
#define SIM_REG_WAKE_UP_DUR	   0x5c
#define SIM_REG_FREE_FALL	   0x5d
#define SIM_REG_MD1_CFG		   0x5e
#define SIM_REG_MD2_CFG		   0x5f
#define SIM_REG_INTERNAL_FREQ_FINE 0x63
#define SIM_REG_X_OFS_USR	   0x73
#define SIM_REG_Z_OFS_USR	   0x75
#define SIM_REG_FIFO_DATA_OUT_TAG  0x78
#define SIM_REG_FIFO_DATA_OUT_Z_H  0x7e

#define SIM_WHO_AM_I		   0x6b

/* FIFO size: 512 words of a tag byte and six data bytes (AN5296 §7). */
#define SIM_FIFO_WORDS 512
#define SIM_WORD_LEN   7

/* TAG_SENSOR values (AN5296 Table 41). */
#define SIM_TAG_GYRO  0x01
#define SIM_TAG_ACCEL 0x02
#define SIM_TAG_TEMP  0x03
#define SIM_TAG_TS    0x04

/* Times, in microseconds of virtual time. */
#define SIM_BOOT_US	10000 /* power-on boot and BOOT (AN5296 §5.6) */
#define SIM_SW_RESET_US 50    /* SW_RESET (AN5296 §5.6) */

/* Settling after turn-on, in 25 us timestamp ticks of chip time. */
#define SIM_XL_SETTLE_TICKS 1400 /* 35 ms, DS Table 4 Ton */
#define SIM_G_SETTLE_TICKS  2800 /* 70 ms, AN5296 Table 45 note */

/* Every axis of a sample taken while the sensor settles. */
#define SIM_SETTLING_RAW 0x5a5a

/*
 * Default self-test offsets on each axis, inside the DS Table 3 limits:
 * 40..1700 mg for the accelerometer at any full scale, 150..700 dps for
 * the gyroscope at +-2000 dps (the full scale AN5296 §9 tests at).
 */
#define SIM_ST_ACCEL_UG	 500000
#define SIM_ST_GYRO_MDPS 300000

struct sim_counters {
	uint32_t xfers;	     /* sim_read() and sim_write() calls */
	uint32_t nacks;	     /* transfers refused with EIO */
	uint32_t bad_access; /* reserved register, or a read-only one written */
	uint32_t rule_violations; /* see sim->rule for the last one */
	uint32_t int2_edges;	  /* rising edges on the INT2 pin */
	uint32_t words_in;	  /* words written into the FIFO */
	uint32_t words_out;	  /* words read out of the FIFO */
	uint32_t words_lost;	  /* oldest words overwritten (continuous) */
	uint32_t words_dropped;	  /* new words dropped (FIFO mode, full) */
	uint32_t boots;		  /* power-on boots and BOOT reboots done */
	uint32_t sw_resets;	  /* software resets done */
};

/* One simulated chip. Fields are read by tests; change them only here. */
struct asm330lhh_sim {
	uint64_t now_us;   /* virtual time */
	uint64_t osc;	   /* chip ticks since sim_init() (25 us nominal) */
	uint64_t osc_frac; /* remainder of the time-to-tick conversion */
	uint32_t ts;	   /* the timestamp counter, TIMESTAMP0..3 */

	uint8_t reg[256]; /* control registers; outputs are kept below */

	bool powering;	/* power-on boot: no answer on the bus */
	bool rebooting; /* BOOT in progress */
	bool resetting; /* SW_RESET in progress */
	uint64_t power_end_us;
	uint64_t reboot_end_us;
	uint64_t reset_end_us;
	bool i2c_off; /* I2C_disable was set; until power-on */

	/* Sensors. */
	uint64_t xl_on_osc; /* tick the accelerometer last turned on */
	uint64_t g_on_osc;  /* tick the gyroscope last turned on */
	int16_t xl_raw[3];  /* OUTX_A..OUTZ_A */
	int16_t g_raw[3];   /* OUTX_G..OUTZ_G */
	int16_t t_raw;	    /* OUT_TEMP */
	uint8_t status;	    /* STATUS_REG: XLDA, GDA, TDA */
	int32_t accel_ug[3];
	int32_t gyro_mdps[3];
	int32_t temp_mc;
	int32_t st_accel_ug; /* self-test offset on each axis */
	int32_t st_gyro_mdps;

	/* FIFO. */
	uint8_t fifo[SIM_FIFO_WORDS][SIM_WORD_LEN];
	size_t head;			/* oldest word */
	size_t count;			/* unread words */
	uint8_t fifo_out[SIM_WORD_LEN]; /* the last word read */
	bool ovr_ia;			/* FIFO_OVR_IA */
	bool ovr_latched;		/* FIFO_OVR_LATCHED */
	uint32_t slot; /* time slots since the FIFO left bypass */
	bool temp_due; /* a temperature word waits for the next slot */
	bool ts_last;  /* the timestamp word comes last in its slot */

	bool int2; /* INT2 pin level */

	/* Faults. */
	uint32_t nack_next; /* transfers still to refuse */
	bool mute;	    /* no answer on the bus, INT2 low */
	bool int_stuck;	    /* INT2 held low */
	bool freeze;	    /* no new samples */
	bool bad_parity;    /* next FIFO word has a wrong tag parity */

	const char *rule; /* the last rule violation, for messages */
	struct sim_counters cnt;
};

void sim_init(struct asm330lhh_sim *s);

/* The bus: the same operations the driver's struct imu_bus_ops has. */
int sim_read(struct asm330lhh_sim *s, uint8_t reg, uint8_t *buf, size_t len);
int sim_write(struct asm330lhh_sim *s, uint8_t reg, const uint8_t *buf,
    size_t len);
void sim_delay_us(struct asm330lhh_sim *s, uint32_t us);
uint64_t sim_now_ns(const struct asm330lhh_sim *s);
void sim_advance_us(struct asm330lhh_sim *s, uint64_t us);

/* Outputs. */
bool sim_int2_level(const struct asm330lhh_sim *s);
size_t sim_fifo_level(const struct asm330lhh_sim *s);

/* What the chip senses. */
void sim_set_motion(struct asm330lhh_sim *s, const int32_t accel_ug[3],
    const int32_t gyro_mdps[3]);
void sim_set_temp(struct asm330lhh_sim *s, int32_t mc);
void sim_set_selftest_delta(struct asm330lhh_sim *s, int32_t accel_ug,
    int32_t gyro_mdps);
void sim_set_freq_fine(struct asm330lhh_sim *s, int8_t freq_fine);
void sim_set_timestamp(struct asm330lhh_sim *s, uint32_t ticks);

/*
 * Moves the timestamp word of each slot behind the data words, the other
 * order the documents allow, so the driver can be tested with both.
 */
void sim_set_ts_last(struct asm330lhh_sim *s, bool on);

/* Faults. */
void sim_fault_nack(struct asm330lhh_sim *s, uint32_t n);
void sim_fault_mute(struct asm330lhh_sim *s, bool on);
void sim_fault_power_cycle(struct asm330lhh_sim *s);
void sim_fault_bad_parity(struct asm330lhh_sim *s);
void sim_fault_int_stuck(struct asm330lhh_sim *s, bool on);
void sim_fault_freeze(struct asm330lhh_sim *s, bool on);

#endif /* ASM330LHH_SIM_H */
