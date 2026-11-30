/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Script player for the simulated ASM330LHH: a list of timed motions and
 * faults, parsed from text and played against a struct asm330lhh_sim on
 * its virtual clock. One command per line:
 *
 *	<delay_ms> <command> [arguments]
 *
 * delay_ms is the time since the previous line ran (for the first line,
 * since sim_script_start()). Commands:
 *
 *	motion ax ay az gx gy gz  acceleration in ug, angular rate in mdps
 *	temp mc			  temperature in milli-degrees C
 *	mute ms			  the sensor is off the bus for ms
 *	nack n			  the next n transfers are not acknowledged
 *	power			  power off and on: the chip boots again
 *	parity			  the next FIFO word has a bad tag parity
 *	stuck ms		  INT2 stays low for ms
 *	freeze ms		  no new samples for ms
 *	selftest ug mdps	  offset the self-test adds on each axis
 *	loop			  start again from the first line
 *
 * Numbers are decimal; motion, temp and selftest take a leading minus
 * sign. "#" starts a comment; blank lines are ignored.
 */

#ifndef ASM330LHH_SCRIPT_H
#define ASM330LHH_SCRIPT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "asm330lhh_sim.h"

#define SIM_SCRIPT_LINES    64	     /* lines in one script */
#define SIM_SCRIPT_MAX_MS   3600000  /* largest delay or duration */
#define SIM_SCRIPT_MAX_N    1000     /* largest count */
#define SIM_SCRIPT_MAX_UG   32000000 /* largest acceleration, 32 g */
#define SIM_SCRIPT_MAX_MDPS 8000000  /* largest angular rate, 8000 dps */
#define SIM_SCRIPT_MAX_MC   200000   /* largest temperature, 200 C */
#define SIM_SCRIPT_MAX_ARGS 6

enum sim_cmd {
	SIM_CMD_MOTION,
	SIM_CMD_TEMP,
	SIM_CMD_MUTE,
	SIM_CMD_NACK,
	SIM_CMD_POWER,
	SIM_CMD_PARITY,
	SIM_CMD_STUCK,
	SIM_CMD_FREEZE,
	SIM_CMD_SELFTEST,
	SIM_CMD_LOOP,
};

struct sim_line {
	uint32_t delay_ms;
	enum sim_cmd cmd;
	int32_t arg[SIM_SCRIPT_MAX_ARGS];
};

struct sim_script {
	struct sim_line line[SIM_SCRIPT_LINES];
	size_t n;		/* lines parsed */
	size_t next;		/* next line to run */
	uint64_t due_us;	/* when line[next] runs, on the sim clock */
	bool muting;		/* a mute line is in force */
	uint64_t mute_end_us;	/* until then */
	bool sticking;		/* a stuck line is in force */
	uint64_t stuck_end_us;	/* until then */
	bool freezing;		/* a freeze line is in force */
	uint64_t freeze_end_us; /* until then */
};

int sim_script_parse(struct sim_script *sc, const char *text, size_t len,
    size_t *bad_line);
void sim_script_start(struct sim_script *sc, const struct asm330lhh_sim *s);
size_t sim_script_run(struct sim_script *sc, struct asm330lhh_sim *s);
bool sim_script_done(const struct sim_script *sc);

#endif /* ASM330LHH_SCRIPT_H */
