/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/* Tests for the script parser and player in sim/asm330lhh_script.c. */

#include <errno.h>
#include <stdio.h>
#include <string.h>

#include "asm330lhh_script.h"
#include "asm330lhh_sim.h"
#include "t.h"

static struct asm330lhh_sim sim;
static struct sim_script sc;

static int
parse(const char *text, size_t *bad_line)
{
	return (sim_script_parse(&sc, text, strlen(text), bad_line));
}

static void
advance_ms(uint32_t ms)
{
	sim_advance_us(&sim, (uint64_t)ms * 1000);
}

static void
test_parse(void)
{
	static const char text[] =
	    "# a tilt and a turn\r\n"
	    "\n"
	    "0 motion 0 -1000000 0 -250000 0 4000000\r\n"
	    "  20\ttemp -40000   # cold\n"
	    "5 mute 30\n"
	    "1 nack 1000\n"
	    "1 power\n"
	    "1 parity\n"
	    "1 stuck 40\n"
	    "1 freeze 3600000\n"
	    "1 motion 32000000 -32000000 0 8000000 -8000000 0\n"
	    "1 temp 200000\n"
	    "1 loop";
	size_t bad;

	if (!T_EQ_U32(parse(text, &bad), 0)) {
		t_diag("line %zu", bad);
		return;
	}
	T_EQ_U32(bad, 0);
	T_EQ_U32(sc.n, 11);
	T_EQ_U32(sc.line[0].delay_ms, 0);
	T_EQ_U32(sc.line[0].cmd, SIM_CMD_MOTION);
	T_EQ_I64(sc.line[0].arg[0], 0);
	T_EQ_I64(sc.line[0].arg[1], -1000000);
	T_EQ_I64(sc.line[0].arg[3], -250000);
	T_EQ_I64(sc.line[0].arg[5], 4000000);
	T_EQ_U32(sc.line[1].delay_ms, 20);
	T_EQ_U32(sc.line[1].cmd, SIM_CMD_TEMP);
	T_EQ_I64(sc.line[1].arg[0], -40000);
	T_EQ_U32(sc.line[2].cmd, SIM_CMD_MUTE);
	T_EQ_I64(sc.line[2].arg[0], 30);
	T_EQ_U32(sc.line[3].cmd, SIM_CMD_NACK);
	T_EQ_I64(sc.line[3].arg[0], 1000);
	T_EQ_U32(sc.line[4].cmd, SIM_CMD_POWER);
	T_EQ_U32(sc.line[5].cmd, SIM_CMD_PARITY);
	T_EQ_U32(sc.line[6].cmd, SIM_CMD_STUCK);
	T_EQ_U32(sc.line[7].cmd, SIM_CMD_FREEZE);
	T_EQ_I64(sc.line[7].arg[0], 3600000);
	T_EQ_I64(sc.line[8].arg[0], 32000000);
	T_EQ_I64(sc.line[8].arg[1], -32000000);
	T_EQ_I64(sc.line[8].arg[3], 8000000);
	T_EQ_I64(sc.line[8].arg[4], -8000000);
	T_EQ_I64(sc.line[9].arg[0], 200000);
	T_EQ_U32(sc.line[10].cmd, SIM_CMD_LOOP);
}

static void
test_parse_errors(void)
{
	static const struct {
		const char *text;
		int error;
		size_t line;
	} c[] = {
		{ "0 jump\n", EINVAL, 1 },
		{ "\n# x\n0 temp\n", EINVAL, 3 },
		{ "0 motion 1 2 3 4 5\n", EINVAL, 1 },
		{ "0 motion 1 2 3 4 5 6 7\n", EINVAL, 1 },
		{ "0 motion 32000001 0 0 0 0 0\n", EINVAL, 1 },
		{ "0 motion 0 0 0 0 0 -8000001\n", EINVAL, 1 },
		{ "0 temp 200001\n", EINVAL, 1 },
		{ "0 temp -200001\n", EINVAL, 1 },
		{ "0 temp -\n", EINVAL, 1 },
		{ "0 temp --5\n", EINVAL, 1 },
		{ "0 temp 5-\n", EINVAL, 1 },
		{ "0 mute -1\n", EINVAL, 1 },
		{ "0 stuck 3600001\n", EINVAL, 1 },
		{ "0 freeze 1x\n", EINVAL, 1 },
		{ "-1 power\n", EINVAL, 1 },
		{ "x power\n", EINVAL, 1 },
		{ "3600001 power\n", EINVAL, 1 },
		{ "0 nack 1001\n", EINVAL, 1 },
		{ "0 nack 99999999999\n", EINVAL, 1 },
		{ "0 power 1\n", EINVAL, 1 },
		{ "0 parity 1\n", EINVAL, 1 },
		{ "0 selftest 1\n", EINVAL, 1 },
		{ "0 selftest 32000001 0\n", EINVAL, 1 },
		{ "0 selftest 0 -8000001\n", EINVAL, 1 },
		{ "power\n", EINVAL, 1 },
		{ "0\n", EINVAL, 1 },
		{ "0 temp 1\n0 loop\n", EINVAL, 2 },
	};
	size_t bad, i;

	for (i = 0; i < T_NCASES(c); i++) {
		bad = 0;
		if (!T_EQ_U32(parse(c[i].text, &bad), c[i].error) ||
		    !T_EQ_U32(bad, c[i].line))
			t_diag("case %zu", i);
	}
}

static void
test_parse_too_long(void)
{
	char text[(SIM_SCRIPT_LINES + 1) * 8];
	size_t bad, i, len;

	len = 0;
	for (i = 0; i < SIM_SCRIPT_LINES + 1; i++)
		len += (size_t)snprintf(text + len, sizeof(text) - len,
		    "1 power\n");
	T_EQ_U32(sim_script_parse(&sc, text, len, &bad), E2BIG);
	T_EQ_U32(bad, SIM_SCRIPT_LINES + 1);
	T_EQ_U32(sim_script_parse(&sc, text, len - 8, &bad), 0);
	T_EQ_U32(sc.n, SIM_SCRIPT_LINES);
}

static void
test_empty(void)
{
	size_t bad;

	T_EQ_U32(parse("", &bad), 0);
	T_EQ_U32(sc.n, 0);
	T_EQ_U32(parse("# nothing\n\n   \n", &bad), 0);
	T_EQ_U32(sc.n, 0);
	sim_init(&sim);
	sim_script_start(&sc, &sim);
	T_EQ_U32(sim_script_run(&sc, &sim), 0);
	T_ASSERT(sim_script_done(&sc));
}

/* Each line runs when due, timed from the previous line. */
static void
test_run_motion(void)
{
	static const char text[] = "10 motion 1 2 3 4 5 6\n"
				   "5 temp 30000\n"
				   "0 motion -1 -2 -3 -4 -5 -6\n";
	size_t bad;

	T_EQ_U32(parse(text, &bad), 0);
	sim_init(&sim);
	advance_ms(7);
	sim_script_start(&sc, &sim);
	advance_ms(9);
	T_EQ_U32(sim_script_run(&sc, &sim), 0);
	T_EQ_I64(sim.accel_ug[2], 1000000);
	advance_ms(1);
	T_EQ_U32(sim_script_run(&sc, &sim), 1);
	T_EQ_I64(sim.accel_ug[0], 1);
	T_EQ_I64(sim.accel_ug[2], 3);
	T_EQ_I64(sim.gyro_mdps[0], 4);
	T_EQ_I64(sim.gyro_mdps[2], 6);
	T_EQ_I64(sim.temp_mc, 25000);
	T_ASSERT(!sim_script_done(&sc));
	/* A late call runs both lines and keeps the timing of the rest. */
	advance_ms(20);
	T_EQ_U32(sim_script_run(&sc, &sim), 2);
	T_EQ_I64(sim.temp_mc, 30000);
	T_EQ_I64(sim.accel_ug[1], -2);
	T_EQ_I64(sim.gyro_mdps[2], -6);
	T_EQ_U64(sc.due_us, 7000 + 15000);
	T_ASSERT(sim_script_done(&sc));
}

/* Fault lines, and the periods that end by themselves. */
static void
test_run_faults(void)
{
	static const char text[] = "0 mute 10\n"
				   "20 stuck 10\n"
				   "20 freeze 10\n"
				   "20 nack 3\n"
				   "0 parity\n"
				   "10 power\n";
	size_t bad;

	T_EQ_U32(parse(text, &bad), 0);
	sim_init(&sim);
	sim_script_start(&sc, &sim);
	T_EQ_U32(sim_script_run(&sc, &sim), 1);
	T_ASSERT(sim.mute);
	advance_ms(9);
	sim_script_run(&sc, &sim);
	T_ASSERT(sim.mute);
	advance_ms(1);
	sim_script_run(&sc, &sim);
	T_ASSERT(!sim.mute);
	advance_ms(10);
	sim_script_run(&sc, &sim);
	T_ASSERT(sim.int_stuck);
	advance_ms(10);
	sim_script_run(&sc, &sim);
	T_ASSERT(!sim.int_stuck);
	advance_ms(10);
	sim_script_run(&sc, &sim);
	T_ASSERT(sim.freeze);
	advance_ms(10);
	sim_script_run(&sc, &sim);
	T_ASSERT(!sim.freeze);
	advance_ms(10);
	T_EQ_U32(sim_script_run(&sc, &sim), 2);
	T_EQ_U32(sim.nack_next, 3);
	T_ASSERT(sim.bad_parity);
	T_ASSERT(!sim.powering);
	T_ASSERT(!sim_script_done(&sc));
	advance_ms(10);
	T_EQ_U32(sim_script_run(&sc, &sim), 1);
	T_ASSERT(sim.powering);
	T_ASSERT(sim_script_done(&sc));
}

/* The selftest line sets the offset the self-test adds, signed. */
static void
test_run_selftest(void)
{
	static const char text[] = "0 selftest 10000 -20000\n"
				   "5 selftest -32000000 8000000\n";
	size_t bad;

	if (!T_EQ_U32(parse(text, &bad), 0))
		return;
	T_EQ_U32(sc.line[0].cmd, SIM_CMD_SELFTEST);
	sim_init(&sim);
	T_EQ_I64(sim.st_accel_ug, SIM_ST_ACCEL_UG);
	T_EQ_I64(sim.st_gyro_mdps, SIM_ST_GYRO_MDPS);
	sim_script_start(&sc, &sim);
	T_EQ_U32(sim_script_run(&sc, &sim), 1);
	T_EQ_I64(sim.st_accel_ug, 10000);
	T_EQ_I64(sim.st_gyro_mdps, -20000);
	advance_ms(5);
	T_EQ_U32(sim_script_run(&sc, &sim), 1);
	T_EQ_I64(sim.st_accel_ug, -32000000);
	T_EQ_I64(sim.st_gyro_mdps, 8000000);
	T_ASSERT(sim_script_done(&sc));
}

/* A fault period still running keeps the script from being done. */
static void
test_done_waits_for_periods(void)
{
	size_t bad;

	T_EQ_U32(parse("0 freeze 50\n", &bad), 0);
	sim_init(&sim);
	sim_script_start(&sc, &sim);
	sim_script_run(&sc, &sim);
	T_ASSERT(!sim_script_done(&sc));
	advance_ms(50);
	sim_script_run(&sc, &sim);
	T_ASSERT(sim_script_done(&sc));
	T_ASSERT(!sim.freeze);
}

/* loop starts again; one call runs at most SIM_SCRIPT_LINES lines. */
static void
test_loop(void)
{
	static const char text[] = "0 temp 1000\n"
				   "10 temp 2000\n"
				   "0 loop\n";
	size_t bad;
	unsigned int i;

	T_EQ_U32(parse(text, &bad), 0);
	sim_init(&sim);
	sim_script_start(&sc, &sim);
	T_EQ_U32(sim_script_run(&sc, &sim), 1);
	T_EQ_I64(sim.temp_mc, 1000);
	advance_ms(10);
	T_EQ_U32(sim_script_run(&sc, &sim), 3);
	T_EQ_I64(sim.temp_mc, 1000);
	T_EQ_U32(sc.next, 1);
	for (i = 0; i < 5; i++) {
		advance_ms(10);
		T_EQ_U32(sim_script_run(&sc, &sim), 3);
	}
	T_ASSERT(!sim_script_done(&sc));
	advance_ms(10000);
	T_EQ_U32(sim_script_run(&sc, &sim), SIM_SCRIPT_LINES);
}

/* A script against a running chip: motion shows in the outputs. */
static void
test_drives_sim(void)
{
	static const char text[] = "50 motion 0 0 -1000000 0 0 0\n";
	uint8_t b[2];
	size_t bad;
	uint8_t v;

	T_EQ_U32(parse(text, &bad), 0);
	sim_init(&sim);
	v = 0xe2;
	T_EQ_U32(sim_write(&sim, SIM_REG_CTRL9_XL, &v, 1), 0);
	v = 0x48; /* 104 Hz, +-4 g */
	T_EQ_U32(sim_write(&sim, SIM_REG_CTRL1_XL, &v, 1), 0);
	sim_script_start(&sc, &sim);
	advance_ms(50);
	sim_script_run(&sc, &sim);
	advance_ms(10);
	T_EQ_U32(sim_read(&sim, SIM_REG_OUTZ_H_A - 1, b, 2), 0);
	T_EQ_I64((int16_t)(uint16_t)(b[0] | b[1] << 8), -8197);
	T_EQ_U32(sim.cnt.rule_violations, 0);
}

static const struct t_case cases[] = {
	T_CASE(test_parse),
	T_CASE(test_parse_errors),
	T_CASE(test_parse_too_long),
	T_CASE(test_empty),
	T_CASE(test_run_motion),
	T_CASE(test_run_faults),
	T_CASE(test_run_selftest),
	T_CASE(test_done_waits_for_periods),
	T_CASE(test_loop),
	T_CASE(test_drives_sim),
};

int
main(void)
{
	return (t_main(cases, T_NCASES(cases)));
}
