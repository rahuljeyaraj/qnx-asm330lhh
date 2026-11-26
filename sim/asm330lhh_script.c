/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/* Script player for the simulated ASM330LHH; the format is in the header. */

#include <errno.h>
#include <string.h>

#include "asm330lhh_script.h"

#define MAX_TOKENS (2 + SIM_SCRIPT_MAX_ARGS)

/* Argument kinds: a count or duration, or a signed quantity. */
enum arg {
	ARG_MS,
	ARG_N,
	ARG_UG,
	ARG_MDPS,
	ARG_MC,
};

static const struct {
	const char *name;
	enum sim_cmd cmd;
	unsigned int nargs;
	enum arg arg[SIM_SCRIPT_MAX_ARGS];
} cmds[] = {
	{ "motion", SIM_CMD_MOTION, 6,
	    { ARG_UG, ARG_UG, ARG_UG, ARG_MDPS, ARG_MDPS, ARG_MDPS } },
	{ "temp", SIM_CMD_TEMP, 1, { ARG_MC } },
	{ "mute", SIM_CMD_MUTE, 1, { ARG_MS } },
	{ "nack", SIM_CMD_NACK, 1, { ARG_N } },
	{ "power", SIM_CMD_POWER, 0, { ARG_MS } },
	{ "parity", SIM_CMD_PARITY, 0, { ARG_MS } },
	{ "stuck", SIM_CMD_STUCK, 1, { ARG_MS } },
	{ "freeze", SIM_CMD_FREEZE, 1, { ARG_MS } },
	{ "selftest", SIM_CMD_SELFTEST, 2, { ARG_UG, ARG_MDPS } },
	{ "loop", SIM_CMD_LOOP, 0, { ARG_MS } },
};

#define NCMDS (sizeof(cmds) / sizeof(cmds[0]))

struct token {
	const char *p;
	size_t len;
};

/*
 * Parses a decimal number of magnitude at most max, with a leading minus
 * sign if neg_ok. Returns false if it is not one.
 */
static bool
parse_num(const struct token *t, bool neg_ok, uint32_t max, int64_t *out)
{
	uint32_t d, v;
	size_t i;
	bool neg;

	i = 0;
	neg = t->len > 0 && t->p[0] == '-';
	if (neg) {
		if (!neg_ok)
			return (false);
		i = 1;
	}
	if (i == t->len)
		return (false);
	v = 0;
	for (; i < t->len; i++) {
		if (t->p[i] < '0' || t->p[i] > '9')
			return (false);
		d = (uint32_t)(t->p[i] - '0');
		if (v > (max - d) / 10)
			return (false);
		v = v * 10 + d;
	}
	*out = neg ? -(int64_t)v : (int64_t)v;
	return (true);
}

static bool
parse_arg(const struct token *t, enum arg kind, int32_t *out)
{
	int64_t v;
	bool ok;

	switch (kind) {
	case ARG_MS:
		ok = parse_num(t, false, SIM_SCRIPT_MAX_MS, &v);
		break;
	case ARG_N:
		ok = parse_num(t, false, SIM_SCRIPT_MAX_N, &v);
		break;
	case ARG_UG:
		ok = parse_num(t, true, SIM_SCRIPT_MAX_UG, &v);
		break;
	case ARG_MDPS:
		ok = parse_num(t, true, SIM_SCRIPT_MAX_MDPS, &v);
		break;
	case ARG_MC:
		ok = parse_num(t, true, SIM_SCRIPT_MAX_MC, &v);
		break;
	default:
		ok = false;
		break;
	}
	if (ok)
		*out = (int32_t)v;
	return (ok);
}

/*
 * Splits the line [p, end) into tokens, up to a "#". Returns the number
 * of tokens, or MAX_TOKENS + 1 if there are too many.
 */
static size_t
split(const char *p, const char *end, struct token *tok)
{
	size_t n;

	n = 0;
	for (;;) {
		while (p < end && (*p == ' ' || *p == '\t' || *p == '\r'))
			p++;
		if (p == end || *p == '#')
			return (n);
		if (n == MAX_TOKENS)
			return (MAX_TOKENS + 1);
		tok[n].p = p;
		while (p < end && *p != ' ' && *p != '\t' && *p != '\r' &&
		    *p != '#')
			p++;
		tok[n].len = (size_t)(p - tok[n].p);
		n++;
	}
}

static bool
parse_line(const struct token *tok, size_t ntok, struct sim_line *l)
{
	int64_t delay;
	size_t i, k;

	if (ntok < 2 || !parse_num(&tok[0], false, SIM_SCRIPT_MAX_MS, &delay))
		return (false);
	l->delay_ms = (uint32_t)delay;
	for (i = 0; i < NCMDS; i++)
		if (strlen(cmds[i].name) == tok[1].len &&
		    memcmp(cmds[i].name, tok[1].p, tok[1].len) == 0)
			break;
	if (i == NCMDS || ntok != 2 + cmds[i].nargs)
		return (false);
	l->cmd = cmds[i].cmd;
	memset(l->arg, 0, sizeof(l->arg));
	for (k = 0; k < cmds[i].nargs; k++)
		if (!parse_arg(&tok[2 + k], cmds[i].arg[k], &l->arg[k]))
			return (false);
	return (true);
}

/*
 * Parses the len bytes of text into sc and readies it to start. Returns 0,
 * EINVAL for a line that is not a command (its number, from 1, goes to
 * *bad_line), or E2BIG for more than SIM_SCRIPT_LINES commands. A loop
 * must come after some delay, so that playing it takes time.
 */
int
sim_script_parse(struct sim_script *sc, const char *text, size_t len,
    size_t *bad_line)
{
	struct token tok[MAX_TOKENS];
	const char *p, *end, *eol;
	uint64_t total_ms;
	size_t lineno, ntok;

	memset(sc, 0, sizeof(*sc));
	p = text;
	end = text + len;
	lineno = 0;
	total_ms = 0;
	while (p < end) {
		lineno++;
		eol = memchr(p, '\n', (size_t)(end - p));
		if (eol == NULL)
			eol = end;
		ntok = split(p, eol, tok);
		p = eol < end ? eol + 1 : end;
		if (ntok == 0)
			continue;
		*bad_line = lineno;
		if (sc->n == SIM_SCRIPT_LINES)
			return (E2BIG);
		if (!parse_line(tok, ntok, &sc->line[sc->n]))
			return (EINVAL);
		total_ms += sc->line[sc->n].delay_ms;
		if (sc->line[sc->n].cmd == SIM_CMD_LOOP && total_ms == 0)
			return (EINVAL);
		sc->n++;
	}
	*bad_line = 0;
	return (0);
}

/* Starts playing from the first line, timed from the sim's clock now. */
void
sim_script_start(struct sim_script *sc, const struct asm330lhh_sim *s)
{
	sc->next = 0;
	sc->muting = false;
	sc->sticking = false;
	sc->freezing = false;
	sc->due_us = s->now_us;
	if (sc->n > 0)
		sc->due_us += (uint64_t)sc->line[0].delay_ms * 1000;
}

static uint64_t
ms_after(const struct sim_script *sc, int32_t ms)
{
	return (sc->due_us + (uint64_t)ms * 1000);
}

static void
run_line(struct sim_script *sc, struct asm330lhh_sim *s,
    const struct sim_line *l)
{
	switch (l->cmd) {
	case SIM_CMD_MOTION:
		sim_set_motion(s, &l->arg[0], &l->arg[3]);
		break;
	case SIM_CMD_TEMP:
		sim_set_temp(s, l->arg[0]);
		break;
	case SIM_CMD_MUTE:
		sim_fault_mute(s, true);
		sc->muting = true;
		sc->mute_end_us = ms_after(sc, l->arg[0]);
		break;
	case SIM_CMD_NACK:
		sim_fault_nack(s, (uint32_t)l->arg[0]);
		break;
	case SIM_CMD_POWER:
		sim_fault_power_cycle(s);
		break;
	case SIM_CMD_PARITY:
		sim_fault_bad_parity(s);
		break;
	case SIM_CMD_STUCK:
		sim_fault_int_stuck(s, true);
		sc->sticking = true;
		sc->stuck_end_us = ms_after(sc, l->arg[0]);
		break;
	case SIM_CMD_FREEZE:
		sim_fault_freeze(s, true);
		sc->freezing = true;
		sc->freeze_end_us = ms_after(sc, l->arg[0]);
		break;
	case SIM_CMD_SELFTEST:
		sim_set_selftest_delta(s, l->arg[0], l->arg[1]);
		break;
	case SIM_CMD_LOOP:
		break;
	}
}

/*
 * Runs every line that is due on the sim's clock and ends the mute,
 * stuck and freeze periods that are over. Each line is timed from when
 * the previous one was due, so a late call does not shift the rest of the
 * script. At most SIM_SCRIPT_LINES lines run per call, so a looping
 * script cannot hold up the caller. Returns the number of lines run.
 */
size_t
sim_script_run(struct sim_script *sc, struct asm330lhh_sim *s)
{
	const struct sim_line *l;
	size_t ran;

	ran = 0;
	while (ran < SIM_SCRIPT_LINES && sc->next < sc->n &&
	    s->now_us >= sc->due_us) {
		l = &sc->line[sc->next];
		run_line(sc, s, l);
		ran++;
		sc->next = l->cmd == SIM_CMD_LOOP ? 0 : sc->next + 1;
		if (sc->next < sc->n)
			sc->due_us += (uint64_t)sc->line[sc->next].delay_ms *
			    1000;
	}
	if (sc->muting && s->now_us >= sc->mute_end_us) {
		sim_fault_mute(s, false);
		sc->muting = false;
	}
	if (sc->sticking && s->now_us >= sc->stuck_end_us) {
		sim_fault_int_stuck(s, false);
		sc->sticking = false;
	}
	if (sc->freezing && s->now_us >= sc->freeze_end_us) {
		sim_fault_freeze(s, false);
		sc->freezing = false;
	}
	return (ran);
}

/* True once every line has run and no fault period is still in force. */
bool
sim_script_done(const struct sim_script *sc)
{
	return (
	    sc->next >= sc->n && !sc->muting && !sc->sticking && !sc->freezing);
}
