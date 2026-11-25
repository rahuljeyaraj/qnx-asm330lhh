/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * A small test harness for the host tests. Each test program lists its
 * test functions in a table and passes it to t_main():
 *
 *	static const struct t_case cases[] = {
 *		T_CASE(test_something),
 *	};
 *	int main(void) { return (t_main(cases, T_NCASES(cases))); }
 *
 * Output follows the Test Anything Protocol: a plan line, one "ok" or
 * "not ok" line per test, and "#" lines explaining each failure. The exit
 * status is 0 only if every test passed.
 *
 * A failed check marks the current test as failed and lets it go on, so
 * one run shows every failing check. Each check returns true if it
 * passed, so a test can add context with t_diag() or stop early.
 */

#ifndef T_H
#define T_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

struct t_case {
	const char *name;
	void (*fn)(void);
};

#define T_CASE(fn)	{ #fn, fn }
#define T_NCASES(cases) (sizeof(cases) / sizeof((cases)[0]))

#define T_ASSERT(cond)	t_check(__FILE__, __LINE__, (cond), #cond)
#define T_EQ_U32(got, want) \
	t_eq_u32(__FILE__, __LINE__, (got), (want), #got, #want)
#define T_EQ_U64(got, want) \
	t_eq_u64(__FILE__, __LINE__, (got), (want), #got, #want)
#define T_EQ_I64(got, want) \
	t_eq_i64(__FILE__, __LINE__, (got), (want), #got, #want)
/* len bytes at got equal those at want; reports the first difference. */
#define T_EQ_BYTES(got, want, len) \
	t_eq_bytes(__FILE__, __LINE__, (got), (want), (len), #got, #want)

bool t_check(const char *file, int line, bool ok, const char *expr);
bool t_eq_u32(const char *file, int line, uint32_t got, uint32_t want,
    const char *got_expr, const char *want_expr);
bool t_eq_u64(const char *file, int line, uint64_t got, uint64_t want,
    const char *got_expr, const char *want_expr);
bool t_eq_i64(const char *file, int line, int64_t got, int64_t want,
    const char *got_expr, const char *want_expr);
bool t_eq_bytes(const char *file, int line, const uint8_t *got,
    const uint8_t *want, size_t len, const char *got_expr,
    const char *want_expr);
/* Prints a "#" diagnostic line, for context after a failed check. */
void t_diag(const char *fmt, ...);
int t_main(const struct t_case *cases, size_t n);

#endif /* T_H */
