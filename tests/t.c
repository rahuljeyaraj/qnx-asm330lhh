/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>

#include "t.h"

/* Set by a failed check, cleared before each test. */
static bool t_failed;

bool
t_check(const char *file, int line, bool ok, const char *expr)
{
	if (!ok) {
		t_failed = true;
		printf("#   %s:%d: check failed: %s\n", file, line, expr);
	}
	return (ok);
}

bool
t_eq_u32(const char *file, int line, uint32_t got, uint32_t want,
    const char *got_expr, const char *want_expr)
{
	if (got == want)
		return (true);
	t_failed = true;
	printf("#   %s:%d: %s == %s\n", file, line, got_expr, want_expr);
	printf("#     got  0x%08" PRIx32 "\n", got);
	printf("#     want 0x%08" PRIx32 "\n", want);
	return (false);
}

bool
t_eq_u64(const char *file, int line, uint64_t got, uint64_t want,
    const char *got_expr, const char *want_expr)
{
	if (got == want)
		return (true);
	t_failed = true;
	printf("#   %s:%d: %s == %s\n", file, line, got_expr, want_expr);
	printf("#     got  %" PRIu64 "\n", got);
	printf("#     want %" PRIu64 "\n", want);
	return (false);
}

bool
t_eq_i64(const char *file, int line, int64_t got, int64_t want,
    const char *got_expr, const char *want_expr)
{
	if (got == want)
		return (true);
	t_failed = true;
	printf("#   %s:%d: %s == %s\n", file, line, got_expr, want_expr);
	printf("#     got  %" PRId64 "\n", got);
	printf("#     want %" PRId64 "\n", want);
	return (false);
}

bool
t_eq_bytes(const char *file, int line, const uint8_t *got, const uint8_t *want,
    size_t len, const char *got_expr, const char *want_expr)
{
	size_t i;

	for (i = 0; i < len; i++) {
		if (got[i] != want[i])
			break;
	}
	if (i == len)
		return (true);
	t_failed = true;
	printf("#   %s:%d: %s == %s (%zu bytes)\n", file, line, got_expr,
	    want_expr, len);
	printf("#     first difference at byte %zu: got 0x%02x, want 0x%02x\n",
	    i, got[i], want[i]);
	return (false);
}

void
t_diag(const char *fmt, ...)
{
	va_list ap;

	printf("#   ");
	va_start(ap, fmt);
	vprintf(fmt, ap);
	va_end(ap);
	printf("\n");
}

int
t_main(const struct t_case *cases, size_t n)
{
	size_t i, nfail;

	nfail = 0;
	printf("1..%zu\n", n);
	for (i = 0; i < n; i++) {
		t_failed = false;
		cases[i].fn();
		if (t_failed)
			nfail++;
		printf("%s %zu - %s\n", t_failed ? "not ok" : "ok", i + 1,
		    cases[i].name);
	}
	if (nfail != 0)
		printf("# %zu of %zu tests failed\n", nfail, n);
	return (nfail == 0 ? 0 : 1);
}
