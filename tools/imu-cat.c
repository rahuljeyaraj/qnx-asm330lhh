/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * imu-cat: a client of the imu-asm330lhh resource manager. It prints the
 * records read from the device, one per line, and runs the devctl()
 * commands of include/imu.h. It needs nothing but that header.
 */

#ifdef __USAGE
%C - print records from the imu-asm330lhh driver and run its commands

%C [-d path] [-n count] [-k kind] [-b]
%C [-d path] -i | -s | -t | -S | -C hz,g,dps,words

 -d path    device (default /dev/imu0)
 -n count   stop after count records (default: until interrupted)
 -k kind    print only accel, gyro or temp records
 -b         non-blocking reads, waiting in select() between them
 -i         print what the driver runs on
 -s         print the counters of the driver
 -t         print the sensor time next to CLOCK_MONOTONIC
 -S         run the self-test (needs write permission on the device)
 -C hz,g,dps,words
            set the data rate, accelerometer and gyroscope full scale
            and watermark (needs write permission on the device)

A record line holds the sensor time in seconds, the sequence number, the
kind, the flags (or -) and the values: g, dps or degrees Celsius. On
SIGINT or SIGTERM, or after count records, a summary goes to standard
error: records per kind, gaps in the sequence numbers, times that did not
increase, and records flagged LOST.

Exit status: 0 on success, 1 on an error or a failed self-test, 2 for a
bad option.
#endif

#include <sys/select.h>

#include <devctl.h>
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "imu.h"

#define NAME	 "imu-cat"
#define READ_MAX 64 /* records per read() */
#define WAIT_S	 5  /* select() timeout before saying so */

static volatile sig_atomic_t stop;

/* What the summary reports. */
struct tally {
	uint64_t records;   /* read, all kinds */
	uint64_t kind[4];   /* read, per kind */
	uint64_t printed;   /* matching -k */
	uint64_t seq_gaps;  /* records whose seq is not the last + 1 */
	uint64_t backwards; /* times not above the last of the same kind */
	uint64_t lost;	    /* records flagged IMU_REC_LOST */
	uint64_t wakeups;   /* select() returns with data */
	bool have_seq;
	uint32_t last_seq;
	uint64_t last_t[4];
};

static void
on_signal(int signo)
{
	(void)signo;
	stop = 1;
}

static void
usage(void)
{
	fprintf(stderr, "%s: see \"use %s\"\n", NAME, NAME);
	exit(2);
}

static const char *
kind_name(unsigned int kind)
{
	switch (kind) {
	case IMU_REC_ACCEL:
		return ("accel");
	case IMU_REC_GYRO:
		return ("gyro");
	case IMU_REC_TEMP:
		return ("temp");
	default:
		return ("?");
	}
}

static void
flag_names(uint8_t flags, char *buf, size_t len)
{
	static const struct {
		uint8_t bit;
		const char *name;
	} f[] = {
		{ IMU_REC_LOST, "LOST" },
		{ IMU_REC_T_EST, "T_EST" },
		{ IMU_REC_SETTLING, "SETTLING" },
		{ IMU_REC_CONFIG, "CONFIG" },
		{ IMU_REC_RESTART, "RESTART" },
	};
	size_t i, n;

	buf[0] = '\0';
	for (i = 0; i < sizeof(f) / sizeof(f[0]); i++) {
		if ((flags & f[i].bit) == 0)
			continue;
		n = strlen(buf);
		snprintf(buf + n, len - n, "%s%s", n == 0 ? "" : ",",
		    f[i].name);
	}
	if (buf[0] == '\0')
		snprintf(buf, len, "-");
}

/* A value in thousandths (or millionths) as a decimal number. */
static void
fixed(char *buf, size_t len, int64_t v, unsigned int digits)
{
	int64_t scale = digits == 6 ? 1000000 : 1000;
	uint64_t a = v < 0 ? (uint64_t)-v : (uint64_t)v;

	snprintf(buf, len, "%c%llu.%0*llu", v < 0 ? '-' : '+',
	    (unsigned long long)(a / (uint64_t)scale), (int)digits,
	    (unsigned long long)(a % (uint64_t)scale));
}

static void
print_record(const struct imu_record *r)
{
	char fl[48], v[3][24];
	int k;

	flag_names(r->flags, fl, sizeof(fl));
	printf("%llu.%09llu %10u %-5s %-8s",
	    (unsigned long long)(r->t_ns / 1000000000u),
	    (unsigned long long)(r->t_ns % 1000000000u), (unsigned)r->seq,
	    kind_name(r->kind), fl);
	switch (r->kind) {
	case IMU_REC_ACCEL:
		for (k = 0; k < 3; k++)
			fixed(v[k], sizeof(v[k]), r->v[k], 6);
		printf(" %s %s %s g\n", v[0], v[1], v[2]);
		break;
	case IMU_REC_GYRO:
		for (k = 0; k < 3; k++)
			fixed(v[k], sizeof(v[k]), r->v[k], 3);
		printf(" %s %s %s dps\n", v[0], v[1], v[2]);
		break;
	default:
		fixed(v[0], sizeof(v[0]), r->v[0], 3);
		printf(" %s C\n", v[0]);
		break;
	}
}

static void
count(struct tally *t, const struct imu_record *r)
{
	unsigned int k = r->kind < 4 ? r->kind : 0;

	t->records++;
	t->kind[k]++;
	if (t->have_seq && r->seq != t->last_seq + 1)
		t->seq_gaps++;
	t->have_seq = true;
	t->last_seq = r->seq;
	if (t->last_t[k] != 0 && r->t_ns <= t->last_t[k])
		t->backwards++;
	t->last_t[k] = r->t_ns;
	if ((r->flags & IMU_REC_LOST) != 0)
		t->lost++;
}

static void
summary(const struct tally *t, bool nonblock)
{
	fprintf(stderr,
	    "%s: %llu records (accel %llu, gyro %llu, temp %llu), seq gaps "
	    "%llu, times not increasing %llu, LOST %llu",
	    NAME, (unsigned long long)t->records,
	    (unsigned long long)t->kind[IMU_REC_ACCEL],
	    (unsigned long long)t->kind[IMU_REC_GYRO],
	    (unsigned long long)t->kind[IMU_REC_TEMP],
	    (unsigned long long)t->seq_gaps, (unsigned long long)t->backwards,
	    (unsigned long long)t->lost);
	if (nonblock)
		fprintf(stderr, ", select wake-ups %llu",
		    (unsigned long long)t->wakeups);
	fprintf(stderr, "\n");
}

/* Waits in select() until fd has records. Returns 0, or an errno. */
static int
wait_input(int fd, struct tally *t)
{
	struct timeval tv;
	fd_set rfds;
	int n;

	for (;;) {
		FD_ZERO(&rfds);
		FD_SET(fd, &rfds);
		tv.tv_sec = WAIT_S;
		tv.tv_usec = 0;
		n = select(fd + 1, &rfds, NULL, NULL, &tv);
		if (n == -1)
			return (errno);
		if (n > 0 && FD_ISSET(fd, &rfds)) {
			t->wakeups++;
			return (0);
		}
		fprintf(stderr, "%s: no data for %d s\n", NAME, WAIT_S);
	}
}

static int
stream(int fd, uint64_t want, int kind, bool nonblock)
{
	struct imu_record r[READ_MAX];
	struct tally t;
	ssize_t got;
	size_t i, n;
	int error;

	memset(&t, 0, sizeof(t));
	error = 0;
	while (!stop && (want == 0 || t.printed < want)) {
		got = read(fd, r, sizeof(r));
		if (got == -1) {
			if (errno == EINTR)
				break;
			if (errno == EAGAIN && nonblock) {
				if ((error = wait_input(fd, &t)) == EINTR) {
					error = 0;
					break;
				}
				if (error != 0) {
					fprintf(stderr, "%s: select: %s\n",
					    NAME, strerror(error));
					break;
				}
				continue;
			}
			error = errno;
			fprintf(stderr, "%s: read: %s\n", NAME,
			    strerror(error));
			break;
		}
		if (got % (ssize_t)sizeof(r[0]) != 0) {
			fprintf(stderr,
			    "%s: read %zd bytes, not whole "
			    "records\n",
			    NAME, got);
			error = EIO;
			break;
		}
		n = (size_t)got / sizeof(r[0]);
		for (i = 0; i < n; i++) {
			count(&t, &r[i]);
			if (kind != 0 && r[i].kind != kind)
				continue;
			if (want != 0 && t.printed == want)
				continue;
			t.printed++;
			print_record(&r[i]);
		}
		fflush(stdout);
	}
	summary(&t, nonblock);
	return (error == 0 ? 0 : 1);
}

static int
get(int fd, int dcmd, void *data, size_t len, const char *what)
{
	int error;

	error = devctl(fd, dcmd, data, len, NULL);
	if (error != EOK) {
		fprintf(stderr, "%s: %s: %s\n", NAME, what, strerror(error));
		return (1);
	}
	return (0);
}

static void
hz(char *buf, size_t len, uint32_t mhz)
{
	if (mhz % 1000 == 0)
		snprintf(buf, len, "%u", (unsigned)(mhz / 1000));
	else if (mhz % 100 == 0)
		snprintf(buf, len, "%u.%u", (unsigned)(mhz / 1000),
		    (unsigned)(mhz % 1000 / 100));
	else
		snprintf(buf, len, "%u.%03u", (unsigned)(mhz / 1000),
		    (unsigned)(mhz % 1000));
}

static int
cmd_info(int fd)
{
	struct imu_info in;
	char r[16], tr[16];

	memset(&in, 0, sizeof(in));
	in.size = sizeof(in);
	if (get(fd, DCMD_IMU_GET_INFO, &in, sizeof(in), "GET_INFO") != 0)
		return (1);
	hz(r, sizeof(r), in.config.odr_mhz);
	hz(tr, sizeof(tr), in.config.temp_mhz);
	printf("part        %s\n", in.part);
	printf("driver      %s\n", in.version);
	if (in.backend == IMU_BACKEND_SIM) {
		printf("backend     sim (simulated sensor)\n");
	} else {
		printf("backend     i2c, %s at 0x%02x\n", in.bus,
		    (unsigned)in.addr);
		if (in.gpio < 0)
			printf("INT2        none\n");
		else
			printf("INT2        GPIO%d\n", (int)in.gpio);
	}
	printf("WHO_AM_I    0x%02x\n", (unsigned)in.who_am_i);
	printf("config      %s Hz, +-%u g, +-%u dps, watermark %u, "
	       "temperature %s Hz, timestamp every %u slot%s\n",
	    r, (unsigned)in.config.accel_fs_g, (unsigned)in.config.gyro_fs_dps,
	    (unsigned)in.config.watermark, tr,
	    (unsigned)in.config.ts_decimation,
	    in.config.ts_decimation == 1 ? "" : "s");
	printf("sensitivity %u ug/LSB, %u udps/LSB\n",
	    (unsigned)in.accel_ug_per_lsb, (unsigned)in.gyro_udps_per_lsb);
	printf("records     %u bytes, ring of %u\n", (unsigned)in.record_size,
	    (unsigned)in.ring_size);
	return (0);
}

static const char *
state_name(uint32_t s)
{
	switch (s) {
	case IMU_STATE_INIT:
		return ("INIT");
	case IMU_STATE_RUN:
		return ("RUN");
	case IMU_STATE_POLL:
		return ("POLL");
	case IMU_STATE_REINIT:
		return ("REINIT");
	case IMU_STATE_RECOVERY:
		return ("RECOVERY");
	default:
		return ("?");
	}
}

static int
cmd_stats(int fd)
{
	struct imu_stats s;

	memset(&s, 0, sizeof(s));
	s.size = sizeof(s);
	if (get(fd, DCMD_IMU_GET_STATS, &s, sizeof(s), "GET_STATS") != 0)
		return (1);
	printf("state       %s\n", state_name(s.state));
	printf("records     %llu\n", (unsigned long long)s.records);
	printf("fifo_words  %u\n", (unsigned)s.fifo_words);
	printf("bad_words   %u\n", (unsigned)s.bad_words);
	printf("t_est       %u\n", (unsigned)s.t_est);
	printf("overruns    %u\n", (unsigned)s.overruns);
	printf("drains      %u\n", (unsigned)s.drains);
	printf("i2c_errors  %u\n", (unsigned)s.i2c_errors);
	printf("int_pulses  %u\n", (unsigned)s.int_pulses);
	printf("int_missed  %u\n", (unsigned)s.int_missed);
	printf("polls       %u\n", (unsigned)s.polls);
	printf("recoveries  %u\n", (unsigned)s.recoveries);
	printf("chip_resets %u\n", (unsigned)s.chip_resets);
	printf("configs     %u\n", (unsigned)s.configs);
	printf("fd_records  %llu\n", (unsigned long long)s.fd_records);
	printf("fd_lost     %llu\n", (unsigned long long)s.fd_lost);
	return (0);
}

static int
cmd_time(int fd)
{
	struct imu_time_sync ts;

	memset(&ts, 0, sizeof(ts));
	ts.size = sizeof(ts);
	if (get(fd, DCMD_IMU_TIME_SYNC, &ts, sizeof(ts), "TIME_SYNC") != 0)
		return (1);
	printf("sensor      %llu.%09llu s\n",
	    (unsigned long long)(ts.sensor_ns / 1000000000u),
	    (unsigned long long)(ts.sensor_ns % 1000000000u));
	printf("monotonic   %llu.%09llu s .. %llu.%09llu s\n",
	    (unsigned long long)(ts.mono_before_ns / 1000000000u),
	    (unsigned long long)(ts.mono_before_ns % 1000000000u),
	    (unsigned long long)(ts.mono_after_ns / 1000000000u),
	    (unsigned long long)(ts.mono_after_ns % 1000000000u));
	return (0);
}

static const char *
st_name(uint32_t r)
{
	switch (r) {
	case IMU_SELFTEST_PASS:
		return ("pass");
	case IMU_SELFTEST_FAIL:
		return ("FAIL");
	case IMU_SELFTEST_ERROR:
		return ("ERROR");
	default:
		return ("?");
	}
}

static void
st_print(const char *name, const struct imu_selftest_sensor *s,
    const char *unit)
{
	printf("%-13s %s, |ST - NOST| %d %d %d %s", name, st_name(s->result),
	    (int)s->delta[0], (int)s->delta[1], (int)s->delta[2], unit);
	if (s->result == IMU_SELFTEST_ERROR)
		printf(", %s", strerror(s->error));
	printf("\n");
}

static int
cmd_selftest(int fd)
{
	struct imu_selftest st;

	memset(&st, 0, sizeof(st));
	st.size = sizeof(st);
	if (get(fd, DCMD_IMU_SELFTEST, &st, sizeof(st), "SELFTEST") != 0)
		return (1);
	st_print("accelerometer", &st.accel, "ug");
	st_print("gyroscope", &st.gyro, "mdps");
	return (st.accel.result == IMU_SELFTEST_PASS &&
		    st.gyro.result == IMU_SELFTEST_PASS ?
		0 :
		1);
}

/* A rate in Hz with up to three decimals, as mHz. */
static bool
parse_mhz(const char *s, char **end, uint32_t *mhz)
{
	unsigned long whole, frac, scale;

	if (*s < '0' || *s > '9')
		return (false);
	whole = strtoul(s, end, 10);
	frac = 0;
	scale = 1000;
	if (**end == '.') {
		for (s = *end + 1; *s >= '0' && *s <= '9' && scale > 1; s++) {
			scale /= 10;
			frac += (unsigned long)(*s - '0') * scale;
		}
		*end = (char *)s;
	}
	if (whole > 1000000)
		return (false);
	*mhz = (uint32_t)(whole * 1000 + frac);
	return (true);
}

static bool
parse_cfg(const char *arg, struct imu_config *c)
{
	unsigned long v[3];
	char *end;
	int i;

	if (!parse_mhz(arg, &end, &c->odr_mhz))
		return (false);
	for (i = 0; i < 3; i++) {
		if (*end != ',' || end[1] < '0' || end[1] > '9')
			return (false);
		v[i] = strtoul(end + 1, &end, 10);
	}
	if (*end != '\0')
		return (false);
	c->accel_fs_g = (uint32_t)v[0];
	c->gyro_fs_dps = (uint32_t)v[1];
	c->watermark = (uint32_t)v[2];
	return (true);
}

static int
cmd_config(int fd, const char *arg)
{
	struct imu_config c;
	int error;

	memset(&c, 0, sizeof(c));
	c.size = sizeof(c);
	/* The rest of the set-up (temperature, timestamps) stays. */
	if (get(fd, DCMD_IMU_GET_CONFIG, &c, sizeof(c), "GET_CONFIG") != 0)
		return (1);
	if (!parse_cfg(arg, &c)) {
		fprintf(stderr, "%s: -C %s: must be hz,g,dps,words\n", NAME,
		    arg);
		return (2);
	}
	c.size = sizeof(c);
	error = devctl(fd, DCMD_IMU_SET_CONFIG, &c, sizeof(c), NULL);
	if (error != EOK) {
		fprintf(stderr, "%s: SET_CONFIG: %s\n", NAME, strerror(error));
		return (1);
	}
	printf("set-up changed\n");
	return (0);
}

int
main(int argc, char *argv[])
{
	const char *path = "/dev/imu0", *cfg = NULL;
	bool nonblock = false, info = false, stats = false, sync = false;
	bool selftest = false;
	struct sigaction sa;
	uint64_t want = 0;
	char *end;
	int c, fd, kind = 0, rc;

	while ((c = getopt(argc, argv, "bC:d:ik:n:sSt")) != -1) {
		switch (c) {
		case 'b':
			nonblock = true;
			break;
		case 'C':
			cfg = optarg;
			break;
		case 'd':
			path = optarg;
			break;
		case 'i':
			info = true;
			break;
		case 'k':
			if (strcmp(optarg, "accel") == 0)
				kind = IMU_REC_ACCEL;
			else if (strcmp(optarg, "gyro") == 0)
				kind = IMU_REC_GYRO;
			else if (strcmp(optarg, "temp") == 0)
				kind = IMU_REC_TEMP;
			else
				usage();
			break;
		case 'n':
			errno = 0;
			want = strtoull(optarg, &end, 10);
			if (errno != 0 || *end != '\0' || want == 0 ||
			    optarg[0] == '-')
				usage();
			break;
		case 's':
			stats = true;
			break;
		case 'S':
			selftest = true;
			break;
		case 't':
			sync = true;
			break;
		default:
			usage();
		}
	}
	if (optind != argc)
		usage();

	/*
	 * Changing the set-up needs a descriptor opened for writing. If the
	 * node does not allow that, ask anyway on a read-only one, so the
	 * driver's own answer is shown.
	 */
	fd = -1;
	if (cfg != NULL || selftest) {
		fd = open(path, O_RDWR);
		if (fd == -1 && errno == EACCES)
			fprintf(stderr,
			    "%s: %s: no write permission; asking "
			    "read-only\n",
			    NAME, path);
	}
	if (fd == -1)
		fd = open(path, O_RDONLY | (nonblock ? O_NONBLOCK : 0));
	if (fd == -1) {
		fprintf(stderr, "%s: %s: %s\n", NAME, path, strerror(errno));
		return (1);
	}

	if (cfg != NULL || selftest || info || stats || sync) {
		rc = 0;
		if (cfg != NULL && rc == 0)
			rc = cmd_config(fd, cfg);
		if (selftest && rc == 0)
			rc = cmd_selftest(fd);
		if (info && rc == 0)
			rc = cmd_info(fd);
		if (sync && rc == 0)
			rc = cmd_time(fd);
		if (stats && rc == 0)
			rc = cmd_stats(fd);
		close(fd);
		return (rc);
	}

	/* No SA_RESTART: a signal ends a blocked read() with EINTR. */
	memset(&sa, 0, sizeof(sa));
	sa.sa_handler = on_signal;
	sigemptyset(&sa.sa_mask);
	sigaction(SIGINT, &sa, NULL);
	sigaction(SIGTERM, &sa, NULL);
	rc = stream(fd, want, kind, nonblock);
	close(fd);
	return (rc);
}
