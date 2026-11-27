/*
 * SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Plug-in for QNX's sensor service (the Sensor Framework): an external
 * sensor library that reads records from the imu-asm330lhh driver and
 * hands them to the service as SENSOR_FORMAT_IMU buffers. It is a client
 * of /dev/imu0 like any application, so the sensor stays on one bus
 * owner, the driver.
 *
 * The service loads the library named by the unit's "address" in its
 * configuration file (config/sensor.conf.example) and calls the
 * functions of external_sensor_defs below: open, parse_config for each
 * unit key the service does not know itself, init, get_buffer_
 * requirements and fill_format_info, then start_streaming, get_packet
 * in a loop from one of its threads, and stop_streaming from another.
 * The functions and their rules are those of <sensor/external_sensor_api.h>.
 *
 * Each buffer holds packet_size samples of sensor_imu_format_t: the
 * accelerometer and gyroscope records of one time slot, converted to
 * mm/s^2 and rad/s, with the last temperature in whole degrees Celsius.
 * Record times are sensor time; DCMD_IMU_TIME_SYNC maps them to
 * CLOCK_MONOTONIC, the clock get_time() reports.
 */

#include <sys/types.h>

#include <ctype.h>
#include <devctl.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <poll.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

/* external_sensor_api.h defines external_sensor_support with this set. */
#define EXTERNAL_SENSOR_API_IMPLEMENT
#include <sensor/external_sensor_api.h>
#include <sensor_utils/sensor_external_log.h>

#include "imu.h"
#include "imu_sf_pack.h"

#define DEFAULT_DEVICE "/dev/imu0"
#define DEFAULT_PACKET 8   /* samples per buffer without packet_size */
#define PACKET_MAX     64  /* largest packet_size accepted */
#define WAIT_MS	       500 /* longest wait in get_packet() */
#define SYNC_NS	       INT64_C(1000000000) /* time sync period */
#define NS_PER_US      1000

#define LOG_ERR(fmt, ...)                                                   \
	sensor_external_log(SLOG2_ERROR, SENSOR_EXTERNAL_LOG_BUFFER_ERRORS, \
	    "imu: " fmt, ##__VA_ARGS__)
#define LOG_INF(fmt, ...)                                                \
	sensor_external_log(SLOG2_INFO, SENSOR_EXTERNAL_LOG_BUFFER_INFO, \
	    "imu: " fmt, ##__VA_ARGS__)

struct imu_sf {
	char path[PATH_MAX];
	int fd;	   /* -1 while the driver is away */
	bool lost; /* the driver went away; logged once */
	uint32_t packet;
	bool need_temp;
	uint32_t odr_mhz;
	atomic_bool streaming;
	struct imu_sf_pack pack;
	/* CLOCK_MONOTONIC minus sensor time, from the last time sync. */
	int64_t offset_ns;
	bool synced;
	int64_t synced_at_ns;
	/* Samples of the buffer being filled; kept across calls. */
	struct imu_sf_sample stage[PACKET_MAX];
	int64_t stage_mono_ns[PACKET_MAX];
	uint32_t staged;
	bool stage_gap;
	struct imu_record recs[2 * PACKET_MAX];
	struct imu_sf_sample made[PACKET_MAX];
	uint32_t unsynced; /* samples dropped before the first time sync */
};

static int64_t
mono_ns(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ((int64_t)ts.tv_sec * 1000000000 + ts.tv_nsec);
}

static void
wait_ms(long ms)
{
	struct timespec ts;

	ts.tv_sec = ms / 1000;
	ts.tv_nsec = (ms % 1000) * 1000000L;
	nanosleep(&ts, NULL);
}

/*
 * Opens the device for non-blocking reads, so that get_packet() waits in
 * poll() with a timeout and can see stop_streaming() and a killed driver.
 * Returns 0 or an errno.
 */
static int
dev_open(struct imu_sf *s)
{
	int fd;

	fd = open(s->path, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
	if (fd == -1)
		return (errno);
	s->fd = fd;
	s->synced = false;
	return (0);
}

/* Drops the descriptor after the driver stopped or was killed. */
static void
dev_lost(struct imu_sf *s, int error)
{
	if (s->fd != -1) {
		close(s->fd);
		s->fd = -1;
	}
	/* The new driver's sequence numbers and times start again. */
	imu_sf_pack_break(&s->pack);
	s->synced = false;
	if (!s->lost) {
		LOG_ERR("lost %s (%s); opening it again", s->path,
		    strerror(error));
		s->lost = true;
	}
}

/*
 * Maps sensor time to CLOCK_MONOTONIC, taking the middle of the two
 * monotonic times around the driver's reading of the sensor time. A
 * busy driver (EBUSY) keeps the last offset until the next try.
 */
static void
time_sync(struct imu_sf *s)
{
	struct imu_time_sync ts;
	int64_t mid, now;
	int error;

	now = mono_ns();
	if (s->synced && now - s->synced_at_ns < SYNC_NS)
		return;
	memset(&ts, 0, sizeof(ts));
	ts.size = sizeof(ts);
	error = devctl(s->fd, DCMD_IMU_TIME_SYNC, &ts, sizeof(ts), NULL);
	if (error != EOK)
		return;
	mid = (int64_t)(ts.mono_before_ns +
	    (ts.mono_after_ns - ts.mono_before_ns) / 2);
	s->offset_ns = mid - (int64_t)ts.sensor_ns;
	s->synced = true;
	s->synced_at_ns = now;
}

/* Reads the driver's set-up: whether temperature records come. */
static int
read_config(struct imu_sf *s)
{
	struct imu_config cfg;
	int error;

	memset(&cfg, 0, sizeof(cfg));
	cfg.size = sizeof(cfg);
	error = devctl(s->fd, DCMD_IMU_GET_CONFIG, &cfg, sizeof(cfg), NULL);
	if (error != EOK)
		return (error);
	s->need_temp = cfg.temp_mhz != 0;
	s->odr_mhz = cfg.odr_mhz;
	return (0);
}

/* Called by the service first: allocates the unit's state. */
static void *
sf_open(void)
{
	struct imu_sf *s;

	sensor_external_log_init();
	s = calloc(1, sizeof(*s));
	if (s == NULL)
		return (NULL);
	strlcpy(s->path, DEFAULT_DEVICE, sizeof(s->path));
	s->fd = -1;
	s->packet = DEFAULT_PACKET;
	atomic_init(&s->streaming, false);
	return (s);
}

/* Called by the service last, after deinit. */
static void
sf_close(void *handle)
{
	struct imu_sf *s = handle;

	if (s == NULL)
		return;
	if (s->fd != -1)
		close(s->fd);
	free(s);
}

/* Cuts the blanks around a configuration word, in place. */
static char *
trim(char *s)
{
	size_t n;

	while (isspace((unsigned char)*s))
		s++;
	n = strlen(s);
	while (n > 0 && isspace((unsigned char)s[n - 1]))
		s[--n] = '\0';
	return (s);
}

/*
 * Called for each key of the unit that the service does not handle
 * itself. "device" names the driver's path. The service passes the text
 * on both sides of the "=" as written, blanks included.
 */
static int
sf_parse_config(void *handle, char *name, char *value)
{
	struct imu_sf *s = handle;

	if (s == NULL || name == NULL || value == NULL)
		return (EINVAL);
	name = trim(name);
	value = trim(value);
	if (strcmp(name, "device") != 0)
		return (ENOTSUP);
	if (value[0] != '/' || strlen(value) >= sizeof(s->path)) {
		LOG_ERR("device must be an absolute path: %s", value);
		return (EINVAL);
	}
	strlcpy(s->path, value, sizeof(s->path));
	return (EOK);
}

/*
 * Called once before streaming. Checks the format and packet size the
 * configuration asks for and opens the device, which therefore must
 * exist when the service starts.
 */
static int
sf_init(void *handle, sensor_streaming_params_t *params)
{
	struct imu_sf *s = handle;
	int error;

	if (s == NULL || params == NULL)
		return (EINVAL);
	if (params->out_data_format != SENSOR_FORMAT_IMU) {
		LOG_ERR("data_format must be SENSOR_FORMAT_IMU, not %d",
		    (int)params->out_data_format);
		return (EINVAL);
	}
	if (params->packet_size > PACKET_MAX) {
		LOG_ERR("packet_size %u is more than %d",
		    (unsigned)params->packet_size, PACKET_MAX);
		return (EINVAL);
	}
	if (params->packet_size != 0)
		s->packet = params->packet_size;
	error = dev_open(s);
	if (error != 0) {
		LOG_ERR("cannot open %s (%s): start imu-asm330lhh first",
		    s->path, strerror(error));
		return (error);
	}
	error = read_config(s);
	if (error != 0) {
		LOG_ERR("%s: DCMD_IMU_GET_CONFIG failed (%s)", s->path,
		    strerror(error));
		return (error);
	}
	LOG_INF("reading %s, %u samples per buffer", s->path,
	    (unsigned)s->packet);
	return (EOK);
}

static int
sf_deinit(void *handle)
{
	struct imu_sf *s = handle;

	if (s == NULL)
		return (EINVAL);
	if (s->fd != -1) {
		close(s->fd);
		s->fd = -1;
	}
	return (EOK);
}

static int
sf_start_streaming(void *handle)
{
	struct imu_sf *s = handle;

	if (s == NULL)
		return (EINVAL);
	imu_sf_pack_init(&s->pack, s->need_temp);
	s->staged = 0;
	s->stage_gap = false;
	if (s->fd != -1) {
		/* Start at the newest record, not what came since init. */
		(void)devctl(s->fd, DCMD_IMU_FLUSH, NULL, 0, NULL);
		s->synced = false;
	}
	atomic_store(&s->streaming, true);
	return (EOK);
}

/*
 * Called from a thread other than the one in get_packet(), which sees
 * the change within WAIT_MS and returns.
 */
static int
sf_stop_streaming(void *handle)
{
	struct imu_sf *s = handle;

	if (s == NULL)
		return (EINVAL);
	atomic_store(&s->streaming, false);
	return (EOK);
}

/* Moves the samples just made into the stage, in CLOCK_MONOTONIC. */
static void
stage_samples(struct imu_sf *s, size_t n)
{
	size_t i;

	for (i = 0; i < n; i++) {
		if (!s->synced) {
			s->unsynced++;
			s->pack.gap = true;
			continue;
		}
		s->stage[s->staged] = s->made[i];
		s->stage_mono_ns[s->staged] = (int64_t)s->made[i].t_ns +
		    s->offset_ns;
		if (s->made[i].gap)
			s->stage_gap = true;
		s->staged++;
	}
}

/*
 * Reads what the driver has, up to the room left in the stage. Returns
 * 0, or EAGAIN when there was nothing to read.
 */
static int
read_some(struct imu_sf *s)
{
	ssize_t got;
	size_t made, room, want;
	int error;

	room = s->packet - s->staged;
	/* 2 * room - 1 records complete at most room samples. */
	want = 2 * room - 1;
	got = read(s->fd, s->recs, want * sizeof(s->recs[0]));
	if (got == -1) {
		error = errno;
		if (error == EAGAIN || error == EINTR)
			return (EAGAIN);
		/* ENODEV: the driver stopped. ESRCH, EBADF: it was killed. */
		dev_lost(s, error);
		return (0);
	}
	if (got == 0)
		return (EAGAIN);
	if (s->lost) {
		LOG_INF("reading %s again", s->path);
		s->lost = false;
	}
	time_sync(s);
	made = imu_sf_pack_add(&s->pack, s->recs,
	    (size_t)got / sizeof(s->recs[0]), s->made);
	stage_samples(s, made);
	return (0);
}

/* Writes the stage into the service's buffer as sensor_imu_format_t. */
static void
fill_buffer(struct imu_sf *s, void *buf)
{
	sensor_imu_format_t *e = buf;
	int64_t t0;
	uint32_t i;
	int k;

	t0 = s->stage_mono_ns[0];
	for (i = 0; i < s->staged; i++) {
		memset(&e[i], 0, sizeof(e[i]));
		for (k = 0; k < 3; k++) {
			e[i].acceleration[k] = s->stage[i].accel_mm_s2[k];
			e[i].rate_of_turn[k] = s->stage[i].gyro_rad_s[k];
		}
		e[i].temperature = s->stage[i].temp_c;
		/* Microseconds after the buffer's timestamp. */
		e[i].time_offset = (uint32_t)((s->stage_mono_ns[i] - t0) /
		    NS_PER_US);
	}
}

/*
 * Called in a loop from the service's thread. Returns a full buffer when
 * packet samples are there; otherwise returns within WAIT_MS with
 * flags->captured false, gives buf_in back and keeps the samples it has
 * for the next call.
 */
static int
sf_get_packet(void *handle, void *buf_in, sensor_flags_t *flags, void **buf_out,
    int64_t *timestamp)
{
	struct imu_sf *s = handle;
	struct pollfd pfd;
	int error, rc;

	if (s == NULL || buf_in == NULL || flags == NULL || buf_out == NULL ||
	    timestamp == NULL)
		return (EINVAL);
	memset(flags, 0, sizeof(*flags));
	/*
	 * Until the buffer is filled, hand buf_in back: a buffer the plug-in
	 * keeps counts as held, and the service has only a few of them.
	 */
	flags->freeInputBuffer = true;
	*buf_out = NULL;
	if (!atomic_load(&s->streaming)) {
		wait_ms(WAIT_MS);
		return (EOK);
	}
	if (s->fd == -1) {
		error = dev_open(s);
		if (error != 0) {
			wait_ms(WAIT_MS);
			return (EOK);
		}
	}
	while (s->staged < s->packet) {
		if (!atomic_load(&s->streaming) || s->fd == -1)
			return (EOK);
		if (read_some(s) == 0)
			continue;
		pfd.fd = s->fd;
		pfd.events = POLLIN;
		pfd.revents = 0;
		rc = poll(&pfd, 1, WAIT_MS);
		if (rc == 0) {
			/*
			 * A killed driver does not wake poll(); the next
			 * read() tells.
			 */
			(void)read_some(s);
			return (EOK);
		}
		if (rc == -1 && errno != EINTR) {
			dev_lost(s, errno);
			return (EOK);
		}
	}
	fill_buffer(s, buf_in);
	*timestamp = s->stage_mono_ns[0] / NS_PER_US;
	flags->captured = true;
	flags->freeInputBuffer = false;
	flags->streamingGap = s->stage_gap;
	flags->numFilledBytes = 0; /* full */
	*buf_out = buf_in;
	s->staged = 0;
	s->stage_gap = false;
	return (EOK);
}

static int
sf_get_buffer_requirements(void *handle, uint32_t *num, uint32_t *size)
{
	struct imu_sf *s = handle;

	if (s == NULL || num == NULL || size == NULL)
		return (EINVAL);
	*num = 1;
	*size = s->packet * sizeof(sensor_imu_format_t);
	return (EOK);
}

static int
sf_fill_format_info(void *handle, sensor_format_info_t *info,
    uint32_t *info_size)
{
	struct imu_sf *s = handle;

	if (s == NULL || info == NULL || info_size == NULL)
		return (EINVAL);
	info->data.num_entries = s->packet;
	info->data.entry_size = sizeof(sensor_imu_format_t);
	info->data.flags = FLAG_IMU_ACCELERATION | FLAG_IMU_RATE_OF_TURN;
	if (s->need_temp)
		info->data.flags |= FLAG_IMU_TEMPERATURE;
	if (s->odr_mhz != 0)
		info->data.entry_interval = 1e9f / (float)s->odr_mhz;
	return (EOK);
}

/* The time domain of get_packet()'s timestamps, in microseconds. */
static int64_t
sf_get_time(void *handle)
{
	(void)handle;
	return (mono_ns() / NS_PER_US);
}

/*
 * The service looks this table up by name in the library, so it cannot
 * carry the imu_ prefix of the driver's other non-static symbols.
 */
sensor_external_sensor_t external_sensor_defs = {
	.open = sf_open,
	.close = sf_close,
	.init = sf_init,
	.deinit = sf_deinit,
	.start_streaming = sf_start_streaming,
	.stop_streaming = sf_stop_streaming,
	.get_packet = sf_get_packet,
	.get_buffer_requirements = sf_get_buffer_requirements,
	.get_time = sf_get_time,
	.parse_config = sf_parse_config,
	.set_sensor_metadata = NULL,
	.get_metadata_limits = NULL,
	.fill_format_info = sf_fill_format_info,
	.set_callbacks = NULL,
	.set_calibration_params = NULL,
	.perform_calibration = NULL,
};
