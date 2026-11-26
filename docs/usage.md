<!--
SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
SPDX-License-Identifier: Apache-2.0
-->

# Using the driver

`imu-asm330lhh` is a QNX resource manager. It owns the sensor and offers
its data at a path, `/dev/imu0` by default. Applications `open()` the
path, `read()` timestamped records, wait for them with `select()` or
`poll()`, and use `devctl()` to read the driver's state, change the
sensor's set-up and run its self-test. `imu-cat` is a ready-made client.

The interface is in [include/imu.h](../include/imu.h). It is the only
file an application needs.

## Starting the driver

Attaching a path needs root, so start the driver as root and give it,
with `-U`, the user and groups to run as once the path is attached. The
user needs the `i2c` and `gpio` groups to reach the sensor:

```sh
imu-asm330lhh -U <uid>:<gid>,<i2c gid>,<gpio gid> &
```

`id <user>` shows the IDs. Without `-U` the driver stays root and says
so in the log. It runs in the foreground, logs to the system log
(`slog2info`) and to standard error, and stops on SIGTERM, SIGINT or
SIGHUP. Stop it with `kill <pid>`.

The first log line names the sensor and its set-up, for example:

```
imu-asm330lhh: ASM330LHH at 0x6b on /dev/i2c1, INT2 on GPIO22, 104 Hz, +-4 g, +-500 dps, watermark 30, /dev/imu0, driver 0.0.0
```

If the sensor does not answer, the driver still attaches the path and
tries again every second; readers block until data comes. If the chip
answers but is not an ASM330LHH, the driver stops.

## Options

`use imu-asm330lhh` prints the same list. A bad option stops the driver
with a message naming it.

| Option | Default | Meaning |
|---|---|---|
| `-b backend` | `i2c` | `i2c`, or `sim` for the simulated sensor (below) |
| `-d path` | `/dev/i2c1` | I2C device |
| `-a addr` | `0x6b` | I2C address: `0x6a` or `0x6b` (the SDO/SA0 pin) |
| `-g gpio` | `22` | GPIO of the INT2 line, 0 to 27, or `none` |
| `-p part` | `asm330lhh` | sensor part; `asm330lhh` is the only one supported |
| `-r hz` | `104` | data rate of both sensors: 12.5, 26, 52, 104, 208 or 416 |
| `-A g` | `4` | accelerometer full scale: 2, 4, 8 or 16 |
| `-G dps` | `500` | gyroscope full scale: 125, 250, 500, 1000, 2000 or 4000 |
| `-w words` | `30` | FIFO watermark: words that raise the interrupt, 1 to 511 |
| `-T hz` | `1.6` | temperature records: 0 (none), 1.6, 12.5 or 52, at most the data rate |
| `-t n` | `1` | one timestamp word every 1, 8 or 32 time slots |
| `-B words` | `32` | most FIFO words per I2C read, 1 to 512 |
| `-s file` | | `sim` only: script of motions and faults, played from the start |
| `-c file` | | `sim` only: control file, read once a second and then deleted |
| `-n path` | `/dev/imu0` | path to attach |
| `-m mode` | `0644` | permissions of the path, octal |
| `-q n` | `1024` | records kept for the readers: a power of two, 64 to 65536 |
| `-U uid:gid[,gid...]` | | user, group and supplementary groups to run as |
| `-P prio` | `21` | priority of the thread that reads the sensor |
| `-v` | | more log output; repeat for more |

The watermark sets how often the sensor interrupts: with the default
timestamp word in every time slot, one slot is three words (timestamp,
gyroscope, accelerometer), so 30 words is about ten samples of each.
`-B` keeps each I2C read short, because other devices may share the
bus.

The node belongs to root. With the default mode `0644` everyone may
read, and only root may change the set-up or run the self-test: those
need a file descriptor opened for writing.

## Records

`read()` returns whole records of `struct imu_record`, 32 bytes each:

| Field | Meaning |
|---|---|
| `t_ns` | sensor time in nanoseconds, from the sensor's own timestamp counter; it only goes up, also across set-up changes and sensor restarts |
| `seq` | sequence number: one more for each record the driver makes, of any kind |
| `kind` | `IMU_REC_ACCEL`, `IMU_REC_GYRO` or `IMU_REC_TEMP` |
| `flags` | see below |
| `raw[3]` | the sensor's output words (temperature: `raw[0]` only) |
| `v[3]` | accelerometer in micro-g, gyroscope in milli-degrees per second, temperature in milli-degrees Celsius (`v[0]`) |

The accelerometer and gyroscope samples of one time slot share a
`t_ns`. Flags:

| Flag | Meaning |
|---|---|
| `IMU_REC_LOST` | data was lost just before this record: the sensor's FIFO overran, or this reader fell more than the ring behind |
| `IMU_REC_T_EST` | the time is estimated from the data rate, not read from a timestamp word |
| `IMU_REC_SETTLING` | the sensor was still settling after it was turned on: the values are not valid yet |
| `IMU_REC_CONFIG` | first record after a set-up change or a self-test |
| `IMU_REC_RESTART` | first record after the driver restarted the sensor |

## Reading

- A buffer must hold at least one record (32 bytes; less gets `EINVAL`).
  A read returns as many whole records as fit and are there, up to 256.
- With no records waiting, `read()` blocks until there are. With
  `O_NONBLOCK` it fails with `EAGAIN` instead; `select()`, `poll()` and
  `ionotify()` report the descriptor readable when it has records.
- A new descriptor starts at the newest record: it sees what the sensor
  measures from then on, not a backlog. `DCMD_IMU_FLUSH` moves it there
  again.
- Every descriptor has its own position. The driver keeps the last `-q`
  records; a reader that falls further behind skips to the oldest one
  kept, which is flagged `IMU_REC_LOST` for that reader only. The other
  readers are not affected.
- A signal or a timeout ends a blocked `read()` with `EINTR`.
- When the driver stops, a blocked `read()` fails with `ENODEV`, and the
  path disappears. If the driver was killed, the call fails with `ESRCH`.
  Open the path again once the driver is back.
- `write()` is not supported.

## devctl commands

Each structure starts with its size, so later versions can grow it:
pass the structure's size as `nbytes`. The driver fills in `.size` in
what it returns.

| Command | Structure | What it does |
|---|---|---|
| `DCMD_IMU_GET_INFO` | `struct imu_info` | part, driver version, backend, bus, address, INT2 GPIO, WHO_AM_I, the current set-up, sensitivities, record and ring size |
| `DCMD_IMU_GET_CONFIG` | `struct imu_config` | the current set-up |
| `DCMD_IMU_SET_CONFIG` | `struct imu_config` | changes the set-up: data rate, full scales, watermark, temperature rate, timestamp decimation |
| `DCMD_IMU_SELFTEST` | `struct imu_selftest` | runs the accelerometer and gyroscope self-tests (AN5296 §9) and returns pass, fail or error for each, with how far each axis moved |
| `DCMD_IMU_GET_STATS` | `struct imu_stats` | the driver's counters, and the records read and lost on this descriptor |
| `DCMD_IMU_TIME_SYNC` | `struct imu_time_sync` | the sensor time now, read between two readings of `CLOCK_MONOTONIC`, to map record times to the system clock |
| `DCMD_IMU_FLUSH` | none | moves this descriptor to the newest record |

Errors:

- `EPERM`: `SET_CONFIG` or `SELFTEST` on a descriptor not opened for
  writing.
- `EINVAL`: `nbytes` smaller than the structure, or a set-up the sensor
  does not support (the set-up is then unchanged).
- `EBUSY`: another `SET_CONFIG`, `SELFTEST` or `TIME_SYNC` is running.
- `EAGAIN`: the sensor is not running yet.
- `ENOTTY`: not a command of this driver.

A set-up change and the self-test stop the sensors for a moment; the
records of the time in between are not made. The first record afterwards
is flagged `IMU_REC_CONFIG`, and after the self-test also
`IMU_REC_LOST`. A failed self-test leaves the sensor running with its
set-up.

```c
#include <devctl.h>
#include <fcntl.h>
#include <imu.h>

struct imu_config cfg = { .size = sizeof(cfg) };
int fd = open("/dev/imu0", O_RDWR);

devctl(fd, DCMD_IMU_GET_CONFIG, &cfg, sizeof(cfg), NULL);
cfg.odr_mhz = 208000;	/* 208 Hz */
devctl(fd, DCMD_IMU_SET_CONFIG, &cfg, sizeof(cfg), NULL);
```

## imu-cat

`imu-cat` prints records one per line: the sensor time in seconds, the
sequence number, the kind, the flags (or `-`) and the values in g, dps
or degrees Celsius.

```
imu-cat [-d path] [-n count] [-k accel|gyro|temp] [-b]
imu-cat -i | -s | -t | -S | -C hz,g,dps,words
```

| Option | What it does |
|---|---|
| `-n count` | stop after count records |
| `-k kind` | print only accelerometer, gyroscope or temperature records |
| `-b` | non-blocking reads, waiting in `select()` between them |
| `-i` | `DCMD_IMU_GET_INFO` |
| `-s` | `DCMD_IMU_GET_STATS` |
| `-t` | `DCMD_IMU_TIME_SYNC` |
| `-S` | `DCMD_IMU_SELFTEST`; exit status 0 only if both sensors pass |
| `-C hz,g,dps,words` | `DCMD_IMU_SET_CONFIG` with this data rate, accelerometer and gyroscope full scale and watermark; the rest of the set-up stays |

At the end, or on SIGINT or SIGTERM, it prints a summary to standard
error: records per kind, gaps in the sequence numbers, times that did
not increase, and records flagged `LOST`.

```
1.992625000        417 gyro  -        +0.000 +0.000 +0.000 dps
1.992625000        418 accel -        +0.000000 +0.000000 +1.000034 g
```

## The simulated sensor

`-b sim` runs the driver on a simulated ASM330LHH inside the driver
instead of the I2C bus: the same code reads its FIFO, decodes the words
and serves the records. It is a test mode, for trying applications and
the driver on a Pi with nothing wired. `-d`, `-a` and `-g` are ignored.

The simulated sensor lies still: +1 g on Z, no rotation, 25 °C. It
follows the datasheet and AN5296, but some details the documents leave
open are its own choice (see the comment at the top of
[sim/asm330lhh_sim.h](../sim/asm330lhh_sim.h)); results on the real chip
can differ.

A script (`-s`) or the control file (`-c`) changes what it senses and
injects faults. One command per line, `<delay ms> <command>`, where the
delay counts from the line before; `#` starts a comment:

| Command | Effect |
|---|---|
| `motion ax ay az gx gy gz` | acceleration in micro-g and angular rate in milli-dps |
| `temp mc` | temperature in milli-degrees Celsius |
| `mute ms` | the sensor is off the bus for ms |
| `nack n` | the next n transfers are not acknowledged |
| `power` | the sensor loses power and boots again |
| `parity` | the next FIFO word has a bad tag |
| `stuck ms` | INT2 stays low for ms |
| `freeze ms` | no new samples for ms |
| `selftest ug mdps` | how far the self-test moves each axis |
| `loop` | start again from the first line |

The driver reads the control file once a second, runs its lines and
deletes it, so the next lines can be written to it:

```sh
imu-asm330lhh -b sim -c /tmp/imu-ctl -U <uid>:<gid> &
echo "0 motion 0 0 -1000000 0 0 90000" > /tmp/imu-ctl
```
