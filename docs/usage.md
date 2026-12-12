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
so in the log. With a QNX security policy the driver needs no root
([Running with a security policy](#running-with-a-security-policy)).

The driver runs in the foreground, logs to the system log (`slog2info`)
and to standard error, and stops on SIGTERM, SIGINT or SIGHUP. Stop it
with `kill <pid>`.

The first log line names the sensor and its set-up, for example:

```
imu-asm330lhh: ASM330LHH at 0x6b on /dev/i2c1, INT2 on GPIO22, 104 Hz, +-4 g, +-500 dps, watermark 30, /dev/imu0, driver 0.1.0
```

If the sensor does not answer, the driver still attaches the path and
tries again every second; readers block until data comes (see
[Recovery](#recovery)). If the chip answers but is not an ASM330LHH, the
driver stops.

## Options

`use imu-asm330lhh` prints the same list. A bad option stops the driver
with a message naming it.

| Option | Default | Meaning |
|---|---|---|
| `-b backend` | `i2c` | `i2c`, or `sim` for the simulated sensor (below) |
| `-d path` | `/dev/i2c1` | I2C device |
| `-a addr` | `0x6b` | I2C address: `0x6a` or `0x6b` (the SDO/SA0 pin) |
| `-g gpio` | `22` | GPIO of the INT2 line, 0 to 27, or `none` to read the FIFO on a timer |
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
| `-m mode` | `0644` | permissions of the path, octal, unless a security policy sets them |
| `-q n` | `1024` | records kept for the readers: a power of two, 64 to 65536 |
| `-U uid:gid[,gid...]` | | user, group and supplementary groups to run as |
| `-P prio` | `21` | priority of the thread that reads the sensor |
| `-v` | | more log output; repeat for more |

The watermark sets how often the sensor interrupts: with the default
timestamp word in every time slot, one slot is three words (timestamp,
gyroscope, accelerometer), so 30 words is about ten samples of each.
`-B` keeps each I2C read short, because other devices may share the
bus.

The thread that reads the sensor runs at the `-P` priority whatever
priority the driver itself was started at. The INT2 and timer pulses
that wake it carry the same priority.

The node belongs to the user the driver is started as, which is root
when it is started as above. With the default mode `0644` everyone may
read. Changing the set-up and running the self-test need a file
descriptor opened for writing, which only that user and root can get.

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
  Open the path again once the driver is back (see
  [What clients see when the driver restarts](#what-clients-see-when-the-driver-restarts)).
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
follows the datasheet and AN5296, and where they leave details open it
does what the real chip did when they were checked; a few are still its
own choice (see the comment at the top of
[sim/asm330lhh_sim.h](../sim/asm330lhh_sim.h)).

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

## Recovery

The driver gets back to reading by itself when the sensor stops
answering, loses its set-up or its interrupts stop arriving.
[architecture.md](architecture.md#states-and-recovery) has the full
tables; in short:

| State | Meaning |
|---|---|
| `INIT` | not reading yet, or stopped |
| `RUN` | reading the FIFO on each INT2 interrupt |
| `POLL` | reading the FIFO on a timer: INT2 interrupts were missed, or the driver runs with `-g none` |
| `REINIT` | the sensor lost its set-up (a reset or a short power loss) and is being set up again |
| `RECOVERY` | the sensor does not answer; the driver tries again every second |

`imu-cat -s` shows the state and the counters (`DCMD_IMU_GET_STATS`):
`i2c_errors`, `int_missed`, `polls`, `recoveries`, `chip_resets`,
`overruns`, `bad_words`. Each change of state is one line in the log,
with the reason:

```
imu-asm330lhh: RUN -> RECOVERY: no answer at 0x6b on /dev/i2c1 (3 failed transfers in a row)
imu-asm330lhh: no answer at 0x6b on /dev/i2c1 yet (Input/output error); trying again every second
imu-asm330lhh: RECOVERY -> RUN: sensor set up again
imu-asm330lhh: RUN -> REINIT: the sensor lost its set-up
imu-asm330lhh: REINIT -> RUN: sensor set up again
imu-asm330lhh: RUN -> POLL: interrupt lost (3 ticks with data and no interrupt)
imu-asm330lhh: POLL -> RUN: interrupts again
```

A sensor that stays away logs these two lines once, not once a second.
Readers stay open through all of this: their reads block while there
is no data, and the first record afterwards carries `IMU_REC_LOST` and
`IMU_REC_RESTART`. Record times keep going up across a recovery.

With `-b sim`, the `mute`, `power`, `stuck`, `nack`, `parity` and
`freeze` commands of the control file make these faults on purpose.

## Running with a security policy

A QNX security policy gives a process a type, and its rules say what a
process of that type may do.
[config/secpol.txt.example](../config/secpol.txt.example) has the rules
for this driver, with the type `imu_t` and a comment for each right. Put
them in your own policy and compile that with `secpolcompile`. With a policy in force, start the driver
with its type and as the user it runs as. It then never runs as root and
needs no `-U`:

```sh
on -T <type> -u <uid>:<gid>,<i2c gid>,<gpio gid> imu-asm330lhh &
```

- The type needs an `allow_attach` rule for `/dev/imu0` and the
  abilities for start-up, among them `channel_connect` for the types of
  the I2C driver and `rpi_gpio`.
- Once the path is attached and the I2C bus and the GPIO are open, the
  driver changes to the type that the policy derives from its own with
  the name `run`. It logs
  `security policy: changed type after start-up`. The connections it
  needs are open by then, so this second type needs no abilities to read
  the sensor, serve clients and stop.
- If the policy derives no such type, the driver goes on with the type
  it was started with.
- The type of a client needs the `channel_connect` ability for the type
  the driver was started with.
- Starting as root with `-U` works with a policy too. The driver changes
  type first and then drops root, so the second type needs the `setuid`
  and `setgid` abilities for the `-U` IDs.

A `mount_point` rule for `/dev/imu0` sets the owner, the permissions and
an access control list of the path, in place of `-m`. The driver reads
the rule from `/proc/boot/secpol.bin` when it starts, and the policy
need not be pushed for it. Without the rule, `/dev/imu0` belongs to the
user the driver was started as, and that user can then change the set-up
and run the self-test.

Under `plms`, give the task the type and the user, and leave `-U` out of
its `args`: `stype = "imu_t"`, `user = "<uid>:<gid>"` and
`groups = [<i2c gid>, <gpio gid>]`. Without a policy `plms` ignores
`stype`, and the driver then has to start as root, with `-U`.

Without a security policy the driver starts and runs as described in
[Starting the driver](#starting-the-driver).

## Running under plms

QNX's platform lifecycle manager, `plms`, can start the driver once the
I2C and GPIO resource managers are up, and start it again if it ends. A
component for it, also in
[config/plms.conf.example](../config/plms.conf.example):

```
component "imu" {
    task "main" {
        command = "<dir>/imu-asm330lhh"
        args = "-U <uid>:<gid>,<i2c gid>,<gpio gid>"
        waitfor_pathname("/dev/gpio/msg", 100, 10000)
        waitfor_pathname("/dev/i2c1", 100, 10000)
        exec()
    }
    task "recovery" {
        repair = "RESTART"
        max_tries = 5
        wait_time = 500
    }
    start_sequence = ["main"]
}
```

- Check the file with `plms -d <file>`, then start the component as
  root with `plms -s imu <file>`.
- plms starts the driver as root, and the driver drops to the `-U` user
  once `/dev/imu0` is attached, as it does when started by hand. When
  plms starts it again, it starts as root and drops again.
- With `repair = "RESTART"`, plms starts the driver again when it ends.
  The plms documentation describes `max_tries` and `wait_time`.
- Stopping plms does not stop the driver it started; stop that one too,
  by its pid.
- `plms` and its library `libplms.so.1` are part of the QNX SDP; copy
  them to the target if its image does not have them.

## What clients see when the driver restarts

| What happened | A blocked `read()` | `open("/dev/imu0")` |
|---|---|---|
| The driver was stopped (SIGTERM, SIGINT, SIGHUP) | fails with `ENODEV` | fails with `ENOENT` until the driver is started again |
| The driver was killed or crashed | fails with `ESRCH` | fails with `ENOENT` until plms (or someone) starts it again |
| The driver is back | | works; the new descriptor starts at the newest record |

A client that should survive a restart closes its descriptor after such
an error and opens the path again, retrying while `open()` fails with
`ENOENT`. Sequence numbers and record times start again with the new
driver.

## The sensor service plug-in

QNX's sensor service (the Sensor Framework) gives applications sensor
data through its own library, `libsensor`. The plug-in
`libimu_external_sensor.so` ([build.md](build.md#build-the-sensor-service-plug-in))
makes the ASM330LHH one of its units: the service loads it, and it reads
`/dev/imu0` like any other client of the driver. The driver must be
running before the service starts.

The unit, also in
[config/sensor.conf.example](../config/sensor.conf.example):

```
begin SENSOR_UNIT_1
    type = external_sensor
    name = imu0
    address = <dir>/libimu_external_sensor.so
    data_format = SENSOR_FORMAT_IMU
    packet_size = 8
    device = /dev/imu0
end SENSOR_UNIT_1
```

| Key | Meaning |
|---|---|
| `type`, `address`, `data_format` | an external sensor library, its path, and the IMU format; required as shown |
| `name` | any name for the unit |
| `packet_size` | samples per buffer, 1 to 64 (default 8) |
| `device` | the driver's path (default `/dev/imu0`) |

QNX 8.0 runs one sensor service per system, and units are numbered from
1 without gaps. Add the unit to the configuration file the service uses,
numbered after the units already there, and restart the service; or
start the service with a file of its own. The service must be able to
read the library's directory as the user it runs as (`-U`).

An application opens the unit with `sensor_open()` and receives
`SENSOR_FORMAT_IMU` buffers, each `packet_size` entries of
`sensor_imu_format_t`:

| Field | From the driver's records |
|---|---|
| `acceleration[3]` | the accelerometer record of the time slot, in mm/s² (1 g = 9806.65 mm/s², rounded) |
| `rate_of_turn[3]` | the gyroscope record of the same slot, in rad/s |
| `temperature` | the last temperature record, in whole degrees Celsius |
| `time_offset` | microseconds after the buffer's timestamp |

The buffer's flags say which fields are filled: `FLAG_IMU_ACCELERATION`,
`FLAG_IMU_RATE_OF_TURN`, and `FLAG_IMU_TEMPERATURE` when the driver
batches temperature (`-T`). Then the plug-in holds samples back until the
first temperature record, so every sample has one. The other fields are
zero.

- **Times.** The plug-in maps the sensor time of the records to
  `CLOCK_MONOTONIC` with `DCMD_IMU_TIME_SYNC`, once a second, and tells
  the service it uses that clock.
- **Gaps.** Records flagged `LOST` or `RESTART`, samples dropped because
  the sensor was settling, and a slot with only one of its two records
  set the buffer's `streamingGap`; the application sees
  `SENSOR_STATUS_STREAMING_GAP`.
- **Driver restarts.** If the driver stops or is killed, the plug-in
  logs `imu: lost /dev/imu0 (…); opening it again`, opens the path again
  until the driver is back, logs `imu: reading /dev/imu0 again`, and the
  buffers go on, the first one flagged as a gap. Meanwhile no buffers
  come.
- **Set-up.** The plug-in only reads. Change the data rate and full
  scales with the driver's options or `DCMD_IMU_SET_CONFIG`; a change of
  the temperature setting takes effect when the service restarts.
- The plug-in writes its log lines, starting with `imu:`, to the
  service's `sensor_service` slog2 buffer set.

## Known limitations

The [README](../README.md#known-limitations) lists them.
