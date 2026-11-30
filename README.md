<!--
SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
SPDX-License-Identifier: Apache-2.0
-->

# qnx-asm330lhh

An IMU driver for QNX 8.0. It runs the STMicroelectronics ASM330LHH
automotive 6-axis inertial sensor (3-axis accelerometer and 3-axis
gyroscope) over I2C, and offers its data to applications as a QNX
resource manager at `/dev/imu0`. Applications `open()` the device,
`read()` timestamped accelerometer, gyroscope and temperature records,
wait for them with `select()` or `poll()`, and use `devctl()` to set the
data rate and full scales, run the sensor's self-test and map sensor
time to the system clock. The sensor's FIFO and its interrupt line keep
the I2C traffic low. The driver recovers by itself from bus errors, lost
interrupts and a sensor that resets or goes away, and it can run under
`plms`.

A separate plug-in, `libimu_external_sensor.so`, hands the samples to
QNX's sensor service as `SENSOR_FORMAT_IMU` buffers.

## Status

0.1.0 is the first release. The sensor code is tested on the build
machine against a simulated ASM330LHH, and the whole driver has run on
the Raspberry Pi 4, both with that simulated sensor built in (`-b sim`)
and with a real ASM330LHH on ST's STEVAL-MKI193V1 adapter.

The versions follow [Semantic Versioning](https://semver.org/). What
they cover: the driver's options and path, the records, `devctl()`
commands and structures in [include/imu.h](include/imu.h), the plug-in's
configuration keys, and the supported SDP and board. Until 1.0 these
may still change between minor versions; [CHANGELOG.md](CHANGELOG.md)
says what changed.

## Supported hardware

| Part | Supported |
|---|---|
| Board | Raspberry Pi 4 Model B, I2C1 and one GPIO for the interrupt |
| OS | QNX Software Development Platform (SDP) 8.0 |
| Sensor | STMicroelectronics ASM330LHH on I2C |
| Sensor board | STMicroelectronics STEVAL-MKI193V1 (ASM330LHH on a DIL24 adapter), on a breadboard; MikroElektronika 6DOF IMU 15 Click (MIKROE-4330), same chip, not tested |

Tested with: QNX SDP 8.0 and the QNX SDP 8.0 Quick Start Target Image
for the Raspberry Pi 4, on a Raspberry Pi 4 Model B, with an ASM330LHH
on the STEVAL-MKI193V1 and with the simulated sensor; the plug-in built
against the SDP package `sf.sensor` 0.3.0 and run in the image's sensor
service with the simulated sensor. Wiring:
[docs/hardware-setup.md](docs/hardware-setup.md).

## Quick start

Wire the sensor as in [docs/hardware-setup.md](docs/hardware-setup.md),
build as in [docs/build.md](docs/build.md), and copy `imu-asm330lhh` and
`imu-cat` to the Pi. Start the driver as root; it drops to the user and
groups given with `-U` once `/dev/imu0` is attached, and that user needs
the `i2c` and `gpio` groups:

```sh
./imu-asm330lhh -U <uid>:<gid>,<i2c gid>,<gpio gid> &
./imu-cat -n 4
```

```
1.992625000        417 gyro  -        +0.000 +0.000 +0.000 dps
1.992625000        418 accel -        +0.000000 +0.000000 +1.000034 g
2.002225000        419 gyro  -        +0.000 +0.000 +0.000 dps
2.002225000        420 accel -        +0.000000 +0.000000 +1.000034 g
```

Each line is the sensor time in seconds, the sequence number, the
kind, the flags and the values; the lines above come from the simulated
sensor, which lies still. With nothing wired, add `-b sim` to run the
driver on that simulated sensor instead. Stop the driver with
`kill <pid>`.

## Building

See [docs/build.md](docs/build.md). You need your own QNX SDP 8.0
installation and a checkout of QNX's
[rpi-gpio](https://gitlab.com/qnx/projects/rpi-gpio) project for its
header: this repository contains no QNX SDP files, and releases are
source only. `make check` runs the host tests, which need no SDP.

## Usage

[docs/usage.md](docs/usage.md) describes the options, the records, the
`devctl()` commands, `imu-cat`, the simulated sensor, recovery, running
under `plms`, what clients see when the driver restarts, and the sensor
service plug-in. The other documents:

- [docs/hardware-setup.md](docs/hardware-setup.md): wiring, what the Pi
  must run, and the check tool `imu-check`.
- [docs/architecture.md](docs/architecture.md): how the driver is put
  together and what it does to the sensor.
- [docs/testing.md](docs/testing.md): the host tests and the checks on
  the Pi, each with what passes.

## Known limitations

- It has run on one ASM330LHH, on the STEVAL-MKI193V1 adapter, alone
  on I2C1. The Click's wiring comes from its schematic, and sharing the
  bus with other devices' drivers has not been tested.
- ASM330LHH only (`-p asm330lhh`), and I2C only: no SPI or I3C.
- Data rates from 12.5 to 416 Hz. The sensor's faster rates are not
  offered: their FIFO words do not fit through an I2C bus at 100 kHz.
- One sensor per driver process. For a second sensor, run a second
  driver with its own `-a`, `-g` and `-n` (for example `/dev/imu1`).
- The driver uses the FIFO threshold on INT2 only. INT1, the sensor's
  embedded functions (free-fall, wake-up, tap, orientation), filters
  other than the reset defaults and user offsets are not used.
- The Raspberry Pi 4 Model B is the only board it has run on.
- After the driver restarts, clients must open `/dev/imu0` again, and
  sequence numbers and record times start again
  ([docs/usage.md](docs/usage.md#what-clients-see-when-the-driver-restarts)).
- A client waiting in `select()` or `poll()` is not woken when the
  driver is killed, only when it stops on a signal. Give `select()` a
  timeout and reopen the path if the descriptor fails.
- A short power loss shows as `REINIT` when the next tick finds the
  set-up gone, or as `RECOVERY` when a FIFO read finds the sensor still
  booting. Either way it ends in `RUN`.
- The sensor service plug-in needs the driver when the service starts:
  without `/dev/imu0` it logs `imu: cannot open /dev/imu0 (…): start
  imu-asm330lhh first`, and the service runs without that unit. It gives
  the temperature in whole degrees only, as the sensor service's IMU
  format has it, and has run only with the simulated sensor. QNX 8.0
  runs one sensor service per system, so the unit goes into the
  configuration of the service that runs.

## Licence and provenance

Apache License 2.0, except for ST's files in `st/` (below). See
[LICENSE](LICENSE) and [NOTICE](NOTICE). Every file states its
copyright and licence in SPDX form or in [REUSE.toml](REUSE.toml),
checked with [REUSE](https://reuse.software/).

The register definitions and field access functions in [st/](st/) are
STMicroelectronics' ASM330LHH driver,
[asm330lhh-pid](https://github.com/STMicroelectronics/asm330lhh-pid),
under the BSD 3-Clause License ([st/LICENSE](st/LICENSE)). They are
kept exactly as ST publishes them, at commit `494395b`, and are never
edited here: fixes go to ST. The rest of the driver calls them through
its own bus layer.

Everything else is our own. The QNX I2C, GPIO, pulse and timer code in
`src/imu_qnx.c` and the test harness in `tests/` are adapted from the
author's [qnx-gt911](https://github.com/rahuljeyaraj/qnx-gt911) driver,
under the same licence. The simulated sensor in `sim/` is written from
the ASM330LHH datasheet and ST's application note AN5296 only, not from
ST's code or the driver's. No code comes from other drivers for this
sensor.

## Contributing

Bug reports, questions and patches are welcome. Read
[CONTRIBUTING.md](CONTRIBUTING.md) first. Report security problems
privately as described in [SECURITY.md](SECURITY.md). Everyone taking
part follows the [Code of Conduct](CODE_OF_CONDUCT.md).
