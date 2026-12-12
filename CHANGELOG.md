<!--
SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
SPDX-License-Identifier: Apache-2.0
-->

# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

## [0.1.0] - 2026-12-12

The first release.

### Added

- `imu-asm330lhh`, a resource manager for one STMicroelectronics
  ASM330LHH on I2C, with its FIFO threshold interrupt on INT2 through
  `rpi_gpio`. It attaches `/dev/imu0` as root and then runs as the user
  given with `-U`.
- Records of 32 bytes for the accelerometer (micro-g), the gyroscope
  (milli-degrees per second) and the temperature (milli-degrees
  Celsius), with the raw sensor output, a sequence number, flags and the
  sensor time in nanoseconds from the sensor's own timestamp counter.
- Blocking and non-blocking `read()`, `select()`, `poll()` and
  `ionotify()`, and several readers at once, each with its own position:
  a slow reader loses only its own records, flagged `IMU_REC_LOST`.
- `devctl()` commands in `include/imu.h`: driver info, get and set the
  set-up (data rate 12.5 to 416 Hz, full scales, watermark, temperature
  rate, timestamp decimation), self-test, counters, sensor time against
  `CLOCK_MONOTONIC`, and skip to the newest record.
- Recovery without help from bus errors, lost interrupts (the driver
  polls the FIFO until they come back), FIFO overruns, and a sensor that
  resets, loses power or stops answering; each change of state is logged
  once and shown in the counters. `-g none` runs without the interrupt
  line.
- `-b sim`: the driver runs on a simulated ASM330LHH, with a script and
  a control file for motions and faults, for trying applications and the
  driver without the sensor.
- `imu-cat`, a client that prints records and runs the `devctl()`
  commands, and `imu-check`, a tool that checks the I2C bus, the
  sensor's registers and the INT2 pin.
- `libimu_external_sensor.so` (`make plugin`), a plug-in for QNX's
  sensor service that reads `/dev/imu0` and hands the samples on as
  `SENSOR_FORMAT_IMU` buffers. Building it needs the SDP package
  `sf.sensor`.
- `config/plms.conf.example` for running the driver under `plms`, and
  `config/sensor.conf.example` for the plug-in.
- STMicroelectronics' ASM330LHH register driver (`asm330lhh-pid`,
  BSD-3-Clause), unchanged, in `st/`.
- Host tests of the sensor code against a simulated ASM330LHH
  (`make check`), and documents on building, wiring, usage, the
  architecture and testing in `docs/`.
- Wiring for ST's STEVAL-MKI193V1 adapter, the board the driver was
  tested on, and the checks run on the real sensor.
- Temperature records taken while the sensor settles after it is
  turned on carry `IMU_REC_SETTLING`, as the accelerometer and gyroscope
  records do: the first temperature reading after turn-on is low.
- Running with a QNX security policy. The driver attaches its path with
  `secpol_resmgr_attach()`, so a `mount_point` rule can set the owner,
  the permissions and an access control list of `/dev/imu0`. After
  start-up it changes type with `secpol_transition_type()`, so it can be
  started with its type as an ordinary user and never run as root.
  Without a policy nothing changes.
- `config/secpol.txt.example`, the rules for the driver in a QNX security
  policy, with a comment for each right.

[unreleased]: https://github.com/rahuljeyaraj/qnx-asm330lhh/compare/v0.1.0...HEAD
[0.1.0]: https://github.com/rahuljeyaraj/qnx-asm330lhh/releases/tag/v0.1.0
