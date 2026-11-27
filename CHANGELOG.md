<!--
SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
SPDX-License-Identifier: Apache-2.0
-->

# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- Build system and an empty `/dev/imu0` resource manager.
- STMicroelectronics' ASM330LHH register driver (`asm330lhh-pid`,
  BSD-3-Clause), unchanged, in `st/`.
- Sensor bring-up, reconfiguration, shutdown and self-test sequences,
  tested against a simulated ASM330LHH.
- FIFO drain, decoding into timestamped records, and a record ring with
  a position per reader, tested against the simulated ASM330LHH.
- QNX platform layer: I2C transfers through the QNX I2C framework, the
  INT2 pin through `rpi_gpio`, and the timers and events the driver
  waits for. The build now needs `RPI_GPIO_INC`; see `docs/build.md`.
- `imu-check`, a tool for the Pi that checks the I2C bus, the chip's
  registers and the INT2 pin, before and after the sensor is wired.
- Wiring and test descriptions in `docs/hardware-setup.md` and
  `docs/testing.md`.
- `include/imu.h`: the driver info, counters and time sync structures
  and the `DCMD_IMU_*` devctl commands.
- Driver options for the sensor set-up, the device, the user to run as
  and the backend; `use imu-asm330lhh` lists them.
- `/dev/imu0` serves records: blocking and non-blocking `read()`,
  `select()`, several readers with their own positions, and the devctl
  commands for info, set-up, self-test, counters and time sync.
- `-b sim`: the driver runs on a simulated ASM330LHH, with a script and
  a control file for motions and faults, for testing without the
  sensor.
- `imu-cat`, a client that prints records and runs the devctl commands.
- `docs/usage.md`: options, records, devctl commands, `imu-cat` and the
  simulated sensor; a quick start in the README.
- A driver state machine (`RUN`, `POLL`, `REINIT`, `RECOVERY`) with
  recovery from bus errors, a sensor that stops answering or loses its
  set-up, and lost interrupts; each change of state is logged once and
  shown in `DCMD_IMU_GET_STATS`.
- Polling: the FIFO is read on a timer when INT2 interrupts are missed,
  and always with `-g none`.
- `config/plms.conf.example`: the driver as a `plms` service that is
  started again when it ends; `docs/usage.md` describes running under
  plms, what clients see when the driver restarts, and known
  limitations.
- `libimu_external_sensor.so` (`make plugin`): a plug-in for QNX's
  sensor service that reads `/dev/imu0` and hands the samples on as
  `SENSOR_FORMAT_IMU` buffers, with `config/sensor.conf.example` and a
  description in `docs/usage.md`. Building it needs the SDP package
  `sf.sensor`.

[unreleased]: https://github.com/rahuljeyaraj/qnx-asm330lhh/commits/main
