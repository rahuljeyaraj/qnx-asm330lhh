<!--
SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
SPDX-License-Identifier: Apache-2.0
-->

# qnx-asm330lhh

An IMU driver for QNX 8.0. It runs the STMicroelectronics ASM330LHH
automotive 6-axis inertial sensor (3-axis accelerometer and 3-axis
gyroscope) over I2C, and offers its data to applications as a QNX
resource manager at `/dev/imu0`. Applications `open()` the device,
`read()` timestamped accelerometer and gyroscope samples, and set the
data rate and full scale with `devctl()`. The sensor's FIFO and its
interrupt line keep the I2C traffic low. The first target is the
Raspberry Pi 4 Model B with the MikroElektronika 6DOF IMU 15 Click.

## Status

Early development. The driver serves `/dev/imu0` from a simulated
ASM330LHH built into it, recovers by itself from the faults that sensor
can make, and runs under `plms`; it has not run on the real sensor yet.
A plug-in also hands the samples to QNX's sensor service (see
[docs/usage.md](docs/usage.md#the-sensor-service-plug-in)). Options, file
names and the source layout will change without notice until the first
release.

## Planned supported hardware

| Part | Planned support |
|---|---|
| Board | Raspberry Pi 4 Model B, I2C1 and one GPIO for the interrupt |
| OS | QNX Software Development Platform (SDP) 8.0 |
| Sensor | STMicroelectronics ASM330LHH on I2C |
| Sensor board | MikroElektronika 6DOF IMU 15 Click (MIKROE-4330) |

Nothing in this table is tested yet. The table will list the SDP version
and BSP build each release was tested with. The wiring is in
[docs/hardware-setup.md](docs/hardware-setup.md).

## Building

See [docs/build.md](docs/build.md). You need your own QNX SDP 8.0
installation: this repository contains no QNX SDP files, and releases
are source only.

## Quick start

With nothing wired, run the driver on its simulated sensor and read a
few records. As root on the target (the driver drops to the user given
with `-U` once `/dev/imu0` is attached):

```sh
./imu-asm330lhh -b sim -U <uid>:<gid> &
./imu-cat -n 4
```

```
1.992625000        417 gyro  -        +0.000 +0.000 +0.000 dps
1.992625000        418 accel -        +0.000000 +0.000000 +1.000034 g
2.002225000        419 gyro  -        +0.000 +0.000 +0.000 dps
2.002225000        420 accel -        +0.000000 +0.000000 +1.000034 g
```

Each line is the sensor time in seconds, the sequence number, the
kind, the flags and the values. [docs/usage.md](docs/usage.md) describes
the options, the record format, the `devctl()` commands and `imu-cat`.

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

## Contributing

Bug reports, questions and patches are welcome. Read
[CONTRIBUTING.md](CONTRIBUTING.md) first. Report security problems
privately as described in [SECURITY.md](SECURITY.md). Everyone taking
part follows the [Code of Conduct](CODE_OF_CONDUCT.md).
