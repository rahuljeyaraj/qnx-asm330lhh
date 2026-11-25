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

Early development. The driver is not usable yet. Options, file names and
the source layout will change without notice until the first release.

## Planned supported hardware

| Part | Planned support |
|---|---|
| Board | Raspberry Pi 4 Model B, I2C1 and one GPIO for the interrupt |
| OS | QNX Software Development Platform (SDP) 8.0 |
| Sensor | STMicroelectronics ASM330LHH on I2C |
| Sensor board | MikroElektronika 6DOF IMU 15 Click (MIKROE-4330) |

Nothing in this table is tested yet. The table will list the SDP version
and BSP build each release was tested with.

## Building

Build instructions will follow with the first source code. You will need
your own QNX SDP 8.0 installation: this repository contains no QNX SDP
files, and releases are source only.

## Licence

Apache License 2.0. See [LICENSE](LICENSE) and [NOTICE](NOTICE). Every
file states its copyright and licence in SPDX form, checked with
[REUSE](https://reuse.software/).

## Contributing

Bug reports, questions and patches are welcome. Read
[CONTRIBUTING.md](CONTRIBUTING.md) first. Report security problems
privately as described in [SECURITY.md](SECURITY.md). Everyone taking
part follows the [Code of Conduct](CODE_OF_CONDUCT.md).
