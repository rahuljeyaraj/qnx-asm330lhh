<!--
SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
SPDX-License-Identifier: Apache-2.0
-->

# Building

The driver is a resource manager, `imu-asm330lhh`, built with `qcc` from
your own QNX Software Development Platform (SDP) 8.0 installation. This
repository contains no SDP files.

## What you need

- QNX SDP 8.0.
- A checkout of QNX's [rpi-gpio](https://gitlab.com/qnx/projects/rpi-gpio)
  project, for its header `sys/rpi_gpio.h`. It is not part of the SDP
  and not included here.
- A shell to run the SDP's environment script and `make`: Git Bash on
  Windows, or a shell on Linux.
- For the host tests only: gcc and GNU make on Linux, or in WSL on
  Windows. The host tests need no SDP.
- For the sensor service plug-in only: the SDP package `sf.sensor`
  (QNX Software Center), which installs the Sensor Framework headers
  into the SDP. The driver does not need it.

Keep the SDP and the checkout in paths without spaces.

## Build the driver

```sh
git clone https://gitlab.com/qnx/projects/rpi-gpio.git <rpi-gpio>
source <sdp>/qnxsdp-env.sh
make RPI_GPIO_INC=<rpi-gpio>/resmgr/public
```

`qnxsdp-env.sh` sets `QNX_HOST` and `QNX_TARGET` and puts `qcc` and the
SDP's `make` on the `PATH`. `RPI_GPIO_INC` names the directory that holds
`sys/rpi_gpio.h`. Without either, `make` stops and says what is missing.

The result is `build/aarch64le/imu-asm330lhh`, the client
`build/aarch64le/imu-cat` ([usage.md](usage.md)), and the check tool
`build/aarch64le/imu-check` for the Pi (see
[hardware-setup.md](hardware-setup.md) and [testing.md](testing.md)).
The build copies the usage text into the driver, so `use imu-asm330lhh`
on the target lists the options. `make clean` removes `build/`, and
`make help` lists the targets.

The driver links with `libslog2` and `libsecpol`, so the target needs
both shared libraries. The Quick Start Target Image has them.

## Build the sensor service plug-in

```sh
source <sdp>/qnxsdp-env.sh
make plugin
```

The result is `build/aarch64le/libimu_external_sensor.so`, a library for
QNX's sensor service ([usage.md](usage.md#the-sensor-service-plug-in)).
It needs the Sensor Framework headers from the `sf.sensor` package, in
`$QNX_TARGET/usr/include/sensor`; without them `make plugin` says so. It
does not need `RPI_GPIO_INC`.

## Run the host tests

The sensor code, the option checks and the simulated backend are plain
C99 and are tested on the build machine against a simulated ASM330LHH
(`sim/`), so the tests need no hardware:

```sh
make check
```

On Windows, run it in WSL:

```sh
wsl make -C /mnt/c/<path>/qnx-asm330lhh check
```

CI runs the same tests with sanitizers:

```sh
make -C tests check CC=gcc CFLAGS="-Wall -Wextra -Werror -fsanitize=address,undefined -g"
```

## Try the driver

Without the sensor wired, the driver can run on its simulated
ASM330LHH (`-b sim`). Copy `imu-asm330lhh` and `imu-cat` to the target
and start the driver as root, with `-U` naming the user to run as once
`/dev/imu0` is attached:

```sh
./imu-asm330lhh -b sim -U <uid>:<gid>[,<gid>...] &
./imu-cat -n 20
```

`imu-cat` prints 20 records: the accelerometer near +1 g on Z, the
gyroscope near zero. [usage.md](usage.md) describes the options, the
records, the `devctl()` commands and `imu-cat`. Stop the driver with
`kill <pid>`; `/dev/imu0` disappears and blocked readers get `ENODEV`.
