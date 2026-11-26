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

The result is `build/aarch64le/imu-asm330lhh`, and the check tool
`build/aarch64le/imu-check` for the Pi (see
[hardware-setup.md](hardware-setup.md) and [testing.md](testing.md)).
The build copies the usage text into the driver, so `use imu-asm330lhh`
on the target lists the options. `make clean` removes `build/`, and
`make help` lists the targets.

## Run the host tests

The unit conversions, the sensor's part table and, later, the rest of
the sensor code are plain C99 and are tested on the build machine
against a simulated ASM330LHH (`sim/`), so the tests need no hardware:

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

This version attaches `/dev/imu0` but does not access the sensor yet:
`read()` blocks until the client is interrupted.

Attaching a path needs root, so start the driver as root and give it,
with `-U`, the user and groups to run as once the path is attached.
Copy `imu-asm330lhh` to the target and, as root:

```sh
./imu-asm330lhh -U <uid>:<gid>[,<gid>...] &
```

`id` shows the IDs of a user. The driver runs in the foreground, logs a
start line with its version to the system log (`slog2info`) and to
standard error, and stops on SIGTERM, SIGINT or SIGHUP. Stop it with
`kill <pid>`. `/dev/imu0` disappears when it stops, and a client
blocked in `read()` gets `ENODEV`.

`-n` attaches another path and `-m` sets its permissions (default
`0644`: everyone may read). See `use imu-asm330lhh`.
