<!--
SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
SPDX-License-Identifier: Apache-2.0
-->

# Testing

The driver is tested at two levels: host tests on the build machine,
against a simulated ASM330LHH, and checks on the Raspberry Pi 4 with
the check tool `imu-check`. Each check below says what passes.

## Host tests

The sensor code and ST's register driver are plain C99. They are
tested with gcc on the build machine, against the simulated chip in
`sim/`:

```sh
make check
```

On Windows, run it in WSL: `wsl make -C /mnt/c/<path>/qnx-asm330lhh check`.
CI runs the same tests with the address and undefined-behaviour
sanitizers:

```sh
make -C tests check CC=gcc CFLAGS="-Wall -Wextra -Werror -fsanitize=address,undefined -g"
```

**Pass:** every test program prints only `ok` lines and `make` exits
with status 0.

They cover the unit conversions, the adapter to ST's register driver,
the simulated chip itself, the bring-up, reconfiguration, shutdown and
self-test sequences, the FIFO drain and the decoding of FIFO words into
timestamped records, and the record ring.

## The Pi before the Click is wired

These checks need the Pi with QNX, `i2c-bcm2711` and `rpi_gpio` running
(see [hardware-setup.md](hardware-setup.md#what-the-pi-must-run)), and
nothing at address 0x6b on I2C1 and nothing connected to header pin 15
(GPIO22). They check the driver's I2C and GPIO code without the chip.

Copy `build/aarch64le/imu-check` to the Pi, make it executable and run
it as a user in the `i2c` and `gpio` groups:

| Command | Pass |
|---|---|
| `imu-check info` | `pass: read I2C driver information` |
| `imu-check probe` | `FAIL: no answer at 0x6b on /dev/i2c1: Input/output error (errno 5, …)`: with nothing wired, this failure is the expected result. The I2C status in brackets is what the I2C driver reports for the missing answer |
| `imu-check burst 512` | prints `512 words: 3584 bytes, within the 4096 bytes of one transfer`, then the same expected `FAIL: … Input/output error` as `probe`: the length is accepted and the read reaches the bus |
| `imu-check burst 586` | `pass: 4102 bytes refused before the bus: Message too long` |
| `imu-check gpio` | every line `pass:`, among them `GPIO22 rising edges seen: 10 of 10`, `events on falling edges: 0`, `GPIO22 follows its pull: 20 of 20` and `events while disarmed: 0` |
| `imu-check events` | every line `pass:` |

`gpio` makes rising edges on GPIO22 without the chip: with nothing
connected, the pin's level follows its pull resistor, so the tool arms
rising-edge events and changes the pull from down to up and back ten
times. It fails if something drives the pin. Afterwards the pin has its
old function and the pull-down again.

`burst` reads from the FIFO output registers; a full FIFO is 512 words
of 7 bytes, inside the 4096 bytes the QNX I2C framework takes in one
transfer.

## The Pi with the Click wired

With the Click wired as in [hardware-setup.md](hardware-setup.md) and
the Pi powered up again:

| Command | Pass |
|---|---|
| `imu-check probe` | `pass: WHO_AM_I at 0x6b on /dev/i2c1: 0x6b, want 0x6b` |
| `imu-check dump` | `pass: read 56 registers …`, with the register values printed above it |

Do not run `gpio` with the Click wired: the chip drives INT2, so the
pin no longer follows its pull and the check fails.
