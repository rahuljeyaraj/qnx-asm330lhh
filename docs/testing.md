<!--
SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
SPDX-License-Identifier: Apache-2.0
-->

# Testing

The driver is tested at two levels: host tests on the build machine,
against a simulated ASM330LHH, and checks on the Raspberry Pi 4 with
the check tool `imu-check` and the client `imu-cat`. Each check below
says what passes.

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
timestamped records, the record ring, the simulated backend that
`-b sim` uses, and the driver's options.

## /dev/imu0 on the simulated sensor

These checks run the whole driver on the Pi with nothing wired: the
resource manager, the chip thread and the FIFO path, with the simulated
sensor in place of the I2C bus (`-b sim`). Copy `imu-asm330lhh` and
`imu-cat` to the Pi and make them executable. Start the driver as root
with a control file, dropping to a normal user, and note its pid:

```sh
./imu-asm330lhh -b sim -c ./ctl -U <uid>:<gid> &
```

Run `imu-cat` as that user unless the table says root. "Summary" is the
line `imu-cat` prints at the end.

| Check | Pass |
|---|---|
| `ls -l /dev/imu0` | `crw-r--r--`, owner `root root`; `pidin` shows the driver's threads with the `-U` user |
| `imu-cat -n 20` | 20 records, accelerometer and gyroscope alternating; accelerometer about (0, 0, +1) g, gyroscope about 0 dps; summary: seq gaps 0, times not increasing 0 |
| `imu-cat -k temp -n 3` | three temperature records, about 25 °C |
| three `imu-cat -n 3000` at once, one of them with `-b`; one of the others stopped (`kill -STOP`) for longer than the ring holds, then resumed (`kill -CONT`) | the stopped one: `LOST 1` and one seq gap in its summary; the other two: `LOST 0`, seq gaps 0. The `-b` one counts select wake-ups |
| `imu-cat -i`, `imu-cat -s`, `imu-cat -t` | the set-up, counters and the sensor time are printed, exit status 0; state `RUN`, `i2c_errors 0` |
| as root: `imu-cat -C 208,8,1000,60` while an `imu-cat -n 400` reads | `set-up changed`; the reader's first record after it carries `CONFIG`, later accelerometer records are 1/208 s apart; `imu-cat -i` shows the new set-up |
| `imu-cat -C 26,2,125,10` as the normal user | `SET_CONFIG: Operation not permitted` |
| as root: `imu-cat -C 100,4,500,30` | `SET_CONFIG: Invalid argument` |
| as root: `imu-cat -S` while an `imu-cat -n 1500` reads | both sensors `pass`, exit status 0; the reader's first record after it carries `LOST` and `CONFIG` |
| `echo "0 selftest 10000 10000" > ctl`, wait two seconds, as root `imu-cat -S` | both sensors `FAIL`, exit status 1. Afterwards `echo "0 selftest 500000 300000" > ctl` makes it pass again |
| `imu-cat -S` as the normal user | `SELFTEST: Operation not permitted` |
| two `imu-cat -S` as root at once | one passes, the other gets `SELFTEST: Resource busy` |
| `echo "0 freeze 60000" > ctl`, wait two seconds, `timeout 2 imu-cat` | returns after the timeout with 0 records: the blocked read was unblocked |
| SIGTERM to the driver (`kill <pid>`) with three readers blocked (after a `freeze`), one with `-b` | blocking readers: `read: No such device`; the `-b` one returns too; `/dev/imu0` is gone; the driver exits with status 0 |

The tests do not depend on timing: the rates come from the simulated
sensor's own clock, which follows the system clock.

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
