<!--
SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
SPDX-License-Identifier: Apache-2.0
-->

# Hardware setup

The driver talks to the ASM330LHH over I2C and uses one GPIO pin, the
chip's INT2 output, which goes high when the FIFO holds as many words as
the watermark. This page describes the wiring of the MikroE 6DOF IMU 15
Click to a Raspberry Pi 4 Model B and what the Pi must run. The checks
for the wiring and the pin, with the check tool `imu-check`, are in
[testing.md](testing.md).

## Wiring

The Click connects with five jumper wires. Turn the Pi off before
changing any wires.

| Click pin | Pi header pin | Pi signal |
|---|---|---|
| 3.3V | 17 | 3.3 V |
| SDA | 3 | GPIO2 (SDA1) |
| SCL | 5 | GPIO3 (SCL1) |
| GND | 14 | GND |
| INT | 15 | GPIO22 |
| CS | not connected | |

- **Leave the Click's jumpers as they are shipped:** communication set
  to I2C, the interrupt select on INT2 and the address select on 1. The
  chip's address is then 0x6b on `/dev/i2c1`.
- **Leave CS unconnected.** The Click pulls it up to 3.3 V, which keeps
  the chip's I2C interface on.
- **INT2, not INT1:** the chip's INT1 pin must not be pulled up while it
  powers up (ASM330LHH datasheet, pin description), so the driver uses
  INT2, which the Click brings to its INT pin as shipped. INT2 needs no
  pull-up either: the chip drives it high and low. The driver puts a
  pull-down on GPIO22, which holds the line low while the chip does not
  drive it.
- **3.3 V only.** The Click has no level shifter; do not connect its 5 V
  pin.
- The Click has 10 kΩ pull-ups on SDA and SCL. The Pi has its own; both
  together are fine at the bus speed the Pi uses.

I2C1 can be shared with other devices whose addresses differ, such as a
GT911 touch controller (0x5d) or a TLV320AIC3104 codec (0x18). The
ASM330LHH answers at 0x6a instead of 0x6b if its address select is
changed; the driver and the tool take `-a 0x6a` then.

## What the Pi must run

- `i2c-bcm2711`, the I2C driver, providing `/dev/i2c1`.
- `rpi_gpio`, the GPIO resource manager from QNX's
  [rpi-gpio](https://gitlab.com/qnx/projects/rpi-gpio) project, providing
  `/dev/gpio/msg`. It gives each pin's events to one client only, so no
  other program may use GPIO22's events while the driver runs.
- A user in the groups that own those devices (`i2c` and `gpio` on the
  QNX Quick Start Target Image for the Pi 4, where both programs start
  at boot).

The driver and the tool leave the I2C bus speed as the I2C driver was
started, since other devices on the bus share it. They take GPIO22 as
an input with a pull-down, and when they finish they put back the
function the pin had, with the pull-down.

## The check tool

`imu-check` uses the driver's own I2C and GPIO code to check the bus,
the chip and the interrupt pin, before and after the Click is wired. It
is built next to the driver (`build/aarch64le/imu-check`).

```
imu-check [-d path] [-a addr] [-g gpio] [-f] command [arguments]
```

| Command | What it does |
|---|---|
| `info` | Prints the speed modes, address modes and capabilities the I2C driver reports |
| `probe` | Reads WHO_AM_I and checks that it is `0x6b` |
| `dump` | Prints every register of the chip's register map; the FIFO output registers only with `-f`, since reading them takes a word out of the FIFO |
| `read reg [n]` | Prints `n` bytes (default 1) from register `reg` on |
| `write reg val` | Writes one register. Refuses reserved and read-only registers before anything is sent |
| `burst n` | Reads `n` FIFO words in one transfer, as the driver does, and counts them by sensor. A transfer longer than the I2C driver takes is refused before anything is sent |
| `gpio` | With nothing connected to the INT pin: checks the interrupt path by changing the pin's pull resistor |
| `events` | Checks the timers and the events the driver's chip thread waits for |

| Option | Default | Meaning |
|---|---|---|
| `-d`, `--i2c` | `/dev/i2c1` | I2C device |
| `-a`, `--addr` | `0x6b` | Chip address: `0x6a` or `0x6b`. No other address is allowed, so the tool cannot write to another device on the bus |
| `-g`, `--gpio` | `22` | INT2 pin |
| `-f`, `--fifo` | off | `dump` also reads one FIFO word |

Each check prints one line that starts with `pass:` or `FAIL:`. The exit
status is 0 only if every check passed, 1 if one failed, and 2 for a
usage error or a refused write.
