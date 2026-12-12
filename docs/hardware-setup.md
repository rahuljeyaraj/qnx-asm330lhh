<!--
SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
SPDX-License-Identifier: Apache-2.0
-->

# Hardware setup

The driver talks to the ASM330LHH over I2C and uses one GPIO pin, the
chip's INT2 output, which goes high when the FIFO holds as many words as
the watermark. This page describes the wiring of two boards with the
chip to a Raspberry Pi 4 Model B, and what the Pi must run. The driver
was tested on the first, ST's STEVAL-MKI193V1 adapter. The checks for
the wiring and the pin, with the check tool `imu-check`, are in
[testing.md](testing.md).

Turn the Pi off before changing any wires, and connect GND first.

## STEVAL-MKI193V1 adapter

The STEVAL-MKI193V1 is ST's ASM330LHH adapter for a DIL24 socket. It
carries the chip and two decoupling capacitors and nothing else: no
pull-ups, and no pin tied high or low. Put it across the middle gap of a
breadboard and use the breadboard's two rails for 3.3 V and GND.

The board prints signal names next to its pins, not pin numbers. The
square pad is VDD; the row of pins it starts is marked JP1, the other
row JP2.

| Adapter pin | Connect to |
|---|---|
| JP1 VDD (square pad) | 3.3 V rail |
| JP1 VDDIO | 3.3 V rail |
| JP1 SCx | GND rail |
| JP1 SDx | GND rail |
| JP2 SDO | 3.3 V rail |
| JP2 CS | 3.3 V rail |
| JP2 SDA | Pi header pin 3, GPIO2 (SDA1) |
| JP2 SCL | Pi header pin 5, GPIO3 (SCL1) |
| JP2 INT2 | Pi header pin 15, GPIO22 |
| JP2 GND | GND rail |
| everything else | nothing |

| Pi header pin | Connect to |
|---|---|
| 17 (3.3 V) | 3.3 V rail |
| 14 (GND) | GND rail |

- **SCx and SDx on the JP1 side go to GND.** On this chip they are two
  reserved pins that must be tied to VDDIO or GND (ASM330LHH datasheet,
  pin description). The JP2 side also prints SCx, SDx, OCS and OSDO:
  those pins are not connected on the board (the resistors that would
  join them are not fitted, ST data brief DB3687). Leave them, OCS and
  OSDO on JP1, INT1 and the pins without a name unconnected.
- **SDO to 3.3 V** sets the address to 0x6b on `/dev/i2c1`. Tied to GND
  it is 0x6a; the driver and the tool then take `-a 0x6a`. The pin has
  no pull-up of its own, so it must not float.
- **CS to 3.3 V** keeps the chip's I2C interface on.
- **INT2, not INT1:** the chip's INT1 pin must not be high while it
  powers up (ASM330LHH datasheet, pin description), so the driver uses
  INT2 and INT1 stays unconnected. INT2 needs no pull-up: the chip drives
  it high and low. The driver puts a pull-down on GPIO22, which holds the
  line low while the chip does not drive it.
- **Pull-ups:** only the Pi's own, on SDA and SCL. They are enough at the
  bus speed the Pi uses.
- **Pi pins 2 and 4 are 5 V**, next to pins 1 and 3. Nothing on the
  adapter may go to them.
- **Power cycles:** pulling only the 3.3 V wire may leave the chip
  powered while it is idle: the Pi's pull-ups feed it through its SDA
  and SCL pins. To switch it off for certain, power the Pi down.

## MikroE 6DOF IMU 15 Click

The Click (MIKROE-4330) carries the same chip with its own pull-ups,
jumpers and an INT pin. This wiring follows the Click's schematic and
factory jumpers; the driver has not run on a Click. It connects with
five jumper wires:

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
- The interrupt select on INT2 brings the chip's INT2 to the Click's INT
  pin, for the reason given above.
- **3.3 V only.** The Click has no level shifter; do not connect its 5 V
  pin.
- The Click has 10 kΩ pull-ups on SDA and SCL. The Pi has its own; both
  together are fine at the bus speed the Pi uses.

## Sharing I2C1

I2C1 can be shared with other devices whose addresses differ, such as a
GT911 touch controller (0x5d), a TLV320AIC3104 codec (0x18) or an SHT40
(0x44). The driver has run next to the drivers of these three on one bus.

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
the chip and the interrupt pin, before and after the sensor is wired. It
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
