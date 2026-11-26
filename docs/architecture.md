<!--
SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
SPDX-License-Identifier: Apache-2.0
-->

# Architecture

How the driver is put together, and what it does to the sensor. This page
grows with the code: it describes what is in the repository now. It cites
the ASM330LHH datasheet ("datasheet") and ST's application note AN5296
("AN5296") by section or register, so the facts can be checked; it does
not copy from them.

## Layers

The sensor code is portable C99. Only a thin outer layer knows about QNX,
so the rest runs on the build machine against a simulated sensor.

```
  clients of /dev/imu0                          (resource manager: later)
  ---------------------------------------------------------------------
  src/imu_core.c    bring-up, reconfiguration, shutdown, self-test
  src/imu_part.c    the part's rates, full scales and unit conversions
  src/imu_st.c      adapter that lets ST's driver use our bus operations
  st/asm330lhh_reg.c  ST's register driver, kept as ST publishes it
  ---------------------------------------------------------------------
  struct imu_bus_ops   read, write, delay, now
  ---------------------------------------------------------------------
  QNX I2C backend (later)       |  sim/asm330lhh_sim.c, for the tests
```

- **`struct imu_bus_ops`** (`src/imu_bus.h`) is the only way the sensor
  code reaches the chip: read and write bytes from a register, sleep, and
  read a monotonic clock. The tests give it the simulated sensor, whose
  clock is virtual; the driver will give it the I2C device.
- **ST's register driver** does the register bit work. Our code calls
  its functions and never edits them.
- **`src/imu_st.c`** sits between the two. ST's functions only say
  "worked" or "failed", and some add the results of two transfers, so the
  adapter keeps the `errno` of the first transfer that failed. Every
  function in this repository returns `0` or a positive `errno`.
- **The simulated sensor** is written from the datasheet and AN5296, not
  from ST's code or ours, so a register that is misread fails a test
  instead of being matched by the same mistake. It counts every rule the
  chip imposes on its host that the driver breaks.

## The core

`src/imu_core.c` runs the sequences below. One thread owns it: it is not
thread-safe, and every call blocks for as long as the chip needs, up to
about a tenth of a second.

The core does not read the FIFO. The code around it passes two hooks:

- **interrupt hook**: arms the interrupt event for the INT2 pin. The core
  calls it before it tells the chip to drive INT2, so no edge can be
  missed.
- **drain hook**: reads the FIFO empty and hands the words on. The core
  calls it where the words already in the FIFO must not be lost.

It keeps what the FIFO decoder needs: the timestamp counter values after
which each sensor has settled, the correction INTERNAL_FREQ_FINE, the
time on the host clock when the sensors came on, and the flags the first
record after a sequence must carry.

### Bring-up

Used at start and again whenever the chip has to be set up from scratch.

1. Read WHO_AM_I and check it. With a re-init the chip may have just lost
   power, and it does not answer while it boots (up to 10 ms, AN5296
   §3); the read is retried for up to 50 ms.
2. Turn both sensors off. BOOT and SW_RESET need that (AN5296 §5.6).
3. Set BOOT and wait for the bit to clear. It reloads the chip's
   trimming.
4. Set SW_RESET and wait for the bit to clear. It puts the control
   registers back to their reset values. It is never set together with
   BOOT (AN5296 §5.6).
5. Block data update on, so the two bytes of a sample stay together.
   Auto-increment stays on: a FIFO read runs over several registers and
   wraps from the last output register to the first (AN5296 §4.7.1).
6. Set DEVICE_CONF in CTRL9_XL, which the datasheet asks for in I2C mode.
7. Enable the timestamp counter and reset it to zero (AN5296 §6). Read
   INTERNAL_FREQ_FINE once.
8. Set up the FIFO: bypass mode (which empties it), the watermark, each
   sensor batched at its own data rate, the temperature and timestamp
   batch rates, then continuous mode, where a full FIFO overwrites its
   oldest word (AN5296 §7.6.3).
9. Arm the interrupt event, then route the FIFO threshold to INT2.
10. Set the full scales, then turn the accelerometer on, then the
    gyroscope. Turning the accelerometer on while the gyroscope runs
    needs a special procedure in AN5296 §3 that this driver never uses.
11. Read the timestamp counter to work out when each sensor has settled:
    35 ms after turn-on for the accelerometer (datasheet, Table 4) and up
    to 70 ms for the gyroscope (AN5296, Table 45 note).
12. If the FIFO watermark flag is already set, drain now. The INT2 line is
    a level, but only rising edges reach the driver, so an edge that came
    before the driver looked would not come again.

A transfer that fails ends the sequence with its `errno`. Nothing is left
half-way that the next bring-up cannot repair.

### Reconfiguration

Both sensors off, drain what is in the FIFO (it belongs to the old
set-up), then steps 8 and 10 to 12 with the new values. The timestamp
counter does not count while both sensors are off and is not reset, so
sensor time continues across the change. There is no reboot or reset.

### Shutdown

Best effort: INT2 off, both sensors off, FIFO bypass, interrupt event
disarmed. Every step is tried even if an earlier one fails, and the first
error is returned.

### Re-init

The bring-up again with the set-up the chip had, for a chip that lost its
configuration or stopped answering. The core can check for a lost
configuration by reading back the control registers it wrote (two reads).

### Self-test

The chip can move its sensing element by a known amount (AN5296 §9). For
each sensor the core:

1. takes the FIFO out of use (bypass, nothing batched): AN5296 §7.4 does
   not allow a batch rate above the data rate, and the accelerometer test
   runs at 52 Hz;
2. sets the registers of the application note's flow chart for that
   sensor and turns it on (accelerometer 52 Hz, +-4 g; gyroscope 208 Hz,
   +-2000 dps);
3. waits, discards one sample, and sums five with self-test off;
4. turns the positive self-test on, waits, discards one sample, and sums
   five again;
5. compares the change per axis with the limits of datasheet Table 3
   (accelerometer 40 to 1700 mg; gyroscope 150 to 700 dps at +-2000 dps).

The chip must be held still. Afterwards the core resets the chip and runs
the whole bring-up again. The result for each sensor is pass, fail or
error, with the change per axis in micro-g or milli-degrees per second.

## Tests

`make check` builds the tests with the host compiler and runs them. The
core tests run every sequence against the simulated sensor: the exact
register writes, no rule violation, a failed transfer at every point of
every sequence, a power loss, every allowed data rate and full scale, and
the self-test inside, outside and at the edge of its limits.
