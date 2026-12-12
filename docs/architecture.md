<!--
SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
SPDX-License-Identifier: Apache-2.0
-->

# Architecture

How the driver is put together, and what it does to the sensor. It cites
the ASM330LHH datasheet ("datasheet") and ST's application note AN5296
("AN5296") by section or register, so the facts can be checked; it does
not copy from them.

## Layers

The sensor code is portable C99. Only a thin outer layer knows about QNX,
so the rest runs on the build machine against a simulated sensor.

![The layers of imu-asm330lhh. Programs and QNX's sensor service, through a
plug-in, open and read /dev/imu0. The resource manager answers them from the
record ring, which the chip thread fills. The chip thread works with a state
machine that recovers from faults, and reaches the sensor through ST's register
driver, which is unchanged. The QNX platform layer reaches the ASM330LHH
through messages to i2c-bcm2711 and rpi_gpio, and gets pulses from rpi_gpio. In
tests, a simulated sensor takes its place.](architecture.svg)

| Layer | File | What is in it |
|---|---|---|
| Resource manager | `src/imu_resmgr.c` | the OCBs, blocked reads, `select()`, `devctl()` and the command slot for the chip thread |
| Process | `src/imu_main.c` | options, attach, privilege drop, threads and signals |
| | `src/imu_opts.c` | option checks |
| Record ring | `src/imu_ring.c` | the records, with one position per reader |
| Chip thread | `src/imu_chip.c` | what the thread does with each event (start, drain, check, recover), the counters and the state log lines |
| | `src/imu_core.c` | bring-up, reconfiguration, shutdown, self-test and FIFO drain |
| | `src/imu_fifo.c` | FIFO word decoder: tags, time slots, timestamps and units |
| | `src/imu_part.c` | the part's rates, full scales and unit conversions |
| State machine | `src/imu_state.c` | the states, events and actions |
| ST's register driver | `st/asm330lhh_reg.c` | kept as ST publishes it |
| | `src/imu_st.c` | adapter that lets ST's driver use our bus operations |
| QNX platform layer | `src/imu_qnx.c` | I2C, `rpi_gpio`, timers and the event channel |
| Simulated sensor | `src/imu_simdev.c`, `sim/` | used by the tests and by `-b sim` |

Of these, `imu_resmgr.c`, `imu_main.c` and `imu_qnx.c` include QNX headers.

- **`struct imu_bus_ops`** (`src/imu_bus.h`) is the only way the sensor
  code reaches the chip: read and write bytes from a register, sleep, and
  read a monotonic clock. The tests give it the simulated sensor, whose
  clock is virtual; the driver gives it the I2C device or, with
  `-b sim`, the same simulated sensor.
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
- **The sensor service plug-in** (`plugin/`) is a client of `/dev/imu0`,
  not part of the driver: QNX's sensor service loads it, and it reads
  records like any application, so the sensor keeps one bus owner.
  `plugin/imu_sf_pack.c` pairs the accelerometer and gyroscope records
  of each time slot and converts the units; it is portable and tested on
  the host. `plugin/imu_sf.c` holds the functions the service calls.

## The core

`src/imu_core.c` runs the sequences below. One thread owns it: it is not
thread-safe, and every call blocks for as long as the chip needs, up to
about a tenth of a second.

The code around it passes three hooks:

- **interrupt hook**: arms the interrupt event for the INT2 pin. The core
  calls it before it tells the chip to drive INT2, so no edge can be
  missed.
- **drain hook**: drains the FIFO (normally by calling the core's own
  drain, below). The core calls it where the words already in the FIFO
  must not be lost.
- **records hook**: takes the records the drain decodes. This is where
  the code around the core takes the ring lock and appends them.

Each time the sensors come on, the core tells the FIFO decoder what it
needs: the full scales, the time from one sample to the next, the
correction INTERNAL_FREQ_FINE, the timestamp counter values when the
sensors came on and after which each one has settled, the time on the
host clock, whether the counter was reset, and the flags the first record
must carry.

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

## The FIFO path

### Drain

The FIFO holds 512 words of seven bytes: a tag byte and six data bytes
(AN5296 §7). The drain reads FIFO_STATUS1 and FIFO_STATUS2 together for
the number of unread words and the flags, then reads up to the burst size
(32 words unless set otherwise) in one transfer: a read of the output
registers wraps from the last one back to the first, so many words come
in one read (AN5296 §4.7.1). The limit keeps other devices on the bus
from waiting long.

The FIFO threshold on INT2 is a level, and only its rising edges reach
the driver. If the driver stopped reading while the line was still high,
no edge would come again. So a drain goes on until a status read shows
the watermark flag clear and every word that status counted has been
read. While the sensors run it does at most four bursts and then asks to
be called again, so a fast stream cannot hold the chip thread. With the
sensors off (inside a reconfiguration or the self-test) it reads the FIFO
empty.

An overrun (FIFO_OVR_LATCHED or FIFO_OVR_IA, AN5296 §7.2.8) is counted,
and the next record gets `IMU_REC_LOST`.

### Words to records

`src/imu_fifo.c` decodes each word on its own; it does no I/O.

- The tag's number of 1 bits must be even (AN5296 §7.2.9); a word that
  fails, or that names a sensor the driver does not batch, is dropped and
  counted.
- TAG_CNT, two bits in the tag, steps once per time slot: once per batch
  event of the main sensors (AN5296 §7.4). All words of one slot share a
  sample time.
- A timestamp word gives the 32-bit counter for its slot (AN5296 Table
  44). The decoder extends it to 64 bits across the wrap and converts it
  to nanoseconds with the INTERNAL_FREQ_FINE correction (AN5296 §6).
- A slot without a timestamp word (with one every 8 or 32 slots) is
  timed from the last one, one sample period per slot, and its records get
  `IMU_REC_T_EST`. One sample period is six counter ticks per unit of the
  ODR coefficient (AN5296 §6).
- The documents do not say whether the timestamp word comes before or
  after the data words of its slot. On the ASM330LHH it comes first,
  then temperature, gyroscope and accelerometer. The decoder does not
  depend on that: a data word whose slot time is not known yet is held
  until the timestamp word of its slot or the next slot arrives; the
  drain hands on what is still held when it has read every word the
  status counted.
- After an overrun an unknown number of slots is missing. Words before
  the next timestamp word are held and timed back from it.
- The values: accelerometer in micro-g, gyroscope in milli-degrees per
  second, temperature in milli-degrees Celsius, using the sensitivities
  of datasheet Table 3 and the temperature scale of Table 4. The record
  also keeps the raw chip output.
- Samples taken within 35 ms (accelerometer) or 70 ms (gyroscope) of
  turn-on get `IMU_REC_SETTLING`. So do temperature records within the
  accelerometer's 35 ms: on the ASM330LHH the first temperature word
  after turn-on reads a few degrees low.
- Time only goes up for each kind of record. A bring-up resets the
  counter, so the decoder moves its time base: the sensors came on at the
  last record's time plus the host time that has passed. A
  reconfiguration does not reset the counter, and time just goes on.

### The ring

`src/imu_ring.c` keeps the newest records, a power of two of them. The
chip thread appends; each reader (an open file descriptor) has its own
position and starts at the newest record. A reader that falls more than a
ring behind loses only its own oldest records: it moves on to the oldest
record still there, and that record carries `IMU_REC_LOST` in its copy.
The ring has no lock of its own; the caller holds one around each call.

## Threads and the resource manager

The driver runs three threads. Only the chip thread talks to the sensor,
and only the resource manager thread talks to the clients, so a client's
call never waits for the I2C bus.

| Thread | Owns | Waits in |
|---|---|---|
| chip (`imu-chip`, `-P`) | the bus, INT2, the core, the state machine, the timers | `imu_qnx_wait()` on a private channel: INT2 edges, the tick, the poll timer, the simulator's tick, and requests from the other threads |
| resource manager (the main thread) | the clients: OCBs, blocked reads, `select()` requests, `devctl()` replies | `dispatch_block()` |
| signal (`imu-signal`) | | `sigwaitinfo()` for SIGTERM, SIGINT, SIGHUP |

The path from the sensor to a client:

```
INT2 rises (FIFO at the watermark)
  -> rpi_gpio pulse (or the simulator's edge) -> chip thread
  -> FIFO drain -> records -> ring (lock held only to append)
  -> data pulse to the resource manager's channel
  -> each blocked read() that now has records gets MsgReply();
     armed select() and ionotify() requests fire
```

The two threads share one lock, around the ring, the published info and
counters and the command slot. Nothing waits for I/O or messages while
holding it.

- **Reads.** Each `open()` gets an OCB with its own ring position. A
  read with records waiting is answered at once; one without is kept by
  its receive ID and answered on the next data pulse. A kept read is
  answered with `EINTR` when its client is unblocked by a signal or a
  timeout, `EBADF` when the client closes the descriptor, and `ENODEV`
  when the driver stops.
- **Commands.** `SET_CONFIG`, `SELFTEST` and `TIME_SYNC` need the sensor.
  The resource manager thread puts the command in a slot, sends the chip
  thread an event and leaves the client blocked. The chip thread runs
  it, stores the result and sends a pulse back; the resource manager
  thread replies. One command at a time: another gets `EBUSY`. If the
  client gives up meanwhile, it gets `EINTR` and the result is dropped.
- **Pulses.** Any client can send a pulse on its connection, so the stop
  pulse counts only when it comes from the driver's own process. A data
  or command pulse from a client only makes the driver look at the ring
  or the slot.
- **Start-up.** The driver opens its backend and attaches the path,
  gives up the privileges that took, then starts the chip thread, which
  brings the sensor up. With a security policy in force it gives them up
  by changing type with `secpol_transition_type()`, and otherwise by
  dropping from root to the user given with `-U`. The backend is opened
  first, so that the second type needs no abilities for it. The path
  exists before the sensor runs: readers block until there is data. A
  sensor that does not answer is tried again every second (RECOVERY,
  below).
- **Shutdown.** A signal makes the signal thread send the chip thread a
  stop event; the chip thread shuts the sensor down and stops the
  resource manager, which answers every waiting client with `ENODEV` and
  detaches the path.

With `-b sim` the chip thread's bus operations go to the simulated
sensor (`src/imu_simdev.c`). Its clock follows the system clock, a
timer moves it every few milliseconds, and each rising edge of its INT2
becomes the same INT event that an rpi_gpio pulse is: everything from
the drain on is the same code as with the real sensor.

## States and recovery

The driver finds the faults below by itself and gets back to reading
without help. `src/imu_state.c` makes the decisions: given the state
and an event, it returns the next state and a set of actions. It does
no I/O. `src/imu_chip.c` carries the actions out on the chip thread with
the core's sequences, keeps the counters of `DCMD_IMU_GET_STATS` and
logs each change of state once. Both are portable, so the host tests run
them against the simulated sensor.

| State | What the driver does | Leaves it when |
|---|---|---|
| `INIT` | not reading: before the first start, and after a stop | the start works: `RUN` (`POLL` without INT2). The sensor does not answer: `RECOVERY`. Not an ASM330LHH, or a set-up it refuses: the driver stops |
| `RUN` | each INT2 edge starts a drain; each tick checks the set-up | 3 failed transfers in a row: `RECOVERY`. The set-up was lost: `REINIT`. 3 ticks in a row with data waiting and no INT2 edge: `POLL` |
| `POLL` | a timer starts the drains | an INT2 edge: `RUN`. 3 failed transfers in a row: `RECOVERY`. The set-up was lost: `REINIT` |
| `REINIT` | the bring-up again with the same set-up | it works: `RUN`. It fails: `RECOVERY` |
| `RECOVERY` | the bring-up again, at once and then on every tick | it works: `RUN` |

After a bring-up from REINIT or RECOVERY the next record carries
`IMU_REC_LOST` and `IMU_REC_RESTART`, and its time follows on from the
last record before the fault.

The events are the results of what the chip thread does: a start, a
FIFO read, an INT2 edge, the tick (every second), a check of the
set-up, a read of the watermark flag, and a bring-up from REINIT or
RECOVERY. An action that talks to the sensor ends in an event of its
own, which the state machine takes next; one event leads to at most
one such action.

| Fault | How the driver sees it | What it does |
|---|---|---|
| No answer on the bus | a transfer fails (`EIO`) | counts `i2c_errors`; a failed FIFO read marks the next record `IMU_REC_LOST` and reads again at once, because INT2 stays high and no new edge would come; 3 failures in a row: `RECOVERY` |
| The sensor lost its set-up (reset, brown-out) | on each tick: CTRL1_XL to CTRL3_C and INT2_CTRL do not hold what the driver wrote (two reads) | `REINIT`, counts `chip_resets` |
| A command left the sensors off | a set-up change or self-test failed part-way | `REINIT` |
| Interrupt lost (wiring, a missed edge) | on a tick: FIFO_WTM_IA set and no INT2 edge since the tick before | drains and counts `int_missed`; 3 ticks in a row: `POLL` |
| FIFO overrun | FIFO_OVR_LATCHED or FIFO_OVR_IA (AN5296 §7.2.8) | counts `overruns`; the next record gets `IMU_REC_LOST`; the FIFO keeps going in continuous mode |
| Bad FIFO word | the tag fails its parity check or names a sensor not batched | dropped, counts `bad_words` |
| Slow reader | it falls more than the ring behind | it moves on to the oldest record kept, flagged `IMU_REC_LOST` for that reader only |

Some details:

- A set-up check that fails is tried again at once, so a sensor that has
  gone is found within one tick. A watermark flag set with an INT2 edge
  since the last tick is drained but not counted as missed: its edge may
  be waiting behind the tick.
- Entering RECOVERY from RUN or POLL tries the bring-up at once. The
  chip does not answer for up to 10 ms while it boots (AN5296 §3), and
  the bring-up waits up to 50 ms for it, so a short power loss seen by a
  failed FIFO read is over at once, as it is when the tick finds it.
- In POLL the timer period is the time the FIFO takes to fill with one
  and a half watermarks (at most 504 of its 512 words), but at least
  10 ms. A drain every half watermark would keep the FIFO below the
  watermark, INT2 would never rise again, and POLL would never end. A
  set-up change while polling sets the period again.
- Without an INT2 line (`-g none`) the driver always polls and ignores
  INT2 edges.
- Log lines name the change and the reason, for example
  `RUN -> RECOVERY: no answer at 0x6b on /dev/i2c1 (3 failed transfers in a row)`.
  A sensor that stays away logs one more line on the first failed try and
  then nothing until it is back. Bus errors and state lines are each
  limited to five a second.
- Each new bring-up publishes the info of `DCMD_IMU_GET_INFO` again.

## Tests

`make check` builds the tests with the host compiler and runs them. The
core tests run every sequence against the simulated sensor: the exact
register writes, no rule violation, a failed transfer at every point of
every sequence, a power loss, every allowed data rate and full scale, and
the self-test inside, outside and at the edge of its limits.

The FIFO tests decode hand-made words: the tag and timestamp examples of
AN5296, both orders of the words in a slot, bad words, the counter wrap,
INTERNAL_FREQ_FINE, timestamp decimation, settling, overruns and the time
base across a re-init. The ring tests run several readers at different
speeds. End-to-end tests stream from the simulated sensor and drain on
each rising edge of INT2, with the timestamp word first and last in its
slot: every sample comes out once, on the simulator's slot times, and the
line is low after every drain. They also cover a stuck INT2 found by a
periodic check, burst sizes, an overrun, a re-init, a reconfiguration and
the self-test in the middle of a stream.

The simulated backend's tests run the core on it the way the chip thread
does, on a clock the test moves: the sim clock following the host's,
waits that count in full, INT events only while armed, scripts, control
lines and a self-test made to fail. The option tests try every option
with good and bad values; each bad one must be named in the message.

The state machine tests take every row of the tables above, and check
that no state and event lead to more than one action that talks to the
sensor. The recovery tests run `src/imu_chip.c` with the core on the
simulated sensor and inject its faults: a sensor off the bus and back,
a power loss (found by the tick and by a FIFO read), a stuck INT2 and
its return, NACKs below and at the limit, a bad word, frozen samples, a
drain held off until the FIFO overruns, a sensor missing at start, the
wrong part, a command that fails part-way, and polling without INT2.
After each, records come again with times that only go up, and the
counters and flags say what happened.

The plug-in's packer tests feed it records by hand: the unit
conversions at their rounding edges and at the largest values, the two
records of a slot in either order and split over two reads, a slot with
one record, LOST, RESTART and SETTLING records, and the wait for the
first temperature.
