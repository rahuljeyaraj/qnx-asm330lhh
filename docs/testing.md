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
`-b sim` uses, the driver's options, the state machine, recovery
from every fault the simulated chip can make, and the sensor service
plug-in's pairing of records into samples and its unit conversions.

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

### Faults and recovery

With the driver started as above and two readers running as the normal
user, `imu-cat -n 100000` and `imu-cat -b -n 100000`, write each fault
to the control file and wait until the driver has read it. "Log" is
what the driver writes to its standard error and the system log.

| Fault | Pass |
|---|---|
| `echo "0 mute 3000" > ctl` | log: `RUN -> RECOVERY: no answer …`, one `no answer … yet` line, then `RECOVERY -> RUN: sensor set up again`; `imu-cat -s`: `recoveries` one more |
| `echo "500 power" > ctl` | log: `RUN -> REINIT: the sensor lost its set-up`, then `REINIT -> RUN`, or `RUN -> RECOVERY` then `RECOVERY -> RUN`; `chip_resets` or `recoveries` one more |
| `echo "0 stuck 5000" > ctl` | log: `RUN -> POLL: interrupt lost …`, then `POLL -> RUN: interrupts again`; `int_missed` 3 more, `polls` grows |
| `echo "0 nack 2" > ctl` | no change of state |
| `echo "0 nack 3" > ctl` | `RUN -> RECOVERY`, then `RECOVERY -> RUN` |
| `echo "0 parity" > ctl` | no change of state; `bad_words` one more |
| `echo "0 freeze 2000" > ctl` | no change of state; the readers wait and go on |
| after all of them, SIGTERM to the driver | both readers' summaries: seq gaps 0, times not increasing 0, and `LOST` once per `RECOVERY` or `REINIT`; the first record after each carries `LOST`, `SETTLING` and `RESTART`. The driver's fd count in `pidin fds` is the same as at the start. Log: `sensor powered down`; exit status 0; `/dev/imu0` is gone |

### Killed, and run under plms

| Check | Pass |
|---|---|
| `kill -KILL <pid>` with one reader blocked in `read()` | the reader: `read: No such process`; `/dev/imu0` is gone |
| the driver under plms with [config/plms.conf.example](../config/plms.conf.example) (`-b sim` added to `args`), started as root with `plms -s imu <file>` | `plms -d <file>` exits with status 0; `pidin` shows the driver running as the `-U` user |
| under plms, `kill -SEGV <pid>` twice while the normal user runs `imu-cat -n 30` in a loop | a new pid after each kill; each kill fails one `imu-cat` (`No such file or directory`), the next ones read 30 records again |
| stop plms, then the driver by its pid | `/dev/imu0` is gone; nothing in `/var/dumps` |

### The sensor service plug-in

These checks need `libimu_external_sensor.so`, a sensor service unit as
in [config/sensor.conf.example](../config/sensor.conf.example) with the
library in a directory the service's user can read, and a small client
of the sensor service that opens unit 1, prints the buffers it receives
and the status events, and checks that buffer times increase. QNX 8.0
runs one sensor service per system, so stop the running one by its pid
and start the test service as root, for example
`sensor -U <sensor uid>:<sensor gid> -r <dir> -c <file>`; afterwards
stop it and start the system's own service again with its usual command
line. Start the driver with `-b sim -c ./ctl` first.

| Check | Pass |
|---|---|
| the test service starts | `/dev/sensor/sensor1` exists; the log has `imu: reading /dev/imu0, 8 samples per buffer` |
| the client reads for a few seconds | every buffer has format `SENSOR_FORMAT_IMU` (24), 8 entries of `sizeof(sensor_imu_format_t)`, flags `0x80c` (acceleration, rate of turn, temperature); acceleration (0, 0, 9807) mm/s², rate of turn (0, 0, 0), temperature 25; buffer times increase |
| `echo "0 motion 0 0 -1000000 0 0 90000" > ctl`, then the client again | acceleration (0, 0, -9807), rate of turn about (0, 0, 1.5708) rad/s |
| SIGTERM to the driver while the client reads, then start the driver again | buffers stop; the log has `imu: lost /dev/imu0 (…); opening it again`, then `imu: reading /dev/imu0 again`; the client gets `SENSOR_STATUS_STREAMING_GAP` and buffers again, acceleration (0, 0, 9807), times still increasing |
| stop the test service and the driver, start the system's service | `/dev/imu0` is gone; the system's service runs with its usual command line and its `/dev/sensor` entries are back |

With the sensor wired, the same checks run with the driver started
without `-b` and `-c`, and without the motion row. The board lies flat,
chip side up. The acceleration is then about (0, 0, 9807) mm/s², the
rate of turn near (0, 0, 0) and the temperature near room temperature,
in place of the simulated sensor's values.

## The Pi before the sensor is wired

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
| as root: `imu-asm330lhh -U <uid>:<gid>,<i2c gid>,<gpio gid>` | log: `INIT -> RECOVERY: no answer at 0x6b on /dev/i2c1 (Input/output error); trying again every second`; `/dev/imu0` exists, `imu-cat -s` shows state `RECOVERY`, and a reader blocks. SIGTERM: exit status 0, `/dev/imu0` gone, GPIO22 an input with its pull-down again |

`gpio` makes rising edges on GPIO22 without the chip: with nothing
connected, the pin's level follows its pull resistor, so the tool arms
rising-edge events and changes the pull from down to up and back ten
times. It fails if something drives the pin. Afterwards the pin has its
old function and the pull-down again.

`burst` reads from the FIFO output registers; a full FIFO is 512 words
of 7 bytes, inside the 4096 bytes the QNX I2C framework takes in one
transfer.

## The Pi with the sensor wired

These checks ran on an ASM330LHH on the STEVAL-MKI193V1 adapter, wired
as in [hardware-setup.md](hardware-setup.md), with the Pi powered up
again. Copy `imu-check`, `imu-asm330lhh` and `imu-cat` to the Pi.

### The chip, with imu-check

| Command | Pass |
|---|---|
| `imu-check probe` | `pass: WHO_AM_I at 0x6b on /dev/i2c1: 0x6b, want 0x6b` |
| `imu-check write 0x12 0x05` (SW_RESET, both sensors off), then `imu-check dump` | the read-back is `0x04`; PIN_CTRL `3f`, WHO_AM_I `6b`, CTRL3_C `04`, CTRL9_XL `e0` (or `e2` if DEVICE_CONF was set before: the reset keeps that bit), the other control registers `00`, TIMESTAMP0 to TIMESTAMP3 `00` |
| `imu-check write 0x12 0x84` (BOOT, both sensors off), then `imu-check read 0x12` | `04`: BOOT has cleared itself |

Do not run `gpio` with the sensor wired: the chip drives INT2, so the
pin no longer follows its pull and the check fails.

### The driver on the chip

Start the driver as root with `-U` as above, without `-b`, and note its
pid. Run `imu-cat` as the normal user unless the table says root.

| Check | Pass |
|---|---|
| `imu-cat -i` | `backend i2c, /dev/i2c1 at 0x6b`, `INT2 GPIO22`, `WHO_AM_I 0x6b` |
| `imu-cat -n 200`, the board lying flat, chip side up | accelerometer about (0, 0, +1) g, gyroscope near 0 dps, temperature near room temperature; summary: seq gaps 0, times not increasing 0, LOST 0 |
| the same with the board on one long edge, then on one short edge | the 1 g moves to X, then to Y; the other two axes near 0 |
| `imu-cat -n 100000 > /dev/null`, the board left alone | summary: seq gaps 0, times not increasing 0, LOST 0; `imu-cat -s`: state `RUN`, `i2c_errors 0`, `polls 0` |
| `imu-cat -t`, and again a minute later | the sensor time and `CLOCK_MONOTONIC` move on by the same amount, to within the 0.15 % step of INTERNAL_FREQ_FINE |
| as root: `imu-cat -C 104,4,500,30` while an `imu-cat -n 400` reads | `set-up changed`; the reader's first records after it carry `CONFIG` and `SETTLING`: the first temperature record, the first accelerometer records and the first gyroscope records, whose values swing; the records after them are steady again |
| `imu-cat -C 104,4,500,30` as the normal user | `SET_CONFIG: Operation not permitted` |
| as root: `imu-cat -S` while an `imu-cat -n 1000` reads | both sensors `pass`, exit status 0; the reader: seq gaps 0, times not increasing 0, `LOST` once, on the first record after the self-test |
| SIGTERM to the driver | log: `sensor powered down`; exit status 0; `/dev/imu0` is gone; GPIO22 an input with its pull-down again |

### With a security policy

The first checks need one rule, compiled on the build machine with
`secpolcompile -o policy.bin policy.txt`:

```
mount_point 1000:1001 { u::rw g::r u:99:rw } /dev/imu0;
```

On the Pi, as root, link the compiled policy before the driver starts,
with `ln -sPf <dir>/policy.bin /proc/boot/secpol.bin`. Keep the `-P`. It
makes a link in memory, which `rm /proc/boot/secpol.bin` takes away
again. Nothing is pushed.

| Check | Pass |
|---|---|
| `getfacl /dev/imu0` | owner 1000 and group 1001, by number or by name; `user::rw-`, `user:99:rw-`, `group::r--`, `other::---`; log: `/dev/imu0 mode 0660` |
| `on -u 99:99 imu-cat -C 104,4,500,30` | `set-up changed` |
| `on -u 98:98 imu-cat -n 1` | `/dev/imu0: Permission denied` |

The other checks need a policy in force, with the types that
[usage.md](usage.md#running-with-a-security-policy) describes. Run
`imu-cat` as root.

| Check | Pass |
|---|---|
| `on -T <type> -u <uid>:<gid>,<i2c gid>,<gpio gid> ./imu-asm330lhh` | log: `security policy: changed type after start-up`; `pidin -f an_U` shows the derived type and the user; `imu-cat -n 20` reads, `imu-cat -S` passes; SIGTERM: exit status 0 |
| `on -T <type> ./imu-asm330lhh -U <uid>:<gid>,<i2c gid>,<gpio gid>` | the same log line and derived type; `imu-cat -n 20` reads; SIGTERM: exit status 0 |
| a type from which the policy derives none with the name `run` | the driver runs with the type it was started with |
| a type without the `allow_attach` rule | `attach /dev/imu0: Permission denied (the security policy has no allow_attach rule for it)`; exit status 1; no `/dev/imu0` |
| a type without the `pathspace` ability | `attach /dev/imu0: Operation not permitted (start as root, or with a security policy's type that has the pathspace ability)`; exit status 1; no `/dev/imu0` |

### Faults on the chip

With the driver running and an `imu-cat` reading as above:

| Fault | Pass |
|---|---|
| pull the 3.3 V wire from the rail | log: `RUN -> REINIT: the sensor lost its set-up`, then `REINIT -> RECOVERY: setting the sensor up failed (Input/output error); trying again every second`; `imu-cat -s`: state `RECOVERY` |
| push it back | log: `RECOVERY -> RUN: sensor set up again`; the reader's first record after it carries `LOST` and `RESTART`, the next ones `SETTLING` |
| pull the wire from header pin 15 (INT2) | log: `RUN -> POLL: interrupt lost (3 ticks with data and no interrupt)`; records keep coming, seq gaps 0, no `LOST` |
| push it back | log: `POLL -> RUN: interrupts again`; `int_pulses` grows again and `polls` stays |
