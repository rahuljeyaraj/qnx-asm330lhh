<!--
SPDX-FileCopyrightText: 2026 Rahul Jeyaraj
SPDX-License-Identifier: Apache-2.0
-->

# Contributing to qnx-asm330lhh

Thank you for helping. This file covers how code is written, how commits
look, and how changes get merged. Please read it before opening a pull
request.

## Issues

- **Bugs:** open an issue with the bug form. It asks for the driver
  version, SDP version, BSP build, board, sensor board, the driver
  command line, the steps to reproduce and the `slog2info` output.
- **Features and larger design changes:** open an issue first, so the
  design can be discussed before code is written.
- **Security problems:** never in a public issue. See
  [SECURITY.md](SECURITY.md).
- **Problems in QNX, the BSP, the I2C driver or `rpi_gpio`:** report
  them to QNX through their own channels. An issue
  here may describe our workaround and link to that report.
- A bug in released code gets an issue before the fix, so users can find
  it and the changelog can link it.

## What may go in the repository

- **Nothing from the QNX SDP.** No QNX headers, libraries, or code copied
  from samples installed with the SDP. Source files only `#include` QNX
  headers. The SDP licence does not allow giving those files to others.
  The same goes for `sys/rpi_gpio.h` from QNX's `rpi-gpio` project: the
  build takes its directory from `RPI_GPIO_INC`.
- **Code you wrote, or code under a licence compatible with Apache-2.0.**
  Ported code keeps every upstream copyright line and states that it was
  changed (see "Licence headers" below).
- **ST's register driver** (`asm330lhh-pid`, BSD-3-Clause) is kept
  unchanged in its own directory, with its licence. Fixes to it go to ST
  upstream.
- **No code copied or paraphrased from GPL drivers** (such as the Linux
  `st_lsm6dsx` driver) or from vendor code that is not open source.
- **Use the ASM330LHH datasheet and ST's application note as the
  reference and cite the section or register.** State facts in your own
  words: do not copy text, tables or figures from vendor documents, and
  do not add the documents themselves.

## Code style

C code follows FreeBSD [style(9)](https://man.freebsd.org/cgi/man.cgi?query=style&sektion=9).
[.clang-format](.clang-format) is taken from `freebsd-src`, and CI checks
it with clang-format 18.1.8. Use exactly that release: others within
18.1, such as the one Ubuntu 24.04 packages, format some code
differently.

```sh
pip install clang-format==18.1.8
clang-format -i path/to/file.c
```

The points that matter most:

- Tabs 8 wide, 80 columns. Return type on its own line. Function opening
  brace on its own line. `return (x);`.
- `/* */` comments only.
- `snake_case` names. Non-static symbols in the driver start with
  `imu_`, those of the simulated sensor with `sim_` and those of the
  test harness with `t_`; everything else is `static`. Macros and enum
  values are `UPPER_CASE`.
- Register names and fields come from ST's `asm330lhh_reg.h`. No magic
  numbers in code. The simulated sensor in `sim/` is the exception: it
  takes its own names from the datasheet and includes no driver or ST
  header, so that it cannot share a misreading with the driver.
- Functions return `0` or a positive `errno` value.
- Error paths use `goto` to labels named for what they undo, such as
  `out_close_i2c`.
- Compare pointers with `NULL` and integers with `0` explicitly.
- Use `bool` and the fixed-width integer types. No typedefs for structs.
- No commented-out code and no `#if 0`.
- Code builds with `-Wall -Wextra -Werror`.

Formatting-only changes go in their own commit, and that commit is added
to [.git-blame-ignore-revs](.git-blame-ignore-revs).

## Comments

Comments describe the code as it is now. History belongs in commit
messages.

- Explain **why**, not what the next line does.
- Each non-static function and each major routine gets a comment above
  it: what it does, who calls it (start-up, the interrupt thread, or a
  client's `read()` or `devctl()`), which lock it expects, and what it
  returns.
- Datasheet references name the document and the section or register,
  so a reader can check them.
- Workarounds cite the bug or erratum ID and the issue tracking it.
- Every `TODO(#n)` names an open issue.
- Full sentences in plain English. No names or dates in comments.
- No Doxygen.

## Licence headers

Every file starts with an SPDX header:

```c
/*
 * SPDX-FileCopyrightText: 2026 Your Name
 * SPDX-License-Identifier: Apache-2.0
 */
```

Files that cannot hold a comment are listed in [REUSE.toml](REUSE.toml).
Check with `reuse lint` before you push.

Ported files keep every upstream copyright line, add yours, and say where
the code came from:

```c
/*
 * SPDX-FileCopyrightText: <year> <upstream copyright holder>
 * SPDX-FileCopyrightText: 2026 Your Name
 * SPDX-License-Identifier: Apache-2.0
 *
 * Ported from <project> <path> (commit <sha>).
 * Changed for QNX; see git history for details.
 */
```

Ported code arrives in two commits: first the upstream files unchanged
(`import: add <project> <file> at <sha>`, with the origin, licence, URL
and commit in the body), then the port. The second diff shows exactly
what changed.

Imported files that are used unchanged, such as ST's register driver,
keep their own header. Their copyright and licence are recorded in
[REUSE.toml](REUSE.toml) and [NOTICE](NOTICE).

## Commits

Commit messages use the `area: summary` form used by FreeBSD, Linux and
Zephyr:

```
asm330lhh: drain the FIFO when the interrupt is already high at start

The FIFO threshold line stays high while the FIFO holds more than the
watermark, and rpi_gpio reports edges only. If the line was already
high when the driver started, no edge came and read() blocked forever.

Read the FIFO level once after set-up and drain it if it is above the
watermark (ASM330LHH datasheet, FIFO_STATUS1 and FIFO_STATUS2).

Tested on Raspberry Pi 4B + ST STEVAL-MKI193V1, SDP 8.0.x,
BSP build <n>: restarted the driver ten times with the sensor running;
read() returned samples every time.

Closes: #14
Assisted-by: Claude:claude-opus-5-5
Signed-off-by: Your Name <you@example.com>
```

- **Areas:** `asm330lhh` (sensor set-up and data), `resmgr` (the
  `/dev/imu` interface), `sensor` (the plug-in for QNX's sensor
  service), `i2c`, `gpio`, `build`, `docs`, `ci`, `tests`, `tools`,
  `import`.
- **Subject:** imperative mood, 72 characters or fewer, no full stop.
- **Body:** wrapped at 72 columns. It says what was wrong, why this is
  the fix, and how it was tested: on hardware (board, SDP version, BSP
  build, sensor board), build only, or host tests.
- **One logical change per commit, and every commit builds.** Squash
  `fixup!` and work-in-progress commits before opening the pull request.
- **Trailers, in this order:**
  1. `Fixes: <12-char sha> ("subject")` when fixing an earlier commit
  2. `Closes: #n` or `Link: <url>`
  3. `Assisted-by:` when an AI tool helped
  4. `Signed-off-by:`

### Developer Certificate of Origin

Every commit is signed off under the
[Developer Certificate of Origin 1.1](https://developercertificate.org/).
The sign-off states that you have the right to submit the change under
the project's licence. Add it with `git commit -s`, or for a whole
branch:

```sh
git rebase --signoff main
```

The `Signed-off-by:` name and email must match the commit author. CI
rejects commits without it.

### AI assistance

AI coding tools may be used. A commit they helped with carries an
`Assisted-by:` trailer naming the tool and model, in the form
`AGENT:MODEL`, for example `Assisted-by: Claude:claude-opus-5-5`. This
follows the
[Linux kernel](https://docs.kernel.org/next/process/coding-assistants.html)
and [Zephyr](https://docs.zephyrproject.org/latest/contribute/guidelines.html)
conventions. Ordinary tools such as compilers, git and editors are not
listed. `Co-authored-by:` is not used for AI tools.

An AI tool adds a `Signed-off-by:` only on the instruction of the person
it names. Only a person can certify the DCO, and the person named makes
that statement for the change, whoever or whatever typed it. The
maintainer's own AI-assisted commits follow the same rule.

## Branches and pull requests

- `main` always builds and passes CI. It is never force-pushed and its
  history is linear.
- Work on a short-lived topic branch with one topic, such as
  `fix/fifo-start`, `feat/self-test` or `docs/wiring`.
- Every change goes through a pull request, the maintainer's included.
  CI must pass before merging.
- Rebase on `main` to pick up new changes; do not merge `main` into your
  branch.
- Pull requests are merged with "Rebase and merge", so each commit lands
  on `main` as written. Keep commits clean before review.
- Fill in the pull request template: what and why, how it was tested,
  and the checklist.
- User-visible changes get an entry under `Unreleased` in
  [CHANGELOG.md](CHANGELOG.md).

## Continuous integration

CI runs on every pull request and every push to `main`:

| Check | What it does |
|---|---|
| format | clang-format 18.1.8 `--dry-run --Werror` on changed C files, or on all of them when `.clang-format` or the clang-format release changes |
| licence | `reuse lint` |
| commits | subject format, body present, `Signed-off-by:` present, no `fixup!` or `WIP` |
| host-tests | `make -C tests check` with gcc and the address and undefined-behaviour sanitizers |
| spelling | `codespell` |

CI cannot build the driver, because the QNX SDP is not available on
public CI runners. The maintainer builds with `qcc` and runs the
hardware tests before every release, and the release notes say what was
tested.
