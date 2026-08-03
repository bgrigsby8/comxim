# Module comxim

Viam module for **ComXim programmable motorized turntables** — the
MTxRUWSLPro / MTxRUBLPro line and other units speaking ComXim's "CT" ASCII
serial protocol — over USB serial.

Built for step-and-shoot 360° product photography: an orchestrator commands
discrete rotations and captures a frame between steps. The turntable's built-in
auto-shutter is deliberately unused; camera triggering stays in software (see
the `ptp` camera model in [`bgrigsby8/image-processing`](https://github.com/bgrigsby8/image-processing)).

## Models

This module provides the following model(s):

- [`brad-grigsby:comxim:turntable`](brad-grigsby_comxim_turntable.md) — a
  `rdk:component:motor` component driving one turntable over USB serial.
  Positions are in revolutions; `go_to`/`go_for` block until the table has
  physically stopped.

## Requirements

- Linux or macOS host running `viam-server`. No root needed.
- A ComXim turntable on USB. It enumerates through a CH340-style USB-serial
  bridge, usually as `/dev/ttyUSB0`.

### Serial port permissions (Linux)

The `viam-server` user needs read/write on the serial device. On Debian/Ubuntu
that means the `dialout` group:

```bash
sudo usermod -aG dialout $USER
# log out and back in, or: newgrp dialout
ls -l /dev/ttyUSB0     # should show `crw-rw---- root dialout`
```

If viam-server runs as a system service under its own user, add *that* user to
`dialout` instead. A permission problem shows up as `could not open
/dev/ttyUSB0: [Errno 13] Permission denied` in the module logs.

## Configuration

Add the module to your machine, then add a **motor** component with model
`brad-grigsby:comxim:turntable`. Every attribute is optional; the defaults are
the values verified on the bench.

```json
{
  "serial_path": "/dev/ttyUSB0",
  "baud_rate": 115200,
  "speed_grade": 5,
  "invert_direction": false,
  "command_timeout_s": 3.0,
  "motion_timeout_s": 120.0
}
```

See [the model doc](brad-grigsby_comxim_turntable.md) for the full attribute
reference and DoCommand payloads.

## Direction-sign calibration (do this once per unit)

The protocol documentation says direction `0` is clockwise and a positive
`OffsetAngle` is clockwise. Don't assume the two agree on your unit — if they
don't, `go_to` will drive the long way round or oscillate. One-time check:

1. Configure the component with defaults and clear the platter.
2. Run the smoke test, which reports the verdict directly:

   ```bash
   ./venv/bin/python scripts/smoke_test.py
   ```

   Or do it by hand from a client:

   ```python
   await turntable.reset_zero_position(0)          # CT+SETZERO();
   await turntable.go_for(0, 0.25)                 # 90 degrees at direction 0
   print(await turntable.get_position())
   ```

3. If the reported position is **negative**, set `"invert_direction": true` in
   the component config. If it's positive, leave it `false`.

`invert_direction` flips both the reported angle and the commanded direction
together, so afterwards positive revolutions always mean one consistent physical
direction.

## Running the bench scripts

The module claims the serial port exclusively (`exclusive=True`), because Linux
otherwise lets two processes open the same tty and silently steal bytes from
each other — which surfaces as `device reports readiness to read but returned no
data` and looks exactly like an unplug. **Stop viam-server before running
`smoke_test.py` or `calibrate_speed.py`:**

```bash
sudo systemctl stop viam-server
# ... run the script ...
sudo systemctl start viam-server
```

If a script can't open the port, `sudo lsof /dev/ttyUSB0` will name whatever is
holding it.

## Speed calibration (recommended, once per unit)

**A higher speed grade turns the table more slowly.** On the bench unit, grade
127 took 77 s/rev while grade 6 took 42 s/rev. The grade behaves like a step
period rather than a rate, and not a linear one — 21× the grade produced only
1.8× the period — so there's nothing to derive analytically.

The usable range is also narrower than documented: `CT+SETSPEED(0);` answers
`CR+ERR=81` (parameter out of range), so grades start at **1**, not 0.

The module therefore maps the motor API's `rpm` argument through a measured
lookup table (`_SPEED_CURVE` in `src/models/turntable.py`), which ships seeded
from only those two points. To fit your unit:

```bash
./venv/bin/python scripts/calibrate_speed.py
```

It times a revolution at a spread of grades, reports which grades the firmware
rejects, warns if the curve is non-monotonic, and prints a paste-ready
`_SPEED_CURVE` block. Budget about ten minutes of continuous rotation. It
checkpoints to `speed_calibration.json` after every grade and reconnects through
transient link failures, so a flaky cable doesn't cost you the whole run.

Until then, `rpm` is interpolated between two points and clamped outside them;
`speed_grade` and `extra={"speed_grade": n}` pass straight through to the
hardware and are unaffected either way.

## Sweeping

Sweep orchestration is intentionally *not* in this module — the loop that steps
the table also has to trigger the camera, and coupling those would drag camera
logic into a motor driver. [`scripts/sweep_example.py`](scripts/sweep_example.py)
shows the client-side pattern, with the capture call marked as a TODO:

```bash
export VIAM_API_KEY=... VIAM_API_KEY_ID=... VIAM_ADDRESS=my-machine.abc.viam.cloud
./venv/bin/python scripts/sweep_example.py --steps 24 --settle 0.4
```

Because `go_for` returns only after motion completes, the loop needs no sleeps
of its own; `--settle` exists purely to let the rig stop ringing before an
exposure.

## Known firmware quirks

These are all handled by the module. They're documented because they're
surprising if you go poking at the port with `screen` or `miniterm`.

- **The heartbeat can't be turned off.** On FW V2R05C02, `CT+HEARTBEAT(0);`
  answers `CR+ERR=51;`. The device emits `#` roughly once a second (and `###`
  in a heartbeat-loss state, which is harmless), *including inside responses* —
  `b'CR+ERR=51;CR+OK;##'` is a real capture. The tokenizer strips `#`
  unconditionally.
- **The degree sign is not UTF-8.** `CT+GETOFFSETANGLE();` answers
  `b'OffsetAngle= -146.55\xb0\xb0\r\n'`. Serial input is decoded as latin-1
  (which can't fail) and the angle is pulled out with a regex.
- **That reply is also terminated by CRLF, not `;`,** unlike every other
  response. The tokenizer accepts `;`, CR and LF, plus an implicit boundary
  before any `CR+`, so a missing terminator can't glue two tokens together.
- **An ACK is not a completed move.** `CT+TURNSINGLE` returns `CR+OK;` in
  milliseconds; the table then turns for 8–25 seconds and finally emits
  `CR+EVENT=TB_PAUSE;CR+EVENT=TB_END;` asynchronously. Never sleep a fixed
  duration for motion — the module waits for `TB_END`.
- **Part-number naming varies across the line.** The bench unit reports
  `PN=MT400RUBL100ProV6`. A part number that doesn't look like the
  programmable series logs a warning but is not rejected; the CT protocol is
  shared, though older units may answer `CR+ERR=40` (unsupported) to some
  commands.
- **The speed grade runs backwards, and 0 is illegal.** Higher grade = slower
  (grade 127 is 77 s/rev; grade 6 is 42 s/rev), and `CT+SETSPEED(0);` answers
  `CR+ERR=81` even though the protocol doc says the range is 0–127. The module
  clamps to 1–127 and maps `rpm` through a measured table.
- **`set_power` and `set_rpm` are not supported.** Both mean open-loop
  continuous rotation, which isn't what this hardware does. They raise with a
  message pointing at `go_to`/`go_for`.

## Development

```bash
./setup.sh                              # venv + dependencies
./venv/bin/python -m pip install -r requirements-dev.txt
./venv/bin/python -m pytest             # 154 tests, no hardware needed
./venv/bin/python scripts/smoke_test.py # needs the turntable plugged in
```

The test suite runs the real tokenizer and `SerialLink` against a simulated
device (`tests/fake_serial.py`) that reproduces the firmware's actual
behaviour — heartbeat bytes, delayed `TB_END` events, non-UTF-8 degree signs —
so protocol regressions are caught without hardware.

Layout:

| Path | What's in it |
|---|---|
| `src/ct_protocol.py` | Pure parsing: tokenizer, error codes, angle and shortest-path math. No I/O. |
| `src/serial_link.py` | The owned serial connection: reader thread, command round trips, event waits, reconnect. |
| `src/models/turntable.py` | The Viam motor component. |
| `scripts/smoke_test.py` | Live-hardware bring-up, no viam-server needed. |
| `scripts/calibrate_speed.py` | Times a revolution per speed grade; emits the `_SPEED_CURVE` table. |
| `scripts/sweep_example.py` | Client-side N-stop sweep against a configured machine. |
