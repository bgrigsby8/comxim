# Model brad-grigsby:comxim:turntable

A `rdk:component:motor` component for ComXim programmable motorized turntables
(MTxRUWSLPro / MTxRUBLPro and other "CT" protocol units) connected over USB
serial at 115200 8N1.

The physical model and firmware are detected at startup (`CT+GETPN();` /
`CT+GETFWV();`) and logged, so one generic `turntable` model covers the line
rather than a per-SKU model.

Every time the module connects to the table - at startup, and again after a
power cycle or USB replug - it first sends `CT+SETSTOP();`, so a table that
came up turning on its own is halted without waiting for the first move.

## Configuration

All attributes are optional. The defaults are the values verified on a
`MT400RUBL100ProV6` running `FW V2R05C02`.

```json
{
  "serial_path": "/dev/ttyUSB0",
  "baud_rate": 115200,
  "speed_grade": 1,
  "invert_direction": false,
  "command_timeout_s": 3.0,
  "motion_timeout_s": 120.0
}
```

### Attributes

| Name | Type | Inclusion | Default | Description |
|---|---|---|---|---|
| `serial_path` | string | Optional | auto-detect | Serial device, e.g. `/dev/ttyUSB0`. If omitted, the module looks for a CH340 bridge by USB ID (`1a86:7523`) and otherwise takes the first `ttyUSB`/`ttyACM` port. Set it explicitly when more than one USB-serial device is attached. |
| `baud_rate` | int | Optional | `115200` | Serial baud rate. The hardware is 115200 8N1 with no flow control; there is rarely a reason to change this. |
| `speed_grade` | int | Optional | `1` (fastest) | Default rotation speed. **A higher grade is slower, and the useful range is `1`–`25`** — `0` is rejected with `CR+ERR=81`, and everything above `25` turns at the same speed as `25`. Grade 1 is 31 s/rev, grade 25 is 77 s/rev. Applied at startup and used by moves that don't specify an `rpm`. Raise it for gentler acceleration under a tall or unstable subject. See [Speed selection](#speed-selection). |
| `invert_direction` | bool | Optional | `false` | Set `true` if direction `0` decreases the reported offset angle on your unit. See the calibration procedure in the [README](README.md#direction-sign-calibration-do-this-once-per-unit). |
| `command_timeout_s` | float | Optional | `3.0` | How long to wait for a `CR+OK`/`CR+ERR` acknowledgement. Not a motion timeout. |
| `motion_timeout_s` | float | Optional | `120.0` | Ceiling on waiting for the `TB_END` motion-complete event. A move returns as soon as the event arrives, so this only bounds a jam or a lost event. A full revolution at the slowest measured grade is about 77 s. |

### Example Configuration

```json
{
  "serial_path": "/dev/ttyUSB0",
  "speed_grade": 1,
  "invert_direction": false
}
```

## Motor API

Positions are in **revolutions**, per the Viam motor API: `1.0` = 360°. The
hardware reports degrees off zero, so the module divides by 360 and applies the
direction sign.

| Method | Behaviour |
|---|---|
| `get_position()` | Current position in revolutions, from `CT+GETOFFSETANGLE();`. Readable during a move — it reports the instantaneous angle. |
| `go_to(rpm, position_revolutions)` | Rotate to an absolute position **the short way round** (350° → 10° is a 20° nudge, not a 340° unwind), then block until the table has physically stopped. |
| `go_for(rpm, revolutions)` | Relative move, blocking until motion completes. Not wrapped — `go_for(rpm, 2.0)` really turns twice. |
| `reset_zero_position(offset)` | `CT+SETZERO();` — makes the current position the new zero. A non-zero `offset` raises `NotImplementedError`; the hardware can only zero where it stands. |
| `stop()` | `CT+SETSTOP();`. Works while another call is blocked mid-move: the blocked `go_to`/`go_for` raises `CTAborted` rather than returning as if it had arrived. |
| `is_moving()` | Whether a move is in flight, tracked from the `TURNSINGLE` acknowledgement to `TB_END`. |
| `is_powered()` | `(is_moving, fraction)`. The hardware has no duty-cycle concept, so the fraction is the current speed relative to the fastest measured grade — not `grade / 127`, which would be inverted. |
| `get_properties()` | `position_reporting: true`. |
| `set_power(power)` | **Not supported** — raises. Open-loop continuous rotation isn't what this hardware does. |
| `set_rpm(rpm)` | **Not supported** — raises. Use `go_for` with a bounded distance. |

### Blocking semantics

`CT+TURNSINGLE` answers `CR+OK;` within milliseconds — that acknowledges
*receipt*, not motion. The table then turns for 8–19 seconds (a 90° step,
depending on speed grade) and emits
`CR+EVENT=TB_END;` asynchronously. `go_to` and `go_for` wait for that event, so
they return only once the table has stopped and `get_position` is immediately
accurate. Callers should not add sleeps of their own.

### Speed selection

**A higher speed grade turns the table more slowly, and the useful range is
1–25.** Measured on the bench unit (`MT400RUBL100ProV6`, `FW V2R05C02`), full
revolutions timed from ACK to `TB_END`:

| grade | s/rev | rpm | |
|---|---|---|---|
| 0 | — | — | rejected, `CR+ERR=81` |
| 1 | 31.4 | 1.91 | fastest |
| 3 | 35.9 | 1.67 | |
| 6 | 41.5 | 1.45 | |
| 12 | 53.8 | 1.12 | |
| 25 | 77.3 | 0.78 | slowest |
| 50 | 77.3 | 0.78 | saturated — same as 25 |
| 100 | 77.3 | 0.78 | saturated |
| 127 | 77.3 | 0.78 | saturated |

Two things to take from that. The parameter behaves like a step period rather
than a rate, but not a linear one — grade 25 is 25× grade 1 and only 2.5× the
time. And it **saturates at grade 25**: 25, 50, 100 and 127 all measured 77.3
s/rev, identical to within 0.02 s. Anything above 25 is an alias.

So `_SPEED_CURVE` in `src/models/turntable.py` stops at 25. The aliases are
excluded deliberately — several grades sharing one rpm would make the inverse
lookup ambiguous, and `go_for(0.5, ...)` would pick an arbitrary one of them.
The module interpolates between the measured points and clamps outside them
rather than extrapolating.

Grades above 25 are still *accepted* (the firmware takes them), but setting one
logs a warning, since expecting 127 to mean "slowest" works by accident.

To fit your own unit:

```bash
sudo systemctl stop viam-server
./venv/bin/python scripts/calibrate_speed.py
```

It times a revolution at a spread of grades, reports which the firmware rejects,
detects and collapses saturation plateaus, warns if the curve is non-monotonic,
and prints a paste-ready `_SPEED_CURVE` block.

Precedence for a single move, highest first:

1. `extra={"speed_grade": n}` — exact, no interpolation. `1`–`127` is accepted;
   `1`–`25` is the range that actually does anything.
2. A positive `rpm` argument — looked up against the measured curve.
3. The configured `speed_grade`, which defaults to `1` — the fastest grade.

The grade is sticky on the device, so it's only re-sent when it changes.

`is_powered()` reports speed relative to the fastest measured grade, not
`grade / 127` — that would be upside down.

## DoCommand

For the protocol features the motor API has no room for.

### `get_info`

Cached identity plus a live position read.

```json
{ "command": "get_info" }
```

```json
{
  "part_number": "MT400RUBL100ProV6",
  "firmware": "FW V2R05C02",
  "serial_path": "/dev/ttyUSB0",
  "offset_angle_deg": -146.55,
  "position_rev": -0.407,
  "speed_grade": 1,
  "invert_direction": false,
  "is_moving": false,
  "link_stats": {
    "commands": 2840,
    "timeouts": 0,
    "garbled_acks": 1,
    "unterminated_replies": 3,
    "unrecognized_tokens": 0
  }
}
```

`link_stats` counts, since the module started, how many commands were sent and
how many replies went wrong: `timeouts` (no answer in `command_timeout_s`),
`garbled_acks` (the OK arrived as something like `CR+OKG`),
`unterminated_replies` (a reply whose final `;` never came, taken as complete
once the line went quiet) and `unrecognized_tokens`. Each of these also logs a
warning with the raw bytes the turntable sent just before it.

### `to_zero`

`CT+TOZERO();`, blocking until motion completes. Distinct from `go_to(rpm, 0)`:
the hardware drives to its own stored zero rather than the module computing a
delta.

```json
{ "command": "to_zero" }
```

### `set_speed`

`CT+SETSPEED(n);` with `n` in `1`–`127` (only `1`–`25` changes the speed; see
[Speed selection](#speed-selection)). Also becomes the default for later
moves that don't specify an `rpm`.

```json
{ "command": "set_speed", "grade": 12 }
```

```json
{ "speed_grade": 12 }
```

### `raw`

Power-user passthrough for the parts of the protocol this model doesn't wrap —
multi-step `CT+START(...)` programs, lighting, the scale. Returns the parsed
tokens.

```json
{ "command": "raw", "ct": "CT+GETPN();" }
```

```json
{
  "ok": true,
  "tokens": [
    { "kind": "kv", "name": "PN", "value": "MT400RUBL100ProV6", "raw": "PN=MT400RUBL100ProV6" },
    { "kind": "ok", "name": "", "value": "", "raw": "CR+OK" }
  ]
}
```

A `CR+ERR` reply comes back as data rather than an exception, since probing for
unsupported commands is a normal use of `raw`:

```json
{ "ok": false, "error_code": 51, "error": "CT+HEARTBEAT(0); -> CR+ERR=51 (unrecognized command name)" }
```

`raw` does **not** wait for motion events. If you send something that moves the
table, poll `get_position` or use the wrapped methods instead.

### Not provided: `sweep`

Stepping N times around a full turn is left to the caller, because the same loop
has to trigger the camera and that logic doesn't belong in a motor driver. See
[`scripts/sweep_example.py`](scripts/sweep_example.py).
