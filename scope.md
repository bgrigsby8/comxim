# Scope: `comxim` Viam Module — Programmable Turntable Control

## Overview

Build a standalone Viam module named `comxim` that controls ComXim programmable
motorized turntables (MTxRUWSLPro / MTxRUBLPro series and other CT-protocol
units) over USB serial. The module implements the **Viam motor API**
(`rdk:component:motor`) so standard Viam clients get position control, zeroing,
and stop for free, with `do_command` as an escape hatch for protocol extras.

Primary use case: step-and-shoot 360° product photography. An external
orchestrator (separate repo, `bgrigsby8/image-processing`, `ptp` camera model)
will command discrete rotations and capture frames between steps. The turntable's
built-in auto-shutter is **not** used — camera triggering stays in software.

- **Model triplet:** `bgrigsby:comxim:turntable`
  (Viam model names must be lowercase; the protocol is shared across ComXim's
  programmable line, so a generic `turntable` model is correct rather than a
  per-SKU name. The physical model/firmware is auto-detected at startup via
  `CT+GETPN();` / `CT+GETFWV();` and logged.)
- **Language:** Python (viam-sdk, pyserial). Match module scaffolding
  conventions from `bgrigsby8/image-processing` (meta.json, run.sh, module
  registration, per-model directories).
- **Target platform:** Linux (viam-server host), no root required — document
  the `dialout` group requirement in the README.

## Verified hardware facts (from live bench testing — treat as ground truth)

- Device enumerates as `/dev/ttyUSB0` (CH340-style USB-serial). Serial params:
  **115200 baud, 8N1, no flow control.**
- Test unit reports `PN=MT400RUBL100ProV6`, `FWV=FW V2R05C02`. Full modern
  command set available (events, `GETOFFSETANGLE`, etc.).
- Protocol is ASCII request/response. Commands end with `;`. Examples:
  - `CT();` → `CR+OK;` (link test)
  - `CT+GETPN();` → `PN=MT400RUBL100ProV6;CR+OK;`
  - `CT+GETFWV();` → `FWV=FW V2R05C02;CR+OK;`
  - `CT+TURNSINGLE(direction,angle);` — direction: 0=CW, 1=CCW; angle: positive
    float degrees. Returns `CR+OK;` **immediately** (ack of receipt, NOT motion
    completion).
  - `CT+GETOFFSETANGLE();` → `OffsetAngle= -146.55°` + `CR+OK;`
    **Note:** the degree sign arrives as non-UTF8 bytes — decode serial input
    with `errors="replace"` or latin-1, and parse the angle with a regex like
    `OffsetAngle\s*=\s*([+-]?\d+\.?\d*)`. Angle can be read mid-motion; it
    reflects instantaneous position.
  - `CT+SETZERO();`, `CT+TOZERO();`, `CT+SETSTOP();`, `CT+SETSPEED(0-127);`
  - `CT+START(direction,turnMode,shutter,angle,seconds,times);` — multi-step
    program (expose via do_command only).
- **Motion completion is event-driven:** the device emits `CR+EVENT=TB_PAUSE;`
  (step complete/paused) and `CR+EVENT=TB_END;` (all motion done) on the same
  serial stream, asynchronously. A single `TURNSINGLE` emits both at the end.
- **Heartbeat cannot be disabled on this firmware:** `CT+HEARTBEAT(0);` returns
  `CR+ERR=51;`. The device sends `#` every ~1s (and `###` in heartbeat-loss
  state, which is harmless). The reader must tolerate/strip `#` bytes anywhere
  in the stream, including interleaved with responses (observed:
  `b'CR+ERR=51;CR+OK;##'`).
- Rotation speed on this unit is roughly 30–90 sec/rev depending on speed
  grade — a 90° move can take 8–25s. Never use fixed sleeps for motion.
- `CR+ERR=nn;` error codes worth mapping to messages: 31 serial timeout,
  40 unsupported function on this hardware, 41–48 malformed command,
  51/52 bad command name, 61–64 parameter count/format, 70–79 non-numeric
  param, 80–89 param out of range.

## Architecture

### Serial manager (core of the module)

A single owned serial connection with:

1. **Background reader thread** that continuously consumes the stream and
   tokenizes it into: `CR+OK`, `CR+ERR=<nn>`, `CR+EVENT=<name>`,
   `<KEY>=<value>` responses (PN, FWV, OffsetAngle), discarding `#`.
   Tokens go onto a thread-safe queue / condition-variable structure.
2. **Command lock** so only one command is in flight at a time.
3. `send(cmd, timeout)` → writes, waits for `CR+OK` or `CR+ERR` token, raises
   a descriptive exception on error codes or timeout.
4. `wait_for_event(name, timeout)` → blocks until a matching `CR+EVENT` token
   arrives. Used by motion commands to block until `TB_END`.
5. Reconnect logic: if the port disappears (unplug), surface a clear error;
   attempt reopen on next call.

Buffer events that arrive between commands (don't drop them) — but clear stale
motion events before starting a new move so a leftover `TB_END` from a previous
move can't satisfy the current wait.

### Motor model (`bgrigsby:comxim:turntable`)

Convention: **positions are in revolutions** per the Viam motor API
(1.0 rev = 360°). Positive position = clockwise from zero (subject to the
direction-sign calibration below).

| Motor API method | Implementation |
|---|---|
| `get_position()` | `CT+GETOFFSETANGLE();`, parse degrees, return `deg * dir_sign / 360.0` |
| `go_to(rpm, position_revolutions)` | Read current angle, compute shortest-path delta to target, map sign → direction param, `CT+TURNSINGLE(dir, abs(delta_deg));`, then **block on `TB_END`**. `rpm` maps to a speed grade if provided (see config), otherwise use configured default. |
| `go_for(rpm, revolutions)` | Relative move: `CT+TURNSINGLE` with delta = revolutions*360, block on `TB_END`. |
| `reset_zero_position(offset)` | `CT+SETZERO();` (offset ≠ 0 unsupported → raise NotImplementedError with message) |
| `stop()` | `CT+SETSTOP();` — must work even while another call is blocked on `TB_END` (interrupt the wait). |
| `is_moving()` / `is_powered()` | Track motion state internally (set true after TURNSINGLE ack, false on `TB_END`/stop). |
| `set_power()` | Map power fraction to speed grade + continuous rotation via `CT+SETMODE(0)`/`CT+RUN()` is optional — acceptable to raise NotImplementedError in v1 and note it. |
| `get_properties()` | position_reporting = True |

**Direction sign calibration:** the docs claim direction 0 = clockwise and
positive OffsetAngle = clockwise, but this must not be assumed — add a config
field `invert_direction: bool` (default false) and document a one-time
calibration procedure in the README (SETZERO → TURNSINGLE(0, 90) → check the
sign of GETOFFSETANGLE; if negative, set invert_direction true).

### `do_command` extras

- `{"command": "raw", "ct": "CT+..."}` → send arbitrary CT command, return raw
  tokens (power-user passthrough).
- `{"command": "to_zero"}` → `CT+TOZERO();`, block on `TB_END`.
- `{"command": "set_speed", "grade": n}` → `CT+SETSPEED(n);`
- `{"command": "get_info"}` → return cached PN, firmware version, current
  offset angle in degrees.
- `{"command": "sweep", "steps": N, "settle_s": float, "direction": 0|1}` →
  rotate 360/N degrees, wait TB_END + settle, and return; OR (preferred v1)
  leave sweep orchestration entirely to the external capture script and skip
  this. Decide based on effort; do not couple camera logic into this module.

### Config schema (attributes)

```json
{
  "serial_path": "/dev/ttyUSB0",     // optional; if omitted, auto-detect via pyserial list_ports (CH340 VID:PID 1a86:7523, else first ttyUSB/ttyACM)
  "baud_rate": 115200,               // optional, default 115200
  "speed_grade": 5,                  // optional default speed, 0-127
  "invert_direction": false,         // optional, see calibration note
  "command_timeout_s": 3.0,          // optional
  "motion_timeout_s": 120.0          // optional; ceiling for TB_END waits (full rev at slowest grade ≈ 90s + margin)
}
```

`validate_config` should check ranges (speed 0–127, timeouts > 0) and, if
serial_path is given, that it looks like a device path.

### Startup / reconfigure behavior

On configure: open port → drain buffer → `CT();` link test → `CT+GETPN();` +
`CT+GETFWV();` (log both; warn if PN doesn't match a known programmable-series
prefix but do not fail) → apply `CT+SETSPEED(speed_grade);`. Reconfigure should
handle port path changes by closing/reopening.

## Deliverables

1. Module repo layout: `meta.json`, `run.sh`, `requirements.txt`
   (viam-sdk, pyserial), `src/` with serial manager + motor model,
   registration entrypoint.
2. `README.md`: install, dialout-group setup, config reference, direction-sign
   calibration procedure, do_command reference, known firmware quirks
   (heartbeat undisableable, non-UTF8 degree symbol, PN naming variance).
3. **Tests:**
   - Unit tests for the tokenizer against captured byte strings, including the
     nasty real samples: `b'CR+ERR=51;CR+OK;##'`,
     `b'OffsetAngle= -146.55\xb0\xb0\r\nCR+OK;CR+EVENT=TB_PAUSE;CR+EVENT=TB_END;'`,
     `#` interleaved mid-token, and split reads (token spanning two reads).
   - Unit tests for shortest-path delta math (wraparound cases: 350°→10°,
     crossing zero, exact 180°).
   - A `scripts/smoke_test.py` for live hardware: link test, info, SETZERO,
     90° move with event wait, position readback, stop-mid-motion.
4. A standalone example script `scripts/sweep_example.py` showing an N-stop
   360° loop using the Viam Python client against this module (motion only —
   camera capture is a TODO comment referencing the external ptp model).

## Non-goals (v1)

- WiFi transport, auto-shutter/camera trigger commands, LED/lighting commands,
  weight-scale commands, swing/pendulum mode, multi-turntable sync.
- Continuous-rotation `set_power` support (stub with clear error).

## Acceptance criteria

- `go_to` moves to a commanded absolute angle and returns only after physical
  motion completes (verified by immediate `get_position` readback within ~1°).
- `stop()` interrupts an in-flight `go_to` within ~1s.
- Module survives 100 consecutive small moves without desyncing the token
  stream (heartbeat bytes never corrupt parsing).
- Unplugging the USB cable mid-session produces a clear error, and replugging
  + retry recovers without restarting viam-server.