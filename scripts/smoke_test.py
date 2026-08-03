#!/usr/bin/env python3
"""
Live-hardware smoke test. Talks to the turntable directly over serial, with no
viam-server in the loop, so it isolates "is the hardware and protocol layer
working" from "is the module configured correctly".

Run it on the machine the turntable is plugged into:

    ./venv/bin/python scripts/smoke_test.py
    ./venv/bin/python scripts/smoke_test.py --port /dev/ttyUSB0 --speed 5

It also prints the direction-sign calibration verdict: after zeroing and turning
90 degrees at direction 0, a negative offset angle means you want
`"invert_direction": true` in the component config.

**Stop viam-server first.** The module claims the serial port exclusively, and
two processes on one tty corrupt each other's reads on Linux:

    sudo systemctl stop viam-server

**This moves the turntable.** Clear the platter first. `--no-move` runs only the
read-only checks.
"""

import argparse
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))

from ct_protocol import EVENT_END, parse_angle  # noqa: E402
from serial_link import SerialLink, parse_kv  # noqa: E402

PASS = "\033[32mPASS\033[0m"
FAIL = "\033[31mFAIL\033[0m"
SKIP = "\033[33mSKIP\033[0m"

_results = []


def step(name):
    """Decorator-free step runner: report pass/fail, keep going either way."""

    def run(fn):
        print(f"\n--- {name}")
        try:
            detail = fn()
        except Exception as exc:
            print(f"{FAIL} {name}: {type(exc).__name__}: {exc}")
            _results.append((name, False))
            return None
        print(f"{PASS} {name}" + (f": {detail}" if detail else ""))
        _results.append((name, True))
        return detail

    return run


def read_angle(link):
    values = parse_kv(link.send("CT+GETOFFSETANGLE();"))
    return parse_angle(values["offsetangle"])


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="serial device; auto-detected if omitted")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--speed", type=int, default=5, help="speed grade, 0-127")
    parser.add_argument("--angle", type=float, default=90.0, help="test move, degrees")
    parser.add_argument(
        "--motion-timeout", type=float, default=120.0, help="ceiling on TB_END waits"
    )
    parser.add_argument("--no-move", action="store_true", help="read-only checks only")
    args = parser.parse_args()

    link = SerialLink(path=args.port, baud_rate=args.baud, command_timeout_s=3.0)

    @step("open port")
    def _open():
        link.open()
        return link.port_path

    if not link.is_open:
        print("\nCould not open the port - nothing else can run.")
        print("If it's busy, something else holds it (usually viam-server):")
        print("    sudo lsof /dev/ttyUSB0")
        print("    sudo systemctl stop viam-server")
        print("If it's a permission error, join the `dialout` group:")
        print("    sudo usermod -aG dialout $USER   # then log out and back in")
        return 1

    try:
        step("link test (CT();)")(lambda: link.send("CT();") and "CR+OK")

        @step("identify (GETPN / GETFWV)")
        def _identify():
            pn = parse_kv(link.send("CT+GETPN();")).get("pn", "?")
            fwv = parse_kv(link.send("CT+GETFWV();")).get("fwv", "?")
            return f"PN={pn} FWV={fwv}"

        step(f"set speed grade {args.speed}")(
            lambda: link.send(f"CT+SETSPEED({args.speed});") and f"grade {args.speed}"
        )

        step("read position")(lambda: f"{read_angle(link):+.2f} deg")

        @step("heartbeat tolerance (30 rapid reads)")
        def _heartbeat():
            # The firmware drips `#` about once a second and can't be told to
            # stop; this proves those bytes never desync the parser.
            start = time.monotonic()
            for _ in range(30):
                read_angle(link)
            return f"30 reads in {time.monotonic() - start:.1f}s, no desync"

        if args.no_move:
            print(f"\n{SKIP} motion checks (--no-move)")
        else:
            step("zero here (SETZERO)")(lambda: link.send("CT+SETZERO();") and "zeroed")

            @step(f"move {args.angle:g} deg at direction 0, waiting for TB_END")
            def _move():
                link.clear_events()
                start = time.monotonic()
                link.send(f"CT+TURNSINGLE(0,{args.angle:.2f});")
                ack = time.monotonic() - start
                link.wait_for_event([EVENT_END], args.motion_timeout)
                done = time.monotonic() - start
                # If these two are close, the ACK is being mistaken for motion
                # completion somewhere - the single most likely integration bug.
                return f"ACK at {ack:.2f}s, TB_END at {done:.2f}s"

            @step("position readback after move")
            def _readback():
                angle = read_angle(link)
                error = abs(abs(angle) - args.angle)
                verdict = "within 1 deg" if error <= 1.0 else f"OFF BY {error:.2f} deg"
                return f"{angle:+.2f} deg ({verdict})"

            @step("direction-sign calibration")
            def _calibrate():
                angle = read_angle(link)
                if angle < 0:
                    return (
                        f"offset is {angle:+.2f} after a direction-0 move -> set "
                        '"invert_direction": true in the component config'
                    )
                return (
                    f"offset is {angle:+.2f} after a direction-0 move -> leave "
                    '"invert_direction" at false'
                )

            @step("stop mid-motion")
            def _stop():
                link.clear_events()
                link.send("CT+TURNSINGLE(0,180.00);")
                time.sleep(1.5)  # let it get properly underway

                start = time.monotonic()
                link.send("CT+SETSTOP();")
                stopped_at = time.monotonic() - start

                before = read_angle(link)
                time.sleep(1.0)
                after = read_angle(link)
                drift = abs(after - before)
                if drift > 1.0:
                    raise RuntimeError(
                        f"still moving 1s after SETSTOP ({before:+.2f} -> {after:+.2f})"
                    )
                return f"SETSTOP acked in {stopped_at:.2f}s, table settled at {after:+.2f} deg"

            step("return to zero (TOZERO)")(
                lambda: (
                    link.clear_events(),
                    link.send("CT+TOZERO();"),
                    link.wait_for_event([EVENT_END], args.motion_timeout),
                    f"{read_angle(link):+.2f} deg",
                )[-1]
            )
    finally:
        link.close()

    failed = [name for name, ok in _results if not ok]
    print("\n" + "=" * 60)
    print(f"{len(_results) - len(failed)}/{len(_results)} checks passed")
    for name in failed:
        print(f"  {FAIL} {name}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
