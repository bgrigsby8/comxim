#!/usr/bin/env python3
"""
Measure what `CT+SETSPEED(n);` actually does to rotation rate.

The firmware's "speed grade" is a bare number with no documented units, and on
the bench unit it does not behave the way the name suggests: grade 127 measured
*slower* than grade 6 (77 s/rev vs 42 s/rev). This script times a real move at
each grade so the module's rpm mapping can be built from data instead of a
guess.

Talks to the turntable directly over serial - no viam-server needed:

    ./venv/bin/python scripts/calibrate_speed.py
    ./venv/bin/python scripts/calibrate_speed.py --grades 0,1,3,6,12,25,50,100,127
    ./venv/bin/python scripts/calibrate_speed.py --degrees 180   # faster, less accurate

**This spins the turntable continuously for several minutes.** Clear the platter.
The estimated runtime is printed before anything moves, and Ctrl-C stops the
table cleanly.

What it reports per grade:

* whether the device accepted the grade at all (a `CR+ERR` says the usable range
  is narrower than 0-127);
* seconds per revolution and the equivalent rpm, timed from the `TURNSINGLE`
  acknowledgement to the `TB_END` event;
* whether `CT+GETSPEED();` - if this firmware has it - reads back the value that
  was set, which is how you tell a clamped grade from an honoured one.

At the end it prints a paste-ready table for `_SPEED_CURVE` in
`src/models/turntable.py`.
"""

import argparse
import json
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))

from ct_protocol import EVENT_END, parse_angle  # noqa: E402
from serial_link import CTError, CTTimeout, SerialLink, parse_kv  # noqa: E402

DEFAULT_GRADES = [0, 1, 3, 6, 12, 25, 50, 100, 127]

# Rough per-grade guess used only for the "this will take about N minutes"
# estimate and for sizing the TB_END timeout. Not used in any result.
_ASSUMED_WORST_S_PER_REV = 120.0


def read_angle(link) -> float:
    return parse_angle(parse_kv(link.send("CT+GETOFFSETANGLE();"))["offsetangle"])


def probe_getspeed(link):
    """Return the value CT+GETSPEED(); reports, or None if unsupported.

    Not in the documented command set for every unit, so a CR+ERR here is a
    normal answer, not a failure.
    """
    try:
        values = parse_kv(link.send("CT+GETSPEED();"))
    except (CTError, CTTimeout):
        return None
    for key in ("speed", "sp", "spd"):
        if key in values:
            return values[key]
    # Some firmware answers with a bare value and no key.
    return next(iter(values.values()), None) if values else None


def time_one_move(link, degrees: float, timeout: float):
    """Time a single move from ACK to TB_END. Returns seconds."""
    link.clear_events()
    link.send(f"CT+TURNSINGLE(0,{degrees:.2f});")
    start = time.monotonic()
    link.wait_for_event([EVENT_END], timeout)
    return time.monotonic() - start


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="serial device; auto-detected if omitted")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument(
        "--grades",
        default=",".join(str(g) for g in DEFAULT_GRADES),
        help="comma-separated speed grades to measure",
    )
    parser.add_argument(
        "--degrees",
        type=float,
        default=360.0,
        help="degrees to turn per measurement. A full turn is the most accurate; "
        "shorter moves finish sooner but let the acceleration ramp dominate, "
        "which flattens the differences between grades.",
    )
    parser.add_argument(
        "--repeats", type=int, default=1, help="measurements per grade; results are averaged"
    )
    parser.add_argument("--yes", action="store_true", help="skip the confirmation prompt")
    args = parser.parse_args()

    try:
        grades = [int(g) for g in args.grades.split(",") if g.strip()]
    except ValueError:
        parser.error(f"--grades must be comma-separated integers, got {args.grades!r}")
    if not grades:
        parser.error("--grades is empty")
    if args.degrees <= 0:
        parser.error("--degrees must be positive")

    revolutions = args.degrees / 360.0
    estimate_s = len(grades) * args.repeats * revolutions * _ASSUMED_WORST_S_PER_REV
    print(f"Measuring {len(grades)} grades x {args.repeats} run(s) of {args.degrees:g} deg.")
    print(f"Worst case about {estimate_s / 60:.0f} minutes of continuous rotation.")
    print("Make sure the platter is clear.\n")
    if not args.yes:
        try:
            if input("Start? [y/N] ").strip().lower() not in ("y", "yes"):
                return 0
        except (EOFError, KeyboardInterrupt):
            return 0

    link = SerialLink(path=args.port, baud_rate=args.baud, command_timeout_s=3.0)
    # Generous ceiling: an unknown grade could be much slower than anything
    # measured so far, and timing out mid-sweep would waste the whole run.
    motion_timeout = max(60.0, revolutions * _ASSUMED_WORST_S_PER_REV * 3)

    results = []
    try:
        link.open()
        link.send("CT();")
        info = parse_kv(link.send("CT+GETPN();")).get("pn", "?")
        firmware = parse_kv(link.send("CT+GETFWV();")).get("fwv", "?")
        print(f"\nunit: PN={info} FWV={firmware} on {link.port_path}\n")

        header = f"{'grade':>6}  {'accepted':>9}  {'readback':>9}  {'s/rev':>8}  {'rpm':>6}"
        print(header)
        print("-" * len(header))

        for grade in grades:
            record = {"grade": grade, "accepted": True, "readback": None, "s_per_rev": None}

            try:
                link.send(f"CT+SETSPEED({grade});")
            except CTError as exc:
                # A rejected grade is a real finding: it bounds the usable range.
                record["accepted"] = False
                record["error"] = str(exc)
                results.append(record)
                print(f"{grade:>6}  {'CR+ERR':>9}  {'-':>9}  {'-':>8}  {'-':>6}   {exc}")
                continue

            record["readback"] = probe_getspeed(link)

            durations = []
            for _ in range(args.repeats):
                durations.append(time_one_move(link, args.degrees, motion_timeout))

            average = sum(durations) / len(durations)
            s_per_rev = average / revolutions
            record["s_per_rev"] = round(s_per_rev, 2)
            record["rpm"] = round(60.0 / s_per_rev, 4)
            record["samples"] = [round(d, 2) for d in durations]
            results.append(record)

            readback = "-" if record["readback"] is None else str(record["readback"])
            print(
                f"{grade:>6}  {'yes':>9}  {readback:>9}  "
                f"{s_per_rev:>8.1f}  {record['rpm']:>6.2f}"
            )

    except KeyboardInterrupt:
        print("\ninterrupted - stopping the turntable")
        try:
            link.send("CT+SETSTOP();")
        finally:
            link.abort_waits()
        return 130
    except Exception as exc:
        print(f"\nfailed: {type(exc).__name__}: {exc}")
        return 1
    finally:
        link.close()

    return report(results)


def report(results) -> int:
    measured = [r for r in results if r["s_per_rev"] is not None]
    rejected = [r for r in results if not r["accepted"]]

    print()
    if rejected:
        print(
            f"{len(rejected)} grade(s) rejected by the firmware: "
            f"{', '.join(str(r['grade']) for r in rejected)}. The usable range is "
            "narrower than 0-127; clamp to it in the module."
        )

    if len(measured) < 2:
        print("Not enough measurements to characterise the curve.")
        return 1

    fastest = min(measured, key=lambda r: r["s_per_rev"])
    slowest = max(measured, key=lambda r: r["s_per_rev"])
    print(
        f"fastest: grade {fastest['grade']} at {fastest['s_per_rev']:.1f} s/rev "
        f"({fastest['rpm']:.2f} rpm)"
    )
    print(
        f"slowest: grade {slowest['grade']} at {slowest['s_per_rev']:.1f} s/rev "
        f"({slowest['rpm']:.2f} rpm)"
    )

    # Direction of the relationship, which is the thing the current mapping gets
    # wrong. Checked over the whole ordered series, not just the endpoints, so a
    # non-monotonic curve is called out rather than averaged away.
    ordered = sorted(measured, key=lambda r: r["grade"])
    rising = sum(
        1
        for a, b in zip(ordered, ordered[1:])
        if b["s_per_rev"] > a["s_per_rev"] + 0.5
    )
    falling = sum(
        1
        for a, b in zip(ordered, ordered[1:])
        if b["s_per_rev"] < a["s_per_rev"] - 0.5
    )
    if rising and falling:
        print(
            f"WARNING: the curve is not monotonic ({rising} rising, {falling} falling "
            "segments). A single linear mapping can't represent this - the module will "
            "need the full lookup table below."
        )
    elif rising:
        print("higher grade = SLOWER (the grade behaves like a period, not a rate)")
    elif falling:
        print("higher grade = faster")
    else:
        print("WARNING: grade appears to have no measurable effect on speed.")

    print("\nPaste this into src/models/turntable.py as _SPEED_CURVE:\n")
    print("# (speed grade, measured rpm) - from scripts/calibrate_speed.py")
    print("_SPEED_CURVE = [")
    for record in ordered:
        print(f"    ({record['grade']}, {record['rpm']:.4f}),  # {record['s_per_rev']:.1f} s/rev")
    print("]")

    print("\nFull results as JSON:\n")
    print(json.dumps(results, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
