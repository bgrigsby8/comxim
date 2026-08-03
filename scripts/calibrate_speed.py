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

**Stop viam-server first.** The module claims the serial port exclusively, and
two processes on one tty corrupt each other's reads on Linux:

    sudo systemctl stop viam-server

**This spins the turntable continuously for several minutes.** Clear the platter.
The estimated runtime is printed before anything moves, and Ctrl-C stops the
table cleanly. Results are checkpointed to `speed_calibration.json` after every
grade, and a transient link failure reconnects and retries rather than
discarding the run.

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
from serial_link import (  # noqa: E402
    CTAborted,
    CTError,
    CTLinkError,
    CTTimeout,
    SerialLink,
    parse_kv,
)

# Grade 0 is omitted: the bench unit answers `CR+ERR=81` (parameter out of
# range) to `CT+SETSPEED(0);`, so the usable floor is 1 despite the protocol
# doc saying 0-127. Pass --grades to probe it anyway.
DEFAULT_GRADES = [1, 3, 6, 12, 25, 50, 100, 127]

# Rough per-grade guess used only for the "this will take about N minutes"
# estimate and for sizing the TB_END timeout. Not used in any result.
_ASSUMED_WORST_S_PER_REV = 120.0

# Pause before reopening after a link failure, to let a re-enumerating USB
# device settle.
_RECONNECT_DELAY_S = 2.0

# Two grades whose s/rev differ by less than this fraction are treated as the
# same speed. The bench unit's plateau samples differ by 0.03%, while its real
# steps are 10%+ apart, so 1% separates them with room to spare.
_PLATEAU_TOLERANCE = 0.01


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


def reconnect(link) -> None:
    """Drop and reopen the port after a link failure, then re-establish state.

    A run is 10+ minutes of continuous rotation; one flaky read shouldn't cost
    the whole thing. The table may still be spinning from the interrupted
    measurement, so stop it before carrying on.
    """
    link.close()
    time.sleep(_RECONNECT_DELAY_S)
    link.open()
    try:
        link.send("CT+SETSTOP();")
    except (CTError, CTTimeout):
        pass
    link.send("CT();")


def save_partial(results, path) -> None:
    """Checkpoint after every grade so a crash doesn't discard the run."""
    if not path:
        return
    try:
        with open(path, "w") as handle:
            json.dump(results, handle, indent=2)
    except OSError as exc:
        print(f"  (could not write {path}: {exc})")


def measure_grade(link, grade, degrees, repeats, timeout, attempts):
    """Measure one grade, retrying through transient link failures.

    Returns a record. A `CR+ERR` from SETSPEED is recorded as a *finding* - it
    bounds the firmware's usable range - not as a failure to retry.
    """
    record = {
        "grade": grade,
        "accepted": True,
        "readback": None,
        "s_per_rev": None,
        "errors": [],
    }

    for attempt in range(1, attempts + 1):
        try:
            try:
                link.send(f"CT+SETSPEED({grade});")
            except CTError as exc:
                record["accepted"] = False
                record["error"] = str(exc)
                return record

            record["readback"] = probe_getspeed(link)

            durations = [time_one_move(link, degrees, timeout) for _ in range(repeats)]
            average = sum(durations) / len(durations)
            s_per_rev = average / (degrees / 360.0)

            record["s_per_rev"] = round(s_per_rev, 2)
            record["rpm"] = round(60.0 / s_per_rev, 4)
            record["samples"] = [round(d, 2) for d in durations]
            return record

        except (CTLinkError, CTTimeout, CTAborted) as exc:
            record["errors"].append(f"attempt {attempt}: {exc}")
            if attempt >= attempts:
                record["failed"] = str(exc)
                return record
            print(f"  grade {grade}: {type(exc).__name__}, reconnecting and retrying...")
            try:
                reconnect(link)
            except Exception as reconnect_exc:
                record["errors"].append(f"reconnect failed: {reconnect_exc}")
                record["failed"] = str(reconnect_exc)
                return record

    return record  # pragma: no cover - loop always returns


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
    parser.add_argument(
        "--attempts",
        type=int,
        default=3,
        help="tries per grade before giving up on it, reconnecting between tries",
    )
    parser.add_argument(
        "--output",
        default="speed_calibration.json",
        help="checkpoint file written after every grade; empty string disables",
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
    interrupted = False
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
            record = measure_grade(
                link, grade, args.degrees, args.repeats, motion_timeout, args.attempts
            )
            results.append(record)
            # Checkpoint immediately: this run is long enough that losing it to
            # a flaky cable on the last grade would be genuinely annoying.
            save_partial(results, args.output)

            readback = "-" if record["readback"] is None else str(record["readback"])
            if not record["accepted"]:
                print(
                    f"{grade:>6}  {'CR+ERR':>9}  {'-':>9}  {'-':>8}  {'-':>6}   "
                    f"{record['error']}"
                )
            elif record["s_per_rev"] is None:
                print(
                    f"{grade:>6}  {'yes':>9}  {readback:>9}  {'FAILED':>8}  {'-':>6}   "
                    f"{record.get('failed', 'no measurement')}"
                )
            else:
                print(
                    f"{grade:>6}  {'yes':>9}  {readback:>9}  "
                    f"{record['s_per_rev']:>8.1f}  {record['rpm']:>6.2f}"
                )

    except KeyboardInterrupt:
        interrupted = True
        print("\ninterrupted - stopping the turntable")
        try:
            link.send("CT+SETSTOP();")
        except Exception:
            pass
        finally:
            link.abort_waits()
    except Exception as exc:
        # Still report: partial data from a run that died on grade 7 of 8 is
        # worth far more than a bare traceback.
        print(f"\nrun aborted: {type(exc).__name__}: {exc}")
    finally:
        link.close()

    if args.output and results:
        print(f"\nraw results saved to {args.output}")
    status = report(results)
    return 130 if interrupted else status


def collapse_plateaus(ordered):
    """Split measurements into the useful curve and the redundant aliases.

    A grade whose speed matches the last kept grade to within
    `_PLATEAU_TOLERANCE` isn't giving you anything - the bench unit measured
    grades 25, 50, 100 and 127 at 77.3 s/rev each. Those aliases have to come
    out before the table is used for an inverse lookup, because several grades
    mapping to one rpm makes "which grade for this speed?" arbitrary.

    Compares against the last *kept* record rather than the immediate
    predecessor, so a long flat run collapses to its first entry instead of
    creeping along one tolerance step at a time.
    """
    kept, dropped = [], []
    for record in ordered:
        if kept:
            reference = kept[-1]["s_per_rev"]
            if abs(record["s_per_rev"] - reference) <= _PLATEAU_TOLERANCE * reference:
                dropped.append(record)
                continue
        kept.append(record)
    return kept, dropped


def report(results) -> int:
    if not results:
        print("\nNo grades were measured.")
        return 1

    measured = [r for r in results if r.get("s_per_rev") is not None]
    rejected = [r for r in results if not r.get("accepted", True)]
    failed = [r for r in results if r.get("accepted", True) and r.get("s_per_rev") is None]
    attempted = {r["grade"] for r in results}

    print()
    if rejected:
        grades = ", ".join(str(r["grade"]) for r in rejected)
        print(
            f"{len(rejected)} grade(s) rejected by the firmware: {grades}. The usable "
            "range is narrower than the documented 0-127; clamp _MIN_SPEED_GRADE / "
            "_MAX_SPEED_GRADE in src/models/turntable.py to match."
        )
    if failed:
        # Explicit, because a silently short table would read as "the curve
        # only covers these grades" rather than "the run lost some".
        grades = ", ".join(str(r["grade"]) for r in failed)
        print(
            f"{len(failed)} grade(s) accepted but not measured (link failures): {grades}. "
            "Re-run with --grades limited to those to fill the gaps."
        )

    if len(measured) < 2:
        print(
            f"Only {len(measured)} of {len(attempted)} grade(s) produced a measurement - "
            "not enough to characterise the curve."
        )
        return 1

    ordered = sorted(measured, key=lambda r: r["grade"])
    useful, redundant = collapse_plateaus(ordered)

    fastest = min(measured, key=lambda r: r["s_per_rev"])
    print(
        f"fastest: grade {fastest['grade']} at {fastest['s_per_rev']:.1f} s/rev "
        f"({fastest['rpm']:.2f} rpm)"
    )
    # The *lowest* grade that reaches the slowest speed, not whichever plateau
    # sample happened to time 0.02s longer - that would name an arbitrary alias.
    slowest = max(useful, key=lambda r: r["s_per_rev"])
    print(
        f"slowest: grade {slowest['grade']} at {slowest['s_per_rev']:.1f} s/rev "
        f"({slowest['rpm']:.2f} rpm)"
    )

    if redundant:
        grades = ", ".join(str(r["grade"]) for r in redundant)
        print(
            f"\nSATURATION: grade(s) {grades} measure the same speed as a lower grade "
            f"and are dropped from the table below - the useful range tops out at grade "
            f"{useful[-1]['grade']}. Keeping them would make the inverse lookup "
            "ambiguous (several grades, one rpm)."
        )

    # Direction of the relationship, which is the thing a naive mapping gets
    # wrong. Checked over the whole ordered series, not just the endpoints, so a
    # non-monotonic curve is called out rather than averaged away. Plateaus are
    # excluded first, or a saturating curve would read as non-monotonic noise.
    rising = sum(
        1 for a, b in zip(useful, useful[1:]) if b["s_per_rev"] > a["s_per_rev"]
    )
    falling = sum(
        1 for a, b in zip(useful, useful[1:]) if b["s_per_rev"] < a["s_per_rev"]
    )
    if rising and falling:
        print(
            f"WARNING: the curve is not monotonic ({rising} rising, {falling} falling "
            "segments) even after collapsing plateaus. Interpolating an inverse over "
            "this is unsound - the module should pick the nearest measured point "
            "instead. Say so when you paste the table in."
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
    for record in useful:
        print(f"    ({record['grade']}, {record['rpm']:.4f}),  # {record['s_per_rev']:.1f} s/rev")
    print("]")
    if redundant:
        print(f"_SATURATION_GRADE = {useful[-1]['grade']}")

    print("\nFull results as JSON:\n")
    print(json.dumps(results, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
