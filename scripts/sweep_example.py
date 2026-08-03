#!/usr/bin/env python3
"""
An N-stop 360 degree sweep driven through the Viam Python client - the shape a
step-and-shoot capture loop should take.

    export VIAM_API_KEY=...  VIAM_API_KEY_ID=...  VIAM_ADDRESS=my-machine.abc.viam.cloud
    ./venv/bin/python scripts/sweep_example.py --steps 24 --settle 0.4

Motion only. The camera trigger is a TODO below, on purpose: this module has no
business knowing about cameras, and the capture side already exists as the `ptp`
camera model in `bgrigsby8/image-processing`. Pairing them is the orchestrator's
job, not the turntable driver's.

The loop is deliberately boring, because `go_for` does the hard part: it returns
only after the table has physically stopped, so there is no sleep-and-hope
between steps. The `--settle` pause is for the rig, not the protocol - belts,
platters and tripods keep ringing for a moment after the motor stops, and a long
exposure taken during that will smear.
"""

import argparse
import asyncio
import os
import sys

from viam.components.motor import Motor
from viam.robot.client import RobotClient


async def connect(address: str, api_key: str, api_key_id: str) -> RobotClient:
    options = RobotClient.Options.with_api_key(api_key=api_key, api_key_id=api_key_id)
    return await RobotClient.at_address(address, options)


async def sweep(turntable: Motor, steps: int, settle_s: float, rpm: float, zero_first: bool):
    if zero_first:
        # Make "here" the origin, so step k is at k/steps revolutions and the
        # frame filenames line up with real angles.
        await turntable.reset_zero_position(0)

    step_rev = 1.0 / steps
    for index in range(steps):
        position = await turntable.get_position()
        print(f"step {index + 1}/{steps}: at {position * 360:+7.2f} deg", flush=True)

        # TODO: capture a frame here. With the `ptp` camera model from
        # bgrigsby8/image-processing that's roughly:
        #
        #     camera = Camera.from_robot(machine, "camera")
        #     result = await camera.do_command({"capture": {}})
        #     print(result["saved_to"])
        #
        # Do it *before* the move, so the last position photographed is the one
        # we just settled at rather than one step ahead.

        await asyncio.sleep(settle_s)

        # Returns only once the table has physically stopped - no fixed sleep,
        # which matters because a 90 deg step takes 8-19s depending on grade.
        await turntable.go_for(rpm, step_rev)

    final = await turntable.get_position()
    print(f"sweep complete, back at {final * 360:+7.2f} deg")


async def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--steps", type=int, default=24, help="stops around the full turn")
    parser.add_argument(
        "--settle", type=float, default=0.5, help="seconds to let vibration die down"
    )
    parser.add_argument(
        "--rpm", type=float, default=0, help="0 uses the component's configured speed grade"
    )
    parser.add_argument("--name", default="turntable", help="component name in the machine")
    parser.add_argument("--no-zero", action="store_true", help="don't re-zero at the start")
    parser.add_argument("--address", default=os.environ.get("VIAM_ADDRESS"))
    parser.add_argument("--api-key", default=os.environ.get("VIAM_API_KEY"))
    parser.add_argument("--api-key-id", default=os.environ.get("VIAM_API_KEY_ID"))
    args = parser.parse_args()

    if not (args.address and args.api_key and args.api_key_id):
        parser.error(
            "set VIAM_ADDRESS, VIAM_API_KEY and VIAM_API_KEY_ID (or pass --address, "
            "--api-key, --api-key-id). Find them under CONNECT > API keys in the app."
        )
    if args.steps < 1:
        parser.error("--steps must be at least 1")

    machine = await connect(args.address, args.api_key, args.api_key_id)
    try:
        turntable = Motor.from_robot(machine, args.name)
        info = await turntable.do_command({"command": "get_info"})
        print(f"turntable: {info['part_number']} ({info['firmware']}) on {info['serial_path']}")

        try:
            await sweep(turntable, args.steps, args.settle, args.rpm, not args.no_zero)
        except KeyboardInterrupt:
            # Ctrl-C mid-move: the table keeps turning until told otherwise.
            print("\ninterrupted - stopping the turntable")
            await turntable.stop()
            return 130
    finally:
        await machine.close()
    return 0


if __name__ == "__main__":
    sys.exit(asyncio.run(main()))
