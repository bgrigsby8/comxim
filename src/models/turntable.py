"""
turntable.py
------------
A Viam motor component (`brad-grigsby:comxim:turntable`) for ComXim's
programmable motorized turntables - the MTxRUWSLPro / MTxRUBLPro line and other
units speaking the "CT" ASCII serial protocol. Built for step-and-shoot 360°
product photography: an external orchestrator commands discrete rotations and
captures a frame between steps.

Implementing the standard motor API means Viam clients get position control,
zeroing and stop for free. The mapping is not quite one-to-one, because the
hardware is an absolute-position turntable rather than a DC motor:

* **Positions are revolutions**, per the motor API - 1.0 rev = 360°. The
  hardware reports degrees off zero (`CT+GETOFFSETANGLE();`), so the conversion
  is just /360, plus the direction-sign calibration described below.
* **`go_to` takes the short way round.** A turntable has no travel limits, so
  going from 350° to 10° should be a 20° nudge, not a 340° unwind.
* **`go_to` / `go_for` block until the table physically stops**, not until the
  device acknowledges the command. The ACK arrives in milliseconds; the move
  takes 8-19 seconds for a 90 deg step. See `serial_link` for how the `TB_END`
  event is awaited.
* **`rpm` is resolved through a measured lookup table**, not a formula. The
  hardware's speed parameter is an opaque grade that runs *backwards* - see
  `_SPEED_CURVE` below.
* **`set_power` / `set_rpm` are unsupported** - they mean open-loop continuous
  rotation, which is not what this hardware or this use case is about. They
  raise with a message pointing at `go_to`/`go_for`.

The turntable's built-in auto-shutter is deliberately not used; camera
triggering stays in software (see the `ptp` camera model in
`bgrigsby8/image-processing`). Nothing camera-shaped belongs in this module.

DoCommand extras, for the protocol features the motor API has no room for:

    {"command": "get_info"}
        -> cached part number and firmware version, the live offset angle in
           degrees, current position in revolutions, port path, speed grade,
           and `link_stats`: counts of commands sent and of replies that timed
           out or arrived damaged since the module started.

    {"command": "to_zero"}
        -> `CT+TOZERO();`, blocking until motion completes. Distinct from
           `go_to(0)`: the hardware drives to its own stored zero rather than
           us computing a delta.

    {"command": "set_speed", "grade": 5}
        -> `CT+SETSPEED(n);`. Persists until changed; this is also what
           `speed_grade` in the config sets at startup. 1-127 is accepted,
           1-25 is the range that actually changes anything, and higher is
           slower - see `_SPEED_CURVE`.

    {"command": "raw", "ct": "CT+GETPN();"}
        -> power-user passthrough. Sends any CT command and returns the parsed
           tokens. Use it for the parts of the protocol this model doesn't wrap
           (multi-step `CT+START(...)` programs, lighting, the scale).

Sweeping N stops around a full turn is intentionally *not* a DoCommand: the
capture loop belongs in the orchestrator that also drives the camera. See
`scripts/sweep_example.py` for the client-side pattern.
"""

import asyncio
from typing import Any, ClassVar, Dict, Mapping, Optional, Sequence, Tuple

from typing_extensions import Self

from viam.components.motor import Motor
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import Geometry, ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.resource.types import Model, ModelFamily
from viam.utils import ValueTypes, struct_to_dict

from ct_protocol import EVENT_END, parse_angle, shortest_delta_deg
from serial_link import CTError, CTTimeout, SerialLink, parse_kv

# The hardware's speed parameter is a bare grade, not a physical unit.
#
# The protocol doc says 0-127, but the bench unit rejects 0:
# `CT+SETSPEED(0);` -> `CR+ERR=81` (parameter out of range). The real floor is 1.
#
# 127 *is* accepted, so it stays the validation ceiling - but nothing above
# `_SATURATION_GRADE` changes the speed. These two bounds are about what the
# firmware will take; `_SPEED_CURVE` is about what actually does something.
_MIN_SPEED_GRADE = 1
_MAX_SPEED_GRADE = 127

# Moves smaller than this are dropped rather than sent. The mechanism's own
# repeatability is coarser than a hundredth of a degree, and `CT+TURNSINGLE`
# with a near-zero angle either errors or produces no `TB_END`, which would
# strand the caller until `motion_timeout_s`.
_MIN_MOVE_DEG = 0.05

# Measured (speed grade, rpm) pairs, ascending by grade. From
# scripts/calibrate_speed.py on the bench unit (MT400RUBL100ProV6, FW V2R05C02),
# full revolutions timed ACK-to-TB_END.
#
# The grade is emphatically NOT a rate - a *higher* grade turns *slower*, so it
# behaves more like a step period. It isn't a linear period either: grade 25 is
# 25x grade 1 but only 2.5x the time. There's no formula to derive here; the
# only honest mapping is a measured one. Re-run the calibration script on your
# unit and paste its output over this list.
_SPEED_CURVE = [
    (1, 1.9127),  # 31.4 s/rev
    (3, 1.6736),  # 35.9 s/rev
    (6, 1.4475),  # 41.5 s/rev
    (12, 1.1157),  # 53.8 s/rev
    (25, 0.7758),  # 77.3 s/rev
]

# Where the hardware stops getting any slower. Grades 25, 50, 100 and 127 all
# measured 77.3 s/rev - identical to within 0.02s - so anything above 25 is an
# alias for 25. The curve stops there deliberately: keeping the aliases would
# make the inverse lookup ambiguous (three grades, one rpm) and `grade_for_rpm`
# would return an arbitrary one of them for the slowest speed.
#
# The firmware still *accepts* higher grades, so they aren't rejected in config -
# they just earn a warning, since setting 127 expecting "slowest" works by
# accident rather than by design.
_SATURATION_GRADE = 25

# Same data keyed by rpm, for going the other way (requested rpm -> grade).
# Sorting by rpm rather than assuming the curve is monotonic in grade means a
# replacement table with a kink still produces a usable mapping.
_RPM_TO_GRADE = sorted((rpm, grade) for grade, rpm in _SPEED_CURVE)

_FASTEST_RPM, _FASTEST_GRADE = _RPM_TO_GRADE[-1]

# Default to the quickest setting the hardware has. Step-and-shoot spends most
# of its wall clock on settling and capture, so there's no reason to give away
# rotation time; anyone who wants gentler acceleration under a tall or unstable
# subject can raise `speed_grade`. Derived from the curve rather than hardcoded,
# so re-calibrating keeps "the default is fastest" true.
_DEFAULT_SPEED_GRADE = _FASTEST_GRADE

# Part numbers look like `MT400RUBL100ProV6`. Anything that doesn't fit the
# programmable-series shape still gets a try - the protocol is shared across the
# line and the naming varies - but it earns a warning in the log.
_KNOWN_PN_PREFIX = "MT"
_KNOWN_PN_MARKER = "PRO"


class Turntable(Motor, EasyResource):
    # To enable debug-level logging, either run viam-server with the --debug
    # option, or configure your resource/machine to display debug logs.
    MODEL: ClassVar[Model] = Model(ModelFamily("brad-grigsby", "comxim"), "turntable")

    @classmethod
    def new(
        cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]
    ) -> Self:
        """Create a new instance of this Motor component.

        ``EasyResource.new`` only constructs the instance - it does *not* call
        ``reconfigure``, and viam-server tears the resource down and re-adds it
        on a config change rather than calling ``reconfigure`` either. So the
        wiring has to happen here, or ``self._link`` won't exist by the time the
        first request arrives.
        """
        instance = cls(config.name)
        instance.reconfigure(config, dependencies)
        return instance

    @classmethod
    def validate_config(
        cls, config: ComponentConfig
    ) -> Tuple[Sequence[str], Sequence[str]]:
        """Range-check the attributes. This model owns its serial port, so it
        has no dependencies on other resources."""
        attrs = struct_to_dict(config.attributes)

        path = attrs.get("serial_path")
        if path is not None:
            if not isinstance(path, str) or not path:
                raise ValueError("`serial_path` must be a non-empty string")
            # Accept POSIX device nodes and Windows COM ports; anything else is
            # almost certainly a typo that would surface as a confusing
            # open() failure much later.
            if not (path.startswith("/") or path.upper().startswith("COM")):
                raise ValueError(
                    f"`serial_path` should be a device path like /dev/ttyUSB0, got {path!r}"
                )

        baud = attrs.get("baud_rate")
        if baud is not None and (not _is_number(baud) or baud <= 0):
            raise ValueError("`baud_rate` must be a positive number")

        grade = attrs.get("speed_grade")
        if grade is not None and (
            not _is_number(grade) or not _MIN_SPEED_GRADE <= grade <= _MAX_SPEED_GRADE
        ):
            raise ValueError(
                f"`speed_grade` must be between {_MIN_SPEED_GRADE} and {_MAX_SPEED_GRADE}"
            )

        invert = attrs.get("invert_direction")
        if invert is not None and not isinstance(invert, bool):
            raise ValueError("`invert_direction` must be a boolean")

        for key in ("command_timeout_s", "motion_timeout_s"):
            value = attrs.get(key)
            if value is not None and (not _is_number(value) or value <= 0):
                raise ValueError(f"`{key}` must be a positive number of seconds")

        return [], []

    def reconfigure(
        self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]
    ):
        """Read attributes and (re)open the serial connection."""
        attrs = struct_to_dict(config.attributes)

        self._serial_path: Optional[str] = attrs.get("serial_path") or None
        self._baud_rate = int(attrs.get("baud_rate", 115200))
        self._speed_grade = int(attrs.get("speed_grade", _DEFAULT_SPEED_GRADE))
        self._invert_direction = bool(attrs.get("invert_direction", False))
        self._command_timeout_s = float(attrs.get("command_timeout_s", 3.0))
        # A ceiling on how long we'll wait for `TB_END`, not a delay - a move
        # returns as soon as the event lands. A full revolution at the slowest
        # grade is ~90s, so the default leaves comfortable margin.
        self._motion_timeout_s = float(attrs.get("motion_timeout_s", 120.0))

        # +1 or -1. Multiplies both the reported angle and the commanded
        # direction so that "positive revolutions" means one consistent physical
        # direction. See the calibration procedure in the README.
        self._dir_sign = -1.0 if self._invert_direction else 1.0

        # Serializes moves against each other. Deliberately *not* taken by
        # get_position or stop, which must work while a move is in flight.
        self._motion_lock = asyncio.Lock()
        self._ready_lock = asyncio.Lock()

        self._moving = False
        self._ready = False
        self._applied_grade: Optional[int] = None
        self._info: Dict[str, str] = {}

        # Drop any previous connection so a reconfigure that changes the port
        # path (or follows a replug) starts clean.
        link = getattr(self, "_link", None)
        if link is not None:
            link.close()
        self._link = SerialLink(
            path=self._serial_path,
            baud_rate=self._baud_rate,
            command_timeout_s=self._command_timeout_s,
            logger=self.logger,
        )

        # Best-effort startup handshake. A failure here is logged, not raised:
        # the module should still configure with the turntable unplugged, and
        # recover on the first call after it comes back.
        try:
            self._connect()
        except Exception as exc:
            self.logger.warning(
                f"turntable not reachable at configure time ({exc}); "
                "will retry on first use"
            )

    async def close(self):
        """Release the serial port when the resource goes away."""
        link = getattr(self, "_link", None)
        if link is not None:
            link.close()

    # ------------------------------------------------------------------
    # Connection / handshake (blocking - always called via _run)
    # ------------------------------------------------------------------

    def _connect(self) -> None:
        """Open the port, halt the table, identify the unit, apply the speed.

        Idempotent, and safe to call again after a failure: `_ready` only flips
        once the whole sequence succeeds, so a half-finished handshake retries
        from the top.
        """
        self._link.open()

        # Link test first: a bare `CT();` is the cheapest way to prove the other
        # end is a turntable and not, say, a GPS puck on the same CH340 chip.
        self._link.send("CT();")

        # A freshly powered table has been seen turning on its own until it is
        # commanded, and the queries below don't seem to count - so halt it
        # before anything else.
        # This runs on every (re)connect, which is also when a power cycle or
        # replug is noticed. A firmware that objects to a stop while idle must
        # not block the handshake; a dead link still raises and retries.
        try:
            self._link.send("CT+SETSTOP();")
        except CTError as exc:
            self.logger.warning(f"turntable rejected the stop at connect: {exc}")

        part_number = parse_kv(self._link.send("CT+GETPN();")).get("pn", "")
        firmware = parse_kv(self._link.send("CT+GETFWV();")).get("fwv", "")
        self._info = {"part_number": part_number, "firmware": firmware}
        self.logger.info(
            f"turntable on {self._link.port_path}: PN={part_number or '?'} "
            f"FWV={firmware or '?'}"
        )

        upper = part_number.upper()
        if not (upper.startswith(_KNOWN_PN_PREFIX) and _KNOWN_PN_MARKER in upper):
            self.logger.warning(
                f"part number {part_number!r} doesn't look like a ComXim programmable-series "
                "unit (expected something like MT400RUBL100ProV6). Continuing anyway - the CT "
                "protocol is shared across the line - but some commands may return CR+ERR=40."
            )

        self._applied_grade = None
        self._apply_speed(self._speed_grade)
        self._ready = True

    def _ensure_ready(self) -> None:
        if not self._ready or not self._link.is_open:
            self._ready = False
            self._connect()

    async def _run(self, fn, *args):
        """Run a blocking SerialLink call off the event loop.

        Each call gets its own executor thread, which is what lets
        `get_position` and `stop` be serviced while another coroutine is parked
        inside a multi-second `wait_for_event`.
        """
        loop = asyncio.get_running_loop()
        return await loop.run_in_executor(None, fn, *args)

    async def _ready_link(self) -> None:
        """Ensure the handshake has run, without letting two callers race it."""
        if self._ready and self._link.is_open:
            return
        async with self._ready_lock:
            if self._ready and self._link.is_open:
                return
            await self._run(self._ensure_ready)

    # ------------------------------------------------------------------
    # Speed
    # ------------------------------------------------------------------

    def _apply_speed(self, grade: int) -> None:
        """Send `CT+SETSPEED` if the grade actually changed.

        The setting is sticky on the device, so re-sending it before every move
        would just add a round trip to each step of a sweep.
        """
        grade = int(max(_MIN_SPEED_GRADE, min(_MAX_SPEED_GRADE, grade)))
        if grade == self._applied_grade:
            return

        if grade > _SATURATION_GRADE:
            # Accepted by the firmware but pointless, and it looks deliberate in
            # a config file - worth saying out loud rather than silently obeying.
            self.logger.warning(
                f"speed grade {grade} is above the measured saturation point "
                f"{_SATURATION_GRADE}; the table turns no slower than grade "
                f"{_SATURATION_GRADE} (~{60 / rpm_for_grade(_SATURATION_GRADE):.0f} s/rev)."
            )

        self._link.send(f"CT+SETSPEED({grade});")
        self._applied_grade = grade

    def _grade_for_rpm(self, rpm: Optional[float], extra: Optional[Dict[str, Any]]) -> int:
        """Pick a speed grade for this move.

        Precedence: an explicit extra={"speed_grade": n} wins, then a positive
        `rpm` looked up against the measured curve, then the configured default.

        The rpm path is only as good as `_SPEED_CURVE`, and rpm outside the
        measured range clamps to the nearest end rather than extrapolating.
        Callers that care about exact timing should set the grade directly.
        """
        if extra:
            override = extra.get("speed_grade")
            if _is_number(override):
                return int(max(_MIN_SPEED_GRADE, min(_MAX_SPEED_GRADE, override)))

        if rpm is None or rpm <= 0:
            return self._speed_grade

        grade = max(_MIN_SPEED_GRADE, min(_MAX_SPEED_GRADE, grade_for_rpm(rpm)))
        self.logger.debug(
            f"rpm {rpm:g} -> speed grade {grade} (~{rpm_for_grade(grade):.2f} rpm measured)"
        )
        return grade

    # ------------------------------------------------------------------
    # Position (blocking helpers)
    # ------------------------------------------------------------------

    def _read_angle_deg(self) -> float:
        """Live position in user-frame degrees off zero.

        Readable mid-motion - the device answers with its instantaneous angle,
        which is what makes progress logging during a long move possible.
        """
        self._ensure_ready()
        try:
            return self._query_angle_deg()
        except (CTTimeout, RuntimeError, ValueError) as exc:
            # A reply that arrived damaged says nothing about the turntable,
            # and asking again is free: this only reads. Moves are never
            # retried this way.
            self.logger.warning(f"turntable position read failed ({exc}); asking once more")
            return self._query_angle_deg()

    def _query_angle_deg(self) -> float:
        tokens = self._link.send("CT+GETOFFSETANGLE();")
        raw = parse_kv(tokens).get("offsetangle")
        if raw is None:
            raise RuntimeError(
                "CT+GETOFFSETANGLE() returned no OffsetAngle value; "
                f"got {[t.raw for t in tokens]} instead"
            )
        return parse_angle(raw) * self._dir_sign

    def _move_deg(self, delta_deg: float, rpm: Optional[float], extra) -> None:
        """Turn `delta_deg` (signed, user frame) and block until the table stops."""
        self._ensure_ready()
        self._apply_speed(self._grade_for_rpm(rpm, extra))

        if abs(delta_deg) < _MIN_MOVE_DEG:
            self.logger.debug(f"skipping {delta_deg:.4f}° move (below {_MIN_MOVE_DEG}°)")
            return

        # direction 0 / 1 is the hardware's own CW / CCW flag. Which one is
        # physically clockwise depends on the unit, which is exactly what
        # `invert_direction` folds into `_dir_sign`.
        direction = 0 if delta_deg >= 0 else 1
        magnitude = abs(delta_deg)

        # A `TB_END` still sitting in the queue from the previous move would
        # satisfy this move's wait immediately.
        self._link.clear_events()

        self._link.send(f"CT+TURNSINGLE({direction},{magnitude:.2f});")
        self._moving = True
        try:
            # The ACK above only confirms receipt; this is the actual move.
            self._link.wait_for_event([EVENT_END], self._motion_timeout_s)
        finally:
            self._moving = False

    def _to_zero(self) -> None:
        self._ensure_ready()
        self._link.clear_events()
        self._link.send("CT+TOZERO();")
        self._moving = True
        try:
            self._link.wait_for_event([EVENT_END], self._motion_timeout_s)
        finally:
            self._moving = False

    def _stop(self) -> None:
        try:
            self._ensure_ready()
            self._link.send("CT+SETSTOP();")
        finally:
            # Even if SETSTOP itself errored, release anything parked on
            # `TB_END` - leaving a caller blocked for `motion_timeout_s` after
            # an explicit stop is the worse failure.
            self._link.abort_waits()
            self._moving = False

    # ------------------------------------------------------------------
    # Motor API
    # ------------------------------------------------------------------

    async def get_position(
        self,
        *,
        extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None,
        **kwargs,
    ) -> float:
        """Current position in revolutions off zero. Valid during motion."""
        await self._ready_link()
        degrees = await self._run(self._read_angle_deg)
        return degrees / 360.0

    async def go_to(
        self,
        rpm: float,
        position_revolutions: float,
        *,
        extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None,
        **kwargs,
    ):
        """Rotate to an absolute position, the short way round, and block until
        the table has physically stopped.

        Raises CTAborted if `stop()` cuts the move short - returning normally
        would tell the caller it had arrived when it hadn't.
        """
        await self._ready_link()
        async with self._motion_lock:
            current_deg = await self._run(self._read_angle_deg)
            target_deg = position_revolutions * 360.0
            delta = shortest_delta_deg(current_deg, target_deg)
            self.logger.debug(
                f"go_to {position_revolutions:.4f} rev: {current_deg:.2f}° -> "
                f"{target_deg:.2f}° via {delta:+.2f}°"
            )
            await self._run(self._move_deg, delta, rpm, extra)

    async def go_for(
        self,
        rpm: float,
        revolutions: float,
        *,
        extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None,
        **kwargs,
    ):
        """Rotate by a relative amount and block until the table has stopped.

        Unlike `go_to` this is not wrapped to the short way round: `go_for(rpm,
        2.0)` really does turn twice.
        """
        await self._ready_link()
        async with self._motion_lock:
            await self._run(self._move_deg, revolutions * 360.0, rpm, extra)

    async def reset_zero_position(
        self,
        offset: float,
        *,
        extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None,
        **kwargs,
    ):
        """Make the current physical position the new zero (`CT+SETZERO();`)."""
        if offset != 0:
            raise NotImplementedError(
                "this turntable can only zero at the current position; "
                f"reset_zero_position(offset={offset}) is not supported. Call "
                "reset_zero_position(0) here, then go_to() the offset you want."
            )
        await self._ready_link()

        def _zero():
            self._ensure_ready()
            self._link.send("CT+SETZERO();")

        await self._run(_zero)

    async def stop(
        self,
        *,
        extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None,
        **kwargs,
    ):
        """Halt the table now, interrupting any in-flight `go_to`/`go_for`.

        Takes no motion lock on purpose - the whole point is to cut in while a
        move is holding it.
        """
        await self._run(self._stop)

    async def is_moving(self) -> bool:
        return self._moving

    async def is_powered(
        self,
        *,
        extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None,
        **kwargs,
    ) -> Tuple[bool, float]:
        """Whether the table is turning, and how fast as a 0-1 fraction.

        The hardware has no power or duty-cycle concept, so the fraction is the
        current speed relative to the fastest measured grade. Deliberately not
        `grade / 127`: a higher grade is *slower* on this hardware, so that
        would report the fraction upside down.
        """
        if not self._moving:
            return False, 0.0
        grade = self._applied_grade if self._applied_grade is not None else self._speed_grade
        fraction = rpm_for_grade(grade) / _FASTEST_RPM
        return True, max(0.0, min(1.0, fraction))

    async def get_properties(
        self,
        *,
        extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None,
        **kwargs,
    ) -> Motor.Properties:
        return Motor.Properties(position_reporting=True)

    async def set_power(
        self,
        power: float,
        *,
        extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None,
        **kwargs,
    ):
        raise NotImplementedError(
            "open-loop power control is not supported by this turntable model. Use "
            "go_to()/go_for() for positioned moves, or set the speed with "
            'do_command({"command": "set_speed", "grade": n}).'
        )

    async def set_rpm(
        self,
        rpm: float,
        *,
        extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None,
        **kwargs,
    ):
        raise NotImplementedError(
            "continuous rotation is not supported by this turntable model. Use "
            "go_for() for a bounded move, passing rpm to pick a speed grade."
        )

    async def get_geometries(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None
    ) -> Sequence[Geometry]:
        # The module knows nothing about the platter's dimensions or where it
        # sits in the world; an empty list is the honest answer.
        return []

    # ------------------------------------------------------------------
    # DoCommand
    # ------------------------------------------------------------------

    async def do_command(
        self,
        command: Mapping[str, ValueTypes],
        *,
        timeout: Optional[float] = None,
        **kwargs,
    ) -> Mapping[str, ValueTypes]:
        name = command.get("command")
        if not isinstance(name, str):
            raise ValueError(
                'do_command needs a "command" key, e.g. {"command": "get_info"}. '
                "Supported: get_info, to_zero, set_speed, raw."
            )

        await self._ready_link()

        if name == "get_info":
            return await self._do_get_info()

        if name == "to_zero":
            async with self._motion_lock:
                await self._run(self._to_zero)
            return {"ok": True}

        if name == "set_speed":
            grade = command.get("grade")
            if not _is_number(grade) or not _MIN_SPEED_GRADE <= grade <= _MAX_SPEED_GRADE:
                raise ValueError(
                    f'"grade" must be between {_MIN_SPEED_GRADE} and {_MAX_SPEED_GRADE}, '
                    f"got {grade!r}"
                )
            # Also update the fallback default, so subsequent moves that don't
            # specify an rpm keep the speed the caller just asked for.
            self._speed_grade = int(grade)
            await self._run(self._apply_speed, int(grade))
            return {"speed_grade": int(grade)}

        if name == "raw":
            ct = command.get("ct")
            if not isinstance(ct, str) or not ct:
                raise ValueError('"raw" needs a "ct" string, e.g. {"ct": "CT+GETPN();"}')
            return await self._do_raw(ct)

        raise ValueError(
            f"unknown command {name!r}. Supported: get_info, to_zero, set_speed, raw."
        )

    async def _do_get_info(self) -> Dict[str, ValueTypes]:
        degrees = await self._run(self._read_angle_deg)
        return {
            "part_number": self._info.get("part_number", ""),
            "firmware": self._info.get("firmware", ""),
            "serial_path": self._link.port_path or "",
            "offset_angle_deg": degrees,
            "position_rev": degrees / 360.0,
            "speed_grade": self._applied_grade
            if self._applied_grade is not None
            else self._speed_grade,
            "invert_direction": self._invert_direction,
            "is_moving": self._moving,
            # How often replies have gone wrong since the module started.
            "link_stats": self._link.stats(),
        }

    async def _do_raw(self, ct: str) -> Dict[str, ValueTypes]:
        def _send():
            self._ensure_ready()
            return self._link.send(ct)

        try:
            tokens = await self._run(_send)
        except CTError as exc:
            # A `CR+ERR` is a legitimate answer for a passthrough probe (that's
            # how we learned HEARTBEAT(0) is unsupported), so report it as data
            # rather than blowing up the caller.
            return {"ok": False, "error_code": exc.code, "error": str(exc)}
        return {"ok": True, "tokens": [t.as_dict() for t in tokens]}


def _is_number(value: Any) -> bool:
    """True for real numbers. Excludes bool, which is an int in Python and
    would otherwise sail through a range check as 0 or 1."""
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _interpolate(points, x: float) -> float:
    """Piecewise-linear lookup over (x, y) pairs sorted ascending by x.

    Clamps outside the measured range rather than extrapolating - past the ends
    of the curve we have no idea what the hardware does, and guessing there is
    how you end up commanding a grade the firmware rejects.
    """
    if x <= points[0][0]:
        return float(points[0][1])
    if x >= points[-1][0]:
        return float(points[-1][1])
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        if x0 <= x <= x1:
            span = x1 - x0
            if span == 0:
                return float(y0)
            return y0 + (x - x0) / span * (y1 - y0)
    return float(points[-1][1])  # pragma: no cover - unreachable given the clamps


def grade_for_rpm(rpm: float) -> int:
    """Speed grade that comes closest to `rpm`, per the measured curve.

    Because higher grades are slower on this hardware, asking for more speed
    returns a *lower* number. That inversion is the whole point of doing this
    from data.
    """
    return int(round(_interpolate(_RPM_TO_GRADE, abs(rpm))))


def rpm_for_grade(grade: int) -> float:
    """Approximate rpm the table turns at a given speed grade."""
    return _interpolate(_SPEED_CURVE, grade)
