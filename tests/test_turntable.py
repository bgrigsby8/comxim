"""
Turntable model tests, driven end-to-end through a simulated device: the real
SerialLink and tokenizer run against a FakeSerial whose responder behaves like
the firmware - ACK now, `TB_END` after the move, heartbeats throughout.

The point of testing at this level rather than mocking SerialLink is the
direction-sign convention. `invert_direction` has to flip *both* the reported
angle and the commanded direction, and the only way to be sure it does is to
run a unit whose hardware is genuinely reversed and check that the user-facing
behaviour comes out identical.
"""

import asyncio
import re
import threading
import time

import models.turntable as turntable_mod
import pytest
import serial_link
from fake_serial import FakeSerial
from serial_link import CTAborted, CTLinkError
from viam.components.motor import Motor
from viam.proto.app.robot import ComponentConfig
from viam.utils import dict_to_struct

from models.turntable import Turntable

# How long the simulated table "turns" for. Long enough to prove go_to blocks,
# short enough to keep the suite quick.
MOVE_TIME_S = 0.25


class FakeDevice:
    """Responder that acts like a turntable: tracks an angle, ACKs at once, and
    emits TB_PAUSE/TB_END once the simulated move finishes.

    `reversed_hw=True` models a unit where direction 0 *decreases* the reported
    offset angle - the case `invert_direction` exists to correct.
    """

    def __init__(self, reversed_hw=False, angle=0.0, move_time_s=MOVE_TIME_S, reject_stop=False):
        self.reject_stop = reject_stop
        self.angle = angle
        self.reversed_hw = reversed_hw
        self.move_time_s = move_time_s
        self.commands = []
        self.speed_grade = None
        self._timers = []

    def __call__(self, device, command):
        self.commands.append(command)

        if "GETPN" in command:
            device.push(b"PN=MT400RUBL100ProV6;CR+OK;")
            return
        if "GETFWV" in command:
            device.push(b"FWV=FW V2R05C02;CR+OK;")
            return
        if "GETOFFSETANGLE" in command:
            # Degree sign as the real non-UTF8 bytes, CRLF terminator, no `;`.
            device.push(f"OffsetAngle= {self.angle:.2f}".encode("ascii") + b"\xb0\xb0\r\nCR+OK;")
            return
        if "SETSTOP" in command and self.reject_stop:
            device.push(b"CR+ERR=40;")
            return

        device.push(b"CR+OK;")

        if "SETSPEED" in command:
            self.speed_grade = int(command.split("(")[1].split(")")[0])
        elif "SETZERO" in command:
            self.angle = 0.0
        elif "TURNSINGLE" in command:
            args = command.split("(")[1].split(")")[0].split(",")
            direction, magnitude = int(args[0]), float(args[1])
            signed = magnitude if direction == 0 else -magnitude
            if self.reversed_hw:
                signed = -signed
            self._finish(device, self.angle + signed)
        elif "TOZERO" in command:
            self._finish(device, 0.0)
        elif "SETSTOP" in command:
            for timer in self._timers:
                timer.cancel()
            self._timers.clear()

    def _finish(self, device, final_angle):
        def land():
            self.angle = _wrap(final_angle)
            device.push(b"CR+EVENT=TB_PAUSE;CR+EVENT=TB_END;")

        timer = threading.Timer(self.move_time_s, land)
        timer.daemon = True
        timer.start()
        self._timers.append(timer)


def _wrap(degrees):
    """The device reports its offset in (-180, 180], like the real one."""
    wrapped = degrees % 360.0
    return wrapped - 360.0 if wrapped > 180.0 else wrapped


@pytest.fixture(autouse=True)
def fast_open(monkeypatch):
    monkeypatch.setattr(serial_link, "_DRAIN_S", 0.0)


def make_turntable(monkeypatch, device=None, **attributes):
    """Configure a real Turntable against a simulated device."""
    device = device or FakeDevice()
    monkeypatch.setattr(
        serial_link.serial,
        "Serial",
        lambda **kwargs: FakeSerial(responder=device, **kwargs),
    )
    attributes.setdefault("serial_path", "/dev/fake")
    config = ComponentConfig(name="turntable", attributes=dict_to_struct(attributes))
    return Turntable.new(config, {}), device


# ----------------------------------------------------------------------
# Configuration and handshake
# ----------------------------------------------------------------------


async def test_startup_identifies_the_unit_and_applies_the_speed(monkeypatch):
    turntable, device = make_turntable(monkeypatch, speed_grade=9)
    try:
        assert any("CT();" == c for c in device.commands)
        assert device.speed_grade == 9

        info = await turntable.do_command({"command": "get_info"})
        assert info["part_number"] == "MT400RUBL100ProV6"
        assert info["firmware"] == "FW V2R05C02"
        assert info["serial_path"] == "/dev/fake"
    finally:
        await turntable.close()


async def test_configure_survives_a_missing_device(monkeypatch):
    """A turntable that's unplugged at boot must not break machine config."""
    import serial

    def boom(**kwargs):
        raise serial.SerialException("No such file or directory")

    monkeypatch.setattr(serial_link.serial, "Serial", boom)
    config = ComponentConfig(
        name="turntable", attributes=dict_to_struct({"serial_path": "/dev/nope"})
    )
    turntable = Turntable.new(config, {})  # does not raise
    try:
        with pytest.raises(CTLinkError):
            await turntable.get_position()
    finally:
        await turntable.close()


async def test_first_call_after_the_device_appears_runs_the_handshake(monkeypatch):
    """The other half of "will retry on first use": once the port opens, the
    first request does the whole handshake - stop included - not just its own
    command."""
    import serial

    def boom(**kwargs):
        raise serial.SerialException("No such file or directory")

    monkeypatch.setattr(serial_link.serial, "Serial", boom)
    config = ComponentConfig(
        name="turntable",
        attributes=dict_to_struct({"serial_path": "/dev/fake", "speed_grade": 9}),
    )
    turntable = Turntable.new(config, {})

    device = FakeDevice(angle=90.0)
    monkeypatch.setattr(
        serial_link.serial,
        "Serial",
        lambda **kwargs: FakeSerial(responder=device, **kwargs),
    )
    try:
        assert await turntable.get_position() == pytest.approx(0.25)
        assert device.commands[:2] == ["CT();", "CT+SETSTOP();"]
        assert device.speed_grade == 9
    finally:
        await turntable.close()


async def test_properties_report_position_support(monkeypatch):
    turntable, _ = make_turntable(monkeypatch)
    try:
        assert await turntable.get_properties() == Motor.Properties(position_reporting=True)
    finally:
        await turntable.close()


def test_validate_config_accepts_a_full_valid_config():
    config = ComponentConfig(
        name="turntable",
        attributes=dict_to_struct(
            {
                "serial_path": "/dev/ttyUSB0",
                "baud_rate": 115200,
                "speed_grade": 5,
                "invert_direction": True,
                "command_timeout_s": 3.0,
                "motion_timeout_s": 120.0,
            }
        ),
    )
    assert Turntable.validate_config(config) == ([], [])


def test_validate_config_accepts_an_empty_config():
    """Every attribute is optional; the defaults are the bench-tested ones."""
    assert Turntable.validate_config(
        ComponentConfig(name="turntable", attributes=dict_to_struct({}))
    ) == ([], [])


async def test_default_speed_grade_is_the_fastest_measured(monkeypatch):
    """With no `speed_grade` configured, the table should run flat out."""
    turntable, device = make_turntable(monkeypatch)
    try:
        fastest = max(turntable_mod._SPEED_CURVE, key=lambda point: point[1])[0]
        assert device.speed_grade == fastest
        assert turntable_mod._DEFAULT_SPEED_GRADE == fastest
    finally:
        await turntable.close()


@pytest.mark.parametrize(
    "attributes,fragment",
    [
        ({"serial_path": "ttyUSB0"}, "device path"),
        ({"serial_path": ""}, "non-empty string"),
        ({"speed_grade": 128}, "speed_grade"),
        ({"speed_grade": -1}, "speed_grade"),
        # The firmware answers CR+ERR=81 to CT+SETSPEED(0); despite the
        # protocol doc claiming 0-127, so the floor is 1.
        ({"speed_grade": 0}, "speed_grade"),
        ({"baud_rate": 0}, "baud_rate"),
        ({"command_timeout_s": 0}, "command_timeout_s"),
        ({"motion_timeout_s": -5}, "motion_timeout_s"),
        ({"invert_direction": "yes"}, "boolean"),
    ],
)
def test_validate_config_rejects_bad_values(attributes, fragment):
    config = ComponentConfig(name="turntable", attributes=dict_to_struct(attributes))
    with pytest.raises(ValueError) as excinfo:
        Turntable.validate_config(config)
    assert fragment in str(excinfo.value)


# ----------------------------------------------------------------------
# Position
# ----------------------------------------------------------------------


async def test_get_position_converts_degrees_to_revolutions(monkeypatch):
    turntable, device = make_turntable(monkeypatch)
    device.angle = -146.55
    try:
        assert await turntable.get_position() == pytest.approx(-146.55 / 360.0)
    finally:
        await turntable.close()


async def test_invert_direction_flips_the_reported_sign(monkeypatch):
    turntable, device = make_turntable(monkeypatch, invert_direction=True)
    device.angle = 90.0
    try:
        assert await turntable.get_position() == pytest.approx(-0.25)
    finally:
        await turntable.close()


# ----------------------------------------------------------------------
# Motion
# ----------------------------------------------------------------------


async def test_go_to_blocks_until_the_table_actually_stops(monkeypatch):
    """The ACK is instant; go_to must not return on it."""
    turntable, device = make_turntable(monkeypatch)
    try:
        start = time.monotonic()
        await turntable.go_to(0, 0.25)
        elapsed = time.monotonic() - start

        assert elapsed >= MOVE_TIME_S
        # Position is correct the instant go_to returns (acceptance criterion).
        assert await turntable.get_position() == pytest.approx(0.25, abs=1 / 360.0)
    finally:
        await turntable.close()


async def test_go_to_takes_the_short_way_round(monkeypatch):
    """10 -> 350 is a 20 degree nudge back, not a 340 degree unwind."""
    turntable, device = make_turntable(monkeypatch)
    device.angle = 10.0
    try:
        await turntable.go_to(0, 350.0 / 360.0)
        turns = [c for c in device.commands if "TURNSINGLE" in c]
        assert turns == ["CT+TURNSINGLE(1,20.00);"]
        assert device.angle == pytest.approx(-10.0)  # i.e. 350
    finally:
        await turntable.close()


async def test_go_to_backwards_uses_direction_one(monkeypatch):
    turntable, device = make_turntable(monkeypatch)
    device.angle = 90.0
    try:
        await turntable.go_to(0, 0.0)
        turns = [c for c in device.commands if "TURNSINGLE" in c]
        assert turns == ["CT+TURNSINGLE(1,90.00);"]
        assert device.angle == pytest.approx(0.0)
    finally:
        await turntable.close()


async def test_go_to_the_current_position_sends_nothing(monkeypatch):
    turntable, device = make_turntable(monkeypatch)
    device.angle = 45.0
    try:
        await turntable.go_to(0, 0.125)
        assert not [c for c in device.commands if "TURNSINGLE" in c]
    finally:
        await turntable.close()


async def test_go_for_is_relative_and_not_wrapped(monkeypatch):
    """go_for(2.0) really turns twice; only go_to takes the short way."""
    turntable, device = make_turntable(monkeypatch)
    try:
        await turntable.go_for(0, 2.0)
        turns = [c for c in device.commands if "TURNSINGLE" in c]
        assert turns == ["CT+TURNSINGLE(0,720.00);"]
    finally:
        await turntable.close()


async def test_go_for_negative_reverses(monkeypatch):
    turntable, device = make_turntable(monkeypatch)
    try:
        await turntable.go_for(0, -0.25)
        assert [c for c in device.commands if "TURNSINGLE" in c] == [
            "CT+TURNSINGLE(1,90.00);"
        ]
        assert device.angle == pytest.approx(-90.0)
    finally:
        await turntable.close()


async def test_reversed_hardware_plus_invert_behaves_like_a_normal_unit(monkeypatch):
    """The calibration contract.

    On a unit where direction 0 turns the other way, setting
    `invert_direction: true` must make the user-facing behaviour - reported
    position and the sign of a commanded move - indistinguishable from a normal
    unit. Comparing two units running the same script says that directly;
    asserting raw angles would just re-encode the sign convention under test.

    Targets avoid the exact half-turn, where +0.5 and -0.5 rev name the same
    physical point and either is a correct readback.
    """

    async def run(turntable):
        positions = []
        await turntable.go_for(0, 0.25)
        positions.append(await turntable.get_position())
        await turntable.go_to(0, 0.375)
        positions.append(await turntable.get_position())
        await turntable.go_to(0, -0.1)
        positions.append(await turntable.get_position())
        return positions

    normal, _ = make_turntable(monkeypatch, device=FakeDevice())
    try:
        expected = await run(normal)
    finally:
        await normal.close()

    reversed_unit, device = make_turntable(
        monkeypatch, device=FakeDevice(reversed_hw=True), invert_direction=True
    )
    try:
        assert await run(reversed_unit) == pytest.approx(expected)
        # Sanity check that the two units really are physically opposite - i.e.
        # the test isn't passing because `reversed_hw` did nothing.
        assert device.angle == pytest.approx(36.0)
    finally:
        await reversed_unit.close()

    assert expected == pytest.approx([0.25, 0.375, -0.1])


async def test_consecutive_moves_do_not_desync(monkeypatch):
    """Acceptance criterion: 100 consecutive moves, heartbeats throughout, no
    drift in the token stream. Every step's landing angle is checked, so a
    single dropped or misattributed event fails the test."""
    turntable, device = make_turntable(monkeypatch, device=FakeDevice(move_time_s=0.01))
    try:
        for step in range(1, 101):
            await turntable.go_for(0, 1.0 / 12)
            assert device.angle == pytest.approx(_wrap(step * 30.0), abs=0.01)
            assert await turntable.get_position() == pytest.approx(
                _wrap(step * 30.0) / 360.0, abs=1 / 360.0
            )
    finally:
        await turntable.close()


async def test_a_spurious_extra_event_does_not_end_the_next_move_early(monkeypatch):
    """Some firmware emits TB_END more than once. The leftover must be cleared
    before the next move, or go_for returns while the table is still turning."""

    class Chatty(FakeDevice):
        def _finish(self, device, final_angle):
            super()._finish(device, final_angle)
            # An extra TB_END lands after the move, with nobody waiting on it.
            device.push_later(b"CR+EVENT=TB_END;", self.move_time_s + 0.05)

    turntable, _ = make_turntable(monkeypatch, device=Chatty())
    try:
        await turntable.go_for(0, 0.1)
        await asyncio.sleep(0.1)  # let the stray event arrive and be buffered

        start = time.monotonic()
        await turntable.go_for(0, 0.1)
        assert time.monotonic() - start >= MOVE_TIME_S
    finally:
        await turntable.close()


async def test_is_moving_tracks_the_move(monkeypatch):
    turntable, _ = make_turntable(monkeypatch)
    try:
        assert await turntable.is_moving() is False

        move = asyncio.create_task(turntable.go_for(0, 0.25))
        await asyncio.sleep(MOVE_TIME_S / 2)
        assert await turntable.is_moving() is True
        powered, fraction = await turntable.is_powered()
        assert powered and 0.0 < fraction <= 1.0

        await move
        assert await turntable.is_moving() is False
        assert await turntable.is_powered() == (False, 0.0)
    finally:
        await turntable.close()


async def test_position_is_readable_during_a_move(monkeypatch):
    turntable, device = make_turntable(monkeypatch)
    device.angle = 30.0
    try:
        move = asyncio.create_task(turntable.go_for(0, 0.25))
        await asyncio.sleep(MOVE_TIME_S / 2)
        # Mid-move readback doesn't deadlock behind the motion wait.
        assert await turntable.get_position() == pytest.approx(30.0 / 360.0)
        await move
    finally:
        await turntable.close()


# ----------------------------------------------------------------------
# Stop
# ----------------------------------------------------------------------


async def test_connect_halts_the_table_before_anything_else(monkeypatch):
    # A table that has just been powered on spins until it gets a stop.
    turntable, device = make_turntable(monkeypatch)
    try:
        assert device.commands[:2] == ["CT();", "CT+SETSTOP();"]
    finally:
        await turntable.close()


async def test_connect_survives_a_rejected_stop(monkeypatch):
    turntable, device = make_turntable(monkeypatch, device=FakeDevice(reject_stop=True))
    try:
        assert "CT+SETSTOP();" in device.commands
        info = await turntable.do_command({"command": "get_info"})
        assert info["part_number"] == "MT400RUBL100ProV6"
        # Ready after one handshake: get_info did not have to connect again.
        assert device.commands.count("CT();") == 1
    finally:
        await turntable.close()


async def test_stop_interrupts_an_in_flight_go_to(monkeypatch):
    turntable, device = make_turntable(monkeypatch)
    try:
        move = asyncio.create_task(turntable.go_for(0, 1.0))
        await asyncio.sleep(MOVE_TIME_S / 3)

        start = time.monotonic()
        await turntable.stop()

        with pytest.raises(CTAborted):
            await move
        # Acceptance criterion: the caller is released within ~1s.
        assert time.monotonic() - start < 1.0

        # Not just "a SETSTOP was sent": the handshake sends one at connect, so
        # look for the one that follows the move.
        turn = device.commands.index("CT+TURNSINGLE(0,360.00);")
        assert "CT+SETSTOP();" in device.commands[turn + 1 :]
        assert await turntable.is_moving() is False
    finally:
        await turntable.close()


async def test_moves_work_again_after_a_stop(monkeypatch):
    turntable, device = make_turntable(monkeypatch)
    try:
        move = asyncio.create_task(turntable.go_for(0, 1.0))
        await asyncio.sleep(MOVE_TIME_S / 3)
        await turntable.stop()
        with pytest.raises(CTAborted):
            await move

        await turntable.go_for(0, 0.25)
        assert device.angle == pytest.approx(90.0)
    finally:
        await turntable.close()


# ----------------------------------------------------------------------
# Zeroing and unsupported APIs
# ----------------------------------------------------------------------


async def test_reset_zero_position(monkeypatch):
    turntable, device = make_turntable(monkeypatch)
    device.angle = 137.0
    try:
        await turntable.reset_zero_position(0)
        assert any("SETZERO" in c for c in device.commands)
        assert await turntable.get_position() == pytest.approx(0.0)
    finally:
        await turntable.close()


async def test_reset_zero_position_with_an_offset_is_rejected(monkeypatch):
    turntable, _ = make_turntable(monkeypatch)
    try:
        with pytest.raises(NotImplementedError) as excinfo:
            await turntable.reset_zero_position(0.25)
        assert "current position" in str(excinfo.value)
    finally:
        await turntable.close()


async def test_set_power_and_set_rpm_explain_themselves(monkeypatch):
    turntable, _ = make_turntable(monkeypatch)
    try:
        with pytest.raises(NotImplementedError) as excinfo:
            await turntable.set_power(0.5)
        assert "go_to()" in str(excinfo.value)

        with pytest.raises(NotImplementedError) as excinfo:
            await turntable.set_rpm(1.0)
        assert "go_for()" in str(excinfo.value)
    finally:
        await turntable.close()


async def test_get_geometries_is_empty(monkeypatch):
    turntable, _ = make_turntable(monkeypatch)
    try:
        assert await turntable.get_geometries() == []
    finally:
        await turntable.close()


# ----------------------------------------------------------------------
# Speed selection
# ----------------------------------------------------------------------


async def test_faster_rpm_selects_a_lower_grade(monkeypatch):
    """The inversion, pinned.

    On this hardware a higher speed grade turns *slower* (grade 127 measured
    77 s/rev against grade 6's 42 s/rev), so asking for more rpm has to pick a
    smaller number. Written against the ends of `_SPEED_CURVE` rather than
    literal grades, so re-running scripts/calibrate_speed.py and pasting a new
    table doesn't invalidate the test.
    """
    fastest_grade = min(turntable_mod._SPEED_CURVE, key=lambda point: -point[1])[0]
    slowest_grade = min(turntable_mod._SPEED_CURVE, key=lambda point: point[1])[0]
    assert fastest_grade < slowest_grade, "curve no longer inverted - update this test"

    turntable, device = make_turntable(monkeypatch, speed_grade=50)
    try:
        await turntable.go_for(99.0, 0.05)  # far above anything measured
        assert device.speed_grade == fastest_grade

        await turntable.go_for(0.01, 0.05)  # far below
        assert device.speed_grade == slowest_grade
    finally:
        await turntable.close()


async def test_rpm_between_measured_points_interpolates(monkeypatch):
    """A request inside the measured range lands strictly between the two
    bracketing grades rather than snapping to an endpoint."""
    low_rpm, high_rpm = turntable_mod._RPM_TO_GRADE[0][0], turntable_mod._RPM_TO_GRADE[-1][0]
    midpoint = (low_rpm + high_rpm) / 2

    turntable, device = make_turntable(monkeypatch)
    try:
        await turntable.go_for(midpoint, 0.05)
        assert (
            turntable_mod._RPM_TO_GRADE[-1][1]
            < device.speed_grade
            < turntable_mod._RPM_TO_GRADE[0][1]
        )
    finally:
        await turntable.close()


def test_speed_curve_is_invertible():
    """Guards a future paste-in from scripts/calibrate_speed.py.

    The bench unit saturates - grades 25, 50, 100 and 127 all turn at 77.3
    s/rev - so the raw calibration output contains several grades sharing one
    rpm. Those aliases must be collapsed before the table lands here, or
    `grade_for_rpm` picks an arbitrary one of them for the slowest speed.
    """
    grades = [grade for grade, _ in turntable_mod._SPEED_CURVE]
    rpms = [rpm for _, rpm in turntable_mod._SPEED_CURVE]

    assert grades == sorted(grades), "curve must be ascending by grade"
    assert len(set(grades)) == len(grades), "duplicate grade in the curve"
    assert len(set(rpms)) == len(rpms), "duplicate rpm - inverse lookup is ambiguous"
    assert rpms == sorted(rpms, reverse=True), (
        "rpm must fall monotonically as grade rises; a plateau or kink means "
        "interpolation is unsound and the mapping needs nearest-point selection"
    )
    assert min(grades) >= turntable_mod._MIN_SPEED_GRADE
    assert max(grades) == turntable_mod._SATURATION_GRADE


async def test_grade_above_saturation_still_works_but_warns(monkeypatch, caplog):
    """127 is accepted by the firmware and turns at the same speed as 25."""
    turntable, device = make_turntable(monkeypatch, speed_grade=5)
    try:
        with caplog.at_level("WARNING"):
            await turntable.do_command({"command": "set_speed", "grade": 127})
        assert device.speed_grade == 127
        assert "saturation" in caplog.text
    finally:
        await turntable.close()


def test_rpm_and_grade_lookups_are_consistent():
    """Round-tripping a measured point through both directions returns it."""
    for grade, rpm in turntable_mod._SPEED_CURVE:
        assert turntable_mod.rpm_for_grade(grade) == pytest.approx(rpm)
        assert turntable_mod.grade_for_rpm(rpm) == grade


async def test_rpm_never_selects_a_grade_the_firmware_rejects(monkeypatch):
    """Grade 0 answers CR+ERR=81, so the rpm mapping must never produce it -
    however the curve is replaced."""

    class Strict(FakeDevice):
        def __call__(self, device, command):
            if "SETSPEED(0)" in command:
                self.commands.append(command)
                device.push(b"CR+ERR=81;")
                return
            super().__call__(device, command)

    turntable, device = make_turntable(monkeypatch, device=Strict())
    try:
        for rpm in (0.001, 0.5, 1.0, 1.5, 10.0, 1000.0):
            await turntable.go_for(rpm, 0.02)
            assert turntable_mod._MIN_SPEED_GRADE <= device.speed_grade
            assert device.speed_grade <= turntable_mod._MAX_SPEED_GRADE
    finally:
        await turntable.close()


def test_rpm_lookup_clamps_instead_of_extrapolating():
    """Past the ends of the curve we know nothing, so don't invent values."""
    grades = [grade for grade, _ in turntable_mod._SPEED_CURVE]
    for rpm in (0.0, 0.001, 1e6):
        assert min(grades) <= turntable_mod.grade_for_rpm(rpm) <= max(grades)

    rpms = [rpm for _, rpm in turntable_mod._SPEED_CURVE]
    for grade in (-50, 0, 500):
        assert min(rpms) <= turntable_mod.rpm_for_grade(grade) <= max(rpms)


async def test_is_powered_fraction_follows_speed_not_grade_number(monkeypatch):
    """`grade / 127` would report this upside down."""
    fastest_grade = max(turntable_mod._SPEED_CURVE, key=lambda point: point[1])[0]
    slowest_grade = min(turntable_mod._SPEED_CURVE, key=lambda point: point[1])[0]

    turntable, _ = make_turntable(monkeypatch, speed_grade=fastest_grade)
    try:
        move = asyncio.create_task(turntable.go_for(0, 0.25))
        await asyncio.sleep(MOVE_TIME_S / 2)
        _, fast_fraction = await turntable.is_powered()
        await move
    finally:
        await turntable.close()

    turntable, _ = make_turntable(monkeypatch, speed_grade=slowest_grade)
    try:
        move = asyncio.create_task(turntable.go_for(0, 0.25))
        await asyncio.sleep(MOVE_TIME_S / 2)
        _, slow_fraction = await turntable.is_powered()
        await move
    finally:
        await turntable.close()

    assert fast_fraction == pytest.approx(1.0)
    assert slow_fraction < fast_fraction


async def test_zero_rpm_falls_back_to_the_configured_grade(monkeypatch):
    turntable, device = make_turntable(monkeypatch, speed_grade=7)
    try:
        await turntable.go_for(0, 0.1)
        assert device.speed_grade == 7
    finally:
        await turntable.close()


async def test_extra_overrides_the_rpm_mapping(monkeypatch):
    turntable, device = make_turntable(monkeypatch, speed_grade=5)
    try:
        await turntable.go_for(2.0, 0.1, extra={"speed_grade": 33})
        assert device.speed_grade == 33
    finally:
        await turntable.close()


async def test_unchanged_speed_is_not_resent(monkeypatch):
    """A sweep shouldn't pay a SETSPEED round trip on every step."""
    turntable, device = make_turntable(monkeypatch, speed_grade=5)
    try:
        for _ in range(4):
            await turntable.go_for(0, 0.05)
        assert len([c for c in device.commands if "SETSPEED" in c]) == 1
    finally:
        await turntable.close()


# ----------------------------------------------------------------------
# DoCommand
# ----------------------------------------------------------------------


async def test_do_command_set_speed(monkeypatch):
    turntable, device = make_turntable(monkeypatch, speed_grade=5)
    try:
        assert await turntable.do_command({"command": "set_speed", "grade": 42}) == {
            "speed_grade": 42
        }
        assert device.speed_grade == 42

        # It also becomes the default for later moves that don't specify one.
        await turntable.go_for(0, 0.05)
        assert device.speed_grade == 42
    finally:
        await turntable.close()


@pytest.mark.parametrize("grade", [-1, 0, 128, "fast", None])
async def test_do_command_set_speed_rejects_bad_grades(monkeypatch, grade):
    turntable, _ = make_turntable(monkeypatch)
    try:
        with pytest.raises(ValueError):
            await turntable.do_command({"command": "set_speed", "grade": grade})
    finally:
        await turntable.close()


async def test_do_command_to_zero_blocks_on_motion(monkeypatch):
    turntable, device = make_turntable(monkeypatch)
    device.angle = 137.0
    try:
        start = time.monotonic()
        assert await turntable.do_command({"command": "to_zero"}) == {"ok": True}
        assert time.monotonic() - start >= MOVE_TIME_S
        assert await turntable.get_position() == pytest.approx(0.0)
    finally:
        await turntable.close()


async def test_do_command_raw_returns_tokens(monkeypatch):
    turntable, _ = make_turntable(monkeypatch)
    try:
        result = await turntable.do_command({"command": "raw", "ct": "CT+GETPN();"})
        assert result["ok"] is True
        assert {"kind": "kv", "name": "PN", "value": "MT400RUBL100ProV6", "raw": "PN=MT400RUBL100ProV6"} in result["tokens"]
    finally:
        await turntable.close()


async def test_do_command_raw_reports_device_errors_as_data(monkeypatch):
    """Probing an unsupported command is a normal thing to do with `raw`."""

    class Rejecting(FakeDevice):
        def __call__(self, device, command):
            self.commands.append(command)
            if "HEARTBEAT" in command:
                device.push(b"CR+ERR=51;CR+OK;##")
                return
            super().__call__(device, command)

    turntable, _ = make_turntable(monkeypatch, device=Rejecting())
    try:
        result = await turntable.do_command({"command": "raw", "ct": "CT+HEARTBEAT(0);"})
        assert result["ok"] is False
        assert result["error_code"] == 51
    finally:
        await turntable.close()


async def test_do_command_get_info(monkeypatch):
    turntable, device = make_turntable(monkeypatch, speed_grade=11)
    device.angle = -146.55
    try:
        info = await turntable.do_command({"command": "get_info"})
        assert info["offset_angle_deg"] == pytest.approx(-146.55)
        assert info["position_rev"] == pytest.approx(-146.55 / 360.0)
        assert info["speed_grade"] == 11
        assert info["invert_direction"] is False
        assert info["is_moving"] is False
        assert info["link_stats"]["commands"] > 0
        assert info["link_stats"]["timeouts"] == 0
    finally:
        await turntable.close()


@pytest.mark.parametrize(
    "command,fragment",
    [
        ({}, "Supported: get_info"),
        ({"command": 5}, "Supported: get_info"),
        ({"command": "sweep"}, "Supported: get_info"),
        ({"command": "raw"}, "CT+GETPN();"),
    ],
)
async def test_do_command_rejects_bad_input_with_guidance(monkeypatch, command, fragment):
    turntable, _ = make_turntable(monkeypatch)
    try:
        with pytest.raises(ValueError, match=re.escape(fragment)):
            await turntable.do_command(command)
    finally:
        await turntable.close()


class DamagedAngleReplies(FakeDevice):
    """A turntable whose next `damaged` position replies carry no angle."""

    def __init__(self, damaged, **kwargs):
        super().__init__(**kwargs)
        self.damaged = damaged

    def __call__(self, device, command):
        if "GETOFFSETANGLE" in command and self.damaged > 0:
            self.damaged -= 1
            self.commands.append(command)
            device.push(b"CR+OK;")
            return
        super().__call__(device, command)


async def test_get_position_asks_again_after_one_damaged_reply(monkeypatch):
    # CONSULT-2377: one bad reply must not read as "turntable offline".
    device = DamagedAngleReplies(damaged=1, angle=90.0)
    turntable, _ = make_turntable(monkeypatch, device)
    try:
        assert await turntable.get_position() == pytest.approx(0.25)
        assert device.commands.count("CT+GETOFFSETANGLE();") == 2
    finally:
        await turntable.close()


async def test_get_position_gives_up_after_two_damaged_replies(monkeypatch):
    device = DamagedAngleReplies(damaged=2, angle=90.0)
    turntable, _ = make_turntable(monkeypatch, device)
    try:
        with pytest.raises(RuntimeError, match="no OffsetAngle"):
            await turntable.get_position()
    finally:
        await turntable.close()
