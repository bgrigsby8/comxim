"""
SerialLink tests against a fake port (see fake_serial.py). These cover the
behaviours the acceptance criteria hang on: an ACK is not a move, `stop()`
interrupts a wait, a heartbeat storm never desyncs the parser, and an unplug
produces a clear error that a retry recovers from.
"""

import threading
import time

import pytest
import serial_link
from fake_serial import FakeSerial
from serial_link import (
    CTAborted,
    CTError,
    CTLinkError,
    CTTimeout,
    SerialLink,
    find_port,
    parse_kv,
)


@pytest.fixture(autouse=True)
def fast_open(monkeypatch):
    """Skip the 300ms post-open drain so tests aren't dominated by it."""
    monkeypatch.setattr(serial_link, "_DRAIN_S", 0.0)


def make_link(responder=None, heartbeat=True, monkeypatch=None, **kwargs):
    """Build a SerialLink wired to a FakeSerial, and return both."""
    holder = {}

    def factory(**serial_kwargs):
        holder["serial"] = FakeSerial(responder=responder, heartbeat=heartbeat, **serial_kwargs)
        return holder["serial"]

    monkeypatch.setattr(serial_link.serial, "Serial", factory)
    link = SerialLink(path="/dev/fake", command_timeout_s=2.0, **kwargs)
    link.open()
    return link, holder["serial"]


def echo_ok(device, command):
    """Responder: ACK everything, with the canned replies for the queries."""
    if "GETPN" in command:
        device.push(b"PN=MT400RUBL100ProV6;CR+OK;")
    elif "GETFWV" in command:
        device.push(b"FWV=FW V2R05C02;CR+OK;")
    elif "GETOFFSETANGLE" in command:
        device.push(b"OffsetAngle= -146.55\xb0\xb0\r\nCR+OK;")
    elif "HEARTBEAT" in command:
        device.push(b"CR+ERR=51;CR+OK;##")
    else:
        device.push(b"CR+OK;")


# ----------------------------------------------------------------------
# Command round trips
# ----------------------------------------------------------------------


def test_link_test_round_trip(monkeypatch):
    link, device = make_link(responder=echo_ok, monkeypatch=monkeypatch)
    try:
        tokens = link.send("CT();")
        assert [t.kind for t in tokens] == ["ok"]
        assert device.written == ["CT();"]
    finally:
        link.close()


def test_send_appends_missing_terminator(monkeypatch):
    link, device = make_link(responder=echo_ok, monkeypatch=monkeypatch)
    try:
        link.send("CT+SETZERO()")
        assert device.written == ["CT+SETZERO();"]
    finally:
        link.close()


def test_send_returns_key_value_tokens(monkeypatch):
    link, _ = make_link(responder=echo_ok, monkeypatch=monkeypatch)
    try:
        assert parse_kv(link.send("CT+GETPN();")) == {"pn": "MT400RUBL100ProV6"}
        assert parse_kv(link.send("CT+GETFWV();")) == {"fwv": "FW V2R05C02"}
    finally:
        link.close()


def test_error_response_raises_with_a_readable_message(monkeypatch):
    link, _ = make_link(responder=echo_ok, monkeypatch=monkeypatch)
    try:
        with pytest.raises(CTError) as excinfo:
            link.send("CT+HEARTBEAT(0);")
        assert excinfo.value.code == 51
        assert "unrecognized command name" in str(excinfo.value)
    finally:
        link.close()


def test_silence_raises_timeout_not_a_hang(monkeypatch):
    link, _ = make_link(responder=lambda d, c: None, monkeypatch=monkeypatch)
    try:
        with pytest.raises(CTTimeout):
            link.send("CT();", timeout=0.3)
    finally:
        link.close()


def test_heartbeat_storm_does_not_desync_over_many_commands(monkeypatch):
    """The 100-consecutive-moves acceptance criterion, minus the mechanics."""
    link, _ = make_link(responder=echo_ok, monkeypatch=monkeypatch)
    try:
        for _ in range(100):
            assert parse_kv(link.send("CT+GETOFFSETANGLE();"))["offsetangle"].startswith(
                "-146.55"
            )
    finally:
        link.close()


def test_late_reply_to_a_timed_out_command_is_not_misattributed(monkeypatch):
    """A stale response must not be handed to the *next* command."""

    def responder(device, command):
        # Silent for GETPN; GETFWV is answered when it is written. (Pushing the
        # FWV reply before calling send() raced the reader thread: if it was
        # read first, send() discarded it as stale and the test timed out.)
        if "GETFWV" in command:
            device.push(b"FWV=FW V2R05C02;CR+OK;")

    link, device = make_link(responder=responder, monkeypatch=monkeypatch)
    try:
        with pytest.raises(CTTimeout):
            link.send("CT+GETPN();", timeout=0.2)

        # The device finally answers the old command.
        device.push(b"PN=STALE;CR+OK;")
        time.sleep(0.1)

        values = parse_kv(link.send("CT+GETFWV();", timeout=1.0))
        assert "pn" not in values
        assert values["fwv"] == "FW V2R05C02"
    finally:
        link.close()


# ----------------------------------------------------------------------
# Events
# ----------------------------------------------------------------------


def test_ack_is_not_motion_completion(monkeypatch):
    """`CT+TURNSINGLE` ACKs immediately; TB_END lands seconds later."""

    def responder(device, command):
        device.push(b"CR+OK;")
        if "TURNSINGLE" in command:
            device.push_later(b"CR+EVENT=TB_PAUSE;CR+EVENT=TB_END;", 0.3)

    link, _ = make_link(responder=responder, monkeypatch=monkeypatch)
    try:
        start = time.monotonic()
        link.send("CT+TURNSINGLE(0,90);")
        assert time.monotonic() - start < 0.2  # the ACK came back at once

        token = link.wait_for_event(["TB_END"], timeout=5.0)
        assert token.name == "TB_END"
        assert time.monotonic() - start >= 0.3  # ...but the move took its time
    finally:
        link.close()


def test_event_arriving_before_the_wait_starts_is_buffered(monkeypatch):
    link, device = make_link(responder=echo_ok, monkeypatch=monkeypatch)
    try:
        device.push(b"CR+EVENT=TB_END;")
        time.sleep(0.1)
        assert link.wait_for_event(["TB_END"], timeout=1.0).name == "TB_END"
    finally:
        link.close()


def test_wait_skips_events_it_was_not_asked_for(monkeypatch):
    link, device = make_link(responder=echo_ok, monkeypatch=monkeypatch)
    try:
        device.push(b"CR+EVENT=TB_PAUSE;CR+EVENT=TB_END;")
        time.sleep(0.1)
        assert link.wait_for_event(["TB_END"], timeout=1.0).name == "TB_END"
    finally:
        link.close()


def test_clear_events_drops_a_stale_tb_end(monkeypatch):
    """Without this, a leftover TB_END would end the *next* move instantly."""
    link, device = make_link(responder=echo_ok, monkeypatch=monkeypatch)
    try:
        device.push(b"CR+EVENT=TB_END;")
        time.sleep(0.1)
        link.clear_events()
        with pytest.raises(CTTimeout):
            link.wait_for_event(["TB_END"], timeout=0.3)
    finally:
        link.close()


def test_missing_event_times_out_with_a_diagnosable_message(monkeypatch):
    link, _ = make_link(responder=echo_ok, monkeypatch=monkeypatch)
    try:
        with pytest.raises(CTTimeout) as excinfo:
            link.wait_for_event(["TB_END"], timeout=0.2)
        assert "motion_timeout_s" in str(excinfo.value)
    finally:
        link.close()


def test_position_is_readable_while_a_move_is_in_flight(monkeypatch):
    """`wait_for_event` must not hold the command lock."""

    def responder(device, command):
        if "GETOFFSETANGLE" in command:
            device.push(b"OffsetAngle= 45.00\xb0\r\nCR+OK;")
        else:
            device.push(b"CR+OK;")
            if "TURNSINGLE" in command:
                device.push_later(b"CR+EVENT=TB_END;", 0.5)

    link, _ = make_link(responder=responder, monkeypatch=monkeypatch)
    try:
        link.send("CT+TURNSINGLE(0,90);")
        waiter = threading.Thread(target=link.wait_for_event, args=(["TB_END"], 5.0))
        waiter.start()

        time.sleep(0.1)
        assert parse_kv(link.send("CT+GETOFFSETANGLE();"))["offsetangle"].startswith("45.00")
        # ...and came back before TB_END, not after queueing behind the wait.
        assert waiter.is_alive()

        waiter.join(timeout=5.0)
        assert not waiter.is_alive()
    finally:
        link.close()


# ----------------------------------------------------------------------
# Stop
# ----------------------------------------------------------------------


def test_abort_waits_interrupts_an_in_flight_wait(monkeypatch):
    link, _ = make_link(responder=echo_ok, monkeypatch=monkeypatch)
    result = {}

    def wait():
        try:
            link.wait_for_event(["TB_END"], timeout=30.0)
        except CTAborted as exc:
            result["aborted"] = exc

    try:
        waiter = threading.Thread(target=wait)
        waiter.start()
        time.sleep(0.1)

        start = time.monotonic()
        link.abort_waits()
        waiter.join(timeout=5.0)

        assert "aborted" in result
        assert time.monotonic() - start < 1.0
    finally:
        link.close()


def test_abort_does_not_poison_the_next_wait(monkeypatch):
    link, device = make_link(responder=echo_ok, monkeypatch=monkeypatch)
    try:
        link.abort_waits()
        device.push(b"CR+EVENT=TB_END;")
        time.sleep(0.1)
        # A wait started *after* the abort sees a fresh generation.
        assert link.wait_for_event(["TB_END"], timeout=1.0).name == "TB_END"
    finally:
        link.close()


# ----------------------------------------------------------------------
# Connection loss
# ----------------------------------------------------------------------


def test_unplug_mid_wait_surfaces_a_clear_error(monkeypatch):
    import serial

    link, device = make_link(responder=echo_ok, monkeypatch=monkeypatch)
    try:
        device.fail_read = serial.SerialException("device reports readiness but returned no data")

        with pytest.raises(CTLinkError) as excinfo:
            link.wait_for_event(["TB_END"], timeout=5.0)
        message = str(excinfo.value)
        assert "/dev/fake" in message
        assert "USB cable" in message
    finally:
        link.close()


def test_retry_after_replug_reopens_without_a_restart(monkeypatch):
    import serial

    link, device = make_link(responder=echo_ok, monkeypatch=monkeypatch)
    try:
        device.fail_read = serial.SerialException("unplugged")
        with pytest.raises(CTLinkError):
            link.send("CT();")

        # "Replug": the next open() gets a healthy port.
        assert not link.is_open
        assert [t.kind for t in link.send("CT();")] == ["ok"]
    finally:
        link.close()


def test_close_releases_the_port(monkeypatch):
    """The port is claimed exclusively, so a link that kept it after close()
    would lock out the next open."""
    link, device = make_link(responder=echo_ok, monkeypatch=monkeypatch)
    link.close()
    assert not device.is_open
    assert not link.is_open


def test_open_failure_names_the_port_and_the_usual_cause(monkeypatch):
    import serial

    def boom(**kwargs):
        raise serial.SerialException("No such file or directory")

    monkeypatch.setattr(serial_link.serial, "Serial", boom)
    link = SerialLink(path="/dev/ttyUSB9")
    with pytest.raises(CTLinkError) as excinfo:
        link.send("CT();")
    message = str(excinfo.value)
    assert "/dev/ttyUSB9" in message
    # A busy port is the most common open failure once viam-server is running
    # the module, so point at it rather than making the user guess.
    assert "lsof" in message


def test_port_is_claimed_exclusively(monkeypatch):
    """Two readers on one tty silently corrupt each other on Linux; claiming
    the port turns that into an immediate, legible failure instead."""
    seen = []

    def factory(**kwargs):
        seen.append(dict(kwargs))
        return FakeSerial(responder=echo_ok, **kwargs)

    monkeypatch.setattr(serial_link.serial, "Serial", factory)
    link = SerialLink(path="/dev/fake")
    try:
        link.open()
        assert seen[0]["exclusive"] is True
    finally:
        link.close()


def test_open_retries_without_exclusive_where_unsupported(monkeypatch):
    """`exclusive` is POSIX-only in pyserial - don't refuse to run without it."""
    seen = []

    def factory(**kwargs):
        seen.append(dict(kwargs))
        if "exclusive" in kwargs:
            raise TypeError("__init__() got an unexpected keyword argument 'exclusive'")
        return FakeSerial(responder=echo_ok, **kwargs)

    monkeypatch.setattr(serial_link.serial, "Serial", factory)
    link = SerialLink(path="/dev/fake")
    try:
        link.open()
        assert link.is_open
        assert len(seen) == 2
        assert "exclusive" not in seen[1]
        assert [t.kind for t in link.send("CT();")] == ["ok"]
    finally:
        link.close()


# ----------------------------------------------------------------------
# Port discovery
# ----------------------------------------------------------------------


class FakePort:
    def __init__(self, device, vid=None, pid=None):
        self.device = device
        self.vid = vid
        self.pid = pid


def set_ports(monkeypatch, ports):
    monkeypatch.setattr(serial_link.list_ports, "comports", lambda: ports)


def test_find_port_prefers_the_ch340_by_vid_pid(monkeypatch):
    set_ports(
        monkeypatch,
        [
            FakePort("/dev/ttyUSB0", vid=0x0403, pid=0x6001),
            FakePort("/dev/ttyUSB1", vid=serial_link.CH340_VID, pid=serial_link.CH340_PID),
        ],
    )
    assert find_port() == "/dev/ttyUSB1"


def test_find_port_falls_back_to_a_usb_serial_name(monkeypatch):
    set_ports(monkeypatch, [FakePort("/dev/cu.Bluetooth"), FakePort("/dev/ttyUSB0")])
    assert find_port() == "/dev/ttyUSB0"


def test_find_port_error_lists_what_it_did_see(monkeypatch):
    set_ports(monkeypatch, [FakePort("/dev/cu.Bluetooth-Incoming-Port")])
    with pytest.raises(CTLinkError) as excinfo:
        find_port()
    assert "/dev/cu.Bluetooth-Incoming-Port" in str(excinfo.value)
    assert "serial_path" in str(excinfo.value)


def test_garbled_ack_completes_the_command(monkeypatch):
    # CONSULT-2305: `CR+OKG` instead of `CR+OK;` must not time the command out.
    link, _ = make_link(responder=lambda device, command: device.push(b"CR+OKG;"), monkeypatch=monkeypatch)
    try:
        tokens = link.send("CT+TURNSINGLE(1,10.00);")
        assert [t.kind for t in tokens] == ["ok"]
    finally:
        link.close()


# ----------------------------------------------------------------------
# Replies that lose their final `;` (CONSULT-2377)
# ----------------------------------------------------------------------


class ListLogger:
    """Collects warnings so a test can read what the link reported."""

    def __init__(self):
        self.warnings = []

    def warning(self, message):
        self.warnings.append(message)

    def debug(self, message):
        pass

    info = error = debug


class UnterminatedOnce:
    """Answers the first GETOFFSETANGLE with the ACK's `;` replaced by `ending`,
    and everything after that normally."""

    def __init__(self, ending):
        self.ending = ending
        self.damaged = False

    def __call__(self, device, command):
        if "GETOFFSETANGLE" in command and not self.damaged:
            self.damaged = True
            device.push(b"OffsetAngle= -146.55\xb0\xb0\r\nCR+OK" + self.ending)
        else:
            echo_ok(device, command)


@pytest.mark.parametrize("ending", [b"G", b""])
def test_reply_without_its_terminator_completes_once_the_line_is_quiet(monkeypatch, ending):
    logger = ListLogger()
    link, _ = make_link(responder=UnterminatedOnce(ending), monkeypatch=monkeypatch, logger=logger)
    try:
        started = time.monotonic()
        values = parse_kv(link.send("CT+GETOFFSETANGLE();"))
        # Well inside the 2s command timeout, heartbeats arriving throughout.
        assert time.monotonic() - started < 1.5
        assert values["offsetangle"].startswith("-146.55")

        # The leftover is gone: the next reply is read on its own.
        values = parse_kv(link.send("CT+GETOFFSETANGLE();"))
        assert values["offsetangle"].startswith("-146.55")

        assert link.stats()["unterminated_replies"] == 1
        assert link.stats()["timeouts"] == 0
    finally:
        link.close()

    report = next(w for w in logger.warnings if "without a terminator" in w)
    # The warning carries the raw bytes, so the log shows what really arrived.
    assert "OffsetAngle= -146.55" in report
    assert "seconds ago, raw" in report


def test_a_token_still_arriving_is_not_cut_short(monkeypatch):
    # A reply split across two reads a moment apart is one reply, not two.
    def split_reply(device, command):
        device.push(b"PN=MT400RU")
        device.push_later(b"BL100ProV6;CR+OK;", 0.1)

    link, _ = make_link(responder=split_reply, monkeypatch=monkeypatch)
    try:
        assert parse_kv(link.send("CT+GETPN();"))["pn"] == "MT400RUBL100ProV6"
        assert link.stats()["unterminated_replies"] == 0
    finally:
        link.close()


def test_timeout_warning_shows_what_the_turntable_sent(monkeypatch):
    logger = ListLogger()
    link, _ = make_link(
        responder=lambda device, command: device.push(b"Nonsense;"),
        monkeypatch=monkeypatch,
        logger=logger,
    )
    try:
        with pytest.raises(CTTimeout):
            link.send("CT();", timeout=0.3)
        assert link.stats()["timeouts"] == 1
        assert link.stats()["unrecognized_tokens"] == 1
    finally:
        link.close()

    assert any("unrecognized" in w and "Nonsense" in w for w in logger.warnings)
    timeout = next(w for w in logger.warnings if "no CR+OK/CR+ERR" in w)
    assert "Nonsense" in timeout and "seconds ago, raw" in timeout
