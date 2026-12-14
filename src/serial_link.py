"""
serial_link.py
--------------
Owns the USB-serial connection to a ComXim turntable and turns the messy
half-duplex stream described in ``ct_protocol`` into two clean, blocking
primitives:

    link.send("CT+TURNSINGLE(0,90);")        -> returns when the device ACKs
    link.wait_for_event(["TB_END"], 120.0)   -> returns when motion finishes

Those are two separate waits on purpose. ``CT+TURNSINGLE`` answers ``CR+OK;``
*immediately* - that is an acknowledgement of receipt, not of motion. The
turntable then spends 8-19 seconds actually turning (for a 90 deg step,
depending on speed grade) and finally emits
``CR+EVENT=TB_PAUSE;CR+EVENT=TB_END;``. Anything that sleeps a fixed duration
instead of waiting for ``TB_END`` will be wrong on some speed grade.

Concurrency model:

* A **background reader thread** owns all reads. It never blocks on anything
  but the serial port, so heartbeat ``#`` bytes and asynchronous events keep
  draining even while a caller is parked waiting for ``TB_END``.
* ``_io_lock`` serializes *command round trips* (write, then read to the
  ``CR+OK``/``CR+ERR``). It is deliberately **not** held across a motion wait,
  so ``get_position`` can be polled mid-move and ``stop`` can cut in.
* Waiters block on a ``Condition`` the reader signals. Every wait also watches
  a stop generation counter and the link's error state, so an abort or an
  unplug wakes them immediately instead of burning the full timeout.

Everything here is blocking/threaded. The Viam model drives it from an executor.
"""

import threading
import time
from collections import deque
from typing import Deque, Dict, Iterable, List, Optional, Tuple

import serial
from serial.tools import list_ports

from ct_protocol import ERR, EVENT, OK, OTHER, Token, Tokenizer, describe_error

# The CH340 USB-serial bridge these turntables ship with. Used to pick the right
# port when `serial_path` is left out of the config.
CH340_VID = 0x1A86
CH340_PID = 0x7523

# How long a reader-thread read() blocks before looping. Short enough that
# close() and unplug detection stay responsive, long enough not to spin.
_READ_TIMEOUT_S = 0.2

# Granularity of condition-variable waits. Waiters re-check abort/error state
# this often even if nothing is signalled.
_POLL_INTERVAL_S = 0.1

# After opening the port, swallow whatever the device has already queued up
# (stale heartbeats, a leftover event from before we attached) for this long.
_DRAIN_S = 0.3

# A partial token that has sat unchanged this long is taken as finished. The
# turntable has been seen to send a reply whose final `;` is wrong or missing
# (CONSULT-2305, CONSULT-2377); a whole reply arrives within milliseconds, so a
# token still open after this is not going to be closed. Heartbeat bytes don't
# count as activity: they keep arriving once a second forever.
_IDLE_FLUSH_S = 0.3

# How many of the most recent reads are kept, raw, to show in a warning when a
# reply goes wrong. A run of nothing but heartbeat bytes counts as one.
_RX_HISTORY = 24


class CTError(Exception):
    """The device answered `CR+ERR=nn` to a command we sent."""

    def __init__(self, code: int, command: str):
        self.code = code
        self.command = command
        super().__init__(f"{command} -> CR+ERR={code} ({describe_error(code)})")


class CTTimeout(Exception):
    """No response (or no expected event) arrived before the deadline."""


class CTAborted(Exception):
    """A wait was cut short by `stop()`."""


class CTLinkError(Exception):
    """The serial port is unavailable - never opened, or vanished mid-session."""


def find_port() -> str:
    """Guess the turntable's serial device.

    Prefers a CH340 by USB VID:PID, then any ttyUSB/ttyACM (or macOS
    usbserial/wchusbserial) device. Raises CTLinkError with the ports it did
    see, so a wrong-cable situation is diagnosable from the log alone.
    """
    ports = list(list_ports.comports())

    for port in ports:
        if port.vid == CH340_VID and port.pid == CH340_PID:
            return port.device

    for port in ports:
        name = port.device
        if any(
            marker in name
            for marker in ("ttyUSB", "ttyACM", "usbserial", "wchusbserial", "usbmodem")
        ):
            return name

    seen = ", ".join(p.device for p in ports) or "none"
    raise CTLinkError(
        "no ComXim turntable serial port found (looked for CH340 "
        f"{CH340_VID:04x}:{CH340_PID:04x}, then ttyUSB/ttyACM); ports present: {seen}. "
        "Set `serial_path` explicitly if the device enumerates differently."
    )


class SerialLink:
    """A single owned connection to one turntable.

    Construction does no I/O; the port opens on the first `send()` (or an
    explicit `open()`). That keeps a missing device from breaking machine
    configuration, and makes replug recovery just "try again".
    """

    def __init__(
        self,
        path: Optional[str] = None,
        baud_rate: int = 115200,
        command_timeout_s: float = 3.0,
        logger=None,
    ):
        self._configured_path = path
        self._baud_rate = baud_rate
        self._command_timeout_s = command_timeout_s
        self._log = logger

        self._io_lock = threading.RLock()
        self._cond = threading.Condition()

        self._ser: Optional[serial.Serial] = None
        self._reader: Optional[threading.Thread] = None
        self._tokenizer = Tokenizer()
        self._closing = False

        # Guarded by _cond.
        # The tokenizer's held partial token as of the last read, and when it
        # last changed - what the idle flush measures.
        self._pending_seen = ""
        self._pending_since = 0.0
        # The last few reads exactly as they arrived (heartbeats included),
        # as (first arrival, last arrival, bytes), for the warnings below.
        self._rx_history: Deque[Tuple[float, float, bytes]] = deque(maxlen=_RX_HISTORY)
        # Counts since the module started; see stats().
        self._stats: Dict[str, int] = {
            "commands": 0,
            "timeouts": 0,
            "garbled_acks": 0,
            "unterminated_replies": 0,
            "unrecognized_tokens": 0,
        }
        self._responses: List[Token] = []
        self._events: List[Token] = []
        self._error: Optional[str] = None
        # Bumped by abort_waits(); any wait that started at an older generation
        # gives up with CTAborted.
        self._stop_gen = 0

        self.port_path: Optional[str] = None

    # ------------------------------------------------------------------
    # Connection lifecycle
    # ------------------------------------------------------------------

    @property
    def is_open(self) -> bool:
        return self._ser is not None and self._ser.is_open

    def open(self) -> None:
        """Open the port and start the reader thread. Idempotent."""
        with self._io_lock:
            if self.is_open:
                return

            self._teardown()
            path = self._configured_path or find_port()

            settings = dict(
                port=path,
                baudrate=self._baud_rate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=_READ_TIMEOUT_S,
                write_timeout=2.0,
                rtscts=False,
                dsrdtr=False,
                xonxoff=False,
                # Linux does not lock serial ports by default, so a second
                # process (viam-server still running the module, a stray
                # miniterm) can open the same tty and the two readers silently
                # steal bytes from each other. That shows up as
                # "device reports readiness to read but returned no data",
                # which reads like an unplug and isn't. Claiming the port makes
                # the *second* opener fail immediately and say so.
                exclusive=True,
            )

            try:
                self._ser = serial.Serial(**settings)
            except TypeError:
                # `exclusive` is POSIX-only in pyserial; fall back rather than
                # refuse to run on a platform that doesn't support it.
                settings.pop("exclusive")
                try:
                    self._ser = serial.Serial(**settings)
                except (serial.SerialException, OSError) as exc:
                    raise CTLinkError(f"could not open {path}: {exc}") from exc
            except (serial.SerialException, OSError) as exc:
                raise CTLinkError(
                    f"could not open {path}: {exc}. If this says the port is busy, "
                    "another process holds it - check `sudo lsof " + path + "` "
                    "(viam-server running this module is the usual one)."
                ) from exc

            self.port_path = path
            self._closing = False
            with self._cond:
                self._error = None
                self._responses.clear()
                self._events.clear()
                self._pending_seen = ""
                self._rx_history.clear()

            # Flush whatever the device already had queued (heartbeats, a stale
            # event from before we attached) *before* the reader starts, so the
            # tokenizer can be reset with nothing racing it - a leftover partial
            # token would otherwise fuse onto the first real response.
            self._ser.reset_input_buffer()
            time.sleep(_DRAIN_S)
            self._ser.reset_input_buffer()
            self._tokenizer.reset()

            self._reader = threading.Thread(
                target=self._read_loop,
                name=f"comxim-reader[{path}]",
                daemon=True,
            )
            self._reader.start()

            if self._log:
                self._log.info(f"opened turntable serial port {path} @ {self._baud_rate} 8N1")

    def close(self) -> None:
        with self._io_lock:
            self._closing = True
            self._teardown()

    def _teardown(self) -> None:
        """Stop the reader and drop the port. Callers hold _io_lock."""
        ser, self._ser = self._ser, None
        reader, self._reader = self._reader, None

        if ser is not None:
            try:
                ser.close()
            except Exception:  # pragma: no cover - closing a dead port
                pass

        with self._cond:
            self._cond.notify_all()

        if reader is not None and reader is not threading.current_thread():
            reader.join(timeout=2.0)

    def _ensure_open(self) -> None:
        if not self.is_open:
            self.open()

    def drain(self) -> None:
        """Discard buffered responses and events (not the port's own buffer)."""
        with self._cond:
            self._responses.clear()
            self._events.clear()

    def clear_events(self) -> None:
        """Drop buffered events.

        Called immediately before starting a move: a `TB_END` left over from the
        *previous* move would otherwise satisfy this move's wait instantly, and
        `go_to` would return with the table still turning.
        """
        with self._cond:
            self._events.clear()

    # ------------------------------------------------------------------
    # Reader thread
    # ------------------------------------------------------------------

    def _read_loop(self) -> None:
        ser = self._ser
        while ser is not None and not self._closing:
            try:
                # read() honours the port timeout for the first byte; topping up
                # with in_waiting keeps a burst in one decode pass.
                data = ser.read(1)
                if data and ser.in_waiting:
                    data += ser.read(ser.in_waiting)
            except (serial.SerialException, OSError, TypeError, AttributeError) as exc:
                # TypeError/AttributeError show up when the port is closed out
                # from under us by close(); those are expected, not failures.
                if not self._closing:
                    self._fail(f"serial read failed on {self.port_path}: {exc}")
                return

            now = time.monotonic()
            with self._cond:
                tokens: List[Token] = []
                if data:
                    self._record_rx(now, data)
                    tokens = self._tokenizer.feed(data)

                pending = self._tokenizer.pending
                if pending != self._pending_seen:
                    self._pending_seen = pending
                    self._pending_since = now
                elif pending and now - self._pending_since >= _IDLE_FLUSH_S:
                    # The reply's terminator is not coming. Left where it is,
                    # this command would time out and the leftover would fuse
                    # onto the next reply and break that one too.
                    flushed = self._tokenizer.flush()
                    self._pending_seen = ""
                    if flushed:
                        self._stats["unterminated_replies"] += 1
                        if self._log:
                            self._log.warning(
                                f"turntable reply ended without a terminator: {pending!r} sat "
                                f"for {now - self._pending_since:.2f}s; taking it as complete. "
                                f"{self._recent_rx()}"
                            )
                        tokens.extend(flushed)

                if not tokens:
                    continue

                for token in tokens:
                    if token.kind == EVENT:
                        self._events.append(token)
                        if self._log:
                            self._log.debug(f"turntable event: {token.name}")
                    else:
                        if token.kind == OTHER:
                            self._stats["unrecognized_tokens"] += 1
                            if self._log:
                                self._log.warning(
                                    f"turntable sent something unrecognized: {token.raw!r}. "
                                    f"{self._recent_rx()}"
                                )
                        self._responses.append(token)
                self._cond.notify_all()

    def _fail(self, message: str) -> None:
        """Mark the link dead and wake everyone waiting on it."""
        if self._log:
            self._log.error(message)
        with self._cond:
            self._error = message
            self._cond.notify_all()
        try:
            if self._ser is not None:
                self._ser.close()
        except Exception:  # pragma: no cover
            pass
        self._ser = None

    def _record_rx(self, now: float, data: bytes) -> None:
        """Remember one read for _recent_rx. Callers hold _cond.

        Back-to-back heartbeat-only reads fold into one entry, so an idle
        stretch doesn't push the reply that matters out of the history.
        """
        if not data.strip(b"#") and self._rx_history:
            first, _, earlier = self._rx_history[-1]
            if not earlier.strip(b"#"):
                self._rx_history[-1] = (first, now, earlier + data)
                return
        self._rx_history.append((now, now, data))

    def _recent_rx(self) -> str:
        """The last few reads as raw bytes, each with how long ago it arrived.

        Goes into every warning about a reply that went wrong, so the log shows
        what the turntable actually sent and where its heartbeat bytes fell
        around it. Callers hold _cond.
        """
        if not self._rx_history:
            return "Nothing received from the turntable since the port opened."
        now = time.monotonic()
        reads = []
        for first, last, data in self._rx_history:
            if first == last:
                reads.append(f"-{now - first:.2f}s {data!r}")
            else:
                reads.append(f"-{now - first:.2f}s to -{now - last:.2f}s {len(data)} x b'#'")
        return "Last reads from the turntable (seconds ago, raw): " + ", ".join(reads)

    def stats(self) -> Dict[str, int]:
        """How often replies have gone wrong since the module started."""
        with self._cond:
            return dict(self._stats)

    def _check_alive(self) -> None:
        """Raise if the reader reported the port dead. Callers hold _cond."""
        if self._error:
            raise CTLinkError(
                f"{self._error}. Either the device went away (check the USB cable and "
                "`dmesg` for a ch341-uart disconnect) or another process is reading the "
                "same port (`sudo lsof {path}`). The next call will try to reopen it.".format(
                    path=self.port_path or "/dev/ttyUSB0"
                )
            )

    # ------------------------------------------------------------------
    # Command round trip
    # ------------------------------------------------------------------

    def send(self, command: str, timeout: Optional[float] = None) -> List[Token]:
        """Write one CT command and block until the device ACKs or errors.

        Returns every token that arrived up to and including the terminating
        `CR+OK` - so `send("CT+GETPN();")` hands back both the `PN=...` KV token
        and the OK. Raises CTError on `CR+ERR`, CTTimeout on silence,
        CTLinkError if the port is gone.
        """
        command = command.strip()
        if not command.endswith(";"):
            command += ";"

        timeout = self._command_timeout_s if timeout is None else timeout

        with self._io_lock:
            self._ensure_open()
            assert self._ser is not None

            with self._cond:
                self._check_alive()
                # Anything still queued predates this command (a late reply to a
                # timed-out one, say) and would be misattributed.
                if self._responses and self._log:
                    self._log.warning(
                        f"dropping late turntable output before sending {command!r}: "
                        f"{[t.raw for t in self._responses]}"
                    )
                self._responses.clear()
                self._stats["commands"] += 1

            try:
                self._ser.write(command.encode("ascii"))
                self._ser.flush()
            except (serial.SerialException, OSError) as exc:
                self._fail(f"serial write failed on {self.port_path}: {exc}")
                raise CTLinkError(f"could not write {command!r}: {exc}") from exc

            if self._log:
                self._log.debug(f"-> {command}")

            return self._await_response(command, timeout)

    def _await_response(self, command: str, timeout: float) -> List[Token]:
        deadline = time.monotonic() + timeout
        collected: List[Token] = []

        with self._cond:
            while True:
                while self._responses:
                    token = self._responses.pop(0)
                    collected.append(token)
                    if token.kind == OK:
                        if token.raw.upper() != "CR+OK":
                            self._stats["garbled_acks"] += 1
                            if self._log:
                                self._log.warning(
                                    f"turntable ACK for {command!r} arrived garbled as "
                                    f"{token.raw!r}; treating it as CR+OK. {self._recent_rx()}"
                                )
                        if self._log:
                            self._log.debug(f"<- {[t.raw for t in collected]}")
                        return collected
                    if token.kind == ERR:
                        raise CTError(int(token.name), command)

                self._check_alive()

                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    partial = [t.raw for t in collected]
                    message = (
                        f"no CR+OK/CR+ERR for {command!r} within {timeout:g}s"
                        + (f" (got {partial})" if partial else "")
                    )
                    self._stats["timeouts"] += 1
                    # Logged here as well as raised: a caller with a shorter
                    # deadline has already gone by now and never sees this.
                    if self._log:
                        self._log.warning(
                            f"{message}; unfinished token {self._tokenizer.pending!r}. "
                            f"{self._recent_rx()}"
                        )
                    raise CTTimeout(message)
                self._cond.wait(min(remaining, _POLL_INTERVAL_S))

    # ------------------------------------------------------------------
    # Event wait
    # ------------------------------------------------------------------

    def wait_for_event(self, names: Iterable[str], timeout: float) -> Token:
        """Block until one of `names` arrives as a `CR+EVENT`.

        Does not hold the command lock, so other commands (`GETOFFSETANGLE`,
        `SETSTOP`) can run against the device while a move is in flight.
        """
        wanted = {name.upper() for name in names}
        deadline = time.monotonic() + timeout

        with self._cond:
            generation = self._stop_gen
            while True:
                for index, token in enumerate(self._events):
                    if token.name in wanted:
                        del self._events[index]
                        return token

                if self._stop_gen != generation:
                    raise CTAborted(f"wait for {sorted(wanted)} cancelled by stop()")
                self._check_alive()

                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise CTTimeout(
                        f"no {sorted(wanted)} event within {timeout:g}s - the turntable "
                        "may be jammed, or motion_timeout_s may be too low for this "
                        "speed grade"
                    )
                self._cond.wait(min(remaining, _POLL_INTERVAL_S))

    def abort_waits(self) -> None:
        """Wake every in-flight `wait_for_event` with CTAborted."""
        with self._cond:
            self._stop_gen += 1
            self._cond.notify_all()


def parse_kv(tokens: List[Token]) -> Dict[str, str]:
    """Collapse a `send()` result to its `KEY=value` pairs, keyed case-folded."""
    return {t.name.lower(): t.value for t in tokens if t.kind == "kv"}
