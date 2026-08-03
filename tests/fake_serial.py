"""
A scriptable stand-in for `serial.Serial`, so the threaded parts of SerialLink
(reader thread, event routing, stop-interrupts-wait, unplug handling) can be
tested without hardware.

The fake models the two behaviours that make the real device awkward:

* it drips a heartbeat `#` into the stream on a timer, like the firmware does
  and cannot be told not to;
* it can answer a command *now* and emit the motion events *later*, which is the
  whole reason `send()` and `wait_for_event()` are separate calls.
"""

import threading
import time

# Fast enough that a test doesn't wait around, frequent enough to interleave
# with responses the way the real ~1Hz heartbeat does over a long move.
_HEARTBEAT_INTERVAL_S = 0.01


class FakeSerial:
    """Implements the slice of pyserial's API that SerialLink actually uses."""

    def __init__(self, responder=None, heartbeat=True, **kwargs):
        self.is_open = True
        self.written = []
        self._responder = responder
        self._rx = bytearray()
        self._lock = threading.Lock()
        self._timeout = kwargs.get("timeout", 0.2)
        # Set to make the next read() blow up, simulating an unplug.
        self.fail_read = None

        self._stop = threading.Event()
        self._heartbeat_thread = None
        if heartbeat:
            self._heartbeat_thread = threading.Thread(target=self._beat, daemon=True)
            self._heartbeat_thread.start()

    # -- device side ---------------------------------------------------

    def push(self, data: bytes):
        """Queue bytes as if the device had emitted them."""
        with self._lock:
            self._rx.extend(data)

    def push_later(self, data: bytes, delay: float):
        """Emit bytes after a delay - e.g. `TB_END` once the move finishes."""
        timer = threading.Timer(delay, self.push, args=(data,))
        timer.daemon = True
        timer.start()
        return timer

    def _beat(self):
        while not self._stop.wait(_HEARTBEAT_INTERVAL_S):
            self.push(b"#")

    # -- pyserial surface ----------------------------------------------

    def write(self, data: bytes):
        self.written.append(data.decode("ascii"))
        if self._responder is not None:
            self._responder(self, data.decode("ascii"))
        return len(data)

    def flush(self):
        pass

    def read(self, size=1):
        if self.fail_read is not None:
            raise self.fail_read
        deadline = time.monotonic() + self._timeout
        while True:
            with self._lock:
                if self._rx:
                    chunk = bytes(self._rx[:size])
                    del self._rx[:size]
                    return chunk
            if time.monotonic() >= deadline:
                return b""
            time.sleep(0.001)

    @property
    def in_waiting(self):
        if self.fail_read is not None:
            raise self.fail_read
        with self._lock:
            return len(self._rx)

    def reset_input_buffer(self):
        with self._lock:
            self._rx.clear()

    def close(self):
        self._stop.set()
        self.is_open = False
