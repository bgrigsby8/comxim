"""
ct_protocol.py
--------------
Pure parsing for ComXim's "CT" ASCII serial protocol. No I/O lives here so the
nasty real-world byte samples can be replayed in unit tests (see
``tests/test_tokenizer.py``).

The wire format is nominally request/response - you write ``CT+GETPN();`` and
read back ``PN=MT400RUBL100ProV6;CR+OK;`` - but three things make a naive
``readline()`` wrong:

1. **Heartbeat bytes.** The firmware emits ``#`` roughly once a second and
   cannot be told to stop (``CT+HEARTBEAT(0);`` answers ``CR+ERR=51;`` on
   FW V2R05C02). It emits ``###`` in a heartbeat-loss state, which is benign.
   Worse, ``#`` lands *inside* responses: ``b'CR+ERR=51;CR+OK;##'`` is a real
   capture. So ``#`` is stripped everywhere, unconditionally.

2. **Asynchronous events.** ``CR+EVENT=TB_PAUSE;`` (step done) and
   ``CR+EVENT=TB_END;`` (motion done) arrive on the same stream whenever the
   hardware feels like it - typically long after the ``CR+OK;`` that
   acknowledged the command that started the move. They must be routed to a
   separate queue from command responses, not mistaken for one.

3. **Inconsistent terminators.** Most tokens end in ``;``, but the
   ``GETOFFSETANGLE`` reply ends in a CRLF and carries a degree sign in some
   non-UTF8 single-byte encoding:
   ``b'OffsetAngle= -146.55\\xb0\\xb0\\r\\nCR+OK;'``. Decoding is done with
   latin-1, which maps every byte to a character and therefore never raises -
   the degree sign is cosmetic and gets regexed away anyway.

On top of ``;`` / CR / LF, an implicit boundary is inserted before any ``CR+``
that appears mid-token, so a firmware that forgets a terminator (as
``GETOFFSETANGLE`` nearly does) can't glue two tokens into one.
"""

import re
from dataclasses import dataclass
from typing import List, Optional

# Token kinds, in the order the tokenizer tries to classify a segment.
OK = "ok"
ERR = "err"
EVENT = "event"
KV = "kv"
OTHER = "other"

# Motion events the hardware emits on the shared stream.
EVENT_PAUSE = "TB_PAUSE"
EVENT_END = "TB_END"

# Any of these ends a token. `;` is the documented one; CR/LF show up on the
# GETOFFSETANGLE reply.
_TERMINATORS = re.compile(r"[;\r\n]+")

# An implicit boundary: a `CR+` that isn't at the start of the segment means the
# previous token was never terminated.
_IMPLICIT_BOUNDARY = re.compile(r"(?<=.)(?=CR\+)")

_ERR_RE = re.compile(r"^CR\+ERR\s*=\s*(\d+)", re.IGNORECASE)
_EVENT_RE = re.compile(r"^CR\+EVENT\s*=\s*(\S+?)\s*$", re.IGNORECASE)
# No `\b` after OK on purpose: the rig has logged the ACK arriving as `CR+OKG`
# (one stray byte where the `;` should be, CONSULT-2305). With a word boundary
# that classified as OTHER, and a command the turntable had accepted timed out.
# No documented response starts with `CR+OK` other than the ACK itself.
_OK_RE = re.compile(r"^CR\+OK", re.IGNORECASE)
_KV_RE = re.compile(r"^([A-Za-z][A-Za-z0-9_]*)\s*=\s*(.*)$")

# Pulls the number out of `OffsetAngle= -146.55°°`, ignoring the trailing
# degree sign(s) that arrive as raw non-UTF8 bytes.
_NUMBER_RE = re.compile(r"[+-]?\d+(?:\.\d+)?")

# `CR+ERR=nn;` codes, from the ComXim protocol doc. Ranges are collapsed to the
# family message; exact codes that mean something specific are listed outright.
_ERR_MESSAGES = {
    31: "serial timeout (device gave up waiting for the rest of the command)",
    40: "function not supported by this hardware/firmware",
    51: "unrecognized command name",
    52: "unrecognized command name",
}
_ERR_RANGES = (
    (41, 48, "malformed command (bad framing, missing parens or terminator)"),
    (61, 64, "wrong parameter count or format"),
    (70, 79, "non-numeric parameter"),
    (80, 89, "parameter out of range"),
)


def describe_error(code: int) -> str:
    """Human-readable text for a `CR+ERR=nn` code; falls back to the raw code."""
    if code in _ERR_MESSAGES:
        return _ERR_MESSAGES[code]
    for low, high, message in _ERR_RANGES:
        if low <= code <= high:
            return message
    return "unknown error code"


@dataclass(frozen=True)
class Token:
    """One parsed unit off the wire.

    `kind` is one of the module constants. `name` carries the error code (as a
    string), event name, or key for KV tokens; `value` carries the KV value.
    `raw` is the cleaned segment, kept for `raw` do_command passthrough and for
    logging anything we failed to classify.
    """

    kind: str
    name: str = ""
    value: str = ""
    raw: str = ""

    @property
    def error_code(self) -> Optional[int]:
        return int(self.name) if self.kind == ERR else None

    def as_dict(self) -> dict:
        return {"kind": self.kind, "name": self.name, "value": self.value, "raw": self.raw}


def classify(segment: str) -> Optional[Token]:
    """Turn one already-split, heartbeat-free segment into a Token.

    Returns None for a segment that is empty once trimmed.
    """
    text = segment.strip()
    if not text:
        return None

    match = _ERR_RE.match(text)
    if match:
        return Token(ERR, name=match.group(1), raw=text)

    match = _EVENT_RE.match(text)
    if match:
        return Token(EVENT, name=match.group(1).upper(), raw=text)

    if _OK_RE.match(text):
        return Token(OK, raw=text)

    match = _KV_RE.match(text)
    if match:
        return Token(KV, name=match.group(1), value=match.group(2).strip(), raw=text)

    return Token(OTHER, raw=text)


class Tokenizer:
    """Incremental byte-stream tokenizer. Feed it whatever ``read()`` returned.

    Stateful across calls: a token split across two reads is held in `_buffer`
    until its terminator arrives. Never raises on malformed input - unparseable
    segments come back as OTHER tokens so callers can log rather than desync.
    """

    def __init__(self) -> None:
        self._buffer = ""

    def feed(self, data: bytes) -> List[Token]:
        """Consume bytes, return the tokens that completed."""
        if not data:
            return []

        # latin-1 round-trips every byte to a character, so this can't raise on
        # the degree sign or any other high byte the firmware emits.
        self._buffer += data.decode("latin-1").replace("#", "")

        parts = _TERMINATORS.split(self._buffer)
        # The last part has no terminator yet - it may be a partial token, so
        # hold it for the next feed.
        self._buffer = parts.pop()

        tokens: List[Token] = []
        for part in parts:
            for segment in _IMPLICIT_BOUNDARY.split(part):
                token = classify(segment)
                if token is not None:
                    tokens.append(token)
        return tokens

    def flush(self) -> List[Token]:
        """End the held partial token here, as if its terminator had arrived.

        For a reply whose final `;` never came (CONSULT-2377): the caller
        decides the line has been quiet long enough that nothing more is
        coming, and takes what is there. Left in the buffer instead, it would
        fuse onto the front of the next reply and break that one too.
        """
        held, self._buffer = self._buffer, ""
        tokens: List[Token] = []
        for segment in _IMPLICIT_BOUNDARY.split(held):
            token = classify(segment)
            if token is not None:
                tokens.append(token)
        return tokens

    def reset(self) -> None:
        """Drop any partial token (used when draining a freshly opened port)."""
        self._buffer = ""

    @property
    def pending(self) -> str:
        return self._buffer


def parse_angle(text: str) -> float:
    """Extract the degrees out of an OffsetAngle value like `-146.55°°`.

    Raises ValueError if there's no number in there, which is the honest
    outcome - a caller that can't read the position must not silently use 0.
    """
    match = _NUMBER_RE.search(text)
    if match is None:
        raise ValueError(f"no numeric angle in {text!r}")
    return float(match.group(0))


def shortest_delta_deg(current_deg: float, target_deg: float) -> float:
    """Signed degrees to get from `current` to `target` the short way round.

    The result is in (-180, +180]. Exactly-opposite targets resolve to +180
    (positive direction) rather than -180 - an arbitrary but stable choice, so
    a 180° command always turns the same way instead of depending on float
    noise in the current reading.
    """
    delta = (target_deg - current_deg) % 360.0
    if delta > 180.0:
        delta -= 360.0
    return delta
