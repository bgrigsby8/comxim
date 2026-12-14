"""
Tokenizer and geometry tests, replayed against byte strings captured from a live
MT400RUBL100ProV6 on FW V2R05C02. The awkward ones are real: heartbeat `#` bytes
land inside responses, the degree sign arrives as non-UTF8 `\\xb0`, and the
GETOFFSETANGLE reply ends in CRLF rather than the documented `;`.
"""

import pytest

from ct_protocol import (
    ERR,
    EVENT,
    KV,
    OK,
    OTHER,
    Tokenizer,
    classify,
    describe_error,
    parse_angle,
    shortest_delta_deg,
)


def tokenize(*chunks: bytes):
    """Feed chunks through one tokenizer and flatten the results."""
    tokenizer = Tokenizer()
    tokens = []
    for chunk in chunks:
        tokens.extend(tokenizer.feed(chunk))
    return tokens


def kinds(tokens):
    return [t.kind for t in tokens]


# ----------------------------------------------------------------------
# Captured samples
# ----------------------------------------------------------------------


def test_link_test_response():
    tokens = tokenize(b"CR+OK;")
    assert kinds(tokens) == [OK]


def test_part_number_response():
    tokens = tokenize(b"PN=MT400RUBL100ProV6;CR+OK;")
    assert kinds(tokens) == [KV, OK]
    assert tokens[0].name == "PN"
    assert tokens[0].value == "MT400RUBL100ProV6"


def test_firmware_response_keeps_spaces_in_value():
    tokens = tokenize(b"FWV=FW V2R05C02;CR+OK;")
    assert tokens[0].name == "FWV"
    assert tokens[0].value == "FW V2R05C02"


def test_error_then_ok_with_trailing_heartbeats():
    # Real capture from `CT+HEARTBEAT(0);` - the firmware can't disable its
    # heartbeat, and the `##` rides along on the same read.
    tokens = tokenize(b"CR+ERR=51;CR+OK;##")
    assert kinds(tokens) == [ERR, OK]
    assert tokens[0].error_code == 51


def test_offset_angle_with_degree_bytes_and_trailing_events():
    # The nastiest real sample: non-UTF8 degree signs, a CRLF terminator instead
    # of `;`, and both motion events tacked on behind the ACK.
    tokens = tokenize(
        b"OffsetAngle= -146.55\xb0\xb0\r\nCR+OK;CR+EVENT=TB_PAUSE;CR+EVENT=TB_END;"
    )
    assert kinds(tokens) == [KV, OK, EVENT, EVENT]
    assert tokens[0].name == "OffsetAngle"
    assert parse_angle(tokens[0].value) == pytest.approx(-146.55)
    assert [t.name for t in tokens[2:]] == ["TB_PAUSE", "TB_END"]


def test_heartbeats_interleaved_mid_token():
    # `#` can land anywhere, including between the characters of a token.
    tokens = tokenize(b"#CR+#EVENT=TB_#END;#")
    assert kinds(tokens) == [EVENT]
    assert tokens[0].name == "TB_END"


def test_heartbeat_only_traffic_yields_nothing():
    assert tokenize(b"#", b"###", b"#") == []


def test_bare_heartbeat_between_commands_does_not_desync():
    tokens = tokenize(b"#", b"CR+OK;", b"#", b"##", b"CR+EVENT=TB_END;", b"#")
    assert kinds(tokens) == [OK, EVENT]


# ----------------------------------------------------------------------
# Split reads
# ----------------------------------------------------------------------


def test_token_split_across_two_reads():
    tokens = tokenize(b"CR+EV", b"ENT=TB_END;")
    assert kinds(tokens) == [EVENT]
    assert tokens[0].name == "TB_END"


def test_token_split_on_the_terminator():
    tokens = tokenize(b"CR+OK", b";")
    assert kinds(tokens) == [OK]


def test_offset_angle_split_mid_number():
    tokens = tokenize(b"OffsetAngle= -14", b"6.5", b"5\xb0\r\n")
    assert kinds(tokens) == [KV]
    assert parse_angle(tokens[0].value) == pytest.approx(-146.55)


def test_partial_token_is_held_not_emitted():
    tokenizer = Tokenizer()
    assert tokenizer.feed(b"CR+EVENT=TB_E") == []
    assert tokenizer.pending == "CR+EVENT=TB_E"
    tokens = tokenizer.feed(b"ND;")
    assert kinds(tokens) == [EVENT]


def test_byte_at_a_time_matches_bulk_read():
    sample = b"PN=MT400RUBL100ProV6;CR+OK;#CR+EVENT=TB_END;"
    bulk = tokenize(sample)
    drip = tokenize(*[bytes([b]) for b in sample])
    assert [t.as_dict() for t in bulk] == [t.as_dict() for t in drip]


def test_reset_drops_partial_token():
    tokenizer = Tokenizer()
    tokenizer.feed(b"OffsetAngle= -14")
    tokenizer.reset()
    tokens = tokenizer.feed(b"CR+OK;")
    assert kinds(tokens) == [OK]


# ----------------------------------------------------------------------
# Missing terminators / malformed input
# ----------------------------------------------------------------------


def test_missing_terminator_before_next_token_still_splits():
    # Defensive: if the firmware ever drops the CRLF after OffsetAngle, the
    # implicit `CR+` boundary keeps the two tokens apart instead of gluing them.
    tokens = tokenize(b"OffsetAngle= 12.5\xb0CR+OK;")
    assert kinds(tokens) == [KV, OK]
    assert parse_angle(tokens[0].value) == pytest.approx(12.5)


def test_unparseable_segment_becomes_other_not_an_exception():
    tokens = tokenize(b"garbage payload;")
    assert kinds(tokens) == [OTHER]
    assert tokens[0].raw == "garbage payload"


def test_empty_segments_are_dropped():
    assert tokenize(b";;;\r\n\r\n;") == []


def test_classify_ignores_case_of_response_prefix():
    assert classify("cr+ok").kind == OK
    assert classify("cr+event=tb_end").name == "TB_END"


# ----------------------------------------------------------------------
# Angle parsing
# ----------------------------------------------------------------------


@pytest.mark.parametrize(
    "text,expected",
    [
        ("-146.55\xb0\xb0", -146.55),
        (" 0.00\xb0", 0.0),
        ("+90\xb0", 90.0),
        ("359.99", 359.99),
    ],
)
def test_parse_angle(text, expected):
    assert parse_angle(text) == pytest.approx(expected)


def test_parse_angle_rejects_valueless_reply():
    # Better to fail loudly than to report position 0 for an unreadable angle.
    with pytest.raises(ValueError):
        parse_angle("\xb0")


# ----------------------------------------------------------------------
# Error codes
# ----------------------------------------------------------------------


@pytest.mark.parametrize(
    "code,fragment",
    [
        (31, "timeout"),
        (40, "not supported"),
        (44, "malformed"),
        (51, "unrecognized"),
        (62, "parameter count"),
        (75, "non-numeric"),
        (83, "out of range"),
        (99, "unknown"),
    ],
)
def test_describe_error(code, fragment):
    assert fragment in describe_error(code)


# ----------------------------------------------------------------------
# Shortest-path geometry
# ----------------------------------------------------------------------


@pytest.mark.parametrize(
    "current,target,expected",
    [
        (0.0, 90.0, 90.0),
        (90.0, 0.0, -90.0),
        # Wraparound: the short way from 350 to 10 is +20, not -340.
        (350.0, 10.0, 20.0),
        (10.0, 350.0, -20.0),
        # Crossing zero from the negative side, as GETOFFSETANGLE reports it.
        (-146.55, 10.0, 156.55),
        (-170.0, 170.0, -20.0),
        (170.0, -170.0, 20.0),
        # Exactly opposite resolves positive, so a 180 command always turns the
        # same way instead of depending on float noise.
        (0.0, 180.0, 180.0),
        (0.0, -180.0, 180.0),
        (90.0, 270.0, 180.0),
        # No-ops.
        (45.0, 45.0, 0.0),
        (45.0, 405.0, 0.0),
        # Multi-turn targets collapse to within one revolution.
        (0.0, 720.0 + 45.0, 45.0),
        (0.0, -720.0 - 45.0, -45.0),
    ],
)
def test_shortest_delta_deg(current, target, expected):
    assert shortest_delta_deg(current, target) == pytest.approx(expected)


@pytest.mark.parametrize("current", [-359.0, -180.0, -1.0, 0.0, 1.0, 180.0, 359.0])
@pytest.mark.parametrize("target", [-270.0, -90.0, 0.0, 90.0, 270.0])
def test_shortest_delta_is_always_within_half_a_turn(current, target):
    delta = shortest_delta_deg(current, target)
    assert -180.0 < delta <= 180.0
    # Applying the delta lands on the target, modulo full revolutions.
    assert (current + delta - target) % 360.0 == pytest.approx(0.0, abs=1e-9) or (
        current + delta - target
    ) % 360.0 == pytest.approx(360.0, abs=1e-9)


def test_ack_with_a_stray_trailing_byte_is_still_an_ack():
    # Seen on the rig 2026-12-03 (CONSULT-2305): the ACK for a TURNSINGLE came
    # back as `CR+OKG`, the command timed out and the sweep failed.
    tokens = tokenize(b"CR+OKG;")
    assert kinds(tokens) == [OK]
    assert tokens[0].raw == "CR+OKG"


def test_flush_ends_a_reply_whose_terminator_never_came():
    # CONSULT-2377: the `;` after the ACK arrived as a stray byte (or not at
    # all), so the ACK sat in the buffer and fused onto the next reply.
    tokenizer = Tokenizer()
    tokens = tokenizer.feed(b"OffsetAngle= -146.55\xb0\xb0\r\nCR+OKG")
    assert kinds(tokens) == [KV]
    assert tokenizer.pending == "CR+OKG"

    assert kinds(tokenizer.flush()) == [OK]
    assert tokenizer.pending == ""

    # The next reply parses on its own.
    tokens = tokenizer.feed(b"OffsetAngle= 10.00\xb0\xb0\r\nCR+OK;")
    assert kinds(tokens) == [KV, OK]


def test_flush_with_nothing_held_returns_nothing():
    assert Tokenizer().flush() == []
