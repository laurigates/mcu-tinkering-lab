import json

import pytest

from teuvo_concierge.codes import ALPHABET, new_code, normalize_code
from teuvo_concierge.domain import (
    TERMINAL,
    TRANSITIONS,
    UNPAID,
    Actor,
    InvalidRequest,
    State,
    may_move,
    parse_request,
)


def test_only_lauri_and_the_webhook_turn_an_unpaid_order_into_a_paid_one():
    for state in UNPAID:
        allowed = {a for a in Actor if may_move(state, State.PAID, a)}
        assert allowed == {Actor.LAURI, Actor.WEBHOOK}


def test_nothing_leaves_a_terminal_state():
    assert not [pair for pair in TRANSITIONS if pair[0] in TERMINAL]


def test_build_quotes_are_unreachable():
    targets = {target for _, target in TRANSITIONS}
    assert not targets & {State.BUILD_QUOTED, State.BUILD_PAID}


def test_no_run_outcome_reaches_an_exit_other_than_failed():
    run_targets = {t for (_, t), actors in TRANSITIONS.items() if Actor.RUN in actors}
    assert not run_targets & TERMINAL


def test_codes_are_crockford_and_typed_codes_are_forgiven():
    assert all(c in ALPHABET for _ in range(50) for c in new_code())
    assert normalize_code(" k7q2 ") == "K7Q2"
    assert normalize_code("ilo-0") == "1100"
    assert normalize_code("K7Q") is None
    assert normalize_code("K7U2") is None


GOOD = {
    "req_id": "r-1",
    "device_id": "a1",
    "category": "motion",
    "summary": "Tarttuja käteen",
    "lang": "fi",
}


def test_a_good_request_is_parsed():
    request = parse_request("a1", json.dumps(GOOD).encode())
    assert (request.category, request.summary) == ("motion", "Tarttuja käteen")


@pytest.mark.parametrize(
    "change",
    [
        {"category": "free money"},
        {"category": None},
        {"category": ["motion"]},
        {"summary": "ä" * 81},  # 162 bytes in 81 characters
        {"summary": "two\nlines"},
        {"summary": "hidden \u202e text"},
        {"summary": "\ud800"},
        {"summary": "   "},
        {"summary": 7},
        {"req_id": "x" * 37},
        {"req_id": 'a"b'},
        {"device_id": "someone-else"},
        {"lang": "finnish"},
    ],
)
def test_a_bad_request_is_refused(change):
    with pytest.raises(InvalidRequest):
        parse_request("a1", json.dumps(GOOD | change).encode())


@pytest.mark.parametrize(
    "payload", [b"", b"[]", b"\xff\xfe", b"[" * 1000, b" " * 1025, b"null"]
)
def test_a_payload_that_is_no_request_is_refused(payload):
    with pytest.raises(InvalidRequest):
        parse_request("a1", payload)
