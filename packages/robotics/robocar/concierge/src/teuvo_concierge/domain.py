"""Order states, who may move an order between them, and request validation.

PRD-014 "Flow" is the source. The table is the whole rule: a move that is not
in it does not exist, whoever asks.
"""

from __future__ import annotations

import json
import re
from dataclasses import dataclass
from enum import StrEnum


class Category(StrEnum):
    """What a request is about. The device's splitter accepts the same names."""

    SOFTWARE = "software"
    SENSOR = "sensor"
    MOTION = "motion"
    LIGHT = "light"
    SOUND = "sound"
    BODY = "body"
    OTHER = "other"


class State(StrEnum):
    QUOTED = "QUOTED"
    AWAITING_PAYMENT = "AWAITING_PAYMENT"
    PAYMENT_CLAIMED = "PAYMENT_CLAIMED"
    PAID = "PAID"
    APPROVED = "APPROVED"
    PLANNING = "PLANNING"
    PLAN_READY = "PLAN_READY"
    BUILD_QUOTED = "BUILD_QUOTED"
    BUILD_PAID = "BUILD_PAID"
    LAYOUT = "LAYOUT"
    PARTS_ORDERED = "PARTS_ORDERED"
    PARTS_ARRIVED = "PARTS_ARRIVED"
    BUILDING = "BUILDING"
    DONE = "DONE"
    EXPIRED = "EXPIRED"
    WITHDRAWN = "WITHDRAWN"
    REFUNDED = "REFUNDED"
    FAILED = "FAILED"


class Actor(StrEnum):
    LAURI = "lauri"  # an authenticated action on the phone or the host
    WEBHOOK = "webhook"  # a signed Stripe event, re-fetched with our own key
    PAYER = "payer"  # the order page
    RUN = "run"  # the planning workflow's observed status
    TIMER = "timer"


S = State
UNPAID = frozenset({S.QUOTED, S.AWAITING_PAYMENT, S.PAYMENT_CLAIMED})
TERMINAL = frozenset({S.EXPIRED, S.WITHDRAWN, S.REFUNDED, S.DONE})
#: States in which a planning run may be waiting or running.
IN_PLANNING = frozenset({S.APPROVED, S.PLANNING})
#: States a payer can withdraw from without Lauri. Once the plan is delivered
#: the right may have ended (KSL 6:16), so Lauri settles those by hand.
WITHDRAWABLE = frozenset({*UNPAID, S.PAID, *IN_PLANNING, S.FAILED})

_L, _W, _P, _R, _T = Actor.LAURI, Actor.WEBHOOK, Actor.PAYER, Actor.RUN, Actor.TIMER

#: (from, to) -> who may make the move. BUILD_QUOTED and BUILD_PAID have no way
#: in: PRD-014 keeps them off until the build-fee question is settled.
TRANSITIONS: dict[tuple[State, State], frozenset[Actor]] = {
    (S.QUOTED, S.AWAITING_PAYMENT): frozenset({_P}),
    (S.AWAITING_PAYMENT, S.PAYMENT_CLAIMED): frozenset({_P}),
    (S.PAYMENT_CLAIMED, S.AWAITING_PAYMENT): frozenset({_W}),
    **{(s, S.PAID): frozenset({_L, _W}) for s in UNPAID},
    (S.PAID, S.APPROVED): frozenset({_R}),
    (S.APPROVED, S.PLANNING): frozenset({_R}),
    (S.PLANNING, S.PLAN_READY): frozenset({_R}),
    (S.PLANNING, S.FAILED): frozenset({_R}),
    # A cancelled run, or a deployment that was approved and never started.
    (S.APPROVED, S.PAID): frozenset({_R}),
    (S.PLANNING, S.PAID): frozenset({_R}),
    (S.FAILED, S.PAID): frozenset({_L}),
    # The end of an order that only bought a plan.
    (S.PLAN_READY, S.DONE): frozenset({_L}),
    (S.BUILD_PAID, S.LAYOUT): frozenset({_L}),
    (S.LAYOUT, S.PARTS_ORDERED): frozenset({_L}),
    (S.PARTS_ORDERED, S.PARTS_ARRIVED): frozenset({_L}),
    (S.PARTS_ARRIVED, S.BUILDING): frozenset({_L}),
    (S.BUILDING, S.DONE): frozenset({_L}),
    # A claimed payment may be real, so only Lauri ends that one.
    (S.QUOTED, S.EXPIRED): frozenset({_T}),
    (S.AWAITING_PAYMENT, S.EXPIRED): frozenset({_T}),
    **{(s, S.WITHDRAWN): frozenset({_L, _P}) for s in WITHDRAWABLE},
    (S.PLAN_READY, S.WITHDRAWN): frozenset({_L}),
    **{
        (s, S.REFUNDED): frozenset({_L})
        for s in (S.PAID, S.APPROVED, S.PLANNING, S.PLAN_READY, S.FAILED)
    },
}


def may_move(source: State, target: State, actor: Actor) -> bool:
    return actor in TRANSITIONS.get((source, target), frozenset())


MAX_SUMMARY_BYTES = 160  # what the device may send
MAX_TEXT_CHARS = 1000  # what Lauri may approve, and teuvo-plan.yml accepts
_DEVICE_ID = re.compile(r"[A-Za-z0-9_-]{1,32}")
_REQ_ID = re.compile(r"[A-Za-z0-9_-]{1,36}")


class InvalidRequest(ValueError):
    """The request is malformed. It is dropped, never repaired."""


@dataclass(frozen=True)
class UpgradeRequest:
    device_id: str
    req_id: str
    category: Category
    summary: str
    lang: str


def valid_device_id(device_id: str) -> bool:
    return _DEVICE_ID.fullmatch(device_id) is not None


def is_plain_text(text: str) -> bool:
    """Printable, on one line: no control, bidi or other invisible characters."""
    return text.isprintable() and bool(text.strip())


def parse_request(device_id: str, payload: bytes) -> UpgradeRequest:
    """Validate an untrusted request. `device_id` is the topic's, which the
    broker ACL vouches for; a different one in the payload is refused."""
    if not valid_device_id(device_id):
        raise InvalidRequest("bad device id in topic")
    if len(payload) > 1024:
        raise InvalidRequest("payload too long")
    try:
        doc = json.loads(payload)
    except (ValueError, RecursionError) as err:
        raise InvalidRequest("not JSON") from err
    if not isinstance(doc, dict):
        raise InvalidRequest("not an object")
    if doc.get("device_id") != device_id:
        raise InvalidRequest("device id does not match the topic")
    req_id, summary = doc.get("req_id"), doc.get("summary")
    lang = doc.get("lang", "fi")
    if not isinstance(req_id, str) or not _REQ_ID.fullmatch(req_id):
        raise InvalidRequest("bad req_id")
    try:
        category = Category(doc.get("category"))
    except ValueError as err:
        raise InvalidRequest("unknown category") from err
    if not isinstance(summary, str) or not is_plain_text(summary):
        raise InvalidRequest("bad summary")
    if len(summary.encode()) > MAX_SUMMARY_BYTES:
        raise InvalidRequest("summary too long")
    if not isinstance(lang, str) or not re.fullmatch(r"[a-z]{2}", lang):
        raise InvalidRequest("bad lang")
    return UpgradeRequest(device_id, req_id, category, summary.strip(), lang)
