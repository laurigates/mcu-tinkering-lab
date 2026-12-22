"""The facts document Teuvo speaks from (PRD-014 FR-025)."""

from __future__ import annotations

import json
import sqlite3
from collections.abc import Iterable, Mapping
from datetime import date, datetime, timedelta
from typing import Any
from zoneinfo import ZoneInfo

from .domain import TERMINAL, UNPAID, State

HELSINKI = ZoneInfo("Europe/Helsinki")
MAX_BYTES = 900
MAX_ORDERS = 4
MAX_ETA_BYTES = 72

#: Days from order to delivery, the later end of each quoted band (FR-031).
PARTS_DAYS = {"jlcpcb": 8, "aliexpress": 46}

_WEEKS = {
    2: "kahden",
    3: "kolmen",
    4: "neljän",
    5: "viiden",
    6: "kuuden",
    7: "seitsemän",
    8: "kahdeksan",
    9: "yhdeksän",
    10: "kymmenen",
}
_FIXED = {
    State.PAID: "Suunnittelu alkaa, kun Lauri antaa luvan.",
    State.APPROVED: "Suunnittelu alkaa pian.",
    State.PLANNING: "Suunnitelmaa tehdään parhaillaan.",
    State.PLAN_READY: "Suunnitelma on valmis.",
    State.FAILED: "Suunnitelma ei onnistunut. Lauri selvittää asiaa.",
    State.BUILD_PAID: "Lauri piirtää seuraavaksi piirilevyn.",
    State.LAYOUT: "Lauri piirtää piirilevyä.",
    State.PARTS_ARRIVED: "Osat ovat tulleet.",
}


class FactsTooLong(ValueError):
    pass


def _monday(day: date) -> date:
    return day - timedelta(days=day.weekday())


def _week_phrase(day: date, today: date) -> str | None:
    """ "ensi viikon lopulla" and the like, or None for a week gone by."""
    weeks = (_monday(day) - _monday(today)).days // 7
    if weeks < 0:
        return None
    if weeks == 0:
        return "tämän viikon lopulla"
    if weeks == 1:
        return "ensi viikon lopulla"
    if weeks in _WEEKS:
        return f"noin {_WEEKS[weeks]} viikon päästä"
    return "yli kymmenen viikon päästä"


def eta_phrase(order: sqlite3.Row | Mapping[str, Any], now: int) -> str:
    """The sentence for a paid order's state; "" where the device's own
    template says it all."""
    state = State(order["state"])
    today = datetime.fromtimestamp(now, HELSINKI).date()
    if state is State.PARTS_ORDERED:
        days = PARTS_DAYS.get(order["parts_source"] or "")
        if days is None or order["parts_ordered_at"] is None:
            return "Osat on tilattu."
        ordered = datetime.fromtimestamp(order["parts_ordered_at"], HELSINKI).date()
        when = _week_phrase(ordered + timedelta(days=days), today)
        return f"Osat tulevat {when}." if when else "Osat ovat myöhässä."
    if state is State.BUILDING:
        if order["done_week"]:
            friday = datetime.strptime(f"{order['done_week']}-5", "%G-W%V-%u").date()
            when = _week_phrase(friday, today)
            if when:
                return f"Valmista tulee {when}."
        return "Lauri kertoo, milloin valmista tulee."
    return _FIXED.get(state, "")


def build_facts(orders: Iterable[sqlite3.Row], seq: int, now: int) -> bytes:
    """At most four open orders: paid ones first, then the newest."""
    open_orders = sorted(
        (o for o in orders if State(o["state"]) not in TERMINAL),
        key=lambda o: (State(o["state"]) in UNPAID, -o["created_at"], -o["id"]),
    )
    doc = {
        "seq": seq,
        "orders": [
            {
                "code": o["code"],
                "req_id": o["req_id"],
                "category": o["category"],
                "state": o["state"],
                "fee": o["fee_eur"],
                "eta": eta_phrase(o, now),
            }
            for o in open_orders[:MAX_ORDERS]
        ],
    }
    payload = json.dumps(doc, ensure_ascii=False, separators=(",", ":")).encode()
    if len(payload) > MAX_BYTES:
        raise FactsTooLong(f"{len(payload)} bytes")
    return payload
