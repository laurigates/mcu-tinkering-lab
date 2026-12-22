import json

import pytest
from conftest import DEVICE, START

from teuvo_concierge.domain import TERMINAL, Actor, State
from teuvo_concierge.facts import (
    MAX_BYTES,
    MAX_ETA_BYTES,
    PARTS_DAYS,
    build_facts,
    eta_phrase,
)
from teuvo_concierge.store import DAY, Store


def row(state, **changes):
    base = {
        "id": 1,
        "code": "K7Q2",
        "req_id": "x" * 36,
        "category": "software",
        "state": state,
        "fee_eur": 9999,
        "created_at": START,
        "parts_ordered_at": None,
        "parts_source": None,
        "done_week": None,
    }
    return base | changes


def every_eta():
    for state in State:
        yield eta_phrase(row(state), START)
    for source in PARTS_DAYS:
        for age in range(0, 90):
            parts = row(
                State.PARTS_ORDERED, parts_source=source, parts_ordered_at=START
            )
            yield eta_phrase(parts, START + age * DAY)
    for week in range(1, 53):
        yield eta_phrase(row(State.BUILDING, done_week=f"2027-W{week:02}"), START)


def test_the_longest_possible_document_fits():
    longest = max(every_eta(), key=lambda s: len(s.encode()))
    assert len(longest.encode()) <= MAX_ETA_BYTES
    orders = [row("PAYMENT_CLAIMED", id=i) for i in range(4)]
    payload = build_facts(orders, 10**9, START)
    assert len(payload) + 4 * MAX_ETA_BYTES <= MAX_BYTES


def test_no_eta_phrase_holds_a_digit():
    # Teuvo speaks it as it is, and weeks are counted in words.
    assert not [s for s in every_eta() if any(c.isdigit() for c in s)]


@pytest.mark.parametrize(
    ("days", "phrase"),
    [
        (0, "Osat tulevat ensi viikon lopulla."),  # Tue 22 Dec + 8 days
        (6, "Osat tulevat tämän viikon lopulla."),
        (14, "Osat ovat myöhässä."),
    ],
)
def test_the_parts_phrase_follows_the_calendar(days, phrase):
    parts = row(State.PARTS_ORDERED, parts_source="jlcpcb", parts_ordered_at=START)
    assert eta_phrase(parts, START + days * DAY) == phrase


def test_the_done_phrase_comes_only_from_the_done_week():
    assert "Lauri kertoo" in eta_phrase(row(State.BUILDING), START)
    known = row(State.BUILDING, done_week="2027-W01")
    assert eta_phrase(known, START) == "Valmista tulee noin kahden viikon päästä."
    assert "Lauri kertoo" in eta_phrase(known, START + 60 * DAY)


def test_paid_orders_come_first_then_the_newest_and_exits_never():
    orders = [
        row("QUOTED", id=1, code="0001", created_at=1),
        row("QUOTED", id=2, code="0002", created_at=2),
        row("PLANNING", id=3, code="0003", created_at=0),
        row("QUOTED", id=4, code="0004", created_at=4),
        row("AWAITING_PAYMENT", id=5, code="0005", created_at=5),
        *(row(s, id=9, code="9999", created_at=9) for s in TERMINAL),
    ]
    doc = json.loads(build_facts(orders, 1, START))
    assert [o["code"] for o in doc["orders"]] == ["0003", "0005", "0004", "0002"]


def seqs(desk):
    return [json.loads(p)["seq"] for _, p in desk.service.facts()]


def test_facts_go_out_on_a_change_every_ten_minutes_and_on_coming_online(desk):
    order = desk.quoted()
    [(topic, payload)] = desk.service.facts()
    assert topic == f"teuvo/{DEVICE}/upgrade/facts"
    [fact] = json.loads(payload)["orders"]
    assert (fact["code"], fact["state"], fact["fee"]) == (order["code"], "QUOTED", 40)
    assert seqs(desk) == []
    desk.clock.advance(599)
    assert seqs(desk) == []
    desk.clock.advance(1)
    assert len(seqs(desk)) == 1
    desk.service.on_message(f"teuvo/{DEVICE}/status", b'{"status":"online"}')
    assert len(seqs(desk)) == 1
    desk.service.on_message(f"teuvo/{DEVICE}/status", b'{"status":"offline"}')
    assert seqs(desk) == []
    desk.store.move(order["id"], State.AWAITING_PAYMENT, Actor.PAYER, START)
    assert len(seqs(desk)) == 1


def test_a_robot_without_orders_gets_an_empty_document(desk):
    desk.service.on_message("teuvo/ffffff/status", b'{"status":"online"}')
    [(topic, payload)] = desk.service.facts()
    assert topic == "teuvo/ffffff/upgrade/facts"
    assert json.loads(payload)["orders"] == []


def test_a_robot_sees_only_its_own_orders(desk):
    desk.quoted()
    desk.service.on_message("teuvo/ffffff/status", b'{"status":"online"}')
    docs = dict(desk.service.facts())
    assert json.loads(docs["teuvo/ffffff/upgrade/facts"])["orders"] == []


def test_seq_never_repeats_across_a_restart(desk, tmp_path):
    desk.quoted()
    first = seqs(desk)
    reopened = Store(tmp_path / "concierge.db")
    reopened.all_facts_due()
    [(_, seq)] = reopened.take_facts_turn(desk.clock(), 600)
    assert seq > first[-1]
    reopened.close()


def test_the_services_own_status_is_not_a_robot(desk):
    desk.service.on_message("teuvo/concierge/status", b"online")
    assert desk.service.facts() == []
