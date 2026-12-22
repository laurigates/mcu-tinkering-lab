"""The service from request to paid, with the outside world faked."""

import pytest
from conftest import START

from teuvo_concierge.domain import Actor, State
from teuvo_concierge.store import DAY


def test_nothing_is_published_before_lauri_approves_the_text(desk):
    desk.ask()
    assert desk.store.orders() == []
    [prompt] = desk.channel.shown
    assert "A small gripper" in prompt.text
    assert [line for _, line in prompt.buttons] == ["approve 1 1", "reject 1"]
    desk.say("reject 1")
    desk.say("approve 1 1")
    assert desk.store.orders() == []


def test_edited_text_is_shown_again_and_only_it_is_used(desk):
    desk.ask()
    desk.say("edit 1 A gripper made of felt")
    assert "Request #1 v2" in desk.shown()
    assert "version 2" in desk.say("approve 1 1")
    desk.say("approve 1 2")
    assert desk.order()["text"] == "A gripper made of felt"


def test_a_repeated_request_is_taken_once(desk):
    desk.ask("r1")
    desk.ask("r1", summary="Something else")
    assert len(desk.channel.shown) == 1


def test_requests_over_the_daily_cap_are_dropped(desk):
    for i in range(5):
        desk.ask(f"r{i}")
    assert len(desk.channel.shown) == 3
    desk.clock.advance(DAY + 1)
    desk.ask("r4")  # a redelivery of one that was dropped
    assert len(desk.channel.shown) == 3
    desk.ask("r9")
    assert len(desk.channel.shown) == 4


def test_a_quote_expires_after_14_days_and_its_link_is_closed(desk):
    order = desk.quoted()
    desk.clock.advance(14 * DAY - 1)
    desk.tick()
    assert desk.order()["state"] == State.QUOTED
    desk.clock.advance(1)
    desk.tick()
    assert desk.order()["state"] == State.EXPIRED
    assert desk.rail.deactivated == [order["link_id"]]


def test_the_page_events_move_the_order_but_never_to_paid(desk):
    order = desk.quoted()
    desk.inbox.put("served", order["code"], {"code": order["code"]})
    desk.tick()
    assert desk.order()["state"] == State.AWAITING_PAYMENT
    desk.inbox.put("claimed", "k", {"code": order["code"]})
    desk.tick()
    assert desk.order()["state"] == State.PAYMENT_CLAIMED
    assert "Mark paid" in [label for label, _ in desk.channel.shown[-1].buttons]
    desk.clock.advance(30 * DAY)
    desk.tick()
    assert desk.order()["state"] == State.PAYMENT_CLAIMED


def test_mark_paid_records_consent_and_mails_the_confirmation(desk):
    order = desk.paid()
    assert order["state"] == State.PAID
    assert order["consent_at"] and order["confirmation_sent_at"]
    [(to, subject, body)] = desk.mailer.sent
    assert to == "maksaja@example.com"
    assert order["code"] in subject
    assert f"https://teuvo.example/o/{order['token']}" in body
    assert "peruuttamisajan" in body
    assert "40 euroa" in body


@pytest.mark.parametrize(
    ("change", "reason"),
    [
        ({"payment_status": "unpaid"}, "payment is unpaid"),
        ({"payment_status": "no_payment_required"}, "payment is no_payment"),
        ({"livemode": True}, "other Stripe mode"),
        ({"amount_total": 100}, "amount differs"),
        ({"currency": "usd"}, "currency differs"),
        ({"order_ref": "ZZZZ"}, "another order"),
    ],
)
def test_mark_paid_is_refused_when_stripe_does_not_agree(desk, change, reason):
    order = desk.paid(**change)
    assert order["state"] == State.QUOTED
    assert reason in desk.shown()


def test_mark_paid_without_a_session_is_refused(desk):
    order = desk.quoted()
    desk.say(f"paid {order['code']}")
    assert desk.order()["state"] == State.QUOTED
    assert "no completed payment" in desk.shown()


def test_a_webhook_pays_once_and_a_replay_changes_nothing(desk):
    order = desk.quoted()
    desk.rail.pay(order)
    desk.webhook("cs_1")
    paid = desk.order()
    assert paid["state"] == State.PAID
    desk.webhook("cs_1")
    desk.webhook("cs_1", key="evt_2")
    desk.say(f"paid {order['code']}")
    assert dict(desk.order()) == dict(paid)
    assert len(desk.mailer.sent) == 1
    assert "Refund it" not in desk.shown()


def test_a_delayed_payment_is_not_paid_until_its_own_event(desk):
    order = desk.quoted()
    desk.rail.pay(order, payment_status="unpaid")
    desk.webhook("cs_1")
    assert desk.order()["state"] == State.QUOTED
    desk.rail.pay(order)
    desk.webhook("cs_1", "async_payment_succeeded", key="evt_2")
    assert desk.order()["state"] == State.PAID


def test_a_failed_delayed_payment_gets_a_new_link(desk):
    order = desk.quoted()
    desk.inbox.put("claimed", "k", {"code": order["code"]})
    desk.rail.pay(order, payment_status="unpaid")
    desk.webhook("cs_1", "async_payment_failed")
    again = desk.order()
    assert again["state"] == State.AWAITING_PAYMENT
    assert again["link_id"] not in (None, order["link_id"])
    assert desk.rail.deactivated == [order["link_id"]]
    # The old link's failure, sent again, leaves the new link alone.
    desk.webhook("cs_1", "async_payment_failed", key="evt_2")
    assert desk.order()["link_id"] == again["link_id"]


def test_an_event_from_the_other_mode_is_dropped(desk):
    order = desk.quoted()
    desk.rail.pay(order)
    desk.inbox.put(
        "stripe",
        "evt_1",
        {
            "type": "checkout.session.completed",
            "session_id": "cs_1",
            "livemode": True,
        },
    )
    desk.tick()
    assert desk.order()["state"] == State.QUOTED


def test_a_payment_for_an_ended_order_is_reported_and_not_used(desk):
    order = desk.quoted()
    desk.say(f"cancel {order['code']}")
    desk.rail.pay(order)
    desk.webhook("cs_1")
    assert desk.order()["state"] == State.WITHDRAWN
    assert "Refund it in the Dashboard" in desk.shown()
    assert desk.mailer.sent == []


def test_a_payment_without_consent_blocks_planning_and_says_so(desk):
    order = desk.paid(consent=False)
    assert order["state"] == State.PAID
    assert order["consent_at"] is None
    assert desk.mailer.sent == []
    assert "planning is blocked" in desk.shown()


def withdraw(desk, order):
    desk.inbox.put(
        "withdrawal",
        order["code"],
        {"code": order["code"], "name": "Maija", "at": desk.clock()},
    )
    desk.tick()


def test_a_payer_withdraws_and_gets_a_receipt(desk):
    order = desk.paid()
    withdraw(desk, order)
    assert desk.order()["state"] == State.WITHDRAWN
    to, subject, body = desk.mailer.sent[-1]
    assert to == "maksaja@example.com"
    assert "Peruutusilmoitus" in subject
    assert "Maija" in body
    desk.say(f"refunded {order['code']}")
    assert desk.order()["state"] == State.WITHDRAWN
    assert desk.order()["refunded_at"]


def test_a_withdrawal_after_delivery_is_kept_and_left_to_lauri(desk):
    order = desk.paid()
    for state in (State.APPROVED, State.PLANNING, State.PLAN_READY):
        assert desk.store.move(order["id"], state, Actor.RUN, desk.clock())
    withdraw(desk, order)
    assert desk.order()["state"] == State.PLAN_READY
    assert "Lauri tarkistaa" in desk.mailer.sent[-1][2]
    assert "Decide what they get back" in desk.shown()


def test_the_lost_link_goes_only_to_the_payers_address(desk):
    order = desk.paid()
    sent = len(desk.mailer.sent)

    def lost(key, email):
        payload = {"code": order["code"], "email": email}
        desk.inbox.put("lost_link", key, payload)
        desk.tick()
        return len(desk.mailer.sent) - sent

    assert lost("a", "attacker@example.com") == 0
    assert lost("b", " Maksaja@Example.com ") == 1
    assert desk.mailer.sent[-1][0] == "maksaja@example.com"
    assert order["token"] in desk.mailer.sent[-1][2]
    assert lost("c", "maksaja@example.com") == 1  # within the hour
    desk.clock.advance(3600)
    assert lost("d", "maksaja@example.com") == 2


def test_an_outage_delays_work_and_loses_none(desk, caplog):
    desk.rail.down = desk.channel.down = True
    desk.ask()
    desk.channel.down = False
    desk.clock.advance(60)
    desk.say("approve 1 1")
    assert desk.order()["link_id"] is None
    desk.rail.down, desk.mailer.down = False, True
    desk.clock.advance(3600)
    desk.tick()
    order = desk.order()
    assert order["link_id"]
    desk.rail.pay(order)
    desk.say(f"paid {order['code']}")
    assert desk.order()["confirmation_sent_at"] is None
    desk.mailer.down = False
    desk.clock.advance(3600)
    desk.tick()
    assert desk.order()["confirmation_sent_at"]
    assert "maksaja@example.com" not in caplog.text


def test_lauri_hears_of_work_that_keeps_failing(desk):
    desk.rail.down = True
    desk.quoted()
    for _ in range(8):
        desk.clock.advance(3600)
        desk.tick()
    assert desk.shown().count("Still failing: create_link") == 1


def test_finished_jobs_keep_no_personal_data(desk):
    order = desk.paid()
    withdraw(desk, order)
    payloads = desk.store.db.execute("SELECT DISTINCT payload FROM jobs").fetchall()
    assert [p[0] for p in payloads] == ["{}"]


def test_lauri_walks_an_order_to_done_and_cannot_skip(desk):
    order = desk.paid()
    code = order["code"]
    assert "cannot become DONE" in desk.say(f"done {code}")
    for state in (State.APPROVED, State.PLANNING, State.PLAN_READY):
        desk.store.move(order["id"], state, Actor.RUN, START)
    assert "cannot become LAYOUT" in desk.say(f"layout {code}")
    assert "DONE" in desk.say(f"done {code}")


def test_a_refused_step_leaves_no_fields_behind(desk):
    order = desk.paid()
    desk.say(f"parts-ordered {order['code']} jlcpcb")
    assert desk.order()["parts_ordered_at"] is None


def test_the_build_steps_set_what_the_eta_needs(desk):
    order = desk.paid()
    desk.store.db.execute("UPDATE orders SET state = 'LAYOUT'")
    code = order["code"].lower()
    assert "jlcpcb or aliexpress" in desk.say(f"parts-ordered {code} ebay")
    desk.say(f"parts-ordered {code} aliexpress")
    assert desk.order()["parts_source"] == "aliexpress"
    desk.say(f"parts-arrived {code}")
    assert "2027-W05" in desk.say(f"building {code} next week")
    desk.say(f"building {code} 2027-W05")
    desk.say(f"building {code} 2027-W07")
    assert desk.order()["done_week"] == "2027-W07"


def test_a_failed_plan_is_rerun_or_refunded(desk):
    order = desk.paid()
    for state in (State.APPROVED, State.PLANNING, State.FAILED):
        desk.store.move(order["id"], state, Actor.RUN, START)
    desk.say(f"rerun {order['code']}")
    assert desk.order()["state"] == State.PAID
    desk.say(f"refunded {order['code']}")
    assert desk.order()["state"] == State.REFUNDED


@pytest.mark.parametrize(
    "line",
    ["", "help", "approve", "approve x y", "paid", "paid ZZZZ", "show UUUU", "/start"],
)
def test_a_mistyped_line_gets_an_answer(desk, line):
    assert desk.say(line)
