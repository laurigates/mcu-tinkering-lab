import hashlib
import hmac
import json
import stat
import time

import pytest
from conftest import SELLER
from starlette.testclient import TestClient

from teuvo_concierge.config import PageConfig
from teuvo_concierge.domain import State
from teuvo_concierge.page import RateLimit, create_app
from teuvo_concierge.shared import build_projection, withdrawal_ends

SECRET = "whsec_test"


@pytest.fixture
def web(desk, tmp_path):
    desk.clock.now = int(time.time())  # the page itself uses the real clock
    return TestClient(create_app(PageConfig(SELLER, SECRET), tmp_path))


def events(desk):
    return [(kind, payload) for _, kind, _, payload in desk.inbox.waiting()]


def url(order, tail=""):
    return f"/o/{order['token']}{tail}"


def test_a_code_shows_the_quote_and_marks_it_served(desk, web):
    order = desk.quoted()
    typed = order["code"].lower().replace("1", "l").replace("0", "o")
    page = web.post("/tilaus", data={"koodi": typed})
    assert page.status_code == 200
    assert "40 €" in page.text
    assert order["link_url"] in page.text
    assert "14 päivän" in page.text
    assert order["token"] not in page.text
    desk.tick()
    assert desk.order()["state"] == State.AWAITING_PAYMENT


def test_a_paid_order_looks_like_no_order_to_someone_with_only_the_code(desk, web):
    order = desk.paid()
    paid = web.post("/tilaus", data={"koodi": order["code"]})
    wrong = "ZZZZ" if order["code"] != "ZZZZ" else "YYYY"
    none = web.post("/tilaus", data={"koodi": wrong})
    assert (paid.status_code, paid.text) == (none.status_code, none.text)
    assert paid.status_code == 404


def test_the_request_text_is_escaped(desk, web):
    desk.ask(summary="<script>alert(1)</script>")
    desk.say("approve 1 1")
    page = web.post("/tilaus", data={"koodi": desk.order()["code"]})
    assert "<script>" not in page.text
    assert "&lt;script&gt;" in page.text


def test_coming_back_from_stripe_only_claims(desk, web):
    order = desk.quoted()
    page = web.get(url(order, "?maksettu=1"))
    assert "Lauri kuittaa vielä maksun" in page.text
    desk.tick()
    assert desk.order()["state"] == State.PAYMENT_CLAIMED


def test_the_order_page_has_the_invoice_and_no_personal_data(desk, web):
    order = desk.paid()
    page = web.get(url(order))
    assert "https://invoice.example/1" in page.text
    assert "maksaja@example.com" not in page.text
    assert page.headers["referrer-policy"] == "no-referrer"
    assert page.headers["cache-control"] == "no-store"
    assert web.get("/o/wrong").status_code == 404


def test_withdrawing_takes_a_name_and_a_separate_confirmation(desk, web):
    order = desk.paid()
    address = url(order, "/peruuta")
    assert web.get(address).status_code == 200
    asked = web.post(address, data={"nimi": "Maija"})
    assert "Vahvista peruutus" in asked.text
    assert events(desk) == []
    done = web.post(address, data={"nimi": "Maija", "vahvista": "1"})
    assert "vastaanotettu" in done.text
    desk.tick()
    assert desk.order()["state"] == State.WITHDRAWN
    assert web.get(address).status_code == 409


def test_a_payer_without_the_link_can_still_withdraw(desk, web):
    order = desk.paid()
    form = {"koodi": order["code"], "email": "maksaja@example.com"}
    web.post("/linkki", data=form)
    desk.tick()
    link = f"https://teuvo.example/o/{order['token']}"
    assert link in desk.mailer.sent[-1][2]


def test_the_lost_link_form_never_says_whether_it_matched(desk, web):
    order = desk.paid()
    answers = {
        web.post("/linkki", data={"koodi": code, "email": email}).text
        for code, email in [
            (order["code"], "maksaja@example.com"),
            (order["code"], "x@example.com"),
            ("ZZZZ", "x@example.com"),
            ("nonsense", "x@example.com"),
        ]
    }
    assert len(answers) == 1


def test_withdrawal_closes_at_the_end_of_the_14th_day(desk):
    order = desk.paid()
    ends = withdrawal_ends(order["paid_at"])
    assert 14 * 86400 <= ends - order["paid_at"] < 15 * 86400 + 3600
    desk.say(f"cancel {order['code']}")
    assert build_projection(desk.store.orders(), ends)["orders"]
    assert not build_projection(desk.store.orders(), ends + 1)["orders"]


def test_the_projection_holds_no_secret_and_is_owner_only(desk, tmp_path):
    order = desk.paid()
    path = tmp_path / "projection.json"
    text = path.read_text()
    assert order["token"] not in text
    assert "maksaja@example.com" not in text
    for shared in (path, tmp_path / "inbox.db"):
        assert stat.S_IMODE(shared.stat().st_mode) == 0o600


def signed(body: bytes, secret=SECRET, at=None):
    at = at or int(time.time())
    digest = hmac.new(secret.encode(), f"{at}.".encode() + body, hashlib.sha256)
    return {"stripe-signature": f"t={at},v1={digest.hexdigest()}"}


def event(kind="checkout.session.completed", **more):
    return json.dumps(
        {
            "id": "evt_1",
            "object": "event",
            "type": kind,
            "livemode": False,
            "data": {"object": {"id": "cs_1", "object": "checkout.session"}},
        }
        | more
    ).encode()


def test_a_signed_webhook_is_queued_and_pays(desk, web):
    order = desk.quoted()
    desk.rail.pay(order)
    for _ in range(2):
        reply = web.post("/stripe/webhook", content=event(), headers=signed(event()))
        assert reply.status_code == 200
    desk.tick()
    assert desk.order()["state"] == State.PAID


def test_a_webhook_without_a_good_signature_is_refused(desk, web):
    body = event()
    for headers in (
        {},
        signed(body, "whsec_other"),
        signed(b"{}"),
        signed(body, at=int(time.time()) - 3600),
    ):
        reply = web.post("/stripe/webhook", content=body, headers=headers)
        assert reply.status_code == 400
    assert events(desk) == []


def test_other_event_types_are_acknowledged_and_ignored(desk, web):
    body = event("charge.succeeded")
    assert web.post("/stripe/webhook", content=body, headers=signed(body)).is_success
    assert events(desk) == []


def test_a_full_inbox_is_not_called_received(desk, web, monkeypatch):
    order = desk.paid()
    monkeypatch.setattr("teuvo_concierge.shared.Inbox.MAX_WAITING", 0)
    form = {"nimi": "Maija", "vahvista": "1"}
    assert web.post(url(order, "/peruuta"), data=form).status_code == 503
    body = event()
    reply = web.post("/stripe/webhook", content=body, headers=signed(body))
    assert reply.status_code == 503


def test_an_oversized_body_is_refused(web):
    assert web.post("/tilaus", content=b"a" * 5000).status_code == 413
    many = "&".join(f"k{i}=1" for i in range(20))
    assert web.post("/tilaus", content=many).status_code == 400


def test_guessing_codes_is_slowed_per_visitor(web):
    def guess(address):
        headers = {"cf-connecting-ip": address}
        return web.post("/tilaus", data={"koodi": "ZZZZ"}, headers=headers).status_code

    assert [guess("192.0.2.1") for _ in range(11)] == [404] * 10 + [429]
    assert guess("192.0.2.2") == 404


def test_a_crowd_guessing_codes_does_not_close_the_withdrawal_form(desk, web):
    order = desk.paid()
    for i in range(301):
        headers = {"cf-connecting-ip": f"visitor-{i}"}
        last = web.post("/tilaus", data={"koodi": "ZZZZ"}, headers=headers)
    assert last.status_code == 429
    assert web.get(url(order, "/peruuta")).status_code == 200


def test_the_rate_limit_window_slides_and_its_table_is_bounded():
    now = [0.0]
    limit = RateLimit(2, 10, lambda: now[0])
    assert [limit.allow("a") for _ in range(3)] == [True, True, False]
    now[0] = 10.0
    assert limit.allow("a")
    limit.MAX_KEYS = 5
    for i in range(20):
        limit.allow(str(i))
    assert len(limit._hits) == 5
