"""StripeRail through the real SDK, against a recorded-shape local server."""

import json
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer
from urllib.parse import parse_qs

import pytest

from teuvo_concierge.payments import NotFound, RailError, StripeRail, payment_problems
from teuvo_concierge.texts import early_start_request

ORDER = {
    "code": "K7Q2",
    "token": "tok",
    "fee_eur": 40,
    "link_seq": 2,
}
SESSION = {
    "id": "cs_1",
    "object": "checkout.session",
    "payment_status": "paid",
    "livemode": False,
    "payment_link": "plink_1",
    "metadata": {"order_ref": "K7Q2"},
    "amount_total": 4000,
    "currency": "eur",
    "consent": {"terms_of_service": "accepted", "promotions": None},
    "customer_details": {"email": "a@example.com"},
    "invoice": "in_1",
}


@pytest.fixture
def server():
    class Handler(BaseHTTPRequestHandler):
        def _serve(self):
            length = int(self.headers.get("content-length") or 0)
            body = parse_qs(self.rfile.read(length).decode())
            httpd.seen.append((self.command, self.path, body, dict(self.headers)))
            status, doc = httpd.reply
            payload = json.dumps(doc).encode()
            self.send_response(status)
            self.send_header("content-length", str(len(payload)))
            self.end_headers()
            self.wfile.write(payload)

        do_GET = do_POST = _serve

        def log_message(self, *args):
            pass

    httpd = HTTPServer(("127.0.0.1", 0), Handler)
    httpd.seen = []
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    yield httpd
    httpd.shutdown()
    httpd.server_close()


@pytest.fixture
def rail(server):
    return StripeRail(
        "rk_test_x",
        page_url="https://teuvo.example",
        base_url=f"http://127.0.0.1:{server.server_port}",
    )


def test_the_link_takes_one_payment_and_collects_the_request(server, rail):
    server.reply = (
        200,
        {
            "id": "plink_1",
            "object": "payment_link",
            "url": "https://buy.example/1",
        },
    )
    assert rail.create_link(ORDER) == ("plink_1", "https://buy.example/1")
    [(method, path, body, headers)] = server.seen
    assert (method, path) == ("POST", "/v1/payment_links")
    sent = {k: v[0] for k, v in body.items()}
    assert sent["line_items[0][price_data][unit_amount]"] == "4000"
    assert sent["line_items[0][price_data][currency]"] == "eur"
    assert sent["payment_method_types[0]"] == "card"
    assert sent["payment_method_types[1]"] == "mobilepay"
    assert sent["restrictions[completed_sessions][limit]"] == "1"
    assert sent["metadata[order_ref]"] == "K7Q2"
    assert sent["consent_collection[terms_of_service]"] == "required"
    message = sent["custom_text[terms_of_service_acceptance][message]"]
    assert message == early_start_request("https://teuvo.example")
    assert len(message) <= 1200
    assert sent["invoice_creation[enabled]"].lower() == "true"
    assert "/o/tok" in sent["invoice_creation[invoice_data][footer]"]
    assert (
        sent["after_completion[redirect][url]"]
        == "https://teuvo.example/o/tok?maksettu=1"
    )
    keys = {k.lower(): v for k, v in headers.items()}
    assert keys["idempotency-key"] == "link-tok-2"


def test_a_session_is_read_and_checked(server, rail):
    server.reply = 200, SESSION
    session = rail.session("cs_1")
    assert session.consent and session.email == "a@example.com"
    assert payment_problems(session, ORDER, livemode=False) == []
    assert len(payment_problems(session, ORDER, livemode=True)) == 1


def test_a_session_without_the_optional_parts_is_read(server, rail):
    bare = SESSION | {
        "consent": None,
        "customer_details": None,
        "metadata": {},
        "invoice": None,
    }
    server.reply = 200, bare
    session = rail.session("cs_1")
    assert (session.consent, session.email, session.order_ref) == (False, None, None)
    assert rail.payment(session).invoice_url is None


def test_the_completed_session_is_looked_up_by_link(server, rail):
    server.reply = 200, {"object": "list", "data": [SESSION], "has_more": False}
    found = rail.completed_session("plink_1")
    assert found is not None and found.id == "cs_1"
    path = server.seen[0][1]
    assert "payment_link=plink_1" in path and "status=complete" in path
    server.reply = 200, {"object": "list", "data": [], "has_more": False}
    assert rail.completed_session("plink_1") is None


def test_the_invoice_url_is_fetched(server, rail):
    server.reply = 200, SESSION
    session = rail.session("cs_1")
    server.reply = (
        200,
        {
            "id": "in_1",
            "object": "invoice",
            "hosted_invoice_url": "https://invoice.example/1",
        },
    )
    assert rail.payment(session).invoice_url == "https://invoice.example/1"


@pytest.mark.parametrize(
    ("status", "code", "kind"),
    [
        (404, "resource_missing", NotFound),
        (500, None, RailError),
        (403, None, RailError),
    ],
)
def test_errors_are_sorted_into_final_and_worth_a_retry(
    server, rail, status, code, kind
):
    error = {"type": "invalid_request_error", "message": "secret", "code": code}
    server.reply = status, {"error": error}
    with pytest.raises(RailError) as caught:
        rail.session("cs_1")
    assert type(caught.value) is kind
    assert "secret" not in str(caught.value)
