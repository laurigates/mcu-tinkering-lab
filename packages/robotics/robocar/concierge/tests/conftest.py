from __future__ import annotations

import json
from collections.abc import Callable
from dataclasses import replace

import pytest

from teuvo_concierge.commands import Message
from teuvo_concierge.domain import Category
from teuvo_concierge.payments import SessionFacts
from teuvo_concierge.service import Concierge
from teuvo_concierge.shared import Inbox, ProjectionFile
from teuvo_concierge.store import Payment, Store
from teuvo_concierge.telegram import ChannelError
from teuvo_concierge.texts import Seller

START = 1_798_000_000  # 2026-12-22
DEVICE = "a1b2c3"
SELLER = Seller("Testi Myyjä", "Testikatu 1, Helsinki", "myyja@example.com", "000")
FEES = dict.fromkeys(Category, 40)


class Clock:
    def __init__(self) -> None:
        self.now = START

    def __call__(self) -> int:
        return self.now

    def advance(self, seconds: int) -> None:
        self.now += seconds


class FakeRail:
    """Stripe as the service sees it. `sessions` is what a payer has done."""

    def __init__(self) -> None:
        self.sessions: dict[str, SessionFacts] = {}
        self.links: list[str] = []
        self.deactivated: list[str] = []
        self.down = False

    def _check(self) -> None:
        if self.down:
            raise RuntimeError("Stripe is down")

    def create_link(self, order) -> tuple[str, str]:
        self._check()
        link_id = f"plink_{order['code']}_{order['link_seq']}"
        self.links.append(link_id)
        return link_id, f"https://buy.stripe.example/{link_id}"

    def deactivate_link(self, link_id: str) -> None:
        self._check()
        self.deactivated.append(link_id)

    def session(self, session_id: str) -> SessionFacts:
        self._check()
        return self.sessions[session_id]

    def completed_session(self, link_id: str) -> SessionFacts | None:
        self._check()
        return next((s for s in self.sessions.values() if s.link_id == link_id), None)

    def payment(self, session: SessionFacts) -> Payment:
        return Payment(
            session.id, session.consent, session.email, "https://invoice.example/1"
        )

    def pay(self, order, session_id: str = "cs_1", **changes) -> SessionFacts:
        session = SessionFacts(
            id=session_id,
            payment_status="paid",
            livemode=False,
            link_id=order["link_id"],
            order_ref=order["code"],
            amount_total=order["fee_eur"] * 100,
            currency="eur",
            consent=True,
            email="maksaja@example.com",
            invoice_id="in_1",
        )
        self.sessions[session_id] = replace(session, **changes)
        return self.sessions[session_id]


class FakeMailer:
    def __init__(self) -> None:
        self.sent: list[tuple[str, str, str]] = []
        self.down = False

    def send(self, to: str, subject: str, body: str) -> None:
        if self.down:
            raise OSError("no route to maksaja@example.com")
        self.sent.append((to, subject, body))


class FakeChannel:
    def __init__(self) -> None:
        self.shown: list[Message] = []
        self.lines: list[str] = []
        self.down = False

    def send(self, message: Message) -> None:
        if self.down:
            raise ChannelError("down")
        self.shown.append(message)

    def poll(self, run: Callable[[str], Message]) -> None:
        if self.down:
            raise ChannelError("down")
        while self.lines:
            self.shown.append(run(self.lines.pop(0)))


class Desk:
    """The service with everything outside it faked, and shortcuts to drive it."""

    def __init__(self, tmp_path) -> None:
        self.clock = Clock()
        self.store = Store(tmp_path / "concierge.db")
        self.rail, self.mailer, self.channel = FakeRail(), FakeMailer(), FakeChannel()
        self.inbox = Inbox(tmp_path / "inbox.db")
        self.projection = ProjectionFile(tmp_path / "projection.json")
        self.service = Concierge(
            store=self.store,
            rail=self.rail,
            mailer=self.mailer,
            channel=self.channel,
            inbox=self.inbox,
            projection=self.projection,
            fees=FEES,
            seller=SELLER,
            page_url="https://teuvo.example",
            livemode=False,
            requests_per_day=3,
            clock=self.clock,
        )

    def tick(self, times: int = 3) -> None:
        """Enough turns for a job to queue a job that queues another."""
        for _ in range(times):
            self.service.tick()

    def ask(self, req_id: str = "r1", device: str = DEVICE, **changes) -> None:
        doc = {
            "req_id": req_id,
            "device_id": device,
            "category": "motion",
            "summary": "A small gripper",
            "lang": "fi",
        } | changes
        self.service.on_message(
            f"teuvo/{device}/upgrade/request", json.dumps(doc).encode()
        )
        self.tick()

    def say(self, line: str) -> str:
        self.channel.lines.append(line)
        before = len(self.channel.shown)
        self.tick()
        return self.channel.shown[before].text

    def quoted(self, req_id: str = "r1"):
        self.ask(req_id)
        request = self.store.pending_requests()[-1]
        self.say(f"approve {request['id']} {request['rev']}")
        return self.order(-1)

    def paid(self, req_id: str = "r1", **changes):
        order = self.quoted(req_id)
        self.rail.pay(order, f"cs_{req_id}", **changes)
        self.say(f"paid {order['code']}")
        return self.store.order(order["id"])

    def order(self, order_id: int = 1):
        if order_id < 0:
            return self.store.orders()[0]
        return self.store.order(order_id)

    def webhook(self, session_id: str, kind: str = "completed", key: str = "evt_1"):
        self.inbox.put(
            "stripe",
            key,
            {
                "type": f"checkout.session.{kind}",
                "session_id": session_id,
                "livemode": False,
            },
        )
        self.tick()

    def shown(self) -> str:
        return "\n".join(m.text for m in self.channel.shown)


@pytest.fixture
def desk(tmp_path) -> Desk:
    return Desk(tmp_path)
