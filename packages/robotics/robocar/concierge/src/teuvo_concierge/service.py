"""The concierge's work, without the network loop around it (see app.py)."""

from __future__ import annotations

import json
import logging
import sqlite3
from collections.abc import Callable, Mapping
from typing import Protocol

from . import texts
from .commands import Commands, Message, order_message, request_message
from .domain import (
    UNPAID,
    Actor,
    Category,
    InvalidRequest,
    State,
    parse_request,
    valid_device_id,
)
from .facts import FactsTooLong, build_facts
from .payments import NotFound, SessionFacts, payment_problems
from .planner import Planner
from .shared import Inbox, ProjectionFile, build_projection
from .store import Job, Payment, Refused, Store
from .telegram import Channel, ChannelError

log = logging.getLogger(__name__)

FACTS_INTERVAL = 600
_STUCK_AFTER = 6
_CHANNEL_PAUSE = 30  # seconds without asking, after the phone channel failed


class Rail(Protocol):
    def create_link(self, order: sqlite3.Row) -> tuple[str, str]: ...
    def deactivate_link(self, link_id: str) -> None: ...
    def session(self, session_id: str) -> SessionFacts: ...
    def completed_session(self, link_id: str) -> SessionFacts | None: ...
    def payment(self, session: SessionFacts) -> Payment: ...


class MailSender(Protocol):
    def send(self, to: str, subject: str, body: str) -> None: ...


class Concierge:
    def __init__(
        self,
        *,
        store: Store,
        rail: Rail,
        mailer: MailSender,
        channel: Channel | None,
        inbox: Inbox,
        projection: ProjectionFile,
        fees: Mapping[Category, int],
        seller: texts.Seller,
        page_url: str,
        livemode: bool,
        requests_per_day: int,
        clock: Callable[[], int],
        planner: Planner | None = None,
    ) -> None:
        self.store = store
        self.planner = planner
        self._rail = rail
        self._mailer = mailer
        self._channel = channel
        self._inbox = inbox
        self._projection = projection
        self._fees = fees
        self._seller = seller
        self._page_url = page_url
        self._livemode = livemode
        self._requests_per_day = requests_per_day
        self._clock = clock
        self._poll_at = 0
        self._commands = Commands(store, fees, clock)

    # From the broker

    def on_message(self, topic: str, payload: bytes) -> None:
        """Handle `teuvo/<id>/upgrade/request` or `teuvo/<id>/status`."""
        parts = topic.split("/")
        if len(parts) == 4 and parts[2:] == ["upgrade", "request"]:
            try:
                request = parse_request(parts[1], payload)
            except InvalidRequest as err:
                log.warning("dropped a request: %s", err)
                return
            if not self.store.add_request(
                request, self._clock(), daily_cap=self._requests_per_day
            ):
                log.info("request repeated, or over the device's daily cap")
        elif (
            len(parts) == 3
            and parts[2] == "status"
            and parts[1] != "concierge"  # the service's own, of the same shape
            and valid_device_id(parts[1])
        ):
            self.store.set_device_online(parts[1], _is_online(payload))

    # One turn of the loop

    def tick(self) -> None:
        self.store.expire_quotes(self._clock())
        self._take_inbox()
        if self._channel and self._clock() >= self._poll_at:
            try:
                self._channel.poll(self._commands.run)
            except ChannelError as err:
                log.warning("phone channel: %s", err)
                self._poll_at = self._clock() + _CHANNEL_PAUSE
        self.run_jobs()
        if self.planner:
            self.planner.tick()
        self._projection.write(
            build_projection(self.store.orders(), self._clock()),
        )

    def facts(self) -> list[tuple[str, bytes]]:
        """(topic, document) for each robot whose facts are due. Call only
        while connected: a document sent late is a stale one."""
        now = self._clock()
        out = []
        orders = self.store.orders()
        for device_id, seq in self.store.take_facts_turn(now, FACTS_INTERVAL):
            own = [o for o in orders if o["device_id"] == device_id]
            try:
                payload = build_facts(own, seq, now)
            except FactsTooLong as err:
                log.error("facts for %s not published: %s", device_id, err)
                continue
            out.append((f"teuvo/{device_id}/upgrade/facts", payload))
        return out

    def _take_inbox(self) -> None:
        for event_id, kind, key, payload in self._inbox.waiting():
            # Queued before it is removed, and queued once per key: a crash in
            # between, or Stripe sending an event twice, repeats nothing.
            self.store.add_job(f"page_{kind}", key, payload, self._clock())
            self._inbox.remove(event_id)

    # Jobs

    def run_jobs(self) -> None:
        for job in self.store.due_jobs(self._clock()):
            handler = getattr(self, f"_job_{job.kind}", None)
            if handler is None:
                log.error("no handler for job %s", job.kind)
                self.store.finish_job(job.id, self._clock(), "no handler")
                continue
            try:
                handler(job.payload)
            except (Refused, NotFound) as err:
                log.warning("job %s given up: %s", job.kind, err)
                self.store.finish_job(job.id, self._clock(), str(err))
            except Exception as err:
                self._retry(job, err)
            else:
                self.store.finish_job(job.id, self._clock())

    def _retry(self, job: Job, err: Exception) -> None:
        # Only the type goes in the log: a mail error's text holds the address.
        log.warning(
            "job %s failed (attempt %d): %s",
            job.kind,
            job.attempts + 1,
            type(err).__name__,
        )
        now = self._clock()
        delay = min(3600, 30 * 2 ** min(job.attempts, 10))
        self.store.retry_job(job.id, now + delay, type(err).__name__)
        if job.attempts + 1 == _STUCK_AFTER and job.kind not in ("say", "show_request"):
            self._say(
                f"stuck:{job.id}", f"Still failing: {job.kind} ({type(err).__name__})"
            )

    def _say(self, key: str, text: str) -> None:
        self.store.add_job("say", key, {"text": text}, self._clock())

    def _send(self, message: Message) -> None:
        if self._channel:
            self._channel.send(message)
        else:
            log.info("no phone channel; see `teuvo-concierge ctl list`")

    def _job_say(self, p: dict) -> None:
        self._send(Message(p["text"]))

    def _job_show_request(self, p: dict) -> None:
        row = self.store.request(p["request_id"])
        if row["status"] == "PENDING":
            self._send(request_message(row, self._fees[Category(row["category"])]))

    def _job_show_order(self, p: dict) -> None:
        self._send(order_message(self.store.order(p["order_id"])))

    def _job_create_link(self, p: dict) -> None:
        order = self.store.order(p["order_id"])
        if State(order["state"]) not in UNPAID or order["link_id"]:
            return
        link_id, url = self._rail.create_link(order)
        self.store.set_fields(order["id"], link_id=link_id, link_url=url)
        if self.store.order(order["id"])["state"] in (State.WITHDRAWN, State.EXPIRED):
            # Cancelled on the host while Stripe was answering.
            self._rail.deactivate_link(link_id)

    def _job_deactivate_link(self, p: dict) -> None:
        self._rail.deactivate_link(p["link_id"])

    def _job_verify_payment(self, p: dict) -> None:
        """Lauri's *mark paid*: PAID only if Stripe says the money came."""
        order = self.store.order(p["order_id"])
        session = (
            self._rail.completed_session(order["link_id"]) if order["link_id"] else None
        )
        key = f"verify:{order['id']}:{self._clock()}"
        if session is None:
            self._say(key, f"{order['code']}: Stripe has no completed payment for it")
            return
        problems = payment_problems(session, order, livemode=self._livemode)
        if problems:
            self._say(key, f"{order['code']} not marked paid: {', '.join(problems)}")
            return
        self._settle(order, session, Actor.LAURI)

    def _settle(self, order: sqlite3.Row, session: SessionFacts, actor: Actor) -> None:
        payment = self._rail.payment(session)
        with self.store.tx():
            now = self._clock()
            if self.store.record_payment(order["id"], actor, payment, now):
                self.store.add_job(
                    "show_order", f"paid:{order['id']}", {"order_id": order["id"]}, now
                )
                return
            current = self.store.order(order["id"])
            if current["session_id"] != session.id:
                self._say(
                    f"extra:{session.id}",
                    f"{order['code']} is {current['state']}, but Stripe has a payment"
                    " for it that was not used. Refund it in the Dashboard.",
                )

    def _job_mail_confirmation(self, p: dict) -> None:
        order = self.store.order(p["order_id"])
        if order["confirmation_sent_at"]:
            return
        self._mailer.send(
            order["payer_email"],
            *texts.confirmation_mail(order, self._seller, self._page_url),
        )
        self.store.set_fields(order["id"], confirmation_sent_at=self._clock())

    def _job_mail_link(self, p: dict) -> None:
        order = self.store.order(p["order_id"])
        self._mailer.send(order["payer_email"], *texts.link_mail(order, self._page_url))

    def _job_mail_withdrawal(self, p: dict) -> None:
        order = self.store.order(p["order_id"])
        self._mailer.send(
            order["payer_email"],
            *texts.withdrawal_mail(order, p["name"], p["at"], settled=p["settled"]),
        )

    # Jobs the order page queued

    def _job_page_served(self, p: dict) -> None:
        order = self.store.order_by_code(p["code"])
        self.store.move(order["id"], State.AWAITING_PAYMENT, Actor.PAYER, self._clock())

    def _job_page_claimed(self, p: dict) -> None:
        """The payer came back from Stripe. It says so; it proves nothing."""
        order, now = self.store.order_by_code(p["code"]), self._clock()
        with self.store.tx():
            self.store.move(order["id"], State.AWAITING_PAYMENT, Actor.PAYER, now)
            if self.store.move(order["id"], State.PAYMENT_CLAIMED, Actor.PAYER, now):
                self.store.add_job(
                    "show_order",
                    f"claimed:{order['id']}:{order['link_seq']}",
                    {"order_id": order["id"]},
                    now,
                )

    def _job_page_withdrawal(self, p: dict) -> None:
        order, now = self.store.order_by_code(p["code"]), self._clock()
        with self.store.tx():
            settled = self.store.move(order["id"], State.WITHDRAWN, Actor.PAYER, now)
            self._say(
                f"withdrawal:{order['id']}",
                f"{order['code']} withdrawn by the payer. Refund it in the Dashboard,"
                f" then: refunded {order['code']}"
                if settled
                else f"The payer withdrew {order['code']}, which was already"
                f" {order['state']}. Decide what they get back and answer them.",
            )
            if order["payer_email"]:
                self.store.add_job(
                    "mail_withdrawal",
                    str(order["id"]),
                    {
                        "order_id": order["id"],
                        "name": p["name"],
                        "at": p["at"],
                        "settled": settled,
                    },
                    now,
                )

    def _job_page_lost_link(self, p: dict) -> None:
        order, now = self.store.order_by_code(p["code"]), self._clock()
        known = order["payer_email"]
        if known and known.strip().casefold() == p["email"].strip().casefold():
            # At most one mail an hour, however often the form is sent.
            self.store.add_job(
                "mail_link",
                f"{order['id']}:{now // 3600}",
                {"order_id": order["id"]},
                now,
            )

    def _job_page_stripe(self, p: dict) -> None:
        if p["livemode"] != self._livemode:
            log.warning("dropped a webhook event from the other Stripe mode")
            return
        session = self._rail.session(p["session_id"])
        if session.order_ref is None:
            log.info("dropped a webhook event for something else on the account")
            return
        order = self.store.order_by_code(session.order_ref)
        if p["type"] == "checkout.session.async_payment_failed":
            if session.payment_status != "paid" and session.link_id == order["link_id"]:
                self.store.reopen_payment(order["id"], self._clock())
            return
        problems = payment_problems(session, order, livemode=self._livemode)
        if not problems:
            self._settle(order, session, Actor.WEBHOOK)
        elif session.payment_status == "paid":
            self._say(
                f"mismatch:{session.id}",
                f"{order['code']}: a payment does not match it: {', '.join(problems)}",
            )
        # Otherwise a delayed payment is under way; its own event will follow.


def _is_online(payload: bytes) -> bool:
    try:
        doc = json.loads(payload)
    except (ValueError, RecursionError):
        return False
    return isinstance(doc, dict) and doc.get("status") not in (None, "offline")
