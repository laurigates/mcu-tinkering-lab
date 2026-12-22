"""Stripe: per-order Payment Links, and the evidence that one was paid."""

from __future__ import annotations

import sqlite3
from collections.abc import Sequence
from dataclasses import dataclass
from typing import Any

import stripe

from . import texts
from .store import Payment


class RailError(Exception):
    """Stripe could not be asked, or refused. Worth another try."""


class NotFound(RailError):
    """Stripe has no such object. Asking again will not change that."""


@dataclass(frozen=True)
class SessionFacts:
    id: str
    payment_status: str
    livemode: bool
    link_id: str | None
    order_ref: str | None
    amount_total: int | None
    currency: str | None
    consent: bool
    email: str | None
    invoice_id: str | None


def payment_problems(
    session: SessionFacts, order: sqlite3.Row, *, livemode: bool
) -> list[str]:
    """Why this session does not prove that this order was paid."""
    checks = [
        (session.payment_status == "paid", f"payment is {session.payment_status}"),
        (session.livemode == livemode, "session is from the other Stripe mode"),
        (session.order_ref == order["code"], "session is for another order"),
        (session.amount_total == order["fee_eur"] * 100, "amount differs"),
        (session.currency == "eur", "currency differs"),
    ]
    return [problem for ok, problem in checks if not ok]


class StripeRail:
    """Holds the restricted key. Only the service process creates one."""

    def __init__(
        self,
        api_key: str,
        *,
        page_url: str,
        methods: Sequence[str] = ("card", "mobilepay"),
        base_url: str | None = None,
    ) -> None:
        self._page_url = page_url.rstrip("/")
        self._methods = list(methods)
        self._client = stripe.StripeClient(
            api_key,
            max_network_retries=0,  # the job queue retries
            http_client=stripe.HTTPXClient(timeout=20, allow_sync_methods=True),
            base_addresses={"api": base_url} if base_url else {},
        )

    def _call(self, method: Any, *args: Any, **kwargs: Any) -> Any:
        try:
            return method(*args, **kwargs)
        except stripe.StripeError as err:
            # The message can quote the request, so only the type and code go on.
            kind = NotFound if err.code == "resource_missing" else RailError
            raise kind(f"{type(err).__name__} {err.code or err.http_status}") from err

    def create_link(self, order: sqlite3.Row) -> tuple[str, str]:
        """(id, url) of a link that takes one payment for this order."""
        order_url = f"{self._page_url}/o/{order['token']}"
        link = self._call(
            self._client.v1.payment_links.create,
            params={
                "line_items": [
                    {
                        "quantity": 1,
                        "price_data": {
                            "currency": "eur",
                            "unit_amount": order["fee_eur"] * 100,
                            "product_data": {"name": texts.product_name(order["code"])},
                        },
                    }
                ],
                "payment_method_types": self._methods,
                "restrictions": {"completed_sessions": {"limit": 1}},
                "metadata": {"order_ref": order["code"]},
                "consent_collection": {"terms_of_service": "required"},
                "custom_text": {
                    "terms_of_service_acceptance": {
                        "message": texts.early_start_request(self._page_url)
                    }
                },
                "invoice_creation": {
                    "enabled": True,
                    "invoice_data": {"footer": texts.invoice_footer(order_url)},
                },
                "after_completion": {
                    "type": "redirect",
                    "redirect": {"url": f"{order_url}?maksettu=1"},
                },
            },
            options={"idempotency_key": f"link-{order['token']}-{order['link_seq']}"},
        )
        return link.id, link.url

    def deactivate_link(self, link_id: str) -> None:
        self._call(
            self._client.v1.payment_links.update, link_id, params={"active": False}
        )

    def session(self, session_id: str) -> SessionFacts:
        return _facts(
            self._call(self._client.v1.checkout.sessions.retrieve, session_id)
        )

    def completed_session(self, link_id: str) -> SessionFacts | None:
        """The one completed session of a link, if there is one."""
        sessions = self._call(
            self._client.v1.checkout.sessions.list,
            params={"payment_link": link_id, "status": "complete", "limit": 1},
        )
        return _facts(sessions.data[0]) if sessions.data else None

    def payment(self, session: SessionFacts) -> Payment:
        invoice_url = None
        if session.invoice_id:
            invoice_url = self._call(
                self._client.v1.invoices.retrieve, session.invoice_id
            ).hosted_invoice_url
        return Payment(session.id, session.consent, session.email, invoice_url)


def _facts(session: Any) -> SessionFacts:
    metadata = session.metadata
    return SessionFacts(
        id=session.id,
        payment_status=session.payment_status,
        livemode=session.livemode,
        link_id=session.payment_link,
        order_ref=metadata["order_ref"]
        if metadata and "order_ref" in metadata
        else None,
        amount_total=session.amount_total,
        currency=session.currency,
        consent=bool(
            session.consent and session.consent.terms_of_service == "accepted"
        ),
        email=session.customer_details.email if session.customer_details else None,
        invoice_id=session.invoice,
    )
