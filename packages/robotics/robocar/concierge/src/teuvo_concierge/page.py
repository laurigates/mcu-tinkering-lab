"""The public order page and the Stripe webhook receiver (PRD-014 FR-030).

This process faces the internet, so it holds no key but the webhook's signing
secret. It reads the projection, and it can change nothing itself: whatever a
visitor or Stripe sends is put in the inbox for the service.
"""

from __future__ import annotations

import logging
import secrets
import time
from collections import OrderedDict, deque
from collections.abc import Awaitable, Callable
from pathlib import Path
from typing import Any
from urllib.parse import parse_qs

import jinja2
import stripe
from starlette.applications import Starlette
from starlette.middleware import Middleware
from starlette.middleware.base import BaseHTTPMiddleware
from starlette.requests import Request
from starlette.responses import HTMLResponse, PlainTextResponse, Response
from starlette.routing import Route

from . import texts
from .codes import normalize_code, token_hash
from .config import PageConfig
from .domain import UNPAID, State
from .shared import Inbox, ProjectionFile

log = logging.getLogger(__name__)

_HEADERS = {
    "Content-Security-Policy": (
        "default-src 'none'; style-src 'unsafe-inline'; form-action 'self';"
        " base-uri 'none'; frame-ancestors 'none'"
    ),
    # The order URL is a capability: it must not leak in a Referer or a cache.
    "Referrer-Policy": "no-referrer",
    "Cache-Control": "no-store",
    "X-Content-Type-Options": "nosniff",
    "X-Robots-Tag": "noindex",
}
_EVENTS = frozenset(
    {
        "checkout.session.completed",
        "checkout.session.async_payment_succeeded",
        "checkout.session.async_payment_failed",
    }
)
_MAX_FORM = 4096
_MAX_WEBHOOK = 256 * 1024

_STATE_TEXT = {
    State.QUOTED: "Odottaa maksua",
    State.AWAITING_PAYMENT: "Odottaa maksua",
    State.PAYMENT_CLAIMED: "Kiitos! Lauri kuittaa vielä maksun",
    State.PAID: "Maksettu",
    State.APPROVED: "Suunnittelu alkaa",
    State.PLANNING: "Suunnitelmaa tehdään",
    State.PLAN_READY: "Suunnitelma on valmis",
    State.DONE: "Valmis",
    State.WITHDRAWN: "Peruutettu",
    State.REFUNDED: "Maksu palautettu",
    State.EXPIRED: "Vanhentunut",
    State.FAILED: "Suunnitelma ei onnistunut, Lauri selvittää asiaa",
}


class RateLimit:
    """At most `count` hits per `seconds` for a key, over a bounded table."""

    MAX_KEYS = 10_000

    def __init__(
        self, count: int, seconds: float, clock: Callable[[], float] = time.monotonic
    ) -> None:
        self._count, self._seconds, self._clock = count, seconds, clock
        self._hits: OrderedDict[str, deque[float]] = OrderedDict()

    def allow(self, key: str) -> bool:
        now = self._clock()
        hits = self._hits.setdefault(key, deque())
        self._hits.move_to_end(key)
        while hits and hits[0] <= now - self._seconds:
            hits.popleft()
        while len(self._hits) > self.MAX_KEYS:
            self._hits.popitem(last=False)
        if len(hits) >= self._count:
            return False
        hits.append(now)
        return True


class _SecurityHeaders(BaseHTTPMiddleware):
    async def dispatch(
        self, request: Request, call_next: Callable[[Request], Awaitable[Response]]
    ) -> Response:
        response = await call_next(request)
        response.headers.update(_HEADERS)
        return response


class _TooLarge(Exception):
    pass


async def _body(request: Request, limit: int) -> bytes:
    """The body, read no further than the limit whatever Content-Length says."""
    body = b""
    async for chunk in request.stream():
        body += chunk
        if len(body) > limit:
            raise _TooLarge
    return body


async def _form(request: Request) -> dict[str, str]:
    raw = (await _body(request, _MAX_FORM)).decode("utf-8", "replace")
    return {k: v[0] for k, v in parse_qs(raw, max_num_fields=10).items()}


class Page:
    def __init__(self, config: PageConfig, shared: Path) -> None:
        self._config = config
        self._projection = ProjectionFile(shared / "projection.json")
        self._inbox = Inbox(shared / "inbox.db")
        self._env = jinja2.Environment(
            loader=jinja2.PackageLoader("teuvo_concierge"),
            autoescape=True,
            undefined=jinja2.StrictUndefined,
        )
        # A code has about a million values and few are live, so guessing is
        # slowed per visitor, and in total for a visitor with many addresses.
        self._per_visitor = RateLimit(10, 60)
        self._everyone = RateLimit(300, 60)

    def _html(self, template: str, status: int = 200, **values: Any) -> HTMLResponse:
        return HTMLResponse(self._env.get_template(template).render(values), status)

    def _message(self, title: str, text: str, status: int = 200) -> HTMLResponse:
        return self._html("message.html", status, title=title, text=text)

    def _limited(
        self, request: Request, *, guessable: bool = False
    ) -> HTMLResponse | None:
        """The total applies only to typed codes: a token cannot be guessed,
        and a crowd at the front page must not close the withdrawal form."""
        client = request.client.host if request.client else ""
        visitor = request.headers.get("cf-connecting-ip", client)
        if self._per_visitor.allow(visitor) and (
            not guessable or self._everyone.allow("")
        ):
            return None
        return self._message("Hetkinen", "Liian monta yritystä. Odota minuutti.", 429)

    def _by_token(self, request: Request) -> dict[str, Any] | None:
        wanted = token_hash(request.path_params["token"])
        return next(
            (o for o in self._projection.orders() if o["token_hash"] == wanted), None
        )

    def _missing(self) -> HTMLResponse:
        return self._message("Ei löytynyt", "Tilausta ei löytynyt.", 404)

    def _busy(self) -> HTMLResponse:
        return self._message(
            "Yritä uudelleen",
            "Palvelu on ruuhkautunut, eikä ilmoitusta voitu vastaanottaa."
            f" Yritä uudelleen tai kirjoita: {self._config.seller.email}",
            503,
        )

    async def front(self, request: Request) -> Response:
        return self._html("front.html", error=None)

    async def quote(self, request: Request) -> Response:
        """Typed code -> the quote, for an order that waits for its payment."""
        if limited := self._limited(request, guessable=True):
            return limited
        code = normalize_code((await _form(request)).get("koodi", ""))
        order = next((o for o in self._projection.orders() if o["code"] == code), None)
        if order is None or State(order["state"]) not in UNPAID:
            # The same answer for a paid order as for none: its page needs the
            # link that was sent to the payer.
            return self._html(
                "front.html",
                404,
                error="Koodilla ei löytynyt maksamatonta tilausta."
                " Jos olet jo maksanut, avaa tilauksesi sivu sähköpostin linkistä.",
            )
        if order["link_url"]:
            self._inbox.put("served", order["code"], {"code": order["code"]})
        return self._html(
            "quote.html", order=order, terms=texts.terms(self._config.seller)
        )

    async def terms(self, request: Request) -> Response:
        return self._html("terms.html", terms=texts.terms(self._config.seller))

    async def order(self, request: Request) -> Response:
        if limited := self._limited(request):
            return limited
        order = self._by_token(request)
        if order is None:
            return self._missing()
        state = State(order["state"])
        if request.query_params.get("maksettu") == "1" and state in UNPAID:
            self._inbox.put(
                "claimed",
                f"{order['code']}:{order['link_url']}",
                {"code": order["code"]},
            )
            state = State.PAYMENT_CLAIMED
        return self._html(
            "order.html",
            order=order,
            state_text=_STATE_TEXT.get(state, "Rakenteilla"),
            can_withdraw=self._can_withdraw(order),
            token=request.path_params["token"],
        )

    @staticmethod
    def _can_withdraw(order: dict[str, Any]) -> bool:
        """Open for the whole period, whatever the order's state (6:14 a)."""
        if order["state"] in (State.WITHDRAWN, State.REFUNDED, State.EXPIRED):
            return False
        ends = order["withdrawal_ends"]
        return ends is None or time.time() <= ends

    async def withdraw(self, request: Request) -> Response:
        """The statement, then a separate confirmation, as 6:14 a asks."""
        if limited := self._limited(request):
            return limited
        order = self._by_token(request)
        if order is None:
            return self._missing()
        if not self._can_withdraw(order):
            return self._message(
                "Peruuttaminen",
                "Tätä tilausta ei voi enää peruuttaa tällä sivulla.",
                409,
            )
        form = await _form(request) if request.method == "POST" else {}
        name = " ".join(form.get("nimi", "").split())[:100]
        if not name or not name.isprintable():
            return self._html("withdraw.html", order=order, name=None)
        if form.get("vahvista") != "1":
            return self._html("withdraw.html", order=order, name=name)
        kept = self._inbox.put(
            "withdrawal",
            order["code"],
            {"code": order["code"], "name": name, "at": int(time.time())},
        )
        if not kept:
            return self._busy()
        return self._message(
            "Peruutus vastaanotettu",
            f"Tilauksen {order['code']} peruutusilmoitus on vastaanotettu."
            " Saat siitä vahvistuksen sähköpostiisi, jos olet jo maksanut.",
        )

    async def lost_link(self, request: Request) -> Response:
        if request.method == "GET":
            return self._html("lost.html")
        if limited := self._limited(request, guessable=True):
            return limited
        form = await _form(request)
        code, email = normalize_code(form.get("koodi", "")), form.get("email", "")
        if code and 3 <= len(email) <= 254:
            kept = self._inbox.put(
                "lost_link", secrets.token_hex(16), {"code": code, "email": email}
            )
            if not kept:
                return self._busy()
        # Never says whether the two matched.
        return self._message(
            "Tarkista sähköpostisi",
            "Jos koodi ja sähköpostiosoite kuuluvat samaan tilaukseen, linkki on matkalla.",
        )

    async def webhook(self, request: Request) -> Response:
        """Verify, note which session to look at, and answer. The service asks
        Stripe itself what happened to that session."""
        body = await _body(request, _MAX_WEBHOOK)
        try:
            event = stripe.Webhook.construct_event(
                body,
                request.headers.get("stripe-signature"),
                self._config.webhook_secret,
            )
        except (ValueError, stripe.SignatureVerificationError):
            return PlainTextResponse("bad signature", 400)
        if event.type in _EVENTS and not self._inbox.put(
            "stripe",
            event.id,
            {
                "type": event.type,
                "session_id": event.data.object.id,
                "livemode": event.livemode,
            },
        ):
            return PlainTextResponse("busy", 503)  # Stripe sends it again
        return PlainTextResponse("ok")

    async def health(self, request: Request) -> Response:
        return PlainTextResponse("ok")

    async def too_large(self, request: Request, exc: Exception) -> Response:
        return PlainTextResponse("too large", 413)

    async def bad_form(self, request: Request, exc: Exception) -> Response:
        return PlainTextResponse("bad request", 400)


def create_app(config: PageConfig, shared: Path) -> Starlette:
    page = Page(config, shared)
    return Starlette(
        routes=[
            Route("/", page.front),
            Route("/tilaus", page.quote, methods=["POST"]),
            Route("/ehdot", page.terms),
            Route("/o/{token}", page.order),
            Route("/o/{token}/peruuta", page.withdraw, methods=["GET", "POST"]),
            Route("/linkki", page.lost_link, methods=["GET", "POST"]),
            Route("/stripe/webhook", page.webhook, methods=["POST"]),
            Route("/healthz", page.health),
        ],
        middleware=[Middleware(_SecurityHeaders)],
        exception_handlers={_TooLarge: page.too_large, ValueError: page.bad_form},
    )
