"""What Lauri can tell the concierge, on the phone or on the host.

A button and a typed line are the same thing: `approve 12 1`. Every channel
hands lines to `Commands.run` after checking who sent them.
"""

from __future__ import annotations

import re
import sqlite3
from collections.abc import Callable, Mapping
from dataclasses import dataclass, field

from .codes import normalize_code
from .domain import Actor, Category, State
from .facts import PARTS_DAYS
from .store import Refused, Store


@dataclass(frozen=True)
class Message:
    """Something to show Lauri. Each button is (label, command line)."""

    text: str
    buttons: list[tuple[str, str]] = field(default_factory=list)


def request_message(row: sqlite3.Row, fee_eur: int) -> Message:
    """The exact text that approving publishes. The first line identifies it."""
    rid, rev = row["id"], row["rev"]
    return Message(
        f"Request #{rid} v{rev}\n"
        f"{row['device_id']} · {row['category']} · {fee_eur} €\n\n"
        f"{row['text']}\n\n"
        "Approving publishes this text. Reply to this message to change it.",
        [("Approve text", f"approve {rid} {rev}"), ("Reject", f"reject {rid}")],
    )


def order_message(order: sqlite3.Row) -> Message:
    code, state = order["code"], State(order["state"])
    lines = [f"Order {code}: {state}", f"{order['fee_eur']} € · {order['text']}"]
    if order["paid_at"] and not order["consent_at"]:
        lines.append("No consent recorded: planning is blocked")
    if order["refunded_at"]:
        lines.append("Refunded")
    if order["pr_url"]:
        lines.append(order["pr_url"])
    buttons = []
    if state in (State.QUOTED, State.AWAITING_PAYMENT, State.PAYMENT_CLAIMED):
        buttons = [("Mark paid", f"paid {code}"), ("Cancel order", f"cancel {code}")]
    elif order["paid_at"] and not order["refunded_at"] and state is not State.DONE:
        buttons = [("Mark refunded", f"refunded {code}")]
    return Message("\n".join(lines), buttons)


HELP = """\
list
show CODE
approve ID VERSION / reject ID / edit ID TEXT
paid CODE / refunded CODE / cancel CODE
rerun CODE
layout CODE
parts-ordered CODE jlcpcb|aliexpress / parts-arrived CODE
building CODE [2027-W05]
done CODE"""


class Commands:
    def __init__(
        self,
        store: Store,
        fees: Mapping[Category, int],
        clock: Callable[[], int],
    ) -> None:
        self._store = store
        self._fees = fees
        self._clock = clock

    def run(self, line: str) -> Message:
        """Do what the line says and describe the outcome."""
        verb, _, rest = line.strip().removeprefix("/").partition(" ")
        method = getattr(self, "_do_" + verb.lower().replace("-", "_"), None)
        if method is None:
            return Message(HELP)
        try:
            return method(rest.strip())
        except Refused as err:
            return Message(str(err))

    def _order(self, typed: str) -> sqlite3.Row:
        code = normalize_code(typed)
        if code is None:
            raise Refused("Give the 4-character order code")
        return self._store.order_by_code(code)

    @staticmethod
    def _id(typed: str) -> int:
        if not re.fullmatch(r"#?[0-9]{1,9}", typed):
            raise Refused("Give the request number")
        return int(typed.removeprefix("#"))

    def _do_list(self, _: str) -> Message:
        lines = [
            f"#{r['id']} waits: {r['text']}" for r in self._store.pending_requests()
        ]
        lines += [
            f"{o['code']} {o['state']} {o['fee_eur']} €"
            for o in self._store.orders()[:20]
        ]
        return Message("\n".join(lines) or "Nothing open")

    def _do_show(self, rest: str) -> Message:
        return order_message(self._order(rest))

    def _do_approve(self, rest: str) -> Message:
        rid, _, rev = rest.partition(" ")
        if not re.fullmatch(r"[0-9]{1,9}", rev):
            raise Refused("Give the request number and the version you read")
        request_id = self._id(rid)
        fee = self._fees[Category(self._store.request(request_id)["category"])]
        order = self._store.approve_request(request_id, int(rev), fee, self._clock())
        return Message(f"#{request_id} is order {order['code']}, {fee} €")

    def _do_reject(self, rest: str) -> Message:
        request_id = self._id(rest)
        self._store.reject_request(request_id, self._clock())
        return Message(f"#{request_id} rejected")

    def _do_edit(self, rest: str) -> Message:
        rid, _, text = rest.partition(" ")
        request_id = self._id(rid)
        rev = self._store.edit_request(request_id, text, self._clock())
        return Message(f"#{request_id} is now version {rev}; approve that one")

    def _do_paid(self, rest: str) -> Message:
        """Only asks for the check: Stripe has to agree before it is PAID."""
        order, now = self._order(rest), self._clock()
        self._store.add_job(
            "verify_payment", f"{order['id']}:{now}", {"order_id": order["id"]}, now
        )
        return Message(f"Checking {order['code']} with Stripe")

    def _do_refunded(self, rest: str) -> Message:
        order = self._order(rest)
        self._store.mark_refunded(order["id"], self._clock())
        return Message(f"{order['code']} marked refunded")

    def _do_cancel(self, rest: str) -> Message:
        return self._move(rest, State.WITHDRAWN)

    def _do_rerun(self, rest: str) -> Message:
        order = self._order(rest)
        with self._store.tx():
            if order["state"] == State.FAILED:
                self._store.move(order["id"], State.PAID, Actor.LAURI, self._clock())
            elif order["state"] != State.PAID:
                raise Refused(f"{order['code']} is {order['state']}")
            self._store.set_fields(order["id"], dispatch_hold=0)
        return Message(f"{order['code']} may be planned again")

    def _do_layout(self, rest: str) -> Message:
        return self._move(rest, State.LAYOUT)

    def _do_parts_ordered(self, rest: str) -> Message:
        typed, _, source = rest.partition(" ")
        if source not in PARTS_DAYS:
            raise Refused(f"Give the source: {' or '.join(PARTS_DAYS)}")
        return self._move(
            typed,
            State.PARTS_ORDERED,
            parts_ordered_at=self._clock(),
            parts_source=source,
        )

    def _do_parts_arrived(self, rest: str) -> Message:
        return self._move(rest, State.PARTS_ARRIVED)

    def _do_building(self, rest: str) -> Message:
        """Start the build, or set another done week on one under way."""
        typed, _, week = rest.partition(" ")
        if week and not re.fullmatch(r"20[0-9]{2}-W(0[1-9]|[1-4][0-9]|5[0-2])", week):
            raise Refused("Give the week as 2027-W05")
        order = self._order(typed)
        if order["state"] == State.BUILDING:
            self._store.set_fields(order["id"], done_week=week or None)
            return Message(f"{order['code']}: done week {week or 'cleared'}")
        return self._move(typed, State.BUILDING, done_week=week or None)

    def _do_done(self, rest: str) -> Message:
        return self._move(rest, State.DONE)

    def _move(self, typed: str, target: State, **fields: object) -> Message:
        order = self._order(typed)
        with self._store.tx():
            if not self._store.move(order["id"], target, Actor.LAURI, self._clock()):
                state = self._store.order(order["id"])["state"]
                raise Refused(f"{order['code']} is {state}: it cannot become {target}")
            if fields:
                self._store.set_fields(order["id"], **fields)
        return Message(f"{order['code']} is {target}")
