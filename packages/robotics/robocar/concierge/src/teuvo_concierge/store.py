"""The concierge's SQLite database: the only place order state lives.

Several processes may open it (the service, and `teuvo-concierge ctl` on the
host), so every state change is one IMMEDIATE transaction and every order move
is a compare-and-set on the state it was decided from. Work with an outside
effect (a message, a mail, a Stripe call) is written as a job in the same
transaction and done later by the service, so a crash loses neither.
"""

from __future__ import annotations

import json
import os
import sqlite3
from collections.abc import Generator
from contextlib import contextmanager
from dataclasses import dataclass
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

from .codes import new_code, new_token
from .domain import (
    IN_PLANNING,
    MAX_TEXT_CHARS,
    TERMINAL,
    UNPAID,
    Actor,
    State,
    UpgradeRequest,
    is_plain_text,
    may_move,
)

DAY = 86400
QUOTE_DAYS = 14

_SCHEMA = """
CREATE TABLE IF NOT EXISTS requests (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    device_id TEXT NOT NULL,
    req_id TEXT NOT NULL,
    category TEXT NOT NULL,
    summary TEXT NOT NULL,       -- as received
    lang TEXT NOT NULL,
    text TEXT NOT NULL,          -- as Lauri last edited it
    rev INTEGER NOT NULL DEFAULT 1,
    status TEXT NOT NULL CHECK (status IN ('PENDING','APPROVED','REJECTED','LIMITED')),
    received_at INTEGER NOT NULL,
    decided_at INTEGER,
    UNIQUE (device_id, req_id)
);
CREATE TABLE IF NOT EXISTS orders (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    request_id INTEGER NOT NULL UNIQUE REFERENCES requests(id),
    device_id TEXT NOT NULL,
    req_id TEXT NOT NULL,
    code TEXT NOT NULL UNIQUE,
    token TEXT NOT NULL UNIQUE,
    category TEXT NOT NULL,
    text TEXT NOT NULL,          -- approved, and never edited afterwards
    fee_eur INTEGER NOT NULL CHECK (fee_eur > 0),
    state TEXT NOT NULL,
    created_at INTEGER NOT NULL,
    expires_at INTEGER NOT NULL,
    link_seq INTEGER NOT NULL DEFAULT 1,
    link_id TEXT,
    link_url TEXT,
    session_id TEXT,
    payer_email TEXT,
    invoice_url TEXT,
    paid_at INTEGER,
    consent_at INTEGER,
    confirmation_sent_at INTEGER,
    refunded_at INTEGER,
    dispatch_hold INTEGER NOT NULL DEFAULT 0,
    pr_url TEXT,
    parts_ordered_at INTEGER,
    parts_source TEXT,
    done_week TEXT
);
CREATE TABLE IF NOT EXISTS transitions (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    order_id INTEGER NOT NULL REFERENCES orders(id),
    source TEXT,
    target TEXT NOT NULL,
    actor TEXT NOT NULL,
    at INTEGER NOT NULL
);
CREATE TABLE IF NOT EXISTS jobs (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    kind TEXT NOT NULL,
    key TEXT NOT NULL,
    payload TEXT NOT NULL,
    attempts INTEGER NOT NULL DEFAULT 0,
    next_at INTEGER NOT NULL,
    done_at INTEGER,
    error TEXT,
    UNIQUE (kind, key)
);
CREATE TABLE IF NOT EXISTS devices (
    device_id TEXT PRIMARY KEY,
    online INTEGER NOT NULL DEFAULT 0,
    facts_due_at INTEGER NOT NULL DEFAULT 0
);
CREATE TABLE IF NOT EXISTS lease (
    id INTEGER PRIMARY KEY CHECK (id = 1),
    order_id INTEGER NOT NULL REFERENCES orders(id),
    dispatched_at INTEGER NOT NULL,
    run_id INTEGER
);
CREATE TABLE IF NOT EXISTS dispatches (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    order_id INTEGER NOT NULL REFERENCES orders(id),
    at INTEGER NOT NULL
);
CREATE TABLE IF NOT EXISTS meta (key TEXT PRIMARY KEY, value TEXT NOT NULL);
"""


class Refused(Exception):
    """The action is not allowed now. The message is for Lauri."""


@dataclass(frozen=True)
class Payment:
    """What a re-fetched, checked Checkout Session proves about an order."""

    session_id: str
    consent: bool
    email: str | None
    invoice_url: str | None


@dataclass(frozen=True)
class Job:
    id: int
    kind: str
    payload: dict[str, Any]
    attempts: int


class Store:
    def __init__(self, path: Path | str) -> None:
        if path != ":memory:":
            path = Path(path)
            # Created owner-only: it holds payer e-mails and order tokens.
            os.close(os.open(path, os.O_CREAT | os.O_RDWR, 0o600))
        self.db = sqlite3.connect(path, isolation_level=None, timeout=10)
        self.db.row_factory = sqlite3.Row
        self.db.execute("PRAGMA journal_mode = WAL")
        self.db.execute("PRAGMA foreign_keys = ON")
        self.db.executescript(_SCHEMA)

    def close(self) -> None:
        self.db.close()

    @contextmanager
    def tx(self) -> Generator[None]:
        """One IMMEDIATE transaction; a nested use joins the outer one."""
        if self.db.in_transaction:
            yield
            return
        self.db.execute("BEGIN IMMEDIATE")
        try:
            yield
        except BaseException:
            self.db.execute("ROLLBACK")
            raise
        self.db.execute("COMMIT")

    def backup(self, path: Path) -> None:
        os.close(os.open(path, os.O_CREAT | os.O_EXCL | os.O_RDWR, 0o600))
        target = sqlite3.connect(path)
        try:
            self.db.backup(target)
        finally:
            target.close()

    # Requests

    def add_request(
        self, req: UpgradeRequest, now: int, *, daily_cap: int
    ) -> int | None:
        """Record a request once. None for a repeat or one over the cap.

        A request over the cap is kept as LIMITED, so its redelivery on
        another day is still a repeat.
        """
        with self.tx():
            self._touch_device(req.device_id)
            if self.db.execute(
                "SELECT 1 FROM requests WHERE device_id = ? AND req_id = ?",
                (req.device_id, req.req_id),
            ).fetchone():
                return None
            recent = self.db.execute(
                "SELECT count(*) FROM requests WHERE device_id = ? AND received_at > ?"
                " AND status != 'LIMITED'",
                (req.device_id, now - DAY),
            ).fetchone()[0]
            limited = recent >= daily_cap
            row_id = self.db.execute(
                "INSERT INTO requests (device_id, req_id, category, summary, lang, text,"
                " status, received_at) VALUES (?,?,?,?,?,?,?,?)",
                (
                    req.device_id,
                    req.req_id,
                    req.category,
                    req.summary,
                    req.lang,
                    req.summary,
                    "LIMITED" if limited else "PENDING",
                    now,
                ),
            ).lastrowid
            assert row_id is not None
            if limited:
                return None
            self.add_job("show_request", f"{row_id}:1", {"request_id": row_id}, now)
            return row_id

    def request(self, request_id: int) -> sqlite3.Row:
        row = self.db.execute(
            "SELECT * FROM requests WHERE id = ?", (request_id,)
        ).fetchone()
        if row is None:
            raise Refused(f"No request #{request_id}")
        return row

    def pending_requests(self) -> list[sqlite3.Row]:
        return self.db.execute(
            "SELECT * FROM requests WHERE status = 'PENDING' ORDER BY id"
        ).fetchall()

    def edit_request(self, request_id: int, text: str, now: int) -> int:
        """Replace the text and return its new revision, which needs approval."""
        text = " ".join(text.split())
        if not is_plain_text(text) or len(text) > MAX_TEXT_CHARS:
            raise Refused(f"The text must be 1 to {MAX_TEXT_CHARS} plain characters")
        with self.tx():
            row = self._pending(request_id)
            rev = row["rev"] + 1
            self.db.execute(
                "UPDATE requests SET text = ?, rev = ? WHERE id = ?",
                (text, rev, request_id),
            )
            self.add_job(
                "show_request", f"{request_id}:{rev}", {"request_id": request_id}, now
            )
            return rev

    def reject_request(self, request_id: int, now: int) -> None:
        with self.tx():
            self._pending(request_id)
            self.db.execute(
                "UPDATE requests SET status = 'REJECTED', decided_at = ? WHERE id = ?",
                (now, request_id),
            )

    def approve_request(
        self, request_id: int, rev: int, fee_eur: int, now: int
    ) -> sqlite3.Row:
        """Approve the text Lauri saw (`rev`) and open a QUOTED order for it."""
        with self.tx():
            row = self._pending(request_id)
            if row["rev"] != rev:
                raise Refused(f"#{request_id} was edited; approve version {row['rev']}")
            self.db.execute(
                "UPDATE requests SET status = 'APPROVED', decided_at = ? WHERE id = ?",
                (now, request_id),
            )
            order_id = self.db.execute(
                "INSERT INTO orders (request_id, device_id, req_id, code, token, category,"
                " text, fee_eur, state, created_at, expires_at)"
                " VALUES (?,?,?,?,?,?,?,?,?,?,?)",
                (
                    request_id,
                    row["device_id"],
                    row["req_id"],
                    self._free_code(),
                    new_token(),
                    row["category"],
                    row["text"],
                    fee_eur,
                    State.QUOTED,
                    now,
                    now + QUOTE_DAYS * DAY,
                ),
            ).lastrowid
            assert order_id is not None
            self._log(order_id, None, State.QUOTED, Actor.LAURI, now)
            self.add_job("create_link", f"{order_id}:1", {"order_id": order_id}, now)
            self._facts_changed(row["device_id"])
            return self.order(order_id)

    def _pending(self, request_id: int) -> sqlite3.Row:
        row = self.request(request_id)
        if row["status"] != "PENDING":
            raise Refused(f"#{request_id} is already {row['status'].lower()}")
        return row

    def _free_code(self) -> str:
        # Codes are never reused: an old one may still be in somebody's mail.
        for _ in range(100):
            code = new_code()
            if not self.db.execute(
                "SELECT 1 FROM orders WHERE code = ?", (code,)
            ).fetchone():
                return code
        raise Refused("No free order code")

    # Orders

    def order(self, order_id: int) -> sqlite3.Row:
        row = self.db.execute(
            "SELECT * FROM orders WHERE id = ?", (order_id,)
        ).fetchone()
        if row is None:
            raise Refused("No such order")
        return row

    def order_by_code(self, code: str) -> sqlite3.Row:
        row = self.db.execute("SELECT * FROM orders WHERE code = ?", (code,)).fetchone()
        if row is None:
            raise Refused(f"No order {code}")
        return row

    def orders(self) -> list[sqlite3.Row]:
        return self.db.execute(
            "SELECT * FROM orders ORDER BY created_at DESC, id DESC"
        ).fetchall()

    def move(self, order_id: int, target: State, actor: Actor, now: int) -> bool:
        """Move an order if the table allows this actor to; False otherwise.

        An unpaid order never becomes PAID here: that takes `record_payment`,
        with evidence.
        """
        with self.tx():
            source = State(self.order(order_id)["state"])
            if target is State.PAID and source in UNPAID:
                return False
            return self._move(order_id, source, target, actor, now)

    def record_payment(
        self, order_id: int, actor: Actor, payment: Payment, now: int
    ) -> bool:
        """UNPAID -> PAID, with what the checked session says. False if the
        order was not waiting for a payment."""
        with self.tx():
            source = State(self.order(order_id)["state"])
            if source not in UNPAID:
                return False
            if not self._move(order_id, source, State.PAID, actor, now):
                return False
            self.db.execute(
                "UPDATE orders SET session_id = ?, payer_email = ?, invoice_url = ?,"
                " paid_at = ?, consent_at = ? WHERE id = ?",
                (
                    payment.session_id,
                    payment.email,
                    payment.invoice_url,
                    now,
                    now if payment.consent else None,
                    order_id,
                ),
            )
            if payment.consent and payment.email:
                self.add_job(
                    "mail_confirmation", str(order_id), {"order_id": order_id}, now
                )
            return True

    def _move(
        self, order_id: int, source: State, target: State, actor: Actor, now: int
    ) -> bool:
        if not may_move(source, target, actor):
            return False
        moved = self.db.execute(
            "UPDATE orders SET state = ? WHERE id = ? AND state = ?",
            (target, order_id, source),
        ).rowcount
        if moved != 1:
            return False
        self._log(order_id, source, target, actor, now)
        order = self.order(order_id)
        if target in TERMINAL and source in UNPAID and order["link_id"]:
            self.add_job(
                "deactivate_link", order["link_id"], {"link_id": order["link_id"]}, now
            )
        if target is State.REFUNDED:
            self.set_fields(order_id, refunded_at=now)
        self._facts_changed(order["device_id"])
        return True

    def mark_refunded(self, order_id: int, now: int) -> None:
        """Record a refund made in the Stripe Dashboard.

        A withdrawn or expired order stays in that exit; only the date is kept.
        """
        with self.tx():
            order = self.order(order_id)
            if order["refunded_at"]:
                raise Refused(f"{order['code']} is already marked refunded")
            if order["state"] in (State.WITHDRAWN, State.EXPIRED):
                self.set_fields(order_id, refunded_at=now)
            elif not self.move(order_id, State.REFUNDED, Actor.LAURI, now):
                raise Refused(f"{order['code']} is {order['state']}: nothing to refund")

    def reopen_payment(self, order_id: int, now: int) -> bool:
        """A delayed payment failed: ask again, with a new link."""
        with self.tx():
            order = self.order(order_id)
            if order["state"] == State.PAYMENT_CLAIMED:
                self.move(order_id, State.AWAITING_PAYMENT, Actor.WEBHOOK, now)
            elif order["state"] not in UNPAID:
                return False
            if order["link_id"]:
                self.add_job(
                    "deactivate_link",
                    order["link_id"],
                    {"link_id": order["link_id"]},
                    now,
                )
            seq = order["link_seq"] + 1
            self.set_fields(order_id, link_seq=seq, link_id=None, link_url=None)
            self.add_job(
                "create_link", f"{order_id}:{seq}", {"order_id": order_id}, now
            )
            return True

    _SETTABLE = frozenset(
        {
            "link_seq",
            "link_id",
            "link_url",
            "confirmation_sent_at",
            "refunded_at",
            "dispatch_hold",
            "pr_url",
            "parts_ordered_at",
            "parts_source",
            "done_week",
        }
    )

    def set_fields(self, order_id: int, **fields: Any) -> None:
        """Set columns that carry no rule of their own. State, payment and
        consent are not among them."""
        if not fields.keys() <= self._SETTABLE:
            raise ValueError(f"not settable: {sorted(fields.keys() - self._SETTABLE)}")
        with self.tx():
            self.db.execute(
                f"UPDATE orders SET {', '.join(f'{k} = ?' for k in fields)} WHERE id = ?",
                (*fields.values(), order_id),
            )
            self._facts_changed(self.order(order_id)["device_id"])

    def expire_quotes(self, now: int) -> list[sqlite3.Row]:
        with self.tx():
            due = self.db.execute(
                "SELECT * FROM orders WHERE expires_at <= ? AND state IN (?, ?)",
                (now, State.QUOTED, State.AWAITING_PAYMENT),
            ).fetchall()
            return [
                o for o in due if self.move(o["id"], State.EXPIRED, Actor.TIMER, now)
            ]

    def history(self, order_id: int) -> list[sqlite3.Row]:
        return self.db.execute(
            "SELECT * FROM transitions WHERE order_id = ? ORDER BY id", (order_id,)
        ).fetchall()

    def _log(
        self,
        order_id: int,
        source: State | None,
        target: State,
        actor: Actor,
        now: int,
    ) -> None:
        self.db.execute(
            "INSERT INTO transitions (order_id, source, target, actor, at)"
            " VALUES (?,?,?,?,?)",
            (order_id, source, target, actor, now),
        )

    # The planning lease (one run at a time)

    def paid_orders(self) -> list[sqlite3.Row]:
        """Orders a plan may be owed to, the first payer first."""
        return self.db.execute(
            "SELECT * FROM orders WHERE state = ? ORDER BY paid_at, id", (State.PAID,)
        ).fetchall()

    def dispatch_blocker(self, order_id: int, now: int, monthly_cap: int) -> str | None:
        """Why this order may not be dispatched now, or None if it may."""
        order = self.order(order_id)
        if order["state"] != State.PAID:
            return f"is {order['state']}, not PAID"
        if order["consent_at"] is None:
            return "has no recorded consent to start within the withdrawal period"
        if order["confirmation_sent_at"] is None:
            return "has no contract confirmation sent"
        if order["dispatch_hold"]:
            return "waits for Lauri to ask for a new run"
        if self.db.execute("SELECT 1 FROM lease").fetchone():
            return "waits for the running plan to finish"
        month = datetime.fromtimestamp(now, UTC).replace(
            day=1, hour=0, minute=0, second=0, microsecond=0
        )
        used = self.db.execute(
            "SELECT count(*) FROM dispatches WHERE at >= ?", (int(month.timestamp()),)
        ).fetchone()[0]
        if used >= monthly_cap:
            return f"waits: this month's {monthly_cap} planning runs are used"
        return None

    def take_lease(self, order_id: int, now: int, monthly_cap: int) -> bool:
        """Record a dispatch, if every gate is open. Call before dispatching."""
        with self.tx():
            if self.dispatch_blocker(order_id, now, monthly_cap):
                return False
            self.db.execute(
                "INSERT INTO lease (id, order_id, dispatched_at) VALUES (1, ?, ?)",
                (order_id, now),
            )
            self.db.execute(
                "INSERT INTO dispatches (order_id, at) VALUES (?, ?)", (order_id, now)
            )
            return True

    def lease(self) -> sqlite3.Row | None:
        return self.db.execute(
            "SELECT lease.*, orders.code, orders.state FROM lease"
            " JOIN orders ON orders.id = lease.order_id"
        ).fetchone()

    def set_run(self, order_id: int, run_id: int) -> None:
        self.db.execute(
            "UPDATE lease SET run_id = ? WHERE order_id = ?", (run_id, order_id)
        )

    def release_lease(self, order_id: int) -> None:
        self.db.execute("DELETE FROM lease WHERE order_id = ?", (order_id,))

    def run_must_stop(self) -> bool:
        """The leased order left planning by an exit; its run must be cancelled."""
        lease = self.lease()
        return lease is not None and State(lease["state"]) not in {
            State.PAID,
            *IN_PLANNING,
        }

    # Jobs

    def add_job(self, kind: str, key: str, payload: dict[str, Any], now: int) -> bool:
        """Queue a job once per (kind, key); False if it was queued before."""
        return (
            self.db.execute(
                "INSERT OR IGNORE INTO jobs (kind, key, payload, next_at)"
                " VALUES (?,?,?,?)",
                (kind, key, json.dumps(payload), now),
            ).rowcount
            == 1
        )

    def due_jobs(self, now: int) -> list[Job]:
        return [
            Job(r["id"], r["kind"], json.loads(r["payload"]), r["attempts"])
            for r in self.db.execute(
                "SELECT * FROM jobs WHERE done_at IS NULL AND next_at <= ? ORDER BY id",
                (now,),
            )
        ]

    def finish_job(self, job_id: int, now: int, error: str | None = None) -> None:
        # The row stays, so the job is not queued again; what it carried (an
        # e-mail address, a name) does not.
        self.db.execute(
            "UPDATE jobs SET done_at = ?, error = ?, payload = '{}' WHERE id = ?",
            (now, error, job_id),
        )

    def retry_job(self, job_id: int, next_at: int, error: str) -> None:
        self.db.execute(
            "UPDATE jobs SET attempts = attempts + 1, next_at = ?, error = ? WHERE id = ?",
            (next_at, error, job_id),
        )

    # Facts

    def _touch_device(self, device_id: str) -> None:
        self.db.execute(
            "INSERT OR IGNORE INTO devices (device_id) VALUES (?)", (device_id,)
        )

    def set_device_online(self, device_id: str, online: bool) -> None:
        with self.tx():
            self._touch_device(device_id)
            self.db.execute(
                "UPDATE devices SET online = ? WHERE device_id = ?",
                (int(online), device_id),
            )
            if online:
                # Also when it was online already: a robot drops its facts on
                # any disconnect, even one too short for its Last Will.
                self._facts_changed(device_id)

    def _facts_changed(self, device_id: str) -> None:
        self.db.execute(
            "UPDATE devices SET facts_due_at = 0 WHERE device_id = ?", (device_id,)
        )

    def all_facts_due(self) -> None:
        self.db.execute("UPDATE devices SET facts_due_at = 0")

    def take_facts_turn(self, now: int, interval: int) -> list[tuple[str, int]]:
        """Devices whose facts are due, each with a fresh `seq`."""
        with self.tx():
            due = self.db.execute(
                "SELECT device_id FROM devices WHERE facts_due_at <= ?", (now,)
            ).fetchall()
            turn = []
            for row in due:
                self.db.execute(
                    "UPDATE devices SET facts_due_at = ? WHERE device_id = ?",
                    (now + interval, row["device_id"]),
                )
                turn.append((row["device_id"], self._next_seq()))
            return turn

    def _next_seq(self) -> int:
        return int(
            self.db.execute(
                "INSERT INTO meta (key, value) VALUES ('facts_seq', '1')"
                " ON CONFLICT (key) DO UPDATE SET value = CAST(value AS INTEGER) + 1"
                " RETURNING value"
            ).fetchone()[0]
        )
