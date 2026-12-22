"""The two files the service and the order page share.

The projection goes one way: the service writes it, the page reads it. The
inbox goes the other: the page appends what a visitor or Stripe sent, the
service takes it out. Neither holds a Stripe, broker or mail credential, but
the projection holds Payment Link URLs, so both files are owner-only.
"""

from __future__ import annotations

import json
import os
import sqlite3
import tempfile
from collections.abc import Iterable
from datetime import datetime, time, timedelta
from pathlib import Path
from typing import Any

from .codes import token_hash
from .domain import TERMINAL, State
from .facts import HELSINKI

WITHDRAWAL_DAYS = 14


def withdrawal_ends(paid_at: int) -> int:
    """The end of the 14th day after the contract, in Finnish time."""
    day = datetime.fromtimestamp(paid_at, HELSINKI).date()
    last = datetime.combine(day + timedelta(days=WITHDRAWAL_DAYS + 1), time(), HELSINKI)
    return int(last.timestamp()) - 1


def build_projection(orders: Iterable[sqlite3.Row], now: int) -> dict[str, Any]:
    """Every open order, and every one still inside its withdrawal period."""
    shown = []
    for o in orders:
        ends = withdrawal_ends(o["paid_at"]) if o["paid_at"] else None
        if State(o["state"]) in TERMINAL and (ends is None or ends < now):
            continue
        shown.append(
            {
                "code": o["code"],
                "state": o["state"],
                "text": o["text"],
                "fee_eur": o["fee_eur"],
                "expires_at": o["expires_at"],
                "link_url": o["link_url"],
                "token_hash": token_hash(o["token"]),
                "withdrawal_ends": ends,
                "invoice_url": o["invoice_url"],
                "pr_url": o["pr_url"],
            }
        )
    return {"orders": shown}


class ProjectionFile:
    def __init__(self, path: Path) -> None:
        self._path = path
        self._written: str | None = None
        self._stamp: tuple[int, int] | None = None
        self._orders: list[dict[str, Any]] = []

    def write(self, projection: dict[str, Any]) -> None:
        body = json.dumps(projection, ensure_ascii=False)
        if body == self._written and self._path.exists():
            return
        # mkstemp creates the file 0600; the rename makes the swap atomic.
        fd, tmp = tempfile.mkstemp(dir=self._path.parent, prefix=".projection-")
        try:
            with os.fdopen(fd, "w") as f:
                f.write(body)
            os.replace(tmp, self._path)
        except BaseException:
            Path(tmp).unlink(missing_ok=True)
            raise
        self._written = body

    def orders(self) -> list[dict[str, Any]]:
        """The current orders; [] while the service has not written any."""
        try:
            stat = self._path.stat()
        except FileNotFoundError:
            return []
        stamp = (stat.st_mtime_ns, stat.st_ino)
        if stamp != self._stamp:
            self._orders = json.loads(self._path.read_text())["orders"]
            self._stamp = stamp
        return self._orders


class Inbox:
    """Events from the page, each kept until the service has queued it."""

    MAX_WAITING = 10_000

    def __init__(self, path: Path) -> None:
        os.close(os.open(path, os.O_CREAT | os.O_RDWR, 0o600))
        self._db = sqlite3.connect(
            path, isolation_level=None, timeout=10, check_same_thread=False
        )
        self._db.execute(
            "CREATE TABLE IF NOT EXISTS events (id INTEGER PRIMARY KEY AUTOINCREMENT,"
            " kind TEXT NOT NULL, key TEXT NOT NULL, payload TEXT NOT NULL,"
            " UNIQUE (kind, key))"
        )

    def put(self, kind: str, key: str, payload: dict[str, Any]) -> bool:
        """False if the inbox is full, so the caller must not say "received"."""
        waiting = self._db.execute("SELECT count(*) FROM events").fetchone()[0]
        if waiting >= self.MAX_WAITING:
            return False
        self._db.execute(
            "INSERT OR IGNORE INTO events (kind, key, payload) VALUES (?,?,?)",
            (kind, key, json.dumps(payload)),
        )
        return True

    def waiting(self) -> list[tuple[int, str, str, dict[str, Any]]]:
        return [
            (i, kind, key, json.loads(payload))
            for i, kind, key, payload in self._db.execute(
                "SELECT id, kind, key, payload FROM events ORDER BY id LIMIT 100"
            )
        ]

    def remove(self, event_id: int) -> None:
        self._db.execute("DELETE FROM events WHERE id = ?", (event_id,))

    def close(self) -> None:
        self._db.close()
