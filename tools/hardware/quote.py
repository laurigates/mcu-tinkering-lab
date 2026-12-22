"""A dated price for a part's source (PRD-016 FR-045), as `quote` in TOML.

    buy   = "aliexpress:32901883276"
    quote = { price = 1.26, currency = "EUR", date = 2026-10-31 }

The price is per piece, for the source named in the same table: its `buy`, else
its `lcsc`. hardware.toml parts and parts-registry entries both take it.
"""

from __future__ import annotations

import datetime
import re
from dataclasses import dataclass
from typing import Any

from .errors import HardwareError

KEYS = {"price", "currency", "date"}
_CURRENCY = re.compile(r"[A-Z]{3}")


@dataclass(frozen=True)
class Quote:
    price: float  # per piece
    currency: str  # ISO 4217: "EUR"
    date: datetime.date  # when the price was read


def parse(where: str, table: dict[str, Any]) -> Quote | None:
    """`table`'s `quote`, or None without one."""
    if "quote" not in table:
        return None
    q = table["quote"]
    if not isinstance(q, dict) or set(q) != KEYS:
        raise HardwareError(
            f"{where}: quote must be {{ price, currency, date }}, got {q!r}"
        )
    price, currency, date = q["price"], q["currency"], q["date"]
    if not isinstance(price, (int, float)) or isinstance(price, bool) or price < 0:
        raise HardwareError(f"{where}: quote price must be a number >= 0")
    if not isinstance(currency, str) or not _CURRENCY.fullmatch(currency):
        raise HardwareError(f"{where}: quote currency must be like EUR")
    # a datetime is a date to isinstance, and does not subtract from one
    if type(date) is not datetime.date:
        raise HardwareError(f"{where}: quote date must be a TOML date (2026-10-31)")
    if not table.get("buy") and not table.get("lcsc"):
        raise HardwareError(
            f"{where}: a quote prices this table's own buy or lcsc, and it has neither"
        )
    return Quote(float(price), currency, date)
