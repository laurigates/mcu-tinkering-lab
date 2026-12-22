"""Price a plan's parts.csv from JLCPCB (PRD-014 FR-029).

    PYTHONPATH=tools python3 -m teuvo_plan.pricing DIR

Claude writes only what to buy. This step adds class, stock, unit price and
date, from the same two endpoints `kicad.lcsc` asks, at the board quantity
cost.csv states. A row it cannot price says `unpriced`: a listing URL, a number
JLCPCB does not know or does not sell, a missing price, or a failed request.
No total is given while a row is unpriced.
"""

from __future__ import annotations

import argparse
import csv
import sys
from collections.abc import Callable
from datetime import UTC, date, datetime
from pathlib import Path
from typing import Any

from kicad import lcsc
from kicad.errors import KicadError

from . import plan

ADDED = ["class", "stock", "unit_price_usd", "status", "priced_on"]


def price_at(detail: dict[str, Any], quantity: int) -> float | None:
    """The unit price of the tier that holds `quantity`, USD."""
    for tier in detail.get("prices") or []:
        start, end, price = (
            tier.get(k) for k in ("startNumber", "endNumber", "productPrice")
        )
        if not isinstance(start, int) or not isinstance(end, int):
            continue
        if start <= quantity and (end == -1 or quantity <= end):
            number = isinstance(price, int | float) and not isinstance(price, bool)
            return float(price) if number and price > 0 else None
    return None


def price_row(
    row: dict[str, str], boards: int, today: date, opener: lcsc.Opener
) -> dict[str, str]:
    unpriced = row | dict.fromkeys(ADDED, "")
    unpriced |= {"status": "unpriced", "priced_on": today.isoformat()}
    if not row["source"].startswith("C"):
        return unpriced
    try:
        answer = lcsc.fetch(row["source"], opener)
    except KicadError as err:
        print(f"::warning::{err}")
        return unpriced
    if answer["detail"] is None:
        return unpriced
    part = lcsc.part_from(row["source"], answer["detail"], answer["search"])
    # Below JLCPCB's minimum order, the minimum is what gets bought.
    quantity = max(int(row["qty"]) * boards, part.min_qty or 1)
    price = price_at(answer["detail"], quantity)
    if price is None or not part.buyable or part.status != "yes":
        return unpriced
    return unpriced | {
        "class": part.klass,
        "stock": str(part.stock),
        "unit_price_usd": f"{price:.4f}",
        "status": "priced" if part.stock >= quantity else "short",
    }


def price_plan(
    directory: Path,
    *,
    opener: lcsc.Opener = lcsc._open,
    today: Callable[[], date] = lambda: datetime.now(UTC).date(),
) -> str:
    """Rewrite parts.csv with the added columns, and describe the result."""
    boards = plan.boards(directory)
    rows = [price_row(r, boards, today(), opener) for r in plan.parts(directory)]
    with (directory / "parts.csv").open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, plan.PARTS_HEADER + ADDED, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    unpriced = sum(r["status"] == "unpriced" for r in rows)
    if unpriced:
        return f"{unpriced} of {len(rows)} parts are unpriced, so there is no total."
    total = sum(float(r["unit_price_usd"]) * int(r["qty"]) * boards for r in rows)
    short = sum(r["status"] == "short" for r in rows)
    note = f" {short} of them short of stock." if short else ""
    return (
        f"{len(rows)} parts priced for {boards} boards: ${total:.2f} before"
        f" minimum orders, fees, shipping and tax.{note}"
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="price a plan's parts.csv")
    parser.add_argument("dir", type=Path)
    args = parser.parse_args(argv)
    try:
        print(price_plan(args.dir))
    except plan.PlanError as err:
        print(f"::error::{err}")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
