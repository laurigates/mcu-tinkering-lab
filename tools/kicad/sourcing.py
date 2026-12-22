"""Where each part on a carrier comes from (.claude/rules/part-sourcing.md).

    PYTHONPATH=tools python3 -m kicad.sourcing [project ...] [--allow-none]

Every part in a carrier's BOM needs a route onto the board:

- JLCPCB places it: an LCSC number (`lcsc`), on the hardware.toml instance or
  its registry entry, as the schematic already carries it;
- it is bought or owned for hand assembly: `buy`, in the same two places, an
  AliExpress listing (`aliexpress:<id>`), loose LCSC parts (`lcsc:C<n>`) or
  stock on hand (`owned:<what>`), per `hardware.model.BUY`.

The two are separate facts: an LCSC number says JLCPCB can place the part, not
that anyone sells it loose. A part with neither fails. A part with only an
LCSC number is listed, because a board that is hand-assembled must leave it on
the PCBA BOM or order it from LCSC. A part outside the BOM (mounting holes,
fiducials) needs nothing. For a socketed module, `buy` names what is soldered to
the board, the headers, not the module fitted later.

A source may carry a `quote` (`hardware.quote`: price, currency, date). One
older than QUOTE_MAX_AGE_DAYS is a warning, not a failure: time alone must not
turn CI red on a tree nobody changed (#902).
"""

from __future__ import annotations

import argparse
import datetime
import sys
from dataclasses import dataclass
from pathlib import Path

from hardware import CARRIER, HardwareError, join
from hardware.quote import Quote

from . import netlist, paths, registry
from .errors import KicadError
from .paths import REPO_ROOT

# The one place to change how long a price is trusted.
QUOTE_MAX_AGE_DAYS = 90


@dataclass(frozen=True)
class Row:
    ref: str
    value: str
    in_bom: bool
    lcsc: str  # "" when JLCPCB cannot place it
    buy: str  # "" when no hand-assembly source is recorded
    quote: Quote | None = None
    quoted: str = ""  # the source `quote` prices


@dataclass(frozen=True)
class Report:
    unsourced: tuple[Row, ...]  # in the BOM with neither route: fails
    jlc_only: tuple[Row, ...]  # JLCPCB must place these on a hand-built board


def classify(rows: list[Row]) -> Report:
    bom = [r for r in rows if r.in_bom]
    return Report(
        unsourced=tuple(r for r in bom if not r.lcsc and not r.buy),
        jlc_only=tuple(r for r in bom if r.lcsc and not r.buy),
    )


def stale_quotes(
    rows: list[Row], today: datetime.date, max_age: int = QUOTE_MAX_AGE_DAYS
) -> list[str]:
    """A line per BOM part whose quote is more than `max_age` days old."""
    out = []
    for r in rows:
        if not r.in_bom or r.quote is None:
            continue
        age = (today - r.quote.date).days
        if age > max_age:
            out.append(
                f"{r.ref}  {r.value}  {r.quoted}: {r.quote.price:g} "
                f"{r.quote.currency} quoted {r.quote.date}, {age} days ago"
            )
    return out


def rows(project: Path, repo_root: Path = REPO_ROOT) -> list[Row]:
    """One row per carrier component, `buy` from the instance, else its entry.

    The quote comes from the instance if it names a source of its own, so an
    entry's price is never shown for another part's source.
    """
    try:
        model = join(netlist.side_and_join(project)[1], repo_root, view=CARRIER)
    except HardwareError as e:
        raise KicadError(str(e)) from None
    out = []
    for c in netlist.build(project, repo_root).comps:
        instance = model.parts.get(c.part_key)
        entry = registry.load(c.registry, repo_root)
        buy = (instance.buy if instance else "") or entry.buy
        priced = instance if instance and (instance.buy or instance.lcsc) else entry
        out.append(
            Row(
                c.ref,
                c.value,
                c.in_bom,
                c.lcsc,
                buy,
                priced.quote,
                priced.buy or priced.lcsc,
            )
        )
    return out


def render(report: Report) -> str:
    lines = []
    for title, group in (
        ("no source (needs lcsc or buy)", report.unsourced),
        ("JLCPCB must place these on a hand-built board", report.jlc_only),
    ):
        lines.append(f"  {title}: {len(group)}")
        lines.extend(f"    {r.ref}  {r.value}  {r.lcsc}".rstrip() for r in group)
    return "\n".join(lines)


def main(argv: list[str] | None = None, repo_root: Path = REPO_ROOT) -> int:
    parser = argparse.ArgumentParser(
        prog="kicad.sourcing", description=__doc__.split("\n")[0]
    )
    paths.add_project_args(parser)
    args = parser.parse_args(argv)
    failed = False
    try:
        for project in paths.select_projects(args.projects, args.allow_none, repo_root):
            found = rows(project, repo_root)
            report = classify(found)
            print(f"{project}:")
            print(render(report))
            for line in stale_quotes(found, datetime.date.today()):
                print(f"  WARN: quote older than {QUOTE_MAX_AGE_DAYS} days: {line}")
            failed = failed or bool(report.unsourced)
    except KicadError as e:
        print(f"FAIL: {e}")
        return 1
    if failed:
        print("FAIL: a part has no source; add `buy` or `lcsc` (part-sourcing.md)")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
