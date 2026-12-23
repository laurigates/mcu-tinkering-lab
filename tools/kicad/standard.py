"""The carrier design standard's checks (docs/reference/carrier-standard.md, #970).

    PYTHONPATH=tools python3 -m kicad.standard [project ...] [--allow-none]

Two of the standard's rules can be read from the netlist, KiCad-free:

- **test-header**: on a supply test header (a `testpoint-*` registry entry) no
  two supply pins are neighbours, so a slipping meter probe shorts a rail to
  ground and never to another rail (#969);
- **unused-pin**: every MCU pad with a GPIO is on a net or is listed here as
  deliberately unused, so a spare pin is a decision and not an oversight. Each
  MCU copy of a carrier with spare heads is checked.

`carrier-standard.toml`, beside this file, holds the exceptions:

    [[exceptions]]
    check   = "test-header"             # or "unused-pin"
    project = "packages/robotics/robocar"
    at      = ["J11"]                   # header refs, or MCU pad names
    reason  = "..."

A finding with no exception fails, and so does an exception that excuses
nothing: whoever fixes the board removes its entry. An "unused-pin" entry
covers that pad on every MCU copy of the project.
"""

from __future__ import annotations

import argparse
import itertools
import math
import re
import sys
import tomllib
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from hardware import CARRIER, MCU, HardwareError, join

from . import footprints, library, netlist, paths, registry, symbols
from .errors import KicadError
from .paths import REPO_ROOT

EXCEPTIONS = Path(__file__).resolve().parent / "carrier-standard.toml"
STANDARD = "docs/reference/carrier-standard.md"
TEST_HEADER, UNUSED_PIN = "test-header", "unused-pin"
CHECKS = (TEST_HEADER, UNUSED_PIN)
KEYS = {"check", "project", "at", "reason"}
TEST_HEADER_PREFIX = "testpoint-"
# A registry pin name that carries a supply: 3V3, 5V, +12V, VBAT, VCC, VBUS.
SUPPLY = re.compile(r"\+?\d+V\d*|V(BAT|BUS|CC|DD|IN|SYS|MOT)\w*")


@dataclass(frozen=True)
class Finding:
    check: str
    at: str  # what an exception names: a header ref, or an MCU pad
    text: str


@dataclass(frozen=True)
class Allowance:
    check: str
    project: str  # repo-relative
    at: tuple[str, ...]
    reason: str


def adjacent_supplies(
    pins: dict[str, tuple[str, ...]], pads: dict[str, tuple[float, float]]
) -> list[tuple[str, str]]:
    """Pairs of different supply names on neighbouring pads of one header.

    `pins` is name -> pad numbers and `pads` number -> centre. Neighbours are
    the pads one pitch apart, the pitch being the header's closest pair.
    """
    if len(pads) < 2:
        return []
    names = {n: name for name, numbers in pins.items() for n in numbers}
    pairs = [
        (math.dist(pads[a], pads[b]), a, b) for a, b in itertools.combinations(pads, 2)
    ]
    pitch = min(d for d, _, _ in pairs)
    return [
        (names[a], names[b])
        for d, a, b in pairs
        if d <= pitch * 1.05
        and names[a] != names[b]
        and SUPPLY.fullmatch(names[a])
        and SUPPLY.fullmatch(names[b])
    ]


def test_header_findings(
    nl: netlist.Netlist, repo_root: Path, vendored: Path
) -> list[Finding]:
    out = []
    for c in nl.comps:
        if not c.registry.startswith(TEST_HEADER_PREFIX):
            continue
        spec = registry.load(c.registry, repo_root)
        pads, _ = footprints.thru_hole_pads(
            library.footprint_file(c.footprint, vendored=vendored)
        )
        for a, b in adjacent_supplies(spec.pins, pads):
            out.append(
                Finding(
                    TEST_HEADER,
                    c.ref,
                    f"{c.ref} ({c.registry}): {a} is next to {b}; put GND between "
                    "them (testpoint-power-1x5)",
                )
            )
    return out


def unused_pin_findings(
    project: Path, nl: netlist.Netlist, repo_root: Path, vendored: Path
) -> list[Finding]:
    """Each MCU copy's GPIO pads that are on no net."""
    copies = [c for c in nl.comps if c.part_key.split(".")[0] == MCU]
    if not copies:
        return []  # the main board of a carrier split at its head cable
    try:
        model = join(netlist.side_and_join(project)[1], repo_root, view=CARRIER)
    except HardwareError as e:
        raise KicadError(str(e)) from None
    out = []
    for c in copies:
        spec = registry.load(c.registry, repo_root)
        sym_pins = symbols.pins(symbols.load(c.lib_id, vendored=vendored))
        numbers = registry.pin_map(spec, model.board, sym_pins)
        open_pins = {pin for ref, pin in nl.no_connect if ref == c.ref}
        for pad in model.board.pins:
            if pad.gpio is None or not open_pins.intersection(
                numbers.get(pad.name, ())
            ):
                continue
            out.append(
                Finding(
                    UNUSED_PIN,
                    pad.name,
                    f"{c.ref} pad {pad.name} (GPIO{pad.gpio}) is on no net: break it "
                    "out through a series resistor, or list it as unused",
                )
            )
    return out


def load_exceptions(path: Path = EXCEPTIONS) -> list[Allowance]:
    try:
        data = tomllib.loads(path.read_text(encoding="utf-8"))
    except (OSError, tomllib.TOMLDecodeError) as e:
        raise KicadError(f"{path}: {e}") from None
    entries: Any = data.get("exceptions", [])
    if set(data) - {"exceptions"} or not isinstance(entries, list):
        raise KicadError(f"{path}: only [[exceptions]] entries are allowed")
    out = []
    for i, e in enumerate(entries, 1):
        where = f"{path}: exception {i}"
        if not isinstance(e, dict) or set(e) != KEYS:
            raise KicadError(f"{where}: needs exactly the keys {sorted(KEYS)}")
        if e["check"] not in CHECKS:
            raise KicadError(f"{where}: check must be one of {list(CHECKS)}")
        at = e["at"]
        if (
            not isinstance(at, list)
            or not at
            or not all(isinstance(a, str) for a in at)
        ):
            raise KicadError(f"{where}: at must be a non-empty list of names")
        for key in ("project", "reason"):
            if not isinstance(e[key], str) or not e[key].strip():
                raise KicadError(f"{where}: {key} must be a non-empty string")
        out.append(Allowance(e["check"], e["project"], tuple(at), e["reason"]))
    return out


def judge(
    project: str, findings: list[Finding], allowed: list[Allowance]
) -> tuple[list[str], list[str]]:
    """(errors, excused lines) for one repo-relative project."""
    reasons = {
        (a.check, name): a.reason
        for a in allowed
        if a.project == project
        for name in a.at
    }
    found = {(f.check, f.at) for f in findings}
    errors = [
        f"[{f.check}] {f.text}" for f in findings if (f.check, f.at) not in reasons
    ]
    errors += [
        f"[{check}] the exception for {name} excuses nothing now; remove it from "
        f"{EXCEPTIONS.name}"
        for check, name in reasons
        if (check, name) not in found
    ]
    excused = [
        f"[{f.check}] {f.text} (excused: {reasons[f.check, f.at]})"
        for f in findings
        if (f.check, f.at) in reasons
    ]
    return errors, excused


def findings(project: Path, repo_root: Path = REPO_ROOT) -> list[Finding]:
    vendored = repo_root / library.VENDORED.relative_to(REPO_ROOT)
    nl = netlist.build(project, repo_root, vendored)
    return [
        *test_header_findings(nl, repo_root, vendored),
        *unused_pin_findings(project, nl, repo_root, vendored),
    ]


def main(argv: list[str] | None = None, repo_root: Path = REPO_ROOT) -> int:
    parser = argparse.ArgumentParser(
        prog="kicad.standard", description=__doc__.split("\n")[0]
    )
    paths.add_project_args(parser)
    args = parser.parse_args(argv)
    failed = False
    try:
        allowed = load_exceptions()
        projects = paths.select_projects(args.projects, args.allow_none, repo_root)
        for project in projects:
            rel = paths._display(project, repo_root)
            errors, excused = judge(rel, findings(project, repo_root), allowed)
            for line in excused:
                print(f"note: {rel}: {line}")
            for line in errors:
                print(f"FAIL: {rel}: {line}")
            failed = failed or bool(errors)
            if not errors:
                print(f"ok: {rel}")
        if projects and not args.projects:
            known = {paths._display(p, repo_root) for p in projects}
            for a in allowed:
                if a.project not in known:
                    print(f"FAIL: {EXCEPTIONS.name}: no carrier project {a.project}")
                    failed = True
    except KicadError as e:
        print(f"FAIL: {e}")
        return 1
    if failed:
        print(f"FAIL: a carrier breaks the design standard ({STANDARD})")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
