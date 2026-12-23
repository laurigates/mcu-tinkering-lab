"""The fixed steps around Claude in teuvo-plan.yml (PRD-014 FR-028, FR-029).

    python3 -I plan.py prepare            # inputs from CODE, CATEGORY, SUMMARY
    python3 -I plan.py collect --base SHA --dir DIR --out OUT
    python3 -I plan.py check DIR

`prepare` validates the dispatch inputs and makes the plan's directory, named
by us and not by Claude, holding the approved request. `collect` runs after
Claude: it fails if anything in the tree changed outside that directory, then
copies out what is staged inside it. `check` holds the plan to its format. The
publishing job runs it again on the downloaded files, in a fresh checkout.

Standard library only, and one file: the workflow reads it from the commit it
runs at (`git show "$SHA:tools/teuvo_plan/plan.py"`), so an edit Claude made to
the working copy never runs. pricing.py is the step that talks to JLCPCB.
"""

from __future__ import annotations

import argparse
import csv
import io
import os
import re
import subprocess
import sys
import unicodedata
import xml.etree.ElementTree as ET
from pathlib import Path, PurePosixPath

UPGRADES = PurePosixPath("packages/robotics/robocar/upgrades")
# The concierge's Category enum (concierge/src/teuvo_concierge/domain.py).
CATEGORIES = ("software", "sensor", "motion", "light", "sound", "body", "other")
CODE = re.compile(r"[0-9A-HJKMNP-TV-Z]{4}")  # Crockford base32
MAX_SUMMARY = 1000
REQUEST = "REQUEST.txt"
REQUIRED = ("README.md", "parts.csv", "cost.csv", REQUEST)
MAX_FILE = 256 * 1024
MAX_FILES = 20

SECTIONS = (
    "Request",
    "What changes",
    "Pins and channels",
    "Power budget",
    "Gates",
    "Lead time",
    "Lauri's checklist",
    "Open questions",
)
PARTS_HEADER = ["ref", "qty", "source", "description"]
COST_HEADER = ["item", "quantity", "amount", "currency", "label", "source", "date"]
_LCSC = re.compile(r"C[0-9]{1,12}")
_URL = re.compile(r"https://[^\s\"<>]+")
# What a block diagram needs. A browser runs scripts in an SVG opened from disk.
SVG_ELEMENTS = frozenset(
    [
        "svg",
        "g",
        "defs",
        "title",
        "desc",
        "style",
        "symbol",
        "use",
        "marker",
        "path",
        "rect",
        "circle",
        "ellipse",
        "line",
        "polyline",
        "polygon",
        "text",
        "tspan",
        "linearGradient",
        "radialGradient",
        "stop",
    ]
)


class PlanError(Exception):
    pass


def slug(summary: str, category: str) -> str:
    """Up to four plain words of the request, for the directory's name."""
    folded = unicodedata.normalize("NFKD", summary).encode("ascii", "ignore").decode()
    words = re.findall(r"[a-z0-9]+", folded.lower())[:4]
    return "-".join(words)[:32].strip("-") or category


def plan_dir(code: str, category: str, summary: str) -> PurePosixPath:
    if not CODE.fullmatch(code):
        raise PlanError("code is not a 4-character order code")
    if category not in CATEGORIES:
        raise PlanError("unknown category")
    if not summary.strip() or not summary.isprintable() or len(summary) > MAX_SUMMARY:
        raise PlanError(f"summary must be one line of 1 to {MAX_SUMMARY} characters")
    return UPGRADES / f"{code}-{slug(summary, category)}"


def prepare(code: str, category: str, summary: str, root: Path) -> PurePosixPath:
    """Make the plan's directory with the request in it, as untrusted data."""
    directory = plan_dir(code, category, summary)
    if list((root / UPGRADES).glob(f"{code}-*")):
        raise PlanError(f"a plan for {code} is already on this branch")
    (root / directory).mkdir(parents=True)
    (root / directory / REQUEST).write_text(
        request_text(code, category, summary), encoding="utf-8"
    )
    return directory


def request_text(code: str, category: str, summary: str) -> str:
    return f"order: {code}\ncategory: {category}\nrequest: {summary}\n"


def _git(root: Path, *args: str) -> bytes:
    # check=True: a failing git must not read as "nothing changed".
    return subprocess.run(
        ["git", "-C", str(root), *args], check=True, stdout=subprocess.PIPE
    ).stdout


def collect(root: Path, base: str, directory: PurePosixPath, out: Path) -> list[str]:
    """Stage everything, refuse any path outside the plan, copy the plan out.

    The diff is against the commit the run started from, so it also shows what
    was committed or staged on the way. Files are read from the index, so an
    ignored file or a symlink's target cannot ride along.
    """
    _git(root, "add", "-A")
    # --no-renames: a file moved into the plan would hide where it came from.
    raw = _git(root, "diff", "--cached", "--name-only", "--no-renames", "-z", base)
    changed = [p.decode("utf-8", "surrogateescape") for p in raw.split(b"\0") if p]
    prefix = f"{directory}/"
    outside = [p for p in changed if not p.startswith(prefix)]
    if outside:
        shown = ", ".join(ascii(p) for p in outside[:10])
        raise PlanError(f"changed outside {directory}: {shown}")
    if not changed:
        raise PlanError("the run wrote nothing")
    blobs = {}
    for entry in _git(root, "ls-files", "--stage", "-z", prefix).split(b"\0"):
        if not entry:
            continue
        meta, _, raw_path = entry.partition(b"\t")
        mode, blob, _stage = meta.decode().split()
        path = raw_path.decode("utf-8", "surrogateescape")
        if mode != "100644":
            raise PlanError(f"{path!a} is not a plain file (mode {mode})")
        blobs[path.removeprefix(prefix)] = blob
    # Only now, so a refused plan leaves nothing behind.
    for name, blob in blobs.items():
        target = out / name
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(_git(root, "cat-file", "blob", blob))
    return changed


def _text(path: Path) -> str:
    if path.stat().st_size > MAX_FILE:
        raise PlanError(f"{path.name} is over {MAX_FILE // 1024} KB")
    try:
        return path.read_text(encoding="utf-8")
    except UnicodeDecodeError:
        raise PlanError(f"{path.name} is not UTF-8 text") from None


def read_table(path: Path, header: list[str]) -> list[dict[str, str]]:
    """The rows of a CSV with exactly this header and no formula in a cell."""
    reader = csv.reader(io.StringIO(_text(path)), strict=True)
    try:
        lines = [line for line in reader if line]
    except csv.Error as err:
        raise PlanError(f"{path.name}: {err}") from None
    if not lines or lines[0] != header:
        raise PlanError(f"{path.name}: the header must be {','.join(header)}")
    rows = []
    for number, line in enumerate(lines[1:], 2):
        if len(line) != len(header):
            raise PlanError(f"{path.name} row {number}: {len(line)} cells")
        # A spreadsheet runs such a cell when somebody opens the file.
        if any(
            cell.lstrip()[:1] in ("=", "+", "-", "@") for cell in line if cell.strip()
        ):
            raise PlanError(
                f"{path.name} row {number}: a cell starts with =, +, - or @"
            )
        rows.append(dict(zip(header, line, strict=True)))
    return rows


def check_drawing(path: Path) -> None:
    """Shapes and text only: no script, and nothing loaded from elsewhere."""
    text = _text(path)
    # The parser expands entities and drops the stylesheet instruction.
    if re.search(r"<!(DOCTYPE|ENTITY)|<\?xml-stylesheet", text, re.I):
        raise PlanError(f"{path.name}: a drawing has no doctype or stylesheet link")
    try:
        elements = list(ET.fromstring(text).iter())
    except ET.ParseError as err:
        raise PlanError(f"{path.name} is not valid SVG: {err}") from None
    for element in elements:
        tag = element.tag.rpartition("}")[2]
        if tag not in SVG_ELEMENTS:
            raise PlanError(f"{path.name}: <{tag!a}> is not allowed in a drawing")
        styles = ["".join(element.itertext())] if tag == "style" else []
        for name, value in element.attrib.items():
            local = name.rpartition("}")[2].lower()
            if local.startswith("on") or (
                local in ("href", "src") and not value.startswith("#")
            ):
                raise PlanError(f"{path.name}: {local!a} is not allowed in a drawing")
            styles.append(value)
        # A backslash can spell url( another way in CSS.
        if any(re.search(r"url\((?!#)|@import|\\", s, re.I) for s in styles):
            raise PlanError(f"{path.name}: a style loads something from elsewhere")


def _whole(value: str) -> int | None:
    return int(value) if re.fullmatch(r"[1-9][0-9]{0,5}", value) else None


def parts(directory: Path) -> list[dict[str, str]]:
    rows = read_table(directory / "parts.csv", PARTS_HEADER)
    for number, row in enumerate(rows, 2):
        if _whole(row["qty"]) is None:
            raise PlanError(f"parts.csv row {number}: qty is not a whole number")
        source = row["source"]
        if not (_LCSC.fullmatch(source) or _URL.fullmatch(source)):
            raise PlanError(
                f"parts.csv row {number}: source is no LCSC number or https URL"
            )
    return rows


def boards(directory: Path) -> int:
    """The board quantity: the `boards` row every cost.csv has once."""
    rows = read_table(directory / "cost.csv", COST_HEADER)
    found = [_whole(r["quantity"]) for r in rows if r["item"] == "boards"]
    if len(found) != 1 or found[0] is None:
        raise PlanError("cost.csv: needs one `boards` row with a whole quantity")
    for number, row in enumerate(rows, 2):
        if row["item"] == "boards":
            continue
        if not re.fullmatch(r"[0-9]+(\.[0-9]{1,4})?", row["amount"]):
            raise PlanError(f"cost.csv row {number}: amount is not a number")
        if row["label"] not in ("estimate", "quote"):
            raise PlanError(f"cost.csv row {number}: label is not estimate or quote")
        if not row["source"] or not re.fullmatch(r"\d{4}-\d\d-\d\d", row["date"]):
            raise PlanError(f"cost.csv row {number}: needs a source and a date")
    return found[0]


def check(directory: Path, request: str | None = None) -> None:
    """Hold a plan to its format (upgrades/README.md)."""
    names = []
    for path in sorted(directory.rglob("*")):
        if path.is_symlink() or not (path.is_dir() or path.is_file()):
            raise PlanError(f"{path.name!a} is not a plain file")
        if path.is_file():
            names.append(path.relative_to(directory).as_posix())
    if len(names) > MAX_FILES:
        raise PlanError(f"more than {MAX_FILES} files")
    if missing := [n for n in REQUIRED if n not in names]:
        raise PlanError(f"missing {', '.join(missing)}")
    for name in names:
        drawing = re.fullmatch(r"renders/[a-z0-9_-]+\.svg", name)
        if name not in REQUIRED and not drawing:
            raise PlanError(f"{name!a} does not belong in a plan")
        _text(directory / name)
        if drawing:
            check_drawing(directory / name)
    if request is not None and _text(directory / REQUEST) != request:
        raise PlanError(f"{REQUEST} is not the approved request")
    headings = re.findall(r"^## (.+?)\s*$", _text(directory / "README.md"), re.M)
    if headings != list(SECTIONS):
        raise PlanError(f"README.md: the sections must be {', '.join(SECTIONS)}")
    parts(directory)
    boards(directory)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="fixed steps of teuvo-plan.yml")
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("prepare")
    collecting = sub.add_parser("collect")
    collecting.add_argument("--base", required=True)
    collecting.add_argument("--dir", required=True, type=PurePosixPath)
    collecting.add_argument("--out", required=True, type=Path)
    checking = sub.add_parser("check")
    checking.add_argument("dir", type=Path)
    args = parser.parse_args(argv)
    env = os.environ
    inputs = [env.get(name, "") for name in ("CODE", "CATEGORY", "SUMMARY")]
    try:
        if args.command == "prepare":
            directory = prepare(*inputs, Path.cwd())
            print(f"dir={directory}\nname={directory.name}")
        elif args.command == "collect":
            for path in collect(Path.cwd(), args.base, args.dir, args.out):
                print(path)
        else:
            plan_dir(*inputs)
            check(args.dir, request_text(*inputs))
    except PlanError as err:
        print(f"::error::{err}")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
