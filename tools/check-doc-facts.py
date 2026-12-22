#!/usr/bin/env python3
"""Assert that hand-written docs still agree with the firmware they describe.

Two CI guards already keep the GENERATED documentation honest: build-guide-check
recompiles `docs/build-guide.pdf` from its `.typ` plus `docs/auto/pin_defs.typ`
(regenerated from `main/pin_config.h`), and schematics-check re-renders every
SVG from its circuit source. Both diff the result. Both work.

Neither looks at a sentence a human typed. In 2026-08 all three artifacts were
byte-identical to their generators while the prose around them said the camera
was an OV2640 (it reports PID 0x3660), that WiFi provisioning used Bluetooth
(it is Improv Serial over USB), that the planner ran at ~1 Hz (15 s, and dormant
by default since ADR-022), and that TCA9548A ch2 was reserved (MCP23017, per the
same file's own prose). The OV2640 correction had landed in camera_pins.h in
#446; four prose copies never got it.

So this script covers the other side of that boundary, with two checks:

  INVENTORY   every GPIO in main/pin_config.h is mentioned in WIRING.md, and
              every named TCA9548A channel names its device there. Catches
              OMISSIONS -- a pin nobody documented -- which no diff-based guard
              can, because the drift is a thing that is not there. The onboard
              PDM microphone went undocumented this way for two releases.

  FACTS       "the docs must not claim X while the source plainly does Y". Each
              claim is CONDITIONAL on its source, so it fires only where the
              contradiction is real: the BLE claim is silent in a project that
              genuinely uses BLE, and speaks only where the firmware is running
              Improv Serial.

FACTS is a ratchet, not a proof: it knows only the claims somebody declared.
They are declared in the frontmatter of `.claude/rules/*.md` (#488), because
the OV3660 discovery produced `camera-sensor-identity.md` and touched no doc:

    wrong-claims:
      - patterns: ['OV2640']                      # regexes, per line of a doc
        source: 'main/*.[ch]'                     # glob inside a project
        source-matches: 'OV3660_PID|0x3660'       # regex, comments stripped
        why: the board reports PID 0x3660

Every rule carries the key, and `wrong-claims: []` says no builder-facing doc
could state what the rule corrects. A rule without the key fails, so writing a
rule forces the question. Rules synced from laurigates/.github are exempt: the
next sync would overwrite the key. A `source` that no project matches fails
too, since a renamed symbol would otherwise switch its check off in silence.

Run:  uv run --no-project --with pyyaml==6.0.3 python tools/check-doc-facts.py [--verbose]
Exit: 0 clean, 1 on any contradiction, undocumented pin or bad `wrong-claims`.
"""

from __future__ import annotations

import argparse
import re
import sys
from dataclasses import dataclass
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parent.parent

# Docs written for somebody BUILDING the hardware. CLAUDE.md is deliberately
# excluded: it contrasts OV2640 against OV3660 at length on purpose, and an
# allowlist long enough to permit that would permit the original bug too.
DOC_GLOBS = ("README.md", "WIRING.md", "docs/build-guide.typ")


RULES_DIR = ".claude/rules"
CLAIM_KEYS = {"patterns", "source", "source-matches", "why"}


@dataclass(frozen=True)
class FactRule:
    name: str  # the rule file's stem
    # Claim shapes that are wrong where the source matches. Keep them specific:
    # a broad `BLE|Bluetooth` would flag robocar's README, which says "not the
    # BLE variant" precisely to stop this confusion. A check that cries wolf
    # gets disabled, and then it protects nothing.
    patterns: tuple[str, ...]
    # The claim applies only where this matches the project's firmware, so a
    # project that legitimately does the other thing is never flagged.
    source: str
    source_matches: str
    why: str


@dataclass
class Finding:
    project: str
    code: str
    detail: str


def _read(path: Path) -> str:
    try:
        return path.read_text(encoding="utf-8")
    except (OSError, UnicodeDecodeError):
        return ""


def _strip_comments(text: str) -> str:
    """Drop // and /* */ so a rationale in a comment is not read as a claim."""
    text = re.sub(r"/\*.*?\*/", " ", text, flags=re.S)
    return re.sub(r"//[^\n]*", " ", text)


def _frontmatter(text: str) -> dict:
    """A rule's YAML frontmatter; empty when it has none."""
    match = re.match(r"---\n(.*?)^---$", text, re.S | re.M)
    data = yaml.safe_load(match.group(1)) if match else None
    return data if isinstance(data, dict) else {}


def _parse_claim(name: str, entry: object) -> FactRule:
    """Raises ValueError on an entry the check could not apply."""
    if not isinstance(entry, dict) or set(entry) != CLAIM_KEYS:
        raise ValueError(f"a claim has exactly the keys {sorted(CLAIM_KEYS)}")
    patterns = entry["patterns"]
    if not isinstance(patterns, list) or not patterns:
        raise ValueError("patterns is a non-empty list of regexes")
    texts = [*patterns, entry["source"], entry["source-matches"], entry["why"]]
    if not all(isinstance(t, str) and t.strip() for t in texts):
        raise ValueError("every value is a non-empty string")
    for regex in (*patterns, entry["source-matches"]):
        try:
            re.compile(regex)
        except re.error as err:
            raise ValueError(f"{regex!r} is not a regex: {err}") from err
    return FactRule(
        name, tuple(patterns), entry["source"], entry["source-matches"], entry["why"]
    )


def load_fact_rules(root: Path) -> tuple[list[FactRule], list[Finding]]:
    """The claims every rule declares, and the rules that declare them badly."""
    rules: list[FactRule] = []
    findings: list[Finding] = []
    for path in sorted((root / RULES_DIR).glob("*.md")):
        rel = path.relative_to(root).as_posix()
        # rulesync writes this twin beside each rule it syncs.
        twin = root / ".github" / "instructions" / f"{path.stem}.instructions.md"
        if twin.is_file():
            continue
        try:
            meta = _frontmatter(_read(path))
            if "wrong-claims" not in meta:
                findings.append(
                    Finding(
                        rel, "MISSING_WRONG_CLAIMS", "no wrong-claims: in frontmatter"
                    )
                )
                continue
            entries = meta["wrong-claims"] or []
            if not isinstance(entries, list):
                raise ValueError("wrong-claims is a list")
            rules += [_parse_claim(path.stem, entry) for entry in entries]
        except (ValueError, yaml.YAMLError) as err:
            detail = " ".join(str(err).split())
            findings.append(Finding(rel, "BAD_WRONG_CLAIMS", detail))
    return rules, findings


def discover(root: Path) -> list[Path]:
    """Projects carrying both a pin header and a wiring doc."""
    return sorted(
        p.parent.parent
        for p in root.glob("packages/*/*/main/pin_config.h")
        if (p.parent.parent / "WIRING.md").is_file()
    )


def documented_projects(root: Path) -> list[Path]:
    """Every project directory with a doc FACTS reads, nested ones included."""
    return sorted(
        d
        for depth in ("packages/*/*", "packages/*/*/*")
        for d in root.glob(depth)
        if any((d / doc).is_file() for doc in DOC_GLOBS)
    )


def check_inventory(root: Path, proj: Path) -> list[Finding]:
    name = proj.relative_to(root).as_posix()
    wiring = _read(proj / "WIRING.md")
    header = _read(proj / "main" / "pin_config.h")
    findings: list[Finding] = []

    for macro, num in re.findall(r"^\s*#define\s+(\w+)\s+GPIO_NUM_(\d+)", header, re.M):
        # A builder looks up the number, so that is what must be present.
        # \b keeps GPIO4 from being satisfied by GPIO41.
        if not re.search(rf"GPIO_?(?:NUM_)?{num}\b", wiring):
            findings.append(
                Finding(
                    name, "UNDOCUMENTED_PIN", f"{macro} = GPIO{num} is in no WIRING.md"
                )
            )

    for dev, ch in re.findall(
        r"^\s*#define\s+I2C_BUS_CHANNEL_(\w+)\s+(\d+)", header, re.M
    ):
        if not re.search(rf"\b{re.escape(dev)}\b", wiring, re.I):
            findings.append(
                Finding(
                    name,
                    "UNDOCUMENTED_CHANNEL",
                    f"TCA9548A ch{ch} carries {dev}, which WIRING.md never names",
                )
            )
    return findings


def claims(rule: FactRule, line: str) -> bool:
    return any(re.search(pattern, line) for pattern in rule.patterns)


def applies(rule: FactRule, proj: Path) -> bool:
    return any(
        re.search(rule.source_matches, _strip_comments(_read(f)))
        for f in sorted(proj.glob(rule.source))
    )


def check_facts(root: Path, rules: list[FactRule]) -> list[Finding]:
    findings: list[Finding] = []
    projects = documented_projects(root)
    for rule in rules:
        matched = [proj for proj in projects if applies(rule, proj)]
        if not matched:
            findings.append(
                Finding(
                    f"{RULES_DIR}/{rule.name}.md",
                    "STALE_SOURCE",
                    f"{rule.source_matches!r} matches no project's {rule.source}",
                )
            )
        for proj in matched:
            for doc in DOC_GLOBS:
                for line_no, line in enumerate(_read(proj / doc).splitlines(), 1):
                    if claims(rule, line):
                        findings.append(
                            Finding(
                                proj.relative_to(root).as_posix(),
                                rule.name,
                                f"{doc}:{line_no}: {line.strip()[:90]}",
                            )
                        )
    return findings


def check(root: Path) -> list[Finding]:
    rules, findings = load_fact_rules(root)
    for proj in discover(root):
        findings += check_inventory(root, proj)
    return findings + check_facts(root, rules)


HELP = {
    "UNDOCUMENTED": (
        "UNDOCUMENTED_*: main/pin_config.h is the source of truth and "
        "WIRING.md mirrors it for humans.\nAdd the pin or channel there "
        "-- an on-module part still gets a row saying nothing is wired."
    ),
    "MISSING_WRONG_CLAIMS": (
        "MISSING_WRONG_CLAIMS: could a README, WIRING.md or build guide state the "
        "thing this rule says is wrong?\nIf so, grep for it, fix it, and declare the "
        "claim under wrong-claims: (format in this script's docstring).\nIf not, "
        "add `wrong-claims: []`."
    ),
    "STALE_SOURCE": (
        "STALE_SOURCE: the firmware no longer contains what the rule's claim is "
        "checked against.\nPoint source / source-matches at the new code, or drop "
        "the claim."
    ),
}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--verbose", action="store_true")
    args = ap.parse_args()

    rules, _ = load_fact_rules(REPO_ROOT)
    findings = check(REPO_ROOT)

    print(f"PIN_PROJECTS={len(discover(REPO_ROOT))}")
    print(f"WRONG_CLAIMS={len(rules)}")
    if args.verbose:
        for rule in rules:
            for proj in documented_projects(REPO_ROOT):
                if applies(rule, proj):
                    print(f"  {rule.name}: {proj.relative_to(REPO_ROOT).as_posix()}")

    if findings:
        print("=== FINDINGS ===")
        for f in findings:
            print(f"  {f.project}: {f.code}: {f.detail}")
        print(f"FINDINGS={len(findings)}")
        print("STATUS=FAIL")
        print()
        for rule in rules:
            if any(f.code == rule.name for f in findings):
                print(f"{rule.name}: {rule.why} ({RULES_DIR}/{rule.name}.md)")
        for prefix, text in HELP.items():
            if any(f.code.startswith(prefix) for f in findings):
                print(text)
        return 1

    print("FINDINGS=0")
    print("STATUS=OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
