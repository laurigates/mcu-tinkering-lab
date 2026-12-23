"""Rate judged runs by hand, to calibrate the judge (decided 2026-11-20, #982).

The rating is given before the judge's score is shown, because a number seen
first pulls the rating towards it.
"""

from __future__ import annotations

import json
from collections.abc import Callable
from pathlib import Path
from typing import Any

import yaml

from .judge import CALIBRATION_NEEDED, SCORES, load_calibration

_HEADER = (
    "# Ratings by a person, which calibrate the judge (`just robocar-twin::rate`).\n"
    "# Written by that recipe. A rating counts for its rubric version and judge only.\n"
)


def _show(item: dict[str, Any], directory: Path, say: Callable[[str], None]) -> None:
    say(f"\n{'=' * 72}\n{item['scenario']} | {item['rubric']} v{item['version']}\n")
    say(item["rubric_text"] + "\n")
    for m in item["moments"]:
        frame = f"  frame: {directory / m['frame']}" if m["frame"] else ""
        say(f"At {m['at_ms'] / 1000:g} s{frame}")
        say(f"  decided: {json.dumps(m['calls'])}")
        for line in m["said"] or ["(nothing)"]:
            say(f"  said:    {line}")


def rate(
    evidence_dir: Path,
    calibration_path: Path,
    judge: str,
    *,
    ask: Callable[[str], str] = input,
    say: Callable[[str], None] = print,
) -> int:
    """Go through the unrated items; returns how many ratings the file then holds.

    Each rating is written at once, so stopping half way loses nothing.
    """
    ratings = load_calibration(calibration_path)
    done = {(r["evidence"], r["judge"]) for r in ratings}
    for path in sorted(evidence_dir.glob("*.json")):
        item = json.loads(path.read_text(encoding="utf-8"))
        if (path.stem, judge) in done:
            continue
        _show(item, evidence_dir, say)
        while True:
            answer = ask("Score 1-5, s to skip, q to stop: ").strip().lower()
            if answer in ("s", "q") or answer in {str(s) for s in SCORES}:
                break
        if answer == "q":
            break
        if answer == "s":
            continue
        ratings.append(
            {
                "rubric": item["rubric"],
                "version": item["version"],
                "judge": judge,
                "evidence": path.stem,
                "judge_mean": item["judge_mean"],
                "rating": int(answer),
            }
        )
        calibration_path.write_text(
            _HEADER + yaml.safe_dump(ratings, sort_keys=False), encoding="utf-8"
        )
        say(f"  the judge gave {item['judge_mean']}")
    say(f"\n{len(ratings)} rating(s); {CALIBRATION_NEEDED} calibrate the judge.")
    return len(ratings)
