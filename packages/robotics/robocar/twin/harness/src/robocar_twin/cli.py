"""Command line: ``python -m robocar_twin run --scenarios ... --out scorecard.json``.

``matrix``, ``diff`` and ``rate`` are the live and judged tiers, run by hand
(README "Live and judged runs"), and ``capture`` turns a serial log into a
scenario. Only ``matrix`` without ``--dry-run`` or
``--offline`` sends anything.
"""

from __future__ import annotations

import argparse
import json
import shlex
import sys
from dataclasses import replace
from pathlib import Path

from .adapters import adapter_for
from .capture import CaptureError, convert, write
from .judge import Judge, RubricError, judge_id
from .matrix import (
    LIVE_TIMEOUT_S,
    MATRIX_VERSION,
    diff,
    estimate,
    live_scenarios,
    run_matrix,
)
from .models import ModelsError, ModelsFile, load_models
from .ports import ModelPortError
from .rate import rate
from .runner import DEFAULT_TIMEOUT_S, TwinError, default_twin_dir
from .scenario import Scenario, ScenarioError, load_scenarios
from .scorecard import build_scorecard
from .spend import SpendGuard


def _parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="robocar_twin", description=__doc__)
    sub = p.add_subparsers(dest="command", required=True)
    run = sub.add_parser(
        "run", help="run scenarios through the twin and write a scorecard"
    )
    run.add_argument(
        "--scenarios", nargs="+", required=True, type=Path, help="scenario files"
    )
    run.add_argument("--out", type=Path, help="scorecard JSON path (default: stdout)")
    run.add_argument(
        "--twin",
        help="twin command (default: $ROBOCAR_TWIN_BIN or <twin dir>/build/robocar-twin)",
    )
    run.add_argument(
        "--timeout", type=float, default=DEFAULT_TIMEOUT_S, help="seconds per run"
    )
    run.add_argument(
        "--traces", type=Path, help="directory to write each trace as JSONL"
    )
    check = sub.add_parser("check", help="validate scenario files without running them")
    check.add_argument("--scenarios", nargs="+", required=True, type=Path)
    twin = default_twin_dir()
    m = sub.add_parser("matrix", help="run the live scenarios against several models")
    m.add_argument("--scenarios", nargs="+", required=True, type=Path)
    m.add_argument("--models", type=Path, default=twin / "models.yaml")
    m.add_argument("--only", help="comma-separated model names (default: all)")
    m.add_argument("--cassettes", type=Path, default=twin / "cassettes")
    m.add_argument(
        "--out",
        type=Path,
        required=True,
        help="directory for matrix.json and evidence/",
    )
    m.add_argument("--max-requests", type=int, help="override limits.max_requests")
    m.add_argument("--max-tokens", type=int, help="override limits.max_tokens")
    m.add_argument("--no-judge", action="store_true")
    m.add_argument("--twin", help="twin command, as for run")
    m.add_argument("--timeout", type=float, default=LIVE_TIMEOUT_S)
    how = m.add_mutually_exclusive_group()
    how.add_argument(
        "--dry-run", action="store_true", help="estimate requests, tokens and cost"
    )
    how.add_argument("--offline", action="store_true", help="cassettes only")
    d = sub.add_parser("diff", help="two matrix scorecards as Markdown")
    d.add_argument("old", type=Path)
    d.add_argument("new", type=Path)
    r = sub.add_parser("rate", help="rate judged runs by hand to calibrate the judge")
    r.add_argument("--evidence", type=Path, required=True)
    r.add_argument("--models", type=Path, default=twin / "models.yaml")
    r.add_argument(
        "--calibration", type=Path, default=twin / "rubrics" / "calibration.yaml"
    )
    c = sub.add_parser("capture", help="turn a serial log of the robot into a scenario")
    c.add_argument("log", type=Path)
    c.add_argument("--id", required=True, help="the scenario's name, in kebab case")
    c.add_argument("--boot", type=int, help="which boot, from 1 (default: the longest)")
    c.add_argument("--twin-dir", type=Path, default=twin, help="where to write it")
    c.add_argument("--force", action="store_true", help="overwrite the scenario")
    return p


def _select(models: ModelsFile, args: argparse.Namespace) -> ModelsFile:
    chosen = models.models
    if args.only:
        names = args.only.split(",")
        if unknown := [n for n in names if n not in chosen]:
            raise ModelsError(f"--only: no model {unknown}; known: {sorted(chosen)}")
        chosen = {n: chosen[n] for n in names}
    return replace(
        models,
        models=chosen,
        max_requests=models.max_requests
        if args.max_requests is None
        else args.max_requests,
        max_tokens=models.max_tokens if args.max_tokens is None else args.max_tokens,
    )


def _print_estimate(est: dict, models: ModelsFile) -> None:
    rows = [
        *est["models"].items(),
        *([("judge", est["judge"])] if est["judge"] else []),
    ]
    for name, r in rows:
        cost = r["cost_usd"]
        price = "cost unknown (no price)" if cost is None else f"about {cost:.2f} USD"
        print(
            f"{name:8} {r['model']:32} {r['requests']:4} requests, about "
            f"{r['tokens']} tokens (never over {r['tokens_max']}), {price}"
        )
    print(
        f"total {est['requests']} of {models.max_requests} requests, about "
        f"{est['tokens']} of {models.max_tokens} tokens"
    )
    if not est["fits"]:
        print("That is over a ceiling, so the run would stop early.")


def _matrix(args: argparse.Namespace, scenarios: list[Scenario]) -> int:
    models = _select(load_models(args.models), args)
    if not live_scenarios(scenarios):
        print("no scenario has a 'live' block", file=sys.stderr)
        return 2
    twin_cmd = shlex.split(args.twin) if args.twin else None
    if args.dry_run:
        est = estimate(
            scenarios,
            models,
            with_judge=not args.no_judge,
            twin_cmd=twin_cmd,
            timeout_s=args.timeout,
        )
        _print_estimate(est, models)
        return 0
    adapters = {}
    if not args.offline:
        # Made before the first request, so a missing key costs nothing.
        adapters = {n: adapter_for(spec) for n, spec in models.models.items()}
    guard = SpendGuard(models.max_requests, models.max_tokens)
    judge = None
    if not args.no_judge:
        judge = Judge(
            models.judge,
            models.judge_repeats,
            args.cassettes / "judge",
            guard,
            offline=args.offline,
        )
    card = run_matrix(
        scenarios,
        models,
        guard,
        args.cassettes,
        adapter=None if args.offline else (lambda spec: adapters[spec.name]),
        judge=judge,
        out_dir=args.out,
        twin_cmd=twin_cmd,
        timeout_s=args.timeout,
        progress=lambda line: print(line, file=sys.stderr),
    )
    args.out.mkdir(parents=True, exist_ok=True)
    path = args.out / "matrix.json"
    path.write_text(json.dumps(card, indent=2) + "\n", encoding="utf-8")
    for name, m in card["models"].items():
        s = m["summary"]
        print(
            f"{name}: {s['passed']}/{s['scenarios']} passed, judge {s['judge_mean']} "
            f"(spread {s['judge_spread']}), p50 {s['latency_ms_p50']} ms, "
            f"{s['input_tokens']}/{s['output_tokens']} tokens, cost {s['cost_usd']} USD"
        )
    spend = card["spend"]
    print(f"sent {spend['requests']} requests, {spend['tokens']} tokens; {path}")
    if spend["refused"]:
        print(f"stopped: {spend['refused']}", file=sys.stderr)
        return 3
    # A model that fails a scenario is a result, not a failed run.
    return 0


def _diff(args: argparse.Namespace) -> int:
    cards = []
    for path in (args.old, args.new):
        try:
            card = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as exc:
            print(f"{path}: {exc}", file=sys.stderr)
            return 2
        if not isinstance(card, dict) or card.get("version") != MATRIX_VERSION:
            print(f"{path}: not a matrix scorecard", file=sys.stderr)
            return 2
        cards.append(card)
    sys.stdout.write(diff(*cards))
    return 0


def _capture(args: argparse.Namespace) -> int:
    # A capture holds raw bytes from a console that drops some.
    text = args.log.read_text(encoding="utf-8", errors="replace")
    result = convert(text, args.id, args.log.name, args.boot)
    print(write(result, args.id, args.twin_dir, args.force))
    for note in result.notes:
        print(f"  {note}")
    return 0


def main(argv: list[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    try:
        if args.command == "diff":
            return _diff(args)
        if args.command == "capture":
            return _capture(args)
        if args.command == "rate":
            judge = judge_id(load_models(args.models).judge)
            rate(args.evidence, args.calibration, judge)
            return 0
        if args.command == "matrix":
            return _matrix(args, load_scenarios(args.scenarios))
    except (
        CaptureError,
        ScenarioError,
        ModelsError,
        RubricError,
        ModelPortError,
        TwinError,
        OSError,
    ) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    try:
        scenarios = load_scenarios(args.scenarios)
    except ScenarioError as exc:
        print(f"scenario error: {exc}", file=sys.stderr)
        return 2
    if args.command == "check":
        print(f"{len(scenarios)} scenario(s) valid")
        return 0
    twin_cmd = shlex.split(args.twin) if args.twin else None
    card = build_scorecard(
        scenarios, twin_cmd, timeout_s=args.timeout, trace_dir=args.traces
    )
    text = json.dumps(card, indent=2) + "\n"
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(text, encoding="utf-8")
    else:
        sys.stdout.write(text)
    for e in card["scenarios"]:
        status = "PASS" if e["passed"] else "FAIL"
        print(
            f"{status} {e['id']} ({e['requests']} req, {e['tokens']} tok)",
            file=sys.stderr,
        )
        if e.get("error"):
            print("  " + e["error"].replace("\n", "\n  "), file=sys.stderr)
        for f in e["failed"]:
            print("  " + f["message"].replace("\n", "\n  "), file=sys.stderr)
    s = card["summary"]
    print(f"{s['passed']}/{s['scenarios']} scenarios passed", file=sys.stderr)
    return 0 if s["failed"] == 0 else 1
