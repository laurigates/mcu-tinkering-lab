"""The model matrix: the same scenarios against several models, one scorecard.

PRD-017 H-3 (compare models on identical inputs), H-4 (diff against ``main``)
and H-6 (ceilings, cache, estimate).
"""

from __future__ import annotations

import base64
import dataclasses
import json
import statistics
from collections.abc import Callable
from pathlib import Path
from typing import Any

from .adapters import Adapter, bound, request_size, typical
from .assertions import evaluate
from .judge import (
    Judge,
    Rubric,
    build_evidence,
    calibration,
    judge_id,
    judge_request,
    judge_size,
    load_calibration,
    load_rubric,
)
from .live import Exchange, ExchangeLog, LivePort
from .models import ModelsFile, ModelSpec
from .ports import ModelPort, RoutedPort, port_for, voice_port_for
from .runner import RunResult, TwinError, run_scenario
from .scenario import VOICE_KIND, Scenario
from .spend import SpendGuard

MATRIX_VERSION = 2
# Wall clock per run. A run waits for real model replies, unlike a scripted one.
LIVE_TIMEOUT_S = 900.0

AdapterFactory = Callable[[ModelSpec], Adapter]


def live_scenarios(scenarios: list[Scenario]) -> list[Scenario]:
    return [s for s in scenarios if s.live_expect]


def _rubrics(scenarios: list[Scenario]) -> dict[str, Rubric]:
    return {
        name: load_rubric(s.twin_dir / "rubrics", name)
        for s in scenarios
        for name in s.rubric
    }


def _run(scenario: Scenario, planner: ModelPort, twin_cmd, timeout_s) -> RunResult:
    port = RoutedPort({"plan": planner, VOICE_KIND: voice_port_for(scenario)})
    return run_scenario(scenario, twin_cmd, port=port, timeout_s=timeout_s)


def _percentile(values: list[int], q: float) -> int | None:
    """Nearest rank, so the figure is a latency that was measured."""
    if not values:
        return None
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, int(q * len(ordered)))]


def _usage(spec: ModelSpec, exchanges: list[Exchange]) -> dict[str, Any]:
    """What a model's replies took. A cached reply counts as it did when recorded."""
    known = [x.usage for x in exchanges if x.usage is not None]
    tokens_in, tokens_out = sum(u[0] for u in known), sum(u[1] for u in known)
    latencies = [x.response.latency_ms for x in exchanges]
    return {
        "requests": len(exchanges),
        "http_errors": sum(x.response.status != 200 for x in exchanges),
        "input_tokens": tokens_in,
        "output_tokens": tokens_out,
        "latency_ms_p50": _percentile(latencies, 0.5),
        "latency_ms_p95": _percentile(latencies, 0.95),
        "cost_usd": round(spec.prices.cost(tokens_in, tokens_out), 4)
        if spec.prices
        else None,
    }


def _save_evidence(directory: Path, item: dict[str, Any], evidence, rubric) -> None:
    """The judged material for ``rate``: a JSON file and its frames as JPEG."""
    directory.mkdir(parents=True, exist_ok=True)
    moments = []
    for i, m in enumerate(evidence["moments"]):
        frame = None
        if m["jpeg"]:
            frame = f"{item['evidence']}-{i}.jpg"
            (directory / frame).write_bytes(base64.b64decode(m["jpeg"]))
        moments.append({**{k: v for k, v in m.items() if k != "jpeg"}, "frame": frame})
    payload = {
        **{k: v for k, v in evidence.items() if k != "moments"},
        "moments": moments,
        "rubric": rubric.id,
        "version": rubric.version,
        "rubric_text": rubric.text,
        "judge_mean": item["mean"],
    }
    (directory / f"{item['evidence']}.json").write_text(
        json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )


def _cell(
    scenario: Scenario,
    port: LivePort,
    judge: Judge | None,
    rubrics: dict[str, Rubric],
    out_dir: Path | None,
    twin_cmd: list[str] | None,
    timeout_s: float,
) -> tuple[dict[str, Any], list[Exchange]]:
    """One scenario against one model."""
    port.exchanges = []
    entry: dict[str, Any] = {"id": scenario.id, "stories": scenario.stories}
    try:
        result = _run(scenario, port, twin_cmd, timeout_s)
    except TwinError as exc:
        entry.update(passed=False, error=str(exc), failed=[], judged=[])
        return entry | _usage(port.spec, port.exchanges), port.exchanges
    outcomes = evaluate(
        dataclasses.replace(scenario, expect=scenario.live_expect), result.trace
    )
    failed = [o.to_json() for o in outcomes if not o.passed]
    entry.update(passed=not failed, failed=failed, assertions=len(outcomes), judged=[])
    evidence = (
        build_evidence(scenario, result.trace, port.exchanges)
        if judge and scenario.rubric
        else None
    )
    entry["spoke"] = any(r["t"] == "utterance" for r in result.trace)
    if judge and evidence:
        for name in scenario.rubric:
            item = judge.score(rubrics[name], evidence)
            entry["judged"].append(item)
            if out_dir is not None and item["mean"] is not None:
                _save_evidence(out_dir / "evidence", item, evidence, rubrics[name])
    return entry | _usage(port.spec, port.exchanges), port.exchanges


def _summary(
    spec: ModelSpec, entries: list[dict[str, Any]], exchanges: list[Exchange]
) -> dict[str, Any]:
    items = [j for e in entries for j in e["judged"] if j["mean"] is not None]
    passed = sum(e["passed"] for e in entries)
    return {
        "scenarios": len(entries),
        "passed": passed,
        "pass_rate": round(passed / len(entries), 3) if entries else None,
        "judge_items": len(items),
        "judge_mean": round(statistics.fmean(j["mean"] for j in items), 2)
        if items
        else None,
        # The mean gap between the highest and the lowest of the repeats.
        "judge_spread": round(statistics.fmean(j["spread"] for j in items), 2)
        if items
        else None,
        **_usage(spec, exchanges),
    }


def run_matrix(
    scenarios: list[Scenario],
    models: ModelsFile,
    guard: SpendGuard,
    cassettes: Path,
    *,
    adapter: AdapterFactory | None,
    judge: Judge | None = None,
    out_dir: Path | None = None,
    twin_cmd: list[str] | None = None,
    timeout_s: float = LIVE_TIMEOUT_S,
    progress: Callable[[str], None] = lambda _: None,
) -> dict[str, Any]:
    """Every ``live`` scenario against every model, and the scorecard.

    ``adapter`` makes a model's adapter; ``None`` answers from cassettes only.
    Once a ceiling refuses a request the remaining cells are not started, and
    the scorecard says ``complete: false``: a pass rate over the cells that
    happened to run first is not comparable with a whole one.
    """
    scenarios = live_scenarios(scenarios)
    rubrics = _rubrics(scenarios)
    skipped: list[str] = []
    out_models: dict[str, Any] = {}
    for name, spec in models.models.items():
        port = LivePort(
            spec,
            cassettes / name,
            guard,
            None if adapter is None else (lambda s=spec: adapter(s)),
        )
        entries: list[dict[str, Any]] = []
        exchanges: list[Exchange] = []
        for scenario in scenarios:
            if guard.refused:
                skipped.append(f"{name}/{scenario.id}")
                continue
            entry, used = _cell(
                scenario, port, judge, rubrics, out_dir, twin_cmd, timeout_s
            )
            entries.append(entry)
            exchanges += used
            progress(f"{'PASS' if entry['passed'] else 'FAIL'} {name}/{scenario.id}")
        out_models[name] = {
            "adapter": spec.adapter,
            "model": spec.model,
            "effort": spec.effort,
            "summary": _summary(spec, entries, exchanges),
            "scenarios": entries,
        }
    card: dict[str, Any] = {
        "version": MATRIX_VERSION,
        "complete": guard.refused is None,
        "spend": {
            "requests": guard.requests,
            "max_requests": guard.max_requests,
            "tokens": guard.tokens,
            "max_tokens": guard.max_tokens,
            "refused": guard.refused,
            "not_run": skipped,
        },
        "judge": None,
        "models": out_models,
    }
    if judge is not None:
        ratings: list[dict[str, Any]] = []
        if scenarios:
            ratings = load_calibration(
                scenarios[0].twin_dir / "rubrics" / "calibration.yaml"
            )
        prices = judge.spec.prices
        card["judge"] = {
            "id": judge_id(judge.spec),
            "repeats": judge.repeats,
            "calibration": calibration(ratings, judge.spec, list(rubrics.values())),
            "cost_usd": round(prices.cost(*judge.spent), 4) if prices else None,
        }
    return card


def estimate(
    scenarios: list[Scenario],
    models: ModelsFile,
    *,
    with_judge: bool = True,
    twin_cmd: list[str] | None = None,
    timeout_s: float = LIVE_TIMEOUT_S,
) -> dict[str, Any]:
    """What a matrix would send, from the scenarios' inline replies; sends nothing.

    ``tokens`` and ``cost_usd`` are typical figures; ``tokens_max`` is the sum
    of the guard's reservations, which no run can pass. A live model decides
    differently from the stand-in and can ask for more or fewer requests than
    counted here.
    """
    runs = []
    for scenario in live_scenarios(scenarios):
        log = ExchangeLog(port_for(scenario))
        # The log answers both kinds here, so keep the planner's.
        result = run_scenario(scenario, twin_cmd, port=log, timeout_s=timeout_s)
        plans = [x for x in log.exchanges if x.request.kind == "plan"]
        runs.append((scenario, result, plans))
    out: dict[str, Any] = {"models": {}, "judge": None}

    def row(spec: ModelSpec, sizes: list[tuple[int, int]]) -> dict[str, Any]:
        """``sizes`` are the requests' ``(text bytes, images)``."""
        most = [bound(spec, *size, spec.max_output_tokens) for size in sizes]
        usual = [typical(spec, *size) for size in sizes]
        tokens_in, tokens_out = sum(u[0] for u in usual), sum(u[1] for u in usual)
        return {
            "model": spec.model,
            "requests": len(sizes),
            "tokens": tokens_in + tokens_out,
            "tokens_max": sum(most),
            "largest_request": max(most, default=0),
            "cost_usd": round(spec.prices.cost(tokens_in, tokens_out), 2)
            if spec.prices
            else None,
        }

    for name, spec in models.models.items():
        sizes = [request_size(x.request.body or "{}") for _, _, xs in runs for x in xs]
        out["models"][name] = row(spec, sizes)
    if with_judge:
        rubrics = _rubrics([s for s, _, _ in runs])
        sizes = []
        for scenario, result, exchanges in runs:
            evidence = build_evidence(scenario, result.trace, exchanges)
            for name in scenario.rubric if evidence else ():
                args = judge_request(models.judge, rubrics[name], evidence)
                sizes += [judge_size(args)] * models.judge_repeats
        out["judge"] = row(models.judge, sizes * len(models.models))
    rows = [*out["models"].values(), *([out["judge"]] if out["judge"] else [])]
    out["requests"] = sum(r["requests"] for r in rows)
    out["tokens"] = sum(r["tokens"] for r in rows)
    # The last request still needs room for its whole reservation.
    needed = out["tokens"] + max(r["largest_request"] for r in rows)
    out["fits"] = out["requests"] <= models.max_requests and needed <= models.max_tokens
    return out


# ---- Diff ----


def _pair(old: Any, new: Any, unit: str = "") -> str:
    def show(v: Any) -> str:
        return "unknown" if v is None else f"{v}{unit}"

    return show(new) if old == new else f"{show(old)} → {show(new)}"


def diff(old: dict[str, Any], new: dict[str, Any]) -> str:
    """Two matrix scorecards as Markdown for a PR: what changed from ``old``."""
    lines = [
        "| Model | Passed | Judge mean (spread) | p50 | p95 | Tokens in/out | Cost |",
        "|---|---|---|---|---|---|---|",
    ]
    changes: list[str] = []
    for name in sorted(set(old["models"]) | set(new["models"])):
        a, b = old["models"].get(name), new["models"].get(name)
        if a is None or b is None:
            changes.append(
                f"- `{name}` is only in the {'new' if a is None else 'old'} run."
            )
            continue
        if (a["model"], a["effort"]) != (b["model"], b["effort"]):
            changes.append(
                f"- `{name}` is another model: {a['model']} ({a['effort']}) before, "
                f"{b['model']} ({b['effort']}) now."
            )
        s, t = a["summary"], b["summary"]
        judged = [
            None
            if x["judge_mean"] is None
            else f"{x['judge_mean']} ({x['judge_spread']})"
            for x in (s, t)
        ]
        passed = [f"{x['passed']}/{x['scenarios']}" for x in (s, t)]
        tokens = [f"{x['input_tokens']}/{x['output_tokens']}" for x in (s, t)]
        lines.append(
            f"| {name} | {_pair(*passed)} | {_pair(*judged)} | "
            f"{_pair(s['latency_ms_p50'], t['latency_ms_p50'], ' ms')} | "
            f"{_pair(s['latency_ms_p95'], t['latency_ms_p95'], ' ms')} | "
            f"{_pair(*tokens)} | {_pair(s['cost_usd'], t['cost_usd'], ' USD')} |"
        )
        before = {e["id"]: e for e in a["scenarios"]}
        after = {e["id"]: e for e in b["scenarios"]}
        for sid in sorted(set(before) | set(after)):
            x, y = before.get(sid), after.get(sid)
            if x is None or y is None:
                changes.append(
                    f"- `{name}/{sid}` ran only in the {'new' if x is None else 'old'} run."
                )
                continue
            if x["passed"] != y["passed"]:
                changes.append(
                    f"- `{name}/{sid}` {'passes' if y['passed'] else 'fails'} now."
                )
            olds = {j["rubric"]: j for j in x["judged"] if j["mean"] is not None}
            for j in y["judged"]:
                o = olds.get(j["rubric"])
                if o is None or j["mean"] is None:
                    continue
                if o["version"] != j["version"]:
                    changes.append(
                        f"- `{name}/{sid}` {j['rubric']}: rubric version {o['version']} "
                        f"before, {j['version']} now, so the scores do not compare."
                    )
                # Repeats that overlap are the judge's noise, not a change.
                elif max(j["scores"]) < min(o["scores"]) or min(j["scores"]) > max(
                    o["scores"]
                ):
                    changes.append(
                        f"- `{name}/{sid}` {j['rubric']}: {o['mean']} → {j['mean']}."
                    )
    if not changes:
        changes = [
            "No scenario changed its result, and no score moved past its spread."
        ]
    notes = []
    for label, card in (("old", old), ("new", new)):
        if not card["complete"]:
            notes.append(f"The {label} run stopped at a ceiling and is partial.")
    judge_a, judge_b = old.get("judge"), new.get("judge")
    if judge_a and judge_b and judge_a["id"] != judge_b["id"]:
        notes.append("The runs had different judges, so their scores do not compare.")
    cal = (judge_b or {}).get("calibration")
    if cal and not cal["calibrated"]:
        notes.append(
            f"The judge is not calibrated: {cal['ratings']} of {cal['needed']} ratings."
        )
    return "\n".join([*lines, "", *changes, *(["", *notes] if notes else [])]) + "\n"
