"""Drive one twin process through one scenario over the JSONL protocol.

stdin (harness -> twin): ``config``, every world event, ``{"t":"run"}``, then one
``model_response`` per ``model_request`` the twin emits and, when the scenario
names a physics plant, one ``plant_response`` per ``plant_request`` and one
``render_response`` per ``render_request``. stdout (twin -> harness): trace
records, ``model_request``, ``plant_request`` and ``render_request`` lines
(after each of which the twin blocks on stdin), and ``done``. stderr is drained
and kept for error messages.

The per-tick plant exchange is not copied into the trace. The runner appends a
``pose`` record from each plant reading whose pose, ``collided`` or
``off_floor`` differs from the one before, the first reading included, and a
``render`` record, with the frame's luma, for each render. A ``model_request``
that carries its request body (a rendered frame's, ADR-041 section 7) is
copied without the body, which holds the frame's JPEG or the clip, and with its
length in ``body_bytes`` and the text it asks the model with in ``prompt``.
"""

from __future__ import annotations

import contextlib
import json
import os
import queue
import subprocess
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from .plant import (
    PlantError,
    PlantPort,
    PlantRequest,
    PlantTimeout,
    RenderRequest,
    plant_for,
)
from .ports import ModelPort, ModelPortError, ModelRequest, port_for, request_key
from .scenario import Scenario

DEFAULT_TIMEOUT_S = 60.0
TWIN_BIN_ENV = "ROBOCAR_TWIN_BIN"
_EOF = object()


class TwinError(RuntimeError):
    """The twin run did not complete as the protocol requires."""


class TwinTimeout(TwinError):
    pass


def default_twin_dir() -> Path:
    """packages/robotics/robocar/twin, from this file's location in harness/src/robocar_twin."""
    return Path(__file__).resolve().parents[3]


def resolve_twin_bin(twin_dir: Path | None = None) -> Path:
    """``$ROBOCAR_TWIN_BIN``, else ``<twin dir>/build/robocar-twin``."""
    env = os.environ.get(TWIN_BIN_ENV)
    if env:
        return Path(env)
    return (twin_dir or default_twin_dir()) / "build" / "robocar-twin"


@dataclass
class RunResult:
    scenario_id: str
    trace: list[dict[str, Any]]
    stderr: str = ""
    wall_s: float = 0.0
    requests: list[dict[str, Any]] = field(default_factory=list)
    plant: str = "scripted"
    plant_steps: int = 0

    @property
    def request_count(self) -> int:
        return len(self.requests)

    @property
    def tokens(self) -> int:
        return sum(r.get("tokens", 0) for r in self.requests)


def usage_tokens(status: int, body: str) -> int:
    """totalTokenCount from a reply's usageMetadata, as plan_budget charges it; 0 if none."""
    if status != 200 or not body:
        return 0
    try:
        usage = json.loads(body).get("usageMetadata") or {}
    except (json.JSONDecodeError, AttributeError):
        return 0
    total = usage.get("totalTokenCount")
    return total if isinstance(total, int) and not isinstance(total, bool) else 0


def prompt_text(body: str) -> str | None:
    """The text parts of a generateContent request, one per line; None if unreadable."""
    try:
        contents = json.loads(body)["contents"]
        texts = [p["text"] for c in contents for p in c["parts"] if "text" in p]
    except (json.JSONDecodeError, KeyError, TypeError):
        return None
    return "\n".join(texts) if all(isinstance(t, str) for t in texts) else None


def _tail(trace: list[dict[str, Any]], n: int = 5) -> str:
    return "\n".join("  " + json.dumps(r) for r in trace[-n:]) or "  (no records)"


def run_scenario(
    scenario: Scenario,
    twin_cmd: list[str] | None = None,
    *,
    port: ModelPort | None = None,
    plant: PlantPort | None = None,
    timeout_s: float = DEFAULT_TIMEOUT_S,
    strict_keys: bool = True,
) -> RunResult:
    """Run ``scenario`` through the twin and return the collected trace.

    Raises TwinError on a protocol violation, a model-port or plant failure, a
    non-zero exit or a missing ``done``; TwinTimeout when the wall-clock budget
    runs out. ``strict_keys`` checks every request's key against sha256 of the
    canonical descriptor, so a twin and harness that disagree on canonical form
    fail here rather than as a cassette that is never found. ``plant`` answers
    the twin's plant requests; the default is the one the scenario's ``plant:``
    key names. It is closed, and a plant process reaped, before this returns or
    raises.
    """
    cmd = twin_cmd or [str(resolve_twin_bin(scenario.twin_dir))]
    port = port or port_for(scenario)
    plant = plant or plant_for(scenario)
    try:
        return _run(scenario, cmd, port, plant, timeout_s, strict_keys)
    finally:
        plant.close()


def _run(
    scenario: Scenario,
    cmd: list[str],
    port: ModelPort,
    plant: PlantPort,
    timeout_s: float,
    strict_keys: bool,
) -> RunResult:
    start = time.monotonic()
    deadline = start + timeout_s
    try:
        plant.start(timeout_s)
    except PlantError as exc:
        exc_type = TwinTimeout if isinstance(exc, PlantTimeout) else TwinError
        raise exc_type(f"{scenario.id}: {exc}") from exc
    try:
        proc = subprocess.Popen(
            cmd,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            encoding="utf-8",
            bufsize=1,
        )
    except OSError as exc:
        raise TwinError(f"{scenario.id}: cannot start twin {cmd}: {exc}") from exc

    lines: queue.Queue[object] = queue.Queue()
    stderr_chunks: list[str] = []

    def pump_stdout() -> None:
        assert proc.stdout is not None
        for line in proc.stdout:
            lines.put(line)
        lines.put(_EOF)

    def pump_stderr() -> None:
        assert proc.stderr is not None
        for line in proc.stderr:
            stderr_chunks.append(line)

    threads = [
        threading.Thread(target=pump_stdout, daemon=True),
        threading.Thread(target=pump_stderr, daemon=True),
    ]
    for t in threads:
        t.start()

    trace: list[dict[str, Any]] = []
    requests: list[dict[str, Any]] = []
    done = False
    plant_steps = 0
    last_pose: dict[str, Any] | None = None

    def cleanup() -> None:
        if proc.poll() is None:
            proc.kill()
        proc.wait()
        for t in threads:
            t.join(timeout=1)
        for f in (proc.stdin, proc.stdout, proc.stderr):
            if f is not None:
                with contextlib.suppress(OSError):
                    f.close()

    def fail(msg: str, exc_type: type[TwinError] = TwinError) -> TwinError:
        cleanup()
        return exc_type(
            f"{scenario.id}: {msg}\nlast trace records:\n{_tail(trace)}\n"
            f"twin stderr:\n{''.join(stderr_chunks)[-2000:]}"
        )

    def send(obj: dict[str, Any]) -> None:
        assert proc.stdin is not None
        try:
            proc.stdin.write(
                json.dumps(obj, separators=(",", ":"), ensure_ascii=False) + "\n"
            )
            proc.stdin.flush()
        except (BrokenPipeError, OSError) as exc:
            raise fail(
                f"twin closed stdin ({exc}) while sending {obj.get('t')}"
            ) from exc

    for obj in scenario.protocol_lines():
        send(obj)
    send({"t": "run"})

    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise fail(f"timed out after {timeout_s:g} s wall clock", TwinTimeout)
        try:
            item = lines.get(timeout=remaining)
        except queue.Empty:
            raise fail(
                f"timed out after {timeout_s:g} s wall clock", TwinTimeout
            ) from None
        if item is _EOF:
            break
        assert isinstance(item, str)
        text = item.strip()
        if not text:
            continue
        try:
            rec = json.loads(text)
        except json.JSONDecodeError as exc:
            raise fail(f"twin wrote a line that is not JSON: {text[:200]!r}") from exc
        if not isinstance(rec, dict) or "t" not in rec:
            raise fail(f"twin record has no 't' field: {text[:200]!r}")
        if rec["t"] != "done" and "at_ms" not in rec:
            raise fail(f"twin record has no 'at_ms': {text[:200]!r}")

        if rec["t"] == "plant_request":
            try:
                step = PlantRequest.from_record(rec)
            except (KeyError, TypeError, ValueError) as exc:
                raise fail(f"malformed plant_request ({exc}): {text[:200]!r}") from exc
            try:
                reading = plant.step(step, deadline - time.monotonic())
            except PlantTimeout as exc:
                raise fail(str(exc), TwinTimeout) from exc
            except PlantError as exc:
                raise fail(str(exc)) from exc
            send(reading.to_protocol(step.id))
            plant_steps += 1
            pose = reading.pose_state()
            if pose != last_pose:
                last_pose = pose
                trace.append({"t": "pose", "at_ms": reading.at_ms, **pose})
            continue
        if rec["t"] == "render_request":
            try:
                render = RenderRequest.from_record(rec)
            except (KeyError, TypeError, ValueError) as exc:
                raise fail(f"malformed render_request ({exc}): {text[:200]!r}") from exc
            try:
                frame = plant.render(render, deadline - time.monotonic())
            except PlantTimeout as exc:
                raise fail(str(exc), TwinTimeout) from exc
            except PlantError as exc:
                raise fail(str(exc)) from exc
            send(frame.to_response(render.id))
            # The picture the gates were given, for the trace viewer and for
            # reading a run: one per planner capture.
            trace.append(
                {
                    "t": "render",
                    "at_ms": render.at_ms,
                    "pan_deg": render.pan_deg,
                    "tilt_deg": render.tilt_deg,
                    "luma": frame.luma,
                }
            )
            continue
        if rec["t"] == "model_request" and "body" in rec:
            body = rec["body"]
            trace.append(
                {k: v for k, v in rec.items() if k != "body"}
                | {
                    "body_bytes": len(body.encode("utf-8"))
                    if isinstance(body, str)
                    else None,
                    "prompt": prompt_text(body) if isinstance(body, str) else None,
                }
            )
        else:
            trace.append(rec)

        if rec["t"] == "model_request":
            try:
                body = rec.get("body")
                if body is not None and not isinstance(body, str):
                    raise TypeError("body must be a string")
                req = ModelRequest(
                    id=int(rec["id"]),
                    at_ms=int(rec["at_ms"]),
                    kind=str(rec["kind"]),
                    descriptor=dict(rec["descriptor"]),
                    key=str(rec["key"]),
                    body=body,
                )
            except (KeyError, TypeError, ValueError) as exc:
                raise fail(f"malformed model_request ({exc}): {text[:200]!r}") from exc
            if strict_keys and request_key(req) != req.key:
                what = (
                    "request body" if req.body is not None else "canonical descriptor"
                )
                raise fail(
                    f"request {req.id}: key {req.key} is not sha256 of the {what} "
                    f"(expected {request_key(req)}); the twin and harness disagree on "
                    "the bytes hashed (body as sent; descriptor with sorted keys, no "
                    "whitespace, UTF-8)"
                )
            try:
                resp = port.respond(req)
            except ModelPortError as exc:
                raise fail(str(exc)) from exc
            send(resp.to_protocol(req.id))
            tokens = usage_tokens(resp.status, resp.body)
            summary = {
                "t": "model_response",
                "origin": "harness",
                "id": req.id,
                "kind": req.kind,
                "at_ms": req.at_ms + resp.latency_ms,
                "status": resp.status,
                "latency_ms": resp.latency_ms,
                "tokens": tokens,
            }
            trace.append(summary)
            requests.append({**summary, "request_at_ms": req.at_ms, "key": req.key})
        elif rec["t"] == "done":
            done = True

    if proc.stdin is not None:
        with contextlib.suppress(OSError):
            proc.stdin.close()
    try:
        code = proc.wait(timeout=max(0.1, deadline - time.monotonic()))
    except subprocess.TimeoutExpired:
        raise fail("twin did not exit after closing stdout", TwinTimeout) from None
    cleanup()
    if code != 0:
        raise TwinError(
            f"{scenario.id}: twin exited with status {code}\nlast trace records:\n"
            f"{_tail(trace)}\ntwin stderr:\n{''.join(stderr_chunks)[-2000:]}"
        )
    if not done:
        raise TwinError(
            f"{scenario.id}: twin exited without a 'done' record\n{_tail(trace)}"
        )
    return RunResult(
        scenario_id=scenario.id,
        trace=trace,
        stderr="".join(stderr_chunks),
        wall_s=time.monotonic() - start,
        requests=requests,
        plant=plant.name,
        plant_steps=plant_steps,
    )
