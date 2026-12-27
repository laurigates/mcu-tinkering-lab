"""Does the Live model store what it should? (ADR-047 step 3)

Speaks each case of ``memory_cases.json`` to a Live session and checks which
memory tools the model called and, where the case says so, a word of its reply.
A case is run several times, since the model does not answer the same way twice.

The setup message and the tool answers come from the firmware's own C, through
``live_memory_host`` (``test/live_memory_host.c``, built by ``just
robocar::test``). The session therefore speaks the raw WebSocket protocol
rather than the SDK's.

Usage:
    uv run python memory_probe.py <host binary> <clip dir> <out_dir> [--runs N]

The clip directory holds one ``<clip>.wav`` per case. The key is read from
``GEMINI_API_KEY`` and never printed. Writes ``<out_dir>/memory-report.json``
and exits 1 when a run did not match its case.
"""

from __future__ import annotations

import argparse
import asyncio
import base64
import json
import os
import re
import subprocess
import sys
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

import live_probe as lp

CASES = Path(__file__).resolve().parent / "memory_cases.json"
LIVE_PROTO_H = lp.TOOLS_DIR.parent / "main" / "live_proto.h"
MEMORY_TOOLS = ("remember", "forget")
TAIL_SILENCE_MS = 1000
# A turn can end while a tool answer is on its way to a second one, so a run
# ends only once the server has been silent this long after a turnComplete.
QUIET_S = 3.0
TIMEOUT_S = 40.0


@dataclass(frozen=True)
class Case:
    clip: str
    text: str
    calls: list[str]
    facts: list[tuple[str, str]] = field(default_factory=list)
    says: list[str] = field(default_factory=list)
    or_calls: list[str] | None = None  # another set of calls that is as good


def load_cases(text: str) -> list[Case]:
    return [
        Case(
            clip=c["clip"],
            text=c["text"],
            calls=c["calls"],
            facts=[(about, fact) for about, fact in c.get("facts", [])],
            says=c.get("says", []),
            or_calls=c.get("or_calls"),
        )
        for c in json.loads(text)
    ]


def live_uri(header: str) -> str:
    """LIVE_PROTO_URI, joined from its C string pieces."""
    m = re.search(r'#define LIVE_PROTO_URI\s*((?:\\\n|\s|"[^"\n]*")+)', header)
    uri = "".join(re.findall(r'"([^"]*)"', m.group(1))) if m else ""
    if not uri.startswith("wss://"):
        raise SystemExit("live_proto.h: no LIVE_PROTO_URI")
    return uri


class Robot:
    """The firmware's memory behind ``live_memory_host``, one per run."""

    def __init__(self, binary: Path) -> None:
        self.proc = subprocess.Popen(
            [str(binary)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True
        )

    def _send(self, *parts: str) -> None:
        assert self.proc.stdin is not None
        clean = (re.sub(r"[\t\r\n]+", " ", p) for p in parts)
        self.proc.stdin.write("\t".join(clean) + "\n")
        self.proc.stdin.flush()

    def _ask(self, *parts: str) -> str:
        assert self.proc.stdout is not None
        self._send(*parts)
        line = self.proc.stdout.readline()
        if not line:
            raise RuntimeError(f"live_memory_host gave no answer to {parts[0]!r}")
        return line.rstrip("\n")

    def tell(self, about: str, text: str) -> None:
        self._send("told", about, text)

    def setup(self) -> str:
        return self._ask("setup")

    def call(self, name: str, args: dict[str, Any], heard: bool) -> str | None:
        """The tool's answer, or None for a tool that is not a memory one."""
        flag = "1" if heard else "0"
        if name == "remember":
            return self._ask(
                "remember",
                flag,
                str(args.get("about", "")),
                str(args.get("text", "")),
                str(args.get("replaces", 0)),
            )
        if name == "forget":
            return self._ask("forget", flag, str(args.get("id", 0)))
        return None

    def close(self) -> None:
        self.proc.communicate()


@dataclass
class Run:
    calls: list[str] = field(
        default_factory=list
    )  # memory tools: "forget 2", "remember 2"
    stored: list[str] = field(default_factory=list)
    other_calls: list[str] = field(default_factory=list)
    heard: str = ""
    said: str = ""
    error: str = ""


def calls_match(want: list[str] | None, got: list[str]) -> bool:
    """In any order. "remember+" is one or more: two facts may be two notes."""
    if want is None:
        return False
    many = {c.removesuffix("+") for c in want if c.endswith("+")}
    expected = sorted(c.removesuffix("+") for c in want)
    left = sorted(got)
    for call in many:
        while left.count(call) > expected.count(call):
            left.remove(call)
    return left == expected


def judge(case: Case, run: Run) -> list[str]:
    """What is wrong with the run; empty when it matches its case."""
    if run.error:
        return [run.error]
    wrong = []
    if not any(calls_match(want, run.calls) for want in (case.calls, case.or_calls)):
        wrong.append(
            f"called {run.calls or 'nothing'}, expected {case.calls or 'nothing'}"
        )
    wrong += [f"did not say {w!r}" for w in case.says if w not in run.said.lower()]
    return wrong


def audio_message(pcm: bytes) -> str:
    data = base64.b64encode(pcm).decode()
    return json.dumps(
        {
            "realtime_input": {
                "audio": {"mime_type": "audio/pcm;rate=16000", "data": data}
            }
        }
    )


async def answer_calls(ws: Any, calls: list[dict], robot: Robot, run: Run) -> None:
    if any(c["name"] in MEMORY_TOOLS for c in calls) and not run.heard.strip():
        # As the firmware: the transcript may come after the call.
        for _ in range(30):
            await asyncio.sleep(0.05)
            if run.heard.strip():
                break
    answers = []
    for c in calls:
        args = c.get("args") or {}
        text = robot.call(c["name"], args, bool(run.heard.strip()))
        answer: dict[str, Any] = {"id": c.get("id", ""), "name": c["name"]}
        if text is None:
            run.other_calls.append(c["name"])
            answer["scheduling"] = "SILENT"
        else:
            note = args.get("id" if c["name"] == "forget" else "replaces")
            run.calls.append(f"{c['name']} {note}" if note else c["name"])
            if c["name"] == "remember":
                run.stored.append(f"{args.get('about')}: {args.get('text')}")
        answer["response"] = {"result": text or "ok"}
        answers.append(answer)
    await ws.send(json.dumps({"tool_response": {"functionResponses": answers}}))


async def run_case(
    uri: str,
    headers: dict[str, str],
    robot: Robot,
    case: Case,
    pcm16k: bytes,
    quiet_s: float = QUIET_S,
    timeout_s: float = TIMEOUT_S,
    chunk_s: float = lp.CHUNK_MS / 1000,
) -> Run:
    from websockets.asyncio.client import connect

    for about, text in case.facts:
        robot.tell(about, text)
    run = Run()
    pending: set[asyncio.Task] = set()
    async with connect(uri, additional_headers=headers, max_size=None) as ws:
        await ws.send(robot.setup())
        first = json.loads(await asyncio.wait_for(ws.recv(), timeout_s))
        if "setupComplete" not in first:
            raise RuntimeError(f"no setupComplete: {str(first)[:200]}")

        async def speak() -> None:
            silence = bytes(lp.INPUT_RATE * TAIL_SILENCE_MS // 1000 * 2)
            chunks = lp.chunk_pcm(pcm16k + silence, lp.INPUT_RATE, lp.CHUNK_MS)
            await lp.stream_paced(lambda c: ws.send(audio_message(c)), chunks, chunk_s)
            await ws.send(json.dumps({"realtime_input": {"audioStreamEnd": True}}))

        speaking = asyncio.create_task(speak())
        turn_over = False
        try:
            async with asyncio.timeout(timeout_s):
                while True:
                    settled = turn_over and speaking.done() and not pending
                    try:
                        raw = await asyncio.wait_for(ws.recv(), quiet_s)
                    except TimeoutError:
                        if settled:
                            break
                        continue
                    msg = json.loads(raw)
                    content = msg.get("serverContent") or {}
                    run.heard += (content.get("inputTranscription") or {}).get(
                        "text"
                    ) or ""
                    run.said += (content.get("outputTranscription") or {}).get(
                        "text"
                    ) or ""
                    turn_over = turn_over or bool(content.get("turnComplete"))
                    calls = (msg.get("toolCall") or {}).get("functionCalls")
                    if calls:
                        # Beside the reader, which has the transcript to receive.
                        # A blocking call is followed by another turnComplete.
                        turn_over = all(c["name"] == "wait" for c in calls)
                        task = asyncio.create_task(answer_calls(ws, calls, robot, run))
                        pending.add(task)
                        task.add_done_callback(pending.discard)
        except TimeoutError:
            run.error = f"no finished turn in {timeout_s:.0f} s"
        finally:
            speaking.cancel()
    return run


def read_clip(path: Path) -> bytes:
    samples, rate, channels = lp.read_wav(path.read_bytes())
    mono = lp.to_mono(samples, channels)
    return lp.pcm_bytes(lp.resample_linear(mono, rate, lp.INPUT_RATE))


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument(
        "host", type=Path, help="live_memory_host, built by `just robocar::test`"
    )
    p.add_argument("clips", type=Path)
    p.add_argument("out_dir", type=Path)
    p.add_argument("--runs", type=int, default=3)
    p.add_argument("--case", action="append", help="only this clip name; repeatable")
    args = p.parse_args(argv)

    api_key = os.environ.get("GEMINI_API_KEY", "")
    if not api_key:
        print("GEMINI_API_KEY is not set", file=sys.stderr)
        return 2
    cases = load_cases(CASES.read_text(encoding="utf-8"))
    unknown = set(args.case or []) - {c.clip for c in cases}
    if unknown:
        p.error(f"no such case: {', '.join(sorted(unknown))}")
    uri = live_uri(LIVE_PROTO_H.read_text(encoding="utf-8"))

    report = []
    failed = 0
    for case in cases:
        if args.case and case.clip not in args.case:
            continue
        pcm = read_clip(args.clips / f"{case.clip}.wav")
        for n in range(args.runs):
            robot = Robot(args.host)
            try:
                run = asyncio.run(
                    run_case(uri, {"x-goog-api-key": api_key}, robot, case, pcm)
                )
            except Exception as err:  # one refused session must not end the rest
                run = Run(error=f"{type(err).__name__}: {err}")
            finally:
                robot.close()
            wrong = judge(case, run)
            failed += bool(wrong)
            print(
                f"{'FAIL' if wrong else 'ok  '} {case.clip} #{n + 1}: {'; '.join(wrong)}"
            )
            print(f"       heard {run.heard.strip()!r}, said {run.said.strip()!r}")
            if run.calls:
                print(f"       called {run.calls}, stored {run.stored}")
            report.append({"case": case.clip, "wrong": wrong, **asdict(run)})
    args.out_dir.mkdir(parents=True, exist_ok=True)
    (args.out_dir / "memory-report.json").write_text(
        json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    print(f"{len(report) - failed} of {len(report)} runs matched")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
