"""Offline tests for memory_probe.py: the cases, the verdict, and one whole run
against a local WebSocket server that plays the Live API."""

from __future__ import annotations

import asyncio
import json
from urllib.parse import urlsplit

import memory_probe as mp
import pytest
from websockets.asyncio.server import serve


class FakeRobot:
    def __init__(self) -> None:
        self.told: list[tuple[str, str]] = []
        self.heard: list[bool] = []

    def tell(self, about: str, text: str) -> None:
        self.told.append((about, text))

    def setup(self) -> str:
        return '{"setup":{}}'

    def call(self, name, args, heard):
        self.heard.append(heard)
        return f"did {name}" if name in mp.MEMORY_TOOLS else None


CASE = mp.Case(
    clip="c",
    text="t",
    calls=["remember", "forget 1"],
    facts=[("thing", "Kasvin nimi on Pekka")],
    says=["ville"],
)


def test_shipped_cases_name_real_tools_and_notes():
    cases = mp.load_cases(mp.CASES.read_text(encoding="utf-8"))
    assert len({c.clip for c in cases}) == len(cases)
    for case in cases:
        for call in case.calls + (case.or_calls or []):
            name, _, note = call.removesuffix("+").partition(" ")
            assert name in mp.MEMORY_TOOLS
            if name == "forget" or note:
                assert 1 <= int(note) <= len(case.facts)
    assert any(not c.calls for c in cases)  # ordinary talk stores nothing


def test_uri_comes_from_the_firmware_header():
    uri = mp.live_uri(mp.LIVE_PROTO_H.read_text(encoding="utf-8"))
    parts = urlsplit(uri)
    assert (parts.scheme, parts.hostname) == (
        "wss",
        "generativelanguage.googleapis.com",
    )
    assert parts.path.endswith("BidiGenerateContent")


def test_uri_missing_from_the_header_is_fatal():
    with pytest.raises(SystemExit):
        mp.live_uri("#define OTHER 1\n")


@pytest.mark.parametrize(
    ("calls", "said", "wrong"),
    [
        (["forget 1", "remember"], "Selvä, Ville.", 0),  # order does not matter
        (["remember"], "Selvä, Ville.", 1),
        (["remember", "forget 2"], "Selvä, Ville.", 1),  # another note
        (["remember", "forget 1"], "Selvä.", 1),  # not said back
        ([], "", 2),
    ],
)
def test_judge(calls, said, wrong):
    assert len(mp.judge(CASE, mp.Run(calls=calls, said=said))) == wrong


@pytest.mark.parametrize(
    ("calls", "wrong"),
    [
        (["remember"], 0),
        (["remember", "remember"], 0),
        ([], 1),
        (["remember", "forget 1"], 1),
    ],
)
def test_judge_one_or_more(calls, wrong):
    case = mp.Case(clip="c", text="t", calls=["remember+"])
    assert len(mp.judge(case, mp.Run(calls=calls))) == wrong


def test_judge_takes_either_way_to_correct():
    case = mp.Case(
        clip="c", text="t", calls=["remember 2"], or_calls=["remember", "forget 2"]
    )
    for calls, wrong in [
        (["remember 2"], 0),
        (["forget 2", "remember"], 0),
        (["forget 2"], 1),
        (["remember"], 1),
    ]:
        assert len(mp.judge(case, mp.Run(calls=calls))) == wrong


def run_against(messages_after_audio, robot, case=CASE):
    """Serve one session: setupComplete, then the script once speech has ended.
    A `None` in the script waits for a tool_response. Returns (run, received)."""
    received: list[dict] = []

    async def handler(ws):
        received.append(json.loads(await ws.recv()))
        await ws.send('{"setupComplete":{}}')

        async def until(key):
            async for raw in ws:
                msg = json.loads(raw)
                received.append(msg)
                if key in msg or key in msg.get("realtime_input", {}):
                    return

        await until("audioStreamEnd")
        for msg in messages_after_audio:
            if msg is None:
                await until("tool_response")
            else:
                await ws.send(json.dumps(msg))
        await ws.wait_closed()

    async def go():
        async with serve(handler, "127.0.0.1", 0) as server:
            port = server.sockets[0].getsockname()[1]
            return await mp.run_case(
                f"ws://127.0.0.1:{port}",
                {},
                robot,
                case,
                bytes(6400),
                quiet_s=0.2,
                timeout_s=5,
                chunk_s=0,
            )

    return asyncio.run(go()), received


def said(text, **more):
    return {"serverContent": {"outputTranscription": {"text": text}, **more}}


def test_a_correction_runs_both_tools_and_waits_for_the_reply():
    robot = FakeRobot()
    run, received = run_against(
        [
            # The call overtakes the transcript, which the API allows.
            {
                "toolCall": {
                    "functionCalls": [
                        {
                            "id": "a",
                            "name": "remember",
                            "args": {"about": "thing", "text": "V", "replaces": 2},
                        },
                        {"id": "b", "name": "forget", "args": {"id": 1}},
                    ]
                }
            },
            {"serverContent": {"inputTranscription": {"text": "ei Pekka"}}},
            None,
            said("Siis Ville.", turnComplete=True),
        ],
        robot,
    )
    assert run.error == ""
    assert run.calls == ["remember 2", "forget 1"] and run.stored == ["thing: V"]
    assert robot.heard == [True, True]
    assert robot.told == CASE.facts
    answers = received[-1]["tool_response"]["functionResponses"]
    assert [a["id"] for a in answers] == ["a", "b"]
    assert answers[0]["response"] == {"result": "did remember"}


def test_wait_is_answered_silently_and_is_not_a_memory_call():
    robot = FakeRobot()
    case = mp.Case(clip="c", text="t", calls=[])
    run, received = run_against(
        [{"toolCall": {"functionCalls": [{"id": "w", "name": "wait"}]}}, None],
        robot,
        case,
    )
    assert run.other_calls == ["wait"] and mp.judge(case, run) == []
    assert (
        received[-1]["tool_response"]["functionResponses"][0]["scheduling"] == "SILENT"
    )
