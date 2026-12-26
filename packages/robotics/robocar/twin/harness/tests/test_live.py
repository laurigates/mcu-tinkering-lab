"""The live tier's sending side: the guard, the adapters, the live port."""

import hashlib
import json

import httpx2
import pytest
from claude_stub import Claude, message, tool_use
from robocar_twin.adapters import (
    ClaudeAdapter,
    GeminiAdapter,
    to_claude,
    token_bound,
    usage,
)
from robocar_twin.live import PLANNER_TIMEOUT_MS, LivePort
from robocar_twin.models import ModelsError, ModelSpec, load_models
from robocar_twin.ports import ModelPortError, ModelRequest, ModelResponse, ReplayPort
from robocar_twin.runner import default_twin_dir
from robocar_twin.spend import SpendExceeded, SpendGuard

GEMINI = ModelSpec("g", "gemini", "gemini-x", 1000, 5000, 1000, 50)
CLAUDE = ModelSpec("c", "claude", "claude-opus-5-6", 4784, 4096, 108, 300, "low")

REQUEST = {
    "contents": [
        {
            "role": "user",
            "parts": [
                {"inlineData": {"mimeType": "image/jpeg", "data": "/9j/AAAA"}},
                {"text": "What next? ä"},
            ],
        }
    ],
    "tools": [
        {
            "functionDeclarations": [
                {
                    "name": "track",
                    "description": "Follow a box.",
                    "parameters": {
                        "type": "OBJECT",
                        "properties": {
                            "box_2d": {
                                "type": "ARRAY",
                                "description": "Box.",
                                "items": {"type": "INTEGER"},
                            },
                            "kind": {
                                "type": "STRING",
                                "format": "enum",
                                "enum": ["a", "b"],
                            },
                        },
                        "required": ["box_2d", "kind"],
                    },
                },
                {
                    "name": "stop",
                    "description": "Halt.",
                    "parameters": {"type": "OBJECT", "properties": {}, "required": []},
                },
            ]
        }
    ],
    "toolConfig": {"functionCallingConfig": {"mode": "ANY"}},
    "generationConfig": {"thinkingConfig": {"thinkingBudget": 0}},
}
BODY = json.dumps(REQUEST, ensure_ascii=False)


def gemini_reply(prompt=900, total=950):
    return json.dumps(
        {
            "candidates": [{"content": {"parts": []}}],
            "usageMetadata": {"promptTokenCount": prompt, "totalTokenCount": total},
        }
    )


def request(body=BODY, i=1):
    key = hashlib.sha256((body or "").encode()).hexdigest()
    return ModelRequest(i, 15000, "plan", {"kind": "plan"}, key, body)


class FakeAdapter:
    spec = GEMINI

    def __init__(self, *replies):
        self.replies = list(replies)
        self.sent = []

    def send(self, body):
        self.sent.append(body)
        return self.replies.pop(0)


# ---- The guard ----


def test_a_request_that_could_pass_the_token_ceiling_is_not_sent():
    guard = SpendGuard(max_requests=10, max_tokens=1000)
    guard.reserve(600)
    guard.settle(600, 100)
    guard.reserve(900)
    with pytest.raises(SpendExceeded, match="token ceiling: 1000 of 1000"):
        guard.reserve(1)
    assert (guard.requests, guard.tokens) == (2, 1000)
    assert "token ceiling" in guard.refused


def test_the_request_ceiling_counts_failed_requests():
    guard = SpendGuard(max_requests=1, max_tokens=1000)
    guard.reserve(10)
    guard.settle(10, 0)
    with pytest.raises(SpendExceeded, match="request ceiling: 1 of 1"):
        guard.reserve(10)


def test_a_reply_without_usage_keeps_its_reservation():
    guard = SpendGuard(5, 1000)
    guard.reserve(400)
    guard.settle(400, None)
    assert guard.tokens == 400


# ---- Bounds and usage ----


def test_the_bound_counts_text_bytes_images_and_the_whole_output():
    text = len(BODY.encode()) - len("/9j/AAAA")
    assert token_bound(GEMINI, BODY) == text + 1000 + 3000 + 5000
    capped = json.dumps({**REQUEST, "generationConfig": {"maxOutputTokens": 100}})
    assert token_bound(GEMINI, capped) < token_bound(GEMINI, BODY) - 4000


def test_audio_has_no_bound():
    audio = {"inlineData": {"mimeType": "audio/wav", "data": "AAAA"}}
    with pytest.raises(ModelPortError, match="audio"):
        token_bound(GEMINI, json.dumps({"contents": [{"parts": [audio]}]}))


def test_usage_counts_thinking_as_output_and_a_refusal_as_nothing():
    assert usage(200, gemini_reply(900, 1000)) == (900, 100)
    assert usage(429, "") == (0, 0)
    assert usage(503, "") is None
    assert usage(-1, "") is None
    assert usage(200, "{}") is None
    assert usage(200, gemini_reply(900, 800)) is None


# ---- Adapters ----


def test_gemini_sends_the_body_byte_for_byte():
    calls = []

    def transport(url, data, headers):
        calls.append((url, data, headers))
        return 200, gemini_reply()

    ticks = iter([1.0, 1.25])
    adapter = GeminiAdapter(
        GEMINI, api_key="k", transport=transport, clock=lambda: next(ticks)
    )
    assert adapter.send(BODY) == ModelResponse(200, 250, gemini_reply())
    ((url, data, headers),) = calls
    assert url.endswith("/models/gemini-x:generateContent")
    assert data == BODY.encode()
    assert headers["x-goog-api-key"] == "k"


def test_gemini_needs_its_key(monkeypatch):
    monkeypatch.delenv("GEMINI_API_KEY", raising=False)
    with pytest.raises(ModelPortError, match="GEMINI_API_KEY"):
        GeminiAdapter(GEMINI)


def test_a_gemini_request_becomes_a_messages_request():
    args = to_claude(CLAUDE, BODY)
    assert args["model"] == "claude-opus-5-6"
    assert args["max_tokens"] == 4096
    assert args["output_config"] == {"effort": "low"}
    # The pinned models refuse a forced tool_choice, so the words ask for it.
    assert args["tool_choice"] == {"type": "auto"}
    assert "only by calling the tools" in args["system"]
    image, text = args["messages"][0]["content"]
    assert image["source"]["data"] == "/9j/AAAA"
    assert text == {"type": "text", "text": "What next? ä"}
    track, stop = args["tools"]
    assert track["strict"] is True
    assert track["input_schema"] == {
        "type": "object",
        "properties": {
            "box_2d": {
                "type": "array",
                "description": "Box.",
                "items": {"type": "integer"},
            },
            "kind": {"type": "string", "enum": ["a", "b"]},
        },
        "required": ["box_2d", "kind"],
        "additionalProperties": False,
    }
    assert stop["input_schema"]["additionalProperties"] is False


def test_claude_refuses_audio():
    audio = {"inlineData": {"mimeType": "audio/wav", "data": "AAAA"}}
    body = json.dumps({"contents": [{"parts": [audio]}]})
    with pytest.raises(ModelPortError, match="cannot send audio/wav"):
        to_claude(CLAUDE, body)


def test_a_claude_reply_comes_back_as_function_calls():
    stub = Claude(
        lambda _: (200, message([tool_use("stop"), tool_use("speak", text="Hei")]))
    )
    reply = ClaudeAdapter(CLAUDE, client=stub.client).send(BODY)
    assert reply.status == 200
    body = json.loads(reply.body)
    (candidate,) = body["candidates"]
    assert candidate["finishReason"] == "STOP"
    assert [p["functionCall"] for p in candidate["content"]["parts"]] == [
        {"name": "stop", "args": {}},
        {"name": "speak", "args": {"text": "Hei"}},
    ]
    assert usage(200, reply.body) == (900, 40)
    assert stub.requests[0]["tools"][0]["name"] == "track"


@pytest.mark.parametrize(
    ("stop_reason", "finish"),
    [
        ("max_tokens", "MAX_TOKENS"),
        ("refusal", "SAFETY"),
        ("schema_enforcement_failed", "MALFORMED_FUNCTION_CALL"),
    ],
)
def test_a_cut_short_claude_reply_moves_nothing(stop_reason, finish):
    stub = Claude(lambda _: (200, message([tool_use("drive")], stop_reason)))
    body = json.loads(ClaudeAdapter(CLAUDE, client=stub.client).send(BODY).body)
    assert body["candidates"][0]["content"]["parts"] == []
    assert body["candidates"][0]["finishReason"] == finish


def test_claude_errors_become_statuses_and_are_not_retried():
    error = {"type": "error", "error": {"type": "overloaded_error", "message": "busy"}}
    for answer, status in (
        ((529, error), 529),
        ((429, error), 429),
        (httpx2.ConnectError("down"), -1),
    ):
        stub = Claude(lambda _, a=answer: a)
        assert ClaudeAdapter(CLAUDE, client=stub.client).send(BODY).status == status
        assert len(stub.requests) == 1


# ---- The live port ----


def test_a_reply_is_recorded_and_the_second_run_sends_nothing(tmp_path):
    guard = SpendGuard(5, 100_000)
    adapter = FakeAdapter(ModelResponse(200, 700, gemini_reply()))
    first = LivePort(GEMINI, tmp_path, guard, lambda: adapter)
    reply = first.respond(request())
    assert (guard.requests, guard.tokens) == (1, 950)
    offline = LivePort(GEMINI, tmp_path, SpendGuard(0, 0), None)
    assert offline.respond(request()) == reply
    assert offline.exchanges[0].cached and offline.exchanges[0].usage == (900, 50)
    assert ReplayPort(tmp_path).respond(request()) == reply


def test_a_cassette_of_another_model_is_not_this_one_s_answer(tmp_path):
    adapter = FakeAdapter(ModelResponse(200, 700, gemini_reply()))
    LivePort(GEMINI, tmp_path, SpendGuard(5, 100_000), lambda: adapter).respond(
        request()
    )
    with pytest.raises(ModelPortError, match="no cassette"):
        LivePort(CLAUDE, tmp_path, SpendGuard(5, 100_000), None).respond(request())


def test_the_ceiling_stops_a_request_before_the_adapter_sees_it(tmp_path):
    adapter = FakeAdapter(ModelResponse(200, 700, gemini_reply()))
    guard = SpendGuard(5, token_bound(GEMINI, BODY) - 1)
    with pytest.raises(SpendExceeded):
        LivePort(GEMINI, tmp_path, guard, lambda: adapter).respond(request())
    assert adapter.sent == []


def test_a_rejected_request_stops_the_model_and_a_busy_one_does_not(tmp_path):
    adapter = FakeAdapter(
        ModelResponse(429, 100, "quota"),
        ModelResponse(503, 100, "busy"),
        ModelResponse(403, 100, "bad key"),
    )
    guard = SpendGuard(9, 100_000)
    port = LivePort(GEMINI, tmp_path, guard, lambda: adapter)
    assert port.respond(request()) == ModelResponse(429, 100, "")
    assert port.respond(request()).status == 503
    for _ in range(2):
        with pytest.raises(ModelPortError, match="HTTP 403"):
            port.respond(request())
    assert len(adapter.sent) == 3
    assert list(tmp_path.iterdir()) == []


def test_a_reply_after_the_robot_s_timeout_is_a_failed_request(tmp_path):
    late = ModelResponse(200, PLANNER_TIMEOUT_MS + 1, gemini_reply())
    port = LivePort(GEMINI, tmp_path, SpendGuard(5, 100_000), lambda: FakeAdapter(late))
    want = ModelResponse(-1, PLANNER_TIMEOUT_MS, "")
    assert port.respond(request()) == want
    # From the cassette too: the model was that slow.
    assert port.respond(request()) == want


def test_the_planner_timeout_is_the_firmware_s():
    source = default_twin_dir().parent / "main" / "gemini_backend.c"
    assert f"#define GEMINI_TIMEOUT_MS {PLANNER_TIMEOUT_MS}\n" in source.read_text()


def test_a_scripted_frame_cannot_be_sent(tmp_path):
    port = LivePort(GEMINI, tmp_path, SpendGuard(5, 9), None)
    with pytest.raises(ModelPortError, match="no body to send"):
        port.respond(ModelRequest(1, 0, "plan", {}, "k"))


# ---- models.yaml ----


def test_the_models_file_loads_and_names_the_robot_s_planner():
    models = load_models(default_twin_dir() / "models.yaml")
    assert len(models.models) >= 2
    assert models.judge_repeats == 3
    kconfig = (default_twin_dir().parent / "main" / "Kconfig.projbuild").read_text()
    assert f'default "{models.models["er2"].model}"' in kconfig


@pytest.mark.parametrize(
    ("old", "new", "match"),
    [
        ("adapter: gemini", "adapter: openai", "expected one of"),
        ("    prices: null", "    price: null", "missing key"),
        ("effort: low", "effort: huge", "effort"),
        ("max_requests: 120", "max_requests: 0", "positive"),
    ],
)
def test_a_bad_models_file_is_refused(tmp_path, old, new, match):
    text = (default_twin_dir() / "models.yaml").read_text()
    assert old in text
    path = tmp_path / "models.yaml"
    path.write_text(text.replace(old, new, 1))
    with pytest.raises(ModelsError, match=match):
        load_models(path)
