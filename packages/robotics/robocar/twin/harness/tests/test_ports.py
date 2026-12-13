import hashlib
import json

import pytest
from robocar_twin.ports import (
    InlinePort,
    ModelPortError,
    ModelRequest,
    ModelResponse,
    RecordPort,
    ReplayPort,
    canonical_descriptor,
    descriptor_key,
    port_for,
    request_key,
    write_cassette,
)
from robocar_twin.scenario import InlineResponse, load_scenario

DESC = {
    "speak_allowed": True,
    "kind": "plan",
    "scene": "kitchen",
    "pose": "C",
    "gate": "V",
}


def make_req(i=1, desc=DESC):
    return ModelRequest(
        id=i, at_ms=15000, kind="plan", descriptor=desc, key=descriptor_key(desc)
    )


def test_canonical_form_is_sorted_compact_utf8():
    assert canonical_descriptor({"b": 1, "a": "ä"}) == '{"a":"ä","b":1}'
    expected = hashlib.sha256('{"a":"ä","b":1}'.encode()).hexdigest()
    assert descriptor_key({"b": 1, "a": "ä"}) == expected


def test_replay_hit_and_miss(tmp_path):
    r = make_req()
    write_cassette(tmp_path, r, ModelResponse(200, 900, '{"x":1}'))
    port = ReplayPort(tmp_path)
    assert port.respond(r) == ModelResponse(200, 900, '{"x":1}')
    other = make_req(2, {**DESC, "scene": "hallway"})
    with pytest.raises(ModelPortError) as info:
        port.respond(other)
    msg = str(info.value)
    assert other.key in msg and '"scene":"hallway"' in msg


def test_replay_rejects_incomplete_cassette(tmp_path):
    r = make_req()
    (tmp_path / f"{r.key}.json").write_text(json.dumps({"status": 200}))
    with pytest.raises(ModelPortError, match="missing 'latency_ms'"):
        ReplayPort(tmp_path).respond(r)


def test_inline_order_then_default_then_exhausted():
    a = InlineResponse(429, 100, "")
    b = InlineResponse(200, 200, "{}")
    port = InlinePort([a], b)
    assert port.respond(make_req(1)).status == 429
    assert port.respond(make_req(2)).status == 200
    assert port.respond(make_req(3)).status == 200
    bare = InlinePort([a])
    bare.respond(make_req(1))
    with pytest.raises(ModelPortError, match="exhausted"):
        bare.respond(make_req(2))


def test_record_port_needs_key(tmp_path, monkeypatch):
    monkeypatch.delenv("GEMINI_API_KEY", raising=False)
    with pytest.raises(ModelPortError, match="GEMINI_API_KEY"):
        RecordPort(tmp_path)


def test_record_port_writes_cassette_without_network(tmp_path):
    calls = []

    def transport(url, data, headers):
        calls.append((url, json.loads(data), headers))
        return 200, '{"candidates":[]}'

    ticks = iter([1.0, 1.25])
    port = RecordPort(
        tmp_path,
        api_key="test-key",
        request_builder=lambda r: {
            "contents": [{"parts": [{"text": r.descriptor["scene"]}]}]
        },
        transport=transport,
        max_requests=1,
        clock=lambda: next(ticks),
    )
    r = make_req()
    resp = port.respond(r)
    assert resp == ModelResponse(200, 250, '{"candidates":[]}')
    assert calls[0][0].endswith("gemini-robotics-er-2-preview:generateContent")
    assert calls[0][2]["x-goog-api-key"] == "test-key"
    # The cassette it wrote replays.
    assert ReplayPort(tmp_path).respond(r) == resp
    with pytest.raises(ModelPortError, match="spend guard"):
        port.respond(make_req(2))


def test_record_port_without_a_body_or_builder_explains_why(tmp_path):
    port = RecordPort(tmp_path, api_key="k", transport=lambda *a: (200, ""))
    with pytest.raises(ModelPortError, match="no body to send"):
        port.respond(make_req())


BODY = (
    '{"contents":[{"parts":[{"inlineData":{"mimeType":"image/jpeg","data":"/9j/"}}]}]}'
)


def body_req(i=1, body=BODY):
    return ModelRequest(
        id=i,
        at_ms=15000,
        kind="plan",
        descriptor=DESC,
        key=hashlib.sha256(body.encode()).hexdigest(),
        body=body,
    )


def test_request_key_is_the_body_digest_when_there_is_a_body():
    assert request_key(body_req()) == hashlib.sha256(BODY.encode()).hexdigest()
    assert request_key(make_req()) == descriptor_key(DESC)


def test_record_port_sends_the_twin_s_body_verbatim(tmp_path):
    calls = []

    def transport(url, data, headers):
        calls.append(data)
        return 200, '{"candidates":[]}'

    def builder(r):
        raise AssertionError("a request with a body is not rebuilt")

    port = RecordPort(
        tmp_path, api_key="k", request_builder=builder, transport=transport
    )
    r = body_req()
    port.respond(r)
    assert calls == [BODY.encode("utf-8")]
    cassette = json.loads((tmp_path / f"{r.key}.json").read_text())
    assert cassette["keyed_by"] == "body"
    assert "body" in cassette and cassette["body"] == '{"candidates":[]}'
    assert ReplayPort(tmp_path).respond(r).body == '{"candidates":[]}'


def test_a_replay_miss_names_what_the_key_hashes(tmp_path):
    with pytest.raises(ModelPortError, match="keyed by:   request body"):
        ReplayPort(tmp_path).respond(body_req())


def test_port_for_resolves_replay_dir_against_twin_dir(write_scenario):
    p = write_scenario(
        "rp",
        """\
seed: 1
duration: 10s
world: [{at: 0s, frame: {scene: r}}]
models: {planner: "replay:cassettes/rp"}
expect: [{requests: {max: 1}}]
""",
    )
    port = port_for(load_scenario(p))
    planner = port._ports["plan"]
    assert isinstance(planner, ReplayPort)
    assert planner.directory == p.resolve().parent.parent / "cassettes" / "rp"


def voice_req(body='{"contents":[]}', i=7):
    return ModelRequest(
        id=i,
        at_ms=22208,
        kind="voice_turn",
        descriptor={"history": 0, "kind": "voice_turn", "vad": True},
        key=hashlib.sha256(body.encode()).hexdigest(),
        body=body,
    )


def test_port_for_routes_voice_requests_to_models_voice(write_scenario):
    p = write_scenario(
        "routed",
        """\
seed: 1
duration: 10s
world: [{at: 0s, frame: {scene: r}}]
models: {planner: inline, voice: inline}
default: {status: 200, latency: 2s}
voice_default: {status: 200, latency: 700ms, reply: "Hello."}
expect: [{requests: {max: 1}}]
""",
    )
    port = port_for(load_scenario(p))
    assert port.respond(make_req()).latency_ms == 2000
    voice = port.respond(voice_req())
    assert voice.latency_ms == 700 and "Hello." in voice.body


def test_a_voice_request_without_models_voice_fails_loudly(write_scenario):
    p = write_scenario(
        "unbound",
        """\
seed: 1
duration: 10s
world: [{at: 0s, frame: {scene: r}}]
models: {planner: inline}
default: {status: 200}
expect: [{requests: {max: 1}}]
""",
    )
    port = port_for(load_scenario(p))
    with pytest.raises(ModelPortError, match=r"binds no models\.voice"):
        port.respond(voice_req())


def test_voice_replay_is_keyed_by_the_body(write_scenario, tmp_path):
    p = write_scenario(
        "vreplay",
        """\
seed: 1
duration: 10s
world: [{at: 0s, frame: {scene: r}}]
models: {planner: inline, voice: "replay:cassettes/v"}
default: {status: 200}
expect: [{requests: {max: 1}}]
""",
    )
    scn = load_scenario(p)
    port = port_for(scn)
    req = voice_req()
    write_cassette(scn.twin_dir / "cassettes" / "v", req, ModelResponse(200, 900, "{}"))
    assert port.respond(req).latency_ms == 900
    # A changed prompt is a changed body: a new key, and no cassette for it.
    with pytest.raises(ModelPortError, match="keyed by:   request body"):
        port.respond(voice_req(body='{"contents":[1]}'))
