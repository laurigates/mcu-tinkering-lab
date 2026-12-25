"""The bench capture converter (capture.py).

No log of the real robot is in the repository. ``captures/synthetic-bench.txt``
is written in the firmware's line formats, with frames from the plant, and
``scenarios/bench-synthetic.yaml`` is its conversion, which the scenario suite
runs through the twin like any other.
"""

from __future__ import annotations

import base64
import binascii
import io
import re
from pathlib import Path

import pytest
import yaml
from PIL import Image
from robocar_twin import cli
from robocar_twin.capture import PATTERNS, CaptureError, convert, read_log, thumbnail
from robocar_twin.runner import default_twin_dir
from robocar_twin.scenario import ScenarioError, load_scenario

TWIN = default_twin_dir()
MAIN = TWIN.parent / "main"
LOG = Path(__file__).parent / "captures" / "synthetic-bench.txt"
SOURCES = {
    "robocar": "main.c",
    "frame": "frame_dump.c",
    "planner": "planner_task.c",
    "gemini_backend": "gemini_backend.c",
    "gemini_parse": "gemini_parse.c",
    "reactive_ctrl": "reactive_controller.c",
    "voice_turn": "voice_turn.c",
}
_CALL = re.compile(r'ESP_LOG[EWID]\(TAG,\s*((?:"(?:\\.|[^"\\])*"|PRIu32|\s)+)')
_CONVERSION = re.compile(r"%[-0-9.]*(?:ll|z)?([a-zA-Z%])")
_SAMPLE = {"s": "word", "c": "C", "f": "2.0", "%": "%", "x": "1f"}


def firmware_lines(source: str) -> list[str]:
    """Every log message of a source file, its conversions filled in."""
    out = []
    for call in _CALL.findall((MAIN / source).read_text(encoding="utf-8")):
        text = "".join(
            re.findall(r'"((?:\\.|[^"\\])*)"', call.replace("PRIu32", '"u"'))
        )
        text = text.replace('\\"', '"')
        out.append(_CONVERSION.sub(lambda m: _SAMPLE.get(m.group(1), "7"), text))
    return out


@pytest.mark.parametrize(
    ("tag", "name"), [(t, n) for t, names in PATTERNS.items() for n in names]
)
def test_each_pattern_reads_a_line_the_firmware_prints(tag, name):
    source = (MAIN / SOURCES[tag]).read_text(encoding="utf-8")
    assert re.search(rf'TAG\b[^\n]*= "{tag}";', source)
    lines = firmware_lines(SOURCES[tag])
    assert any(PATTERNS[tag][name].match(line) for line in lines)


def test_the_committed_scenario_is_the_committed_log_converted():
    got = convert(LOG.read_text(encoding="utf-8"), "bench-synthetic", LOG.name, None)
    committed = TWIN / "scenarios" / "bench-synthetic.yaml"
    assert got.yaml == committed.read_text(encoding="utf-8")
    assert sorted(got.files) == sorted(
        str(p.relative_to(TWIN)) for p in (TWIN / "fixtures/bench-synthetic").iterdir()
    )
    for name, data in got.files.items():
        assert (TWIN / name).read_bytes() == data


BOOT = "I (800) robocar: Boot: reset POWERON (1) | robocar v1 build x"
TICK = "I ({}) frame: jpeg=900 B luma mean=1 p5=1 p50=1 p95=1 | gain=1"
GOAL = (
    "I ({}) planner: Goal: {} | latency: 1200 ms | pose: {} | scene: 0/8 | "
    "loud: {}/12 dB | sound: 0/6 dB | floor: -60 dB | gate: . | still: {}/6 | why: W | "
    "step: 1/5 | spent: 1/400 req, 100 tok"
)


def converted(*lines: str, boot: int | None = None) -> tuple[dict, list[str]]:
    got = convert("\n".join(lines), "x", "x.txt", boot)
    return yaml.safe_load(got.yaml), got.notes


def events(doc: dict, kind: str) -> list[tuple[str, object]]:
    return [(e["at"], e[kind]) for e in doc["world"] if kind in e]


def test_the_backoff_s_missing_ticks_are_kept():
    doc, _ = converted(
        BOOT,
        TICK.format(5000),
        "W (5400) planner: gemini_backend_plan failed (ESP_FAIL) — forcing stop, "
        "backing off 2 extra period(s)",
        TICK.format(50004),
        "I (51000) robocar: Serial cmd: status",
    )
    assert events(doc, "console") == [("45996ms", "status")]
    assert doc["responses"] == [{"status": 200, "latency": "0s", "body": "{}"}]


def test_views_poses_and_sounds_come_from_the_decision_lines():
    doc, notes = converted(
        BOOT,
        TICK.format(5000),
        GOAL.format(6200, "stop", "C", 0, 0),
        TICK.format(20000),
        GOAL.format(21200, "drive", "L", 20, 9),
        TICK.format(35000),
        GOAL.format(36200, "stop", "-", 20, 0),
        TICK.format(50000),
        GOAL.format(51200, "stop", "L", 25, 0),
    )
    assert events(doc, "frame") == [
        ("0s", {"scene": "view-0", "pose": "C"}),
        ("15s", {"scene": "view-1", "pose": "L"}),
    ]
    # The latch holds one sound over several ticks; a louder one is another.
    assert events(doc, "sound") == [
        ("14s", {"peak_db": 20, "dur": "300ms"}),
        ("44s", {"peak_db": 25, "dur": "300ms"}),
    ]
    assert any("between poses" in n for n in notes)
    assert any("stand-in arguments" in n for n in notes)


def test_hands_free_and_mqtt_turns():
    doc, _ = converted(
        BOOT,
        TICK.format(5000),
        "I (12228) voice_turn: listen: vad clip=3228 ms preroll=1500 ms end=silence "
        "speech=16 frames floor=-60 dB",
        "I (12230) voice_turn: listen: window=6000 ms samples=1",
        "I (13700) voice_turn: listen: http done=1470 ms | before_post=2070 ms upload=1 B",
        "I (13701) voice_turn: listen: ignored (not addressed to robot) | hands-free",
        "I (18000) voice_turn: listen: window=4000 ms samples=1",
        "I (19000) voice_turn: listen: http done=999 ms | before_post=4300 ms upload=1 B",
        "E (19001) voice_turn: voice turn HTTP failed (status 503): x",
        "I (25000) voice_turn: listen: vad clip=2900 ms speech=2 frames (< 8) — too "
        "little speech, not sent",
    )
    assert [at for at, _ in events(doc, "speech")] == ["5s", "16940ms"]
    assert events(doc, "voice_turn") == [("8700ms", {"record_ms": 4000})]
    assert doc["voice_responses"] == [
        {"status": 200, "latency": "1471ms", "reply": "__IGNORE__"},
        {"status": 503, "latency": "1001ms"},
    ]
    turns = [e["voice_turn"] for e in doc["expect"] if "voice_turn" in e]
    assert turns[0] == {"count": 3}
    assert [t["outcome"] for t in turns[1:]] == ["ignored", "http_error", "dropped"]


def jpeg(rgb: tuple[int, int, int], size=(320, 240)) -> bytes:
    out = io.BytesIO()
    Image.new("RGB", size, rgb).save(out, "JPEG", quality=95)
    return out.getvalue()


def snap(data: bytes, crc: int | None = None, end: bool = True) -> list[str]:
    crc = binascii.crc32(data) if crc is None else crc
    lines = [f"SNAPBEGIN seq=1 len={len(data)} crc={crc:08x} w=320 h=240"]
    text = base64.b64encode(data).decode()
    lines += [f"SNAP {text[i : i + 64]}" for i in range(0, len(text), 64)]
    return [*lines, "SNAPEND seq=1 lines=1"] if end else lines


def test_a_damaged_dump_is_not_used():
    good = jpeg((90, 90, 90))
    lines = [BOOT, TICK.format(5000), *snap(good, crc=1), TICK.format(20000)]
    lines += [*snap(good, end=False), *snap(good)]
    [boot] = read_log("\n".join(lines))
    assert [t.snap for t in boot.ticks] == [None, good]
    assert sorted(boot.lost) == [
        "frame dump(s) cut short",
        "frame dump(s) failed the length or CRC check",
    ]


def test_the_thumbnail_weighs_rgb565_as_the_firmware_does():
    # A flat grey 100 truncates to 96, 100, 96: (77*96 + 150*100 + 29*96) >> 8.
    assert set(thumbnail(jpeg((100, 100, 100)))) == {98}
    with pytest.raises(CaptureError, match="is 80x60 at 1/8 scale, not 40x30"):
        thumbnail(jpeg((0, 0, 0), (640, 480)))
    with pytest.raises(CaptureError, match="not a readable JPEG"):
        thumbnail(b"\xff\xd8\xffx")


def test_boots_are_split_and_the_longest_is_taken():
    panic = "I (700) robocar: Boot: reset PANIC (4) | robocar v1 build x"
    lines = [TICK.format(900000), BOOT, TICK.format(5000), TICK.format(20000)]
    lines += [panic, TICK.format(5000), "I (6000) planner: Quest #1 noted (C): x"]
    doc, _ = converted(*lines)
    assert "config" not in doc and doc["duration"] == "29999ms"
    doc, notes = converted(*lines, boot=3)
    assert doc["config"] == {"attended_boot": False}
    assert notes == ["'Quest' line(s) not converted: 1"]
    _, notes = converted(*lines, boot=1)
    assert any("boot line missing" in n for n in notes)
    with pytest.raises(CaptureError, match="no boot 4"):
        converted(*lines, boot=4)


@pytest.mark.parametrize(
    ("text", "match"),
    [("hello", "no firmware log line"), (BOOT, "holds no planner tick")],
)
def test_a_log_with_nothing_to_convert_is_refused(text, match):
    with pytest.raises(CaptureError, match=match):
        convert(text, "x", "x.txt", None)


def test_the_command_writes_a_loadable_scenario_and_keeps_an_old_one(tmp_path, capsys):
    args = ["capture", str(LOG), "--id", "from-bench", "--twin-dir", str(tmp_path)]
    assert cli.main(args) == 0
    scenario = load_scenario(tmp_path / "scenarios" / "from-bench.yaml")
    frames = [e for e in scenario.world if e.kind == "frame"]
    assert all({"jpeg", "luma"} <= set(e.fields) for e in frames)
    assert cli.main(args) == 2
    assert "--force" in capsys.readouterr().err
    assert cli.main([*args, "--force"]) == 0


def test_a_picture_needs_its_thumbnail(tmp_path):
    cli.main(["capture", str(LOG), "--id", "a", "--twin-dir", str(tmp_path)])
    path = tmp_path / "scenarios" / "a.yaml"
    luma = tmp_path / "fixtures/a/snap-0.luma"
    luma.write_text("00" * 7)
    with pytest.raises(ScenarioError, match="holds 7 bytes, not 1200"):
        load_scenario(path)
    luma.write_text("no")
    with pytest.raises(ScenarioError, match="is not hex"):
        load_scenario(path)
    luma.unlink()
    with pytest.raises(ScenarioError, match="no file at"):
        load_scenario(path)


def test_a_capture_with_every_frame_dumped_can_run_live(tmp_path):
    cli.main(["capture", str(LOG), "--id", "a", "--twin-dir", str(tmp_path)])
    path = tmp_path / "scenarios" / "a.yaml"
    live = "live:\n  expect:\n    - goal: {kind: stop}\n"
    text = path.read_text() + live
    path.write_text(text)
    assert load_scenario(path).live_expect
    path.write_text(re.sub(r"jpeg: \S+snap-1.jpg, ", "", text))
    with pytest.raises(ScenarioError, match="a jpeg on every frame"):
        load_scenario(path)
