"""Sound events (ADR-045 step 1): the scenario keys, the assertions, and that
their names are the firmware's."""

import re
from pathlib import Path

import pytest
from robocar_twin.assertions import evaluate
from robocar_twin.scenario import SOUND_CLASSES, ScenarioError, load_scenario

MAIN = Path(__file__).resolve().parents[3] / "main"

BODY = """\
seed: 1
duration: 60s
config: {config}
world:
  - {{at: 0s, frame: {{scene: room}}}}
  - {{at: 5s, {event}}}
models: {{planner: inline}}
default: {{status: 200, call: stop}}
expect:
  - {expect}
"""


@pytest.fixture
def load(write_scenario):
    def _load(
        event="sound_event: {class: dog, score: 900, dur: 1s}",
        config="{}",
        expect="sound_event: {count: 0}",
    ):
        body = BODY.format(event=event, config=config, expect=expect)
        return load_scenario(write_scenario("sound", body))

    return _load


def test_events_in_protocol_form(load):
    assert load().world[1].to_protocol() == {
        "t": "sound_event",
        "at_ms": 5000,
        "class": "dog",
        "score": 900,
        "dur_ms": 1000,
    }
    alarm = load("alarm: {pattern: t3, band: 3100, dur: 30s}").world[1]
    assert alarm.to_protocol() == {
        "t": "alarm",
        "at_ms": 5000,
        "pattern": "t3",
        "band": 3100,
        "peak_db": 30,
        "dur_ms": 30000,
    }


@pytest.mark.parametrize(
    ("written", "sent"),
    [("on", "on"), ("off", "off"), ('"on"', "on"), ("shadow", "shadow")],
)
def test_mode_survives_yaml_booleans(load, written, sent):
    s = load(config=f"{{sound_events: {written}}}")
    assert s.protocol_lines()[0]["sound_events"] == sent


def test_mode_is_left_to_the_twin_when_not_given(load):
    assert "sound_events" not in load().protocol_lines()[0]


@pytest.mark.parametrize(
    ("kwargs", "match"),
    [
        ({"event": "sound_event: {class: cat, score: 1, dur: 1s}"}, "class"),
        ({"event": "sound_event: {class: dog, score: 1001, dur: 1s}"}, "permille"),
        ({"event": "alarm: {pattern: t5, band: 3100, dur: 1s}"}, "pattern"),
        ({"event": "alarm: {pattern: t3, band: 1000, dur: 1s}"}, "band"),
        ({"config": "{sound_events: loud}"}, "sound_events"),
        ({"expect": "sound_event: {acts: shout}"}, "acts"),
        ({"expect": "alarm: {edge: pulse}"}, "edge"),
        ({"expect": "sound_window: {verdict: open}"}, "verdict"),
        ({"expect": "sound_state: {wheels_held: 1}"}, "wheels_held"),
    ],
)
def test_validation(load, kwargs, match):
    with pytest.raises(ScenarioError, match=match):
        load(**kwargs)


def test_state_is_free_before_the_first_record(load):
    s = load(expect="sound_state_at: {at: 10s, wheels_held: false}")
    held = {
        "t": "sound_state",
        "at_ms": 9000,
        "wheels_held": True,
        "speech_withheld": False,
        "drive_withheld": False,
    }
    assert evaluate(s, [])[0].passed
    assert not evaluate(s, [held])[0].passed


def test_class_names_are_the_firmwares():
    text = (MAIN / "sound_event_core.c").read_text(encoding="utf-8")
    rules = re.findall(r'\[SOUND_\w+\] = \{"(\w+)"', text)
    assert (*rules, "self") == SOUND_CLASSES
