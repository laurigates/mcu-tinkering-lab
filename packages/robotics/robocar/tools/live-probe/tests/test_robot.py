"""Offline tests for robot.py: tool calls to console lines, and the firmware
facts they rest on. No broker and no robot."""

from __future__ import annotations

import re

import play
import pytest
import robot

FW = robot.Firmware(
    command_topic="c",
    status_topic="s",
    manual_ttl_s=1.0,
    head_ttl_s=30.0,
    pan_limits=(-60, 60),
    tilt_limits=(-30, 30),
    plan_requests=500,
)


class Wire:
    def __init__(self) -> None:
        self.lines: list[str] = []
        self.up = True

    def __call__(self, line: str) -> bool:
        if self.up:
            self.lines.append(line)
        return self.up

    def take(self) -> list[str]:
        out, self.lines = self.lines, []
        return out


@pytest.fixture
def wire():
    return Wire()


@pytest.fixture
def body(wire):
    return robot.RobotBody(wire, ["horn", "bell"], FW)


# --- the firmware's side ---------------------------------------------------


def test_firmware_facts_are_read_from_the_headers():
    fw = robot.read_firmware()
    assert fw.command_topic == "robocar/commands"
    assert fw.status_topic == "robocar/status"
    assert fw.manual_ttl_s > 0 and fw.head_ttl_s > fw.manual_ttl_s
    assert fw.pan_limits[0] < 0 < fw.pan_limits[1]
    assert fw.tilt_limits[0] < 0 < fw.tilt_limits[1]
    assert fw.plan_requests > 1


def test_a_missing_define_fails_loudly():
    with pytest.raises(SystemExit, match="NOPE"):
        robot._define("#define OTHER 1\n", "NOPE")


def test_every_drive_word_is_a_movement_word_the_firmware_accepts():
    source = (robot.MAIN_DIR / "mqtt_command.c").read_text(encoding="utf-8")
    table = re.search(r"words\[\] = \{(.*?)\};", source, re.S)
    assert table is not None
    assert set(robot.DRIVE_WORDS.values()) <= set(re.findall(r'"(\w+)"', table[1]))


def test_command_access_reads_only_the_facts_line():
    assert robot.command_access("wifi=up mqtt_commands=full live=on") == "full"
    assert robot.command_access("x mqtt_commands=read-only live=on") == "read-only"
    assert robot.command_access('{"status":"online","timestamp":1}') is None


# --- drive -----------------------------------------------------------------


def test_drive_repeats_inside_the_ttl_and_stops_on_time(body, wire):
    assert body.tool("drive", {"direction": "forward", "seconds": 1.2}, 10.0)["ok"]
    assert wire.take() == ["forward"]
    body.tick(10.3)
    assert wire.take() == []
    body.tick(10.5)
    body.tick(11.0)
    assert wire.take() == ["forward", "forward"]
    body.tick(11.2)
    assert wire.take() == ["stop"]
    body.tick(12.0)
    assert wire.take() == []


def test_turns_rotate_on_the_spot(body, wire):
    body.tool("drive", {"direction": "turn_left"}, 0.0)
    body.tool("drive", {"direction": "turn_right"}, 0.1)
    assert wire.take() == ["rotate_ccw", "rotate_cw"]


@pytest.mark.parametrize(("asked", "driven"), [(60, 2.0), (0, 0.2), (-5, 0.2)])
def test_drive_time_is_bounded(body, asked, driven):
    result = body.tool("drive", {"direction": "backward", "seconds": asked}, 0.0)
    assert result["seconds"] == driven


@pytest.mark.parametrize(
    "args",
    [
        {},
        {"direction": "F"},
        {"direction": ["forward"]},
        {"direction": "forward\nplan resume"},
        {"direction": "forward", "seconds": "2"},
        {"direction": "forward", "seconds": float("nan")},
    ],
)
def test_bad_drive_sends_nothing(body, wire, args):
    assert body.tool("drive", args, 0.0)["ok"] is False
    assert wire.lines == []


def test_drive_stop_ends_the_repeat(body, wire):
    body.tool("drive", {"direction": "forward", "seconds": 2}, 0.0)
    assert body.tool("drive", {"direction": "stop"}, 0.1)["ok"]
    body.tick(0.9)
    assert wire.take() == ["forward", "stop"]


def test_stop_is_silent_when_nothing_is_driving(body, wire):
    body.stop()
    assert wire.lines == []


def test_a_lost_link_ends_the_drive_and_is_reported(body, wire):
    body.tool("drive", {"direction": "forward", "seconds": 2}, 0.0)
    wire.take()
    wire.up = False
    body.tick(0.6)
    wire.up = True
    body.tick(0.8)  # back up: the old drive must not resume
    assert wire.take() == []
    wire.up = False
    assert body.tool("drive", {"direction": "forward"}, 1.0)["ok"] is False
    wire.up = True
    body.tick(1.6)
    assert wire.take() == []


# --- look and sound --------------------------------------------------------


def test_look_clamps_to_the_firmware_limits_and_says_so(body, wire):
    result = body.tool("look", {"pan_deg": -90, "tilt_deg": 12.4}, 0.0)
    assert result == {"ok": True, "pan_deg": -60, "tilt_deg": 12}
    assert wire.take() == ["servo pan -60", "servo tilt 12"]


def test_look_is_renewed_before_the_head_lease_ends(body, wire):
    body.tool("look", {"pan_deg": 0, "tilt_deg": -30}, 0.0)
    wire.take()
    body.tick(19.0)
    assert wire.take() == []
    body.tick(20.0)
    assert wire.take() == ["servo pan 0", "servo tilt -30"]


def test_a_sound_name_of_the_wrong_type_is_refused(body, wire):
    assert body.tool("sound", {"name": ["bell"]}, 0.0)["ok"] is False
    assert wire.lines == []


def test_look_needs_both_numbers(body, wire):
    assert body.tool("look", {"pan_deg": 10}, 0.0)["ok"] is False
    assert wire.lines == []


def test_sound_takes_only_known_clips(body, wire):
    assert body.tool("sound", {"name": "bell"}, 0.0)["ok"]
    assert body.tool("sound", {"name": "bell; F"}, 0.0)["ok"] is False
    assert wire.take() == ["sound bell"]


def test_wait_and_unknown_tools_send_nothing(body, wire):
    assert body.tool("wait", {}, 0.0)["ok"]
    assert body.tool("plan", {}, 0.0)["ok"] is False
    assert wire.lines == []


def test_look_tool_declares_the_firmware_limits():
    fw = robot.read_firmware()
    decls = {d.name: d for d in play.play_tools(["horn"])[0].function_declarations}
    props = decls["look"].parameters.properties
    assert (props["pan_deg"].minimum, props["pan_deg"].maximum) == fw.pan_limits
    assert (props["tilt_deg"].minimum, props["tilt_deg"].maximum) == fw.tilt_limits


# --- link set-up -----------------------------------------------------------


def test_release_undoes_the_takeover():
    assert "plan requests 1" in robot.takeover_lines()
    lines = robot.release_lines(300)
    assert lines[0] == "stop"
    assert lines.index("plan requests 300") < lines.index("plan resume")
    assert "voice vad on" in lines


@pytest.mark.parametrize(
    ("uri", "address"),
    [
        ("mqtt://broker.lan", ("broker.lan", 1883)),
        ("mqtt://10.0.0.2:1884", ("10.0.0.2", 1884)),
        ("broker.lan:1885", ("broker.lan", 1885)),
    ],
)
def test_broker_address(uri, address):
    assert robot.broker_address(uri) == address


def test_broker_address_refuses_other_schemes():
    with pytest.raises(robot.RobotError, match="mqtt://"):
        robot.broker_address("mqtts://broker.lan")


@pytest.mark.parametrize("uri", ["mqtt://b:notaport", "mqtt://b:99999"])
def test_broker_address_refuses_a_bad_port(uri):
    with pytest.raises(robot.RobotError, match="mqtt://"):
        robot.broker_address(uri)


@pytest.mark.parametrize(("asked", "restored"), [(None, 500), (0, 0), (300, 300)])
def test_restored_ceiling_keeps_an_explicit_zero(asked, restored):
    # `plan requests 0` means no ceiling in the firmware.
    assert robot.restored_plan_requests(asked, FW) == restored


def test_link_names_the_missing_settings():
    with pytest.raises(robot.RobotError, match="USER, ROBOCAR_MQTT_PASSWORD"):
        robot.RobotLink({"ROBOCAR_MQTT_URI": "mqtt://b"}, FW, 500)
