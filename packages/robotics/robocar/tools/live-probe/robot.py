"""Send a play session's tool calls to the real robot over MQTT (issue #1208).

`play.py --robot` uses this instead of its stub. Every action becomes a line the
serial console already has (`docs/firmware/console-and-mqtt.md`), published to
the robot's command topic, so the firmware's own limits stay in charge:

  * `drive` sends movement words only. They reach the wheels through
    `dispatch_movement()` and `reactive_controller_manual()`, behind the obstacle
    and cliff reflexes. The firmware holds one word for `REACTIVE_MANUAL_TTL_MS`,
    so a longer drive repeats it and a dead link stops the robot by itself.
  * `look` sends `servo pan|tilt`, a head lease the executor applies.
  * `sound` sends `sound <clip>`.

Play lines go out at QoS 0: a movement that could not be sent now must not be
delivered late. `mqtt_command.c` refuses all of this on a robot without broker
credentials, so `RobotLink.start()` reads the robot's status line first and
fails there instead of starting a game that cannot move.

The limits and topics are read out of the firmware headers, not retyped.
"""

from __future__ import annotations

import contextlib
import re
import threading
import time
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any
from urllib.parse import urlsplit

MAIN_DIR = Path(__file__).resolve().parents[2] / "main"

# Tool direction -> the movement word mqtt_command.c accepts. Turns are the
# on-the-spot rotations; clockwise seen from above is to Teuvo's right.
DRIVE_WORDS = {
    "forward": "forward",
    "backward": "backward",
    "turn_left": "rotate_ccw",
    "turn_right": "rotate_cw",
    "stop": "stop",
}
DRIVE_MIN_S = 0.2
DRIVE_MAX_S = 2.0
DRIVE_DEFAULT_S = 1.0

STATUS_TIMEOUT_S = 10.0  # the robot publishes its status every 3 s
CONNECT_TIMEOUT_S = 5.0


class RobotError(RuntimeError):
    """The robot cannot be played with; the message says why."""


# --------------------------------------------------------------------------
# What the firmware says
# --------------------------------------------------------------------------


@dataclass(frozen=True)
class Firmware:
    command_topic: str
    status_topic: str
    manual_ttl_s: float
    head_ttl_s: float
    pan_limits: tuple[int, int]
    tilt_limits: tuple[int, int]
    plan_requests: int


def _define(source: str, name: str) -> str:
    m = re.search(rf'^#define\s+{name}\s+"?([^"\s]+?)[uU]?"?(?:\s|$)', source, re.M)
    if not m:
        raise SystemExit(f"firmware headers: no #define {name}")
    return m.group(1)


def read_firmware(main_dir: Path = MAIN_DIR) -> Firmware:
    def header(name: str) -> str:
        return (main_dir / name).read_text(encoding="utf-8")

    config, reactive = header("config.h"), header("reactive_controller.h")
    servo, budget = header("servo_controller.h"), header("plan_budget.h")

    def limits(axis: str) -> tuple[int, int]:
        return (
            int(_define(servo, f"SERVO_{axis}_LIMIT_MIN_DEFAULT")),
            int(_define(servo, f"SERVO_{axis}_LIMIT_MAX_DEFAULT")),
        )

    return Firmware(
        command_topic=_define(config, "MQTT_COMMAND_TOPIC"),
        status_topic=_define(config, "MQTT_STATUS_TOPIC"),
        manual_ttl_s=int(_define(reactive, "REACTIVE_MANUAL_TTL_MS")) / 1000,
        head_ttl_s=int(_define(reactive, "REACTIVE_HEAD_HOLD_TTL_MS")) / 1000,
        pan_limits=limits("PAN"),
        tilt_limits=limits("TILT"),
        plan_requests=int(_define(budget, "PLAN_BUDGET_MAX_REQUESTS_DEFAULT")),
    )


def command_access(payload: str) -> str | None:
    """`full` or `read-only` from a status facts line, None from anything else
    (the `online` and last-will messages share the topic)."""
    m = re.search(r"\bmqtt_commands=(full|read-only)\b", payload)
    return m.group(1) if m else None


# --------------------------------------------------------------------------
# Tool calls to console lines (pure: the clock and the send are passed in)
# --------------------------------------------------------------------------


def _number(value: Any) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    return float(value) if abs(value) < 1e6 else None  # also drops nan and inf


def parse_drive(args: Mapping[str, Any]) -> tuple[str, float]:
    """`(movement word, seconds)`; ValueError with a text the model can act on."""
    direction = args.get("direction")
    if not isinstance(direction, str) or direction not in DRIVE_WORDS:
        raise ValueError(
            f"unknown direction {direction!r}; one of {', '.join(DRIVE_WORDS)}"
        )
    if direction == "stop":
        return "stop", 0.0
    seconds = _number(args.get("seconds", DRIVE_DEFAULT_S))
    if seconds is None:
        raise ValueError("seconds must be a number")
    return DRIVE_WORDS[direction], min(max(seconds, DRIVE_MIN_S), DRIVE_MAX_S)


class RobotBody:
    """Tool calls in, console lines out. `tick()` keeps a drive and the head
    alive past the firmware's own time limits, and ends the drive on time."""

    def __init__(
        self, send: Callable[[str], bool], clips: list[str], firmware: Firmware
    ) -> None:
        self._send = send
        self._clips = clips
        self._fw = firmware
        self._word: str | None = None
        self._drive_until = 0.0
        self._drive_sent = 0.0
        self._head: tuple[int, int] | None = None
        self._head_sent = 0.0

    def tool(self, name: str, args: Mapping[str, Any], now: float) -> dict[str, Any]:
        if name == "wait":
            return {"ok": True}
        if name == "look":
            return self._look(args, now)
        if name == "drive":
            return self._drive(args, now)
        if name == "sound":
            clip = args.get("name")
            if clip not in self._clips:
                return _fail(f"unknown sound {clip!r}; one of {self._clips}")
            return self._sent(self._send(f"sound {clip}"), played=clip)
        return _fail(f"unknown tool {name!r}")

    def tick(self, now: float) -> None:
        if self._word is not None:
            if now >= self._drive_until:
                self.stop()
            elif now - self._drive_sent >= self._fw.manual_ttl_s / 2:
                if self._send(self._word):
                    self._drive_sent = now
                else:  # the firmware's time limit stops the wheels
                    self._word = None
        if (
            self._head is not None
            and now - self._head_sent >= self._fw.head_ttl_s * 2 / 3
        ):
            self._send_head(self._head, now)

    def stop(self) -> None:
        """Stop a drive in progress. Sends nothing when there is none."""
        if self._word is not None:
            self._word = None
            self._send("stop")

    def _look(self, args: Mapping[str, Any], now: float) -> dict[str, Any]:
        pan, tilt = _number(args.get("pan_deg")), _number(args.get("tilt_deg"))
        if pan is None or tilt is None:
            return _fail("pan_deg and tilt_deg must be numbers")
        # The firmware refuses an angle outside its limits, so clamp and report.
        pan_lo, pan_hi = self._fw.pan_limits
        tilt_lo, tilt_hi = self._fw.tilt_limits
        head = (
            round(min(max(pan, pan_lo), pan_hi)),
            round(min(max(tilt, tilt_lo), tilt_hi)),
        )
        sent = self._send_head(head, now)
        self._head = head if sent else None
        return self._sent(sent, pan_deg=head[0], tilt_deg=head[1])

    def _send_head(self, head: tuple[int, int], now: float) -> bool:
        self._head_sent = now
        pan_ok = self._send(f"servo pan {head[0]}")
        return self._send(f"servo tilt {head[1]}") and pan_ok

    def _drive(self, args: Mapping[str, Any], now: float) -> dict[str, Any]:
        try:
            word, seconds = parse_drive(args)
        except ValueError as err:
            return _fail(str(err))
        sent = self._send(word)
        if word == "stop" or not sent:
            self._word = None
        else:
            self._word, self._drive_until, self._drive_sent = word, now + seconds, now
        # Sent is all that is known here: a reflex may be holding the wheels.
        return self._sent(
            sent,
            seconds=seconds,
            note="sent; an obstacle or an edge may hold the wheels, check the next image",
        )

    @staticmethod
    def _sent(sent: bool, **fields: Any) -> dict[str, Any]:
        return {"ok": True, **fields} if sent else _fail("no connection to the robot")


def _fail(error: str) -> dict[str, Any]:
    return {"ok": False, "error": error}


# --------------------------------------------------------------------------
# The robot's own voice and planner during play
# --------------------------------------------------------------------------


def takeover_lines() -> list[str]:
    """Quiet the robot's own mind: without this it answers the child in its own
    Live session, and its planner drives between play's movements. A request
    ceiling of 1 trips the planner's spend fuse, which holds a stop goal."""
    return ["voice vad off", "voice live stop", "plan requests 1"]


def restored_plan_requests(asked: int | None, firmware: Firmware) -> int:
    """The ceiling to put back. An explicit 0 is kept: it means no ceiling."""
    return firmware.plan_requests if asked is None else asked


def release_lines(plan_requests: int) -> list[str]:
    return [
        "stop",
        f"plan requests {plan_requests}",
        "plan resume",
        "voice vad on",
    ]


# --------------------------------------------------------------------------
# The MQTT link
# --------------------------------------------------------------------------


def broker_address(uri: str) -> tuple[str, int]:
    """Host and port of `ROBOCAR_MQTT_URI`, in the form `just robocar::cmd` takes."""
    parts = urlsplit(uri if "://" in uri else f"mqtt://{uri}")
    try:
        port = parts.port or 1883
    except ValueError:  # not a number, or out of range
        port = None
    if parts.scheme != "mqtt" or not parts.hostname or port is None:
        raise RobotError("ROBOCAR_MQTT_URI must look like mqtt://<host>[:<port>]")
    return parts.hostname, port


class RobotLink:
    """The paho client: connect, check the robot, take over, send, release."""

    def __init__(
        self, env: Mapping[str, str], firmware: Firmware, plan_requests: int
    ) -> None:
        names = ("ROBOCAR_MQTT_URI", "ROBOCAR_MQTT_USER", "ROBOCAR_MQTT_PASSWORD")
        missing = [n for n in names if not env.get(n)]
        if missing:
            raise RobotError(f"--robot needs {', '.join(missing)}")
        import paho.mqtt.client as mqtt

        self._fw = firmware
        self._plan_requests = plan_requests
        self._address = broker_address(env["ROBOCAR_MQTT_URI"])
        self._connected = threading.Event()
        self._status = threading.Event()
        self._access: str | None = None
        self._status_at = 0.0
        self._refused: str | None = None
        self._taken = False
        self._client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
        self._client.username_pw_set(
            env["ROBOCAR_MQTT_USER"], env["ROBOCAR_MQTT_PASSWORD"]
        )
        self._client.on_connect = self._on_connect
        self._client.on_message = self._on_message

    def _on_connect(self, client, _userdata, _flags, reason_code, _properties) -> None:
        if reason_code.is_failure:
            self._refused = str(reason_code)
        else:
            client.subscribe(self._fw.status_topic, qos=1)
        self._connected.set()

    def _on_message(self, _client, _userdata, msg) -> None:
        # The retained copy is there even when the robot is off.
        if msg.retain:
            return
        payload = msg.payload.decode("utf-8", "replace")
        access = command_access(payload)
        if access is not None:
            self._access, self._status_at = access, time.monotonic()
            self._status.set()
        elif '"online"' in payload and self._taken:
            # A reboot restores the robot's own voice and planner. After a plain
            # reconnect these lines change nothing.
            for line in takeover_lines():
                self._publish(line, qos=1)

    def _publish(self, line: str, qos: int) -> Any:
        return self._client.publish(self._fw.command_topic, line, qos=qos)

    def start(self) -> None:
        """Blocks until the robot has answered and is quiet. RobotError if not."""
        host, port = self._address
        try:
            self._client.connect(host, port, keepalive=15)
        except OSError as err:
            raise RobotError(f"cannot reach the MQTT broker: {err}") from err
        self._client.loop_start()
        if not self._connected.wait(CONNECT_TIMEOUT_S):
            raise RobotError("the MQTT broker did not answer")
        if self._refused:
            raise RobotError(f"the MQTT broker refused the login: {self._refused}")
        if not self._status.wait(STATUS_TIMEOUT_S):
            raise RobotError(
                f"no status from the robot in {STATUS_TIMEOUT_S:.0f} s; is it on and on WiFi?"
            )
        if self._access != "full":
            raise RobotError(
                "the robot takes MQTT commands read-only; set its broker login with "
                "`mqtt auth <user> <pass>` on the serial console and reboot it"
            )
        self._taken = True
        self._send_reliably(takeover_lines())

    def send(self, line: str) -> bool:
        """One play line, now or not at all. False when the robot has gone quiet."""
        if time.monotonic() - self._status_at > STATUS_TIMEOUT_S:
            return False
        return self._publish(line, qos=0).rc == 0

    def _send_reliably(self, lines: list[str]) -> None:
        for line in lines:
            info = self._publish(line, qos=1)
            # Raises when not connected or not queued: reported just below.
            with contextlib.suppress(RuntimeError, ValueError):
                info.wait_for_publish(timeout=3)
            if not info.is_published():
                raise RobotError(f"the broker did not take `{line}`")

    def close(self) -> None:
        """Stop the wheels and give the robot its own mind back."""
        try:
            if self._taken:
                self._taken = False
                self._send_reliably(release_lines(self._plan_requests))
        finally:
            self._client.disconnect()
            self._client.loop_stop()
