# /// script
# requires-python = ">=3.12"
# dependencies = ["paho-mqtt==2.2.0"]
# ///
"""Push a dev build to an untethered robocar over WiFi (ADR-046, issue #956).

    uv run tools/ota-dev.py build/robocar.bin

Serves the image from this machine, publishes `ota dev <url> <sha256>` on
robocar/commands, and follows robocar/ota/status until the robot has confirmed
the build or gone back to the one before it. `just robocar::ota-dev` builds
first and supplies the environment: ROBOCAR_MQTT_URI, ROBOCAR_MQTT_USER and
ROBOCAR_MQTT_PASSWORD.

MQTT goes through paho rather than mosquitto_pub and mosquitto_sub, so the
broker password stays in this process: the push takes minutes, and those tools
would need it in a file or on their argv all that time (#1353).
"""

from __future__ import annotations

import argparse
import contextlib
import hashlib
import http.server
import json
import os
import queue
import socket
import sys
import threading
import time
from collections.abc import Callable, Iterator
from pathlib import Path
from urllib.parse import urlsplit

COMMAND_TOPIC = "robocar/commands"
STATUS_TOPIC = "robocar/status"
OTA_TOPIC = "robocar/ota/status"
# main/ota_dev_core.h: OTA_DEV_URL_MAX and OTA_DEV_SHA_TAG_LEN.
URL_MAX = 54
SHA_TAG_LEN = 16

SUBSCRIBE_TIMEOUT_S = 10
START_TIMEOUT_S = 20
# The download, two boots and the firmware's five-minute trial deadline.
OUTCOME_TIMEOUT_S = 600

HINTS = {
    "not_allowed": "run `mqtt ota on` once on the serial console",
    "running_image_unconfirmed": "the robot is still trying out its current build; "
    "wait for a minute of uptime and push again",
    "busy": "an update is already under way; `ota` on the console says which",
    "connect": "the robot could not reach this machine; check the firewall and the subnet",
}


class PushError(Exception):
    """The push ended without the new build confirmed; the message says why."""


def broker_address(uri: str) -> tuple[str, int]:
    """Host and port of an mqtt:// URI."""
    parts = urlsplit(uri)
    if parts.scheme != "mqtt" or not parts.hostname:
        raise PushError(f"ROBOCAR_MQTT_URI must be mqtt://<host>[:<port>], not {uri!r}")
    return parts.hostname, parts.port or 1883


def lan_address(broker: tuple[str, int]) -> str:
    """This machine's address on the route to the broker, which the robot
    reaches as well. A UDP connect() sends nothing."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.connect(broker)
        return s.getsockname()[0]


def command_line(url: str, sha256: str) -> str:
    if len(url) > URL_MAX:
        raise PushError(f"URL longer than the firmware takes ({URL_MAX}): {url}")
    return f"ota dev {url} {sha256}"


@contextlib.contextmanager
def serve(image: bytes) -> Iterator[int]:
    """Serve @p image, and nothing else, on a free port; yields the port."""

    class Handler(http.server.BaseHTTPRequestHandler):
        def do_GET(self) -> None:
            if self.path != "/robocar.bin":
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", "application/octet-stream")
            self.send_header("Content-Length", str(len(image)))
            self.end_headers()
            self.wfile.write(image)

        def log_message(self, format: str, *args: object) -> None:
            pass

    server = http.server.ThreadingHTTPServer(("", 0), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        yield server.server_address[1]
    finally:
        server.shutdown()
        server.server_close()


@contextlib.contextmanager
def mqtt_session(
    broker: tuple[str, int], user: str, password: str
) -> Iterator[tuple[queue.Queue[str | None], Callable[[str], None]]]:
    """Subscribed to both status topics: lines of `<topic> <payload>`, with None
    once the broker has refused the login, and a function that sends a command."""
    import paho.mqtt.client as mqtt  # here, so the unit tests need only the stdlib

    lines: queue.Queue[str | None] = queue.Queue()
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    client.username_pw_set(user, password)

    def on_connect(client, _userdata, _flags, reason_code, _properties) -> None:
        if reason_code.is_failure:
            lines.put(None)
        else:
            client.subscribe([(STATUS_TOPIC, 1), (OTA_TOPIC, 1)])

    def on_message(_client, _userdata, message) -> None:
        payload = message.payload.decode("utf-8", errors="replace")
        lines.put(f"{message.topic} {payload}")

    def send(command: str) -> None:
        client.publish(COMMAND_TOPIC, command, qos=1).wait_for_publish(
            SUBSCRIBE_TIMEOUT_S
        )

    client.on_connect = on_connect
    client.on_message = on_message
    client.connect(*broker)
    client.loop_start()
    try:
        yield lines, send
    finally:
        client.disconnect()
        client.loop_stop()


def next_message(
    lines: queue.Queue[str | None], deadline: float
) -> tuple[str, dict] | None:
    """The next message as (topic, payload), or None at the deadline. The status
    topic also carries the self-report's plain facts line, which reads as {}."""
    while True:
        try:
            line = lines.get(timeout=max(0.0, deadline - time.monotonic()))
        except queue.Empty:
            return None
        if line is None:
            raise PushError("the broker refused the login")
        topic, _, payload = line.partition(" ")
        try:
            data = json.loads(payload)
        except ValueError:
            data = {}
        if isinstance(data, dict):
            return topic, data


def wait_until_online(lines: queue.Queue[str | None]) -> None:
    """The robot's retained status arrives as soon as the subscription stands,
    so this also makes sure no later message is missed."""
    deadline = time.monotonic() + SUBSCRIBE_TIMEOUT_S
    while (message := next_message(lines, deadline)) is not None:
        topic, data = message
        if topic == STATUS_TOPIC:
            if data.get("status") == "offline":
                raise PushError("the robot is offline")
            return
    raise PushError(f"nothing on {STATUS_TOPIC}: the robot has not been on this broker")


def follow(
    lines: queue.Queue[str | None],
    sha_tag: str,
    say: Callable[[str], None] = print,
    start_timeout_s: float = START_TIMEOUT_S,
    outcome_timeout_s: float = OUTCOME_TIMEOUT_S,
) -> None:
    """Return once the build is confirmed; raise PushError for anything else."""
    deadline = time.monotonic() + start_timeout_s
    started = False
    while (message := next_message(lines, deadline)) is not None:
        topic, data = message
        # A line the firmware could not parse is refused without a hash.
        if topic != OTA_TOPIC or data.get("sha") not in (sha_tag, ""):
            continue
        status, reason = data.get("status"), data.get("reason", "")
        if status == "failed":
            hint = HINTS.get(reason)
            raise PushError(
                f"refused or failed: {reason}" + (f" ({hint})" if hint else "")
            )
        if status == "rolled_back":
            raise PushError(
                "the build was not confirmed; the robot is back on the previous one"
            )
        if status == "confirmed":
            say("confirmed: the robot runs the new build")
            return
        if not started:
            started = True
            deadline = time.monotonic() + outcome_timeout_s
        if status == "rebooting":
            say("rebooting; the build is confirmed after a minute with MQTT up")
        else:
            say(str(status))
    if started:
        raise PushError(
            "no outcome in time; the robot may be on a build without dev OTA"
        )
    raise PushError(
        "the robot did not react: its firmware predates `ota dev`, or MQTT is read-only "
        "(`mqtt` on the serial console shows the mode)"
    )


def push(image_path: Path) -> None:
    broker = broker_address(os.environ["ROBOCAR_MQTT_URI"])
    image = image_path.read_bytes()
    sha256 = hashlib.sha256(image).hexdigest()
    login = os.environ["ROBOCAR_MQTT_USER"], os.environ["ROBOCAR_MQTT_PASSWORD"]
    with serve(image) as port, mqtt_session(broker, *login) as (lines, send):
        wait_until_online(lines)
        url = f"http://{lan_address(broker)}:{port}/robocar.bin"
        print(
            f"pushing {image_path.name} ({len(image)} bytes, sha256 {sha256[:SHA_TAG_LEN]})"
        )
        send(command_line(url, sha256))
        follow(lines, sha256[:SHA_TAG_LEN])


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Push a dev build to the robot over WiFi."
    )
    parser.add_argument("image", type=Path, help="the app image, build/robocar.bin")
    args = parser.parse_args()
    try:
        push(args.image)
    except (PushError, OSError, RuntimeError) as err:
        print(f"ota-dev: {err}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130
    return 0


if __name__ == "__main__":
    sys.exit(main())
