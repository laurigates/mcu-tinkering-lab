"""The MQTT session against a real Mosquitto, for what a fake cannot show."""

import json
import shutil
import socket
import subprocess
import time

import paho.mqtt.client as mqtt
import pytest
from paho.mqtt.enums import CallbackAPIVersion

from teuvo_concierge.app import STATUS_TOPIC, Broker
from teuvo_concierge.config import Endpoint

pytestmark = pytest.mark.skipif(
    shutil.which("mosquitto") is None, reason="needs mosquitto (CI installs it)"
)
REQUEST = {
    "req_id": "r1",
    "device_id": "a1",
    "category": "sound",
    "summary": "A horn",
    "lang": "fi",
}


def until(condition, seconds=10):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if result := condition():
            return result
        time.sleep(0.05)
    raise AssertionError("timed out")


@pytest.fixture
def port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        number = s.getsockname()[1]
    # Without a config file it listens on loopback only and lets anybody in.
    # Ubuntu's AppArmor profile keeps it from reading one outside /etc/mosquitto.
    process = subprocess.Popen(["mosquitto", "-p", str(number)])

    def listening():
        with socket.socket() as s:
            return s.connect_ex(("127.0.0.1", number)) == 0

    until(listening)
    yield number
    process.terminate()
    process.wait(10)


@pytest.fixture
def robot(port):
    """A robot that remembers the last payload of each topic."""
    client = mqtt.Client(CallbackAPIVersion.VERSION2, client_id="robot")
    client.seen = {}
    client.on_message = lambda _c, _u, m: client.seen.__setitem__(m.topic, m.payload)
    client.on_connect = lambda c, *_: c.subscribe(
        [(STATUS_TOPIC, 1), ("teuvo/a1/#", 1)]
    )
    client.connect("127.0.0.1", port)
    client.loop_start()
    yield client
    client.disconnect()
    client.loop_stop()


def start(port) -> Broker:
    broker = Broker(Endpoint("127.0.0.1", port, None, None, False))
    broker.client.loop_start()
    until(broker.connected_again.is_set)
    return broker


def requests(broker: Broker) -> list[bytes]:
    """Take what arrived, unacknowledged. The service's own retained status
    arrives too, since `teuvo/+/status` matches it."""
    taken = []
    while not broker.received.empty():
        message = broker.received.get()
        if message.topic.endswith("/request"):
            taken.append(message.payload)
    return taken


def crash(broker: Broker) -> None:
    """Drop the connection as a killed process does, with no DISCONNECT."""
    broker.client._sock.shutdown(socket.SHUT_RDWR)  # ty: ignore
    broker.client.loop_stop()


def test_an_unhandled_request_comes_again_after_a_crash(desk, port, robot):
    first = start(port)
    until(lambda: robot.seen.get(STATUS_TOPIC) == b"online")
    robot.publish("teuvo/a1/upgrade/request", json.dumps(REQUEST), qos=1)
    until(lambda: requests(first))
    crash(first)  # received, never handled, so never acknowledged
    until(lambda: robot.seen[STATUS_TOPIC] == b"offline")

    second = start(port)

    def handled():
        second.handle_received(desk.service)
        return desk.store.pending_requests()

    assert [r["req_id"] for r in until(handled)] == ["r1"]
    second.stop()
    until(lambda: robot.seen[STATUS_TOPIC] == b"offline")

    third = start(port)
    time.sleep(0.5)
    assert requests(third) == []  # acknowledged this time
    third.stop()


def test_a_request_sent_while_the_service_is_down_is_queued(port, robot):
    start(port).stop()
    robot.publish("teuvo/a1/upgrade/request", b"{}", qos=1).wait_for_publish(5)
    again = start(port)
    until(lambda: requests(again) == [b"{}"])
    again.stop()
