"""Unit tests for ota-dev.py (ADR-046). Stdlib only, no broker:

python3 -m unittest packages/robotics/robocar/tools/test_ota_dev.py
"""

from __future__ import annotations

import importlib.util
import json
import queue
import re
import sys
import unittest
import urllib.error
import urllib.request
from pathlib import Path

_HERE = Path(__file__).parent
_SPEC = importlib.util.spec_from_file_location("ota_dev", _HERE / "ota-dev.py")
od = importlib.util.module_from_spec(_SPEC)
assert _SPEC.loader is not None
sys.modules[_SPEC.name] = od
_SPEC.loader.exec_module(od)

TAG = "0011223344556677"


def lines(*messages: tuple[str, dict] | str | None) -> queue.Queue:
    q: queue.Queue = queue.Queue()
    for m in messages:
        q.put(m if m is None or isinstance(m, str) else f"{m[0]} {json.dumps(m[1])}")
    return q


def ota(status: str, sha: str = TAG, **extra: str) -> tuple[str, dict]:
    return od.OTA_TOPIC, {"status": status, "sha": sha, **extra}


class Follow(unittest.TestCase):
    def run_follow(self, *messages) -> list[str]:
        said: list[str] = []
        od.follow(
            lines(*messages), TAG, said.append, start_timeout_s=0, outcome_timeout_s=0
        )
        return said

    def test_confirmed_build(self) -> None:
        said = self.run_follow(ota("downloading"), ota("rebooting"), ota("confirmed"))
        self.assertEqual(len(said), 3)
        self.assertIn("confirmed", said[-1])

    def test_ignores_other_images_and_topics(self) -> None:
        self.run_follow(
            ota("failed", sha="ffffffffffffffff", reason="connect"),
            (od.STATUS_TOPIC, {"status": "failed", "sha": TAG}),
            (
                od.OTA_TOPIC,
                {"status": "failed", "reason": "ESP_FAIL", "version": "0.2.40"},
            ),
            "robocar/ota/status not json",
            ota("confirmed"),
        )

    def test_failures_say_what_to_do(self) -> None:
        for message, text in (
            (ota("failed", reason="not_allowed"), "mqtt ota on"),
            (ota("failed", reason="sha_mismatch"), "sha_mismatch"),
            (ota("failed", sha="", reason="usage"), "usage"),
            (ota("rolled_back"), "previous one"),
            (None, "mosquitto_sub ended"),
        ):
            with self.subTest(text), self.assertRaisesRegex(od.PushError, text):
                self.run_follow(message)

    def test_silence_before_and_after_the_start(self) -> None:
        with self.assertRaisesRegex(od.PushError, "did not react"):
            self.run_follow()
        with self.assertRaisesRegex(od.PushError, "no outcome"):
            self.run_follow(ota("downloading"))


class Online(unittest.TestCase):
    def test_states(self) -> None:
        od.wait_until_online(lines((od.STATUS_TOPIC, {"status": "online"})))
        od.wait_until_online(lines(f"{od.STATUS_TOPIC} i2c_peripherals=ok wifi=up"))
        with self.assertRaisesRegex(od.PushError, "offline"):
            od.wait_until_online(lines((od.STATUS_TOPIC, {"status": "offline"})))


class Pieces(unittest.TestCase):
    def test_broker_address(self) -> None:
        self.assertEqual(
            od.broker_address("mqtt://192.0.2.1:1884"), ("192.0.2.1", 1884)
        )
        self.assertEqual(od.broker_address("mqtt://broker.lan"), ("broker.lan", 1883))
        for bad in ("192.0.2.1:1883", "mqtts://h", ""):
            with self.assertRaises(od.PushError):
                od.broker_address(bad)

    def test_url_limit(self) -> None:
        # The longest IPv4 address and port fit.
        url = "http://255.255.255.255:65535/robocar.bin"
        self.assertEqual(od.command_line(url, "ab"), f"ota dev {url} ab")
        with self.assertRaises(od.PushError):
            od.command_line("http://" + "a" * od.URL_MAX, "ab")

    def test_limits_match_the_firmware(self) -> None:
        header = (_HERE.parent / "main" / "ota_dev_core.h").read_text()
        for name, value in (("URL_MAX", od.URL_MAX), ("SHA_TAG_LEN", od.SHA_TAG_LEN)):
            found = re.search(rf"#define OTA_DEV_{name} (\d+)", header)
            assert found is not None
            self.assertEqual(int(found[1]), value)

    def test_serves_only_the_image(self) -> None:
        with od.serve(b"\xe9image") as port:
            base = f"http://127.0.0.1:{port}"
            with urllib.request.urlopen(f"{base}/robocar.bin") as r:
                self.assertEqual(r.read(), b"\xe9image")
                self.assertEqual(r.headers["Content-Length"], "6")
            with self.assertRaises(urllib.error.HTTPError):
                urllib.request.urlopen(f"{base}/credentials.h")


if __name__ == "__main__":
    unittest.main()
