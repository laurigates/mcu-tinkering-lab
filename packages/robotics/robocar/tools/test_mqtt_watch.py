"""Unit tests for mqtt-watch.py: what is printed, and when silence is called.

Stdlib unittest only:

    python3 -m unittest packages/robotics/robocar/tools/test_mqtt_watch.py
"""

from __future__ import annotations

import importlib.util
import io
import json
import os
import re
import sys
import unittest
from pathlib import Path

_HERE = Path(__file__).resolve().parent
_SPEC = importlib.util.spec_from_file_location("mqtt_watch", _HERE / "mqtt-watch.py")
assert _SPEC is not None and _SPEC.loader is not None
mw = importlib.util.module_from_spec(_SPEC)
sys.modules[_SPEC.name] = mw
_SPEC.loader.exec_module(mw)

STATUS = "robocar/status"
FACTS = "robot=robocar version=0.2.33 wifi=ok camera=ok"


def line(topic: str, payload: str | dict, retain: int = 0) -> str:
    """One message as `mosquitto_sub -F %j` prints it."""
    if isinstance(payload, dict):
        payload = json.dumps(payload)
    return json.dumps(
        {
            "tst": "2026-01-02T03:04:05.000000Z+0000",
            "topic": topic,
            "qos": 0,
            "retain": retain,
            "payloadlen": len(payload),
            "payload": payload,
        }
    )


class Filter(unittest.TestCase):
    def setUp(self):
        self.watcher = mw.Watcher(gap_s=10, now=0)

    def say(self, now, *args, **kwargs):
        return self.watcher.message(now, line(*args, **kwargs))

    def test_the_first_status_prints_and_a_repeat_does_not(self):
        self.assertEqual(self.say(1, STATUS, FACTS), [f"STATUS {FACTS}"])
        self.assertEqual(self.say(4, STATUS, FACTS), [])

    def test_a_changed_status_prints(self):
        self.say(1, STATUS, FACTS)
        changed = FACTS.replace("camera=ok", "camera=fail")
        self.assertEqual(self.say(4, STATUS, changed), [f"STATUS {changed}"])

    def test_each_reconnect_prints_and_does_not_repeat_the_facts(self):
        self.say(1, STATUS, FACTS)
        for t in (2, 5):
            online = {"status": "online", "timestamp": t}
            self.assertEqual(self.say(t, STATUS, online), ["ONLINE"])
            self.assertEqual(self.say(t, STATUS, FACTS), [])

    def test_the_console_log_goes_to_the_file_only(self):
        self.assertEqual(self.say(1, "robocar/logs/console", "I (1) a\nE (2) b"), [])

    def test_an_error_event_prints_its_message_without_the_breadcrumbs(self):
        event = {
            "level": "error",
            "release": "robocar@0.2.33",
            "message": "reset: BROWNOUT",
            "breadcrumbs": [{"message": "drive"}] * 32,
        }
        self.assertEqual(
            self.say(1, "robocar/events", event),
            ["EVENT error: reset: BROWNOUT (robocar@0.2.33)"],
        )

    def test_power_prints_on_a_state_change_not_on_each_voltage(self):
        def power(now, mv, state):
            return self.say(now, "robocar/power", {"pack_mv": mv, "state": state})

        self.assertEqual(len(power(1, 7421, "ok")), 1)
        self.assertEqual(power(11, 7418, "ok"), [])
        self.assertEqual(len(power(21, 6600, "low")), 1)

    def test_a_shutdown_on_the_power_topic_always_prints(self):
        shutdown = {"event": "shutdown", "reason": "button", "pack_mv": 7000}
        for t in (1, 2):
            self.assertEqual(len(self.say(t, "robocar/power", shutdown)), 1)

    def test_other_topics_print_on_one_line(self):
        self.assertEqual(
            self.say(1, "robocar/commands", "servo pan 20"),
            ["robocar/commands servo pan 20"],
        )
        out = self.say(2, "robocar/new", "a\nb" + "x" * 1000)
        self.assertEqual(len(out), 1)
        self.assertNotIn("\n", out[0])
        self.assertLess(len(out[0]), 350)

    def test_a_line_that_is_not_a_message_is_shown(self):
        self.assertEqual(self.watcher.message(1, "oops"), ["? oops"])


class Silence(unittest.TestCase):
    def setUp(self):
        self.watcher = mw.Watcher(gap_s=10, now=0)

    def status(self, now, payload=FACTS, retain=0):
        return self.watcher.message(now, line(STATUS, payload, retain))

    def test_silence_is_called_once_and_resume_says_how_long(self):
        self.status(3)
        self.assertEqual(self.watcher.tick(12.9), [])
        self.assertEqual(self.watcher.tick(13), [f"SILENT no {STATUS} for 10 s"])
        self.assertEqual(self.watcher.tick(20), [])
        self.assertEqual(self.status(45), [f"RESUMED {STATUS} after 42 s"])
        self.assertEqual(self.watcher.tick(46), [])
        self.assertEqual(len(self.watcher.tick(55)), 1)

    def test_a_robot_that_never_reports_is_silent(self):
        self.assertEqual(len(self.watcher.tick(10)), 1)

    def test_the_brokers_retained_copy_is_not_the_robot(self):
        self.assertEqual(self.status(1, retain=1), [f"STATUS (retained) {FACTS}"])
        self.assertEqual(len(self.watcher.tick(10)), 1)
        self.assertEqual(self.status(12, retain=1), [])
        self.assertEqual(self.status(13), [f"RESUMED {STATUS} after 13 s"])

    def test_the_last_will_is_not_the_robot(self):
        self.status(1)
        self.watcher.tick(11)
        will = {"status": "offline", "timestamp": 0}
        self.assertEqual(self.status(30, will), ["OFFLINE"])
        self.assertEqual(self.watcher.tick(31), [])

    def test_other_topics_do_not_count(self):
        self.status(1)
        self.watcher.message(9, line("robocar/commands", "plan"))
        self.assertEqual(len(self.watcher.tick(11)), 1)


class Run(unittest.TestCase):
    def test_writes_every_line_and_prints_the_few(self):
        """Fake input: (time it arrives, line), then the end of the stream."""
        feed = [
            (0.5, line(STATUS, FACTS)),
            (1.0, line("robocar/logs/console", "I (1) a")),
            (15.0, line(STATUS, FACTS)),
            (16.0, None),
        ]
        now = [0.0]

        def receive(timeout):
            if feed[0][0] > now[0] + timeout:
                now[0] += timeout
                return b""
            now[0], text = feed.pop(0)
            return None if text is None else text.encode() + b"\n"

        sink, said = io.BytesIO(), []
        messages = [text for _, text in feed if text]
        mw.watch(receive, sink, said.append, gap_s=10, clock=lambda: now[0])
        self.assertEqual(sink.getvalue().decode().splitlines(), messages)
        self.assertEqual(
            said,
            [
                f"STATUS {FACTS}",
                f"SILENT no {STATUS} for 10 s",
                f"RESUMED {STATUS} after 14 s",
            ],
        )


class LineReader(unittest.TestCase):
    def test_joins_partial_reads_and_ends_with_none(self):
        read_fd, write_fd = os.pipe()
        self.addCleanup(os.close, read_fd)
        receive = mw.line_reader(read_fd)
        self.assertEqual(receive(0), b"")
        os.write(write_fd, b"one\ntw")
        self.assertEqual(receive(1), b"one\n")
        self.assertEqual(receive(0), b"")
        os.write(write_fd, b"o\n")
        self.assertEqual(receive(1), b"two\n")
        os.close(write_fd)
        self.assertIsNone(receive(1))


class Firmware(unittest.TestCase):
    def test_topics_match_the_firmware(self):
        config = (_HERE.parent / "main" / "config.h").read_text()
        defines = dict(re.findall(r'#define (\w+_TOPIC\w*) "([^"]+)"', config))
        self.assertEqual(mw.STATUS_TOPIC, defines["MQTT_STATUS_TOPIC"])
        self.assertEqual(mw.POWER_TOPIC, defines["POWER_MQTT_TOPIC"])
        self.assertEqual(mw.EVENTS_TOPIC, defines["EVENT_REPORT_TOPIC"])
        self.assertEqual(mw.LOG_TOPICS, defines["MQTT_LOG_TOPIC_BASE"] + "/")


if __name__ == "__main__":
    unittest.main()
