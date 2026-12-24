#!/usr/bin/env python3
"""Watch the robot on MQTT: keep every message in a file, print only what matters.

    mosquitto_sub -F %j -t 'robocar/#' ... | mqtt-watch.py OUT [--gap SECONDS]

`just robocar::watch` supplies the broker and login. OUT gets one JSON object per
message, as mosquitto_sub prints it, and is appended to. Printed, with the time:

    STATUS    the robocar/status line, when it differs from the last one
    ONLINE    the robot (re)connected to the broker
    OFFLINE   the broker gave up on the robot (its last will)
    SILENT    no robocar/status for --gap seconds (the robot sends one every 3 s)
    RESUMED   it is back
    EVENT     an error event (robocar/events), without its breadcrumbs

Anything else prints as `<topic> <payload>`, robocar/power only when the pack
state changes. robocar/logs goes to the file only: `just robocar::logs` shows it.
A `(retained)` message is the broker's copy, not proof that the robot is up.
Stdlib only.
"""

from __future__ import annotations

import argparse
import contextlib
import json
import os
import select
import sys
import time
from collections.abc import Callable
from pathlib import Path
from typing import BinaryIO

STATUS_TOPIC = "robocar/status"
POWER_TOPIC = "robocar/power"
EVENTS_TOPIC = "robocar/events"
LOG_TOPICS = "robocar/logs/"
PAYLOAD_MAX = 300


def as_object(text: str) -> dict:
    """The JSON object in text, or {} for anything else."""
    try:
        data = json.loads(text)
    except ValueError:
        return {}
    return data if isinstance(data, dict) else {}


class Watcher:
    """Turns messages and the passing of time into the lines to print."""

    def __init__(self, gap_s: float, now: float) -> None:
        self.gap_s = gap_s
        self.last_status = now
        self.silent = False
        self.facts: str | None = None
        self.power_state: str | None = None

    def tick(self, now: float) -> list[str]:
        if self.silent or now - self.last_status < self.gap_s:
            return []
        self.silent = True
        return [f"SILENT no {STATUS_TOPIC} for {self.gap_s:g} s"]

    def message(self, now: float, line: str) -> list[str]:
        """One line of `mosquitto_sub -F %j`."""
        msg = as_object(line)
        if "topic" not in msg:
            return [f"? {line}"]
        topic, payload = str(msg["topic"]), str(msg.get("payload") or "")
        retained = bool(msg.get("retain"))
        if topic == STATUS_TOPIC:
            return self._status(now, payload, retained)
        if topic.startswith(LOG_TOPICS):
            return []
        data = as_object(payload)
        if topic == EVENTS_TOPIC and "message" in data:
            level, release = data.get("level", "?"), data.get("release", "?")
            return [f"EVENT {level}: {data['message']} ({release})"]
        if topic == POWER_TOPIC and "state" in data:
            if data["state"] == self.power_state:
                return []
            self.power_state = data["state"]
        text = " ".join(payload.split())
        if len(text) > PAYLOAD_MAX:
            text = text[:PAYLOAD_MAX] + "..."
        return [f"{topic} {'(retained) ' if retained else ''}{text}"]

    def _status(self, now: float, payload: str, retained: bool) -> list[str]:
        link = as_object(payload).get("status")
        out = []
        if not retained and link != "offline":
            if self.silent:
                out.append(
                    f"RESUMED {STATUS_TOPIC} after {now - self.last_status:.0f} s"
                )
            self.silent = False
            self.last_status = now
        mark = "(retained) " if retained else ""
        if link in ("online", "offline"):
            out.append(f"{link.upper()} {mark}".rstrip())
        elif payload != self.facts:
            self.facts = payload
            out.append(f"STATUS {mark}{payload}")
        return out


def watch(
    receive: Callable[[float], bytes | None],
    sink: BinaryIO,
    say: Callable[[str], None],
    gap_s: float,
    clock: Callable[[], float] = time.monotonic,
) -> None:
    """Run until receive() returns None. It returns b"" when no line came in time."""
    watcher = Watcher(gap_s, clock())
    while (raw := receive(1.0)) is not None:
        lines = watcher.tick(clock())
        if raw:
            sink.write(raw)
            sink.flush()
            text = raw.decode("utf-8", errors="replace").rstrip("\r\n")
            lines += watcher.message(clock(), text)
        for line in lines:
            say(line)


def line_reader(fd: int) -> Callable[[float], bytes | None]:
    """receive() for watch(): the lines read from fd, then None."""
    buf = bytearray()

    def receive(timeout: float) -> bytes | None:
        if b"\n" not in buf:
            if not select.select([fd], [], [], timeout)[0]:
                return b""
            chunk = os.read(fd, 65536)
            if not chunk:
                return None
            buf.extend(chunk)
        head, newline, _ = buf.partition(b"\n")
        if not newline:
            return b""
        del buf[: len(head) + 1]
        return bytes(head + newline)

    return receive


def main() -> int:
    ap = argparse.ArgumentParser(description="Watch the robot's MQTT messages.")
    ap.add_argument("out", type=Path, help="file the full stream is appended to")
    ap.add_argument(
        "--gap", type=float, default=10, help="seconds without a status = silent"
    )
    args = ap.parse_args()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    print(f"Watching robocar/#, full stream in {args.out}", file=sys.stderr)

    def say(line: str) -> None:
        print(time.strftime("%H:%M:%S"), line, flush=True)

    with args.out.open("ab") as sink, contextlib.suppress(KeyboardInterrupt):
        watch(line_reader(sys.stdin.fileno()), sink, say, args.gap)
        print("the subscriber ended", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
