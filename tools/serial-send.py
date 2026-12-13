#!/usr/bin/env python3
"""Send CLI lines to a USB CDC serial console and print what comes back.

Usage: serial-send.py [--stdin] [--wait-ready TEXT] PORT [LINE ...]

Each LINE is sent with a trailing LF. After each one the reply is read until
the port has been quiet for --quiet seconds, or --max seconds have passed, so
a board streaming telemetry still returns. Needs pyserial (run through
`uvx --from pyserial`).

A line that carries a secret goes on stdin with --stdin, never on the command
line, where `ps` shows it (issue #1353). Stdin lines are sent first and are
never printed:

    printf 'gemini auth %s\\n' "$GEMINI_API_KEY" | serial-send.py --stdin PORT gemini

Opening the port can reset some boards. With --wait-ready TEXT, the script
reads for --settle seconds first; if that shows a reset (the ROM banner or the
firmware's boot banner), it waits until TEXT appears before sending.
"""

from __future__ import annotations

import argparse
import sys
import time
from collections.abc import Callable, Iterable
from typing import IO, Protocol

# What a reset prints in its first second: the ESP32 ROM, then the robocar
# firmware's own banner (main.c log_boot_banner()).
RESET_MARKERS = (b"ESP-ROM:", b"rst:0x", b"Boot: reset")


class Port(Protocol):
    @property
    def in_waiting(self) -> int: ...

    def read(self, size: int = 1) -> bytes: ...

    def write(self, data: bytes) -> int | None: ...

    def flush(self) -> None: ...


Clock = Callable[[], float]


def read_reply(
    port: Port, quiet_s: float, max_s: float, clock: Clock = time.monotonic
) -> bytes:
    """Read until the port is quiet for quiet_s, or max_s has passed."""
    out = bytearray()
    start = last = clock()
    while True:
        now = clock()
        if now - last >= quiet_s or now - start >= max_s:
            return bytes(out)
        chunk = port.read(port.in_waiting or 1)
        if chunk:
            out += chunk
            last = clock()


def wait_until_ready(
    port: Port,
    ready: bytes,
    settle_s: float,
    timeout_s: float,
    clock: Clock = time.monotonic,
) -> bool:
    """Return True once the console can take a line.

    Reads for settle_s. A board that printed no reset marker in that time was
    already running and is ready. One that did is ready when `ready` appears;
    False if it has not within timeout_s of opening.
    """
    seen = bytearray()
    start = clock()
    reset = False
    while True:
        now = clock()
        if ready in seen:
            return True
        if not reset and any(m in seen for m in RESET_MARKERS):
            reset = True
        if now - start >= timeout_s:
            return False
        if not reset and now - start >= settle_s:
            return True
        seen += port.read(port.in_waiting or 1)


def stdin_lines(stream: IO[str]) -> list[str]:
    """The non-blank lines of stream, without their line endings."""
    return [line.strip() for line in stream if line.strip()]


def send_lines(
    port: Port,
    lines: Iterable[tuple[str, bool]],
    quiet_s: float,
    max_s: float,
    clock: Clock = time.monotonic,
) -> None:
    """Send each (line, echo) and print the reply; a line with echo False is
    sent but never printed."""
    for line, echo in lines:
        print(f"> {line}" if echo else "> (line not echoed)")
        port.write(line.encode() + b"\n")
        port.flush()
        reply = read_reply(port, quiet_s, max_s, clock)
        sys.stdout.write(reply.decode(errors="replace"))
        if reply and not reply.endswith(b"\n"):
            sys.stdout.write("\n")
        sys.stdout.flush()


def main() -> int:
    ap = argparse.ArgumentParser(
        description="Send CLI lines to a USB CDC serial console."
    )
    ap.add_argument("port")
    ap.add_argument("lines", nargs="*")
    ap.add_argument("--baud", type=int, default=115200, help="ignored by USB CDC")
    ap.add_argument(
        "--quiet", type=float, default=0.4, help="seconds of silence ending a reply"
    )
    ap.add_argument("--max", type=float, default=3.0, help="longest wait for one reply")
    ap.add_argument(
        "--no-echo",
        action="store_true",
        help="do not print the command-line lines sent either",
    )
    ap.add_argument(
        "--stdin",
        action="store_true",
        help="send the lines on stdin first, unprinted (for a line with a secret)",
    )
    ap.add_argument(
        "--wait-ready",
        metavar="TEXT",
        help="if opening the port reset the board, wait for TEXT before sending",
    )
    ap.add_argument(
        "--settle", type=float, default=1.0, help="seconds to watch for a reset"
    )
    ap.add_argument(
        "--ready-timeout",
        type=float,
        default=20.0,
        help="longest wait for --wait-ready TEXT after a reset",
    )
    args = ap.parse_args()

    lines = [(line, False) for line in stdin_lines(sys.stdin)] if args.stdin else []
    lines += [(line, not args.no_echo) for line in args.lines]
    if not lines:
        ap.error("no lines to send")

    import serial  # pyserial; imported here so the tests run without it

    try:
        port = serial.Serial(args.port, args.baud, timeout=0.05)
    except serial.SerialException as e:
        print(f"ERROR: {e}", file=sys.stderr)
        return 1
    with port:
        if args.wait_ready:
            if not wait_until_ready(
                port, args.wait_ready.encode(), args.settle, args.ready_timeout
            ):
                print(
                    f"ERROR: the board reset and did not print {args.wait_ready!r} "
                    f"within {args.ready_timeout:g} s; nothing sent",
                    file=sys.stderr,
                )
                return 1
        else:
            # Drop whatever the board printed before we connected.
            time.sleep(0.05)
        port.reset_input_buffer()
        send_lines(port, lines, args.quiet, args.max)
    return 0


if __name__ == "__main__":
    sys.exit(main())
