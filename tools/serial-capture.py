#!/usr/bin/env python3
"""Record a board's CSV telemetry stream, or its raw console, to a file.

Usage: serial-capture.py PORT SECONDS OUT [--hz HZ]
       serial-capture.py PORT SECONDS OUT --send "log dump" --until "log end"
       serial-capture.py PORT SECONDS OUT --raw [--reset] [--send T:LINE ...]

Sends `stream on HZ`, keeps the header line (starting with --header-prefix)
and every row with as many numeric fields as the header for SECONDS, then
sends `stream off`. With --send it sends that command instead and reads until
a line starting with --until, failing if none arrives within SECONDS (for a
dump the board prints once, such as balancebot's `log dump`). Other lines (CLI
replies, boot notes) go to stderr.

--raw keeps every byte the board prints for SECONDS and sends nothing of its
own. --reset resets an ESP32-S3 first and drops what it printed before that,
so the file starts with the boot log. Each --send T:LINE sends LINE T seconds
in and marks it in the file (`>>> [T s] LINE`), so never send a secret. It ends
on time whatever the port does: one that disappears (a reset can take the USB
device away) is marked `!!!` and reopened when it is back. Exits 1 when
nothing was received, a line was not sent or the port stayed away.

Needs pyserial (run through `uvx --from pyserial`).
"""

from __future__ import annotations

import argparse
import contextlib
import sys
import time
from collections.abc import Callable
from dataclasses import dataclass, field
from pathlib import Path
from typing import BinaryIO, NamedTuple

import serial


def is_row(line: str, ncols: int) -> bool:
    fields = line.split(",")
    if len(fields) != ncols:
        return False
    try:
        for f in fields:
            float(f)
    except ValueError:
        return False
    return True


class Send(NamedTuple):
    at: float
    line: str


def parse_send(text: str, seconds: float) -> Send:
    """A --raw `T:LINE`; LINE may hold colons."""
    at, _, line = text.partition(":")
    try:
        send = Send(float(at), line)
    except ValueError:
        raise ValueError(f"--send {text!r}: want T:LINE with --raw") from None
    if not line:
        raise ValueError(f"--send {text!r}: no line to send")
    if not 0 <= send.at < seconds:
        raise ValueError(f"--send {text!r}: not within the {seconds:g} s captured")
    return send


@dataclass
class RawResult:
    received: int = 0
    unsent: list[Send] = field(default_factory=list)
    lost: bool = False


def reset_s3(port: serial.Serial, sleep: Callable[[float], None]) -> None:
    """The USB-Serial-JTAG reset into the app (as tools/serial-monitor.py),
    dropping what was printed before it."""
    port.dtr = False
    port.rts = True
    sleep(0.1)
    port.read(port.in_waiting or 1)
    port.rts = False
    port.dtr = True
    sleep(0.1)
    port.dtr = False


def capture_raw(
    first: serial.Serial,
    reopen: Callable[[], serial.Serial],
    out: BinaryIO,
    seconds: float,
    sends: list[Send],
    reset: bool,
    clock: Callable[[], float],
    sleep: Callable[[float], None],
) -> RawResult:
    """Copy the port to `out` for `seconds`, sending each line when it is due.

    pyserial raises OSError, or its subclass SerialException, for a port that
    is gone; it is then reopened until the end.
    """
    port: serial.Serial | None = first
    result = RawResult(unsent=sorted(sends, key=lambda s: s.at))
    at_line_start = True
    start = clock()

    def note(text: str) -> None:
        nonlocal at_line_start
        out.write(("" if at_line_start else "\n").encode() + f"{text}\n".encode())
        out.flush()
        at_line_start = True

    if reset:
        # A port lost during the reset fails again on the first read below.
        try:
            reset_s3(first, sleep)
        except OSError as e:
            note(f"!!! reset interrupted: {e}")
        start = clock()

    while (now := clock() - start) < seconds:
        if port is None:
            try:
                port = reopen()
            except OSError:
                sleep(0.1)
                continue
            note(f"!!! [{now:.1f} s] serial port back")
        try:
            while result.unsent and result.unsent[0].at <= now:
                port.write(result.unsent[0].line.encode() + b"\n")
                note(f">>> [{now:.1f} s] {result.unsent.pop(0).line}")
            data = port.read(port.in_waiting or 1)
        except OSError as e:
            note(f"!!! [{now:.1f} s] serial port lost: {e}")
            with contextlib.suppress(OSError):
                port.close()
            port = None
            sleep(0.1)
            continue
        if data:
            out.write(data)
            out.flush()
            result.received += len(data)
            at_line_start = data.endswith(b"\n")

    result.lost = port is None
    if port is not None:
        # Closing waits for unsent output, which a hung board never takes.
        # Not only OSError: pyserial lets termios.error through here.
        with contextlib.suppress(Exception):
            port.reset_output_buffer()
        with contextlib.suppress(OSError):
            port.close()
    return result


def raw_main(args: argparse.Namespace, sends: list[Send]) -> int:
    def open_port() -> serial.Serial:
        return serial.Serial(args.port, 115200, timeout=0.05, write_timeout=0.5)

    try:
        port = open_port()
    except serial.SerialException as e:
        print(f"ERROR: {e}", file=sys.stderr)
        return 1
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("wb") as out:
        result = capture_raw(
            port,
            open_port,
            out,
            args.seconds,
            sends,
            args.reset,
            clock=time.monotonic,
            sleep=time.sleep,
        )

    print(f"{result.received} bytes in {args.seconds:g} s -> {args.out}")
    problems = [f"not sent: {s.line!r} (due at {s.at:g} s)" for s in result.unsent]
    if result.lost:
        problems.append("the port disappeared and did not come back")
    if not result.received:
        problems.append("the board printed nothing")
    for problem in problems:
        print(f"ERROR: {problem}", file=sys.stderr)
    return 1 if problems else 0


def main() -> int:
    ap = argparse.ArgumentParser(
        description="Record a CSV telemetry stream, or the raw console."
    )
    ap.add_argument("port")
    ap.add_argument("seconds", type=float)
    ap.add_argument("out", type=Path)
    ap.add_argument("--hz", type=int, default=100, help="stream rate to request")
    ap.add_argument(
        "--header-prefix", default="t_ms,", help="how the header line starts"
    )
    ap.add_argument(
        "--send",
        action="append",
        default=[],
        help="command to send instead of `stream on`; no `stream off` after. "
        "With --raw: T:LINE, send LINE T seconds in (repeatable)",
    )
    ap.add_argument("--until", help="stop at a line starting with this (needs --send)")
    ap.add_argument("--raw", action="store_true", help="keep everything printed")
    ap.add_argument(
        "--reset", action="store_true", help="reset an ESP32-S3 first (needs --raw)"
    )
    args = ap.parse_args()
    if args.raw:
        if args.until:
            ap.error("--until does not go with --raw")
        try:
            sends = [parse_send(s, args.seconds) for s in args.send]
        except ValueError as e:
            ap.error(str(e))
        return raw_main(args, sends)
    if args.reset:
        ap.error("--reset needs --raw")
    if len(args.send) > 1:
        ap.error("--send more than once needs --raw")
    if args.until and not args.send:
        ap.error("--until needs --send")

    try:
        port = serial.Serial(args.port, 115200, timeout=0.05)
    except serial.SerialException as e:
        print(f"ERROR: {e}", file=sys.stderr)
        return 1

    header = None
    rows: list[str] = []
    with port:
        time.sleep(0.05)
        port.reset_input_buffer()
        command = args.send[0] if args.send else f"stream on {args.hz}"
        port.write(command.encode() + b"\n")
        buf = b""
        start = time.monotonic()
        end = start + args.seconds
        done = False
        while not done and time.monotonic() < end:
            buf += port.read(port.in_waiting or 1)
            *lines, buf = buf.split(b"\n")
            for raw in lines:
                line = raw.decode(errors="replace").strip()
                if not line:
                    continue
                if args.until and line.startswith(args.until):
                    done = True
                    break
                if line.startswith(args.header_prefix):
                    header = line
                elif header is not None and is_row(line, header.count(",") + 1):
                    rows.append(line)
                else:
                    print(line, file=sys.stderr)
        # A capture ended by --until took less than the timeout.
        elapsed = round(time.monotonic() - start, 1) if done else args.seconds
        if not args.send:
            port.write(b"stream off\n")
        port.flush()

    if header is None:
        print(
            "ERROR: no telemetry header seen; is the firmware running?", file=sys.stderr
        )
        return 1
    if args.until and not done:
        print(
            f"ERROR: no '{args.until}' line within {args.seconds:g} s; "
            f"{len(rows)} rows read, not saved",
            file=sys.stderr,
        )
        return 1
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(header + "\n" + "".join(r + "\n" for r in rows))
    print(f"{len(rows)} rows in {elapsed:g} s -> {args.out}")
    return 0 if rows else 1


if __name__ == "__main__":
    sys.exit(main())
