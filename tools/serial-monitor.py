#!/usr/bin/env python3
"""Serial monitor that also takes input: print what the board sends, send what you type.

Usage: serial-monitor.py PORT [BAUD] [--s3-reset]

Every line typed on a terminal is sent to the board with a trailing LF, so the
serial console's commands (`gemini auth ...`, `mqtt broker ...`, `snap`) work
from here. With stdin not a terminal (piped, or run by an agent) it only reads.
`--s3-reset` pulses DTR/RTS first, the ESP32-S3 USB-Serial-JTAG reset into the
app. Ctrl-C (or Ctrl-D on an empty line) ends it. Needs pyserial (run through
`uvx --from pyserial`).
"""

import argparse
import signal
import sys
import threading
import time

import serial


def forward_stdin(port: serial.Serial, stop: threading.Event) -> None:
    """Send each typed line to the board until EOF."""
    for line in sys.stdin:
        if stop.is_set():
            return
        port.write(line.rstrip("\r\n").encode() + b"\n")
        port.flush()
    stop.set()


def main() -> int:
    ap = argparse.ArgumentParser(description="Serial monitor that also takes input.")
    ap.add_argument("port")
    ap.add_argument("baud", nargs="?", type=int, default=115200)
    ap.add_argument(
        "--s3-reset", action="store_true", help="pulse DTR/RTS to reset an ESP32-S3"
    )
    args = ap.parse_args()

    signal.signal(signal.SIGINT, lambda *_: sys.exit(0))
    port = serial.Serial(args.port, args.baud, timeout=0.2)
    if args.s3_reset:
        port.dtr = False
        port.rts = True
        time.sleep(0.1)
        port.rts = False
        port.dtr = True
        time.sleep(0.1)
        port.dtr = False

    stop = threading.Event()
    interactive = sys.stdin.isatty()
    print(
        f"Monitoring {args.port} @ {args.baud} baud — "
        + ("type a line and Enter to send it; " if interactive else "")
        + "Ctrl-C to stop",
        file=sys.stderr,
    )
    if interactive:
        threading.Thread(target=forward_stdin, args=(port, stop), daemon=True).start()

    try:
        while not stop.is_set():
            data = port.read(4096)
            if data:
                sys.stdout.buffer.write(data)
                sys.stdout.buffer.flush()
    except serial.SerialException:
        print("\nDevice disconnected", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
