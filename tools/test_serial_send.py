"""Unit tests for serial-send.py (issue #1353).

Stdlib unittest only, so the pre-commit hook runs it with nothing but python3:

    python3 -m unittest tools/test_serial_send.py

pyserial is imported inside main(), so these tests load the script without it
and drive the reading logic with a scripted port on a fake clock.
"""

from __future__ import annotations

import contextlib
import importlib.util
import io
import sys
import unittest
from pathlib import Path

_SPEC = importlib.util.spec_from_file_location(
    "serial_send", Path(__file__).with_name("serial-send.py")
)
ss = importlib.util.module_from_spec(_SPEC)
assert _SPEC.loader is not None
sys.modules[_SPEC.name] = ss
_SPEC.loader.exec_module(ss)

READY = b"Command task started"


class FakeClock:
    def __init__(self) -> None:
        self.t = 0.0

    def __call__(self) -> float:
        return self.t


class ScriptedPort:
    """Hands out each (time, bytes) chunk once the clock has reached it.

    Every read advances the clock by one serial timeout (50 ms), as a real
    read with nothing waiting would.
    """

    def __init__(self, clock: FakeClock, chunks: list[tuple[float, bytes]]) -> None:
        self.clock = clock
        self.chunks = list(chunks)
        self.written = bytearray()

    @property
    def in_waiting(self) -> int:
        return sum(len(b) for t, b in self.chunks if t <= self.clock.t)

    def read(self, n: int) -> bytes:
        out = bytearray()
        while self.chunks and self.chunks[0][0] <= self.clock.t and len(out) < n:
            out += self.chunks.pop(0)[1]
        self.clock.t += 0.05
        return bytes(out)

    def write(self, data: bytes) -> int:
        self.written += data
        return len(data)

    def flush(self) -> None:
        pass


class WaitUntilReady(unittest.TestCase):
    def wait(self, chunks, timeout=20.0):
        clock = FakeClock()
        port = ScriptedPort(clock, chunks)
        ok = ss.wait_until_ready(
            port, READY, settle_s=1.0, timeout_s=timeout, clock=clock
        )
        return ok, clock.t

    def test_a_board_that_did_not_reset_is_ready_after_the_settle(self):
        ok, t = self.wait([(0.2, b"I (123) self_report: status: robot=robocar\n")])
        self.assertTrue(ok)
        self.assertLess(t, 1.2)

    def test_a_silent_board_is_ready_after_the_settle(self):
        ok, t = self.wait([])
        self.assertTrue(ok)
        self.assertLess(t, 1.2)

    def test_a_reset_waits_for_the_console(self):
        ok, t = self.wait(
            [
                (0.1, b"ESP-ROM:esp32s3-20210327\nrst:0x15 (USB_UART_CHIP_RESET)\n"),
                (0.8, b"I (310) main: Boot: reset usb (21) | robocar v0.2.39\n"),
                (4.0, b"I (4100) main: Command task started on core 0\n"),
            ]
        )
        self.assertTrue(ok)
        self.assertGreaterEqual(t, 4.0)

    def test_a_banner_alone_counts_as_a_reset(self):
        ok, t = self.wait(
            [
                (0.3, b"I (310) main: Boot: reset usb (21) | robocar v0.2.39\n"),
                (2.5, b"I (2600) main: Command task started on core 0\n"),
            ]
        )
        self.assertTrue(ok)
        self.assertGreaterEqual(t, 2.5)

    def test_a_ready_line_split_across_reads_is_found(self):
        ok, _ = self.wait(
            [
                (0.1, b"rst:0x15\n"),
                (2.0, b"I (2000) main: Command task st"),
                (2.1, b"arted on core 0\n"),
            ]
        )
        self.assertTrue(ok)

    def test_a_reset_that_never_reaches_the_console_times_out(self):
        ok, t = self.wait([(0.1, b"rst:0x15\n")], timeout=5.0)
        self.assertFalse(ok)
        self.assertGreaterEqual(t, 5.0)
        self.assertLess(t, 5.2)


class StdinLines(unittest.TestCase):
    def test_lines_are_stripped_and_blank_lines_dropped(self):
        stream = io.StringIO("gemini auth abc123\r\n\n  \nmqtt\n")
        self.assertEqual(ss.stdin_lines(stream), ["gemini auth abc123", "mqtt"])


class SendLines(unittest.TestCase):
    def send(self, lines):
        clock = FakeClock()
        port = ScriptedPort(clock, [])
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            ss.send_lines(port, lines, quiet_s=0.1, max_s=0.5, clock=clock)
        return port.written, out.getvalue()

    def test_a_secret_line_is_sent_but_never_printed(self):
        written, printed = self.send([("gemini auth s3cret", False), ("gemini", True)])
        self.assertEqual(written, b"gemini auth s3cret\ngemini\n")
        self.assertNotIn("s3cret", printed)
        self.assertIn("> (line not echoed)", printed)
        self.assertIn("> gemini", printed)


if __name__ == "__main__":
    unittest.main()
