"""Unit tests for serial-capture.py: the CSV mode, and --raw (timing, sends, reset).

Stdlib unittest only, so the pre-commit hook runs it with nothing but python3:

    python3 -m unittest tools/test_serial_capture.py

pyserial is replaced by a stub module, and the clock by a fake one.
"""

from __future__ import annotations

import contextlib
import importlib.util
import io
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest import mock

_SPEC = importlib.util.spec_from_file_location(
    "serial_capture", Path(__file__).with_name("serial-capture.py")
)
assert _SPEC is not None and _SPEC.loader is not None
sc = importlib.util.module_from_spec(_SPEC)
sys.modules[_SPEC.name] = sc


class FakeSerialException(OSError):
    """pyserial's SerialException is an IOError too."""


_STUB = types.ModuleType("serial")
_STUB.SerialException = FakeSerialException  # type: ignore[attr-defined]
with mock.patch.dict(sys.modules, {"serial": _STUB}):
    _SPEC.loader.exec_module(sc)


class FakeClock:
    def __init__(self) -> None:
        self.t = 0.0

    def __call__(self) -> float:
        return self.t

    def sleep(self, seconds: float) -> None:
        self.t += seconds


class Board:
    """A board on a fake clock: prints each (time, bytes) chunk when it is due,
    and has no port at all during the `away` spans."""

    def __init__(self, clock, chunks=(), away=(), replies=None) -> None:
        self.clock = clock
        self.chunks = list(chunks)
        self.away = list(away)
        self.replies = replies or {}
        self.written: list[tuple[float, bytes]] = []
        self.lines: list[tuple[str, bool]] = []
        self.opened = 0

    def gone(self) -> bool:
        return any(a <= self.clock.t < b for a, b in self.away)

    def open(self) -> FakePort:
        if self.gone():
            raise FakeSerialException("no such device")
        self.opened += 1
        return FakePort(self)


class FakePort:
    def __init__(self, board: Board) -> None:
        self.board = board

    def __enter__(self) -> FakePort:
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

    def _check(self) -> None:
        if self.board.gone():
            raise FakeSerialException("device not configured")

    @property
    def in_waiting(self) -> int:
        self._check()
        now = self.board.clock.t
        return sum(len(b) for t, b in self.board.chunks if t <= now)

    def read(self, n: int = 1) -> bytes:
        self._check()
        out = bytearray()
        chunks = self.board.chunks
        while chunks and chunks[0][0] <= self.board.clock.t and len(out) < n:
            out += chunks.pop(0)[1]
        self.board.clock.t += 0.05
        return bytes(out)

    def write(self, data: bytes) -> int:
        self._check()
        now = self.board.clock.t
        self.board.written.append((now, data))
        if data in self.board.replies:
            self.board.chunks.append((now, self.board.replies[data]))
        return len(data)

    def __setattr__(self, name: str, value: object) -> None:
        if name in ("dtr", "rts"):
            self.board.lines.append((name, bool(value)))
        object.__setattr__(self, name, value)

    def flush(self) -> None: ...

    def reset_input_buffer(self) -> None:
        now = self.board.clock.t
        self.board.chunks = [c for c in self.board.chunks if c[0] > now]

    def reset_output_buffer(self) -> None: ...

    def close(self) -> None: ...


class RawCapture(unittest.TestCase):
    def capture(self, seconds, chunks=(), away=(), sends=(), reset=False):
        clock = FakeClock()
        self.board = Board(clock, chunks, away)
        out = io.BytesIO()
        self.result = sc.capture_raw(
            self.board.open(),
            self.board.open,
            out,
            seconds,
            [sc.Send(t, line) for t, line in sends],
            reset=reset,
            clock=clock,
            sleep=clock.sleep,
        )
        self.end = clock.t
        return out.getvalue()

    def test_records_every_byte_unchanged(self):
        log = b"ESP-ROM:esp32s3\r\n\xff\x00garbage\nI (12) main: up\n"
        self.assertEqual(self.capture(2, [(0.1, log)]), log)
        self.assertEqual(self.result.received, len(log))

    def test_ends_on_time_when_the_port_is_silent(self):
        self.capture(5)
        self.assertAlmostEqual(self.end, 5, delta=0.1)
        self.assertEqual(self.result.received, 0)

    def test_ends_on_time_when_the_board_never_stops_printing(self):
        self.capture(3, [(i * 0.05, b"x\n") for i in range(1000)])
        self.assertAlmostEqual(self.end, 3, delta=0.1)

    def test_ends_on_time_when_the_port_disappears_for_good(self):
        out = self.capture(6, [(0.5, b"last words\n")], away=[(2, 1e9)])
        self.assertAlmostEqual(self.end, 6, delta=0.3)
        self.assertIn(b"last words\n", out)
        self.assertEqual(out.count(b"serial port lost"), 1)
        self.assertTrue(self.result.lost)

    def test_picks_the_port_up_again_when_it_comes_back(self):
        out = self.capture(8, [(1, b"before\n"), (5, b"after\n")], away=[(2, 4)])
        self.assertLess(out.index(b"before"), out.index(b"serial port lost"))
        self.assertLess(out.index(b"serial port back"), out.index(b"after"))
        self.assertFalse(self.result.lost)
        self.assertEqual(self.board.opened, 2)

    def test_sends_each_line_at_its_offset_in_time_order(self):
        out = self.capture(6, [(0.2, b"partial")], sends=[(4, "power"), (1.5, "voice")])
        times = [t for t, _ in self.board.written]
        self.assertEqual([d for _, d in self.board.written], [b"voice\n", b"power\n"])
        self.assertAlmostEqual(times[0], 1.5, delta=0.1)
        self.assertAlmostEqual(times[1], 4, delta=0.1)
        # On a line of its own, even after output without a newline.
        self.assertRegex(out, rb"partial\n>>> \[1\.\d s\] voice\n")
        self.assertEqual(self.result.unsent, [])

    def test_a_line_due_while_the_port_is_away_goes_out_when_it_returns(self):
        self.capture(8, away=[(1, 3)], sends=[(2, "voice")])
        self.assertEqual([d for _, d in self.board.written], [b"voice\n"])
        self.assertGreaterEqual(self.board.written[0][0], 3)

    def test_a_line_that_never_went_out_is_reported(self):
        self.capture(5, away=[(1, 1e9)], sends=[(2, "voice")])
        self.assertEqual(self.result.unsent, [sc.Send(2, "voice")])

    def test_reset_drops_the_old_output_and_keeps_the_whole_boot(self):
        # RTS is held for the first 0.1 s; the ROM prints right after.
        out = self.capture(
            3, [(0.0, b"old line\n"), (0.11, b"ESP-ROM:esp32s3\n")], reset=True
        )
        self.assertEqual(out, b"ESP-ROM:esp32s3\n")
        rts = [v for name, v in self.board.lines if name == "rts"]
        self.assertEqual(rts, [True, False])

    def test_without_reset_the_control_lines_are_left_alone(self):
        self.capture(1)
        self.assertEqual(self.board.lines, [])

    def test_a_reset_that_drops_the_port_still_captures_the_boot(self):
        out = self.capture(5, [(1.5, b"boot\n")], away=[(0.05, 1.0)], reset=True)
        self.assertIn(b"boot\n", out)


class Main(unittest.TestCase):
    """main() with a fake board behind serial.Serial and time."""

    def run_main(self, argv, chunks=(), away=(), replies=None):
        clock = FakeClock()
        self.board = Board(clock, chunks, away, replies)
        self.stderr, self.stdout = io.StringIO(), io.StringIO()
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "sub" / "out.log"
            with (
                mock.patch.object(
                    _STUB, "Serial", lambda *_a, **_k: self.board.open(), create=True
                ),
                mock.patch.object(sc.time, "monotonic", clock),
                mock.patch.object(sc.time, "sleep", clock.sleep),
                mock.patch.object(
                    sys, "argv", ["serial-capture.py", "PORT", argv[0], str(out)]
                ),
                contextlib.redirect_stderr(self.stderr),
                contextlib.redirect_stdout(self.stdout),
            ):
                sys.argv += argv[1:]
                rc = sc.main()
            return rc, out.read_bytes() if out.exists() else None

    def refuse(self, argv):
        with self.assertRaises(SystemExit) as caught:
            self.run_main(argv)
        self.assertEqual(caught.exception.code, 2)

    # The CSV mode, as balancebot's `capture` and `log-dump` use it.

    def test_csv_stream(self):
        rc, out = self.run_main(
            ["2", "--hz", "50"],
            replies={b"stream on 50\n": b"ok\nt_ms,a\n1,2\nI (9) note\n3,4\n"},
        )
        self.assertEqual((rc, out), (0, b"t_ms,a\n1,2\n3,4\n"))
        self.assertEqual(self.board.written[-1][1], b"stream off\n")
        self.assertIn("I (9) note", self.stderr.getvalue())

    def test_csv_dump_until(self):
        rc, out = self.run_main(
            ["60", "--send", "log dump 3", "--until", "log end"],
            replies={b"log dump 3\n": b"t_ms,a\n1,2\nlog end\n"},
        )
        self.assertEqual((rc, out), (0, b"t_ms,a\n1,2\n"))
        self.assertEqual([d for _, d in self.board.written], [b"log dump 3\n"])

    def test_csv_without_a_header_fails(self):
        self.assertEqual(self.run_main(["1"]), (1, None))

    def test_csv_sends_one_command_only(self):
        self.refuse(["1", "--send", "a", "--send", "b"])

    # --raw

    def test_raw_writes_the_log(self):
        rc, out = self.run_main(
            ["3", "--raw", "--send", "1:servo pan 20", "--send", "2:led 0:0"],
            [(0.1, b"boot\n")],
        )
        self.assertEqual(rc, 0)
        self.assertTrue(out.startswith(b"boot\n"))
        self.assertEqual(
            [d for _, d in self.board.written], [b"servo pan 20\n", b"led 0:0\n"]
        )

    def test_raw_fails_when_the_board_said_nothing(self):
        rc, out = self.run_main(["1", "--raw"])
        self.assertEqual((rc, out), (1, b""))
        self.assertIn("nothing", self.stderr.getvalue())

    def test_raw_fails_but_keeps_the_log_when_a_line_was_not_sent(self):
        rc, out = self.run_main(
            ["3", "--raw", "--send", "2:voice"], [(0, b"up\n")], away=[(1, 1e9)]
        )
        self.assertEqual(rc, 1)
        self.assertTrue(out.startswith(b"up\n"))
        self.assertIn("voice", self.stderr.getvalue())

    def test_raw_fails_when_the_port_cannot_be_opened(self):
        rc, out = self.run_main(["1", "--raw"], away=[(0, 1e9)])
        self.assertEqual((rc, out), (1, None))

    def test_refuses_options_that_do_not_fit_the_mode(self):
        for argv in (
            ["5", "--raw", "--send", "voice"],  # no offset
            ["5", "--raw", "--send", "-1:voice"],
            ["5", "--raw", "--send", "nan:voice"],
            ["5", "--raw", "--send", "2:"],
            ["5", "--raw", "--send", "5:voice"],  # never due
            ["5", "--raw", "--send", "2:voice", "--until", "x"],
            ["5", "--reset"],
        ):
            with self.subTest(argv=argv):
                self.refuse(argv)


if __name__ == "__main__":
    unittest.main()
