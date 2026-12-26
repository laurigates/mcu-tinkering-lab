"""A bench capture turned into a scenario (PRD-017 phase 4).

``python -m robocar_twin capture <log> --id <name>`` reads a serial log of the
robot (``just robocar::capture``) and writes ``scenarios/<name>.yaml``: the
world the log shows, the model's replies as inline responses, and what the
robot did as expectations. Running it asks whether the twin, given the same
world and replies, does the same. A failure is either a difference between the
twin and the robot or something the log does not hold; both are worth reading.

Only the log's own lines are read, so the conversion knows what the firmware
prints and nothing else:

- a planner tick is a ``frame:`` luma line; ticks are laid on the twin's 15 s
  grid and what follows one keeps its offset from it;
- a ``snap`` dump becomes the frame itself, JPEG and thumbnail. Without one the
  frame is a named scene, a new name when ``still:`` passed its threshold;
- the arguments of a goal are not logged, so ``GOAL_ARGS`` stands in for them;
- every line that has no counterpart here is counted in the report.

Pillow is needed for a log with ``snap`` dumps only (the ``capture`` group).
``tests/test_capture.py`` checks each pattern below against the format string
in the firmware's source.
"""

from __future__ import annotations

import base64
import binascii
import io
import re
from collections import Counter
from dataclasses import dataclass, field
from itertools import pairwise
from pathlib import Path
from typing import Any

import yaml

from .scenario import DEFAULT_PLANNER_PERIOD_MS, LUMA_BYTES
from .timeparse import parse_ms

PERIOD_MS = DEFAULT_PLANNER_PERIOD_MS

_ANSI = re.compile(r"\x1b\[[0-9;]*m")
_LOG = re.compile(r"\b([EWIDV]) \((\d+)\) ([\w.-]+): (.*?)\s*$")
_SNAP_BEGIN = re.compile(r"SNAPBEGIN seq=(\d+) len=(\d+) crc=([0-9a-fA-F]{8})")
_SNAP = re.compile(r"\bSNAP ([A-Za-z0-9+/=]+)\s*$")
_SNAP_END = re.compile(r"SNAPEND seq=(\d+)")

# What is read from each firmware line, by tag. test_capture.py renders every
# one of these from the firmware's own format string.
PATTERNS: dict[str, dict[str, re.Pattern[str]]] = {
    "robocar": {
        "boot": re.compile(r"Boot: reset (\w+) \("),
        "console": re.compile(r"Serial cmd: (.*)$"),
    },
    "frame": {"tick": re.compile(r"jpeg=\d+ B luma")},
    "planner": {
        "no_frame": re.compile(r"Camera capture failed"),
        "idle": re.compile(
            r"Idle: no request \| pose: (.) \| still: (\d+)/(\d+) \| .*?"
            r"loud: (\d+)/(\d+) dB"
        ),
        "dormant": re.compile(r"Dormant — nothing has changed"),
        "goal": re.compile(
            r"Goal: (\w+) \| latency: (\d+) ms \| pose: (.) \| scene: \d+/\d+ \| "
            r"loud: (\d+)/(\d+) dB \| .*?gate: (\S+) \| still: (\d+)/(\d+)"
        ),
        "failed": re.compile(r"gemini_backend_plan failed \("),
        "speech": re.compile(r'Speech: "(.*)"$'),
        "repeat": re.compile(r'Suppressed near-repeat: "(.*)"$'),
        "person_spoke": re.compile(
            r'Suppressed: person spoke during the request: "(.*)"$'
        ),
    },
    "gemini_backend": {"http": re.compile(r"HTTP (-?\d+) in (\d+) ms")},
    "gemini_parse": {
        "tokens": re.compile(r"tokens: prompt=(-?\d+) output=(-?\d+)"),
        "call": re.compile(r"model called function: (\w+)"),
    },
    "reactive_ctrl": {
        "reflex": re.compile(r"Obstacle reflex ACTIVE — reading (\d+) cm"),
        "clear": re.compile(r"Obstacle reflex CLEARED — reading (\d+) cm"),
    },
    "voice_turn": {
        "drop": re.compile(r"listen: vad clip=(\d+) ms speech=(\d+) frames \(<"),
        "vad": re.compile(
            r"listen: vad clip=(\d+) ms preroll=(\d+) ms end=(\w+) speech=(\d+) frames"
        ),
        "post": re.compile(r"listen: window=(\d+) ms"),
        "sent": re.compile(r"listen: http .*\| before_post=(\d+) ms"),
        "http_error": re.compile(r"voice turn HTTP failed \(status (-?\d+)\)"),
        "ignored": re.compile(r"listen: ignored \(not addressed to robot\)"),
        "reply": re.compile(r'listen: latency=\d+ ms .*?reply="(.*)"$'),
    },
}
# Planner lines that change what a scenario would have to say and are not
# converted. Counted in the report by their first words.
UNCONVERTED = {
    "planner": re.compile(r"(Quest|Note|Toy greeting|Live goal|PLANNER BUDGET)"),
    "reactive_ctrl": re.compile(r"(Cliff)"),
    "gemini_backend": re.compile(r"(describe|narrate)"),
}
# gemini_gate_init(): the resets a person causes, which open the attended window.
ATTENDED_RESETS = ("POWERON", "EXT", "USB")
# Stand-ins for arguments no line holds.
GOAL_ARGS: dict[str, dict[str, Any]] = {
    "stop": {},
    "drive": {"heading_deg": 0, "distance_cm": 30, "speed_pct": 40},
    "rotate": {"angle_deg": 30},
    "track": {"box_2d": [400, 450, 600, 550], "max_speed_pct": 30},
}
# Speech has no logged level; this one is well over the trigger's margin.
SPEECH_PEAK_DB = 20
SPEECH_SUSTAIN_MS = 160  # of speech before the listener asks for a turn
ENDPOINT_SILENCE_MS = 700  # VOICE_ENDPOINT_SILENCE_MS_DEFAULT
SHORT_SPEECH_MS = 400  # for a turn dropped as too little speech
SOUND_MS = 300
FAR_CM = 200  # what the front rangefinder reads until a line says otherwise


def _time(ms: int) -> str:
    """Exact, whatever the length of the capture (format_ms() rounds)."""
    return f"{ms // 1000}s" if ms % 1000 == 0 else f"{ms}ms"


class CaptureError(ValueError):
    """A log that cannot be converted."""


@dataclass
class Tick:
    """One planner cycle."""

    ms: int
    twin_ms: int = 0  # set by _Clock
    frame: bool = True
    snap: bytes | None = None
    pose: str = "-"
    changed: bool = False
    loud: int = 0
    loud_over: bool = False
    status: int | None = None
    latency_ms: int = 0
    call: str | None = None
    tokens: tuple[int, int] | None = None
    speak: str | None = None
    outcome: str = "quiet"  # quiet | idle | dormant | goal | failed
    goal: str | None = None
    gate: str | None = None
    said: str | None = None  # speech | repeat | person_spoke


@dataclass
class Turn:
    """One voice turn."""

    start_ms: int = 0
    post_ms: int | None = None
    end_ms: int = 0
    window_ms: int = 0
    vad: bool = False
    ended: str = "silence"
    outcome: str = "dropped"
    status: int = 200
    reply: str = ""


@dataclass
class Boot:
    """One run of the robot, from a reset to the next."""

    attended: bool | None = None  # None: the log starts after the boot line
    ticks: list[Tick] = field(default_factory=list)
    turns: list[Turn] = field(default_factory=list)
    console: list[tuple[int, str]] = field(default_factory=list)
    ranges: list[tuple[int, int]] = field(default_factory=list)
    end_ms: int = 0
    lost: Counter[str] = field(default_factory=Counter)


def _match(tag: str, msg: str) -> tuple[str, re.Match[str]] | None:
    for name, pattern in PATTERNS.get(tag, {}).items():
        if (m := pattern.match(msg)) is not None:
            return name, m
    return None


class _Reader:
    """Lines in, boots out."""

    def __init__(self) -> None:
        self.boots: list[Boot] = []
        self.boot: Boot | None = None
        self.turn: Turn | None = None
        self.snap: tuple[int, int, list[str]] | None = None

    def _new_boot(self, attended: bool | None) -> Boot:
        self.boot = Boot(attended=attended)
        self.boots.append(self.boot)
        self.turn = None
        self.snap = None
        return self.boot

    def line(self, raw: str) -> None:
        text = _ANSI.sub("", raw)
        if self._snap_line(text):
            return
        m = _LOG.search(text)
        if m is None:
            return
        ms, tag, msg = int(m.group(2)), m.group(3), m.group(4)
        hit = _match(tag, msg)
        if hit is not None and hit[0] == "boot":
            self._new_boot(hit[1].group(1) in ATTENDED_RESETS)
        boot = self.boot
        if boot is None or ms + 1000 < boot.end_ms:
            # The clock went back without a boot line (it was lost). Two cores
            # share the console, so lines can be a few ms out of order.
            boot = self._new_boot(None)
        boot.end_ms = max(boot.end_ms, ms)
        if hit is not None:
            getattr(self, f"_{tag}")(boot, ms, *hit)
        elif (u := UNCONVERTED.get(tag)) is not None and (k := u.match(msg)):
            boot.lost[f"'{k.group(1)}' line(s) not converted"] += 1

    def _snap_line(self, text: str) -> bool:
        if (m := _SNAP_BEGIN.search(text)) is not None:
            if self.snap is not None and self.boot is not None:
                self.boot.lost["frame dump(s) cut short"] += 1
            self.snap = (int(m.group(2)), int(m.group(3), 16), [])
            return True
        if self.snap is None:
            return False
        if (m := _SNAP.search(text)) is not None:
            self.snap[2].append(m.group(1))
            return True
        if _SNAP_END.search(text) is None:
            return False
        length, crc, chunks = self.snap
        self.snap = None
        try:
            jpeg = base64.b64decode("".join(chunks), validate=True)
        except binascii.Error:
            jpeg = b""
        if self.boot is None or not self.boot.ticks:
            return True
        if len(jpeg) == length and binascii.crc32(jpeg) == crc:
            self.boot.ticks[-1].snap = jpeg
        else:
            # The console drops bytes and reports success (frame_dump.c).
            self.boot.lost["frame dump(s) failed the length or CRC check"] += 1
        return True

    # One method per tag, named after it.

    def _robocar(self, boot: Boot, ms: int, name: str, m: re.Match[str]) -> None:
        if name == "console":
            boot.console.append((ms, m.group(1)))

    def _frame(self, boot: Boot, ms: int, name: str, m: re.Match[str]) -> None:
        boot.ticks.append(Tick(ms))

    def _planner(self, boot: Boot, ms: int, name: str, m: re.Match[str]) -> None:
        if name == "no_frame":
            boot.ticks.append(Tick(ms, frame=False))
            return
        if not boot.ticks:
            boot.lost["planner line(s) before the first frame"] += 1
            return
        tick = boot.ticks[-1]
        if name == "idle":
            pose, still, still_at, loud, loud_at = m.groups()
            tick.outcome, tick.pose = "idle", pose
            tick.changed = int(still) >= int(still_at)
            tick.loud, tick.loud_over = int(loud), int(loud) >= int(loud_at)
        elif name == "dormant":
            tick.outcome = "dormant"
        elif name == "goal":
            goal, latency, pose, loud, loud_at, gate, still, at = m.groups()
            tick.outcome, tick.goal, tick.pose, tick.gate = "goal", goal, pose, gate
            tick.latency_ms = int(latency)
            # `scene:` stays high until he speaks again, so only `still:`, the
            # distance from the frame last planned on, says the view is new.
            tick.changed = int(still) >= int(at)
            tick.loud, tick.loud_over = int(loud), int(loud) >= int(loud_at)
        elif name == "failed":
            tick.outcome = "failed"
        else:
            tick.said, tick.speak = name, m.group(1)

    def _gemini_backend(self, boot: Boot, ms: int, name: str, m: re.Match[str]) -> None:
        if boot.ticks:
            boot.ticks[-1].status = int(m.group(1))
            boot.ticks[-1].latency_ms = int(m.group(2))

    def _gemini_parse(self, boot: Boot, ms: int, name: str, m: re.Match[str]) -> None:
        if not boot.ticks:
            return
        if name == "call":
            boot.ticks[-1].call = m.group(1)
        else:
            boot.ticks[-1].tokens = (max(0, int(m.group(1))), max(0, int(m.group(2))))

    def _reactive_ctrl(self, boot: Boot, ms: int, name: str, m: re.Match[str]) -> None:
        boot.ranges.append((ms, int(m.group(1))))

    def _voice_turn(self, boot: Boot, ms: int, name: str, m: re.Match[str]) -> None:
        if name in ("drop", "vad", "post") and (
            self.turn is None or self.turn.post_ms is not None
        ):
            self.turn = Turn(start_ms=ms, end_ms=ms)
            boot.turns.append(self.turn)
        turn = self.turn
        if turn is None:
            boot.lost["voice line(s) without the start of their turn"] += 1
            return
        turn.end_ms = ms
        if name == "drop":
            turn.vad = True
            # The recording ran for the clip less the pre-roll before it.
            turn.start_ms = max(0, ms - int(m.group(1)))
            self.turn = None
        elif name == "vad":
            turn.vad, turn.ended = True, m.group(3)
        elif name == "post":
            turn.post_ms, turn.window_ms = ms, int(m.group(1))
        elif name == "sent":
            turn.start_ms = max(0, (turn.post_ms or ms) - int(m.group(1)))
        elif name == "http_error":
            turn.outcome, turn.status = "http_error", int(m.group(1)) or -1
        elif name == "ignored":
            turn.outcome, turn.reply = "ignored", "__IGNORE__"
        elif name == "reply":
            turn.outcome, turn.reply = "spoken", m.group(1)


def read_log(text: str) -> list[Boot]:
    """The log's boots, in order. Lines that are not the firmware's are skipped."""
    reader = _Reader()
    for line in text.splitlines():
        reader.line(line)
    return reader.boots


def thumbnail(jpeg: bytes) -> bytes:
    """The planner's 40 x 30 luma for a frame, as frame_stats_log() makes it.

    The firmware decodes at 1/8 scale, one pixel per DCT block, into RGB565
    and weighs that. Its decoder and libjpeg round differently, so a byte can
    be a few steps off the robot's; the gates compare whole frames.
    """
    from PIL import Image  # the `capture` dependency group

    try:
        with Image.open(io.BytesIO(jpeg)) as im:
            im.draft("RGB", (40, 30))
            rgb = im.convert("RGB")
    except OSError as exc:
        raise CaptureError(f"a frame dump is not a readable JPEG: {exc}") from exc
    if rgb.size != (40, 30):
        raise CaptureError(
            f"a frame dump is {rgb.size[0]}x{rgb.size[1]} at 1/8 scale, not 40x30"
        )
    data = rgb.tobytes()
    luma = bytes(
        (77 * (r & 0xF8) + 150 * (g & 0xFC) + 29 * (b & 0xF8)) >> 8
        for r, g, b in zip(data[::3], data[1::3], data[2::3], strict=True)
    )
    assert len(luma) == LUMA_BYTES
    return luma


def luma_text(luma: bytes) -> bytes:
    """A ``.luma`` file: hex, one line per row, so that it is a text file."""
    return b"".join(luma[i : i + 40].hex().encode() + b"\n" for i in range(0, 1200, 40))


@dataclass
class Conversion:
    """A scenario file, the frame files it names, and what was lost on the way."""

    yaml: str
    files: dict[str, bytes]
    notes: list[str]


class _Clock:
    """Robot milliseconds to the twin's, whose ticks are whole periods from 0.

    A failed request makes the planner sit out periods, so the grid follows the
    gap between two ticks and not their number. Sets each tick's ``twin_ms``.
    """

    def __init__(self, ticks: list[Tick]) -> None:
        self.ticks = ticks
        for before, tick in pairwise(ticks):
            periods = max(1, round((tick.ms - before.ms) / PERIOD_MS))
            tick.twin_ms = before.twin_ms + periods * PERIOD_MS

    def __call__(self, ms: int) -> int:
        i = 0
        while i + 1 < len(self.ticks) and self.ticks[i + 1].ms <= ms:
            i += 1
        at = self.ticks[i].twin_ms + max(0, ms - self.ticks[i].ms)
        # A cycle that overran its period stays before the next tick.
        return (
            at if i + 1 == len(self.ticks) else min(at, self.ticks[i + 1].twin_ms - 1)
        )


def pick_boot(boots: list[Boot], number: int | None) -> tuple[int, Boot]:
    """The boot to convert: ``number`` counted from 1, or the one with most ticks."""
    if number is not None:
        if not 1 <= number <= len(boots):
            raise CaptureError(f"no boot {number}; the log holds {len(boots)}")
        boot = boots[number - 1]
    else:
        if not boots:
            raise CaptureError("no firmware log line in the file")
        boot = max(boots, key=lambda b: len(b.ticks))
        number = boots.index(boot) + 1
    if not boot.ticks:
        raise CaptureError(
            f"boot {number} holds no planner tick (a 'frame: jpeg=… luma' line)"
        )
    return number, boot


def _response(tick: Tick, notes: Counter[str]) -> dict[str, Any]:
    out: dict[str, Any] = {
        "status": 200 if tick.status is None else (tick.status or -1),
        "latency": _time(tick.latency_ms),
    }
    if tick.outcome == "failed":
        if out["status"] == 200:
            # The robot could not use the reply, and the log does not hold it.
            out["body"] = "{}"
            notes["unusable reply(ies) stand in as an empty body"] += 1
        return out
    call = tick.call or tick.goal or "stop"
    if call not in GOAL_ARGS:
        notes[f"call(s) to '{call}' became 'stop'"] += 1
        call = "stop"
    out["call"] = call
    if GOAL_ARGS[call]:
        out["args"] = GOAL_ARGS[call]
        notes["goal(s) with stand-in arguments (no line holds them)"] += 1
    if tick.speak:
        out["speak"] = tick.speak
    if tick.tokens:
        out["tokens"] = {"prompt": tick.tokens[0], "output": tick.tokens[1]}
    return out


def _frames(
    boot: Boot, sid: str, notes: Counter[str]
) -> tuple[list[dict[str, Any]], dict[str, bytes]]:
    """A frame event wherever the picture or the pose changes."""
    events: list[dict[str, Any]] = []
    files: dict[str, bytes] = {}
    view = 0
    snaps: dict[bytes, str] = {}
    last: dict[str, Any] | None = None
    picture: dict[str, Any] = {"scene": "view-0"}
    pose = "C"
    for tick in boot.ticks:
        if not tick.frame:
            if last is not None:
                notes["failed capture(s) after a good one kept the last frame"] += 1
            continue
        if tick.snap is not None:
            name = snaps.setdefault(tick.snap, f"snap-{len(snaps)}")
            stem = f"fixtures/{sid}/{name}"
            if f"{stem}.jpg" not in files:
                files[f"{stem}.jpg"] = tick.snap
                files[f"{stem}.luma"] = luma_text(thumbnail(tick.snap))
            picture = {"scene": name, "jpeg": f"{stem}.jpg"}
        elif tick.changed:
            view += 1
            picture = {"scene": f"view-{view}"}
        if tick.pose != "-":
            pose = tick.pose
        elif tick.outcome in ("idle", "goal"):
            notes["frame(s) taken between poses kept the last pose"] += 1
        frame = {**picture, "pose": pose}
        if frame != last:
            events.append({"at": _time(tick.twin_ms), "frame": frame})
            last = frame
    return events, files


def _at(event: dict[str, Any]) -> int:
    return parse_ms(event["at"], field="at")


def _world(
    boot: Boot, clock: _Clock, sid: str, notes: Counter[str]
) -> tuple[list[dict[str, Any]], dict[str, bytes]]:
    frames, files = _frames(boot, sid, notes)
    events: list[tuple[int, dict[str, Any]]] = [
        (0, {"at": "0s", "link": {"wifi": True, "key": True}})
    ]
    order = [_at(e) for e in frames]
    events += list(zip(order, frames, strict=True))
    if boot.ranges:
        events.append((0, {"at": "0s", "range": FAR_CM}))
    for ms, cm in boot.ranges:
        events.append((clock(ms), {"range": cm}))
    for ms, line in boot.console:
        events.append((clock(ms), {"console": line or "status"}))
    before = 0
    for tick in boot.ticks:
        # The score is the loudest event the latch still holds, so the same one
        # shows on several ticks: only a louder one is new.
        if tick.loud_over and tick.loud > before:
            at = max(0, tick.twin_ms - 1000)
            sound = {"peak_db": tick.loud, "dur": _time(SOUND_MS)}
            events.append((at, {"sound": sound}))
            notes["sound(s) placed 1 s before the tick that heard them"] += 1
        before = tick.loud if tick.loud_over else 0
    for turn in boot.turns:
        start = clock(turn.start_ms)
        if not turn.vad:
            typed = any(
                line.startswith("listen") and abs(turn.start_ms - ms) < 1500
                for ms, line in boot.console
            )
            if not typed:  # asked for over MQTT
                window = {"record_ms": turn.window_ms}
                events.append((start, {"voice_turn": window}))
            continue
        at = max(0, start - SPEECH_SUSTAIN_MS)
        if turn.post_ms is None:
            dur = SHORT_SPEECH_MS
        else:
            tail = ENDPOINT_SILENCE_MS if turn.ended == "silence" else 0
            dur = max(SHORT_SPEECH_MS, clock(turn.post_ms) - tail - at)
        speech = {"peak_db": SPEECH_PEAK_DB, "dur": _time(dur)}
        events.append((at, {"speech": speech}))
    events.sort(key=lambda e: e[0])
    return [{"at": _time(at), **e} for at, e in events], files


def _expectations(boot: Boot, clock: _Clock) -> list[dict[str, Any]]:
    """What the robot did, as assertions."""
    out: list[dict[str, Any]] = []
    asked = [t for t in boot.ticks if t.outcome in ("goal", "failed")]
    out.append({"requests": {"count": len(asked)}})
    goals = [t.goal for t in asked if t.goal]
    if goals:
        out.append({"goals": {"sequence": goals}})
    for tick in boot.ticks:
        window = [_time(tick.twin_ms), _time(tick.twin_ms + PERIOD_MS - 1)]
        if tick.outcome in ("idle", "dormant", "quiet"):
            continue
        cycle: dict[str, Any] = {"between": window, "requested": True, "count": 1}
        if tick.gate:
            cycle["gate"] = tick.gate
        out.append({"cycle": cycle})
        if tick.said == "speech":
            line = {"source": "planner", "text_contains": tick.speak}
            out.append({"utterance": {"between": window, **line, "count": 1}})
        elif tick.said:
            line = {"reason": tick.said, "text_contains": tick.speak}
            out.append({"suppressed": {"between": window, **line, "count": 1}})
    said = sum(t.said == "speech" for t in boot.ticks)
    out.append({"utterance": {"source": "planner", "count": said}})
    failed = sum(t.outcome == "failed" for t in boot.ticks)
    out.append({"force_stop": {"reason": "backend_error", "count": failed}})
    blind = sum(not t.frame for t in boot.ticks)
    if blind and not boot.ticks[0].frame:
        lead = next((i for i, t in enumerate(boot.ticks) if t.frame), len(boot.ticks))
        out.append({"force_stop": {"reason": "camera", "count": lead}})
    out.append({"voice_turn": {"count": len(boot.turns)}})
    for turn in boot.turns:
        start = clock(turn.start_ms)
        window = [_time(start), _time(clock(turn.end_ms) + 2000)]
        out.append(
            {
                "voice_turn": {
                    "between": window,
                    "vad": turn.vad,
                    "outcome": turn.outcome,
                    "count": 1,
                }
            }
        )
    return out


def _voice_responses(boot: Boot) -> list[dict[str, Any]]:
    out = []
    for turn in boot.turns:
        if turn.post_ms is None:
            continue
        reply: dict[str, Any] = {
            "status": turn.status,
            "latency": _time(max(0, turn.end_ms - turn.post_ms)),
        }
        if turn.status == 200:
            reply["reply"] = turn.reply or "__IGNORE__"
        out.append(reply)
    return out


class _Dumper(yaml.SafeDumper):
    """Block style, with each list item on one line, as the scenarios are written."""

    def ignore_aliases(self, data: Any) -> bool:
        return True


class _Line(dict):  # type: ignore[type-arg]
    pass


_Dumper.add_representer(
    _Line,
    lambda d, v: d.represent_mapping("tag:yaml.org,2002:map", v.items(), True),
)


def _lines(items: list[dict[str, Any]]) -> list[_Line]:
    return [_Line(i) for i in items]


def convert(text: str, sid: str, source: str, boot_number: int | None) -> Conversion:
    """One boot of a serial log as a scenario named ``sid``."""
    if not re.fullmatch(r"[a-z0-9][a-z0-9-]*", sid):
        raise CaptureError(f"id: expected a kebab-case name, got {sid!r}")
    boots = read_log(text)
    number, boot = pick_boot(boots, boot_number)
    clock = _Clock(boot.ticks)
    notes: Counter[str] = Counter(boot.lost)
    world, files = _world(boot, clock, sid, notes)
    asked = [t for t in boot.ticks if t.outcome in ("goal", "failed")]
    # The last tick's request and any turn after it need time to finish.
    tail = max(
        PERIOD_MS - 1,
        *(clock(t.end_ms) + 2000 - boot.ticks[-1].twin_ms for t in boot.turns),
        0,
    )
    if tail > PERIOD_MS - 1:
        notes["voice turn(s) after the last tick; the twin ticks on past it"] += 1
    doc: dict[str, Any] = {
        "id": sid,
        "stories": [],
        "seed": 1,
        "duration": _time(boot.ticks[-1].twin_ms + tail),
    }
    if boot.attended is False:
        doc["config"] = _Line(attended_boot=False)
    doc["world"] = _lines(world)
    voice = _voice_responses(boot)
    doc["models"] = {"planner": "inline"}
    if boot.turns:
        doc["models"]["voice"] = "inline"
    if asked:
        doc["responses"] = _lines([_response(t, notes) for t in asked])
    # Not reached while the twin asks when the robot did.
    doc["default"] = _Line(status=200, latency="1s", call="stop")
    if boot.turns:
        if voice:
            doc["voice_responses"] = _lines(voice)
        doc["voice_default"] = _Line(status=200, latency="1s", reply="__IGNORE__")
    doc["expect"] = _lines(_expectations(boot, clock))
    if boot.attended is None:
        notes["boot line missing: the twin starts from a fresh boot"] = 1
    found = [f"{what}: {n}" for what, n in sorted(notes.items())]
    head = [
        f"# Converted from {source}, boot {number} of {len(boots)}, by",
        "# `just robocar-twin::capture`. The expectations are what the robot did.",
        *(["#", "# Lost or stood in for:"] if found else []),
        *(f"#   - {n}" for n in found),
    ]
    body = yaml.dump(
        doc, Dumper=_Dumper, sort_keys=False, allow_unicode=True, width=10_000
    )
    return Conversion("\n".join(head) + "\n" + body, files, found)


def write(conversion: Conversion, sid: str, twin_dir: Path, force: bool) -> Path:
    """Write the scenario and its frames under ``twin_dir``."""
    target = twin_dir / "scenarios" / f"{sid}.yaml"
    if target.exists() and not force:
        raise CaptureError(f"{target} exists; give another --id or --force")
    target.parent.mkdir(parents=True, exist_ok=True)
    for name, data in conversion.files.items():
        path = twin_dir / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
    target.write_text(conversion.yaml, encoding="utf-8")
    return target
