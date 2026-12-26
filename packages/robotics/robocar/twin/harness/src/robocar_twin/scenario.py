"""Scenario files (scenarios/*.yaml): load, validate, and turn into protocol lines.

Validation fails fast with the scenario path and the offending field, because a
scenario that loads with a typo (``voice_trun:``) would otherwise run as a
scenario with one event fewer and pass for the wrong reason.
"""

from __future__ import annotations

import base64
import json
import math
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml

from .timeparse import TimeParseError, parse_ms

POSES = ("C", "L", "R", "F")
EVENT_KINDS = (
    "frame",
    "range",
    "range_fail",
    "floor",
    "sound",
    "speech",
    "voice_turn",
    "console",
    "link",
    "flag",
    "sound_event",
    "alarm",
)
# Removed event kinds, with what to write instead (ADR-036 section 1).
REMOVED_EVENT_KINDS = {
    "reflex": "a reflex is the executor's reaction to a range reading: script the "
    "obstacle with 'range', held for at least one read cycle (165 ms)",
}
# The readings a physics plant produces. A scenario that names one cannot also
# script them (ADR-036 section 3); its camera frames are renders of the arena
# at each planner capture (ADR-041 section 5).
PLANT_EVENT_KINDS = ("range", "range_fail", "floor", "frame")
# The planner's thumbnail, 40 x 30 luma bytes (main/frame_dump.c, twin_signals.h).
LUMA_BYTES = 40 * 30
START_KEYS = ("x_cm", "y_cm", "heading_deg")
SENSORS = ("front", "rear")
# The bounds ultrasonic_core_decode() accepts (main/ultrasonic_core.h
# ULTRASONIC_MIN_RANGE_CM, ULTRASONIC_MAX_RANGE_CM). A value outside them is
# not a distance the sensor can report, so the twin would read it as a failure.
RANGE_MIN_CM = 2
RANGE_MAX_CM = 400
# The twin reads `seed` into a uint32 (twin_main.c) and the plant takes it
# whole and refuses a negative one, so only this range means the same to both.
SEED_MAX = 2**32 - 1
NOTE_KINDS = ("difficulty", "behaviour", "suggestion")
# The remote flags a scenario may set, with their variants (flags/robocar.flagd.json).
# A `flag` event drives the same latch feature_flags.c's apply_flags() does.
FLAGS = {"toy-greetings": ("off", "greet", "banter")}
GREET_TOY_KEYS = ("toy", "box_2d", "line")
GREET_TOY_BANTER_KEYS = ("toy_reply", "answer")
CONFIG_INT_KEYS = (
    "planner_period_ms",
    "plan_budget_max_requests",
    "plan_budget_max_tokens",
)
# Executor inputs that are off unless a scenario asks for them (ADR-036 section
# 1): `head` fits the servos, `cliff` arms the cliff reflex. `attended_boot` is
# on unless a scenario turns it off: false boots after a panic, which is no sign
# of a person and leaves the attended window closed (main/gemini_gate.c).
CONFIG_BOOL_KEYS = ("head", "cliff", "attended_boot")
# The `sound-events` flag of ADR-045, off | shadow | on; the twin's default is
# shadow. A config key and not a `flag` event until the firmware has the flag.
SOUND_MODES = ("off", "shadow", "on")
CONFIG_KEYS = (*CONFIG_INT_KEYS, *CONFIG_BOOL_KEYS, "sound_events")
# sound_class_name() in main/sound_event_core.c.
SOUND_CLASSES = (
    "crash",
    "scream",
    "crying",
    "laughter",
    "clapping",
    "dog",
    "thump",
    "self",
)
ALARM_PATTERNS = ("t3", "t4")
ALARM_BANDS = (3100, 520)
DEFAULT_ALARM_PEAK_DB = 30
MOTION_CALLS = ("stop", "drive", "track", "rotate")
DEFAULT_PLANNER_PERIOD_MS = 15000
DEFAULT_PROMPT_TOKENS = 1200
DEFAULT_OUTPUT_TOKENS = 30
# A voice turn's request, by model_request kind; the planner's is "plan".
VOICE_KIND = "voice_turn"
# AUDIO_CLIP_WINDOW_MS_DEFAULT in main/audio_clip.h: `listen` with no seconds.
DEFAULT_LISTEN_WINDOW_MS = 4000

_TOP_KEYS = {
    "id",
    "stories",
    "description",
    "persona",
    "seed",
    "duration",
    "config",
    "world",
    "models",
    "plant",
    "responses",
    "default",
    "voice_responses",
    "voice_default",
    "expect",
    "live",
    "rubric",
}
_REF = re.compile(r"^([a-z_]+)\[(\d+)\]$")


class ScenarioError(ValueError):
    """A scenario file that does not validate."""


@dataclass(frozen=True)
class WorldEvent:
    """One timed world event, already expanded and in protocol form."""

    at_ms: int
    kind: str
    fields: dict[str, Any]

    def to_protocol(self) -> dict[str, Any]:
        return {"t": self.kind, "at_ms": self.at_ms, **self.fields}


@dataclass(frozen=True)
class InlineResponse:
    """A scripted model reply: what the twin receives as model_response."""

    status: int
    latency_ms: int
    body: str


@dataclass(frozen=True)
class PhysicsSpec:
    """``plant: {physics: ...}``: the arena and start pose handed to the plant."""

    arena_path: Path
    arena: dict[str, Any]
    start: dict[str, int | float]


@dataclass
class Scenario:
    id: str
    path: Path
    stories: list[str]
    seed: int
    duration_ms: int
    config: dict[str, int | bool | str]
    world: list[WorldEvent]
    planner_binding: str
    responses: list[InlineResponse] = field(default_factory=list)
    default_response: InlineResponse | None = None
    # models.voice: who answers voice_turn requests; None when the scenario
    # binds no voice model (a voice request then fails the run).
    voice_binding: str | None = None
    voice_responses: list[InlineResponse] = field(default_factory=list)
    voice_default: InlineResponse | None = None
    expect: list[dict[str, Any]] = field(default_factory=list)
    persona: str | None = None
    # live.expect: what must hold whichever model answers. A scenario without
    # it takes no part in a matrix.
    live_expect: list[dict[str, Any]] = field(default_factory=list)
    # Names of rubrics/<name>.md the judge scores a live run by.
    rubric: list[str] = field(default_factory=list)
    # None: the scripted world (the default). Otherwise the physics plant.
    plant: PhysicsSpec | None = None

    @property
    def plant_kind(self) -> str:
        return "scripted" if self.plant is None else "physics"

    @property
    def twin_dir(self) -> Path:
        """The twin directory: the parent of the directory holding the scenario."""
        return self.path.resolve().parent.parent

    def protocol_lines(self) -> list[dict[str, Any]]:
        """Everything written to the twin's stdin before ``{"t":"run"}``."""
        cfg: dict[str, Any] = {
            "t": "config",
            "seed": self.seed,
            "duration_ms": self.duration_ms,
            "planner_period_ms": DEFAULT_PLANNER_PERIOD_MS,
        }
        cfg.update(self.config)
        if self.plant is not None:
            # The twin then blocks for a plant_response after every executor
            # tick, so the key is sent only when a plant will answer.
            cfg["plant"] = "external"
        if self.persona is not None:
            # The persona the request bodies speak in; the twin checks the slug
            # against voice_persona_table.c.
            cfg["persona"] = self.persona
        return [cfg, *(e.to_protocol() for e in self.world)]

    def resolve_time(self, value: object, *, where: str) -> int:
        """A time in an assertion: a duration, or ``<kind>[i]`` naming a world event."""
        if isinstance(value, str):
            m = _REF.match(value.strip())
            if m:
                kind, idx = m.group(1), int(m.group(2))
                matching = [e for e in self.world if e.kind == kind]
                if idx >= len(matching):
                    raise ScenarioError(
                        f"{self.path}: {where}: {value!r} refers to {kind} event {idx}, "
                        f"but the world has {len(matching)}"
                    )
                return matching[idx].at_ms
        try:
            return parse_ms(value, field=where)
        except TimeParseError as exc:
            raise ScenarioError(f"{self.path}: {exc}") from exc


def _fail(path: Path, msg: str) -> ScenarioError:
    return ScenarioError(f"{path}: {msg}")


def _ms(path: Path, value: object, where: str) -> int:
    try:
        return parse_ms(value, field=where)
    except TimeParseError as exc:
        raise _fail(path, str(exc)) from exc


def _require_keys(
    path: Path, obj: object, where: str, required: set[str], optional: set[str]
):
    if not isinstance(obj, dict):
        raise _fail(path, f"{where}: expected a mapping, got {obj!r}")
    unknown = set(obj) - required - optional
    if unknown:
        raise _fail(
            path,
            f"{where}: unknown key(s) {sorted(unknown)}; allowed: {sorted(required | optional)}",
        )
    missing = required - set(obj)
    if missing:
        raise _fail(path, f"{where}: missing key(s) {sorted(missing)}")
    return obj


def _int(path: Path, value: object, where: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise _fail(path, f"{where}: expected an integer, got {value!r}")
    return value


def _bool(path: Path, value: object, where: str) -> bool:
    if not isinstance(value, bool):
        raise _fail(path, f"{where}: expected true/false, got {value!r}")
    return value


def _sensor(path: Path, d: dict[str, Any], where: str) -> str:
    sensor = d.get("sensor", "front")
    if sensor not in SENSORS:
        raise _fail(path, f"{where}.sensor: expected one of {SENSORS}, got {sensor!r}")
    return sensor


def _picture(path: Path, value: object, where: str) -> dict[str, str]:
    """A frame's ``jpeg``: the picture for the model, and the thumbnail the
    gates compare, from the ``.luma`` file beside it (capture.py writes both)."""
    if not isinstance(value, str) or not value:
        raise _fail(path, f"{where}: expected a path to a .jpg file")
    jpeg = path.resolve().parent.parent / value
    luma = jpeg.with_suffix(".luma")
    for file in (jpeg, luma):
        if not file.is_file():
            raise _fail(path, f"{where}: no file at {file}")
    data = jpeg.read_bytes()
    try:
        thumb = bytes.fromhex(luma.read_text(encoding="ascii"))
    except ValueError as exc:
        raise _fail(path, f"{where}: {luma} is not hex: {exc}") from exc
    if not data.startswith(b"\xff\xd8\xff"):
        raise _fail(path, f"{where}: {jpeg} is not a JPEG")
    if len(thumb) != LUMA_BYTES:
        raise _fail(path, f"{where}: {luma} holds {len(thumb)} bytes, not {LUMA_BYTES}")
    return {
        "jpeg": base64.b64encode(data).decode(),
        "luma": base64.b64encode(thumb).decode(),
    }


def _event_fields(
    path: Path,
    kind: str,
    spec: object,
    where: str,
    config: dict[str, int | bool | str],
) -> dict[str, Any]:
    if kind == "frame":
        d = _require_keys(path, spec, where, {"scene"}, {"pose", "jpeg"})
        if not isinstance(d["scene"], str) or not d["scene"]:
            raise _fail(path, f"{where}.scene: expected a non-empty string")
        picture = _picture(path, d["jpeg"], f"{where}.jpeg") if "jpeg" in d else {}
        if config.get("head"):
            # The pose is where the servos are when the planner captures the
            # frame, so a scripted one would be ignored.
            if "pose" in d:
                raise _fail(
                    path,
                    f"{where}.pose: not allowed with config.head: the frame's pose "
                    "comes from the head position at the planner tick",
                )
            return {"scene": d["scene"], **picture}
        pose = d.get("pose", "C")
        if pose not in POSES:
            raise _fail(path, f"{where}.pose: expected one of {POSES}, got {pose!r}")
        return {"scene": d["scene"], "pose": pose, **picture}
    if kind == "range":
        # A bare integer is the front sensor.
        d = (
            _require_keys(path, spec, where, {"cm"}, {"sensor"})
            if isinstance(spec, dict)
            else {"cm": spec}
        )
        cm = _int(path, d["cm"], f"{where}.cm")
        if not RANGE_MIN_CM <= cm <= RANGE_MAX_CM:
            raise _fail(
                path,
                f"{where}.cm: must be in {RANGE_MIN_CM}..{RANGE_MAX_CM} (the range the "
                f"rangefinder reports), got {cm}; use range_fail for a failed read",
            )
        return {"cm": cm, "sensor": _sensor(path, d, where)}
    if kind == "range_fail":
        if spec in (None, True):
            spec = {}
        d = _require_keys(path, spec, where, set(), {"sensor"})
        return {"sensor": _sensor(path, d, where)}
    if kind == "floor":
        if not config.get("cliff"):
            raise _fail(
                path,
                f"{where}: floor events need config.cliff: without it the cliff "
                "reflex is not armed and the reading has no effect",
            )
        d = _require_keys(path, spec, where, {"front", "rear"}, set())
        return {
            "front": _bool(path, d["front"], f"{where}.front"),
            "rear": _bool(path, d["rear"], f"{where}.rear"),
        }
    if kind == "sound":
        d = _require_keys(path, spec, where, {"peak_db", "dur"}, set())
        return {
            "peak_db": _int(path, d["peak_db"], f"{where}.peak_db"),
            "dur_ms": _ms(path, d["dur"], f"{where}.dur"),
        }
    if kind == "sound_event":
        d = _require_keys(path, spec, where, {"class", "score", "dur"}, set())
        if d["class"] not in SOUND_CLASSES:
            raise _fail(
                path,
                f"{where}.class: expected one of {SOUND_CLASSES}, got {d['class']!r}",
            )
        score = _int(path, d["score"], f"{where}.score")
        if not 0 <= score <= 1000:
            raise _fail(path, f"{where}.score: must be in 0..1000 permille")
        return {
            "class": d["class"],
            "score": score,
            "dur_ms": _ms(path, d["dur"], f"{where}.dur"),
        }
    if kind == "alarm":
        d = _require_keys(path, spec, where, {"pattern", "band", "dur"}, {"peak_db"})
        if d["pattern"] not in ALARM_PATTERNS:
            raise _fail(
                path,
                f"{where}.pattern: expected one of {ALARM_PATTERNS}, got {d['pattern']!r}",
            )
        band = _int(path, d["band"], f"{where}.band")
        if band not in ALARM_BANDS:
            raise _fail(
                path, f"{where}.band: expected one of {ALARM_BANDS} Hz, got {band}"
            )
        return {
            "pattern": d["pattern"],
            "band": band,
            "peak_db": _int(
                path, d.get("peak_db", DEFAULT_ALARM_PEAK_DB), f"{where}.peak_db"
            ),
            "dur_ms": _ms(path, d["dur"], f"{where}.dur"),
        }
    if kind == "speech":
        d = _require_keys(path, spec, where, {"peak_db", "dur"}, set())
        return {
            "peak_db": _int(path, d["peak_db"], f"{where}.peak_db"),
            "dur_ms": _ms(path, d["dur"], f"{where}.dur"),
        }
    if kind == "voice_turn":
        if spec is None:
            spec = {}
        if isinstance(spec, dict) and {"dur", "reply"} & set(spec):
            raise _fail(
                path,
                f"{where}: 'dur' and 'reply' were removed: the turn runs through the "
                "firmware's voice_turn_core, so its length is the start cue, the "
                "recording ('record') and the model's latency, and its reply is a "
                "'voice_responses' entry answering its voice_turn request",
            )
        d = _require_keys(path, spec, where, set(), {"record"})
        # The `listen` window voice_turn_request() is given; listen's default.
        record = (
            _ms(path, d["record"], f"{where}.record")
            if "record" in d
            else DEFAULT_LISTEN_WINDOW_MS
        )
        return {"record_ms": record}
    if kind == "console":
        if isinstance(spec, dict):
            spec = _require_keys(path, spec, where, {"line"}, set())["line"]
        if not isinstance(spec, str) or not spec:
            raise _fail(
                path, f"{where}: console expects a non-empty line, got {spec!r}"
            )
        return {"line": spec}
    if kind == "flag":
        if not isinstance(spec, dict) or len(spec) != 1:
            raise _fail(
                path, f"{where}: expected one {{flag-key: variant}}, got {spec!r}"
            )
        ((key, value),) = spec.items()
        if key not in FLAGS:
            raise _fail(path, f"{where}: unknown flag {key!r}; flags: {sorted(FLAGS)}")
        if value not in FLAGS[key]:
            raise _fail(
                path, f"{where}.{key}: expected one of {FLAGS[key]}, got {value!r}"
            )
        return {"key": key, "value": value}
    if kind == "link":
        d = _require_keys(path, spec, where, {"wifi", "key"}, set())
        return {
            "wifi": _bool(path, d["wifi"], f"{where}.wifi"),
            "key": _bool(path, d["key"], f"{where}.key"),
        }
    raise AssertionError(kind)  # unreachable: callers check EVENT_KINDS


def _parse_plant(path: Path, raw: object) -> PhysicsSpec | None:
    """The top-level ``plant:`` key: ``scripted``, or ``{physics: {arena, start}}``.

    Only the arena file's existence and top-level type are checked here; the
    plant owns the arena schema and validates it at ``init``.
    """
    if raw == "scripted":
        return None
    if not isinstance(raw, dict) or set(raw) != {"physics"}:
        raise _fail(
            path,
            f"plant: expected 'scripted' or {{physics: {{arena, start}}}}, got {raw!r}",
        )
    d = _require_keys(path, raw["physics"], "plant.physics", {"arena", "start"}, set())
    if not isinstance(d["arena"], str) or not d["arena"]:
        raise _fail(path, "plant.physics.arena: expected a path to an arena file")
    arena_path = Path(d["arena"])
    if not arena_path.is_absolute():
        # Against the scenario's twin directory, like a replay: binding.
        arena_path = path.resolve().parent.parent / arena_path
    if not arena_path.is_file():
        raise _fail(path, f"plant.physics.arena: no arena file at {arena_path}")
    try:
        arena = yaml.safe_load(arena_path.read_text(encoding="utf-8"))
    except yaml.YAMLError as exc:
        raise _fail(
            path, f"plant.physics.arena: {arena_path}: invalid YAML: {exc}"
        ) from exc
    if not isinstance(arena, dict):
        raise _fail(
            path,
            f"plant.physics.arena: {arena_path}: expected a mapping, got {arena!r}",
        )
    try:
        json.dumps(arena)
    except (TypeError, ValueError) as exc:
        raise _fail(
            path,
            f"plant.physics.arena: {arena_path}: cannot be sent to the plant as JSON ({exc})",
        ) from exc
    start = _require_keys(
        path, d["start"], "plant.physics.start", set(START_KEYS), set()
    )
    for key in START_KEYS:
        v = start[key]
        if isinstance(v, bool) or not isinstance(v, int | float):
            raise _fail(
                path, f"plant.physics.start.{key}: expected a number, got {v!r}"
            )
        if not math.isfinite(v):
            # The plant refuses it, and only once a physics run starts.
            raise _fail(
                path, f"plant.physics.start.{key}: expected a finite number, got {v!r}"
            )
    return PhysicsSpec(
        arena_path=arena_path, arena=arena, start={k: start[k] for k in START_KEYS}
    )


def _parse_world(
    path: Path,
    raw: object,
    duration_ms: int,
    config: dict[str, int | bool | str],
    physics: bool = False,
) -> list[WorldEvent]:
    if not isinstance(raw, list) or not raw:
        raise _fail(path, "world: expected a non-empty list of events")
    events: list[WorldEvent] = []
    for i, item in enumerate(raw):
        where = f"world[{i}]"
        if not isinstance(item, dict):
            raise _fail(path, f"{where}: expected a mapping, got {item!r}")
        kinds = [k for k in item if k in EVENT_KINDS]
        for k in item:
            if k in REMOVED_EVENT_KINDS:
                raise _fail(
                    path,
                    f"{where}: '{k}' events were removed: {REMOVED_EVENT_KINDS[k]}",
                )
        unknown = set(item) - set(EVENT_KINDS) - {"at", "every", "until"}
        if unknown:
            raise _fail(
                path,
                f"{where}: unknown key(s) {sorted(unknown)}; event kinds: {EVENT_KINDS}",
            )
        if len(kinds) != 1:
            raise _fail(
                path, f"{where}: expected exactly one event kind, found {kinds}"
            )
        if "at" not in item:
            raise _fail(path, f"{where}: missing 'at'")
        kind = kinds[0]
        if physics and kind in PLANT_EVENT_KINDS:
            raise _fail(
                path,
                f"{where}: '{kind}' events are not allowed with plant: physics: the "
                "plant produces the range and floor readings and renders each "
                "planner frame",
            )
        at = _ms(path, item["at"], f"{where}.at")
        fields = _event_fields(path, kind, item[kind], f"{where}.{kind}", config)
        times = [at]
        if "every" in item or "until" in item:
            if "every" not in item or "until" not in item:
                raise _fail(path, f"{where}: 'every' and 'until' go together")
            every = _ms(path, item["every"], f"{where}.every")
            until = _ms(path, item["until"], f"{where}.until")
            if every <= 0 or until < at:
                raise _fail(path, f"{where}: need every > 0 and until >= at")
            times = list(range(at, until + 1, every))
        for t in times:
            if t > duration_ms:
                raise _fail(
                    path, f"{where}: at {t} ms is past the duration {duration_ms} ms"
                )
            events.append(WorldEvent(t, kind, fields))
    # Stable sort: events at the same instant keep their file order.
    return sorted(events, key=lambda e: e.at_ms)


def build_body(
    call: str = "stop",
    args: dict[str, Any] | None = None,
    speak: str | None = None,
    tokens: dict[str, int] | int | None = None,
    note: dict[str, str] | None = None,
    greet_toy: dict[str, Any] | None = None,
) -> str:
    """A Gemini generateContent body in the shape gemini_parse_response() reads.

    Motion and speech are parallel ``functionCall`` parts, as the model sends
    them (gemini_parse.c scans every part; test_gemini_parse.c
    test_parse_speak_alongside_motion).
    """
    parts: list[dict[str, Any]] = [
        {"functionCall": {"name": call, "args": dict(args or {})}}
    ]
    if speak is not None:
        parts.append({"functionCall": {"name": "speak", "args": {"text": speak}}})
    if note is not None:
        parts.append({"functionCall": {"name": "note", "args": dict(note)}})
    if greet_toy is not None:
        parts.append({"functionCall": {"name": "greet_toy", "args": dict(greet_toy)}})
    if isinstance(tokens, int):
        prompt, output = tokens, 0
    elif isinstance(tokens, dict):
        prompt, output = tokens.get("prompt", 0), tokens.get("output", 0)
    else:
        prompt, output = DEFAULT_PROMPT_TOKENS, DEFAULT_OUTPUT_TOKENS
    body = {
        "candidates": [
            {"content": {"role": "model", "parts": parts}, "finishReason": "STOP"}
        ],
        "usageMetadata": {
            "promptTokenCount": prompt,
            "candidatesTokenCount": output,
            "totalTokenCount": prompt + output,
        },
    }
    return json.dumps(body, separators=(",", ":"))


def _parse_response(path: Path, raw: object, where: str) -> InlineResponse:
    d = _require_keys(
        path,
        raw,
        where,
        {"status"},
        {"latency", "body", "call", "args", "speak", "tokens", "note", "greet_toy"},
    )
    status = _int(path, d["status"], f"{where}.status")
    if status not in (200, 429, 500, -1) and not 100 <= status <= 599:
        raise _fail(
            path, f"{where}.status: expected an HTTP status or -1, got {status}"
        )
    latency = _ms(path, d.get("latency", "1s"), f"{where}.latency")
    shorthand = {"call", "args", "speak", "tokens", "note", "greet_toy"} & set(d)
    if "body" in d and shorthand:
        raise _fail(
            path, f"{where}: give either 'body' or {sorted(shorthand)}, not both"
        )
    if "body" in d:
        body = d["body"]
        if isinstance(body, dict):
            body = json.dumps(body, separators=(",", ":"))
        if not isinstance(body, str):
            raise _fail(path, f"{where}.body: expected a JSON string or mapping")
    elif status == 200:
        call = d.get("call", "stop")
        if call not in MOTION_CALLS:
            raise _fail(
                path, f"{where}.call: expected one of {MOTION_CALLS}, got {call!r}"
            )
        args = d.get("args") or {}
        if not isinstance(args, dict):
            raise _fail(path, f"{where}.args: expected a mapping")
        speak = d.get("speak")
        if speak is not None and (not isinstance(speak, str) or not speak):
            raise _fail(path, f"{where}.speak: expected a non-empty string")
        tokens = d.get("tokens")
        if tokens is not None and not isinstance(tokens, int | dict):
            raise _fail(path, f"{where}.tokens: expected an int or {{prompt, output}}")
        note = d.get("note")
        if note is not None:
            note = _require_keys(path, note, f"{where}.note", {"kind", "text"}, set())
            if note["kind"] not in NOTE_KINDS:
                raise _fail(
                    path,
                    f"{where}.note.kind: expected one of {NOTE_KINDS}, got {note['kind']!r}",
                )
            if not isinstance(note["text"], str) or not note["text"]:
                raise _fail(path, f"{where}.note.text: expected a non-empty string")
        greet_toy = d.get("greet_toy")
        if greet_toy is not None:
            greet_toy = _require_keys(
                path,
                greet_toy,
                f"{where}.greet_toy",
                set(GREET_TOY_KEYS),
                set(GREET_TOY_BANTER_KEYS),
            )
            box = greet_toy["box_2d"]
            if not (
                isinstance(box, list)
                and len(box) == 4
                and all(isinstance(v, int) for v in box)
            ):
                raise _fail(
                    path, f"{where}.greet_toy.box_2d: expected four integers 0..1000"
                )
        body = build_body(call, args, speak, tokens, note, greet_toy)
    else:
        if shorthand:
            raise _fail(
                path, f"{where}: {sorted(shorthand)} only make sense with status 200"
            )
        body = ""
    return InlineResponse(status=status, latency_ms=latency, body=body)


def build_voice_body(reply: str) -> str:
    """A generateContent body with one text part, as gemini_parse_voice_reply() reads it."""
    body = {
        "candidates": [
            {
                "content": {"role": "model", "parts": [{"text": reply}]},
                "finishReason": "STOP",
            }
        ]
    }
    return json.dumps(body, separators=(",", ":"), ensure_ascii=False)


def _parse_voice_response(path: Path, raw: object, where: str) -> InlineResponse:
    """A scripted reply to a voice_turn request: ``{status, latency, reply | body}``.

    ``reply`` is the model's text (``__IGNORE__`` for speech not addressed to
    the robot); ``body`` a raw generateContent body.
    """
    d = _require_keys(path, raw, where, {"status"}, {"latency", "reply", "body"})
    status = _int(path, d["status"], f"{where}.status")
    if status != -1 and not 100 <= status <= 599:
        raise _fail(
            path, f"{where}.status: expected an HTTP status or -1, got {status}"
        )
    latency = _ms(path, d.get("latency", "1s"), f"{where}.latency")
    if "reply" in d and "body" in d:
        raise _fail(path, f"{where}: give either 'reply' or 'body', not both")
    if "body" in d:
        body = d["body"]
        if isinstance(body, dict):
            body = json.dumps(body, separators=(",", ":"))
        if not isinstance(body, str):
            raise _fail(path, f"{where}.body: expected a JSON string or mapping")
    elif "reply" in d:
        reply = d["reply"]
        if not isinstance(reply, str) or not reply:
            raise _fail(path, f"{where}.reply: expected a non-empty string")
        if status != 200:
            raise _fail(path, f"{where}.reply only makes sense with status 200")
        body = build_voice_body(reply)
    elif status == 200:
        raise _fail(path, f"{where}: status 200 needs 'reply' or 'body'")
    else:
        body = ""
    return InlineResponse(status=status, latency_ms=latency, body=body)


def _binding(path: Path, value: object, where: str) -> str:
    if not isinstance(value, str) or not (
        value == "inline" or (value.startswith("replay:") and len(value) > 7)
    ):
        raise _fail(
            path, f"{where}: expected 'inline' or 'replay:<dir>', got {value!r}"
        )
    return value


def load_scenario(path: str | Path) -> Scenario:
    """Load and validate one scenario file."""
    from .assertions import validate_expectation  # local import: assertions imports us

    path = Path(path)
    try:
        raw = yaml.safe_load(path.read_text(encoding="utf-8"))
    except yaml.YAMLError as exc:
        raise _fail(path, f"invalid YAML: {exc}") from exc
    if not isinstance(raw, dict):
        raise _fail(path, "top level must be a mapping")
    unknown = set(raw) - _TOP_KEYS
    if unknown:
        raise _fail(
            path,
            f"unknown top-level key(s) {sorted(unknown)}; allowed {sorted(_TOP_KEYS)}",
        )
    for key in ("id", "seed", "duration", "world", "models", "expect"):
        if key not in raw:
            raise _fail(path, f"missing required key '{key}'")
    sid = raw["id"]
    if not isinstance(sid, str) or not re.fullmatch(r"[a-z0-9][a-z0-9-]*", sid):
        raise _fail(path, f"id: expected a kebab-case string, got {sid!r}")
    if sid != path.stem:
        raise _fail(path, f"id {sid!r} must match the file name {path.stem!r}")
    stories = raw.get("stories", [])
    if not isinstance(stories, list) or not all(isinstance(s, str) for s in stories):
        raise _fail(path, "stories: expected a list of story IDs")
    seed = _int(path, raw["seed"], "seed")
    if not 0 <= seed <= SEED_MAX:
        raise _fail(path, f"seed: expected 0..{SEED_MAX}, got {seed}")
    duration_ms = _ms(path, raw["duration"], "duration")
    if duration_ms <= 0:
        raise _fail(path, "duration: must be > 0")

    config_raw = raw.get("config") or {}
    _require_keys(path, config_raw, "config", set(), set(CONFIG_KEYS))
    config: dict[str, int | bool | str] = {}
    for k, v in config_raw.items():
        if k in CONFIG_BOOL_KEYS:
            config[k] = _bool(path, v, f"config.{k}")
        elif k == "sound_events":
            # Unquoted, YAML reads off and on as false and true.
            v = {False: "off", True: "on"}.get(v, v) if isinstance(v, bool) else v
            if v not in SOUND_MODES:
                raise _fail(
                    path, f"config.{k}: expected one of {SOUND_MODES}, got {v!r}"
                )
            config[k] = v
        else:
            config[k] = _int(path, v, f"config.{k}")

    plant = _parse_plant(path, raw.get("plant", "scripted"))
    world = _parse_world(
        path, raw["world"], duration_ms, config, physics=plant is not None
    )

    models = _require_keys(path, raw["models"], "models", {"planner"}, {"voice"})
    binding = _binding(path, models["planner"], "models.planner")
    voice_binding = (
        _binding(path, models["voice"], "models.voice") if "voice" in models else None
    )

    responses_raw = raw.get("responses", [])
    if not isinstance(responses_raw, list):
        raise _fail(path, "responses: expected a list")
    responses = [
        _parse_response(path, r, f"responses[{i}]") for i, r in enumerate(responses_raw)
    ]
    default = (
        _parse_response(path, raw["default"], "default")
        if raw.get("default") is not None
        else None
    )
    if binding == "inline" and not responses and default is None:
        raise _fail(
            path,
            "models.planner is 'inline' but neither 'responses' nor 'default' given",
        )
    if binding != "inline" and (responses or default is not None):
        raise _fail(
            path, "'responses'/'default' only apply when models.planner is 'inline'"
        )

    voice_raw = raw.get("voice_responses", [])
    if not isinstance(voice_raw, list):
        raise _fail(path, "voice_responses: expected a list")
    voice_responses = [
        _parse_voice_response(path, r, f"voice_responses[{i}]")
        for i, r in enumerate(voice_raw)
    ]
    voice_default = (
        _parse_voice_response(path, raw["voice_default"], "voice_default")
        if raw.get("voice_default") is not None
        else None
    )
    if voice_binding is None and (voice_responses or voice_default is not None):
        raise _fail(
            path,
            "'voice_responses'/'voice_default' need models.voice: inline",
        )
    if voice_binding == "inline" and not voice_responses and voice_default is None:
        raise _fail(
            path,
            "models.voice is 'inline' but neither 'voice_responses' nor "
            "'voice_default' given",
        )
    if voice_binding not in (None, "inline") and (
        voice_responses or voice_default is not None
    ):
        raise _fail(
            path,
            "'voice_responses'/'voice_default' only apply when models.voice is 'inline'",
        )

    expect = raw["expect"]
    if not isinstance(expect, list) or not expect:
        raise _fail(path, "expect: expected a non-empty list of assertions")

    rubric = raw.get("rubric", [])
    if not isinstance(rubric, list) or not all(isinstance(r, str) for r in rubric):
        raise _fail(path, "rubric: expected a list of rubric names")
    for name in rubric:
        if not (path.resolve().parent.parent / "rubrics" / f"{name}.md").is_file():
            raise _fail(path, f"rubric: no rubrics/{name}.md beside the scenarios")
    live_expect: list[Any] = []
    if "live" in raw:
        live = _require_keys(path, raw["live"], "live", {"expect"}, set())
        live_expect = live["expect"]
        if not isinstance(live_expect, list) or not live_expect:
            raise _fail(path, "live.expect: expected a non-empty list of assertions")
        frames = [e for e in world if e.kind == "frame"]
        if plant is None and not (frames and all("jpeg" in e.fields for e in frames)):
            raise _fail(
                path,
                "live: needs plant: physics, or a jpeg on every frame; a scene that "
                "is only a name has no picture to send to a model (ADR-041 section 7)",
            )
        if binding != "inline":
            raise _fail(path, "live: needs models.planner: inline as the stand-in")
    elif rubric:
        raise _fail(path, "rubric: only a scenario with 'live' is judged")
    persona = raw.get("persona")
    if persona is not None and not isinstance(persona, str):
        raise _fail(path, "persona: expected a string")

    scenario = Scenario(
        id=sid,
        path=path,
        stories=list(stories),
        seed=seed,
        duration_ms=duration_ms,
        config=config,
        world=world,
        planner_binding=binding,
        responses=responses,
        default_response=default,
        voice_binding=voice_binding,
        voice_responses=voice_responses,
        voice_default=voice_default,
        expect=list(expect),
        persona=persona,
        live_expect=list(live_expect),
        rubric=list(rubric),
        plant=plant,
    )
    for i, item in enumerate(expect):
        validate_expectation(scenario, item, f"expect[{i}]")
    for i, item in enumerate(live_expect):
        validate_expectation(scenario, item, f"live.expect[{i}]")
    return scenario


def load_scenarios(paths: list[str | Path]) -> list[Scenario]:
    """Load several scenarios; refuse duplicate ids."""
    out: list[Scenario] = []
    seen: dict[str, Path] = {}
    for p in paths:
        s = load_scenario(p)
        if s.id in seen:
            raise ScenarioError(
                f"{p}: duplicate scenario id {s.id!r} (also {seen[s.id]})"
            )
        seen[s.id] = s.path
        out.append(s)
    return out
