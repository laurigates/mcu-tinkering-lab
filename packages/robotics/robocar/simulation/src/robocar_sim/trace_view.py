"""Replay behaviour-twin traces in a browser: one self-contained HTML page each.

The twin harness writes one JSONL trace per scenario (``--traces``, ADR-030).
This module joins a trace with its scenario's arena and start pose, redraws
what the rangefinders and floor sensors saw at every pose with the plant's own
geometry (:meth:`~robocar_sim.plant.Plant.sense`), and writes a page that
shows the robot in 3D (three.js, loaded from a CDN) above a timeline of the
wheels, the sensors and the planner's records.

The pages are Jinja2 templates in ``templates/``: a shared layout
(``base.html``), macros (``components.html``) and one template per page. The
stylesheet and the page script are plain files under ``templates/assets/``,
inlined verbatim, so each page stays one self-contained file. It needs the
core dependencies and the ``view`` extra (Jinja2); the page needs a browser.

.. code-block:: sh

    python -m robocar_sim.trace_view --traces ../twin/build/traces \\
        --out ../twin/build/view ../twin/scenarios/us-d5-stops-short-of-wall.yaml
"""

from __future__ import annotations

import argparse
import base64
import functools
import json
import math
import sys
from collections.abc import Mapping, Sequence
from pathlib import Path
from typing import Any, cast

import numpy as np
import yaml
from jinja2 import Environment, PackageLoader, StrictUndefined, select_autoescape
from markupsafe import Markup

from .arena import Arena, parse_arena
from .plant import Plant, Pose, default_config
from .texture import GRAIN_CM, face_colour, floor_colour

ORIGIN = {"x_cm": 0, "y_cm": 0, "heading_deg": 0}
# Baked textures: one texel per grain cell, coarser where a side would pass MAX_TEXELS.
MAX_TEXELS = 1024
# The ground is baked this far past the floor polygon's bounds, more coarsely;
# past that the page draws it in its base colour.
GROUND_MARGIN_CM = 200.0
GROUND_MAX_TEXELS = 512


class ViewError(ValueError):
    """A trace or scenario the viewer cannot read. The message names the file."""


# --- inputs -------------------------------------------------------------------


def robot_model(config: Mapping[str, Any] | None = None) -> dict[str, Any]:
    """The figures the page draws the robot from, in cm, taken from ``plant.yaml``.

    Only what the plant simulates is here, so the page shows the robot the
    trace was made with: the head is placed and its camera aimed from the same
    ``camera`` figures :meth:`~robocar_sim.plant.Plant.render_luma` uses. Parts
    the plant does not model (the carrier PCB, the motors, the servos) are
    drawn by the page at nominal sizes.
    """
    config = default_config() if config is None else config
    rangers = config["rangefinders"]
    return {
        "chassis": dict(config["chassis"]),
        "wheels": dict(config["wheels"]),
        "rangefinders": {
            "min_cm": rangers["min_cm"],
            "max_cm": rangers["max_cm"],
            "front": dict(rangers["front"]),
            "rear": dict(rangers["rear"]),
        },
        "floor_sensors": {k: dict(v) for k, v in config["floor_sensors"].items()},
        "camera": json.loads(json.dumps(config["camera"])),
    }


def load_trace(path: str | Path) -> list[dict[str, Any]]:
    """Read a trace, ordered by ``at_ms``; records at the same time keep their order.

    The harness appends each ``pose`` record as the plant answers a tick, so a
    pose can precede planner records stamped earlier.
    """
    path = Path(path)
    records = []
    with open(path, encoding="utf-8") as f:
        for number, line in enumerate(f, start=1):
            if not line.strip():
                continue
            try:
                record = json.loads(line)
            except json.JSONDecodeError as e:
                raise ViewError(f"{path}:{number}: not JSON: {e}") from e
            if not isinstance(record, dict) or not isinstance(record.get("at_ms"), int):
                raise ViewError(
                    f"{path}:{number}: expected a record with an integer at_ms"
                )
            records.append(record)
    return sorted(records, key=lambda r: r["at_ms"])


def load_scenario(path: str | Path) -> dict[str, Any]:
    """The parts of a scenario file the page needs: id, stories, seed, arena, start.

    The arena path resolves against the twin directory (the scenario
    directory's parent), as the harness resolves it. A scenario without
    ``plant: physics`` has no arena and starts at the origin.
    """
    path = Path(path)
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as e:
        raise ViewError(f"{path}: {e}") from e
    if not isinstance(data, dict) or not isinstance(data.get("id"), str):
        raise ViewError(f"{path}: expected a scenario mapping with an id")
    arena = None
    start = dict(ORIGIN)
    physics = (
        data.get("plant", {}).get("physics")
        if isinstance(data.get("plant"), dict)
        else None
    )
    if physics:
        arena_path = Path(physics["arena"])
        if not arena_path.is_absolute():
            arena_path = path.resolve().parent.parent / arena_path
        try:
            arena = yaml.safe_load(arena_path.read_text(encoding="utf-8"))
        except (OSError, yaml.YAMLError) as e:
            raise ViewError(f"{path}: arena {arena_path}: {e}") from e
        start = dict(physics["start"])
    return {
        "id": data["id"],
        "stories": list(data.get("stories", [])),
        "seed": data.get("seed", 0),
        "arena": arena,
        "start": start,
    }


# --- the view -------------------------------------------------------------------


def _texels(
    width_cm: float, height_cm: float, max_texels: int = MAX_TEXELS
) -> tuple[int, int, float]:
    """Texel counts and centimetres per texel for a surface of this size."""
    cm = GRAIN_CM
    while max(width_cm, height_cm) / cm > max_texels:
        cm *= 2.0
    return max(1, math.ceil(width_cm / cm)), max(1, math.ceil(height_cm / cm)), cm


def _encode(rgb: np.ndarray) -> str:
    texels = np.clip(np.floor(rgb + 0.5), 0.0, 255.0).astype(np.uint8)
    return base64.b64encode(texels.tobytes()).decode("ascii")


def surface_textures(arena: Arena) -> dict[str, Any]:
    """The arena's surfaces as the page draws them: the plant's own texels.

    Each texture is RGB, row-major, row 0 at the low edge (the floor's
    minimum y, a face's floor line), sampled at texel centres with
    :mod:`robocar_sim.texture`, the functions the render uses, before the
    render's distance shading. The page lights them itself.
    """
    s = arena.surfaces
    xs = [p[0] for p in arena.floor]
    ys = [p[1] for p in arena.floor]
    x0, y0 = min(xs), min(ys)
    w, h, cm = _texels(max(xs) - x0, max(ys) - y0)
    gx, gy = np.meshgrid(x0 + (np.arange(w) + 0.5) * cm, y0 + (np.arange(h) + 0.5) * cm)
    floor = {
        "x0": x0,
        "y0": y0,
        "w": w,
        "h": h,
        "cm": cm,
        "rgb": _encode(floor_colour(s, arena.floor_rgb(), gx, gy)),
    }
    walls = []
    for i, wall in enumerate(arena.walls):
        span = math.dist(wall.start, wall.end)
        w, h, cm = _texels(span, s.wall_height_cm)
        gs, gz = np.meshgrid((np.arange(w) + 0.5) * cm, (np.arange(h) + 0.5) * cm)
        colour = face_colour(
            arena.wall_rgb(wall),
            arena.wall_pattern(wall),
            s.wall_contrast,
            s.wall_grain,
            i,
            gs,
            gz,
        )
        walls.append({"w": w, "h": h, "cm": cm, "rgb": _encode(colour)})
    ground = None
    if s.ground is not None:
        gx0, gy0 = x0 - GROUND_MARGIN_CM, y0 - GROUND_MARGIN_CM
        w, h, cm = _texels(
            max(xs) - x0 + 2 * GROUND_MARGIN_CM,
            max(ys) - y0 + 2 * GROUND_MARGIN_CM,
            GROUND_MAX_TEXELS,
        )
        gx, gy = np.meshgrid(
            gx0 + (np.arange(w) + 0.5) * cm, gy0 + (np.arange(h) + 0.5) * cm
        )
        ground = {
            "depth_cm": s.ground.depth_cm,
            "base": list(s.ground.rgb),
            "x0": gx0,
            "y0": gy0,
            "w": w,
            "h": h,
            "cm": cm,
            "rgb": _encode(floor_colour(arena.ground_surfaces(), s.ground.rgb, gx, gy)),
        }
    return {
        "floor": floor,
        "ground": ground,
        "walls": walls,
        "wall_height_cm": s.wall_height_cm,
        "obstacle_height_cm": s.obstacle_height_cm,
        "obstacles": [list(arena.obstacle_rgb(o)) for o in arena.obstacles],
        "ceiling": (
            None
            if s.ceiling_height_cm is None
            else {"height_cm": s.ceiling_height_cm, "rgb": list(arena.ceiling_rgb())}
        ),
    }


def _frame(
    plant: Plant | None,
    at_ms: int,
    pose: Mapping[str, Any],
    collided: bool,
    off_floor: bool,
) -> dict[str, Any]:
    frame: dict[str, Any] = {
        "at_ms": at_ms,
        "x_cm": pose["x_cm"],
        "y_cm": pose["y_cm"],
        "heading_deg": pose["heading_deg"],
        "collided": collided,
        "off_floor": off_floor,
        "range_cm": None,
        "floor": None,
    }
    if plant is not None:
        reading = plant.sense(Pose(pose["x_cm"], pose["y_cm"], pose["heading_deg"]))
        frame["range_cm"] = {
            "front": reading.range_cm.front,
            "rear": reading.range_cm.rear,
        }
        frame["floor"] = {"front": reading.floor.front, "rear": reading.floor.rear}
    return frame


def build_view(
    scenario: Mapping[str, Any],
    trace: Sequence[Mapping[str, Any]],
    config: Mapping[str, Any] | None = None,
) -> dict[str, Any]:
    """Join a scenario and its trace into the data the page plays back.

    ``frames`` holds the start pose at 0 ms and then one entry per ``pose``
    record, each with the noise-free readings at that pose. Every other
    record is passed through in ``events``.
    """
    config = default_config() if config is None else config
    arena = scenario["arena"]
    plant = (
        Plant(arena, seed=0, start=Pose(**scenario["start"]), config=config)
        if arena is not None
        else None
    )
    frames = [_frame(plant, 0, scenario["start"], False, False)]
    events = []
    for record in trace:
        if record["t"] == "pose":
            frames.append(
                _frame(
                    plant,
                    record["at_ms"],
                    record,
                    bool(record.get("collided")),
                    bool(record.get("off_floor")),
                )
            )
        else:
            events.append(dict(record))
    done = [r["at_ms"] for r in trace if r["t"] == "done"]
    duration = done[-1] if done else max((r["at_ms"] for r in trace), default=0)
    return {
        "meta": {
            "id": scenario["id"],
            "stories": list(scenario["stories"]),
            "seed": scenario["seed"],
            "physics": arena is not None,
        },
        "robot": robot_model(config),
        "arena": arena,
        "surfaces": surface_textures(parse_arena(arena)) if arena is not None else None,
        "frames": frames,
        "events": events,
        "duration_ms": duration,
    }


# --- the page -------------------------------------------------------------------


def script_json(value: Any) -> Markup:
    """``value`` as compact JSON that is safe inside a ``<script>`` element."""
    # "</" inside a <script> element ends it whatever its type; JSON allows
    # the escaped slash, so the data reads back unchanged.
    return Markup(json.dumps(value, separators=(",", ":")).replace("</", "<\\/"))


@functools.cache
def environment() -> Environment:
    """The templates, autoescaped, with ``asset()`` and the ``script_json`` filter.

    ``asset(name)`` inlines a file under ``templates/assets/`` as it is, not
    parsed as a template, so a stylesheet or script needs no Jinja escaping.
    An undefined name in a template is an error, not an empty string.
    """
    loader = PackageLoader("robocar_sim", "templates")
    env = Environment(
        loader=loader,
        autoescape=select_autoescape(["html"]),
        undefined=StrictUndefined,
        trim_blocks=True,
        lstrip_blocks=True,
        keep_trailing_newline=True,
    )

    def asset(name: str) -> Markup:
        source, _, _ = loader.get_source(env, f"assets/{name}")
        return Markup(source)

    # ty infers env.globals from Jinja's default entries alone; it takes any callable.
    cast("dict[str, Any]", env.globals)["asset"] = asset
    env.filters["script_json"] = script_json
    return env


def page_entry(scenario: Mapping[str, Any]) -> dict[str, Any]:
    """What the scenario selector and the index show for a scenario's page."""
    return {
        "id": scenario["id"],
        "stories": list(scenario["stories"]),
        "physics": scenario["arena"] is not None,
    }


def render_html(
    view: Mapping[str, Any], pages: Sequence[Mapping[str, Any]] = ()
) -> str:
    """The page for one view, with the view embedded as JSON.

    ``pages`` are the pages written alongside it (:func:`page_entry`, this
    one included); with two or more the header links them with a selector
    and previous/next buttons.
    """
    title = str(view.get("meta", {}).get("id", "trace"))
    ids = [p["id"] for p in pages]
    if pages and title not in ids:
        raise ValueError(f"{title}: not among the pages {ids}")
    template = environment().get_template("trace_view.html")
    return template.render(title=title, view=view, pages=list(pages))


def render_index(entries: Sequence[Mapping[str, Any]]) -> str:
    """The index: forwards to the first page, and lists them all without script."""
    return environment().get_template("trace_index.html").render(entries=entries)


# --- the command ----------------------------------------------------------------


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="python -m robocar_sim.trace_view",
        description="Write a replay page for each scenario's twin trace, and an index.",
    )
    parser.add_argument("scenarios", nargs="+", type=Path, help="scenario YAML files")
    parser.add_argument(
        "--traces", type=Path, required=True, help="the harness's --traces directory"
    )
    parser.add_argument(
        "--out", type=Path, required=True, help="directory to write pages to"
    )
    args = parser.parse_args(argv)

    args.out.mkdir(parents=True, exist_ok=True)
    # Find every scenario's trace first, so each page can link all the others.
    found = []
    missing = False
    for path in args.scenarios:
        scenario = load_scenario(path)
        trace_path = args.traces / f"{scenario['id']}.jsonl"
        if not trace_path.is_file():
            print(f"{scenario['id']}: no trace at {trace_path}", file=sys.stderr)
            missing = True
            continue
        found.append((scenario, trace_path))
    pages = [page_entry(scenario) for scenario, _ in found]
    for scenario, trace_path in found:
        view = build_view(scenario, load_trace(trace_path))
        page = render_html(view, pages)
        (args.out / f"{scenario['id']}.html").write_text(page, encoding="utf-8")
    (args.out / "index.html").write_text(render_index(pages), encoding="utf-8")
    print(f"{len(pages)} page(s) in {args.out / 'index.html'}", file=sys.stderr)
    return 1 if missing else 0


if __name__ == "__main__":
    raise SystemExit(main())
