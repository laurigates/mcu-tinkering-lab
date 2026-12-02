"""The arena schema: the floor the robot stands on, walls and obstacles (ADR-036).

This module is the one owner of the schema. The twin harness forwards an arena
file as a mapping without reading it, and :func:`parse_arena` here decides
whether it is valid.

Units are centimetres and degrees. Heading 0 points along +x and angles grow
counter-clockwise. Unknown keys are an error.

.. code-block:: yaml

    floor:                                   # required: polygon the robot stands on
      - [-50, -60]
      - [150, -60]
      - [150, 60]
      - [-50, 60]
    walls:                                   # optional: seen by rangefinders, hit by the chassis
      - {from: [150, -60], to: [150, 60]}
    obstacles:                               # optional
      - {box: {center: [80, 0], size: [20, 30], heading_deg: 0}}
      - {cylinder: {center: [40, 30], radius_cm: 5}}

A box's ``size`` is its extent along and across its own heading.

What the head camera sees of each surface (ADR-041 section 3) is optional,
with the defaults below. A wall or an obstacle may set its own ``luma`` beside
its geometry (``{from: ..., to: ..., luma: 170}``, ``{box: {...}, luma: 60}``).
Anywhere a ``luma`` is allowed, an ``rgb: [r, g, b]`` may stand instead (not
both): the camera is a colour sensor, and the planner's frame is a colour JPEG
(ADR-041 section 7). A ``luma`` is the grey ``[luma, luma, luma]``.

.. code-block:: yaml

    surfaces:
      floor: {luma: 90, tile_cm: 20, tile_contrast: 24}    # a world-anchored checker
      wall: {rgb: [200, 190, 160], height_cm: 100}
      obstacle: {luma: 170, height_cm: 20}

Texture is optional too (robocar_sim.texture), off by default:

.. code-block:: yaml

    surfaces:
      floor: {pattern: planks, plank_cm: 120, grain: 0}   # checker (default), planks, tiles
      wall: {pattern: plain, contrast: 24, grain: 0}      # plain (default), brick
      obstacle: {grain: 0}

A ground is optional too: ``ground: {depth_cm: 0}`` is a level, unbounded
plane ``depth_cm`` below the floor, seen past the floor polygon's edge. It
takes the floor's keys, and those it leaves out are the floor's, so
``ground: {}`` lets the floor run on past where the robot may drive;
``ground: {depth_cm: 75, rgb: [...]}`` is the room under a table top.

A ceiling is optional: ``ceiling: {luma: 235, height_cm: 250}`` (defaults
shown; ``rgb`` may stand for ``luma``) puts a level plane at that height over
the whole arena, so a rising ray meets it rather than the background.

``tile_cm`` is a plank's width or a tile's side, and ``tile_contrast`` the
range of the boards' or tiles' tones. A wall may set its own ``pattern``. A
``grain`` is the range of noise per half-centimetre cell added to every channel.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any

import yaml

Point = tuple[float, float]

# A coordinate beyond this is a typing mistake, not an arena (10 km).
MAX_COORD_CM = 1_000_000.0


LUMA_MAX = 255

Rgb = tuple[int, int, int]

# What robocar_sim.texture can draw: the floor, and a wall's or a box's face.
FLOOR_PATTERNS = ("checker", "planks", "tiles")
FACE_PATTERNS = ("plain", "brick")
# A ceiling given without a height: a room's 2.5 m.
CEILING_HEIGHT_CM = 250.0


class ArenaError(ValueError):
    """The arena description is not valid. The message names the offending key."""


@dataclass(frozen=True)
class Wall:
    """A straight wall with no thickness, from ``start`` to ``end`` (cm)."""

    start: Point
    end: Point
    luma: int | None = None
    rgb: Rgb | None = None
    pattern: str | None = None


@dataclass(frozen=True)
class Box:
    """A rectangular obstacle: ``size`` is (along, across) its heading, in cm."""

    center: Point
    size: Point
    heading_deg: float = 0.0
    luma: int | None = None
    rgb: Rgb | None = None


@dataclass(frozen=True)
class Cylinder:
    """A round obstacle seen from above."""

    center: Point
    radius_cm: float
    luma: int | None = None
    rgb: Rgb | None = None


@dataclass(frozen=True)
class Ground:
    """The room's floor past the arena's floor polygon (ADR-041 section 8).

    A level, unbounded plane ``depth_cm`` below the arena's floor: 0 for a
    floor that runs on past where the robot may drive, a table's height for
    the room under a table top. Its look takes the floor's keys; any it does
    not set are the arena floor's, so ``ground: {}`` continues the floor.
    """

    depth_cm: float
    rgb: Rgb
    pattern: str
    tile_cm: float
    tile_contrast: int
    plank_cm: float
    grain: int


@dataclass(frozen=True)
class Surfaces:
    """What the head camera sees of the arena's surfaces (ADR-041 section 3).

    The floor is a checker of ``tile_cm`` squares anchored to the arena's
    origin, the floor's colour plus or minus half of ``tile_contrast`` on each
    channel. Walls and obstacles are ``height_cm`` tall and darken with
    distance in the render. A ``*_rgb`` set replaces its ``*_luma``.

    ``floor_pattern`` is the checker, ``planks`` (``tile_cm`` wide,
    ``plank_cm`` long) or ``tiles``; ``wall_pattern`` is ``plain`` or
    ``brick``, toned within ``wall_contrast``; a ``*_grain`` adds noise of
    that range per half-centimetre cell (robocar_sim.texture).
    ``ceiling_height_cm`` set puts a level, unbounded ceiling at that height;
    without it a ray that rises meets nothing. Every value is a
    starting point, not a measurement of a room.
    """

    floor_luma: int = 90
    tile_cm: float = 20.0
    tile_contrast: int = 24
    wall_luma: int = 230
    wall_height_cm: float = 100.0
    obstacle_luma: int = 170
    obstacle_height_cm: float = 20.0
    floor_rgb: Rgb | None = None
    wall_rgb: Rgb | None = None
    obstacle_rgb: Rgb | None = None
    floor_pattern: str = "checker"
    plank_cm: float = 120.0
    floor_grain: int = 0
    wall_pattern: str = "plain"
    wall_contrast: int = 24
    wall_grain: int = 0
    obstacle_grain: int = 0
    ceiling_height_cm: float | None = None
    ceiling_luma: int = 235
    ceiling_rgb: Rgb | None = None
    ground: Ground | None = None


@dataclass(frozen=True)
class Arena:
    """A validated arena. Build one with :func:`parse_arena` or :func:`load_arena`."""

    floor: tuple[Point, ...]
    walls: tuple[Wall, ...] = ()
    obstacles: tuple[Box | Cylinder, ...] = ()
    surfaces: Surfaces = Surfaces()

    def floor_rgb(self) -> Rgb:
        """The floor's colour: its ``rgb``, else its grey ``luma``."""
        return _colour(self.surfaces.floor_rgb, self.surfaces.floor_luma)

    def wall_rgb(self, wall: Wall) -> Rgb:
        """The wall's own colour, else the arena's wall default."""
        if wall.rgb is not None or wall.luma is not None:
            return _colour(wall.rgb, wall.luma)
        return _colour(self.surfaces.wall_rgb, self.surfaces.wall_luma)

    def ground_surfaces(self) -> Surfaces:
        """The surfaces with the floor's look replaced by the ground's.

        :func:`robocar_sim.texture.floor_colour` draws the ground from it.
        """
        g = self.surfaces.ground
        assert g is not None
        return replace(
            self.surfaces,
            floor_rgb=g.rgb,
            floor_pattern=g.pattern,
            tile_cm=g.tile_cm,
            tile_contrast=g.tile_contrast,
            plank_cm=g.plank_cm,
            floor_grain=g.grain,
        )

    def ceiling_rgb(self) -> Rgb:
        """The ceiling's colour: its ``rgb``, else its grey ``luma``."""
        return _colour(self.surfaces.ceiling_rgb, self.surfaces.ceiling_luma)

    def wall_pattern(self, wall: Wall) -> str:
        """The wall's own pattern, else the arena's wall default."""
        return wall.pattern if wall.pattern is not None else self.surfaces.wall_pattern

    def obstacle_rgb(self, obstacle: Box | Cylinder) -> Rgb:
        """The obstacle's own colour, else the arena's obstacle default."""
        if obstacle.rgb is not None or obstacle.luma is not None:
            return _colour(obstacle.rgb, obstacle.luma)
        return _colour(self.surfaces.obstacle_rgb, self.surfaces.obstacle_luma)

    def on_floor(self, x_cm: float, y_cm: float) -> bool:
        """Whether a point is inside the floor polygon (even-odd rule)."""
        inside = False
        n = len(self.floor)
        for i in range(n):
            x1, y1 = self.floor[i]
            x2, y2 = self.floor[(i + 1) % n]
            if (y1 > y_cm) != (y2 > y_cm):
                x_cross = x1 + (y_cm - y1) * (x2 - x1) / (y2 - y1)
                if x_cm < x_cross:
                    inside = not inside
        return inside


def _number(value: Any, where: str) -> float:
    # bool is an int in Python; "true" is never a coordinate.
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ArenaError(f"{where}: expected a number, got {value!r}")
    number = float(value)
    if not math.isfinite(number):
        raise ArenaError(f"{where}: expected a finite number, got {value!r}")
    return number


def _coordinate(value: Any, where: str) -> float:
    number = _number(value, where)
    if abs(number) > MAX_COORD_CM:
        raise ArenaError(f"{where}: {value!r} is outside +/-{MAX_COORD_CM:g} cm")
    return number


def _positive(value: Any, where: str) -> float:
    number = _number(value, where)
    if number <= 0 or number > MAX_COORD_CM:
        raise ArenaError(
            f"{where}: expected a size in (0, {MAX_COORD_CM:g}] cm, got {value!r}"
        )
    return number


def _depth(value: Any, where: str) -> float:
    number = _number(value, where)
    if number < 0 or number > MAX_COORD_CM:
        raise ArenaError(
            f"{where}: expected a depth in [0, {MAX_COORD_CM:g}] cm, got {value!r}"
        )
    return number


def _luma(value: Any, where: str) -> int:
    if (
        isinstance(value, bool)
        or not isinstance(value, int)
        or not 0 <= value <= LUMA_MAX
    ):
        raise ArenaError(f"{where}: expected an integer 0..{LUMA_MAX}, got {value!r}")
    return value


def _colour(rgb: Rgb | None, luma: int | None) -> Rgb:
    if rgb is not None:
        return rgb
    assert luma is not None
    return (luma, luma, luma)


def _pattern(value: Any, where: str, names: tuple[str, ...]) -> str:
    if value not in names:
        raise ArenaError(f"{where}: expected one of {', '.join(names)}, got {value!r}")
    return value


def _rgb(value: Any, where: str) -> Rgb:
    if (
        isinstance(value, (str, bytes))
        or not isinstance(value, Sequence)
        or len(value) != 3
    ):
        raise ArenaError(f"{where}: expected [r, g, b], got {value!r}")
    r, g, b = (_luma(v, f"{where}[{i}]") for i, v in enumerate(value))
    return (r, g, b)


def _shade(entry: Mapping, where: str) -> tuple[int | None, Rgb | None]:
    """An entry's ``luma`` or ``rgb``, at most one of them."""
    if "luma" in entry and "rgb" in entry:
        raise ArenaError(f"{where}: give luma or rgb, not both")
    luma = _luma(entry["luma"], f"{where}.luma") if "luma" in entry else None
    rgb = _rgb(entry["rgb"], f"{where}.rgb") if "rgb" in entry else None
    return luma, rgb


def _pair(value: Any, where: str, item=_coordinate) -> Point:
    if (
        isinstance(value, (str, bytes))
        or not isinstance(value, Sequence)
        or len(value) != 2
    ):
        raise ArenaError(f"{where}: expected [x, y], got {value!r}")
    return (item(value[0], f"{where}[0]"), item(value[1], f"{where}[1]"))


def _mapping(value: Any, where: str, required: set[str], optional: set[str]) -> Mapping:
    if not isinstance(value, Mapping):
        raise ArenaError(f"{where}: expected a mapping, got {value!r}")
    unknown = sorted(str(key) for key in value if key not in required | optional)
    if unknown:
        allowed = ", ".join(sorted(required | optional))
        raise ArenaError(
            f"{where}: unknown key(s) {', '.join(unknown)} (allowed: {allowed})"
        )
    missing = sorted(required - set(value))
    if missing:
        raise ArenaError(f"{where}: missing key(s) {', '.join(missing)}")
    return value


def _list(value: Any, where: str) -> Sequence:
    if isinstance(value, (str, bytes)) or not isinstance(value, Sequence):
        raise ArenaError(f"{where}: expected a list, got {value!r}")
    return value


def _floor(value: Any) -> tuple[Point, ...]:
    points = tuple(
        _pair(p, f"arena.floor[{i}]") for i, p in enumerate(_list(value, "arena.floor"))
    )
    if len(points) < 3:
        raise ArenaError(
            f"arena.floor: a polygon needs at least 3 points, got {len(points)}"
        )
    twice_area = sum(
        points[i][0] * points[(i + 1) % len(points)][1]
        - points[(i + 1) % len(points)][0] * points[i][1]
        for i in range(len(points))
    )
    if twice_area == 0:
        raise ArenaError("arena.floor: the polygon has no area")
    return points


def _wall(value: Any, where: str) -> Wall:
    entry = _mapping(value, where, {"from", "to"}, {"luma", "rgb", "pattern"})
    luma, rgb = _shade(entry, where)
    wall = Wall(
        _pair(entry["from"], f"{where}.from"),
        _pair(entry["to"], f"{where}.to"),
        luma,
        rgb,
        _pattern(entry["pattern"], f"{where}.pattern", FACE_PATTERNS)
        if "pattern" in entry
        else None,
    )
    if wall.start == wall.end:
        raise ArenaError(f"{where}: from and to are the same point")
    return wall


def _obstacle(value: Any, where: str) -> Box | Cylinder:
    entry = _mapping(value, where, set(), {"box", "cylinder", "luma", "rgb"})
    if len(set(entry) - {"luma", "rgb"}) != 1:
        raise ArenaError(f"{where}: expected exactly one of box, cylinder")
    luma, rgb = _shade(entry, where)
    if "box" in entry:
        box = _mapping(
            entry["box"], f"{where}.box", {"center", "size"}, {"heading_deg"}
        )
        return Box(
            center=_pair(box["center"], f"{where}.box.center"),
            size=_pair(box["size"], f"{where}.box.size", _positive),
            heading_deg=_number(
                box.get("heading_deg", 0.0), f"{where}.box.heading_deg"
            ),
            luma=luma,
            rgb=rgb,
        )
    cylinder = _mapping(
        entry["cylinder"], f"{where}.cylinder", {"center", "radius_cm"}, set()
    )
    return Cylinder(
        center=_pair(cylinder["center"], f"{where}.cylinder.center"),
        radius_cm=_positive(cylinder["radius_cm"], f"{where}.cylinder.radius_cm"),
        luma=luma,
        rgb=rgb,
    )


def _surfaces(value: Any) -> Surfaces:
    top = _mapping(
        value,
        "arena.surfaces",
        set(),
        {"floor", "wall", "obstacle", "ceiling", "ground"},
    )
    where = "arena.surfaces"
    floor = _mapping(
        top.get("floor", {}),
        f"{where}.floor",
        set(),
        {"luma", "rgb", "tile_cm", "tile_contrast", "pattern", "plank_cm", "grain"},
    )
    wall = _mapping(
        top.get("wall", {}),
        f"{where}.wall",
        set(),
        {"luma", "rgb", "height_cm", "pattern", "contrast", "grain"},
    )
    obstacle = _mapping(
        top.get("obstacle", {}),
        f"{where}.obstacle",
        set(),
        {"luma", "rgb", "height_cm", "grain"},
    )
    ceiling = (
        _mapping(
            top["ceiling"], f"{where}.ceiling", set(), {"luma", "rgb", "height_cm"}
        )
        if "ceiling" in top
        else None
    )
    ground = (
        _mapping(
            top["ground"],
            f"{where}.ground",
            set(),
            {
                "luma",
                "rgb",
                "tile_cm",
                "tile_contrast",
                "pattern",
                "plank_cm",
                "grain",
                "depth_cm",
            },
        )
        if "ground" in top
        else None
    )
    for part, entry in (
        ("floor", floor),
        ("ground", ground or {}),
        ("wall", wall),
        ("obstacle", obstacle),
        ("ceiling", ceiling or {}),
    ):
        _shade(entry, f"{where}.{part}")
    d = Surfaces()

    def floor_pattern(value: Any, at: str) -> str:
        return _pattern(value, at, FLOOR_PATTERNS)

    def face_pattern(value: Any, at: str) -> str:
        return _pattern(value, at, FACE_PATTERNS)

    def pick(entry: Mapping, key: str, part: str, check, default):
        return check(entry[key], f"{where}.{part}.{key}") if key in entry else default

    surfaces = Surfaces(
        floor_luma=pick(floor, "luma", "floor", _luma, d.floor_luma),
        tile_cm=pick(floor, "tile_cm", "floor", _positive, d.tile_cm),
        tile_contrast=pick(floor, "tile_contrast", "floor", _luma, d.tile_contrast),
        wall_luma=pick(wall, "luma", "wall", _luma, d.wall_luma),
        wall_height_cm=pick(wall, "height_cm", "wall", _positive, d.wall_height_cm),
        obstacle_luma=pick(obstacle, "luma", "obstacle", _luma, d.obstacle_luma),
        obstacle_height_cm=pick(
            obstacle, "height_cm", "obstacle", _positive, d.obstacle_height_cm
        ),
        floor_rgb=pick(floor, "rgb", "floor", _rgb, None),
        wall_rgb=pick(wall, "rgb", "wall", _rgb, None),
        obstacle_rgb=pick(obstacle, "rgb", "obstacle", _rgb, None),
        floor_pattern=pick(floor, "pattern", "floor", floor_pattern, d.floor_pattern),
        plank_cm=pick(floor, "plank_cm", "floor", _positive, d.plank_cm),
        floor_grain=pick(floor, "grain", "floor", _luma, d.floor_grain),
        wall_pattern=pick(wall, "pattern", "wall", face_pattern, d.wall_pattern),
        wall_contrast=pick(wall, "contrast", "wall", _luma, d.wall_contrast),
        wall_grain=pick(wall, "grain", "wall", _luma, d.wall_grain),
        obstacle_grain=pick(obstacle, "grain", "obstacle", _luma, d.obstacle_grain),
        ceiling_height_cm=(
            None
            if ceiling is None
            else pick(ceiling, "height_cm", "ceiling", _positive, CEILING_HEIGHT_CM)
        ),
        ceiling_luma=pick(ceiling or {}, "luma", "ceiling", _luma, d.ceiling_luma),
        ceiling_rgb=pick(ceiling or {}, "rgb", "ceiling", _rgb, None),
    )
    if ground is None:
        return surfaces
    luma = pick(ground, "luma", "ground", _luma, None)
    rgb = pick(ground, "rgb", "ground", _rgb, None)
    return replace(
        surfaces,
        ground=Ground(
            depth_cm=pick(ground, "depth_cm", "ground", _depth, 0.0),
            rgb=rgb
            if rgb is not None
            else (luma, luma, luma)
            if luma is not None
            else _colour(surfaces.floor_rgb, surfaces.floor_luma),
            pattern=pick(
                ground, "pattern", "ground", floor_pattern, surfaces.floor_pattern
            ),
            tile_cm=pick(ground, "tile_cm", "ground", _positive, surfaces.tile_cm),
            tile_contrast=pick(
                ground, "tile_contrast", "ground", _luma, surfaces.tile_contrast
            ),
            plank_cm=pick(ground, "plank_cm", "ground", _positive, surfaces.plank_cm),
            grain=pick(ground, "grain", "ground", _luma, surfaces.floor_grain),
        ),
    )


def parse_arena(data: Any) -> Arena:
    """Validate an arena mapping (as loaded from YAML or JSON) and return an Arena.

    Raises :class:`ArenaError` naming the key that is wrong.
    """
    top = _mapping(data, "arena", {"floor"}, {"walls", "obstacles", "surfaces"})
    return Arena(
        floor=_floor(top["floor"]),
        walls=tuple(
            _wall(w, f"arena.walls[{i}]")
            for i, w in enumerate(_list(top.get("walls", []), "arena.walls"))
        ),
        obstacles=tuple(
            _obstacle(o, f"arena.obstacles[{i}]")
            for i, o in enumerate(_list(top.get("obstacles", []), "arena.obstacles"))
        ),
        surfaces=_surfaces(top.get("surfaces", {})),
    )


def load_arena(path: str | Path) -> Arena:
    """Read and validate an arena YAML file."""
    with open(path, encoding="utf-8") as f:
        try:
            data = yaml.safe_load(f)
        except yaml.YAMLError as e:
            raise ArenaError(f"{path}: not valid YAML: {e}") from e
    return parse_arena(data)
