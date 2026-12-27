"""Gates for a printed mechanism: clash over its travel, thinnest wall, cavities.

A design is a ``design.py`` exposing

- ``printed_parts() -> dict[str, Part]``: every part to order;
- ``assembly(*pose) -> list[Body]``: printed parts and stand-ins (servos,
  horns, boards, screws) in world coordinates at one pose of the joints;
- optionally ``JOINTS``: the pose's names, ``SWEEP``: the poses the clash
  gate visits, ``REST``: the pose for the excuse list and the at-rest
  renders, and ``SHOWCASE_POSES``: ``[(name, pose), ...]`` for extra renders.
  The defaults are a two-axis pan/tilt: joints (pan, tilt), pan ±90 by 30,
  tilt ±45, rest (0, 0), one view at (60, 30);
- optionally ``GRID_HOLES``: ``{part: [(x, y), ...]}``, the mounting-hole
  centres a part offers other parts, in its mounting face's frame. Each
  part's holes must lie on the 10 mm grid (tools/cadstd, ADR-035); build
  them from ``cadstd.grid.points`` so the declaration and the cut agree. A
  design without it is not checked against the grid;
- optionally ``WALL_FLOOR`` (mm) with ``WALL_FLOOR_REASON``: the thinnest
  wall any printed part may have. The default is ``cadstd.MIN_WALL``
  (2.0 mm); a design under it must say why (an MJF web the servo's own
  drawing sets, say). Not ``MIN_WALL``: designs import that name from cadstd;
- optionally ``PROCESS``: the cadstd process the parts are printed on. A
  sealed cavity fails a part unless this is ``fdm``: powder (MJF) or liquid
  resin (SLA) stays inside one. Only a cavity with no opening at all is
  found; whether an opening is wide enough to empty it is not checked.

Bodies in the same ``group`` move together and may touch or overlap (a servo
in its own pocket, a horn screwed to its arm), so only pairs from different
groups are tested. ``allow`` excuses a pair by name for a deliberate interface
(a spline in its hub); every excuse is listed in the report, so a hidden clash
stays visible. A group is also the unit the exploded render lifts, so give
loose hardware its own group when it should be checked against what it
fastens.

The report also lists ``near_misses``: pairs from different groups that move
against each other somewhere in the sweep and come closer than
``NEAR_MISS_MM``, each at its closest pose, closest first (0.0 is contact). A
pair whose relative place never changes is an assembled fit and is left out,
as is an ``allow``ed or clashing pair. They do not fail the gate: whether 0.5
or 0.6 mm is the limit is an open question in ADR-035.

Run: ``python -m mechanism.check <design dir>``; writes
``<design dir>/output/check.json`` and exits 1 on any clash, off-grid hole,
sealed cavity or printed wall under the design's floor.
"""

from __future__ import annotations

import importlib.util
import itertools
import json
import sys
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from build123d import Part, Solid
from cadstd import MIN_WALL, grid
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeSolid
from OCP.BRepClass3d import BRepClass3d

PAN_SWEEP = [-90, -60, -30, 0, 30, 60, 90]
TILT_SWEEP = [-45, -30, 0, 30, 45]
DEFAULT_SWEEP = [(p, t) for p in PAN_SWEEP for t in TILT_SWEEP]
DEFAULT_REST = (0, 0)
DEFAULT_JOINTS = ("pan", "tilt")
DEFAULT_POSES = [("corner-pan60-tilt30", (60, 30))]  # extra showcase views
CLASH_TOL_MM3 = 0.01
# JLC3DP's gap between moving parts in MJF; 0.5 in SLA and FDM. The wider one,
# so the report shows what either limit would catch (ADR-035, open question).
NEAR_MISS_MM = 0.6
WALL_TOLERANCE = 0.05  # thinnest() samples on a grid; tools/enclosure's figure


@dataclass
class Body:
    name: str
    part: Part
    group: str
    printed: bool = False
    allow: set[str] = field(default_factory=set)
    colour: str | None = None  # render colour for a printed part


def load(design_dir: Path):
    """Import ``<design_dir>/design.py`` as a module."""
    spec = importlib.util.spec_from_file_location(
        f"design_{design_dir.name}", design_dir / "design.py"
    )
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod


def poses(mod) -> list[tuple]:
    return list(getattr(mod, "SWEEP", DEFAULT_SWEEP))


def label(mod, pose: tuple) -> str:
    """``pan 60 tilt 30``: the pose with its joint names."""
    names = getattr(mod, "JOINTS", DEFAULT_JOINTS)
    return " ".join(f"{n} {v:g}" for n, v in zip(names, pose, strict=True))


def rest(mod) -> tuple:
    return tuple(getattr(mod, "REST", DEFAULT_REST))


def _boxes_apart(p, q, by: float = 0.0) -> bool:
    return (
        p.max.X + by < q.min.X
        or q.max.X + by < p.min.X
        or p.max.Y + by < q.min.Y
        or q.max.Y + by < p.min.Y
        or p.max.Z + by < q.min.Z
        or q.max.Z + by < p.min.Z
    )


def _apart(a: Part, b: Part) -> bool:
    return _boxes_apart(a.bounding_box(), b.bounding_box())


def overlaps(bodies: list[Body]) -> list[tuple[Body, Body, Part, float]]:
    """``(a, b, common solid, mm3)`` for every pair the gate counts as a clash."""
    out = []
    for a, b in itertools.combinations(bodies, 2):
        if a.group == b.group or b.name in a.allow or a.name in b.allow:
            continue
        if _apart(a.part, b.part):
            continue
        common = a.part & b.part
        vol = common.volume if common is not None else 0.0
        if vol > CLASH_TOL_MM3:
            out.append((a, b, common, vol))
    return out


def clashes(bodies: list[Body]) -> list[dict]:
    return [
        {"a": a.name, "b": b.name, "mm3": round(v, 3)}
        for a, b, _, v in overlaps(bodies)
    ]


def _gap(a: Part, b: Part) -> tuple[float, tuple[float, float, float]]:
    """The distance between two parts, and the point midway across it."""
    mm, p, q = a.distance_to_with_closest_points(b)
    m = (p + q) / 2
    return mm, (round(m.X, 2), round(m.Y, 2), round(m.Z, 2))


@dataclass(frozen=True)
class _Mark:
    """Enough of a body at one pose to tell whether two bodies have moved
    against each other: a few vertices, and the volume in case a body is
    rebuilt per pose. A turning cylinder counts: its seam's vertices turn."""

    points: np.ndarray
    shape: tuple[int, float]

    @classmethod
    def of(cls, part: Part) -> _Mark:
        v = part.vertices()
        some = [v[i] for i in np.linspace(0, len(v) - 1, min(len(v), 8), dtype=int)]
        return cls(np.array([(p.X, p.Y, p.Z) for p in some]), (len(v), part.volume))


@dataclass(frozen=True)
class _Relative:
    """How two bodies sit against each other, whatever they do together."""

    spans: np.ndarray
    shapes: tuple[float, ...]

    @classmethod
    def of(cls, a: _Mark, b: _Mark) -> _Relative:
        spans = np.linalg.norm(a.points[:, None] - b.points[None], axis=2)
        return cls(spans, (*a.shape, *b.shape))

    def same(self, other: _Relative) -> bool:
        return (
            self.spans.shape == other.spans.shape
            and np.allclose(self.spans, other.spans, rtol=0, atol=1e-4)
            and np.allclose(self.shapes, other.shapes, rtol=1e-6)
        )


class NearMisses:
    """The smallest gap per pair over the poses it is shown."""

    def __init__(self) -> None:
        self._marks: list[dict[str, _Mark]] = []
        self._measured: dict[tuple[str, str], list[_Relative]] = {}
        self._closest: dict[tuple[str, str], dict] = {}

    def see(self, bodies: list[Body], pose: str) -> None:
        marks = {b.name: _Mark.of(b.part) for b in bodies}
        self._marks.append(marks)
        boxes = {b.name: b.part.bounding_box() for b in bodies}
        for a, b in itertools.combinations(bodies, 2):
            if a.group == b.group or b.name in a.allow or a.name in b.allow:
                continue
            if _boxes_apart(boxes[a.name], boxes[b.name], NEAR_MISS_MM):
                continue
            pair = (a.name, b.name)
            now = _Relative.of(marks[a.name], marks[b.name])
            before = self._measured.setdefault(pair, [])
            if any(now.same(r) for r in before):
                continue  # the distance query is slow, and this one is known
            before.append(now)
            mm, at = _gap(a.part, b.part)
            # Equal gaps differ in the last digits; keep the first pose of those.
            if pair not in self._closest or mm < self._closest[pair]["mm"] - 1e-4:
                self._closest[pair] = {"mm": mm, "pose": pose, "at": list(at)}

    def _moves(self, pair: tuple[str, str]) -> bool:
        a, b = pair
        rel = [_Relative.of(m[a], m[b]) for m in self._marks if a in m and b in m]
        return any(not rel[0].same(r) for r in rel[1:])

    def report(self, clashing: set[tuple[str, str]]) -> list[dict]:
        return [
            {"a": pair[0], "b": pair[1], **c, "mm": round(c["mm"], 3)}
            for pair, c in sorted(self._closest.items(), key=lambda i: i[1]["mm"])
            # A gap drawn at the limit reads a hair either side of it.
            if c["mm"] < NEAR_MISS_MM - 1e-3
            and pair not in clashing
            and self._moves(pair)
        ]


def _refuse_repeats(bodies: list[Body]) -> None:
    """The report and ``allow`` know a body by its name alone."""
    names = [b.name for b in bodies]
    if repeats := sorted({n for n in names if names.count(n) > 1}):
        raise ValueError(f"assembly() repeats body names: {', '.join(repeats)}")


def walk(mod, at: list[tuple] | None = None) -> tuple[dict, list[dict]]:
    """Clashes keyed by pose, and near misses, building each pose once."""
    results, near = {}, NearMisses()
    for pose in at if at is not None else poses(mod):
        bodies = mod.assembly(*pose)
        _refuse_repeats(bodies)
        c = clashes(bodies)
        if c:
            results[label(mod, pose)] = c
        near.see(bodies, label(mod, pose))
    clashing = {(c["a"], c["b"]) for found in results.values() for c in found}
    return results, near.report(clashing)


def sweep(mod, at: list[tuple] | None = None) -> dict[str, list[dict]]:
    """Clashes at every pose, keyed by the pose."""
    return walk(mod, at)[0]


def excused(bodies: list[Body]) -> list[str]:
    return [f"{b.name} / {other}" for b in bodies for other in sorted(b.allow)]


def grid_report(mod) -> dict[str, list[list[float]]] | None:
    """Off-grid holes per part from ``GRID_HOLES``; None if not declared."""
    declared = getattr(mod, "GRID_HOLES", None)
    if declared is None:
        return None
    out = {}
    for name, pts in declared.items():
        off = grid.off_grid([(float(x), float(y)) for x, y in pts])
        if off:
            out[name] = [list(p) for p in off]
    return out


def wall_floor(mod) -> dict:
    """The design's wall floor and why: ``WALL_FLOOR`` or ``cadstd.MIN_WALL``."""
    mm = getattr(mod, "WALL_FLOOR", None)
    if mm is None:
        return {"mm": MIN_WALL, "reason": "cadstd.MIN_WALL"}
    reason = getattr(mod, "WALL_FLOOR_REASON", "")
    if mm < MIN_WALL and not reason:
        raise ValueError(
            f"WALL_FLOOR = {mm} is under cadstd.MIN_WALL ({MIN_WALL}); "
            "set WALL_FLOOR_REASON to say why"
        )
    return {"mm": float(mm), "reason": reason or "design"}


def thin_walls(parts: dict, floor: dict) -> dict[str, float]:
    """Printed parts whose thinnest wall is under the floor, by name."""
    limit = floor["mm"] - WALL_TOLERANCE
    return {n: p["thinnest_mm"] for n, p in parts.items() if p["thinnest_mm"] < limit}


def cavities(part: Part) -> list[dict]:
    """Voids with no way out: each solid's shells other than its outer one."""
    out = []
    for solid in part.solids():
        outer = BRepClass3d.OuterShell_s(solid.wrapped)
        for shell in solid.shells():
            if shell.wrapped.IsSame(outer):
                continue
            void = Solid(BRepBuilderAPI_MakeSolid(shell.wrapped).Solid())
            c = void.center()
            out.append(
                {
                    "mm3": round(abs(void.volume), 3),
                    "at": [round(v, 2) + 0.0 for v in (c.X, c.Y, c.Z)],
                }
            )
    return out


def sealed_cavities(mod, parts: dict) -> dict[str, list[dict]]:
    """Cavities that trap powder or resin, by part; none on ``fdm``."""
    if getattr(mod, "PROCESS", None) == "fdm":
        return {}
    return {n: p["cavities"] for n, p in parts.items() if p.get("cavities")}


def failed(r: dict) -> bool:
    gates = ("clashes", "grid_off", "thin_walls", "sealed_cavities")
    return any(r.get(g) for g in gates)


def _enclosure_thickness():
    """tools/enclosure's wall gate, loaded by path: one implementation, and that
    package pins Python 3.14.8, which not every machine can install."""
    path = Path(__file__).resolve().parents[2] / "enclosure/enclosure/thickness.py"
    spec = importlib.util.spec_from_file_location("enclosure_thickness", path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod  # dataclass() looks its module up there
    spec.loader.exec_module(mod)
    return mod


def report(design_dir: Path) -> dict:
    thinnest = _enclosure_thickness().thinnest
    mod = load(design_dir)
    floor = wall_floor(mod)
    parts = {}
    for name, part in mod.printed_parts().items():
        t = thinnest(part)
        parts[name] = {
            "volume_cm3": round(part.volume / 1000, 3),
            "bbox_mm": [round(v, 1) for v in part.bounding_box().size],
            "thinnest_mm": round(t.mm, 2),
            "thinnest_at": t.where,
            "valid": part.is_valid,
        }
        if found := cavities(part):
            parts[name]["cavities"] = found
    clashing, near = walk(mod)
    r = {
        "entry": design_dir.name,
        "parts": parts,
        "wall_floor": floor,
        "thin_walls": thin_walls(parts, floor),
        "sealed_cavities": sealed_cavities(mod, parts),
        "clashes": clashing,
        "near_miss_limit_mm": NEAR_MISS_MM,
        "near_misses": near,
        "excused": excused(mod.assembly(*rest(mod))),
    }
    off = grid_report(mod)
    if off is not None:
        r["grid_off"] = off
    return r


def main(argv: list[str]) -> int:
    design_dir = Path(argv[0]).resolve()
    r = report(design_dir)
    out = design_dir / "output" / "check.json"
    out.parent.mkdir(exist_ok=True)
    out.write_text(json.dumps(r, indent=2) + "\n")
    print(json.dumps(r, indent=2))
    return 1 if failed(r) else 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
