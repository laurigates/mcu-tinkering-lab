"""Measure routing quality of every circuit in ``circuits/``.

The router's defects (issue #489, ADR-023) are about how the finished drawing
reads — wires through chip bodies, crossings that look like joins, parallel
runs too close to tell apart — and none of that shows up as a test failure or
an SVG diff until someone looks. This harness turns each of them into a
number, so a router change can state its effect as a before/after instead of
"looks better".

Run with ``just schematics::metrics`` or ``uv run python metrics.py [name ...]
[--json]``. Circuits are discovered and imported by ``render.py``'s own
loader, so the set measured is exactly the set rendered.

What is measured
----------------

A *wire* is the absolute polyline of one :class:`routing.Path` — one call to
``Router.wire()``. Hand-drawn leads (``elm.Line``/``elm.Wire`` power tags and
stubs) are not wires here: the router did not place them. A *box* is a
component body exactly as ``Router._component_boxes()`` computes it — raw,
without the ``clearance`` inflation the search adds. Every segment is
axis-aligned (``test_routing.py`` enforces that); a diagonal is an error.

``total_length``
    Sum of every segment length of every wire.
``inside_any``
    Length of wire lying strictly inside the *interior* of any box. A
    segment running along a box edge is outside; overlapping boxes count
    once (the union of the covered intervals per segment, not the sum).
``inside_foreign``
    As ``inside_any``, but for each wire ignoring the boxes it terminates on
    — every box whose closed extent contains the wire's first or last point,
    the same set ``Router.wire()`` drops from its obstacle list. Wire running
    through its *own* chip is ``inside_any - inside_foreign``.
``over_tags``
    Length of wire on or inside a power or ground tag's body (``elm.Vdd``,
    ``elm.Ground``, label excluded) that the wire is not wired to — every
    tag except those whose terminal, or the pin its stub leads reach, is the
    wire's first or last point (#591). Tags are not routing obstacles, so a
    wire may legally pass over one, but it is drawn through the rail symbol
    and reads as a connection to it. Unlike the body boxes, a run along a
    tag's edge counts: a ground tag's box is exactly its top bar's width, so
    such a run touches the bar's end.
``over_labels``
    Length of wire on or inside a text label's box that the wire does not
    own (#641): one box per text segment of every element — component names,
    pin names and numbers, tag text, free-standing notes — each as schemdraw
    estimates its extent. Only a tag's label is owned, by the wires that tag
    is wired to (the ``over_tags`` predicate); a component's own name crossed
    by one of its own nets reads no better. As for a tag, a run along an
    edge counts: the box is an estimate from schemdraw's font metrics, and
    a viewer substituting a wider font draws the text past it.
``crossings``
    Pairs of segments from two distinct wires, one horizontal and one
    vertical, whose intersection lies strictly inside both. A T (one
    segment ending on the other) or a shared endpoint is not a crossing, and
    a wire never crosses itself for this count.
``tight_parallel``
    Pairs of same-axis segments from two distinct wires whose perpendicular
    separation is greater than zero and at most one router grid step, and
    whose extents along the axis overlap by a positive length.
``collinear_overlaps``
    Pairs of same-axis segments from two distinct wires on the same line
    (separation zero) whose extents overlap by a positive length — drawn on
    top of each other, which is worse than tight and so counted apart.
``near_parallel``
    Total overlap length of same-axis segment pairs from two distinct wires
    whose separation ``s`` satisfies ``grid < s <= 2 * grid`` — two lattice
    rows apart, the spacing ``tight_parallel`` does not see (#494). A length,
    not a count, so a short end adjacency weighs less than a long shared run.
``shared_vertices``
    Distinct (wire pair, point) where a corner of one wire lies on another
    wire at a point that is not that wire's end (#494). Two ends meeting is a
    shared pin and an end landing on another wire is a T, which ``finish()``
    dots, so neither counts; a corner touching a corner or a straight run is
    an undotted, unhopped ``+`` that reads as either.
``collinear_gaps``
    Pairs of same-axis segments from two distinct wires on the same line
    whose extents do not overlap and stop ``0 < gap <= grid`` short of each
    other (#494): two nets drawn as one line with a hairline break, which
    reads as a single wire. Ends that touch (gap zero) are a shared point,
    not a gap, and overlapping runs are ``collinear_overlaps``.
``junctions``
    Points where three or more routed-wire *ends* coincide. Only ends: a
    wire ending on another wire's interior (a T) is not counted, and nor is
    anything on a hand-drawn lead — it is a routing measure, not a count of
    the dots drawn.
``reversals``
    Interior points where a wire turns straight back on the line it came
    along (#723): consecutive segments on one axis in opposite directions.
    The second run is drawn over the first, a spur that reads as a stub to
    nowhere. The router drops them (``routing._simplify``), so this is a guard.
``labels_on_bodies``
    Text labels whose box overlaps, by a positive area, the body of another
    element (#728): a component as ``Router._component_boxes()`` takes it,
    except that an Ic is its box outline without the pin leads, or a
    power/ground tag's body. An element's own labels (its name, its
    pin names inside an Ic box) are not counted. Wires and hand-drawn leads
    are not bodies here; ``over_labels`` measures wire through labels.
``hops`` / ``dots``
    The marks actually drawn (#493): hop points on every routed Path, and
    junction dots — ``elm.Dot`` elements plus Paths drawn with an end dot.
    These read the finished drawing, so they include marks on hand-drawn
    leads that the wire-only columns above never see; ``measure()`` on bare
    polylines leaves them 0.

All coordinate comparisons use a ``1e-6`` tolerance, the same as
``routing._EPS``, because pin and grid coordinates reach the polyline along
independent float paths.
"""

from __future__ import annotations

import argparse
import contextlib
import itertools
import json
import math
import sys
from collections import Counter
from collections.abc import Sequence
from dataclasses import asdict, dataclass
from pathlib import Path as FsPath

import schemdraw.elements as elm
from schemdraw.segments import Segment, SegmentCircle

ROOT = FsPath(__file__).parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from render import circuit_files, draw_circuit, load_circuit  # noqa: E402
from routing import (  # noqa: E402
    _EPS,
    Path,
    Router,
    _BBox,
    _Label,
    _Tag,
    assert_finished,
    element_label_boxes,
)

Coord = tuple[float, float]
Wire = list[Coord]
# The router's own box type, so ``Box.contains`` is the very predicate
# ``Router.wire()`` uses to decide which boxes a wire terminates on.
Box = _BBox
# A power/ground tag as the router models it, so the wires it belongs to are
# decided by the very predicate ``Router.wire()`` exempts them with.
Tag = _Tag
# A text label as the router models it, owned by the same predicate.
Label = _Label


@dataclass(frozen=True)
class _Seg:
    """An axis-aligned segment: ``axis`` "H" runs along x at y=``fixed``."""

    axis: str
    fixed: float
    lo: float
    hi: float


def _segments(wire: Wire) -> list[_Seg]:
    segs = []
    for (ax, ay), (bx, by) in itertools.pairwise(wire):
        if abs(ay - by) <= _EPS and abs(ax - bx) <= _EPS:
            continue  # zero-length: contributes nothing to any metric
        if abs(ay - by) <= _EPS:
            segs.append(_Seg("H", ay, min(ax, bx), max(ax, bx)))
        elif abs(ax - bx) <= _EPS:
            segs.append(_Seg("V", ax, min(ay, by), max(ay, by)))
        else:
            raise ValueError(f"diagonal segment {(ax, ay)} -> {(bx, by)}")
    return segs


# -- individual metrics ---------------------------------------------------------


def total_length(wires: list[Wire]) -> float:
    return sum(s.hi - s.lo for w in wires for s in _segments(w))


def _covered(seg: _Seg, boxes: list[Box], *, closed: bool = False) -> float:
    """Length of ``seg`` inside the union of the boxes' open interiors.

    With ``closed``, a segment lying on an edge counts as inside too.
    """
    intervals = []
    for b in boxes:
        if seg.axis == "H":
            f_lo, f_hi, a_lo, a_hi = b.ymin, b.ymax, b.xmin, b.xmax
        else:
            f_lo, f_hi, a_lo, a_hi = b.xmin, b.xmax, b.ymin, b.ymax
        margin = -_EPS if closed else _EPS
        if not (f_lo + margin < seg.fixed < f_hi - margin):
            continue  # beside the box (or, open, on an edge): never inside
        lo, hi = max(seg.lo, a_lo), min(seg.hi, a_hi)
        if hi - lo > _EPS:
            intervals.append((lo, hi))
    total = 0.0
    cur_lo = cur_hi = None
    for lo, hi in sorted(intervals):
        if cur_hi is None or lo > cur_hi:
            if cur_hi is not None:
                total += cur_hi - cur_lo
            cur_lo, cur_hi = lo, hi
        else:
            cur_hi = max(cur_hi, hi)
    if cur_hi is not None:
        total += cur_hi - cur_lo
    return total


def length_inside_boxes(
    wires: list[Wire], boxes: list[Box], *, exclude_terminal: bool = False
) -> float:
    """``inside_any``, or ``inside_foreign`` with ``exclude_terminal=True``."""
    total = 0.0
    for w in wires:
        relevant = boxes
        if exclude_terminal:
            relevant = [
                b for b in boxes if not b.contains(*w[0]) and not b.contains(*w[-1])
            ]
        total += sum(_covered(s, relevant) for s in _segments(w))
    return total


def length_over_tags(wires: list[Wire], tags: list[Tag]) -> float:
    """``over_tags``: length inside the bodies of tags the wire is not wired to."""
    total = 0.0
    for w in wires:
        foreign = [
            t.box for t in tags if not t.owned_by(w[0]) and not t.owned_by(w[-1])
        ]
        total += sum(_covered(s, foreign, closed=True) for s in _segments(w))
    return total


def length_over_labels(wires: list[Wire], labels: list[Label]) -> float:
    """``over_labels``: length inside the text boxes the wire does not own."""
    total = 0.0
    for w in wires:
        foreign = [
            lbl.box
            for lbl in labels
            if not lbl.owned_by(w[0]) and not lbl.owned_by(w[-1])
        ]
        total += sum(_covered(s, foreign, closed=True) for s in _segments(w))
    return total


def _indexed_wire_pairs(wires: list[Wire]):
    """``(i, j, a, b)`` for every segment pair of wires ``i < j``, in order."""
    segs = [_segments(w) for w in wires]
    for i in range(len(segs)):
        for j in range(i + 1, len(segs)):
            for a in segs[i]:
                for b in segs[j]:
                    yield i, j, a, b


def _wire_pairs(wires: list[Wire]):
    """Every segment pair drawn from two distinct wires, in input order."""
    for _, _, a, b in _indexed_wire_pairs(wires):
        yield a, b


def crossings(wires: list[Wire]) -> int:
    count = 0
    for a, b in _wire_pairs(wires):
        if a.axis == b.axis:
            continue
        if a.lo + _EPS < b.fixed < a.hi - _EPS and b.lo + _EPS < a.fixed < b.hi - _EPS:
            count += 1
    return count


def _parallel_overlap(a: _Seg, b: _Seg) -> float:
    return min(a.hi, b.hi) - max(a.lo, b.lo)


def tight_parallel_pairs(wires: list[Wire], grid: float) -> int:
    count = 0
    for a, b in _wire_pairs(wires):
        if a.axis != b.axis:
            continue
        sep = abs(a.fixed - b.fixed)
        if _EPS < sep <= grid + _EPS and _parallel_overlap(a, b) > _EPS:
            count += 1
    return count


def collinear_overlaps(wires: list[Wire]) -> int:
    count = 0
    for a, b in _wire_pairs(wires):
        if a.axis != b.axis:
            continue
        if abs(a.fixed - b.fixed) <= _EPS and _parallel_overlap(a, b) > _EPS:
            count += 1
    return count


# Tolerance of the two #494 rulers below, fixed by the issue so that every
# attempt and the judge measure the same thing.
_NEAR_EPS = 1e-9


def near_parallel_length(wires: list[Wire], grid: float) -> float:
    """``near_parallel``: overlap length of distinct-wire pairs 1 < rows <= 2."""
    total = 0.0
    for a, b in _wire_pairs(wires):
        if a.axis != b.axis:
            continue
        sep = abs(a.fixed - b.fixed)
        if not (grid + _NEAR_EPS < sep <= 2 * grid + _NEAR_EPS):
            continue
        overlap = _parallel_overlap(a, b)
        if overlap > _NEAR_EPS:
            total += overlap
    return total


def _on_polyline(point: Coord, wire: Wire) -> bool:
    x, y = point
    for s in _segments(wire):
        along, across = (x, y) if s.axis == "H" else (y, x)
        if abs(across - s.fixed) <= _EPS and s.lo - _EPS <= along <= s.hi + _EPS:
            return True
    return False


def _same_point(a: Coord, b: Coord) -> bool:
    return abs(a[0] - b[0]) <= _EPS and abs(a[1] - b[1]) <= _EPS


def shared_vertex_sites(wires: list[Wire]) -> list[tuple[int, int, Coord]]:
    """``(i, j, point)`` for every shared vertex: see the module docstring.

    A vertex that is an end of the wire it belongs to never counts: on the
    other wire's end it is a shared pin end, anywhere else on it a T. So only
    corners count, and only where the other wire does not end. Sorted, and
    each (pair, point) once however many corners of the pair meet there.
    """
    found: set[tuple[int, int, Coord]] = set()
    for i, a in enumerate(wires):
        for j, b in enumerate(wires):
            if i == j or len(b) < 2:
                continue
            for corner in a[1:-1]:
                if any(_same_point(corner, e) for e in (b[0], b[-1])):
                    continue  # b ends here: a T (or a pin), which is dotted
                if _on_polyline(corner, b):
                    point = (round(corner[0], 6) + 0.0, round(corner[1], 6) + 0.0)
                    found.add((min(i, j), max(i, j), point))
    return sorted(found)


def shared_vertices(wires: list[Wire]) -> int:
    """``shared_vertices``: see :func:`shared_vertex_sites`."""
    return len(shared_vertex_sites(wires))


def collinear_gap_sites(
    wires: list[Wire], grid: float
) -> list[tuple[int, int, str, float, float]]:
    """``(i, j, axis, fixed, gap)`` for every collinear gap: see the module
    docstring. Sorted, one entry per segment pair, rounded to 1e-6."""
    found = []
    for i, j, a, b in _indexed_wire_pairs(wires):
        if a.axis != b.axis or abs(a.fixed - b.fixed) > _EPS:
            continue
        gap = max(a.lo, b.lo) - min(a.hi, b.hi)
        if _EPS < gap <= grid + _EPS:
            fixed = round(a.fixed, 6) + 0.0
            found.append((i, j, a.axis, fixed, round(gap, 6) + 0.0))
    return sorted(found)


def collinear_gaps(wires: list[Wire], grid: float) -> int:
    """``collinear_gaps``: see :func:`collinear_gap_sites`."""
    return len(collinear_gap_sites(wires, grid))


def wire_lead_pairs(count, wires: list[Wire], leads: list[Wire]) -> int:
    """Pairs ``count`` finds with one routed wire and one lead, no other kind.

    Measures the mixed set and takes away what each side scores on its own,
    so wire-wire and lead-lead pairs cancel. ``count`` is any one-argument
    ruler above (bind ``grid`` with a lambda for the tight-pair one).
    """
    return count(wires + leads) - count(wires) - count(leads)


def reversals(wires: list[Wire]) -> int:
    """Interior points where a wire runs back along the line it arrived on."""
    count = 0
    for wire in wires:
        for a, b, c in zip(wire, wire[1:], wire[2:], strict=False):
            d1 = (b[0] - a[0], b[1] - a[1])
            d2 = (c[0] - b[0], c[1] - b[1])
            if d1[0] * d2[0] + d1[1] * d2[1] < -_EPS:
                count += 1
    return count


def _drawn_body(el) -> _BBox | None:
    """``el``'s body as drawn: an Ic's box outline, without its pin leads.

    ``get_bbox`` takes an Ic out to the ends of its leads, so the empty
    rectangle between two leads would count as body, and a tag's label set
    beside its own pin's lead would read as drawn through the chip.
    """
    if isinstance(el, elm.Ic):
        for seg in el.segments:
            if isinstance(seg, Segment) and len(seg.path) == 5:
                pts = seg.xform(el.transform).path
                xs, ys = [p[0] for p in pts], [p[1] for p in pts]
                return _BBox(min(xs), min(ys), max(xs), max(ys))
    xmin, ymin, xmax, ymax = el.get_bbox(transform=True, includetext=False)
    return None if math.isinf(xmin) else _BBox(xmin, ymin, xmax, ymax)


def label_body_clashes(d) -> list[tuple[str, str]]:
    """``(label text, element class)`` for every label over another's body."""
    bodies = []  # (owning element, box)
    for el in d.elements:
        is_tag = isinstance(el, (elm.Vdd, elm.Ground))
        if isinstance(el, Router._NON_OBSTACLES) and not is_tag:
            continue
        box = _drawn_body(el)
        if box is not None:
            bodies.append((el, box))
    out = []
    for el in d.elements:
        for box, text in element_label_boxes(el):
            for owner, body in bodies:
                if owner is el:
                    continue
                if (
                    min(box.xmax, body.xmax) - max(box.xmin, body.xmin) > _EPS
                    and min(box.ymax, body.ymax) - max(box.ymin, body.ymin) > _EPS
                ):
                    out.append((text, type(owner).__name__))
    return out


def junctions(wires: list[Wire]) -> int:
    # Rounding to 6 places merges ends that differ only by float noise
    # (0.1 + 0.2 vs 0.3); drawing coordinates are never that close on purpose.
    ends = Counter(
        (round(x, 6) + 0.0, round(y, 6) + 0.0)  # + 0.0 folds -0.0 into 0.0
        for w in wires
        if w
        for x, y in (w[0], w[-1])
    )
    return sum(1 for n in ends.values() if n >= 3)


# -- per circuit ----------------------------------------------------------------


@dataclass
class CircuitMetrics:
    name: str
    wires: int
    total_length: float
    inside_foreign: float
    inside_any: float
    crossings: int
    tight_parallel: int
    collinear_overlaps: int
    junctions: int
    over_tags: float = 0.0
    over_labels: float = 0.0
    near_parallel: float = 0.0
    shared_vertices: int = 0
    collinear_gaps: int = 0
    hops: int = 0
    dots: int = 0
    reversals: int = 0
    labels_on_bodies: int = 0


def measure(
    name: str,
    wires: list[Wire],
    boxes: list[Box],
    grid: float,
    tags: Sequence[Tag] = (),
    labels: Sequence[Label] = (),
):
    return CircuitMetrics(
        name=name,
        wires=len(wires),
        total_length=total_length(wires),
        inside_foreign=length_inside_boxes(wires, boxes, exclude_terminal=True),
        inside_any=length_inside_boxes(wires, boxes),
        crossings=crossings(wires),
        tight_parallel=tight_parallel_pairs(wires, grid),
        collinear_overlaps=collinear_overlaps(wires),
        junctions=junctions(wires),
        over_tags=length_over_tags(wires, list(tags)),
        over_labels=length_over_labels(wires, list(labels)),
        near_parallel=near_parallel_length(wires, grid),
        shared_vertices=shared_vertices(wires),
        reversals=reversals(wires),
        collinear_gaps=collinear_gaps(wires, grid),
    )


def drawing_wires(d) -> list[Wire]:
    """Absolute polylines of every routed ``Path`` in ``d``, in drawing order."""
    wires = []
    for el in d.elements:
        if not isinstance(el, Path):
            continue
        # The routed polyline, not the drawn segment: that also carries hop
        # arcs and their Bezier control points (#493).
        wires.append(list(el.polyline))
    return wires


def measure_drawing(name: str, d, *, grid: float | None = None) -> CircuitMetrics:
    """Measure a finished drawing.

    The boxes come from a throwaway ``Router(d)`` so they are computed by the
    router's own code over the final element set; constructing a Router adds
    nothing to ``d``. ``grid`` defaults to the router's default step, which
    every circuit currently uses — pass it explicitly if a circuit ever
    routes on a different grid.

    Refuses a drawing whose routers still hold undrawn wires: the metrics
    read drawn Paths, so they would silently measure a circuit with its
    nets missing.
    """
    assert_finished(d)
    probe = Router(d)
    m = measure(
        name,
        drawing_wires(d),
        probe._component_boxes(),
        probe.grid if grid is None else grid,
        probe._tags(),
        probe._labels(),
    )
    m.hops, m.dots = drawn_marks(d)
    m.labels_on_bodies = len(label_body_clashes(d))
    return m


def drawn_marks(d) -> tuple[int, int]:
    """``(hops, dots)`` drawn in ``d``: see the module docstring."""
    paths = [el for el in d.elements if isinstance(el, Path)]
    hops = sum(len(el.hops) for el in paths)
    dots = sum(isinstance(el, elm.Dot) for el in d.elements)
    dots += sum(isinstance(s, SegmentCircle) for el in paths for s in el.segments)
    return hops, dots


def measure_circuits(names: list[str] | None = None) -> list[CircuitMetrics]:
    results = []
    for path in circuit_files(list(names or [])):
        # load_circuit reports skipped files on stdout, which is render.py's
        # progress channel; here stdout is the report (possibly --json).
        with contextlib.redirect_stdout(sys.stderr):
            mod = load_circuit(path)
        if mod is None:
            continue
        results.append(measure_drawing(path.stem, draw_circuit(mod)))
    return sorted(results, key=lambda m: m.name)


# -- output ---------------------------------------------------------------------

_COLUMNS = (
    ("circuit", "name"),
    ("wires", "wires"),
    ("length", "total_length"),
    ("in_foreign", "inside_foreign"),
    ("in_any", "inside_any"),
    ("over_tags", "over_tags"),
    ("over_lbl", "over_labels"),
    ("crossings", "crossings"),
    ("tight_par", "tight_parallel"),
    ("collinear", "collinear_overlaps"),
    ("near_par", "near_parallel"),
    ("shared_vtx", "shared_vertices"),
    ("coll_gap", "collinear_gaps"),
    ("junctions", "junctions"),
    ("reversals", "reversals"),
    ("lbl_body", "labels_on_bodies"),
    ("hops", "hops"),
    ("dots", "dots"),
)


def _cell(value) -> str:
    return f"{value:.2f}" if isinstance(value, float) else str(value)


def format_table(results: list[CircuitMetrics]) -> str:
    """A fixed-width table, one row per circuit sorted by name."""
    rows = [[h for h, _ in _COLUMNS]]
    for m in sorted(results, key=lambda m: m.name):
        rows.append([_cell(getattr(m, attr)) for _, attr in _COLUMNS])
    widths = [max(len(r[i]) for r in rows) for i in range(len(_COLUMNS))]
    lines = []
    for r in rows:
        cells = [r[0].ljust(widths[0])]
        cells += [c.rjust(w) for c, w in zip(r[1:], widths[1:], strict=True)]
        lines.append("  ".join(cells).rstrip())
    return "\n".join(lines)


def to_json(results: list[CircuitMetrics]) -> str:
    rows = []
    for m in sorted(results, key=lambda m: m.name):
        row = asdict(m)
        for k, v in row.items():
            if isinstance(v, float):
                row[k] = round(v, 6)
        rows.append(row)
    return json.dumps(rows, indent=2, sort_keys=True)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("names", nargs="*", help="circuit names (default: all)")
    parser.add_argument("--json", action="store_true", help="emit JSON")
    args = parser.parse_args(argv)
    try:
        results = measure_circuits(args.names)
    except FileNotFoundError as exc:
        print(exc, file=sys.stderr)
        return 1
    print(to_json(results) if args.json else format_table(results))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
