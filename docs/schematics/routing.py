"""Obstacle-aware Manhattan (orthogonal) auto-router for schemdraw circuits.

Schemdraw's ``elm.Wire`` only offers fixed shapes (straight, single-bend
elbow) chosen by hand per wire — it has no idea where other components or
wires already are, so keeping a circuit free of diagonal lines and
component/wire overlap means manually re-tuning every wire's shape and
offset whenever anything moves (see the git history of ``circuits/*.py``
before this module existed).

:class:`Router` fixes that: point it at a live ``Drawing``, ask it to
``.wire(a, b)`` between two pin anchors, and it grid-searches an
orthogonal (4-direction) path from ``a`` to ``b`` that avoids every placed
component's bounding box and discourages running on top of, or one grid
step beside, wires already routed in the same drawing (a perpendicular
crossing costs nothing: ``finish()`` marks it with a hop) — similar in spirit
to the auto-routed connectors in
https://github.com/niknah/quick-connections, adapted to schemdraw's static
SVG output instead of a live canvas.

Usage::

    router = Router(d)
    router.wire(esp.GPIO5, amp.BCLK, net="i2s")
    router.finish()  # draws every recorded wire, in the order wire() was called

Routing and drawing are separate steps (#492): ``wire()`` routes a net and
records its polyline, ``finish()`` adds the Paths to the drawing. Hops,
nudging and net ordering are properties of the *finished* set of wires — you
cannot know which wire jumps which until every wire exists — so drawing each
net the moment it is routed would leave no point at which to decide them.

``finish()`` is where the finished set is marked up (#493): a hop arc where
one wire crosses another, a junction dot where wires join, and a colour per
net class from :data:`NET_COLORS`. Without the first two a crossing and a
connection are the same mark.
"""

from __future__ import annotations

import heapq
import itertools
import math
from collections.abc import Callable, Iterable, Sequence
from dataclasses import dataclass, field

import schemdraw.elements as elm
from schemdraw.segments import SegmentCircle, SegmentPath, SegmentText

Coord = tuple[float, float]
# Lattice cell (ix, iy) -> the sorted axes ("H", "V") wires run along there.
_Occupancy = dict[tuple[int, int], tuple[str, ...]]
# (x, y) directions, in routing preference order (helps produce consistent,
# tie-broken paths instead of arbitrary ones when costs are equal).
_DIRECTIONS: tuple[Coord, ...] = ((1, 0), (0, 1), (-1, 0), (0, -1))

# Share of ``overlap_penalty`` charged per same-axis wire running *near* a
# step, indexed by distance - 1: the lattice row (or column) directly beside
# it, then any further tiers. The fractions on both sides together must stay
# under 1.0, so that even a step hemmed in on both sides costs less than
# running on top of one wire — the one outcome worse than a tight pair.
#
# One tier, on purpose (#494). A second, decaying tier two rows out was built
# and measured at weights 0.01 to 0.15, and none improved any circuit on the
# finished-set score finish() picks orderings by. At 0.1, robocar kept
# four tight pairs under every candidate ordering against one with a single
# tier, and balancebot's authored order gained a collinear overlap; at 0.01
# robocar matched one tier on tight pairs but crossed six more times.
# Two rows is 0.5 drawing units at the default grid — the spacing a routed
# bus settles into naturally — so the charge taxed the healthy spacing along
# its whole length and squeezed the bus into adjacent rows wherever it could
# not afford to spread to three. The tiers count lattice cells, not drawing
# units, so a finer grid may want one more; re-measure with metrics.py first.
# Runs two rows apart are separated after routing instead, by finish()'s
# nudge pass (_nudge_wires), which scores the finished set's near-parallel
# length rather than taxing every cell beside a wire. With that pass in
# place a second tier of 0.01, 0.03, 0.05, 0.08 or 0.12 was re-measured, and
# each one still raised balancebot from 2 crossings to 6; from 0.03 up it
# also gave robocar a tight pair, a collinear overlap and two shared
# vertices.
_NEIGHBOUR_FRACTIONS: tuple[float, ...] = (0.25,)

# Charge per lattice point on or inside a foreign power/ground tag (#591), in
# grid steps. Measured with metrics.py's over_tags column: balancebot's SCL
# net leaves the MPU6050 GND tag from 2 up, but robocar's STBY net
# keeps running down the TCA9548A GND tag's edge until 14 — its way round is
# up and over the mux and the PCA9685, ~10 units longer. 20 clears that with
# margin, and nothing changed between 14 and 100. A soft cost, not a block:
# no value makes a pin beside its chip's own GND tag unreachable.
TAG_PENALTY = 20.0

# Charge per lattice point on or inside a text label the wire does not own
# (#641), in grid steps. Measured with metrics.py's over_labels column. Before
# any circuit changed, robocar's SC1 -> OLED SDA vertical cleared from
# 2 up with no other column moving, but most of the 3.16 units total could not
# be charged away: a label over a pin stub, which the search never sees
# (gamepad_synth's chip name under GPIO8/GPIO9, the MPU6050 +3V3 over
# balancebot's INT row, the OLED +3V3 over its SDA row), and balancebot's
# pull-up +3V3 across the I2C bundle's path, which 20 cleared only by taking
# balancebot from 2 crossings to 8. Those labels moved instead, and every
# circuit now measures 0 at any value from 0 to 100 with every other column
# unchanged. The charge is for the next free run through a label; 20 matches
# TAG_PENALTY, and is paid on top of it where a tag's label overlaps its body.
LABEL_PENALTY = 20.0


@dataclass
class _BBox:
    xmin: float
    ymin: float
    xmax: float
    ymax: float

    def inflated(self, margin: float) -> _BBox:
        return _BBox(
            self.xmin - margin,
            self.ymin - margin,
            self.xmax + margin,
            self.ymax + margin,
        )

    def contains(self, x: float, y: float, epsilon: float = 1e-6) -> bool:
        return (
            self.xmin - epsilon <= x <= self.xmax + epsilon
            and self.ymin - epsilon <= y <= self.ymax + epsilon
        )


def _text_box(seg: SegmentText) -> _BBox:
    """The box ``seg`` occupies once drawn (``seg`` already in drawing coordinates).

    ``SegmentText.get_bbox`` ignores rotation and reads ``align=None`` as
    bottom-left, but the SVG backend draws ``align=None`` centred and rotates
    the text about its anchor (#681). ``get_bbox`` for the effective alignment
    is where the glyphs sit unrotated. This rotates that box about the anchor
    and, in ``'default'`` rotation mode, applies the translation
    ``schemdraw.backends.svgtext.text_tosvg`` computes. That translation comes
    from the backend's own test rectangle, which sits one line (valign top) or
    half a line (centre) above the glyphs, so the rectangle is rebuilt here and
    its shift applied to the glyph box.
    """
    halign, valign = seg.align or ("center", "center")
    aligned = SegmentText(
        seg.xy,
        seg.text,
        align=(halign, valign),
        fontsize=seg.fontsize,
        font=seg.font,
        mathfont=seg.mathfont,
    )
    xmin, ymin, xmax, ymax = aligned.get_bbox()
    rotation = seg.rotation or 0
    if not rotation:
        return _BBox(xmin, ymin, xmax, ymax)
    x0, y0 = seg.xy
    cos, sin = math.cos(math.radians(rotation)), math.sin(math.radians(rotation))

    def bounds(box: tuple[float, float, float, float]) -> tuple[float, ...]:
        corners = [
            (
                x0 + (x - x0) * cos - (y - y0) * sin,
                y0 + (x - x0) * sin + (y - y0) * cos,
            )
            for x in (box[0], box[2])
            for y in (box[1], box[3])
        ]
        xs = [c[0] for c in corners]
        ys = [c[1] for c in corners]
        return min(xs), min(ys), max(xs), max(ys)

    gx0, gy0, gx1, gy1 = bounds((xmin, ymin, xmax, ymax))
    if (seg.rotation_mode or "anchor") == "default":
        line = seg.fontsize * 2 / 72  # one line of text, in drawing units
        lift = {"top": line, "center": line / 2}.get(valign, 0.0)
        rx0, ry0, rx1, ry1 = bounds((xmin, ymin + lift, xmax, ymax + lift))
        dx = {"left": x0 - rx0, "center": x0 - (rx0 + rx1) / 2}.get(halign, x0 - rx1)
        dy = {"top": y0 - ry1, "center": y0 - (ry0 + ry1) / 2}.get(valign, y0 - ry0)
        gx0, gx1, gy0, gy1 = gx0 + dx, gx1 + dx, gy0 + dy, gy1 + dy
    return _BBox(gx0, gy0, gx1, gy1)


def element_label_boxes(el) -> list[tuple[_BBox, str]]:
    """``(box, text)`` for each non-blank text segment of ``el``, as drawn.

    Routed Paths carry no text and yield nothing.
    """
    if isinstance(el, Path):
        return []
    return [
        (_text_box(s.xform(el.transform)), s.text)
        for s in el.segments
        if isinstance(s, SegmentText) and s.text.strip()
    ]


@dataclass(frozen=True)
class _Tag:
    """A power or ground tag: its raw body and the points it is wired to.

    ``attached`` is the tag's own terminal plus every point the hand-drawn
    leads ending there reach — in practice the pin its stub hangs off. A wire
    terminating at one of those points is the tag's own net (#591): it has to
    approach that pin, and so the tag beside it, and is not charged for it.
    """

    box: _BBox
    attached: tuple[Coord, ...]

    def owned_by(self, point: Coord) -> bool:
        return self.box.contains(*point) or any(_same(point, p) for p in self.attached)


@dataclass(frozen=True)
class _Label:
    """One text label: its estimated box and, for a tag's label, the tag (#641).

    ``box`` is schemdraw's own estimate of the text's extent, from its font
    metrics; a viewer that substitutes another font draws somewhat past it.
    A tag's label belongs to the nets wired to that tag, exactly as its body
    does; any other label belongs to no net, its own component's included.
    """

    box: _BBox
    text: str
    tag: _Tag | None = None

    def owned_by(self, point: Coord) -> bool:
        return self.tag is not None and self.tag.owned_by(point)


def _snap(value: float, grid: float) -> float:
    return round(round(value / grid) * grid, 6)


# -- net classes ---------------------------------------------------------------
#
# Colour is assigned by *class*, never by graph colouring (ADR-023): a
# graph-colouring scheme hands out arbitrary colours again whenever an unrelated
# net moves, so every render becomes a large diff and the byte-comparison gate
# in schematics-check.yml stops being a usable review signal. A class colour
# only changes when somebody changes what the net *is*.
#
# The hues are the Okabe-Ito set, chosen to stay distinguishable under the
# common colour-vision deficiencies; its yellow is left out because it all but
# disappears on a white page. Ground keeps the black every wire used to be
# drawn in, and power takes vermillion, the nearest to the conventional red.
# The dict's order is the order the README documents them in.
NET_COLORS: dict[str, str] = {
    "power": "#D55E00",  # vermillion — supply rails
    "ground": "#000000",  # black
    "i2c": "#0072B2",  # blue — SDA/SCL, incl. behind the mux
    "i2s": "#009E73",  # bluish green — BCLK/LRC/DIN
    "pwm": "#E69F00",  # orange — PWM duty outputs (PCA9685, LEDC tones)
    "sensor": "#CC79A7",  # reddish purple — sensor trigger/echo/interrupt
    "signal": "#56B4E9",  # sky blue — any other digital GPIO (enable, step)
    "load": "#666666",  # grey — driver output into a motor coil or speaker
}

# A wire routed without a class. Drawn plainly rather than in a class colour
# so it cannot pass for a classified net; the real circuits are tested to
# have none.
UNCLASSIFIED_COLOR = "black"


def net_color(net: str) -> str:
    """The colour of net class ``net``, for hand-drawn leads that carry one.

    Routed wires take theirs from ``Router.wire(..., net=...)``; a bus stub
    drawn with ``elm.Wire``/``elm.Arrow`` uses this so it cannot drift from
    the palette by carrying a literal of its own.
    """
    if net not in NET_COLORS:
        raise ValueError(
            f"unknown net class {net!r}; expected one of: {', '.join(NET_COLORS)}"
        )
    return NET_COLORS[net]


# -- hop and junction geometry -------------------------------------------------

# Hop radius, in drawing units. Legible against the router's 0.25 grid while
# staying under the gap to the next lattice row, so an arc never touches a
# parallel wire one row away. Two crossings closer than a diameter — adjacent
# lattice columns — merge into one bridge (see _path_commands).
HOP_RADIUS = 0.15
# Junction dot radius. schemdraw's own Dot default (0.075) reads as a blob of
# line cap at this drawing's unit=2 scale.
JUNCTION_RADIUS = 0.11
# Control-point distance, as a fraction of the radius, that makes a cubic
# Bezier approximate a quarter circle: 4/3 * (sqrt(2) - 1).
_KAPPA = 0.5522847


def _canonical_direction(ux: float, uy: float) -> Coord:
    """``(ux, uy)`` or its reverse, whichever has its angle in ``[0, pi)``.

    The hop bulges to the left of this direction, so which side it lands on
    depends only on the segment's line, not on which way the router happened
    to traverse it — a net routed right-to-left must not hop downward while
    its neighbour hops up. Done by sign rather than ``atan2``: exact, so the
    normal carries no float noise into the SVG.
    """
    if uy > _EPS or (abs(uy) <= _EPS and ux > 0):
        return (ux, uy)
    return (-ux, -uy)


def _path_commands(
    points: list[Coord], hops: list[Coord], radius: float
) -> list[Coord | str]:
    """SVG-style ``M``/``L``/``C`` commands for ``points`` with hops at ``hops``.

    Each hop is two quarter-circle cubic Beziers — never the SVG ``A`` arc
    command, which schemdraw's matplotlib backend degrades to a MOVETO,
    silently breaking the path (ADR-023). Crossings on one segment closer
    than a diameter merge into a single bridge: quarter circle up, straight
    across, quarter circle down, since two overlapping arcs would double
    back on themselves. A bridge whose crossing sits nearer the segment's
    end than ``radius`` shrinks to fit rather than overshoot the bend.
    """
    cmds: list[Coord | str] = ["M", points[0]]
    for (ax, ay), (bx, by) in itertools.pairwise(points):
        length = abs(bx - ax) + abs(by - ay)  # axis-aligned: L1 == length
        if length <= _EPS:
            continue
        ux, uy = (bx - ax) / length, (by - ay) / length
        dx, dy = _canonical_direction(ux, uy)
        nx, ny = -dy, dx
        # Distance along the traversal of every hop strictly inside this
        # segment. The cross-product test keeps hops on other segments out.
        ts = sorted(
            t
            for hx, hy in hops
            if abs((hx - ax) * uy - (hy - ay) * ux) <= _EPS
            and _EPS < (t := (hx - ax) * ux + (hy - ay) * uy) < length - _EPS
        )
        clusters: list[list[float]] = []
        for t in ts:
            if clusters and t - clusters[-1][-1] < 2 * radius:
                clusters[-1].append(t)
            else:
                clusters.append([t])

        # The segment's vectors are bound as defaults: at() is rebuilt for each
        # segment and must not read the loop's later values (B023).
        def at(
            t: float, lift: float = 0.0, ax=ax, ay=ay, ux=ux, uy=uy, nx=nx, ny=ny
        ) -> Coord:
            return (
                round(ax + ux * t + nx * lift, 6) + 0.0,
                round(ay + uy * t + ny * lift, 6) + 0.0,
            )

        for cluster in clusters:
            t1, t2 = cluster[0], cluster[-1]
            r = min(radius, t1, length - t2)
            k = _KAPPA * r
            cmds += ["L", at(t1 - r)]
            cmds += ["C", at(t1 - r, k), at(t1 - k, r), at(t1, r)]
            if t2 > t1:
                cmds += ["L", at(t2, r)]
            cmds += ["C", at(t2 + k, r), at(t2 + r, k), at(t2 + r)]
        cmds += ["L", (bx, by)]
    return cmds


def _axis_segments(wire: list[Coord]):
    """``(index, axis, fixed, lo, hi)`` for each non-degenerate segment."""
    for i, ((ax, ay), (bx, by)) in enumerate(itertools.pairwise(wire)):
        if abs(ay - by) <= _EPS and abs(ax - bx) > _EPS:
            yield i, "H", ay, min(ax, bx), max(ax, bx)
        elif abs(ax - bx) <= _EPS and abs(ay - by) > _EPS:
            yield i, "V", ax, min(ay, by), max(ay, by)


def _on_wire(point: Coord, wire: list[Coord]) -> bool:
    """True if ``point`` lies anywhere on ``wire``, ends included."""
    x, y = point
    for _, axis, fixed, lo, hi in _axis_segments(wire):
        along, across = (x, y) if axis == "H" else (y, x)
        if abs(across - fixed) <= _EPS and lo - _EPS <= along <= hi + _EPS:
            return True
    return len(wire) == 1 and _same(point, wire[0])


def _same(a: Coord, b: Coord) -> bool:
    return abs(a[0] - b[0]) <= _EPS and abs(a[1] - b[1]) <= _EPS


def _hop_sites(
    wires: list[list[Coord]], leads: list[list[Coord]] = ()
) -> list[list[Coord]]:
    """Where each of ``wires`` hops, per KiCad's ``ShouldHopOver`` rules.

    A hop is drawn on the *horizontal* segment of a crossing, so of any two
    crossing wires exactly one hops — never both, never neither. A crossing
    counts only strictly inside both segments: a wire ending on another (a
    T) or two wires sharing an end is a connection, not a crossing. And a
    point that a third wire also passes through or ends on is a junction,
    where a bridge would draw one wire leaping a connection, so it is
    skipped. Between two of ``wires`` this is the same predicate as
    ``metrics.crossings`` plus that last rule, which is what lets the tests
    equate the two counts.

    ``leads`` are hand-drawn wires (a bus trunk, a power stub) already in the
    drawing. They are crossed but never redrawn, so a routed wire takes the
    hop across one whichever axis it runs on — the one exception to the
    horizontal rule, and the only way that crossing gets a hop at all.
    Crossings between two leads are not this router's to mark.

    Returns one list per wire, in input order, each ordered by segment and
    then along the wire's own traversal, so output never depends on hashing.
    """
    everything = [*wires, *leads]
    segs = [list(_axis_segments(w)) for w in everything]
    sites: list[list[Coord]] = [[] for _ in wires]
    for i in range(len(wires)):
        for idx, axis, fixed, lo, hi in segs[i]:
            found = []
            for j, other in enumerate(segs):
                if j == i:
                    continue
                # A routed vertical yields to a routed horizontal, which
                # hops it on its own turn; only a lead makes it hop instead.
                if axis == "V" and j < len(wires):
                    continue
                for _, o_axis, o_fixed, o_lo, o_hi in other:
                    if o_axis == axis:
                        continue
                    if not (
                        lo + _EPS < o_fixed < hi - _EPS
                        and o_lo + _EPS < fixed < o_hi - _EPS
                    ):
                        continue
                    point = (o_fixed, fixed) if axis == "H" else (fixed, o_fixed)
                    if sum(_on_wire(point, w) for w in everything) > 2:
                        continue
                    if not any(_same(point, p) for p in found):
                        found.append(point)
            # Order along this segment's traversal direction.
            k = 0 if axis == "H" else 1
            forward = wires[i][idx + 1][k] >= wires[i][idx][k]
            found.sort(key=lambda p: p[k] if forward else -p[k])
            sites[i] += found
    return sites


def _junction_points(
    wires: list[list[Coord]], closed: list[tuple[bool, bool]] = ()
) -> list[Coord]:
    """Every point where three or more wire branches meet, sorted by (x, y).

    A wire end contributes one branch; a wire passing through the point —
    along a segment or round one of its bends — contributes two. So three
    ends meeting is a junction, and so is one end landing on another wire's
    interior (a T); two ends meeting is only a bend, and a plain crossing
    has no end at the point at all, so it is never a candidate.

    ``closed``, parallel to ``wires``, flags a (first, last) end that is
    already terminated — on a power or ground tag — and so is no branch.
    """
    closed = list(closed) + [(False, False)] * (len(wires) - len(closed))
    ends: list[Coord] = []
    for w, shut in zip(wires, closed, strict=False):
        if not w:
            continue
        for p, is_closed in zip((w[0], w[-1]), shut, strict=True):
            if not is_closed and not any(_same(p, q) for q in ends):
                ends.append(p)
    found = []
    for p in ends:
        branches = 0
        for w, shut in zip(wires, closed, strict=False):
            if not w:
                continue
            at_ends = sum(
                _same(p, q) and not is_closed
                for q, is_closed in zip((w[0], w[-1]), shut, strict=True)
            )
            if not at_ends and any(_same(p, q) for q in (w[0], w[-1])):
                continue  # this wire only reaches p at a closed end
            if at_ends:
                branches += at_ends
            elif _on_wire(p, w):
                branches += 2
        if branches >= 3:
            found.append((round(p[0], 6) + 0.0, round(p[1], 6) + 0.0))
    return sorted(found)


class Path(elm.Element):
    """A single wire drawn through an arbitrary list of absolute points.

    ``polyline`` keeps the absolute points as routed; that, not the drawn
    segment, is the wire's geometry for anyone measuring it, because the
    drawn path also carries hop arcs and their Bezier control points.
    ``hops`` are absolute points on the polyline to bridge (see
    :func:`_path_commands`); :meth:`set_hops` redraws the wire with new
    ones in place, keeping the element — and its paint position — as is.
    """

    def __init__(
        self,
        points: list[Coord],
        *,
        hops: list[Coord] = (),
        radius: float = HOP_RADIUS,
        dot: bool = False,
        **kwargs,
    ):
        super().__init__(**kwargs)
        self.polyline = [(float(x), float(y)) for x, y in points]
        self.radius = radius
        self.hops: list[Coord] = []
        ox, oy = points[0]
        self.segments.append(SegmentPath([]))  # filled in by set_hops()
        if dot:
            rel_end = (points[-1][0] - ox, points[-1][1] - oy)
            self.segments.append(SegmentCircle(rel_end, JUNCTION_RADIUS, fill=True))
        self.set_hops(hops)
        self._userparams["at"] = (ox, oy)
        self.params["theta"] = 0

    def set_hops(self, hops: list[Coord]) -> None:
        """Redraw the wire's path with a hop at each of ``hops``."""
        self.hops = list(hops)
        ox, oy = self.polyline[0]
        relative = [(x - ox, y - oy) for x, y in self.polyline]
        rel_hops = [(x - ox, y - oy) for x, y in self.hops]
        self.segments[0] = SegmentPath(_path_commands(relative, rel_hops, self.radius))


@dataclass(frozen=True)
class _Plan:
    """One net's routing problem, minus the other wires: see ``Router.wire``.

    ``entry``/``exit_`` are the stub points the search runs between,
    ``obstacles`` the inflated boxes in its way, ``leads`` the hand-drawn
    leads' occupancy and ``tags`` the raw bodies of the power/ground tags the
    net is not wired to, all as they stood when ``wire()`` was called.

    ``obstacles`` is a tuple so ``frozen`` means what it says for it: the
    plan is the world a re-route must see unchanged. ``leads`` is still a
    dict; nothing mutates it after ``_lead_occupancy()`` builds it fresh.
    ``labels`` are the boxes of the text labels the net does not own.
    """

    start: Coord
    end: Coord
    entry: Coord
    exit_: Coord
    obstacles: tuple[_BBox, ...] = field(repr=False)
    leads: _Occupancy = field(repr=False)
    tags: tuple[_BBox, ...] = field(default=(), repr=False)
    labels: tuple[_BBox, ...] = field(default=(), repr=False)

    @property
    def span(self) -> float:
        """Manhattan distance between the pins: the net's length at best."""
        return abs(self.end[0] - self.start[0]) + abs(self.end[1] - self.start[1])


@dataclass
class RoutedWire:
    """One net routed by :meth:`Router.wire`, drawn by :meth:`Router.finish`.

    ``points`` is the absolute polyline: routed greedily by ``wire()``, then
    replaced once by ``finish()`` if it re-routes the batch in a better net
    order, and fixed from the moment the wire is drawn. ``element``
    is ``None`` until ``finish()`` adds the :class:`Path` for it, after
    which it is that Path — the handle ``wire()`` used to return directly.
    ``name`` and ``dot`` are applied to it then, since there is nothing to
    apply them to before. ``net`` is its class in :data:`NET_COLORS`, or
    ``None`` if it was routed without one. ``hops`` is filled in by
    ``finish()`` with the crossings this wire bridges.
    """

    points: list[Coord]
    net: str | None = None
    name: str | None = None
    dot: bool = False
    hops: list[Coord] = field(default_factory=list)
    element: Path | None = field(default=None, repr=False)
    # What wire() routed it against, so finish() can route it again in
    # another net order (#494).
    _plan: _Plan | None = field(default=None, repr=False, compare=False)

    @property
    def color(self) -> str:
        return NET_COLORS[self.net] if self.net else UNCLASSIFIED_COLOR


class Router:
    """Routes orthogonal, obstacle-avoiding wires between points in ``d``.

    Args:
        d: The schemdraw ``Drawing`` to read placed-component obstacles
            from and add routed wires to.
        grid: Search grid resolution, in drawing units. Finer grids hug
            obstacles more closely but search more cells.
        clearance: Extra margin added around each component's bounding box
            so wires don't run flush against chip outlines.
        stub: Length of the straight lead segment routed straight out from
            each pin before the orthogonal search takes over — keeps wires
            leaving a pin perpendicular to the chip edge, matching normal
            schematic convention.
        turn_penalty: Extra cost charged per direction change, in units of
            grid steps. Higher values produce straighter, fewer-bend paths.
        overlap_penalty: Extra cost charged per grid step that reuses a
            cell already occupied, along the same axis, by a previously
            routed wire in this router; a quarter of it is charged for each
            such wire in the lattice row/column directly beside the step.
            A hand-drawn lead already in the drawing charges the full
            penalty on its own cells too, but no neighbour share.
            Discourages (but doesn't forbid) wires overlapping or running
            one grid step apart.
        tag_penalty: Extra cost charged per grid step onto a lattice point
            on or inside a power or ground tag the wire is not wired to
            (#591). A soft cost rather than an obstacle, so a pin beside
            its chip's own GND tag stays reachable.
        label_penalty: Extra cost charged per grid step onto a lattice point
            on or inside a text label the wire does not own (#641): any
            label but that of a tag it is wired to.
    """

    def __init__(
        self,
        d,
        *,
        grid: float = 0.25,
        clearance: float = 0.3,
        stub: float = 0.75,
        turn_penalty: float = 4.0,
        overlap_penalty: float = 6.0,
        tag_penalty: float = TAG_PENALTY,
        label_penalty: float = LABEL_PENALTY,
    ) -> None:
        self.d = d
        self.grid = grid
        self.clearance = clearance
        self.stub = stub
        self.turn_penalty = turn_penalty
        self.overlap_penalty = overlap_penalty
        self.tag_penalty = tag_penalty
        self.label_penalty = label_penalty
        # Lattice cell -> the axes routed wires run along through it, as a
        # sorted tuple rather than a set (#494): nothing may ever read a set's
        # iteration order into the output, and an immutable value also lets
        # finish() copy the whole map per candidate ordering with dict().
        # It must hold routed-wire cells only: _choose_order() rebuilds it
        # from wire points alone and swaps the result in, so anything else
        # marked here (lead cells, say) would silently vanish at finish().
        # Leads have their own map, _lead_occupancy().
        self._occupied: _Occupancy = {}
        # Every net wire() has routed, in the order wire() was called (never
        # permuted: _choose_order() only re-routes); finish() draws the
        # ones whose ``element`` is still None, in this same order.
        self._wires: list[RoutedWire] = []
        # Junction points finish() has dotted, in the order it dotted them.
        self.junctions: list[Coord] = []
        # Name of the ORDERINGS candidate finish() last routed a batch in,
        # or None while no batch of two or more nets has been finished.
        self.ordering: str | None = None
        # Registered on the drawing so a harness holding only ``d`` (render.py
        # and metrics.py receive a finished Drawing, never the Router) can
        # tell a circuit that forgot finish() from one with no nets — the
        # former would otherwise render with every wire silently missing.
        # A list, not a set: order must never depend on hashing.
        routers = getattr(d, "_routers", None)
        if routers is None:
            routers = []
            d._routers = routers
        routers.append(self)

    # Elements that are never treated as routing obstacles: Wire and Line
    # (Arrow is a Line subclass) are simple leads, not component bodies — a
    # thin lead crossing another wire at a single point is normal schematic
    # notation (no junction dot = no connection), same as any two wires
    # crossing. Vdd/Ground are small single-terminal annotation symbols for
    # the same reason: like a real schematic tool, wires are free to pass
    # near a power/ground tag. Without these exclusions, e.g. a chip's own
    # GND tag — positioned right next to one of that chip's other pins — can
    # trap the router into thinking a neighboring pin is unreachable. A Dot
    # is a connection mark sitting on wires, not a body, for the same reason.
    _NON_OBSTACLES = (Path, elm.Wire, elm.Line, elm.Vdd, elm.Ground, elm.Dot)

    # -- obstacle model -----------------------------------------------
    def _component_boxes(self) -> list[_BBox]:
        boxes = []
        for el in self.d.elements:
            if isinstance(el, self._NON_OBSTACLES):
                continue
            xmin, ymin, xmax, ymax = el.get_bbox(transform=True, includetext=False)
            if math.isinf(xmin):
                continue
            boxes.append(_BBox(xmin, ymin, xmax, ymax))
        return boxes

    def _tags(self) -> list[_Tag]:
        """Every power/ground tag in ``d``, in drawing order (#591).

        Not obstacles (see _NON_OBSTACLES), but a wire drawn across one reads
        as a connection to the rail. Each tag's ``attached`` points follow the
        hand-drawn leads out from its terminal, transitively, so a tag at the
        end of a two-piece stub still knows the pin it belongs to.
        """
        leads = [pts for pts, _ in self._leads()]
        return [
            self._tag(el, leads)
            for el in self.d.elements
            if isinstance(el, (elm.Vdd, elm.Ground))
        ]

    @staticmethod
    def _tag(el, leads: list[list[Coord]]) -> _Tag:
        """The :class:`_Tag` for power/ground element ``el``: see ``_tags``."""
        xmin, ymin, xmax, ymax = el.get_bbox(transform=True, includetext=False)
        x, y = el.absanchors["start"]
        attached = [(float(x), float(y))]
        grew = True
        while grew:
            grew = False
            for pts in leads:
                ends = (pts[0], pts[-1])
                if any(_same(e, p) for e in ends for p in attached):
                    for e in ends:
                        if not any(_same(e, p) for p in attached):
                            attached.append(e)
                            grew = True
        return _Tag(_BBox(xmin, ymin, xmax, ymax), tuple(attached))

    def _labels(self) -> list[_Label]:
        """Every text label in ``d``, one per text segment, in drawing order.

        Component and tag boxes are both taken without their text, so a wire
        could otherwise be drawn straight through a label (#641). Routed
        Paths carry no text and are skipped; a blank label marks nothing.
        """
        leads = [pts for pts, _ in self._leads()]
        labels = []
        for el in self.d.elements:
            boxes = element_label_boxes(el)
            if not boxes:
                continue
            tag = (
                self._tag(el, leads) if isinstance(el, (elm.Vdd, elm.Ground)) else None
            )
            labels.extend(_Label(box, text, tag) for box, text in boxes)
        return labels

    def _owning_box(self, point: Coord, boxes: list[_BBox]) -> _BBox | None:
        """The box ``point`` is a pin of: one whose edge it lies on, else the smallest.

        Overlapping boxes can all contain a pin, but a pin sits on the edge of
        its own component, so an edge hit outranks area. Area alone picks a
        neighbour's box on a tie and sends the stub out through its body (#592).
        """
        x, y = point
        best = None
        best_key = (True, math.inf)
        for box in boxes:
            if box.contains(x, y):
                edge = min(
                    abs(x - box.xmin),
                    abs(x - box.xmax),
                    abs(y - box.ymin),
                    abs(y - box.ymax),
                )
                area = (box.xmax - box.xmin) * (box.ymax - box.ymin)
                key = (edge > 1e-6, area)
                if key < best_key:
                    best, best_key = box, key
        return best

    def _exit_direction(self, point: Coord, box: _BBox) -> Coord:
        """Pick the outward direction from the nearest edge of ``box``."""
        x, y = point
        distances = {
            (-1.0, 0.0): abs(x - box.xmin),
            (1.0, 0.0): abs(x - box.xmax),
            (0.0, -1.0): abs(y - box.ymin),
            (0.0, 1.0): abs(y - box.ymax),
        }
        return min(distances, key=distances.get)

    def _stub_point(self, point: Coord, direction: Coord) -> Coord:
        """A short lead straight out from ``point``, clear of its own chip body.

        This is deliberately a single fixed-length hop, not a search: its
        only job is to clear the pin's own component footprint (already
        excluded from the caller's obstacle list) so the A* search below has
        room to maneuver. It must never grow to dodge a *different*
        obstacle — that would tunnel the "stub" straight through it instead
        of letting A* route around it.
        """
        dx, dy = direction
        if dx:
            return (_snap(point[0] + dx * self.stub, self.grid), point[1])
        return (point[0], _snap(point[1] + dy * self.stub, self.grid))

    # -- search ----------------------------------------------------------
    def _astar(
        self,
        start: Coord,
        goal: Coord,
        obstacles: Sequence[_BBox],
        occupied: _Occupancy,
        leads: _Occupancy,
        tags: Sequence[_BBox] = (),
        labels: Sequence[_BBox] = (),
    ) -> list[Coord] | None:
        # One lattice for every net: index (ix, iy) is the absolute point
        # (ix * grid, iy * grid), the same cells _mark_occupied keys by.
        # This used to be anchored at each net's own ``start`` (#491), so a
        # net leaving a pin at y = 6.125 searched rows 6.125 + k * grid while
        # occupancy was recorded on the absolute rows — the overlap penalty
        # then charged whichever absolute cell a row happened to *round* to,
        # which is not the cell another wire actually runs in. ``start`` and
        # ``goal`` are generally off-lattice along one axis (a stub point is
        # snapped only along its lead), so the search runs between their
        # nearest lattice points and the ends are pulled back onto the exact
        # points afterwards (_snap_initial_approach / _snap_final_approach).
        grid = self.grid
        sx, sy = round(start[0] / grid), round(start[1] / grid)
        gx, gy = round(goal[0] / grid), round(goal[1] / grid)

        # Bound the search to a margin around start/goal/obstacles. Without
        # this, a goal that's unreachable (e.g. a stub point that landed
        # inside another obstacle — a malformed layout) sends the search
        # sweeping outward across open free space forever, since nothing
        # else stops it from expanding: pathological input would hang
        # instead of failing fast with the RuntimeError below.
        margin = 4.0
        xs = (
            [start[0], goal[0]]
            + [b.xmin for b in obstacles]
            + [b.xmax for b in obstacles]
        )
        ys = (
            [start[1], goal[1]]
            + [b.ymin for b in obstacles]
            + [b.ymax for b in obstacles]
        )
        ix_lo = math.floor((min(xs) - margin) / grid)
        ix_hi = math.ceil((max(xs) + margin) / grid)
        iy_lo = math.floor((min(ys) - margin) / grid)
        iy_hi = math.ceil((max(ys) + margin) / grid)

        def blocked(ix: int, iy: int) -> bool:
            if not (ix_lo <= ix <= ix_hi and iy_lo <= iy <= iy_hi):
                return True
            x, y = ix * grid, iy * grid
            return any(b.contains(x, y) for b in obstacles)

        # Lattice points on or inside a foreign tag's body (#591). Its edges
        # count: a ground tag's box is exactly as wide as its top bar, so a
        # wire along the edge touches the bar's end and reads as joined. A tag
        # is wider and taller than a grid step, so any run across one lands on
        # at least one of these; the stub, which the search never sees, is the
        # only way past one uncharged.
        tag_cells = {
            (ix, iy)
            for b in tags
            for ix in range(math.floor(b.xmin / grid), math.ceil(b.xmax / grid) + 1)
            for iy in range(math.floor(b.ymin / grid), math.ceil(b.ymax / grid) + 1)
            if b.contains(ix * grid, iy * grid)
        }
        # Lattice points on or inside a text label (#641). Edges count, as
        # for a tag: the box is schemdraw's estimate of the text, and a viewer
        # substituting a wider font draws past it — balancebot's SDA net run
        # along the bottom edge of the pull-up's "+3V3" went through the text
        # in cairosvg's render.
        label_cells = {
            (ix, iy)
            for b in labels
            for ix in range(math.floor(b.xmin / grid), math.ceil(b.xmax / grid) + 1)
            for iy in range(math.floor(b.ymin / grid), math.ceil(b.ymax / grid) + 1)
            if b.contains(ix * grid, iy * grid)
        }

        def occ_penalty(ix: int, iy: int, axis: str) -> float:
            # Only penalize running along the *same* axis as a previously
            # routed wire or a hand-drawn lead. A perpendicular crossing is
            # normal, unambiguous schematic notation and costs nothing extra.
            key = (ix, iy)
            if axis in occupied.get(key, ()) or axis in leads.get(key, ()):
                return self.overlap_penalty
            # A wire one lattice row (or column) beside another is the
            # "near-parallel verticals cannot be told apart" defect of
            # ADR-023, and an exact-cell charge alone never sees it: with
            # the lattice shared (#491), 6, 60 and 1000 all routed the same
            # geometry, because the default already removed every on-top
            # run and adjacency was free. Charge each occupied neighbour a
            # fraction of the full penalty, so beside stays strictly cheaper
            # than on top — at an equal charge (fraction 1.0) the search
            # traded adjacency for collinear overlap, the one outcome worse
            # than a tight pair, and at 1/3 it still did once in balancebot.
            # The loop charges one fraction per tier of _NEIGHBOUR_FRACTIONS,
            # so a charge decaying with distance is supported, but only the
            # adjacent tier ships: two rows out is free, and a wire this
            # pushes lands there and pays nothing. That is deliberate — see
            # the constant's comment for the measurements behind it (#494).
            # Routed wires only: see _lead_occupancy for why a lead is not
            # charged as a neighbour.
            nx, ny = (0, 1) if axis == "H" else (1, 0)
            share = 0.0
            for distance, fraction in enumerate(_NEIGHBOUR_FRACTIONS, start=1):
                for side in (-distance, distance):
                    if axis in occupied.get((ix + side * nx, iy + side * ny), ()):
                        share += fraction
            return self.overlap_penalty * share

        start_node = (sx, sy, None)  # (ix, iy, incoming direction)
        frontier: list[tuple[float, int, tuple]] = [(0.0, 0, start_node)]
        came_from: dict[tuple, tuple | None] = {start_node: None}
        cost_so_far: dict[tuple, float] = {start_node: 0.0}
        counter = 1

        while frontier:
            _, _, current = heapq.heappop(frontier)
            cix, ciy, cdir = current
            if (cix, ciy) == (gx, gy):
                path = self._reconstruct(came_from, current, grid)
                return _snap_initial_approach(path, start)

            for dx, dy in _DIRECTIONS:
                nix, niy = cix + dx, ciy + dy
                if blocked(nix, niy):
                    continue
                axis = "H" if dy == 0 else "V"
                step_cost = 1.0 + occ_penalty(nix, niy, axis)
                if (nix, niy) in tag_cells:
                    step_cost += self.tag_penalty
                if (nix, niy) in label_cells:
                    step_cost += self.label_penalty
                if cdir is not None and (dx, dy) != cdir:
                    step_cost += self.turn_penalty
                new_cost = cost_so_far[current] + step_cost
                nstate = (nix, niy, (dx, dy))
                if nstate not in cost_so_far or new_cost < cost_so_far[nstate]:
                    cost_so_far[nstate] = new_cost
                    priority = new_cost + (abs(gx - nix) + abs(gy - niy))
                    heapq.heappush(frontier, (priority, counter, nstate))
                    counter += 1
                    came_from[nstate] = current
        return None

    def _reconstruct(self, came_from, end_state, grid) -> list[Coord]:
        points: list[Coord] = []
        state = end_state
        while state is not None:
            ix, iy, _ = state
            points.append((round(ix * grid, 6), round(iy * grid, 6)))
            state = came_from[state]
        points.reverse()
        return _simplify(points)

    def _mark_occupied(self, points: list[Coord]) -> None:
        """Record every grid cell each segment of ``points`` passes through,
        tagged with that segment's axis, for future overlap-penalty checks."""
        _mark_cells(self._occupied, points, self.grid)

    def _lead_occupancy(self) -> _Occupancy:
        """Occupancy of the hand-drawn leads in ``d`` right now.

        A lead is a drawn wire like any routed one, so a net drawn on top of
        it is just as illegible. balancebot's GPIO4 -> DIR net did exactly
        that: its pin sits 0.07 below the nENABLE lead's row, the search ran
        on the lattice row nearest the pin — the lead's own — and the snap
        back onto the pin row left the net 0.07 under the lead for its whole
        length, with its hop over the trunk hidden under the trunk's junction
        dot. So a lead's cells charge the full overlap penalty, and the net
        now leaves that row. Leads are not *obstacles* — a crossing is fine
        (see _NON_OBSTACLES) — only occupied.

        Only the exact cell is charged, not the neighbour fraction routed
        wires pay. Power stubs sit one pin pitch from the signal pins on the
        same chip edge, so a neighbour charge taxes the unavoidable approach
        to the next pin rather than a real overlap. Measured: with it,
        balancebot's GPIO3 net was diverted by the 1.5-per-cell charge beside
        the left DRV8825's VDD stub, and GPIO0 then routed straight through
        that driver's GND tag.

        Recomputed per ``wire()`` rather than cached, because a circuit may
        add leads between nets; kept apart from ``_occupied`` so a lead never
        reads as a routed wire to anything else that consults it. Only leads
        already drawn are seen — circuits that draw their power stubs after
        routing are unaffected, as with components.
        """
        occupied: _Occupancy = {}
        for points, _ in self._leads():
            _mark_cells(occupied, points, self.grid)
        return occupied

    # -- public API --------------------------------------------------
    def wire(
        self,
        start: Coord,
        end: Coord,
        *,
        net: str | None = None,
        name: str | None = None,
        dot: bool = False,
    ):
        """Route an orthogonal, obstacle-avoiding wire from ``start`` to ``end``.

        ``net`` is the wire's class — a key of :data:`NET_COLORS` such as
        ``"i2c"`` or ``"pwm"`` — which alone decides its colour. There is no
        colour argument on purpose: a literal would let a net keep an old
        colour and silently opt out of the scheme (#493).

        The wire is recorded, not drawn: it appears in the drawing when
        :meth:`finish` is called. Returns its :class:`RoutedWire` handle,
        whose ``element`` is the drawn Path once ``finish()`` has run.

        ``start``/``end`` are normally pin anchors (e.g. ``esp.GPIO5``). A
        fixed stub lead carries the wire straight out of its own chip body;
        past that stub the chip is an obstacle like any other, so a net
        never cuts across the component it terminates on.
        """
        if net is not None:
            net_color(net)  # validates before any routing work
        start = (float(start[0]), float(start[1]))
        end = (float(end[0]), float(end[1]))
        boxes = self._component_boxes()
        inflated = [b.inflated(self.clearance) for b in boxes]

        start_owner = self._owning_box(start, boxes)
        end_owner = self._owning_box(end, boxes)
        start_dir = self._exit_direction(start, start_owner) if start_owner else None
        end_dir = self._exit_direction(end, end_owner) if end_owner else None
        entry = self._stub_point(start, start_dir) if start_dir else start
        exit_ = self._stub_point(end, end_dir) if end_dir else end

        # The A* search runs from ``entry`` to ``exit_``, so a box is only in
        # its way if its inflated footprint swallows one of those stub
        # points. Drop exactly those, and only when the same box also holds
        # the pin the stub hangs off: two components can legitimately
        # overlap a little (e.g. densely packed pin breakouts), and a second
        # box covering both a pin and its stub would otherwise make that end
        # unreachable outright.
        #
        # Everything else stays an obstacle for the whole search — above
        # all the pin's *own* chip, which the stub already clears. This
        # used to drop every box containing either raw endpoint instead,
        # which let a net enter its destination chip on one side and leave
        # on the other (#490). A foreign box that swallows a stub without
        # holding its pin is a malformed layout, and stays in so the search
        # fails fast rather than tunnelling through it.
        ends = ((start, entry), (end, exit_))
        obstacles = tuple(
            b
            for raw, b in zip(boxes, inflated, strict=True)
            if not any(raw.contains(*pin) and b.contains(*stub) for pin, stub in ends)
        )

        # Everything the search depends on except other wires' occupancy is
        # fixed here, at wire() time — the obstacles and the hand-drawn leads
        # as they stand now — so finish() can re-route this net in another
        # order against exactly the world it was first routed in, even if
        # the circuit adds leads or parts between nets.
        # A tag the net is wired to is one it must approach — its stub sits
        # beside the very pin the wire ends on — so only the others charge.
        tags = tuple(
            t.box for t in self._tags() if not t.owned_by(start) and not t.owned_by(end)
        )
        labels = tuple(
            lbl.box
            for lbl in self._labels()
            if not lbl.owned_by(start) and not lbl.owned_by(end)
        )
        plan = _Plan(
            start, end, entry, exit_, obstacles, self._lead_occupancy(), tags, labels
        )
        points = self._route(plan, self._occupied)
        # Occupancy is marked now, not at finish(): the next wire() must see
        # this one to be penalised for running on or beside it, exactly as
        # when routing and drawing were one step. Deferring the draw itself
        # cannot change routing, because a drawn Path is in _NON_OBSTACLES.
        self._mark_occupied(points)

        routed = RoutedWire(points, net=net, name=name, dot=dot, _plan=plan)
        self._wires.append(routed)
        return routed

    def _route(self, plan: _Plan, occupied: _Occupancy) -> list[Coord]:
        """The polyline for ``plan`` given the wires already in ``occupied``."""
        path = self._astar(
            plan.entry,
            plan.exit_,
            plan.obstacles,
            occupied,
            plan.leads,
            plan.tags,
            plan.labels,
        )
        if path is None:
            raise RuntimeError(
                f"Router: no orthogonal path found from {plan.start} to "
                f"{plan.end} (try a larger grid, more clearance, or check for "
                "a fully enclosed pin)"
            )
        path = _snap_final_approach(path, plan.exit_)
        start, entry, exit_, end = plan.start, plan.entry, plan.exit_, plan.end
        return _simplify(
            [
                start,
                *([entry] if entry != start else []),
                *path,
                *([exit_] if exit_ != end else []),
                end,
            ]
        )

    @property
    def undrawn(self) -> list[RoutedWire]:
        """Recorded wires that ``finish()`` has not drawn yet, in ``wire()`` order."""
        return [w for w in self._wires if w.element is None]

    def finish(self) -> list[Path]:
        """Draw every recorded wire not yet drawn, in the order it was recorded.

        Call it once after a circuit's last ``wire()``. Where it is called
        decides where the Paths sit in the drawing's element list, and so in
        the SVG's paint order: circuits call it immediately after their
        wire block, where each Path used to be added as it was routed.
        Calling it again draws only wires recorded since, so it is safe to
        call more than once. Returns the Paths it added.

        Before drawing, it re-routes those wires in the best of a fixed list
        of net orderings (:meth:`_choose_order`) and then steps crowded
        segments apart (:meth:`_nudge_apart`); already-drawn wires are never
        moved, only routed around.

        This is where the finished set is marked up: each wire is drawn with
        its hops (:func:`_hop_sites`) and in its class colour, then a
        :class:`schemdraw.elements.Dot` goes on every junction
        (:func:`_junction_points`) not dotted before. Hops and junctions are
        computed over *every* recorded wire and lead, every call: a wire an
        earlier ``finish()`` drew that is now crossed by a later wire or lead
        has its Path redrawn in place (:meth:`Path.set_hops`), so where in
        the element list it sits — and so the SVG paint order — never moves.
        """
        self._choose_order()
        self._nudge_apart()
        polylines = [w.points for w in self._wires]
        leads = self._leads()
        sites = _hop_sites(polylines, [pts for pts, _ in leads])
        drawn = []
        for w, hops in zip(self._wires, sites, strict=True):
            if w.element is not None:
                if hops != w.hops:
                    w.hops = hops
                    w.element.set_hops(hops)
                continue
            w.hops = hops
            el = self.d.add(Path(w.points, hops=hops, dot=w.dot, color=w.color))
            if w.name:
                el.name = w.name
            w.element = el
            drawn.append(el)

        # Every wire in the drawing, routed first, each with its colour.
        coloured = [(w.points, w.color) for w in self._wires] + leads
        # A lead that ends on a power or ground tag ends *on the tag*: the
        # tag is its connection, so that end is not free. Tags are not
        # routing obstacles, so a routed wire can pass through that point,
        # and counting the lead's end there would dot a connection to the
        # rail that does not exist. Only that end is discounted, not the
        # whole point: a genuine T of two other wires there keeps its dot.
        tags = [
            el.absanchors["start"]
            for el in self.d.elements
            if isinstance(el, (elm.Vdd, elm.Ground))
        ]
        closed = [(False, False)] * len(self._wires) + [
            tuple(any(_same(end, t) for t in tags) for end in (pts[0], pts[-1]))
            for pts, _ in leads
        ]
        for point in _junction_points([pts for pts, _ in coloured], closed):
            if any(_same(point, p) for p in self.junctions):
                continue
            # A dot takes the colour of the net it joins; where wires of
            # different classes meet, the first routed wins — deterministic.
            # A mixed-class junction is a drawing error (an uncoloured lead,
            # a mis-classed net), which test_routing.py fails on for every
            # real circuit rather than leaving to a reviewer's eye.
            color = next(c for pts, c in coloured if _on_wire(point, pts))
            self.d.add(elm.Dot(radius=JUNCTION_RADIUS).at(point).color(color))
            self.junctions.append(point)
        return drawn

    def _choose_order(self) -> None:
        """Re-route the undrawn wires in the best of :data:`ORDERINGS`.

        The router is greedy and first-come: each net routes around the ones
        before it, so the order nets are routed in decides which of them
        detours, and there was no way to choose it (#494). With the whole
        batch recorded, finish() can instead route it once per candidate
        ordering — each from the same starting occupancy, the wires already
        drawn and any it cannot re-route — score every finished set with
        :func:`_order_score` and keep the lowest. A fixed list rather than a
        search over permutations, and never a shuffle: the SVG is
        byte-compared in CI, so the choice must come out the same on every
        run and machine, and a strict ``<`` over a fixed list with the
        authored order first is the tie-break.

        Only the routing order changes. Each wire keeps its place in
        ``_wires``, so finish() still draws in the order the circuit wrote,
        and the SVG's paint order does not move with the chosen ordering.
        The authored candidate reproduces wire()'s own result exactly when
        every undrawn wire has a plan, so a batch no candidate improves is
        left precisely as routed by this step. A plan-less undrawn wire is
        the exception: it sits in ``fixed``, so even batch wires recorded
        before it route round it here, which wire() did not do. No circuit
        creates one.
        finish() then runs :meth:`_nudge_apart` on the result, which may
        still move segments of a batch no ordering improved: what finish()
        draws equals wire()'s polylines only where no segment had a reason
        or a legal move to step apart (#494).
        """
        # A wire without a plan cannot be re-routed, so it stays where it is
        # and every candidate routes round it, exactly like a drawn one.
        # Leaving it out of ``fixed`` instead would route the batch as if it
        # were not there and then drop it from the occupancy swapped in below.
        batch = [w for w in self._wires if w.element is None and w._plan is not None]
        if len(batch) < 2:
            return
        fixed = [
            w.points for w in self._wires if w.element is not None or w._plan is None
        ]
        # Rebuilt from wire points alone, then swapped in for _occupied
        # below: correct only because _occupied holds nothing but routed
        # wire cells (see __init__).
        base: _Occupancy = {}
        for points in fixed:
            _mark_cells(base, points, self.grid)

        # Hand-drawn leads are in the drawing already, and finish() hops and
        # dots them like any wire, so a candidate that lays a wire along one
        # is as bad as one that crowds another wire (#593).
        leads = [pts for pts, _ in self._leads()]
        best = None
        tried: list[tuple[int, ...]] = []
        for name, key in ORDERINGS:
            order = tuple(key(batch))
            if order in tried:
                continue  # same routing as an earlier candidate: same score
            tried.append(order)
            occupied = dict(base)
            routed: list[list[Coord] | None] = [None] * len(batch)
            for i in order:
                routed[i] = self._route(batch[i]._plan, occupied)
                _mark_cells(occupied, routed[i], self.grid)
            score = _order_score(fixed + routed, self.grid, leads)
            if best is None or score < best[0]:
                best = (score, name, routed, occupied)
        # ORDERINGS is non-empty and its first entry, the authored order, can
        # never be skipped as a duplicate, so at least one candidate scored.
        assert best is not None, "ORDERINGS must not be empty"
        _, self.ordering, routed, self._occupied = best
        for w, points in zip(batch, routed, strict=True):
            w.points = points

    def _nudge_apart(self) -> None:
        """Step crowded segments of the undrawn wires one lattice row apart (#494).

        A* charges the row beside a wire but not the one two rows out, and it
        cannot see that its corner lands on another net's stub point. Both
        are properties of the finished set, so they are fixed here, after
        the ordering is chosen: see :func:`_nudge_wires` for the moves and
        the rules a move must pass. Drawn and plan-less wires are scored
        against but never moved, as in :meth:`_choose_order`.
        """
        movable = [
            i
            for i, w in enumerate(self._wires)
            if w.element is None and w._plan is not None
        ]
        if not movable:
            return
        wires = [list(w.points) for w in self._wires]
        plans = {i: self._wires[i]._plan for i in movable}
        leads = [pts for pts, _ in self._leads()]
        bodies = tuple(b.inflated(self.clearance) for b in self._component_boxes())
        nudged = _nudge_wires(wires, plans, leads, bodies, self.grid)
        if nudged == wires:
            return
        for i in movable:
            self._wires[i].points = nudged[i]
        # Rebuilt from wire points alone, as _choose_order() does, so the
        # next wire() routes round the nudged geometry, not the old one.
        occupied: _Occupancy = {}
        for points in nudged:
            _mark_cells(occupied, points, self.grid)
        self._occupied = occupied

    def _leads(self) -> list[tuple[list[Coord], str]]:
        """Absolute polyline and colour of every hand-drawn lead in ``d``.

        ``elm.Wire`` and ``elm.Line`` (so ``elm.Arrow``) elements a circuit
        drew itself — bus trunks, power stubs — in drawing order. They are
        rendered wires like any other, so finish() hops them and dots their
        junctions; only leads already added when it runs can be seen, which
        is why ``test_routing.py`` re-checks crossings over the final drawing.
        """
        leads = []
        for el in self.d.elements:
            if isinstance(el, Path) or not isinstance(el, (elm.Wire, elm.Line)):
                continue
            pts = [el.transform.transform(p) for p in el.segments[0].path]
            color = el._userparams.get("color") or UNCLASSIFIED_COLOR
            # Simplified because schemdraw puts a collinear midpoint in a
            # plain Line's path; a crossing landing exactly on that vertex
            # would otherwise sit at a segment end and never count.
            leads.append((_simplify([(float(x), float(y)) for x, y in pts]), color))
        return leads


# -- net ordering ----------------------------------------------------------------


def _by_class(batch: list[RoutedWire]) -> list[int]:
    rank = {net: i for i, net in enumerate(NET_COLORS)}
    return sorted(range(len(batch)), key=lambda i: rank.get(batch[i].net, len(rank)))


# Candidate routing orders finish() tries, first to last, as (name, key): key
# maps the batch to a permutation of its indices. Every sort is stable, so
# nets that tie keep their authored order and the permutation is a pure
# function of the circuit. The authored order comes first, so it wins any tie.
ORDERINGS: tuple[tuple[str, Callable[[list[RoutedWire]], Iterable[int]]], ...] = (
    ("authored", lambda batch: range(len(batch))),
    # Short nets have the fewest ways round an obstacle; routing them first
    # lets the long ones, which can detour cheaply, do the detouring.
    (
        "shortest-first",
        lambda batch: sorted(range(len(batch)), key=lambda i: batch[i]._plan.span),
    ),
    (
        "longest-first",
        lambda batch: sorted(range(len(batch)), key=lambda i: -batch[i]._plan.span),
    ),
    # A bus's lines route consecutively and so settle beside each other,
    # in NET_COLORS order: power and ground before the signals.
    ("by-class", _by_class),
    ("reversed", lambda batch: reversed(range(len(batch)))),
)

# Weights of the finished-set score (lower is better), in drawing units of
# wire length. A collinear overlap draws two nets as one, the worst outcome,
# so nothing else may buy it; a tight pair is the defect this ordering exists
# to remove (#494) and outranks a crossing, which finish() now marks with a
# hop and so reads unambiguously; length only breaks the rest.
_SCORE_COLLINEAR = 1000.0
_SCORE_TIGHT = 20.0
_SCORE_CROSSING = 4.0


def _score_terms(
    wires: list[list[Coord]], grid: float, leads: Sequence[list[Coord]] = ()
) -> tuple[int, int, int, float]:
    """``(collinear, tight, crossings, length)`` of a finished set of wires.

    The counts are metrics.py's rulers over the wires plus the pairs with
    one wire and one lead (``leads`` are the hand-drawn polylines already in
    the drawing); lead-lead pairs are the same whatever the router does, so
    they are left out rather than scored.

    Imported here rather than at module level because metrics.py imports
    this module.
    """
    from metrics import (
        collinear_overlaps,
        crossings,
        tight_parallel_pairs,
        total_length,
        wire_lead_pairs,
    )

    def tight(ws):
        return tight_parallel_pairs(ws, grid)

    leads = list(leads)
    collinear = collinear_overlaps(wires)
    tight_pairs = tight(wires)
    crossed = crossings(wires)
    if leads:
        collinear += wire_lead_pairs(collinear_overlaps, wires, leads)
        tight_pairs += wire_lead_pairs(tight, wires, leads)
        crossed += wire_lead_pairs(crossings, wires, leads)
    return collinear, tight_pairs, crossed, total_length(wires)


def _order_score(
    wires: list[list[Coord]], grid: float, leads: Sequence[list[Coord]] = ()
) -> float:
    """Weighted badness of a finished set of wires, by metrics.py's rulers.

    The terms are :func:`_score_terms`. Rounded so that float noise in the
    length sum can never decide a tie that the candidate order is meant to
    break.
    """
    collinear, tight_pairs, crossed, length = _score_terms(wires, grid, leads)
    return round(
        _SCORE_COLLINEAR * collinear
        + _SCORE_TIGHT * tight_pairs
        + _SCORE_CROSSING * crossed
        + length,
        6,
    )


# -- separating crowded segments (#494) -----------------------------------------

# Weights the nudge pass adds to _order_score's, in drawing units of length.
# One step moves a segment one lattice row, which lengthens its wire by at
# most two rows (0.5 at the default grid) when both neighbours sit on the far
# side, so at 1.0 a near-parallel run is stepped away from only where it
# shares more than that: robocar's 5.5-unit bus pairs are, a 0.25
# end adjacency is not.
_NUDGE_NEAR = 1.0
# A corner lying on another wire is an undotted, unhopped "+" that reads as a
# junction. It outranks everything but a collinear overlap; the pass never
# pays for its removal with a tight pair or a crossing anyway, since those
# may not rise at all (see _nudge_wires).
_NUDGE_SHARED = 100.0
# Two nets on one line stopping a row or less short of each other read as a
# single wire with a hairline break. Removing the kiss above made one in
# robocar (SDA's run ended 0.25 short of SCL's), and balancebot had
# two already. Weighted as a tight pair, which it reads like. Measured at 20,
# 30 and 50 the result is the same; at 1, 5 and 10 balancebot keeps one gap
# and takes 0.64 units of near-parallel run for a tight pair instead.
_NUDGE_GAP = _SCORE_TIGHT


def _nudge_wires(
    wires: list[list[Coord]],
    plans: dict[int, _Plan],
    leads: Sequence[list[Coord]],
    bodies: Sequence[_BBox],
    grid: float,
) -> list[list[Coord]]:
    """``wires`` with crowded interior segments stepped apart, one row per move.

    A *move* shifts one interior segment of a wire in ``plans`` — not the
    first or last, which hang off pins — one lattice step perpendicular to
    itself, dragging its two perpendicular neighbours longer or shorter.
    Candidates come from :func:`_nudge_candidates`: a segment one or two rows
    from a same-axis segment of another wire steps away from it, a segment
    ending on a shared vertex steps either way, and a segment collinear with
    another wire's and a row or less short of it steps either way, as does
    the perpendicular segment closing that end, away from the gap.

    A move is accepted only if all of these hold:

    - neither neighbour shrinks to nothing, so the wire keeps its shape;
    - the ground it newly covers is clear of the plan's obstacles, foreign
      tags and foreign labels, and of every component body inflated by the
      router's clearance (``bodies``), edges included. These are the boxes
      the search blocks (obstacles) or charges (tags, labels), as a hard
      rule here, so in_any, over_tags and over_labels cannot rise. A
      pin's stub lead may get shorter than ``Router.stub``, but
      never short enough to end inside its own chip's clearance, which is
      all ``_stub_point`` says the stub is for;
    - the moved wire touches no wire or lead at a point it did not touch
      before, so no move invents a junction, T or kiss;
    - collinear overlaps, tight pairs, crossings (wire-lead pairs included)
      and shared vertices do not rise, each on its own;
    - and the score — :func:`_order_score`'s terms plus ``_NUDGE_NEAR`` per
      unit of near-parallel overlap, ``_NUDGE_SHARED`` per shared vertex and
      ``_NUDGE_GAP`` per collinear gap — strictly falls.

    Each round applies the best accepted move, the first candidate winning a
    tie, and the pass stops when none is accepted. The score strictly falls
    every round over finitely many lattice positions, so it terminates;
    every choice is a list walked in a fixed order, so it is deterministic.
    """
    from metrics import collinear_gaps, near_parallel_length, shared_vertex_sites

    leads = list(leads)

    def evaluate(ws: list[list[Coord]]) -> tuple[float, tuple[int, ...]]:
        collinear, tight_pairs, crossed, length = _score_terms(ws, grid, leads)
        shared = len(shared_vertex_sites(ws))
        score = round(
            _SCORE_COLLINEAR * collinear
            + _SCORE_TIGHT * tight_pairs
            + _SCORE_CROSSING * crossed
            + length
            + _NUDGE_NEAR * near_parallel_length(ws, grid)
            + _NUDGE_SHARED * shared
            + _NUDGE_GAP * collinear_gaps(ws, grid),
            6,
        )
        return score, (collinear, tight_pairs, crossed, shared)

    wires = [list(w) for w in wires]
    score, guard = evaluate(wires)
    while True:
        best = None
        for i, k, sign in _nudge_candidates(wires, plans, grid):
            moved = _step_segment(wires[i], k, sign * grid)
            if moved is None or not _territory_clear(
                wires[i], moved, k, plans[i], bodies
            ):
                continue
            others = [w for j, w in enumerate(wires) if j != i] + leads
            if not all(_contacts(moved, o) <= _contacts(wires[i], o) for o in others):
                continue
            trial = [*wires[:i], moved, *wires[i + 1 :]]
            s, g = evaluate(trial)
            if s >= score or any(n > o for n, o in zip(g, guard, strict=True)):
                continue
            if best is None or s < best[0]:
                best = (s, g, i, moved)
        if best is None:
            return wires
        score, guard, i, moved = best
        wires[i] = moved


def _nudge_candidates(
    wires: list[list[Coord]], plans: dict[int, _Plan], grid: float
) -> list[tuple[int, int, int]]:
    """``(wire, segment, sign)`` moves worth trying, deduplicated, in order.

    ``segment`` indexes the segment's first point, and ``sign`` is the
    direction along the perpendicular axis (+1 up or right). Only interior
    segments of wires in ``plans`` move.
    """
    from metrics import shared_vertex_sites

    segs = [list(_axis_segments(w)) for w in wires]

    def interior(i: int):
        n = len(wires[i])
        return [s for s in segs[i] if 1 <= s[0] <= n - 3]

    # A dict as an insertion-ordered set: candidates are tried in the order
    # found, never in hash order.
    found: dict[tuple[int, int, int], None] = {}
    for i in plans:
        for k, axis, fixed, lo, hi in interior(i):
            for j, other in enumerate(segs):
                if j == i:
                    continue
                for _, o_axis, o_fixed, o_lo, o_hi in other:
                    sep = fixed - o_fixed
                    if (
                        o_axis == axis
                        and _EPS < abs(sep) <= 2 * grid + _EPS
                        and min(hi, o_hi) - max(lo, o_lo) > _EPS
                    ):
                        found[(i, k, 1 if sep > 0 else -1)] = None
    for i in plans:
        n = len(wires[i])
        for k, axis, fixed, lo, hi in segs[i]:
            for j, other in enumerate(segs):
                if j == i:
                    continue
                for _, o_axis, o_fixed, o_lo, o_hi in other:
                    gap = max(lo, o_lo) - min(hi, o_hi)
                    if (
                        o_axis != axis
                        or abs(o_fixed - fixed) > _EPS
                        or not _EPS < gap <= grid + _EPS
                    ):
                        continue
                    if 1 <= k <= n - 3:
                        found[(i, k, 1)] = None
                        found[(i, k, -1)] = None
                    # The neighbour closing the end that faces the gap sets
                    # where the run stops; it steps back from the gap.
                    ahead = o_lo >= hi - _EPS
                    end = hi if ahead else lo
                    along = 0 if axis == "H" else 1
                    nb = k + 1 if abs(wires[i][k + 1][along] - end) <= _EPS else k - 1
                    if 1 <= nb <= n - 3:
                        found[(i, nb, -1 if ahead else 1)] = None
    for a, b, point in shared_vertex_sites(wires):
        for i in (a, b):
            if i not in plans:
                continue
            for k, *_ in interior(i):
                if _same(point, wires[i][k]) or _same(point, wires[i][k + 1]):
                    found[(i, k, 1)] = None
                    found[(i, k, -1)] = None
    return list(found)


def _step_segment(points: list[Coord], k: int, delta: float) -> list[Coord] | None:
    """``points`` with segment ``k`` shifted ``delta`` across itself, or None.

    None when a neighbouring segment would shrink to nothing, which would
    merge two runs and change the wire's shape rather than its spacing.
    """
    (ax, ay), (bx, by) = points[k], points[k + 1]
    if abs(ay - by) <= _EPS:  # horizontal: shift along y
        a, b = (ax, round(ay + delta, 6) + 0.0), (bx, round(by + delta, 6) + 0.0)
    else:
        a, b = (round(ax + delta, 6) + 0.0, ay), (round(bx + delta, 6) + 0.0, by)
    if _same(a, points[k - 1]) or _same(b, points[k + 2]):
        return None
    return [*points[:k], a, b, *points[k + 2 :]]


def _territory_clear(
    old: list[Coord],
    new: list[Coord],
    k: int,
    plan: _Plan,
    bodies: Sequence[_BBox],
) -> bool:
    """True if the ground segment ``k``'s move newly covers is all legal.

    That ground is the moved segment and the two runs joining its old ends
    to its new ones (each either an extension of a neighbour or ground the
    neighbour gives up, which was legal already). It must not touch, edges
    included, an obstacle of the plan, a foreign tag or label, or any of
    ``bodies`` (every component's inflated box, the pin's own chip
    included, which the plan's obstacles may leave out).
    """
    runs = [(old[k], new[k]), (new[k], new[k + 1]), (new[k + 1], old[k + 1])]
    boxes = (*plan.obstacles, *plan.tags, *plan.labels, *bodies)
    return not any(_run_meets_box(a, b, box) for a, b in runs for box in boxes)


def _run_meets_box(a: Coord, b: Coord, box: _BBox) -> bool:
    """Whether axis-aligned run ``a``-``b`` touches closed ``box``."""
    x0, x1 = sorted((a[0], b[0]))
    y0, y1 = sorted((a[1], b[1]))
    return (
        x1 >= box.xmin - _EPS
        and x0 <= box.xmax + _EPS
        and y1 >= box.ymin - _EPS
        and y0 <= box.ymax + _EPS
    )


def _contacts(a: list[Coord], b: list[Coord]) -> set[Coord]:
    """Every vertex of either polyline lying on the other, rounded.

    Only ever compared as a set, never iterated into output.
    """
    points = [p for p in a if _on_wire(p, b)] + [p for p in b if _on_wire(p, a)]
    return {(round(x, 6) + 0.0, round(y, 6) + 0.0) for x, y in points}


def assert_finished(d) -> None:
    """Raise if any :class:`Router` on ``d`` still holds undrawn wires.

    A circuit module that routes its nets and forgets ``Router.finish()``
    produces a drawing that is valid, renders, and has no wires in it. The
    render and metrics harnesses call this on every drawing ``draw()``
    returns, so that mistake fails loudly instead. They check rather than
    call ``finish()`` themselves: drawing late would put the Paths after
    every element the circuit added past its wire block, reordering the SVG.
    """
    pending = [w for r in getattr(d, "_routers", ()) for w in r.undrawn]
    if pending:
        first = pending[0].points
        raise RuntimeError(
            f"{len(pending)} routed wire(s) were never drawn (first: "
            f"{first[0]} -> {first[-1]}); call router.finish() after the "
            "last router.wire()"
        )


def _mark_cells(occupied: _Occupancy, points: list[Coord], grid: float) -> None:
    """Add every lattice cell each segment of ``points`` passes through to
    ``occupied``, tagged with that segment's axis.

    The axis is decided with a tolerance and diagonal segments are skipped
    (:func:`_axis_segments`): a routed polyline is exact, but a lead's points
    come through a schemdraw transform, and ``1.0`` against ``1.0000000001``
    must not mark a horizontal lead as a vertical run. A diagonal (an
    annotation arrow) has no axis to overlap along.
    """
    for _, axis, fixed, lo, hi in _axis_segments(points):
        steps = round((hi - lo) / grid)
        for i in range(steps + 1):
            along = lo + (hi - lo) * i / steps if steps else lo
            x, y = (along, fixed) if axis == "H" else (fixed, along)
            key = (round(x / grid), round(y / grid))
            axes = occupied.get(key, ())
            if axis not in axes:
                occupied[key] = tuple(sorted((*axes, axis)))


def _snap_initial_approach(path: list[Coord], start: Coord) -> list[Coord]:
    """Move the first segment so it leaves exactly from ``start``.

    The A* search runs on the global lattice, so its path begins at the
    lattice point nearest ``start`` — up to half a grid step off along
    whichever axis the stub was not snapped on. Rather than draw that sliver
    as a jog out of the pin's stub, shift the whole first run onto
    ``start``'s row (a horizontal first move) or column (a vertical one):
    the wire then leaves the stub in a straight line exactly as it did when
    the lattice was anchored at ``start``. The run keeps the occupancy cell
    the search charged for it, since a shift of under half a step rounds
    back to the same key in _mark_occupied.

    ``path[1]`` is only ever moved along the axis perpendicular to the first
    move, which is the axis the *next* segment runs along, so that segment
    stays axis-aligned. When the path is a single run, ``path[1]`` is the
    lattice goal and _snap_final_approach overwrites it anyway.
    """
    path = list(path)
    if len(path) < 2:
        return [start]
    ay, (bx, by) = path[0][1], path[1]
    if ay == by:  # horizontal first move -> carry it on start's row
        path[1] = (bx, start[1])
    else:  # vertical first move -> carry it on start's column
        path[1] = (start[0], by)
    path[0] = start
    return path


def _snap_final_approach(path: list[Coord], goal: Coord) -> list[Coord]:
    """Straighten the last segment so it lands exactly on ``goal``.

    The A* search runs on the global lattice, so an independently-computed
    ``goal`` is generally not on it — the search lands within half a grid
    cell of it. Left alone, appending the exact ``goal`` afterward draws a
    tiny, pointless extra jog. ``path[0]`` has already been moved onto the
    exact entry point by _snap_initial_approach, and must not move again.

    When the raw path has an interior bend (length >= 3), nudge the
    second-to-last point onto the same row/column as ``goal``. When it's a
    single straight run (length == 2), ``path[-2]`` *is* ``path[0]`` — it
    can't be nudged without moving the entry point, so an elbow is inserted
    instead, anchored on the entry's own axis.
    """
    path = list(path)
    if len(path) < 2:
        return [goal] if not path else [path[0], goal]

    lx, _ly = path[-1]
    if len(path) >= 3:
        px, py = path[-2]
        if px == lx:  # final move was vertical -> align x to goal's x
            path[-2] = (goal[0], py)
        else:  # final move was horizontal -> align y to goal's y
            path[-2] = (px, goal[1])
    else:
        ex, ey = path[0]
        if ex == lx:  # single vertical run -> keep entry's x, then jog into goal
            path.insert(1, (ex, goal[1]))
        else:  # single horizontal run -> keep entry's y, then jog into goal
            path.insert(1, (goal[0], ey))
    path[-1] = goal
    return path


_EPS = 1e-6


def _simplify(points: list[Coord]) -> list[Coord]:
    """Drop consecutive duplicates and interior points collinear with their neighbors.

    Coordinates arriving here were computed along independent paths (grid
    search vs. exact pin/stub math), so they can differ by float noise far
    below drawing resolution. Comparisons use an epsilon rather than exact
    equality so that noise doesn't defeat collinearity merging and leave a
    sub-pixel visual kink.
    """
    if not points:
        return points
    out = [points[0]]
    for p in points[1:]:
        if abs(p[0] - out[-1][0]) > _EPS or abs(p[1] - out[-1][1]) > _EPS:
            out.append(p)
    if len(out) < 3:
        return out

    simplified = [out[0]]
    for i in range(1, len(out) - 1):
        ax, ay = simplified[-1]
        bx, by = out[i]
        cx, cy = out[i + 1]
        # Collinear (both segments axis-aligned in the same direction)?
        d1 = (bx - ax, by - ay)
        d2 = (cx - bx, cy - by)
        if abs(d1[0]) < _EPS and abs(d1[1]) < _EPS:
            continue
        # On one axis either way: a run straight on, or one that turns back
        # over the line it came along (#723). Dropping the turn-around point
        # leaves a run the wire had already drawn, so it adds no new ground.
        collinear = (abs(d1[0]) < _EPS and abs(d2[0]) < _EPS) or (
            abs(d1[1]) < _EPS and abs(d2[1]) < _EPS
        )
        if not collinear:
            simplified.append(out[i])
    simplified.append(out[-1])
    # Drop any zero-length trailing segment.
    if len(simplified) >= 2 and (
        abs(simplified[-1][0] - simplified[-2][0]) < _EPS
        and abs(simplified[-1][1] - simplified[-2][1]) < _EPS
    ):
        simplified.pop()
    # A dropped turn-around can leave a duplicate or newly collinear point
    # (out and back to where it started), so repeat until nothing changes.
    return simplified if simplified == points else _simplify(simplified)
