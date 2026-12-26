"""The open tray and the closed box around one board piece.

The board screws down onto short standoffs at its mounting holes: a
self-tapping screw from above into a blind pilot hole (resin takes a thread
well; it does not take a heat-set insert). The case itself bolts to the
chassis through two floor tabs, its bolts a whole number of ADR-035 grid
pitches apart and one hole slotted. The lid has slots over the parts that run
hot (`vents`); the cable windows let the air in. The box lid hangs a tab inside each long
wall near each end, and a screw goes through the wall into each tab from
outside, so nothing in the base stands over the board: the board drops in
and every board screw can be driven before the lid goes on. Case
coordinates: x right, y up (board y flipped), z up from the floor's
underside; the board's bottom face sits at `z_board`.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from itertools import pairwise

from build123d import (
    Align,
    Box,
    Compound,
    Cylinder,
    Part,
    Pos,
    Rot,
    SlotOverall,
    extrude,
)
from cadstd import M2, M3, fit, grid
from cadstd import MIN_WALL as _MIN_WALL
from cadstd.shapes import clearance_hole, slot

from .board import EnclosureError, Piece, Rect, model_owner, split_step
from .board import Part as BoardPart

A = (Align.MIN, Align.MIN, Align.MIN)
C = (Align.CENTER, Align.CENTER, Align.MIN)

# Sizes, fits and the thinnest wall come from tools/cadstd (ADR-035). The cases
# are printed in JLC3DP resin: cadstd's "sla" process.
PROCESS = "sla"
MIN_WALL = _MIN_WALL  # 2.0; cadstd/fits.py has the JLC3DP evidence

# Self-tapping screw by PCB hole: an M3 board (3.2 mm hole) and an M2 board
# (2.2 mm hole), as (name, pilot hole, boss diameter). A pilot near the
# screw's minor diameter is the usual practice for thread-forming screws in
# plastic; each boss leaves MIN_WALL round its pilot.
SCREWS = {
    3.2: (M3.name, M3.pilot, M3.pilot + 2 * MIN_WALL),
    2.2: (M2.name, M2.pilot, M2.pilot + 2 * MIN_WALL),
}
CHASSIS_CLEARANCE = grid.SCREW.clearance  # the floor tabs' holes
LID_PILOT, LID_CLEARANCE = M3.pilot, M3.clearance  # M3 self-tapping lid screws, M3 x 6
SKIN = MIN_WALL  # material left under a blind pilot hole (the floor, a boss end)
MIN_THREAD = 4.0  # thread engagement a lid screw needs in its tab
SCREW_HEAD = (6.0, 2.6)  # M3 pan head: diameter, height, kept clear of the lid tabs
# A lid tab: TAB_T thick (the screw's thread runs through it, horizontally),
# TAB_W along the wall, hanging TAB_DROP under the lid. The wall keeps
# MIN_WALL over its clearance hole, the tab MIN_WALL round its pilot.
TAB_T = MIN_THREAD
TAB_W = 8.0
TAB_DROP = MIN_WALL + LID_CLEARANCE / 2 + LID_PILOT / 2 + MIN_WALL
LIP_FIT = fit("slide", PROCESS)  # lip and tab to wall, per side
LIP_H = 3.0  # how far the lid's locating lip hangs inside the walls
# Vent slots in the lid: MIN_WALL ribs between them, over the hot part's
# courtyard and VENT_MARGIN round it. A rib is at most ten times as long as it
# is thick (JLC3DP's length to thickness limit, given for nylon; resin is the
# more brittle of the two).
VENT_SLOT = 3.0
VENT_MARGIN = 2.0
VENT_LONGEST = 10 * MIN_WALL
VENT_SHORTEST = 1.5 * VENT_SLOT
# The least open share of a named part's courtyard. Full rows give 45 to 70 %;
# a small part between two ribs or under a lid tab about 28 %.
VENT_SHARE = 0.2


@dataclass(frozen=True)
class Params:
    wall: float = 2.0
    floor: float = 2.0
    gap: float = 0.5  # board edge to wall
    under: float = 1.5  # clearance below the deepest pin or back-side part
    min_standoff: float = 4.0  # also the screw's thread engagement
    lip: float = 3.0  # tray wall above the board's top face
    lid: float = 2.0
    lid_clearance: float = 2.0  # above the tallest part
    plug: float = 6.0  # a mated plug's height over its header, opening refs only
    opening_margin: float = 1.0  # each side of an opening's courtyard
    tab: float = 10.0  # shortest chassis tab beyond the wall; its hole is tab/2 in
    tab_width: float = 12.0

    @classmethod
    def from_toml(cls, data: dict) -> Params:
        unknown = set(data) - set(cls.__dataclass_fields__)
        if unknown:
            raise EnclosureError(f"[case]: unknown key(s) {sorted(unknown)}")
        params = cls(**{k: float(v) for k, v in data.items()})
        for name in ("wall", "floor", "lid"):
            if getattr(params, name) < MIN_WALL:
                raise EnclosureError(
                    f"[case] {name} = {getattr(params, name)} is under {MIN_WALL} mm"
                )
        # The slotted hole's outline needs MIN_WALL round it.
        for name, hole in (("tab", grid.slot_length()), ("tab_width", M3.clearance)):
            if getattr(params, name) < hole + 2 * MIN_WALL:
                raise EnclosureError(
                    f"[case] {name} = {getattr(params, name)} is under "
                    f"{hole + 2 * MIN_WALL} mm: no wall round the chassis bolt hole"
                )
        return params


@dataclass
class Frame:
    """Where the board sits inside the case, from the piece and the params."""

    piece: Piece
    p: Params

    @property
    def off(self) -> float:
        return self.p.wall + self.p.gap

    @property
    def length(self) -> float:
        return self.piece.region.width + 2 * self.off

    @property
    def width(self) -> float:
        return self.piece.region.height + 2 * self.off

    def below(self, part: BoardPart) -> float:
        """Depth under the board's bottom face; a back-side opening part's plug adds."""
        extra = (
            self.p.plug
            if part.side == "bottom" and part.ref in self.piece.openings
            else 0.0
        )
        return part.below + extra

    @property
    def standoff(self) -> float:
        deepest = max((self.below(q) for q in self.piece.parts), default=0.0)
        return max(self.p.min_standoff, deepest + self.p.under)

    @property
    def z_board(self) -> float:
        return self.p.floor + self.standoff

    @property
    def z_top(self) -> float:
        return self.z_board + self.piece.thickness

    def above(self, part: BoardPart) -> float:
        extra = (
            self.p.plug
            if part.side == "top" and part.ref in self.piece.openings
            else 0.0
        )
        return (part.above or 0.0) + extra

    @property
    def headroom(self) -> float:
        return max(self.above(q) for q in self.piece.parts if q.side == "top")

    def xy(self, x: float, y: float) -> tuple[float, float]:
        r = self.piece.region
        return x - r.x0 + self.off, r.y1 - y + self.off

    def rect(self, r: Rect) -> tuple[float, float, float, float]:
        ax, ay = self.xy(r.x0, r.y1)
        return ax, ay, r.width, r.height


def _screw(hole_drill: float) -> tuple[str, float, float]:
    try:
        return SCREWS[round(hole_drill, 1)]
    except KeyError:
        raise EnclosureError(
            f"no screw for a {hole_drill} mm hole; add it to SCREWS"
        ) from None


def _shell(f: Frame, height: float) -> Part:
    p = f.p
    outer = Box(f.length, f.width, height, align=A)
    inner = Pos(p.wall, p.wall, p.floor) * Box(
        f.length - 2 * p.wall, f.width - 2 * p.wall, height, align=A
    )
    return outer - inner


def _untangent(f: Frame, x: float, y: float, r: float, inset: float) -> float:
    """A boss radius that is not tangent to the faces `inset` in from the outline.

    A cylinder touching a plane along a line meshes into an invalid 3MF
    (robocar main lid: H2's pillar met the lip's inner face exactly). Within
    0.05 mm of tangency, grow the boss 0.1 mm so the two solids overlap.
    """
    for d in (x - inset, f.length - inset - x, y - inset, f.width - inset - y):
        if abs(d - r) < 0.05:
            return r + 0.1
    return r


def _standoffs(f: Frame, body: Part) -> Part:
    """A solid boss under each mounting hole with a blind pilot for the screw."""
    for h in f.piece.holes:
        _, pilot, boss = _screw(h.drill)
        x, y = f.xy(h.x, h.y)
        r = _untangent(f, x, y, boss / 2, f.p.wall)
        body += Pos(x, y, 0) * Cylinder(r, f.z_board, align=C)
        body -= Pos(x, y, SKIN) * Cylinder(pilot / 2, f.z_board, align=C)
    return body


def chassis_holes(f: Frame) -> list[tuple[float, float]]:
    """The west (round) and east (slotted) bolt holes: the fewest grid pitches
    apart that leave half a `tab` between each hole's centre and its wall."""
    cells = math.ceil((f.length + f.p.tab) / grid.PITCH - 1e-9)
    out = (cells * grid.PITCH - f.length) / 2
    return [(-out, f.width / 2), (f.length + out, f.width / 2)]


def _tabs(f: Frame, body: Part) -> Part:
    """Two floor tabs, west and east, each with a chassis bolt hole; the east
    one is a slot along the joint, for print error and the plate's own."""
    if not f.piece.mount_tabs:
        return body
    p = f.p
    y0 = (f.width - p.tab_width) / 2
    (wx, wy), (ex, ey) = chassis_holes(f)
    length = p.tab / 2 - wx  # wall to tab end
    for x0 in (-length, f.length):
        body += Pos(x0, y0, 0) * Box(length, p.tab_width, p.floor, align=A)
    body -= Pos(wx, wy, -1) * clearance_hole(grid.SCREW, p.floor + 2)
    body -= Pos(ex, ey, -1) * slot(grid.SCREW, p.floor + 2)
    return body


@dataclass(frozen=True)
class Window:
    """A cable window: its wall, its span along that wall and its height range,
    all in case coordinates."""

    side: str
    lo: float
    hi: float
    z0: float
    z1: float


def windows(f: Frame, wall_top: float, closed: bool) -> list[Window]:
    """A window through the wall beside each opening part: above the board for a
    top-side part, below it for a back-side one.

    `closed` windows end 1 mm above the connector and its mated plug, keeping
    at least MIN_WALL of wall above them (the box); open ones run out through
    the wall top (the tray's low walls). Two windows on one wall with less than
    MIN_WALL between them are joined: the post would be too thin to print.
    """
    m = f.p.opening_margin
    by_ref = {q.ref: q for q in f.piece.parts}
    out = []
    for ref in f.piece.openings:
        part = by_ref[ref]
        x, y, w, h = f.rect(part.courtyard)
        side = f.piece.side_of(part)
        lo, hi = (y, y + h) if side in ("west", "east") else (x, x + w)
        if part.side == "top":
            z0, z1 = f.z_top - part.window_below, wall_top + 1
            if closed:
                z1 = min(f.z_top + f.above(part) + 1.0, wall_top - MIN_WALL)
        else:
            z0, z1 = f.p.floor, f.z_board + 0.5
        out.append(Window(side, lo - m, hi + m, z0, z1))
    joins = []
    for a in out:
        for b in out:
            z0, z1 = max(a.z0, b.z0), min(a.z1, b.z1)
            if a.side == b.side and 0 <= b.lo - a.hi < MIN_WALL and z0 < z1:
                joins.append(Window(a.side, a.hi - 0.1, b.lo + 0.1, z0, z1))
    return out + joins


def _openings(f: Frame, body: Part, wall_top: float, closed: bool) -> Part:
    """Cut `windows` through the walls, and through the gap to the board."""
    depth = f.off + 3
    for w in windows(f, wall_top, closed):
        span, h = w.hi - w.lo, w.z1 - w.z0
        if w.side in ("west", "east"):
            x = -2 if w.side == "west" else f.length + 2 - depth
            body -= Pos(x, w.lo, w.z0) * Box(depth, span, h, align=A)
        else:
            y = -2 if w.side == "south" else f.width + 2 - depth
            body -= Pos(w.lo, y, w.z0) * Box(span, depth, h, align=A)
    return body


@dataclass(frozen=True)
class Tab:
    """One lid tab: on a board side, at board coordinate `u` along it, with its
    pilot's centre (x, y, z) in case coordinates and the wall's outward normal."""

    side: str
    u: float
    x: float
    y: float
    z: float
    normal: tuple[float, float]


def _side_pairs(f: Frame) -> list[tuple[str, str]]:
    """Opposite wall pairs for the tabs: the long sides first."""
    r = f.piece.region
    ns, we = ("north", "south"), ("west", "east")
    return [ns, we] if r.width >= r.height else [we, ns]


def _window_spans(f: Frame, side: str) -> list[tuple[float, float]]:
    """Board-coordinate spans along `side` taken by its cable windows above the
    board (a back-side part's window runs below the board, far under a tab)."""
    m = f.p.opening_margin
    by_ref = {q.ref: q for q in f.piece.parts}
    out = []
    for ref in f.piece.openings:
        c = by_ref[ref].courtyard
        if by_ref[ref].side == "top" and f.piece.side_of(by_ref[ref]) == side:
            lo, hi = (c.x0, c.x1) if side in ("north", "south") else (c.y0, c.y1)
            out.append((lo - m, hi + m))
    return out


def _tab_rect(f: Frame, side: str, u: float) -> Rect:
    """A tab's plan footprint in board coordinates."""
    r, g = f.piece.region, f.p.gap
    a, b = u - TAB_W / 2, u + TAB_W / 2
    n0, n1 = LIP_FIT - g, LIP_FIT - g + TAB_T  # inward from the board edge
    return {
        "north": Rect(a, r.y0 + n0, b, r.y0 + n1),
        "south": Rect(a, r.y1 - n1, b, r.y1 - n0),
        "west": Rect(r.x0 + n0, a, r.x0 + n1, b),
        "east": Rect(r.x1 - n1, a, r.x1 - n0, b),
    }[side]


def _tab_need(f: Frame, side: str, u: float) -> float:
    """The lowest lid (wall top) at which a tab at `u` clears what is under it:
    a part's model, or a board screw's head."""
    reach = _tab_rect(f, side, u)
    floor = f.z_top + 0.5
    for q in f.piece.parts:
        if q.side == "top" and q.courtyard.overlaps(reach):
            floor = max(floor, f.z_top + f.above(q) + 0.5)
    k = SCREW_HEAD[0] / 2
    for h in f.piece.holes:
        if reach.overlaps(Rect(h.x - k, h.y - k, h.x + k, h.y + k)):
            floor = max(floor, f.z_top + SCREW_HEAD[1] + 0.5)
    return floor + TAB_DROP


def _pick_pair(cands: list[tuple[float, float]], lo: float, hi: float):
    """Two candidates (u, need) at the lowest lid that allows a pair at least
    two tab widths apart: those nearest the quarter points, else the two ends."""
    q1, q3 = lo + (hi - lo) / 4, lo + 3 * (hi - lo) / 4
    for level in sorted({n for _, n in cands}):
        ok = [u for u, n in cands if n <= level]
        a = min(ok, key=lambda u: abs(u - q1))
        b = min(ok, key=lambda u: abs(u - q3))
        if b - a < 2 * TAB_W:
            a, b = min(ok), max(ok)
        if b - a >= 2 * TAB_W:
            return level, (a, b)
    return None


def lid_tabs(f: Frame) -> tuple[float, list[Tab]]:
    """(wall top, the four lid tabs): two on each long side, placed clear of the
    cable windows and as low a lid as the parts under them allow; the short
    sides when the cable windows leave the long ones no room. The box grows
    taller only when no pair of tab positions clears its parts."""
    errors = []
    for pair in _side_pairs(f):
        try:
            return _tabs_on(f, pair)
        except EnclosureError as e:
            errors.append(str(e))
    raise EnclosureError("; ".join(errors))


def _tabs_on(f: Frame, pair: tuple[str, str]) -> tuple[float, list[Tab]]:
    p, r = f.p, f.piece.region
    wall_top = f.z_top + f.headroom + p.lid_clearance
    picks = {}
    for side in pair:
        lo_b, hi_b = (r.x0, r.x1) if side in ("north", "south") else (r.y0, r.y1)
        # A tab end keeps the slide fit from the perpendicular wall, as the
        # lip does: flush against it the lid would not go on.
        lo = lo_b - p.gap + LIP_FIT + TAB_W / 2
        hi = hi_b + p.gap - LIP_FIT - TAB_W / 2
        windows = _window_spans(f, side)
        cands = []
        u = lo
        while u <= hi + 1e-9:
            a, b = u - TAB_W / 2, u + TAB_W / 2
            if not any(a < w1 and w0 < b for w0, w1 in windows):
                cands.append((u, max(wall_top, _tab_need(f, side, u))))
            u += 0.5
        pick = _pick_pair(cands, lo, hi) if cands else None
        if pick is None:
            raise EnclosureError(
                f"{f.piece.name}: no room for two lid tabs on the {side} wall "
                "clear of its cable windows"
            )
        picks[side] = pick
    wall_top = max([wall_top] + [lv for lv, _ in picks.values()])
    z = wall_top - MIN_WALL - LID_CLEARANCE / 2
    inset = p.wall + LIP_FIT + TAB_T / 2  # outer edge to the pilot's middle
    tabs = []
    for side, (_, us) in picks.items():
        for u in us:
            if side in ("north", "south"):
                x, _ = f.xy(u, 0)
                y = f.width - inset if side == "north" else inset
                normal = (0.0, 1.0) if side == "north" else (0.0, -1.0)
            else:
                _, y = f.xy(0, u)
                x = inset if side == "west" else f.length - inset
                normal = (-1.0, 0.0) if side == "west" else (1.0, 0.0)
            tabs.append(Tab(side, u, x, y, z, normal))
    return wall_top, tabs


def _lip_inner(f: Frame) -> float:
    """From the case's outside to the inner face of the lid's lip."""
    return f.p.wall + LIP_FIT + MIN_WALL


def _tab_plan(tab: Tab, grow: float) -> Rect:
    """A lid tab's plan in case coordinates, grown on every side."""
    w, d = (TAB_W, TAB_T) if tab.normal[0] == 0 else (TAB_T, TAB_W)
    a, b = w / 2 + grow, d / 2 + grow
    return Rect(tab.x - a, tab.y - b, tab.x + a, tab.y + b)


def _lid_window(f: Frame, ref: str) -> Rect | None:
    """A lid window in case coordinates, clipped inside the locating lip."""
    part = next(q for q in f.piece.parts if q.ref == ref)
    x, y, w, h = f.rect(part.courtyard)
    m, i = f.p.opening_margin, _lip_inner(f)
    x0, y0 = max(x - m, i), max(y - m, i)
    x1, y1 = min(x + w + m, f.length - i), min(y + h + m, f.width - i)
    return Rect(x0, y0, x1, y1) if x1 > x0 and y1 > y0 else None


def _grown(r: Rect, d: float) -> Rect:
    return Rect(r.x0 - d, r.y0 - d, r.x1 + d, r.y1 + d)


def _free_spans(lo: float, hi: float, taken: list[tuple[float, float]]):
    """What is left of lo..hi, in pieces no longer than VENT_LONGEST with
    MIN_WALL between them; pieces under VENT_SHORTEST are dropped."""
    free, at = [], lo
    for a, b in [*sorted(taken), (hi, hi)]:
        if a > at:
            free.append((at, min(a, hi)))
        at = max(at, b)
    out = []
    for a, b in free:
        n = math.ceil((b - a + MIN_WALL) / (VENT_LONGEST + MIN_WALL) - 1e-9)
        size = (b - a + MIN_WALL) / n - MIN_WALL
        if size >= VENT_SHORTEST:
            starts = [a + k * (size + MIN_WALL) for k in range(n)]
            out += [(s, s + size) for s in starts]
    return out


def vents(f: Frame, tabs: list[Tab]) -> list[Rect]:
    """The lid's vent slots in case coordinates: a row over each part in the
    piece's `vents`, each slot running the short way across the part, clear of
    the lip, the lid tabs, the lid windows and the slots of parts named before
    it. Fails when less than VENT_SHARE of a part's courtyard ends up open."""
    if f.piece.vents and not f.piece.openings:
        raise EnclosureError(
            f"{f.piece.name}: vents {f.piece.vents} but no wall opening to let air in"
        )
    i = _lip_inner(f)
    windows = [_lid_window(f, ref) for ref in f.piece.lid_windows]
    taken = [_grown(w, MIN_WALL) for w in windows if w]
    taken += [_tab_plan(t, MIN_WALL) for t in tabs]
    out: list[Rect] = []
    for ref in f.piece.vents:
        part = next(q for q in f.piece.parts if q.ref == ref)
        x, y, w, h = f.rect(part.courtyard)
        m = VENT_MARGIN
        x0, x1 = max(x - m, i), min(x + w + m, f.length - i)
        y0, y1 = max(y - m, i), min(y + h + m, f.width - i)
        along_x = x1 - x0 <= y1 - y0
        (lo, hi), (c0, c1) = ((x0, x1), (y0, y1)) if along_x else ((y0, y1), (x0, x1))
        pitch = VENT_SLOT + MIN_WALL
        n = max(0, math.floor((c1 - c0 + MIN_WALL) / pitch + 1e-9))
        first = (c0 + c1 - (n * pitch - MIN_WALL)) / 2
        row = []
        for k in range(n):
            a, b = first + k * pitch, first + k * pitch + VENT_SLOT
            strip = Rect(lo, a, hi, b) if along_x else Rect(a, lo, b, hi)
            spans = [
                (t.x0, t.x1) if along_x else (t.y0, t.y1)
                for t in taken
                if t.overlaps(strip)
            ]
            for s, e in _free_spans(lo, hi, spans):
                row.append(Rect(s, a, e, b) if along_x else Rect(a, s, b, e))
        out += row
        taken += [_grown(r, MIN_WALL) for r in row]
    for ref in f.piece.vents:
        # A neighbour's slots count: they may leave this part no room for its
        # own because they are already over it.
        share = vent_share(f, out, ref)
        if share < VENT_SHARE:
            raise EnclosureError(
                f"{f.piece.name}: no room for a vent over {ref}: the lid above "
                f"{ref} is only {100 * share:.0f} % open, under "
                f"{100 * VENT_SHARE:.0f} %; name it earlier in vents"
            )
    return out


def vent_share(f: Frame, slots: list[Rect], ref: str) -> float:
    """How much of a part's courtyard the slots open (their round ends counted
    as square)."""
    part = next(q for q in f.piece.parts if q.ref == ref)
    x, y, w, h = f.rect(part.courtyard)
    body = Rect(x, y, x + w, y + h)
    shared = sum(
        (min(s.x1, body.x1) - max(s.x0, body.x0))
        * (min(s.y1, body.y1) - max(s.y0, body.y0))
        for s in slots
        if s.overlaps(body)
    )
    return shared / (w * h)


def _open_area(ws: list[Window]) -> float:
    """The area of the windows in one wall, overlaps counted once."""
    cuts = sorted({v for w in ws for v in (w.lo, w.hi)})
    total = 0.0
    for a, b in pairwise(cuts):
        at = -math.inf
        for w in sorted((w for w in ws if w.lo <= a and b <= w.hi), key=lambda w: w.z0):
            total += (b - a) * max(0.0, w.z1 - max(at, w.z0))
            at = max(at, w.z1)
    return total


def airflow(f: Frame) -> dict[str, float]:
    """Open area of the box in mm²: its lid vents, and the cable windows that
    let air in (gross: the plugs and leads in them take some of it)."""
    wall_top, tabs = lid_tabs(f)
    ws = windows(f, wall_top, closed=True)
    ends = (1 - math.pi / 4) * VENT_SLOT**2  # what a slot's round ends leave
    return {
        "vent_mm2": sum(s.width * s.height - ends for s in vents(f, tabs)),
        "inlet_mm2": sum(
            _open_area([w for w in ws if w.side == side])
            for side in ("north", "south", "west", "east")
        ),
    }


def _slot_cut(s: Rect, z: float, depth: float) -> Part:
    size, turn = max(s.width, s.height), 0 if s.width >= s.height else 90
    at = Pos((s.x0 + s.x1) / 2, (s.y0 + s.y1) / 2, z)
    return at * Rot(0, 0, turn) * extrude(SlotOverall(size, VENT_SLOT), depth)


def _along_normal(radius: float, length: float, normal) -> Part:
    """A cylinder centred on the origin with its axis along a wall's normal."""
    rot = Rot(90, 0, 0) if normal[0] == 0 else Rot(0, 90, 0)
    return rot * Cylinder(radius, length)


def tray(f: Frame) -> Part:
    height = f.z_top + f.p.lip
    body = _standoffs(f, _shell(f, height))
    body = _openings(f, body, height, closed=False)
    return _tabs(f, body)


def box(f: Frame) -> tuple[Part, Part]:
    """(base, lid). The lid sits on the walls, a lip locates it, and four
    screws through the long walls hold its tabs (`lid_tabs`)."""
    p = f.p
    wall_top, tabs = lid_tabs(f)
    base = _standoffs(f, _shell(f, wall_top))
    for tab in tabs:
        nx, ny = tab.normal
        d = TAB_T / 2 + LIP_FIT + p.wall / 2  # pilot's middle to the wall's middle
        base -= Pos(tab.x + nx * d, tab.y + ny * d, tab.z) * _along_normal(
            LID_CLEARANCE / 2, p.wall + 2, tab.normal
        )
    base = _openings(f, base, wall_top, closed=True)
    base = _tabs(f, base)

    lid = Pos(0, 0, wall_top) * Box(f.length, f.width, p.lid, align=A)
    t = LIP_FIT
    inner = _lip_inner(f)
    ring = Pos(p.wall + t, p.wall + t, wall_top - LIP_H) * Box(
        f.length - 2 * (p.wall + t), f.width - 2 * (p.wall + t), LIP_H, align=A
    )
    ring -= Pos(inner, inner, wall_top - LIP_H - 1) * Box(
        f.length - 2 * inner, f.width - 2 * inner, LIP_H + 2, align=A
    )
    lid += ring
    for tab in tabs:
        nx, ny = tab.normal
        w = (TAB_W, TAB_T) if nx == 0 else (TAB_T, TAB_W)
        lid += Pos(tab.x, tab.y, wall_top - TAB_DROP) * Box(
            w[0], w[1], TAB_DROP + 0.01, align=C
        )
        lid -= Pos(tab.x, tab.y, tab.z) * _along_normal(
            LID_PILOT / 2, TAB_T + 2, tab.normal
        )
    z, depth = wall_top - LIP_H - 1, LIP_H + p.lid + 2
    for ref in f.piece.lid_windows:
        # Clipped inside the locating lip and notched round the lid screws: a
        # window cut into either leaves a fin no printer holds (0.15 mm on
        # head 1, found by the thickness check, not by JLC3DP).
        r = _lid_window(f, ref)
        if r is None:
            continue
        cut = Pos(r.x0, r.y0, z) * Box(r.width, r.height, depth, align=A)
        for tab in tabs:
            k = _tab_plan(tab, t + MIN_WALL)
            cut -= Pos(k.x0, k.y0, z - 1) * Box(k.width, k.height, depth + 2, align=A)
        lid -= cut
    for s in vents(f, tabs):
        lid -= _slot_cut(s, z, depth)
    return base, lid


def keepout(f: Frame, board_step=None) -> Compound | None:
    """Everything the case must not touch, in case coordinates: this piece's
    share of the board STEP, plus a stand-in box for each part with no model.

    The bare PCB is cut to the piece's region: on a panel the rest is sawn off
    before the board goes in, whether another piece has it or it is scrap. The
    models of this piece's parts stay whole, so a connector overhanging the
    board edge through a window counts. The solids are not fused, and overlap
    where a stand-in covers a socket's model.
    """
    r = f.piece.region
    solids = []
    if board_step is not None:
        # The STEP puts the board's top-left corner at (0, 0) with y up and
        # the board's bottom face at z 0.
        pcb, models = split_step(board_step)
        piece = Pos(r.x0, -r.y1, -50) * Box(r.width, r.height, 100, align=A)
        mine = [m for m in models if model_owner(m, f.piece.parts)]
        move = Pos(f.off - r.x0, f.off + r.y1, f.z_board)
        solids += [move * s for m in (pcb & piece, *mine) for s in m.solids()]
    for q in f.piece.parts:
        if q.side != "top" or not q.height_source.startswith("enclosure.toml"):
            continue
        # The body, where the footprint draws one: a courtyard's margin can
        # stick out past the board edge where the part itself does not.
        x, y, w, h = f.rect(q.body or q.courtyard)
        solids.append(Pos(x, y, f.z_top) * Box(w, h, q.above or 0.01, align=A))
    return Compound(children=solids) if solids else None


def interference(case: Part, keep: Compound | None) -> float:
    """mm³ of case material inside the keep-out (a stand-in's overlap with a
    model under it counts twice)."""
    if keep is None:
        return 0.0
    total = 0.0
    for solid in keep.solids():
        clash = case & solid
        total += sum(s.volume for s in clash.solids()) if clash else 0.0
    return total


def blocked_screws(f: Frame, body: Part) -> list[str]:
    """The board screws a screwdriver cannot reach once the board is in.

    A pan head (SCREW_HEAD) has to go straight down its hole's axis from the
    case's top to the board, so a cylinder of the head's diameter from just
    above the board to past the top must miss the case. A lid boss above a
    board screw leaves room for the head but not for the screw to get there.
    """
    top = body.bounding_box().max.Z
    out = []
    for h in f.piece.holes:
        x, y = f.xy(h.x, h.y)
        reach = Pos(x, y, f.z_top + 0.1) * Cylinder(
            SCREW_HEAD[0] / 2, top - f.z_top + 1, align=C
        )
        hit = body & reach
        if hit and sum(s.volume for s in hit.solids()) > 0.01:
            out.append(h.ref)
    return out
