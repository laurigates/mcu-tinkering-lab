"""Layout mistakes visible on the placed board, before Freerouting runs (#1286).

A place-and-route takes minutes, and a bad board.toml ``[[tracks]]`` entry shows
up only at its end: as a DRC short, or as a net Freerouting gave up on.
route_board.py asks two questions of the placed board first:

- ``fixed_conflicts``: does a fixed track or via (board.toml ``[[tracks]]``,
  ``[[vias]]``) come within KiCad's clearance of another net's pad, track or
  via? Such copper fails DRC however the rest is routed, so the run stops.
- ``walled_in``: is there a pad, not yet joined to its whole net, that no track
  of its net class can leave? Fixed copper, pads, keepouts and the board's edge
  all count as walls. Freerouting may still neck a track down to get out, so
  this only warns.

Runs under KiCad's bundled Python (3.9); imports only pcbnew, ``dsn``
and the standard library, and changes nothing on the board.
"""

import heapq
import math

import dsn
import pcbnew

COPPER = (pcbnew.F_Cu, pcbnew.B_Cu)
# DRC forgives this much (KiCad's m_DRCEpsilon), so a track laid exactly at the
# clearance passes here as it does there.
EPSILON_MM = 0.0005
# The escape search's grid. A gap is judged with half a step to spare, so the
# grid never turns a gap that just fits into a wall.
STEP_MM = 0.05
# A track this far outside its pad's bounding box has left it.
AWAY_MM = 1.5


def _mm(v):
    return pcbnew.FromMM(v)


def _is_via(item):
    return item.GetClass() == "PCB_VIA"


def _pads(board):
    return [p for fp in board.GetFootprints() for p in fp.Pads()]


def pad_name(pad):
    return f"{pad.GetParentFootprint().GetReference()}:{pad.GetNumber()}"


def _where(at, origin):
    x, y = pcbnew.ToMM(at.x) - origin[0], pcbnew.ToMM(at.y) - origin[1]
    return f"({x:.2f}, {y:.2f})"


def _describe(item, origin):
    net = item.GetNetname() or "no net"
    if item.GetClass() == "PAD":
        return f"pad {pad_name(item)} ({net})"
    if _is_via(item):
        return f"the {net} via at {_where(item.GetPosition(), origin)}"
    return (
        f"the {net} track {_where(item.GetStart(), origin)}-"
        f"{_where(item.GetEnd(), origin)}"
    )


def _entry(board, item, spec):
    """The board.toml entry a fixed item came from, else its description."""
    if item.GetClass() == "PAD":
        return _describe(item, spec["origin"])
    x0, y0 = spec["origin"]

    def on(at, point):
        near = _mm(0.002)
        return (
            abs(at.x - _mm(x0 + point[0])) <= near
            and abs(at.y - _mm(y0 + point[1])) <= near
        )

    if _is_via(item):
        for v in spec.get("vias", []):
            if v["net"] == item.GetNetname() and on(item.GetPosition(), v["at"]):
                return f"[[vias]] {v['name']!r}"
        return _describe(item, spec["origin"])
    mine = [
        tr
        for tr in spec.get("tracks", [])
        if tr["net"] == item.GetNetname()
        and board.GetLayerID(tr["layer"]) == item.GetLayer()
    ]
    for tr in mine:
        for a, b in zip(tr["points"], tr["points"][1:]):
            if on(item.GetStart(), a) and on(item.GetEnd(), b):
                return f"[[tracks]] {tr['name']!r}, segment {a}-{b}"
    # build_board.py's short segment from a track's end to its pad's centre
    for tr in mine:
        if any(on(item.GetStart(), tr["points"][end]) for end in (0, -1)):
            return f"[[tracks]] {tr['name']!r}, its end inside the pad"
    return _describe(item, spec["origin"])


def net_rules(board, spec):
    """Net name -> (track, clearance, via diameter) in board units, from the
    board.toml net class that names the net, else [signal]."""

    def rule(cls):
        return tuple(
            _mm(um / 1000.0)
            for um in (cls["track_um"], cls["clearance_um"], cls["via_um"][0])
        )

    names = [
        n.GetNetname()
        for n in board.GetNetInfo().NetsByNetcode().values()
        if n.GetNetname()
    ]
    rules = {name: rule(spec["signal"]) for name in names}
    for cls in spec["classes"]:
        for name in dsn.expand(cls["nets"], names, f"class {cls['name']!r}"):
            rules[name] = rule(cls)
    return rules


def fixed_conflicts(board, spec):
    """One line per fixed track or via too close to another net's copper.

    The distance is KiCad's own: the larger of the two items' clearances. A
    custom rule in the .kicad_dru that asks for more is left to DRC.
    """
    fixed = [t for t in board.GetTracks() if t.IsLocked()]
    others = _pads(board) + fixed
    problems = []
    for i, item in enumerate(fixed):
        box = item.GetBoundingBox()
        # of two fixed items, the later one reports the pair
        for other in others[: len(others) - len(fixed) + i]:
            if other.GetNetCode() == item.GetNetCode() and item.GetNetCode() > 0:
                continue
            for layer in COPPER:
                if not (item.IsOnLayer(layer) and other.IsOnLayer(layer)):
                    continue
                need = max(item.GetOwnClearance(layer), other.GetOwnClearance(layer))
                near = other.GetBoundingBox()
                near.Inflate(need)
                if not near.Intersects(box):
                    continue
                a, b = item.GetEffectiveShape(layer), other.GetEffectiveShape(layer)
                if not a.Collide(b, max(0, need - _mm(EPSILON_MM))):
                    continue
                how = (
                    "touches"
                    if a.Collide(b, 0)
                    else f"comes within {pcbnew.ToMM(need):g} mm of"
                )
                problems.append(
                    f"{_entry(board, item, spec)} on {board.GetLayerName(layer)} "
                    f"{how} {_entry(board, other, spec)}"
                )
                break
    return problems


def _bounds(item):
    """(left, right, top, bottom) as plain ints: `_near` runs millions of times."""
    box = item.GetBoundingBox()
    return box.GetLeft(), box.GetRight(), box.GetTop(), box.GetBottom()


def _near(bounds, x, y, reach):
    """Whether (x, y) is within `reach` of `bounds`, the cheap test before Collide."""
    left, right, top, bottom = bounds
    return left - reach <= x <= right + reach and top - reach <= y <= bottom + reach


class _Walls:
    """What a new track or via of one net must keep clear of."""

    def __init__(self, board, spec, rules, net, pads):
        self.net = net
        _, own_clearance, _ = rules[net]
        self.slack = _mm(STEP_MM / 2)
        x0, y0 = spec["origin"]
        self.items = {layer: [] for layer in COPPER}
        for item in pads + list(board.GetTracks()):
            if item.GetNetname() == net:
                continue
            other = rules.get(item.GetNetname())
            gap = max(own_clearance, other[1]) if other else own_clearance
            for layer in COPPER:
                if item.IsOnLayer(layer):
                    self.items[layer].append(
                        (item.GetEffectiveShape(layer), _bounds(item), gap)
                    )
        # Freerouting keeps the class clearance from a keepout and the edge too.
        self.clearance = own_clearance
        areas = [z for z in board.Zones() if z.GetIsRuleArea()]
        self.areas = {
            layer: [z.Outline() for z in areas if z.IsOnLayer(layer)]
            for layer in COPPER
        }
        for k in spec.get("route_keepouts", []):
            left, top, right, bottom = k["rect"]
            area = pcbnew.SHAPE_POLY_SET()
            area.NewOutline()
            for x, y in ((left, top), (right, top), (right, bottom), (left, bottom)):
                area.Append(_mm(x0 + x), _mm(y0 + y))
            self.areas[board.GetLayerID(k["layer"])].append(area)
        self.near = self.items
        self.edge = board.GetBoardEdgesBoundingBox()
        self.smd = [
            (p.GetEffectiveShape(layer), _bounds(p))
            for p in pads
            if p.GetAttribute() == pcbnew.PAD_ATTRIB_SMD
            for layer in COPPER
            if p.IsOnLayer(layer)
        ]

    def look_near(self, item, reach):
        """Test only the walls within `reach` of `item` from now on."""
        left, right, top, bottom = _bounds(item)
        self.near = {
            layer: [
                w
                for w in walls
                if w[1][0] - reach <= right
                and left <= w[1][1] + reach
                and w[1][2] - reach <= bottom
                and top <= w[1][3] + reach
            ]
            for layer, walls in self.items.items()
        }

    def clear(self, at, radius, layer):
        """Whether a `radius` disc at `at` fits on `layer`."""
        reach = radius + self.clearance - self.slack
        if not (
            self.edge.GetLeft() + reach <= at.x <= self.edge.GetRight() - reach
            and self.edge.GetTop() + reach <= at.y <= self.edge.GetBottom() - reach
        ):
            return False
        if any(area.Collide(at, reach) for area in self.areas[layer]):
            return False
        for shape, bounds, gap in self.near[layer]:
            r = radius + gap - self.slack
            if _near(bounds, at.x, at.y, r) and shape.Collide(at, r):
                return False
        return True

    def via_fits(self, at, radius):
        if not all(self.clear(at, radius, layer) for layer in COPPER):
            return False
        # vias stay out of SMD pads, their own net's included
        return not any(
            _near(bounds, at.x, at.y, radius) and shape.Collide(at, radius)
            for shape, bounds in self.smd
        )


def _seeds(item, layer):
    """Points of `item` a new track may start from."""
    if item.GetClass() != "PAD":
        a, b = item.GetStart(), item.GetEnd()
        n = max(1, int(math.hypot(b.x - a.x, b.y - a.y) / _mm(4 * STEP_MM)))
        return [
            pcbnew.VECTOR2I(
                int(a.x + (b.x - a.x) * k / n), int(a.y + (b.y - a.y) * k / n)
            )
            for k in range(n + 1)
        ]
    shape, box, step = item.GetEffectiveShape(layer), item.GetBoundingBox(), _mm(0.1)
    centre = item.GetPosition()
    nx = box.GetWidth() // 2 // step
    ny = box.GetHeight() // 2 // step
    points = [
        pcbnew.VECTOR2I(centre.x + i * step, centre.y + j * step)
        for i in range(-nx, nx + 1)
        for j in range(-ny, ny + 1)
    ]
    return [p for p in points if shape.Collide(p, 0)]


def _leaves(item, layer, walls, track, via_radius, rest):
    """Whether a `track` wide track, or one as wide as a pad narrower than that
    (Freerouting necks a track into a fine-pitch pin), gets away from `item` on `layer`: `AWAY_MM`
    beyond it, to a place for a via, or onto copper in `rest`, the part of the
    net it is not joined to yet."""
    box = item.GetBoundingBox()
    if item.GetClass() == "PAD":
        size = item.GetSize(layer)
        track = min(track, size.x, size.y)
    radius = track // 2
    step = _mm(STEP_MM)
    # the search stops AWAY_MM out; past that, the widest via and clearance
    walls.look_near(item, _mm(AWAY_MM + 1.0) + max(radius, via_radius))
    centre = box.GetCenter()
    away_x = box.GetWidth() / 2 + _mm(AWAY_MM)
    away_y = box.GetHeight() / 2 + _mm(AWAY_MM)
    targets = [t.GetEffectiveShape(layer) for t in rest if t.IsOnLayer(layer)]
    queue, seen = [], set()

    def push(x, y):
        if (x, y) in seen:
            return
        seen.add((x, y))
        at = pcbnew.VECTOR2I(x, y)
        if walls.clear(at, radius, layer):
            # furthest out first: an open pad is decided in a few steps
            out = max(
                abs(x - centre.x) - box.GetWidth() / 2,
                abs(y - centre.y) - box.GetHeight() / 2,
            )
            heapq.heappush(queue, (-out, x, y))

    for p in _seeds(item, layer):
        push(p.x, p.y)
    while queue:
        _, x, y = heapq.heappop(queue)
        if abs(x - centre.x) > away_x or abs(y - centre.y) > away_y:
            return True
        at = pcbnew.VECTOR2I(x, y)
        if any(t.Collide(at, radius) for t in targets):
            return True
        if walls.via_fits(at, via_radius):
            return True
        for dx, dy in ((step, 0), (-step, 0), (0, step), (0, -step)):
            push(x + dx, y + dy)
    return False


def _joined(items):
    """`items` of one net, grouped into the pieces their copper already joins."""
    boxes = {id(i): i.GetBoundingBox() for i in items}
    groups = []
    for item in items:
        touching = [
            g
            for g in groups
            if any(
                boxes[id(item)].Intersects(boxes[id(other)])
                and item.IsOnLayer(layer)
                and other.IsOnLayer(layer)
                and item.GetEffectiveShape(layer).Collide(
                    other.GetEffectiveShape(layer), 0
                )
                for other in g
                for layer in COPPER
            )
        ]
        groups = [g for g in groups if g not in touching]
        groups.append([item] + [i for g in touching for i in g])
    return groups


def walled_in(board, spec, rules):
    """One line per piece of a net that Freerouting has to join to the rest and
    that no track of the net's class can leave.

    `rules` is net name -> (track, clearance, via diameter), board units, for
    every net (`net_rules`). An [fanout] in_pad pad is left out: its own via joins
    it to the pour. A piece is a pad with whatever the fixed tracks join it to: it is
    walled in when neither the pads nor the tracks in it have a way out.
    """
    skip = set((spec.get("fanout") or {}).get("in_pad", []))
    pads = _pads(board)
    by_net = {}
    for item in pads + list(board.GetTracks()):
        if item.GetNetname() in rules:
            by_net.setdefault(item.GetNetname(), []).append(item)
    problems = []
    for net, items in sorted(by_net.items()):
        groups = _joined(items)
        if len(groups) < 2:
            continue
        track, _, via = rules[net]
        walls = _Walls(board, spec, rules, net, pads)
        for group in groups:
            names = sorted(
                {
                    pad_name(i)
                    for i in group
                    if i.GetClass() == "PAD" and pad_name(i) not in skip
                }
            )
            if not names:
                continue
            rest = [i for g in groups if g is not group for i in g]
            if not any(
                i.IsOnLayer(layer) and _leaves(i, layer, walls, track, via // 2, rest)
                for i in group
                for layer in COPPER
            ):
                problems.append(
                    f"{', '.join(names)} ({net}): no {pcbnew.ToMM(track):g} mm track "
                    f"with {pcbnew.ToMM(walls.clearance):g} mm clearance can leave"
                )
    return problems
