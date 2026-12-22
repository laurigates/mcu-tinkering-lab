"""Where everything goes on the carrier schematic: groups, wires, labels (#1285).

`draw(items, nets, no_connect, groups)` returns a `Drawing` that `kicad.schematic`
writes out. The rules, in the order they apply:

- **Groups.** The parts are split into the groups of board.toml's `[schematic]`
  table (`groups_from`), each in its own titled frame. Parts no group lists go
  to a last one, "Other parts"; a carrier with no table is split by
  `auto_groups`.
- **Inside a group, wires.** A part with pins on more than two points (an IC, a
  connector, a transistor) is an anchor. Each signal pin of an anchor starts a
  row running away from the body, and the group's two-pin parts on that net are
  drawn on the row: pull-ups standing on it, parts to ground hanging from it, a
  series part in line, the row then going on with the series part's other net.
  A row that reaches a small anchor of the group (a transistor, a two-pin
  connector) runs into its pin.
- **Between groups, labels.** Every net a row carries is named by a global
  label, so a net that leaves the frame is found by name. A supply or ground net
  (`is_ground`, `is_supply`) is a power symbol instead, wherever it is used.
- **Banks.** A capacitor from supply to ground belongs to no row; those stand
  side by side between shared rails, as do the pull-ups of an anchor with more
  than MAX_ROWS of them.

Parts are placed in the order the group lists them: the first unplaced one
starts the next piece of the drawing.

Everything is an integer number of units of 1.27 mm (KiCad's connection grid),
sheet axes (y down), so the result is the same on every machine.
`check_nets` reads the finished drawing back the way KiCad does, by touching
ends, and raises unless it is the netlist: a layout bug stops the writer.
"""

from __future__ import annotations

import re
from collections.abc import Callable, Iterable
from dataclasses import dataclass, field
from itertools import pairwise
from typing import Any

from . import symbols
from .errors import KicadError

UNIT = 1.27
OTHER = "Other parts"
MECHANICAL = "Mechanical"
FLAGS = "ERC power flags"
MAX_ROWS = 4  # an anchor side with more pull-ups than this gets them as a bank
CHILD_POINTS = 3  # a row runs into an anchor with at most this many pin points
BANK_ROW = 12  # parts per row of a bank
WIDTH = 130  # units a group's pieces wrap at, unless the group says otherwise
GAP = 4  # between the pieces of a group
PAD = 3  # frame to content
TITLE = 5  # height of a frame's title line

Point = tuple[int, int]
Box = tuple[int, int, int, int]
Node = tuple[str, str]
# (angle, mirrored): KiCad's rotation of the symbol, then a flip about its y axis.
Orient = tuple[int, bool]
UPRIGHT: Orient = (0, False)

_SUPPLY = re.compile(r"\+.*|(.*_)?(VBAT|5V|3V3)")


@dataclass(frozen=True)
class Item:
    """One symbol instance to place: a component or a power flag."""

    ref: str
    lib_id: str
    value: str
    footprint: str
    fields: tuple[tuple[str, str], ...]
    block: str
    pins: tuple[symbols.Pin, ...]
    extent: tuple[float, float, float, float]
    uid: str  # uuid key of the symbol; "sym/<ref>" or "flag/<net>"
    pin_key: str  # prefix of its pin and no-connect keys
    part_key: str = ""  # hardware.toml part id
    names: tuple[tuple[str, str], ...] = ()  # pin number -> name, where drawn


@dataclass(frozen=True)
class Group:
    title: str
    refs: tuple[str, ...]
    width: int = WIDTH


@dataclass
class Drawing:
    """Primitives in units, and the boxes they cover."""

    syms: list[tuple[Item, int, int, Orient, tuple[float, float, str]]] = field(
        default_factory=list
    )
    wires: list[tuple[Point, Point, str]] = field(default_factory=list)
    labels: list[tuple[str, Point, int]] = field(default_factory=list)
    powers: list[tuple[str, Point, Point]] = field(default_factory=list)
    ncs: list[tuple[str, str, Point]] = field(default_factory=list)
    texts: list[tuple[str, float, float, str, float]] = field(default_factory=list)
    frames: list[Box] = field(default_factory=list)
    boxes: list[Box] = field(default_factory=list)

    def wire(self, a: Point, b: Point, net: str) -> None:
        if a != b:
            self.wires.append((a, b, net))

    def add(self, other: Drawing, dx: int = 0, dy: int = 0) -> None:
        def at(p: Point) -> Point:
            return (p[0] + dx, p[1] + dy)

        self.syms += [
            (i, x + dx, y + dy, o, (t[0] + dx, t[1] + dy, t[2]))
            for i, x, y, o, t in other.syms
        ]
        self.wires += [(at(a), at(b), n) for a, b, n in other.wires]
        self.labels += [(n, at(p), a) for n, p, a in other.labels]
        self.powers += [(n, at(p), d) for n, p, d in other.powers]
        self.ncs += [(r, n, at(p)) for r, n, p in other.ncs]
        self.texts += [(s, x + dx, y + dy, j, z) for s, x, y, j, z in other.texts]
        self.frames += [shift(b, dx, dy) for b in other.frames]
        self.boxes += [shift(b, dx, dy) for b in other.boxes]

    def bounds(self) -> Box:
        if not self.boxes:
            return (0, 0, 0, 0)
        return (
            min(b[0] for b in self.boxes),
            min(b[1] for b in self.boxes),
            max(b[2] for b in self.boxes),
            max(b[3] for b in self.boxes),
        )


def shift(b: Box, dx: int, dy: int) -> Box:
    return (b[0] + dx, b[1] + dy, b[2] + dx, b[3] + dy)


def overlap(a: Box, b: Box) -> bool:
    return a[0] < b[2] and b[0] < a[2] and a[1] < b[3] and b[1] < a[3]


def text_width(s: str) -> int:
    """Units a string takes in KiCad's 1.27 mm stroke font, rounded up."""
    return (len(s) * 95 + 99) // 100


def label_length(net: str) -> int:
    return text_width(net) + 2


def is_ground(net: str) -> bool:
    return net == "GND" or net.endswith("_GND")


def is_supply(net: str, nodes: int) -> bool:
    """A net drawn as a supply arrow: `+...`, or a VBAT/5V/3V3 with 3 pins or more.

    A two-pin one is a link in a chain (jumper to diode) and reads better drawn
    through.
    """
    return bool(_SUPPLY.fullmatch(net)) and (net.startswith("+") or nodes > 2)


# --- Symbol geometry ----------------------------------------------------------


def turn(x: float, y: float, orient: Orient) -> tuple[float, float]:
    """A library point (y up) as an offset on the sheet (y down)."""
    angle, mirrored = orient
    dx, dy = {0: (x, -y), 90: (-y, -x), 180: (-x, y), 270: (y, x)}[angle]
    return (-dx if mirrored else dx, dy)


def pin_offset(pin: symbols.Pin, orient: Orient = UPRIGHT) -> Point:
    x, y = turn(pin.x / UNIT, pin.y / UNIT, orient)
    if abs(x - round(x)) > 1e-6 or abs(y - round(y)) > 1e-6:
        raise KicadError(f"pin {pin.number} at ({pin.x}, {pin.y}) is off the grid")
    return (round(x), round(y))


def pin_direction(pin: symbols.Pin, orient: Orient = UPRIGHT) -> Point:
    """Which way a wire leaves the pin, on the sheet."""
    # A library pin's angle points from its connection point toward the body.
    outward = {0: (-1, 0), 180: (1, 0), 90: (0, -1), 270: (0, 1)}
    if pin.angle not in outward:
        raise KicadError(
            f"pin {pin.number} at angle {pin.angle}: expected 0/90/180/270"
        )
    x, y = turn(*outward[pin.angle], orient)
    return (round(x), round(y))


def body(item: Item, orient: Orient = UPRIGHT) -> Box:
    """The symbol's extent on the sheet, pins included, rounded outward."""
    x0, y0, x1, y1 = (v / UNIT for v in item.extent)
    a, b = turn(x0, y0, orient), turn(x1, y1, orient)
    return (
        _floor(min(a[0], b[0])),
        _floor(min(a[1], b[1])),
        -_floor(-max(a[0], b[0])),
        -_floor(-max(a[1], b[1])),
    )


def _floor(v: float) -> int:
    r = round(v)
    return r if abs(v - r) < 1e-6 else int(v // 1)


def points(item: Item) -> list[symbols.Pin]:
    """One pin per connection point, in file order; stacked pins share a wire."""
    seen, out = set(), []
    for p in item.pins:
        if (p.x, p.y) not in seen:
            seen.add((p.x, p.y))
            out.append(p)
    return out


def is_two_pin(item: Item) -> bool:
    """A resistor, capacitor, diode: two pins in line, facing apart."""
    ps = points(item)
    if len(ps) != 2:
        return False
    a, b = (pin_direction(p) for p in ps)
    return (a[0] + b[0], a[1] + b[1]) == (0, 0) and (
        ps[0].x == ps[1].x or ps[0].y == ps[1].y
    )


def facing(item: Item, pin: symbols.Pin, way: Point) -> Orient:
    """The rotation of a two-pin part that points `pin` `way`."""
    for angle in (0, 90, 180, 270):
        if pin_direction(pin, (angle, False)) == way:
            return (angle, False)
    raise KicadError(f"{item.ref}: pin {pin.number} cannot face {way}")


# --- Groups -------------------------------------------------------------------


def groups_from(table: Any, items: Iterable[Item], where: str) -> list[Group]:
    """board.toml's `[[schematic.groups]]`, resolved to references.

    Each has a `title`, `parts` (references, or `[blocks.<id>]` ids standing for
    all their parts) and optionally `width`, in mm, where its pieces wrap.
    """
    items = list(items)
    if not isinstance(table, dict) or set(table) != {"groups"}:
        raise KicadError(f"{where} [schematic]: expected [[schematic.groups]] only")
    known = {i.ref: i for i in items}
    taken: dict[str, str] = {}
    out = []
    for entry in table["groups"]:
        title = entry.get("title")
        if not isinstance(title, str) or not title:
            raise KicadError(f"{where} [[schematic.groups]]: every group needs a title")
        at = f"{where} [[schematic.groups]] {title!r}"
        unknown = sorted(set(entry) - {"title", "parts", "width"})
        if unknown:
            raise KicadError(f"{at}: unknown key(s) {unknown}")
        width = entry.get("width", WIDTH * UNIT)
        if isinstance(width, bool) or not isinstance(width, (int, float)) or width <= 0:
            raise KicadError(f"{at}: width must be a length in mm, got {width!r}")
        parts = entry.get("parts")
        if not isinstance(parts, list) or not parts:
            raise KicadError(f"{at}: parts must list references or block ids")
        refs: list[str] = []
        listed = {p for p in parts if p in known}
        for name in parts:
            if name in known:
                found = [name]
            else:
                # A reference listed by itself is placed there, not with its block.
                found = [
                    i.ref
                    for i in items
                    if i.part_key.startswith(f"{name}_") and i.ref not in listed
                ]
                # Its ICs start pieces before its two-pin parts do.
                found.sort(key=lambda r: -len(points(known[r])))
                if not found or not re.fullmatch(r"[a-z][a-z0-9_]*", str(name)):
                    raise KicadError(
                        f"{at}: {name!r} is neither a part of this carrier nor a block"
                    )
            for ref in found:
                if ref in taken:
                    raise KicadError(f"{at}: {ref} is already in {taken[ref]!r}")
                taken[ref] = title
                refs.append(ref)
        out.append(Group(title, tuple(refs), round(width / UNIT)))
    rest = [i.ref for i in items if i.ref not in taken]
    bare = tuple(r for r in rest if not known[r].pins)
    loose = tuple(r for r in rest if known[r].pins)
    if loose:
        out.append(Group(OTHER, loose))
    if bare:
        out.append(Group(MECHANICAL, bare))
    return out


def auto_groups(items: Iterable[Item], net_of: dict[Node, str]) -> list[Group]:
    """One group per anchor, largest first, each two-pin part with the anchor
    it shares most signal nets with; what is left goes to OTHER."""
    items = list(items)
    count: dict[str, int] = {}
    for net in net_of.values():
        count[net] = count.get(net, 0) + 1

    def signals(item: Item) -> set[str]:
        nets = {net_of.get((item.ref, p.number), "") for p in item.pins} - {""}
        return {n for n in nets if not is_ground(n) and not is_supply(n, count[n])}

    anchors = [i for i in items if i.pins and not is_two_pin(i)]
    anchors.sort(key=lambda i: -len(points(i)))
    members: dict[str, list[str]] = {a.ref: [a.ref] for a in anchors}
    loose = []
    for item in items:
        if not item.pins or not is_two_pin(item):
            continue
        mine = signals(item)
        best = max(anchors, key=lambda a: len(mine & signals(a)), default=None)
        if best is None or not mine & signals(best):
            loose.append(item.ref)
        else:
            members[best.ref].append(item.ref)
    out = [Group(f"{a.ref} {a.value}", tuple(members[a.ref])) for a in anchors]
    if loose:
        out.append(Group(OTHER, tuple(loose)))
    bare = tuple(i.ref for i in items if not i.pins)
    if bare:
        out.append(Group(MECHANICAL, bare))
    return out


# --- One group ----------------------------------------------------------------


@dataclass(frozen=True)
class _Leg:
    """A two-pin part seen from one of its nets."""

    item: Item
    near: symbols.Pin
    far: symbols.Pin
    far_net: str


class _Drawer:
    """Draws one group's parts; each is placed once."""

    def __init__(
        self,
        items: list[Item],
        net_of: dict[Node, str],
        size: dict[str, int],
    ):
        self.items = items
        self.net_of = net_of
        self.size = size  # nodes per net, on the whole carrier
        self.todo = {i.ref: i for i in items}
        self.banked: set[str] = set()

    def ground(self, net: str) -> bool:
        return is_ground(net)

    def supply(self, net: str) -> bool:
        return is_supply(net, self.size.get(net, 0))

    def power(self, net: str) -> bool:
        return self.ground(net) or self.supply(net)

    def net(self, item: Item, pin: symbols.Pin) -> str:
        return self.net_of.get((item.ref, pin.number), "")

    # Two-pin parts

    def legs(self, net: str) -> list[_Leg]:
        """The unplaced two-pin parts on `net`, in group order."""
        out = []
        for item in self.items:
            if item.ref not in self.todo or item.ref in self.banked:
                continue
            if not item.pins or not is_two_pin(item):
                continue
            a, b = points(item)
            na, nb = self.net(item, a), self.net(item, b)
            if na == nb or not na or not nb:
                continue
            if na == net:
                out.append(_Leg(item, a, b, nb))
            elif nb == net:
                out.append(_Leg(item, b, a, na))
        return out

    def upright(self, d: Drawing, leg: _Leg, x: int, y: int, way: int) -> Point:
        """`leg`'s part standing at (x, y), near pin there, far pin up (-1) or down."""
        orient = facing(leg.item, leg.near, (0, -way))
        near, far = pin_offset(leg.near, orient), pin_offset(leg.far, orient)
        ox, oy = x - near[0], y - near[1]
        box = shift(body(leg.item, orient), ox, oy)
        mid = (2 * y + (far[1] - near[1])) / 2
        width = max(text_width(leg.item.ref), text_width(leg.item.value))
        d.syms.append((leg.item, ox, oy, orient, (box[2] + 0.5, mid, "side")))
        d.boxes.append((box[0], min(box[1], y), box[2] + 1 + width, max(box[3], y)))
        del self.todo[leg.item.ref]
        return (ox + far[0], oy + far[1])

    def stand_width(self, item: Item) -> tuple[int, int]:
        """Units an upright part takes left and right of its pins."""
        a = points(item)[0]
        orient = facing(item, a, (0, -1))
        box, pin = body(item, orient), pin_offset(a, orient)
        width = max(text_width(item.ref), text_width(item.value))
        return (pin[0] - box[0], box[2] - pin[0] + 1 + width)

    def inline(self, d: Drawing, leg: _Leg, x: int, sx: int) -> int:
        """`leg`'s part in line with the row at x; returns the far pin's x."""
        orient = facing(leg.item, leg.near, (-sx, 0))
        near, far = pin_offset(leg.near, orient), pin_offset(leg.far, orient)
        width = max(text_width(leg.item.ref), text_width(leg.item.value))
        span = abs(far[0] - near[0])
        lead = max(0, (width - span + 1) // 2) + 1
        d_x = x + sx * lead
        ox, oy = d_x - near[0], -near[1]
        box = shift(body(leg.item, orient), ox, oy)
        mid = (2 * d_x + sx * span) / 2
        tall = max(-box[1], box[3]) > 1
        how = "along tall" if tall else "along"
        d.syms.append((leg.item, ox, oy, orient, (mid, 0.0, how)))
        half = (width + 1) // 2 + 1
        room = 4 if tall else 3
        d.boxes.append((_floor(mid) - half, -room, _floor(mid) + half + 1, room))
        d.boxes.append(box)
        net = self.net(leg.item, leg.near)
        d.wire((x, 0), (d_x, 0), net)
        del self.todo[leg.item.ref]
        end = d_x + sx * span
        out = end + sx * lead
        d.wire((end, 0), (out, 0), leg.far_net)
        return out

    # Ends

    def label(self, d: Drawing, net: str, at: Point, way: Point) -> None:
        length = label_length(net)
        x, y = at
        d.labels.append(
            (net, at, {(1, 0): 0, (0, -1): 90, (-1, 0): 180, (0, 1): 270}[way])
        )
        d.boxes.append(
            (
                min(x + way[0] * length, x - abs(way[1])),
                min(y + way[1] * length, y - abs(way[0])),
                max(x + way[0] * length, x + abs(way[1])),
                max(y + way[1] * length, y + abs(way[0])),
            )
        )

    def symbol(self, d: Drawing, net: str, at: Point, way: Point) -> None:
        """A power symbol whose body lies `way` of `at`; its name beyond it."""
        d.powers.append((net, at, way))
        x, y = at
        if way[1]:
            half = max(1, (text_width(net) + 1) // 2)
            d.boxes.append(
                (x - half, min(y, y + 4 * way[1]), x + half, max(y, y + 4 * way[1]))
            )
        else:
            end = x + way[0] * (3 + text_width(net))
            d.boxes.append((min(x, end), y - 1, max(x, end), y + 1))

    def terminal(self, d: Drawing, net: str, at: Point, way: Point) -> None:
        if self.power(net):
            self.symbol(d, net, at, way)
        else:
            self.label(d, net, at, way)

    def stop(self, d: Drawing, net: str, x: int, sx: int) -> None:
        """The end of a row that carried parts: a supply stands, a ground hangs."""
        if self.power(net):
            self.symbol(d, net, (x, 0), (0, 1 if self.ground(net) else -1))
        else:
            self.label(d, net, (x, 0), (sx, 0))

    @staticmethod
    def reach(net: str) -> int:
        """Units from an in-line part to an upright power symbol, for its name."""
        return max(0, (text_width(net) + 1) // 2 - 1)

    # Rows

    def row(self, net: str, sx: int, seen: set[Node], named: bool = False) -> Drawing:
        """What hangs on `net` from (0, 0) in direction `sx`; the caller wires to it.

        `seen` is the net's nodes already on this wire; `named` says a label is
        already on it.
        """
        d = Drawing()
        if self.power(net):
            self.symbol(d, net, (0, 0), (sx, 0))
            return d
        legs = self.legs(net)
        downs = [g for g in legs if self.ground(g.far_net)]
        ups = [g for g in legs if self.supply(g.far_net)]
        across = [g for g in legs if not self.power(g.far_net)]
        # The row runs on into a small anchor, or else through a series part;
        # parallel parts to one net hang side by side.
        child = self.child(net) if sx > 0 else None
        far = [g.far_net for g in across]
        single = [g for g in across if far.count(g.far_net) == 1]
        series = None if child else max(single, key=self.onward, default=None)
        seen = seen | {(g.item.ref, g.near.number) for g in legs}
        if child:
            seen.add((child[0].ref, child[2].number))
        whole = len(seen) >= self.size.get(net, 0)
        if series is None and child is None and whole and len(ups) == 1 and not downs:
            series = ups.pop()
        downs += [g for g in across if g is not series]
        if not (ups or downs or series or child):
            if not (named and whole):
                self.label(d, net, (0, 0), (sx, 0))
            return d
        taps: set[int] = set()
        reach = 1
        for legs_, way in ((ups, -1), (downs, 1)):
            reach = max(reach, self.stand(d, net, legs_, way, sx, taps))
        x = sx * reach
        if (series or child) and not named:
            x += sx
            taps.add(x)
            d.wire((x, 0), (x, -1), net)
            self.label(d, net, (x, -1), (0, -1))
            x += sx * 2
        self.trunk(
            d, net, taps, x if series or child or not (named and whole) else None
        )
        if series:
            end = self.inline(d, series, x, sx)
            node = (series.item.ref, series.far.number)
            if self.power(series.far_net):
                out = end + sx * self.reach(series.far_net)
                d.wire((end, 0), (out, 0), series.far_net)
                self.stop(d, series.far_net, out, sx)
            else:
                d.add(self.row(series.far_net, sx, {node}), end)
        elif child:
            item, orient, pin = child
            d.add(self.cell(item, orient, pin), x)
        elif not (named and whole):
            self.stop(d, net, x, sx)
        return d

    def onward(self, leg: _Leg) -> int:
        """How much of the group a series part leads to."""
        more = sum(1 for g in self.legs(leg.far_net) if g.item is not leg.item)
        return more + (1 if self.child(leg.far_net) else 0)

    def trunk(self, d: Drawing, net: str, taps: set[int], end: int | None) -> None:
        xs = {0} | taps | ({end} if end is not None else set())
        order = sorted(xs)
        for a, b in pairwise(order):
            d.wire((a, 0), (b, 0), net)
        d.boxes.append((order[0], -1, order[-1], 1))

    def stand(
        self, d: Drawing, net: str, legs: list[_Leg], way: int, sx: int, taps: set[int]
    ) -> int:
        """Upright parts along the row, those to one far net sharing its end."""
        far_nets = list(dict.fromkeys(g.far_net for g in legs))
        x = 1
        for far_net in far_nets:
            run = [g for g in legs if g.far_net == far_net]
            half = max(1, (text_width(far_net) + 1) // 2) if self.power(far_net) else 1
            ends: list[Point] = []
            for k, leg in enumerate(run):
                left, right = self.stand_width(leg.item)
                if k == 0:
                    left, right = max(left, half), max(right, half)
                before, after = (left, right) if sx > 0 else (right, left)
                x += before
                at = sx * x
                taps.add(at)
                d.wire((at, 0), (at, way), net)
                ends.append(self.upright(d, leg, at, way, way))
                x += after + 1
            self.rail(d, far_net, ends, way)
        return x

    def rail(self, d: Drawing, net: str, ends: list[Point], way: int) -> None:
        """Joins the far ends of upright parts and names them once, at the first."""
        y = max(p[1] * way for p in ends) * way + (way if len(ends) > 1 else 0)
        for x, ey in ends:
            d.wire((x, ey), (x, y), net)
        order = sorted({p[0] for p in ends})
        for a, b in pairwise(order):
            d.wire((a, y), (b, y), net)
        self.terminal(d, net, (ends[0][0], y), (0, way))

    # Anchors

    def child(self, net: str) -> tuple[Item, Orient, symbols.Pin] | None:
        """A small unplaced anchor of the group that a row on `net` can run into."""
        for item in self.items:
            if item.ref not in self.todo or not item.pins or is_two_pin(item):
                continue
            ps = points(item)
            if len(ps) > CHILD_POINTS:
                continue
            pin = next((p for p in ps if self.net(item, p) == net), None)
            if pin is None:
                continue
            for orient in ((0, False), (90, False), (90, True)):
                if pin_direction(pin, orient) == (-1, 0):
                    return item, orient, pin
        return None

    def cell(
        self,
        item: Item,
        orient: Orient | None = None,
        entry: symbols.Pin | None = None,
    ) -> Drawing:
        """An anchor and all its rows; with `entry`, (0, 0) is that pin's wire end."""
        del self.todo[item.ref]
        ps = points(item)
        if orient is None:
            # A connector's pins face right, so its rows read left to right.
            lone = {pin_direction(p) for p in ps} == {(-1, 0)}
            orient = (0, lone)
        d = Drawing()
        box = body(item, orient)
        d.boxes.append(box)
        sides: dict[Point, list[tuple[Point, symbols.Pin]]] = {
            w: [] for w in ((-1, 0), (1, 0), (0, -1), (0, 1))
        }
        for p in ps:
            at = pin_offset(p, orient)
            if self.net(item, p):
                sides[pin_direction(p, orient)].append((at, p))
            else:
                d.ncs.append((item.ref, p.number, at))
                d.boxes.append((at[0] - 1, at[1] - 1, at[0] + 1, at[1] + 1))
        self.bank_pull_ups(item, ps)

        # Power pins above and below end in symbols there; signals turn right.
        clear = {-1: box[1] - 2, 1: box[3] + 2}
        elbows: dict[int, list[tuple[Point, symbols.Pin]]] = {-1: [], 1: []}
        for way in (-1, 1):
            power = [
                (a, p) for a, p in sides[(0, way)] if self.power(self.net(item, p))
            ]
            elbows[way] = [e for e in sides[(0, way)] if e not in power]
            if power:
                self.power_pins(d, item, sorted(power), way)
                clear[way] = (
                    min(b[1] for b in d.boxes) - 1
                    if way < 0
                    else max(b[3] for b in d.boxes) + 1
                )
        right_text = self.name(d, item, orient, box, sides)
        self.pin_names(d, item, orient)

        # Top pins from the left are the highest rows, bottom ones the lowest.
        rows = [(a, p, -1) for a, p in sorted(elbows[-1])]
        rows += [(a, p, 0) for a, p in sorted(sides[(1, 0)], key=lambda e: e[0][1])]
        rows += [(a, p, 1) for a, p in sorted(elbows[1], reverse=True)]
        self.side(d, item, rows, 1, max(box[2] + 1, right_text), box[2] + 1, clear)
        left = [(a, p, 0) for a, p in sorted(sides[(-1, 0)], key=lambda e: e[0][1])]
        if entry is None:
            self.side(d, item, left, -1, box[0] - 1, box[0] - 1, clear)
            return d
        e_at = pin_offset(entry, orient)
        start = box[0] - 1
        for at, p, _ in left:
            if p is entry:
                continue
            end = (at[0] - 1, at[1])
            d.wire(at, end, self.net(item, p))
            self.terminal(d, self.net(item, p), end, (-1, 0))
        start = min(start, min(b[0] for b in d.boxes))
        d.wire((start, e_at[1]), e_at, self.net(item, entry))
        out = Drawing()
        out.add(d, -start, -e_at[1])
        return out

    def bank_pull_ups(self, item: Item, ps: list[symbols.Pin]) -> None:
        """Leaves the pull-ups of a crowded anchor to the bank."""
        lone = []
        for p in ps:
            net = self.net(item, p)
            if not net or self.power(net):
                continue
            legs = self.legs(net)
            if len(legs) == 1 and self.supply(legs[0].far_net):
                lone.append(legs[0].item.ref)
        if len(lone) > MAX_ROWS:
            self.banked.update(lone)

    def power_pins(
        self,
        d: Drawing,
        item: Item,
        pins: list[tuple[Point, symbols.Pin]],
        way: int,
    ) -> None:
        """Symbols at an anchor's top or bottom power pins, one per run of a net."""
        runs: list[tuple[str, list[Point]]] = []
        for at, p in pins:
            net = self.net(item, p)
            if runs and runs[-1][0] == net and runs[-1][1][0][1] == at[1]:
                runs[-1][1].append(at)
            else:
                runs.append((net, [at]))
        last: int | None = None
        raised = 0
        for net, ats in runs:
            half = (text_width(net) + 1) // 2
            x = ats[0][0]
            raised = 4 - raised if last is not None and x - half < last else 0
            y = ats[0][1] + way * (1 + raised)
            for a in ats:
                d.wire(a, (a[0], y), net)
            for a, b in pairwise(ats):
                d.wire((a[0], y), (b[0], y), net)
            self.symbol(d, net, (x, y), (0, way))
            last = max(x + half, ats[-1][0])

    def name(
        self,
        d: Drawing,
        item: Item,
        orient: Orient,
        box: Box,
        sides: dict[Point, list[Any]],
    ) -> int:
        """The anchor's reference and value, where no wire runs; the x they end at."""
        width = max(text_width(item.ref), text_width(item.value))
        top, bottom = sides[(0, -1)], sides[(0, 1)]
        if not top or min(a[0] for a, _ in top) - box[0] > width + 1:
            x, y, end = box[0], box[1], box[0] + width
            d.boxes.append((x, y - 4, end, y))
            d.syms.append((item, 0, 0, orient, (x, y - 1.25, "above")))
        elif not sides[(1, 0)]:
            x, end = box[2], box[2] + 1 + width
            d.boxes.append((x, -2, end, 2))
            d.syms.append((item, 0, 0, orient, (x + 0.5, 0.0, "side")))
        elif not bottom or min(a[0] for a, _ in bottom) - box[0] > width + 1:
            x, y, end = box[0], box[3], box[0] + width
            d.boxes.append((x, y, end, y + 4))
            d.syms.append((item, 0, 0, orient, (x, y + 3, "above")))
        else:
            y = min(b[1] for b in d.boxes)
            x, end = box[0], box[0] + width
            d.boxes.append((x, y - 4, end, y))
            d.syms.append((item, 0, 0, orient, (x, y - 1.25, "above")))
        return end + 1

    def pin_names(self, d: Drawing, item: Item, orient: Orient) -> None:
        """A single-row connector's pin names, on the side its pins do not face."""
        if not item.names:
            return
        names = dict(item.names)
        box = body(item, orient)
        ps = points(item)
        way = pin_direction(ps[0], orient)[0]
        for p in ps:
            name = names.get(p.number, "")
            if not name:
                continue
            y = pin_offset(p, orient)[1]
            x = box[2] + 0.5 if way < 0 else box[0] - 0.5
            d.texts.append((name, x, y, "left" if way < 0 else "right", 1.27))
            width = text_width(name) + 1
            d.boxes.append(
                (box[2], y - 1, box[2] + width, y + 1)
                if way < 0
                else (box[0] - width, y - 1, box[0], y + 1)
            )

    def side(
        self,
        d: Drawing,
        item: Item,
        rows: list[tuple[Point, symbols.Pin, int]],
        sx: int,
        edge: int,
        body_edge: int,
        clear: dict[int, int],
    ) -> None:
        """One side's rows, spread so none overlaps, and the wires out to them.

        From the middle pin outward, each row takes the y nearest its pin that
        clears those already placed. The jogs then nest without crossing: the
        further a row is from the middle, the nearer the body its jog.
        """
        if not rows:
            return
        drawn = [
            self.row(self.net(item, p), sx, self.stacked(item, p)) for _, p, _ in rows
        ]
        # Plain ends stay level with their pins, below the anchor's name.
        if all(
            len(r.boxes) == 1 and k[2] == 0 for r, k in zip(drawn, rows, strict=True)
        ):
            edge = body_edge
        inner = [k for k, r in enumerate(rows) if r[2] == 0]
        pivot = inner[len(inner) // 2] if inner else None
        ys: dict[int, int] = {}
        placed: list[Box] = []

        def put(k: int, y: int, step: int) -> None:
            while any(
                overlap(shift(b, 0, y), other)
                for b in drawn[k].boxes
                for other in placed
            ):
                y += step
            ys[k] = y
            placed.extend(shift(b, 0, y) for b in drawn[k].boxes)

        if pivot is not None:
            put(pivot, rows[pivot][0][1], 1)
        first_down = pivot + 1 if pivot is not None else sum(r[2] < 0 for r in rows)
        last = ys[pivot] if pivot is not None else clear[-1] + 2
        for k in range(first_down - (2 if pivot is not None else 1), -1, -1):
            at, _, kind = rows[k]
            want = clear[-1] if kind < 0 else at[1]
            put(k, min(want, last - 2), -1)
            last = ys[k]
        last = ys[pivot] if pivot is not None else clear[1] - 2
        for k in range(first_down, len(rows)):
            at, _, kind = rows[k]
            want = clear[1] if kind > 0 else at[1]
            put(k, max(want, last + 2), 1)
            last = ys[k]

        up = [k for k in ys if rows[k][2] == 0 and ys[k] < rows[k][0][1]]
        down = [k for k in ys if rows[k][2] == 0 and ys[k] > rows[k][0][1]]
        track = {k: edge + sx * n for n, k in enumerate(sorted(up))}
        track |= {k: edge + sx * n for n, k in enumerate(sorted(down, reverse=True))}
        start = edge + sx * max(len(up), len(down))
        for k, (at, p, kind) in enumerate(rows):
            net, y = self.net(item, p), ys[k]
            if kind:
                d.wire(at, (at[0], y), net)
                d.wire((at[0], y), (start, y), net)
            elif k in track:
                d.wire(at, (track[k], at[1]), net)
                d.wire((track[k], at[1]), (track[k], y), net)
                d.wire((track[k], y), (start, y), net)
            else:
                d.wire(at, (start, y), net)
            d.add(drawn[k], start, y)
        lo, hi = min(ys.values()), max(ys.values())
        d.boxes.append((min(edge, start), lo, max(edge, start), hi))

    def stacked(self, item: Item, pin: symbols.Pin) -> set[Node]:
        return {
            (item.ref, p.number)
            for p in item.pins
            if (p.x, p.y) == (pin.x, pin.y) and self.net(item, p)
        }

    # Pieces

    def chain(self, item: Item) -> Drawing:
        """A two-pin part no anchor reached, drawn from its supply or outer end."""
        a, b = points(item)
        na, nb = self.net(item, a), self.net(item, b)
        mine = {(i.ref, p.number) for i in self.todo.values() for p in i.pins}

        def outer(net: str) -> bool:
            inside = sum(1 for n in mine if self.net_of.get(n) == net)
            return inside < self.size.get(net, 0)

        if not self.supply(na) and (self.supply(nb) or (outer(nb) and not outer(na))):
            a, b, na, nb = b, a, nb, na
        d = Drawing()
        if self.supply(na):
            self.symbol(d, na, (0, 0), (0, -1))
            start = self.reach(na)
            d.wire((0, 0), (start, 0), na)
            end = self.inline(d, _Leg(item, a, b, nb), start, 1)
            if self.power(nb):
                self.stop(d, nb, end + self.reach(nb), 1)
                d.wire((end, 0), (end + self.reach(nb), 0), nb)
            else:
                d.add(self.row(nb, 1, {(item.ref, b.number)}), end)
            return d
        if self.ground(na):
            na = nb
        self.label(d, na, (0, 0), (-1, 0))
        d.add(self.row(na, 1, set(), named=True))
        return d

    def bank(self) -> Drawing | None:
        """The parts that belong to no row: supply to ground, and lone pull-ups."""
        stands = []
        for item in self.items:
            if item.ref not in self.todo or not item.pins or not is_two_pin(item):
                continue
            a, b = points(item)
            na, nb = self.net(item, a), self.net(item, b)
            if self.ground(na) or self.supply(nb):
                a, b, na, nb = b, a, nb, na
            alone = item.ref in self.banked or len(self.legs(nb)) == 1
            if self.supply(na) and (
                self.ground(nb) or (not self.power(nb) and alone and not self.child(nb))
            ):
                stands.append((na, nb, _Leg(item, a, b, nb)))
        if not stands:
            return None
        self.banked -= {s[2].item.ref for s in stands}
        stands.sort(key=lambda s: (s[0], not self.ground(s[1])))
        out = Drawing()
        for k in range(0, len(stands), BANK_ROW):
            d = Drawing()
            x, tops, bottoms = 0, [], []
            for top, bottom, leg in stands[k : k + BANK_ROW]:
                left, right = self.stand_width(leg.item)
                new = not tops or tops[-1][0] != top
                half = (max(text_width(top), text_width(bottom)) + 1) // 2 if new else 1
                if new and tops:
                    x += 2
                x += max(left, half)
                end = self.upright(d, leg, x, 0, 1)
                for runs, net, at in ((tops, top, (x, 0)), (bottoms, bottom, end)):
                    if runs and runs[-1][0] == net and not (runs is bottoms and new):
                        runs[-1][1].append(at)
                    else:
                        runs.append((net, [at]))
                x += max(right, half if new else 1) + 1
            for net, ends in tops:
                self.rail(d, net, ends, -1)
            for net, ends in bottoms:
                self.rail(d, net, ends, 1)
            out.add(d, 0, out.bounds()[3] + GAP - d.bounds()[1] if out.boxes else 0)
        return out

    def pieces(self) -> list[Drawing]:
        """Every part, each piece started by the first one not yet drawn.

        A two-pin part on a supply or ground waits: a later anchor may take it.
        """
        out = []
        for item in self.items:
            if item.ref not in self.todo:
                continue
            if not item.pins:
                d = Drawing()
                box = body(item)
                width = max(text_width(item.ref), text_width(item.value))
                d.syms.append((item, 0, 0, UPRIGHT, (box[2] + 0.5, 0.0, "side")))
                d.boxes.append((box[0], box[1] - 1, box[2] + 1 + width, box[3] + 1))
                del self.todo[item.ref]
                out.append(d)
            elif not is_two_pin(item):
                out.append(self.cell(item))
            elif not any(self.power(self.net(item, p)) for p in item.pins):
                out.append(self.chain(item))
        bank = self.bank()
        for item in self.items:
            if item.ref in self.todo:
                self.banked.discard(item.ref)
                out.append(self.chain(item))
        if bank:
            out.append(bank)
        return out


def draw_group(
    group: Group,
    items: dict[str, Item],
    net_of: dict[Node, str],
    size: dict[str, int],
) -> Drawing:
    """The group's pieces in rows, inside a titled frame at (0, 0)."""
    members = [items[r] for r in group.refs]
    return _frame(group.title, _Drawer(members, net_of, size).pieces(), group.width)


def _frame(title: str, pieces: list[Drawing], width: int) -> Drawing:
    d = Drawing()
    x, y, height = 0, 0, 0
    for piece in pieces:
        b = piece.bounds()
        if x and x + b[2] - b[0] > width:
            x, y, height = 0, y + height + GAP, 0
        d.add(piece, x - b[0], y - b[1])
        x += b[2] - b[0] + GAP
        height = max(height, b[3] - b[1])
    b = d.bounds()
    out = Drawing()
    out.add(d, PAD, PAD + TITLE)
    right = max(b[2] + 2 * PAD, 2 * PAD + 2 * text_width(title))
    frame = (0, 0, right, b[3] + 2 * PAD + TITLE)
    out.frames.append(frame)
    out.texts.append((title, PAD - 1, PAD, "left", 2.54))
    out.boxes = [frame]
    return out


def flag_group(flags: list[tuple[Item, str]], size: dict[str, int]) -> Drawing:
    """Each PWR_FLAG beside the net it vouches for."""
    pieces = []
    for item, net in flags:
        d = Drawing()
        d.syms.append((item, 0, 0, UPRIGHT, (0.0, -3.0, "flag")))
        half = (text_width(item.value) + 1) // 2
        d.boxes.append((-half, -4, half, 0))
        drawer = _Drawer([], {}, size)
        if drawer.power(net):
            at = (0, 1) if is_ground(net) else (half + text_width(net), 0)
            d.wire((0, 0), at, net)
            drawer.stop(d, net, at[0], 1) if at[0] else drawer.symbol(
                d, net, at, (0, 1)
            )
        else:
            d.wire((0, 0), (1, 0), net)
            drawer.label(d, net, (1, 0), (1, 0))
        pieces.append(d)
    return _frame(FLAGS, pieces, WIDTH)


# --- The sheet ----------------------------------------------------------------


def pack(
    frames: list[Drawing], width: int, height: int, corner: tuple[int, int]
) -> list[Point] | None:
    """Each frame's place in a width x height area, in order; None if they do not fit.

    A frame goes to the highest free spot, leftmost on a tie. The lower right
    `corner` (width, height) is the title block's.
    """
    placed: list[Box] = [(width - corner[0], height - corner[1], width, height)]
    out = []
    for frame in frames:
        _, _, w, h = frame.boxes[0]
        xs = sorted({0} | {b[2] + 2 for b in placed})
        ys = sorted({0} | {b[3] + 2 for b in placed})
        spot = next(
            (
                (x, y)
                for y in ys
                for x in xs
                if x + w <= width
                and y + h <= height
                and not any(
                    overlap((x - 1, y - 1, x + w + 1, y + h + 1), b) for b in placed
                )
            ),
            None,
        )
        if spot is None:
            return None
        placed.append((spot[0], spot[1], spot[0] + w, spot[1] + h))
        out.append(spot)
    return out


# --- The drawing read back ------------------------------------------------------


def check_nets(
    d: Drawing, net_of: dict[Node, str], pin_at: Callable[[Item, int, int, Orient], Any]
) -> None:
    """Raises unless the drawing connects what the netlist does, and nothing else.

    Everything that ends at one point is joined, as KiCad joins it; a wire that
    only passes over a point joins nothing there, so passing over another net's
    end is an error too.
    """
    group: dict[Point, Point] = {}

    def find(p: Point) -> Point:
        group.setdefault(p, p)
        while group[p] != p:
            group[p] = group[group[p]]
            p = group[p]
        return p

    for a, b, _ in d.wires:
        if a[0] != b[0] and a[1] != b[1]:
            raise KicadError(f"schematic layout: slanted wire {a}-{b}")
        group[find(a)] = find(b)
    names: dict[Point, set[str]] = {}
    for net, p, _ in [*d.labels, *d.powers]:
        names.setdefault(find(p), set()).add(net)
    ends = {p for a, b, _ in d.wires for p in (a, b)}
    for item, x, y, orient, _ in d.syms:
        for pin, at in pin_at(item, x, y, orient):
            ends.add(at)
            want = net_of.get((item.ref, pin.number), "")
            got = names.get(find(at), set())
            if got != ({want} if want else set()):
                raise KicadError(
                    f"schematic layout: {item.ref}.{pin.number} is drawn on "
                    f"{sorted(got) or 'no net'}, not {want or 'no net'!r}"
                )
    by_x: dict[int, list[Point]] = {}
    by_y: dict[int, list[Point]] = {}
    for p in ends:
        by_x.setdefault(p[0], []).append(p)
        by_y.setdefault(p[1], []).append(p)
    for a, b, net in d.wires:
        line = by_x[a[0]] if a[0] == b[0] else by_y[a[1]]
        lo, hi = min(a, b), max(a, b)
        for p in line:
            if lo < p < hi:
                raise KicadError(
                    f"schematic layout: a {net} wire passes over the end at {p}"
                )


def junctions(d: Drawing, pin_points: Iterable[Point]) -> list[Point]:
    """Points where three or more wire ends or pins meet."""
    count: dict[Point, int] = {}
    for a, b, _ in d.wires:
        for p in (a, b):
            count[p] = count.get(p, 0) + 1
    for p in pin_points:
        count[p] = count.get(p, 0) + 1
    wired = {p for a, b, _ in d.wires for p in (a, b)}
    return sorted(p for p, n in count.items() if n > 2 and p in wired)
