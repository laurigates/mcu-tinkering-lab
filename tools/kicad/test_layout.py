"""Tests for the schematic layout (`kicad.layout`).

The drawing is judged by what a reader sees and KiCad reads: it joins exactly
the netlist's pins, no two inked things lie on one another, no wire runs
through a part or a name, and no two nets' wires cross. The last three hold on
every committed carrier, not only on small examples.

    python3 -m unittest discover -s tools/kicad -t tools
"""

from __future__ import annotations

import dataclasses
import functools
import unittest

from kicad import layout, netlist, paths, schematic, symbols, testfixture
from kicad.errors import KicadError
from kicad.layout import Drawing, Group, Item

ROOT, PROJECT = testfixture.shared()


def item(ref: str, lib_id: str = "Device:R", value: str = "1k", key: str = "") -> Item:
    block = symbols.load(lib_id)
    return Item(
        ref=ref,
        lib_id=lib_id,
        value=value,
        footprint="",
        fields=(),
        block=block,
        pins=tuple(symbols.pins(block)),
        extent=symbols.extent(block),
        uid=f"sym/{ref}",
        pin_key=ref,
        part_key=key or ref.lower(),
    )


def drawn(items: list[Item], nets: dict[str, str], groups=None) -> Drawing:
    """The items on one sheet; `nets` is net -> "R1.1 R2.2"."""
    net_of = {
        tuple(node.split(".")): net
        for net, nodes in nets.items()
        for node in nodes.split()
    }
    size = {net: len(nodes.split()) for net, nodes in nets.items()}
    out = Drawing()
    y = 0
    for group in groups or [Group("All", tuple(i.ref for i in items))]:
        part = layout.draw_group(group, {i.ref: i for i in items}, net_of, size)
        out.add(part, 0, y)
        y += part.boxes[0][3] + 2
    layout.check_nets(out, net_of, schematic.pins_at)
    return out


def orient_of(d: Drawing, ref: str) -> layout.Orient:
    return next(s[3] for s in d.syms if s[0].ref == ref)


def ink(d: Drawing) -> list[tuple[str, tuple[float, float, float, float]]]:
    """What is printed besides wires: bodies, names, labels, power symbols (units)."""
    out = []
    for i, x, y, orient, (tx, ty, how) in d.syms:
        e = [v / layout.UNIT for v in i.extent]
        a, b = layout.turn(e[0], e[1], orient), layout.turn(e[2], e[3], orient)
        x0, x1 = sorted((a[0], b[0]))
        y0, y1 = sorted((a[1], b[1]))
        # The extent includes the pins; the body starts where they end.
        for p in i.pins:
            dx, dy = layout.pin_direction(p, orient)
            px, py = layout.pin_offset(p, orient)
            grow = p.length / layout.UNIT
            if dx:
                x0, x1 = (
                    (max(x0, px + grow), x1) if dx < 0 else (x0, min(x1, px - grow))
                )
            else:
                y0, y1 = (
                    (max(y0, py + grow), y1) if dy < 0 else (y0, min(y1, py - grow))
                )
        if x0 < x1 and y0 < y1:
            out.append((f"{i.ref} body", (x + x0, y + y0, x + x1, y + y1)))
        if how == "flag":
            continue
        gaps = {"side": (-0.75, 0.75), "above": (-1.5, 0), "along": (-2, 2)}
        for s, dy in zip((i.ref, i.value), gaps.get(how, (-2.75, 2.75)), strict=True):
            w = len(s) * 0.8
            left = tx - w / 2 if how.startswith("along") else tx
            out.append(
                (f"{i.ref} {s!r}", (left, ty + dy - 0.4, left + w, ty + dy + 0.4))
            )
    for net, (x, y), angle in d.labels:
        n = len(net) * 0.8 + 0.8
        out.append(
            (
                f"label {net}",
                {
                    0: (x + 0.1, y - 0.7, x + n, y + 0.7),
                    180: (x - n, y - 0.7, x - 0.1, y + 0.7),
                    90: (x - 0.7, y - n, x + 0.7, y - 0.1),
                    270: (x - 0.7, y + 0.1, x + 0.7, y + n),
                }[angle],
            )
        )
    for net, (x, y), (dx, dy) in d.powers:
        half = len(net) * 0.4
        if dy:
            a, b = y + 2.6 * dy, y + 3.4 * dy
            out.append((f"power {net}", (x - half, min(a, b), x + half, max(a, b))))
        else:
            a, b = x + 0.2 * dx, x + (2.5 + 2 * half) * dx
            out.append((f"power {net}", (min(a, b), y - 0.5, max(a, b), y + 0.5)))
    for s, x, y, justify, size in d.texts:
        w = len(s) * 0.8 * size / 1.27
        left = x if justify == "left" else x - w
        out.append((f"text {s!r}", (left, y - 0.4, left + w, y + 0.4)))
    return out


def collisions(d: Drawing) -> list[str]:
    things = ink(d)
    out = [
        f"{a[0]} on {b[0]}"
        for k, a in enumerate(things)
        for b in things[k + 1 :]
        if layout.overlap(a[1], b[1])
    ]
    for (ax, ay), (bx, by), net in d.wires:
        line = (min(ax, bx), min(ay, by), max(ax, bx), max(ay, by))
        out += [
            f"{net} wire through {name}"
            for name, b in things
            if layout.overlap(line, b)
        ]
    return out


def crossings(d: Drawing) -> list[str]:
    flat = [(a, b, n) for a, b, n in d.wires if a[1] == b[1]]
    tall = [(a, b, n) for a, b, n in d.wires if a[0] == b[0]]
    return [
        f"{n} x {m}"
        for a, b, n in flat
        for c, e, m in tall
        if n != m
        and min(a[0], b[0]) <= c[0] <= max(a[0], b[0])
        and min(c[1], e[1]) <= a[1] <= max(c[1], e[1])
    ]


@functools.cache
def carriers() -> dict[str, Drawing]:
    """Every committed carrier's sheet, and the frozen balancebot with no groups."""
    out = {"frozen": schematic.compose(netlist.build(PROJECT, ROOT), "frozen", "A3")[0]}
    for project in paths.tracked_projects():
        cfg = paths.load_board_config(project)
        out[cfg.name] = schematic.compose(
            netlist.build(project),
            cfg.name,
            cfg.paper,
            groups=cfg.data.get("schematic"),
        )[0]
    return out


class CarrierTests(unittest.TestCase):
    def test_nothing_lies_on_anything_else(self):
        for name, sheet in carriers().items():
            with self.subTest(name):
                self.assertEqual(collisions(sheet), [])

    def test_no_two_nets_cross(self):
        for name, sheet in carriers().items():
            with self.subTest(name):
                self.assertEqual(crossings(sheet), [])

    def test_every_part_has_a_group(self):
        for project in paths.tracked_projects():
            cfg = paths.load_board_config(project)
            with self.subTest(cfg.name):
                self.assertIn("schematic", cfg.data)
                titles = [t[0] for t in carriers()[cfg.name].texts if t[4] > 2]
                self.assertNotIn(layout.OTHER, titles)

    def test_the_helpers_see_a_fault(self):
        d = Drawing()
        r = item("R1")
        d.syms.append((r, 0, 0, layout.UPRIGHT, (1.5, 0.0, "side")))
        d.wires += [((-5, 0), (5, 0), "A"), ((3, -4), (3, 4), "B")]
        self.assertTrue(any("through R1 body" in c for c in collisions(d)))
        self.assertEqual(crossings(d), ["A x B"])


class RowTests(unittest.TestCase):
    def test_a_divider_reads_from_supply_to_ground(self):
        d = drawn(
            [item("R1"), item("R2"), item("C1", "Device:C")],
            {"+5V": "R1.1", "MID": "R1.2 R2.1 C1.1", "GND": "R2.2 C1.2"},
        )
        self.assertEqual(orient_of(d, "R1")[0] % 180, 90)  # in line with the row
        self.assertEqual(orient_of(d, "R2")[0] % 180, 0)  # hanging from it
        self.assertEqual([n for n, *_ in d.labels], ["MID"])
        # R2 and C1 share one ground symbol.
        self.assertEqual(sorted(n for n, *_ in d.powers), ["+5V", "GND"])

    def test_a_row_runs_into_a_transistor_and_on(self):
        parts = [
            item("R1"),
            item("Q1", "Transistor_BJT:Q_NPN_CBE"),
            item("J1", "Connector_Generic:Conn_01x02"),
        ]
        d = drawn(
            parts,
            {
                "IN": "R1.1 X.1",
                "BASE": "R1.2 Q1.2",
                "GND": "Q1.3",
                "OUT": "Q1.1 J1.2",
                "+5V": "J1.1",
            },
        )
        x = {s[0].ref: s[1] for s in d.syms}
        self.assertLess(x["R1"], x["Q1"])
        self.assertLess(x["Q1"], x["J1"])
        self.assertEqual(sorted(n for n, *_ in d.labels), ["BASE", "IN", "OUT"])

    def test_a_pass_fet_lies_in_the_row(self):
        d = drawn(
            [
                item("J1", "Connector_Generic:Conn_01x02"),
                item("Q1", "Transistor_FET:ZXMP4A16G"),
            ],
            {
                "PACK": "J1.1 Q1.2",
                "GND": "J1.2",
                "GATE": "Q1.1 X.1",
                "VBAT": "Q1.3 X.2 X.3",
            },
        )
        self.assertEqual(orient_of(d, "J1"), (0, True))  # pins to the right
        self.assertEqual(orient_of(d, "Q1")[0], 90)

    def test_many_pull_ups_become_a_bank(self):
        n = layout.MAX_ROWS + 1
        conn = item("J1", "Connector_Generic:Conn_01x07")
        nets = {f"S{k}": f"J1.{k} R{k}.2" for k in range(1, n + 1)}
        nets["+3V3"] = " ".join(f"R{k}.1" for k in range(1, n + 1))
        d = drawn([conn, *(item(f"R{k}") for k in range(1, n + 1))], nets)
        self.assertEqual(len({s[2] for s in d.syms if s[0].ref != "J1"}), 1)
        self.assertEqual(len(d.powers), 1)
        self.assertEqual(len(d.labels), 2 * n)

    def test_two_pin_supply_is_a_link_not_a_symbol(self):
        self.assertFalse(layout.is_supply("BAT_5V", 2))
        self.assertTrue(layout.is_supply("BAT_5V", 3))
        self.assertTrue(layout.is_supply("+3V3", 1))
        self.assertFalse(layout.is_supply("CHG_BATTERY", 9))
        self.assertTrue(layout.is_ground("HEAD_GND"))


class CheckTests(unittest.TestCase):
    """`check_nets` stops each way a drawing can disagree with the netlist."""

    def setUp(self):
        self.items = [item("R1"), item("R2")]
        self.net_of = {
            ("R1", "1"): "A",
            ("R1", "2"): "B",
            ("R2", "1"): "B",
            ("R2", "2"): "C",
        }
        self.d = drawn(self.items, {"A": "R1.1", "B": "R1.2 R2.1", "C": "R2.2"})

    def check(self):
        layout.check_nets(self.d, self.net_of, schematic.pins_at)

    def test_missing_wire(self):
        self.d.wires = [w for w in self.d.wires if w[2] != "B"]
        with self.assertRaisesRegex(KicadError, "is drawn on"):
            self.check()

    def test_short(self):
        a = next(p for n, p, _ in self.d.labels if n == "A")
        c = next(p for n, p, _ in self.d.labels if n == "C")
        self.d.wires += [
            (a, (a[0], c[1] - 9), "A"),
            ((a[0], c[1] - 9), (c[0], c[1] - 9), "A"),
        ]
        self.d.wires.append(((c[0], c[1] - 9), c, "A"))
        with self.assertRaisesRegex(KicadError, "is drawn on"):
            self.check()

    def test_wire_over_an_end(self):
        x, y = next(p for n, p, _ in self.d.labels if n == "A")
        self.d.wires.append(((x, y - 3), (x, y + 3), "Z"))
        with self.assertRaisesRegex(KicadError, "passes over"):
            self.check()

    def test_wrong_label(self):
        self.d.labels = [("X" if n == "A" else n, p, a) for n, p, a in self.d.labels]
        with self.assertRaisesRegex(KicadError, r"R1\.1 is drawn on \['X'\], not 'A'"):
            self.check()


class GroupTests(unittest.TestCase):
    def setUp(self):
        self.items = [
            item("R1", key="buck_fb"),
            item("R2", key="lone"),
            item("U1", "Regulator_Linear:AP1117-15", key="buck_ic"),
            dataclasses.replace(item("H1", "Mechanical:MountingHole"), part_key="hole"),
        ]

    def groups(self, *entries: dict) -> list[Group]:
        return layout.groups_from({"groups": list(entries)}, self.items, "board.toml")

    def test_block_expands_ics_first_and_the_rest_is_kept(self):
        got = self.groups({"title": "Buck", "parts": ["buck"], "width": 127.0})
        self.assertEqual(
            got,
            [
                Group("Buck", ("U1", "R1"), 100),
                Group(layout.OTHER, ("R2",)),
                Group(layout.MECHANICAL, ("H1",)),
            ],
        )

    def test_a_reference_listed_by_itself_leaves_its_block(self):
        got = self.groups(
            {"title": "A", "parts": ["buck"]}, {"title": "B", "parts": ["R2"]}
        )
        self.assertEqual([g.title for g in got], ["A", "B", layout.MECHANICAL])
        got = self.groups({"title": "A", "parts": ["R1", "buck"]})
        self.assertEqual(got[0].refs, ("R1", "U1"))

    def test_errors_name_the_group(self):
        for entry, why in (
            ({"title": "A", "parts": ["R9"]}, "'R9' is neither"),
            ({"title": "A", "parts": ["R1", "R1"]}, "already in 'A'"),
            ({"title": "A", "parts": []}, "parts must list"),
            ({"title": "A", "parts": ["R1"], "widht": 3}, "unknown key"),
            ({"title": "A", "parts": ["R1"], "width": 0}, "width must be"),
            ({"parts": ["R1"]}, "needs a title"),
        ):
            with self.subTest(why), self.assertRaisesRegex(KicadError, why):
                self.groups(entry)
        with self.assertRaisesRegex(KicadError, "expected"):
            layout.groups_from({"group": []}, self.items, "board.toml")


class PackTests(unittest.TestCase):
    def frame(self, w: int, h: int) -> Drawing:
        return Drawing(boxes=[(0, 0, w, h)])

    def test_fills_rows_and_avoids_the_title_block(self):
        frames = [self.frame(40, 20), self.frame(40, 20), self.frame(40, 20)]
        self.assertEqual(
            layout.pack(frames, 100, 60, (50, 20)), [(0, 0), (42, 0), (0, 22)]
        )
        self.assertIsNone(layout.pack([*frames, self.frame(60, 30)], 100, 60, (50, 20)))


if __name__ == "__main__":
    unittest.main()
