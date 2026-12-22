"""Tests for the schematic writer (ADR-027).

The connection checks parse the written text back and join what touches, as
KiCad does; `kicad.test_layout` holds the drawing's own rules. They share the
writer's pin transform, so a sign error there would pass them; the check stamp
(`kicad.stamp`) is what catches that, because KiCad itself must read the
committed schematic and produce the join's netlist.

The writer is exercised on the frozen balancebot inputs (`kicad.testfixture`).
The live project is read only by `LiveProjectTests`, whose checks hold after
any balancebot edit once `just balancebot::carrier-schematic` has run: the
committed files equal the writer's output (as `kicad.schematic --check`), and
no point of its sheet joins two nets.

    python3 -m unittest discover -s tools/kicad -t tools
"""

from __future__ import annotations

import contextlib
import dataclasses
import io
import json
import re
import tempfile
import unittest
import uuid
from pathlib import Path

from kicad import layout, netlist, paths, schematic, sexpr, symbols, testfixture
from kicad.errors import KicadError
from kicad.paths import REPO_ROOT

ROOT, PROJECT = testfixture.shared()
LIVE = REPO_ROOT / testfixture.PROJECT_REL
KEY = "packages/robotics/balancebot/hardware/carrier"
_XY = r"(-?[\d.]+) (-?[\d.]+)"


def parse(text: str) -> dict:
    """Wires, labels, no-connects and symbols of a written schematic."""
    wires = [
        ((float(a), float(b)), (float(c), float(d)))
        for a, b, c, d in re.findall(rf"\(pts\n\t\t\t\(xy {_XY}\) \(xy {_XY}\)", text)
    ]
    labels = [
        (sexpr.unquote(n), (float(x), float(y)), int(a))
        for n, x, y, a in re.findall(
            rf'^\t\(global_label "((?:[^"\\]|\\.)*)"\n\t\t\(shape passive\)\n'
            rf"\t\t\(at {_XY} (\d+)\)",
            text,
            re.M,
        )
    ]
    ncs = [
        (float(x), float(y))
        for x, y in re.findall(rf"^\t\(no_connect\n\t\t\(at {_XY}\)", text, re.M)
    ]
    syms = []
    for _, block in sexpr.top_level_blocks(text, "\t"):
        if sexpr.head(block)[0] != "symbol":
            continue
        lib_id = sexpr.head(sexpr.child(block, "lib_id"))[1]
        at = [float(v) for v in sexpr.atoms(sexpr.child(block, "at"))[:2]]
        ref = re.search(r'\(property "Reference" "([^"]*)"', block).group(1)
        angle = int(sexpr.atoms(sexpr.child(block, "at"))[2])
        orient = (angle, sexpr.child(block, "mirror") is not None)
        syms.append((ref, lib_id, (at[0], at[1]), block, orient))
    return {"wires": wires, "labels": labels, "ncs": ncs, "symbols": syms}


def read_nets(sheet: dict) -> tuple[dict[str, set], set]:
    """The nets the sheet draws, name -> pins, and the pins on none.

    Points join through wires; a label or a power symbol's value names what it
    touches. A joined set of pins with no name or two raises.
    """
    group: dict = {}

    def find(p):
        group.setdefault(p, p)
        while group[p] != p:
            p = group[p]
        return p

    for a, b in sheet["wires"]:
        group[find(a)] = find(b)
    names: dict = {}
    for name, at, _ in sheet["labels"]:
        names.setdefault(find(at), set()).add(name)
    pins = []
    for ref, lib_id, at, block, orient in sheet["symbols"]:
        for p in symbols.pins(symbols.load(lib_id)):
            dx, dy = layout.turn(p.x, p.y, orient)
            point = (round(at[0] + dx, 4), round(at[1] + dy, 4))
            if ref.startswith(schematic.POWER_PREFIX):
                value = re.search(r'\(property "Value" "([^"]*)"', block).group(1)
                names.setdefault(find(point), set()).add(value)
            elif not ref.startswith("#"):
                pins.append(((ref, p.number), point))
    nets: dict[str, set] = {}
    open_pins = set()
    for node, point in pins:
        got = names.get(find(point), set())
        if point in sheet["ncs"] and not got:
            open_pins.add(node)
            continue
        if len(got) != 1:
            raise AssertionError(f"{node} is on {sorted(got) or 'no net'}")
        nets.setdefault(next(iter(got)), set()).add(node)
    return nets, open_pins


def want_nets(nl: netlist.Netlist) -> tuple[dict[str, set], set]:
    return {n: set(nodes) for n, nodes in nl.nets.items()}, set(nl.no_connect)


class LiveProjectTests(unittest.TestCase):
    """Invariants of the live balancebot carrier that a regenerated schematic keeps."""

    def test_committed_schematic_is_current(self):
        files = schematic.outputs(LIVE)
        for path, text in files.items():
            with self.subTest(path=path.name):
                self.assertEqual(
                    path.read_text(encoding="utf-8"),
                    text,
                    "run `just balancebot::carrier-schematic`",
                )

    def test_every_carrier_draws_its_netlist(self):
        for project in paths.tracked_projects():
            cfg = paths.load_board_config(project)
            sch = paths.kicad_project_dir(project) / f"{cfg.name}.kicad_sch"
            with self.subTest(cfg.name):
                drawn = read_nets(parse(sch.read_text(encoding="utf-8")))
                self.assertEqual(drawn, want_nets(netlist.build(project)))


class BalancebotTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.nl = netlist.build(PROJECT, ROOT)
        cls.text = schematic.render(cls.nl, "balancebot-carrier", KEY)
        cls.sheet = parse(cls.text)

    def test_deterministic(self):
        self.assertEqual(
            schematic.render(self.nl, "balancebot-carrier", KEY), self.text
        )

    def test_counts(self):
        syms = [
            s for s in self.sheet["symbols"] if s[1] not in schematic.POWER.values()
        ]
        flags = [s[0] for s in syms if s[1] == schematic.FLAG]
        self.assertEqual(flags, ["#FLG01", "#FLG02", "#FLG03"])
        self.assertEqual(len(syms), 19 + len(flags))
        self.assertEqual(len(self.sheet["ncs"]), 6)

    def test_power_flags_on_the_undriven_supplies(self):
        for net in ("+3V3", "GND", "VBAT"):
            uid = str(uuid.uuid5(schematic.namespace(KEY), f"flag/{net}"))
            self.assertIn(f'(uuid "{uid}")', self.text)

    def test_the_drawing_is_the_netlist(self):
        self.assertEqual(read_nets(self.sheet), want_nets(self.nl))

    def test_a_dropped_wire_is_seen(self):
        for k in range(len(self.sheet["wires"])):
            wires = self.sheet["wires"][:k] + self.sheet["wires"][k + 1 :]
            try:
                got = read_nets({**self.sheet, "wires": wires})
            except AssertionError:
                return
            self.assertEqual(got, want_nets(self.nl))  # only a flag's wire
        self.fail("no wire mattered")

    def test_labels_name_the_netlist_nets(self):
        names = {name for name, _, _ in self.sheet["labels"]}
        powers = {n for n in self.nl.nets if n not in names}
        self.assertEqual(names - set(self.nl.nets), set())
        self.assertEqual(powers, {"+3V3", "GND", "VBAT"})

    def test_pin_names_are_written_beside_a_socket(self):
        j3 = next(c for c in self.nl.comps if c.ref == "J3")
        self.assertIn(("4", "SDA"), j3.pin_names)
        self.assertIn('\t(text "SDA"', self.text)

    def test_uuids_unique_and_golden(self):
        uids = re.findall(r'\(uuid "([0-9a-f-]+)"\)', self.text)
        self.assertEqual(len(uids), len(set(uids)))
        ns = schematic.namespace(KEY)
        self.assertEqual(str(ns), "d5cf8564-8090-54d5-9600-a71cba86fc98")
        self.assertEqual(
            str(uuid.uuid5(ns, "sym/U1")), "5c733e52-0b61-5793-9755-4792b125be5a"
        )
        self.assertEqual(schematic.project_key(LIVE), KEY)
        self.assertEqual(schematic.project_key(PROJECT, ROOT), KEY)

    def test_instance_flags_follow_the_library(self):
        h1 = next(s for s in self.sheet["symbols"] if s[0] == "H1")[3]
        self.assertIn("\t\t(in_bom no)\n\t\t(on_board yes)\n\t\t(in_pos_files yes)", h1)
        r1 = next(s for s in self.sheet["symbols"] if s[0] == "R1")[3]
        self.assertIn('(property "LCSC" "C17414"', r1)

    def test_lib_symbols_embed_each_used_symbol_once(self):
        lib = sexpr.child(self.text, "lib_symbols")
        names = [sexpr.head(c)[1] for c in sexpr.children(lib)]
        self.assertEqual(
            names,
            sorted(
                {c.lib_id for c in self.nl.comps}
                | {schematic.FLAG, *schematic.POWER.values()}
            ),
        )

    def test_quotes_are_escaped(self):
        comps = list(self.nl.comps)
        comps[0] = dataclasses.replace(comps[0], value='4"7 (x)')
        nl = dataclasses.replace(self.nl, comps=tuple(comps))
        text = schematic.render(nl, 'demo "q"', KEY)
        sheet = parse(text)
        self.assertEqual(len(sheet["symbols"]), len(self.sheet["symbols"]))
        block = next(s for s in sheet["symbols"] if s[0] == comps[0].ref)[3]
        values = [
            sexpr.unquote(m)
            for m in re.findall(r'\(property "Value" "((?:[^"\\]|\\.)*)"', block)
        ]
        self.assertEqual(values, ['4"7 (x)'])
        self.assertIn('(title "demo \\"q\\"")', text)
        self.assertEqual(len(sexpr.spans(text)), 1)

    def test_numbers(self):
        self.assertEqual(schematic.fmt(-0.00001), "0")
        self.assertEqual(schematic.fmt(25.4), "25.4")
        self.assertEqual(schematic.fmt(3.0), "3")

    def test_overflow_moves_to_a_larger_paper(self):
        # 180 mm tall frames, 90 mm wide: two beside the title block fill an A4.
        frames = [layout.Drawing(boxes=[(0, 0, 71, 140)]) for _ in range(3)]
        for count, paper in ((1, "A4"), (3, "A3")):
            got = schematic._sheet(frames[:count], "A4", "demo")[1]
            self.assertEqual(got, paper)
        with self.assertRaisesRegex(KicadError, "3 groups do not fit on A1"):
            schematic._sheet(
                [layout.Drawing(boxes=[(0, 0, 600, 300)])] * 3, "A4", "demo"
            )
        with self.assertRaisesRegex(KicadError, "paper 'B5'"):
            schematic.render(self.nl, "x", KEY, paper="B5")

    def test_stacked_pins_on_different_nets_raise(self):
        pin = symbols.pins(symbols.load("Device:R"))[0]
        twin = dataclasses.replace(pin, number="9")
        item = layout.Item(
            "R9",
            "Device:R",
            "1k",
            "",
            (),
            "",
            (pin, twin),
            (0, 0, 0, 0),
            "sym/R9",
            "R9",
        )
        with self.assertRaisesRegex(KicadError, "stacked"):
            schematic._check_stacked(item, {("R9", pin.number): "A", ("R9", "9"): "B"})
        schematic._check_stacked(item, {("R9", pin.number): "A", ("R9", "9"): "A"})


class CliTests(unittest.TestCase):
    """`--check` on a temp copy of the frozen inputs, written once by the writer."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.project = testfixture.materialise(self.root)
        self.kicad_dir = paths.carrier_dir(self.project) / "balancebot-carrier"
        code, out = self.run_main()
        self.assertEqual(code, 0, out)

    def run_main(self, *argv: str) -> tuple[int, str]:
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            code = schematic.main([*argv, str(self.project)], repo_root=self.root)
        return code, out.getvalue()

    def edit(self, path: Path, old: str, new: str) -> None:
        text = path.read_text(encoding="utf-8")
        self.assertIn(old, text)
        path.write_text(text.replace(old, new, 1), encoding="utf-8")

    def test_unedited_copy_is_current(self):
        code, out = self.run_main("--check")
        self.assertEqual(code, 0, out)
        self.assertIn("up to date", out)

    def test_edited_label_is_stale(self):
        self.edit(
            self.kicad_dir / "balancebot-carrier.kicad_sch",
            '(global_label "STEP_L"',
            '(global_label "DIR_L"',
        )
        code, out = self.run_main("--check")
        self.assertEqual(code, 1)
        self.assertIn("balancebot-carrier.kicad_sch", out)
        self.assertIn("carrier-schematic", out)

    def test_stale_hint_names_the_just_module(self):
        # The hint's module comes from the root justfile, not the directory (#766).
        (self.root / "justfile").write_text(
            "mod robocar 'packages/robotics/balancebot'\n"
        )
        self.edit(
            self.kicad_dir / "balancebot-carrier.kicad_sch",
            '(global_label "STEP_L"',
            '(global_label "DIR_L"',
        )
        code, out = self.run_main("--check")
        self.assertEqual(code, 1)
        self.assertIn("run `just robocar::carrier-schematic`", out)

    def test_edited_lib_table_is_stale(self):
        self.edit(
            self.kicad_dir / "fp-lib-table", "../../../../../../", "../../../../../"
        )
        code, out = self.run_main("--check")
        self.assertEqual(code, 1)
        self.assertIn("fp-lib-table", out)

    def test_moved_pin_is_stale_then_regenerates(self):
        self.edit(
            self.project / "src/pin_config.h",
            "#define PIN_DIR_LEFT 4 ",
            "#define PIN_DIR_LEFT 27 ",
        )
        self.assertEqual(self.run_main("--check")[0], 1)
        code, out = self.run_main()
        self.assertEqual(code, 0, out)
        self.assertIn("wrote", out)
        self.assertEqual(self.run_main("--check")[0], 0)
        self.assertEqual(self.run_main()[1].splitlines()[-1], "up to date")

    def test_gui_rewritten_top_level_sheets(self):
        pro = self.kicad_dir / "balancebot-carrier.kicad_pro"
        data = json.loads(pro.read_text(encoding="utf-8"))
        data["schematic"]["top_level_sheets"] = []
        pro.write_text(json.dumps(data), encoding="utf-8")
        code, out = self.run_main("--check")
        self.assertEqual(code, 1)
        self.assertIn("top_level_sheets[0].filename is None", out)
        pro.unlink()
        code, out = self.run_main("--check")
        self.assertEqual(code, 1)
        self.assertIn("kicad_pro: missing", out)


if __name__ == "__main__":
    unittest.main()
