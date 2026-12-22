"""Tests for the JLCPCB assembly files cut from kicad-cli's BOM and CPL.

The inputs are balancebot's own `kicad-cli sch export bom` / `pcb export pos`
rows (the connector and module rows trimmed), and the expected outputs are
what jlc_assembly.py wrote from them before it moved to tools/kicad: 6 BOM
lines and 7 placements, U1 dropped because it has no LCSC number. `FabTests`
runs `kicad.fab` with kicad-cli's exports replaced by the same rows.

    python3 -m unittest discover -s tools/kicad -t tools
"""

from __future__ import annotations

import contextlib
import csv
import dataclasses
import hashlib
import io
import json
import os
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from kicad import fab, jlc, lcsc, provenance, revision
from kicad.errors import KicadError

R0805 = "Resistor_SMD:R_0805_2012Metric_Pad1.20x1.40mm_HandSolder"
C0805 = "Capacitor_SMD:C_0805_2012Metric_Pad1.18x1.45mm_HandSolder"
BOM = f"""\
"Comment","Designator","Footprint","LCSC"
"DRV8825 left","A1","Module:Pololu_Breakout-16_15.2x20.3mm",""
"100uF 35V","C1,C2","Capacitor_SMD:CP_Elec_6.3x7.7","C2836437"
"100nF","C3","{C0805}","C49678"
"B5819W","D1","Diode_SMD:D_SOD-123","C8598"
"XT30 pack in","J1","Connector_AMASS:AMASS_XT30PW-M_1x02_P2.50mm_Horizontal",""
"10k","R1","{R0805}","C17414"
"100k","R2","{R0805}","C149504"
"27k","R3","{R0805}","C17593"
"XIAO RP2350","U1","Seeed_XIAO:XIAO-RP2350-Socket",""
"""
POS = """\
Ref,Val,Package,PosX,PosY,Rot,Side
"C1","100uF 35V","CP_Elec_6.3x7.7",109.750000,-144.000000,0.000000,top
"C2","100uF 35V","CP_Elec_6.3x7.7",177.750000,-114.000000,0.000000,top
"C3","100nF","C_0805_2012Metric_Pad1.18x1.45mm_HandSolder",161.500000,-114.500000,0.000000,top
"D1","B5819W","D_SOD-123",171.000000,-150.000000,0.000000,top
"R1","10k","R_0805_2012Metric_Pad1.20x1.40mm_HandSolder",131.500000,-131.000000,90.000000,top
"R2","100k","R_0805_2012Metric_Pad1.20x1.40mm_HandSolder",162.000000,-104.000000,0.000000,top
"R3","27k","R_0805_2012Metric_Pad1.20x1.40mm_HandSolder",162.000000,-109.000000,0.000000,top
"U1","XIAO RP2350","XIAO-RP2350-Socket",145.000000,-114.000000,90.000000,top
"""
BOM_JLC = "\r\n".join(
    [
        "Comment,Designator,Footprint,LCSC Part #",
        '100uF 35V,"C1,C2",Capacitor_SMD:CP_Elec_6.3x7.7,C2836437',
        f"100nF,C3,{C0805},C49678",
        "B5819W,D1,Diode_SMD:D_SOD-123,C8598",
        f"10k,R1,{R0805},C17414",
        f"100k,R2,{R0805},C149504",
        f"27k,R3,{R0805},C17593",
        "",
    ]
)
CPL_JLC = "\r\n".join(
    [
        "Designator,Mid X,Mid Y,Layer,Rotation",
        "C1,109.7500mm,-144.0000mm,Top,0",
        "C2,177.7500mm,-114.0000mm,Top,0",
        "C3,161.5000mm,-114.5000mm,Top,0",
        "D1,171.0000mm,-150.0000mm,Top,0",
        "R1,131.5000mm,-131.0000mm,Top,90",
        "R2,162.0000mm,-104.0000mm,Top,0",
        "R3,162.0000mm,-109.0000mm,Top,0",
        "",
    ]
)


TSSOP24 = "Package_SO:TSSOP-24_4.4x7.8mm_P0.65mm"
SOT223 = "Package_TO_SOT_SMD:SOT-223-3_TabPin2"
# A turned chip and a turned regulator beside BOM's parts, rows as kicad-cli
# writes them.
BOM_TURNED = (
    BOM
    + f'"TCA9548APWR","U5","{TSSOP24}","C130026"\n'
    + f'"AMS1117-3.3","U2","{SOT223}","C6186"\n'
)
POS_TURNED = (
    POS
    + '"U5","TCA9548APWR","TSSOP-24_4.4x7.8mm_P0.65mm",117.0,-114.0,90.000000,top\n'
    + '"U2","AMS1117-3.3","SOT-223-3_TabPin2",150.0,-167.0,270.000000,top\n'
)


def rotations_for(bom: str, **turns: int) -> dict[str, jlc.Rotation]:
    """An entry for every LCSC row in `bom`: 0 unless `turns` names it."""
    import csv

    rows = csv.DictReader(io.StringIO(bom))
    return {
        r["LCSC"]: jlc.Rotation(r["Footprint"], turns.get(r["LCSC"], 0))
        for r in rows
        if r["LCSC"]
    }


ROTATIONS = rotations_for(BOM)


class JlcTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)

    def write(self, bom: str = BOM, pos: str = POS) -> tuple[Path, Path]:
        b, p = self.dir / "bom.csv", self.dir / "pos.csv"
        b.write_text(bom)
        p.write_text(pos)
        return b, p

    def quiet(self, fn, *args):
        with contextlib.redirect_stdout(io.StringIO()) as out:
            result = fn(*args)
        return result, out.getvalue()

    def test_current_behaviour(self):
        b, p = self.write()
        counts, out = self.quiet(jlc.write, b, p, self.dir, ROTATIONS)
        self.assertEqual(counts, (6, 7))
        self.assertIn("wrote 6 BOM lines, 7 placements", out)
        self.assertEqual((self.dir / "bom-jlc.csv").read_bytes(), BOM_JLC.encode())
        self.assertEqual((self.dir / "cpl-jlc.csv").read_bytes(), CPL_JLC.encode())

    def test_rotation_offset_added(self):
        b, p = self.write(BOM_TURNED, POS_TURNED)
        turns = rotations_for(BOM_TURNED, C130026=270, C6186=180)
        counts, _ = self.quiet(jlc.write, b, p, self.dir, turns)
        self.assertEqual(counts, (8, 9))
        cpl = (self.dir / "cpl-jlc.csv").read_text().splitlines()
        # KiCad 90 + 270 wraps to 0; 270 + 180 wraps to 90; offset 0 unchanged
        self.assertIn("U5,117.0000mm,-114.0000mm,Top,0", cpl)
        self.assertIn("U2,150.0000mm,-167.0000mm,Top,90", cpl)
        self.assertIn("R1,131.5000mm,-131.0000mm,Top,90", cpl)

    def test_unchecked_lcsc_fails(self):
        b, p = self.write(BOM_TURNED, POS_TURNED)
        with self.assertRaisesRegex(
            KicadError, r"no checked JLCPCB rotation for C130026 \(U5\)"
        ):
            self.quiet(jlc.write, b, p, self.dir, ROTATIONS)
        self.assertFalse((self.dir / "cpl-jlc.csv").exists())

    def test_entry_marked_not_checked_fails(self):
        # An entry made where LCSC cannot be reached holds a guessed offset.
        b, p = self.write(BOM_TURNED, POS_TURNED)
        turns = rotations_for(BOM_TURNED, C130026=270, C6186=180)
        turns["C130026"] = dataclasses.replace(turns["C130026"], checked=False)
        with self.assertRaisesRegex(KicadError, r"C130026 \(U5\).*not checked"):
            self.quiet(jlc.write, b, p, self.dir, turns)
        self.assertFalse((self.dir / "cpl-jlc.csv").exists())

    def test_rotation_checked_for_another_footprint_fails(self):
        b, p = self.write(BOM_TURNED, POS_TURNED)
        turns = rotations_for(BOM_TURNED, C130026=270, C6186=180)
        turns["C6186"] = jlc.Rotation("Package_TO_SOT_SMD:SOT-223-3", 180)
        with self.assertRaisesRegex(KicadError, r"C6186 \(U2\).*SOT-223-3_TabPin2"):
            self.quiet(jlc.write, b, p, self.dir, turns)

    def test_cli(self):
        b, p = self.write()
        code, _ = self.quiet(jlc.main, [str(b), str(p), str(self.dir)])
        self.assertEqual(code, 0)
        self.assertEqual((self.dir / "cpl-jlc.csv").read_bytes(), CPL_JLC.encode())
        code, out = self.quiet(jlc.main, [str(b)])
        self.assertEqual((code, out.startswith("FAIL:")), (1, True))

    def test_no_lcsc_part(self):
        bom = "\n".join(
            line
            for line in BOM.splitlines()
            if line.endswith('""') or "Comment" in line
        )
        b, p = self.write(bom=bom + "\n")
        with self.assertRaisesRegex(KicadError, "has an LCSC number"):
            self.quiet(jlc.write, b, p, self.dir)

    def test_lcsc_part_without_placement(self):
        pos = "\n".join(line for line in POS.splitlines() if '"D1"' not in line)
        b, p = self.write(pos=pos + "\n")
        with self.assertRaisesRegex(KicadError, r"no SMD placement: \['D1'\]"):
            self.quiet(jlc.write, b, p, self.dir)
        code, out = self.quiet(jlc.main, [str(b), str(p), str(self.dir)])
        self.assertEqual(code, 1)
        self.assertIn("FAIL: LCSC parts with no SMD placement", out)

    def test_missing_column(self):
        b, p = self.write(bom=BOM.replace('"LCSC"', '"Part"', 1))
        code, out = self.quiet(jlc.main, [str(b), str(p), str(self.dir)])
        self.assertEqual(code, 1)
        self.assertIn("column 'LCSC' missing", out)


class RotationTableTests(unittest.TestCase):
    """docs/reference/jlcpcb-rotations.toml, the table fab reads."""

    def test_loads(self):
        table = jlc.load_rotations()
        self.assertEqual(table["C130026"].rotation, 270)
        self.assertEqual(table["C6186"].footprint, SOT223)
        self.assertIsNone(table["C130026"].pads)

    def test_pads_loads_as_a_tuple(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "r.toml"
            path.write_text(
                '[C1]\nfootprint = "A:B"\nrotation = 270\npads = ["1", "4"]\n'
            )
            self.assertEqual(jlc.load_rotations(path)["C1"].pads, ("1", "4"))

    def test_not_checked_is_read(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "r.toml"
            entry = 'footprint = "A:B"\nrotation = 0\nchecked = '
            path.write_text(f'[C1]\n{entry}"not checked"\n[C2]\n{entry}"2026-10-19"\n')
            table = jlc.load_rotations(path)
        self.assertFalse(table["C1"].checked)
        self.assertTrue(table["C2"].checked)

    def test_covers_every_lcsc_number_in_use(self):
        """Every LCSC number a tracked hardware.toml or registry entry names has
        a checked rotation for the footprint it is placed with."""
        table = jlc.load_rotations()
        # A part with no registry entry has no footprint to place it with.
        used = {
            code: fps
            for code, uses in lcsc.used().items()
            if (fps := {u.footprint for u in uses if u.footprint})
        }
        self.assertTrue(used)
        for code, fps in sorted(used.items()):
            with self.subTest(lcsc=code):
                self.assertIn(code, table)
                self.assertEqual(fps, {table[code].footprint})

    def test_rejects_bad_entries(self):
        cases = {
            '[C1]\nfootprint = "A:B"\nrotation = 45\n': "rotation 45",
            "[C1]\nrotation = 90\n": "footprint",
            '[X1]\nfootprint = "A:B"\nrotation = 0\n': "not an LCSC number",
            '[C1]\nfootprint = "A:B"\nrotation = 0\nfoo = 1\n': "foo",
            '[C1]\nfootprint = "A:B"\nrotation = 0\npads = [1, 2]\n': "pads must be",
            '[C1]\nfootprint = "A:B"\nrotation = 0\npads = []\n': "pads must be",
        }
        for text, msg in cases.items():
            with self.subTest(msg=msg), tempfile.TemporaryDirectory() as d:
                path = Path(d) / "r.toml"
                path.write_text(text)
                with self.assertRaisesRegex(KicadError, msg):
                    jlc.load_rotations(path)


FAB_SHA = "0123456789abcdef0123456789abcdef01234567"
FAB_BOARD = b"(kicad_pcb\n\t(version 20260206)\n)\n"


class FabTests(unittest.TestCase):
    """`kicad.fab` on a temp project, with kicad-cli replaced by canned exports
    and git by a canned state."""

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.project = self.root / "demo"
        self.kicad_dir = self.project / "hardware/carrier/demo-carrier"
        self.kicad_dir.mkdir(parents=True)
        (self.project / "hardware/carrier/board.toml").write_text(
            '[project]\nname = "demo-carrier"\n'
            "[outline]\norigin = [100.0, 100.0]\nsize = [50.0, 40.0]\n"
            "[fab]\nrevision = 2\nprovenance_at = [10.0, 30.0]\n"
        )
        (self.kicad_dir / "demo-carrier.kicad_pcb").write_bytes(FAB_BOARD)
        (self.kicad_dir / "demo-carrier.kicad_sch").touch()
        self.board_sha = hashlib.sha256(FAB_BOARD).hexdigest()
        (self.kicad_dir / "demo-carrier.check.json").write_text(
            json.dumps({"board_sha256": self.board_sha})
        )
        self.out = self.kicad_dir / "output"
        self.asm = self.out / "assembly"
        self.plotted: list[str] = []

    def fab(self, bom: str, dirty: tuple[str, ...] = ()) -> tuple[int, str]:
        def run(argv):
            out = Path(argv[argv.index("-o") + 1])
            if argv[1:4] == ["sch", "export", "bom"]:
                out.write_text(bom)
            elif argv[1:4] == ["pcb", "export", "pos"]:
                out.write_text(POS)
            elif argv[1:4] == ["pcb", "export", "gerbers"]:
                (out / "demo-carrier-F_Silkscreen.gto").write_text("G04*")
            if argv[1] == "pcb":
                self.plotted.append(Path(argv[-1]).read_text())

        def plot_copy(kicad_dir, name, board_text, dest, cli, text):
            pcb = dest / f"{name}.kicad_pcb"
            pcb.write_text(board_text)
            return pcb

        state = provenance.GitState(FAB_SHA, dirty)
        with (
            mock.patch.object(fab, "kicad_cli", return_value="kicad-cli"),
            # the demo has no hardware.toml to validate against; test_fab does
            mock.patch.object(fab.boardcheck, "require_valid"),
            mock.patch.object(fab, "run", side_effect=run),
            mock.patch.object(fab, "plot_copy", side_effect=plot_copy),
            mock.patch.object(provenance, "git_state", return_value=state),
            mock.patch.dict(os.environ, {provenance.ALLOW_DIRTY_ENV: ""}),
            contextlib.redirect_stdout(io.StringIO()) as out,
        ):
            code = fab.main([str(self.project)], repo_root=self.root)
        return code, out.getvalue()

    def test_writes_the_jlc_files(self):
        code, out = self.fab(BOM)
        self.assertEqual(code, 0, out)
        bom = self.asm / "demo-carrier-r2-bom-jlc-0123456.csv"
        cpl = self.asm / "demo-carrier-r2-cpl-jlc-0123456.csv"
        self.assertEqual(bom.read_bytes(), BOM_JLC.encode())
        self.assertEqual(cpl.read_bytes(), CPL_JLC.encode())

    def test_plots_a_copy_with_the_commit_and_leaves_the_board(self):
        stamp = self.kicad_dir / "demo-carrier.check.json"
        before = stamp.read_bytes()
        (self.out).mkdir()
        (self.out / "demo-carrier-fab.zip").write_text("stale")
        (self.out / "demo-carrier-fab-fffffff.zip").write_text("stale")
        code, out = self.fab(BOM)
        self.assertEqual(code, 0, out)
        text = f"r2 0123456 {self.board_sha[:8]}"
        self.assertEqual(len(self.plotted), 3)  # gerbers, drill, pos
        for board in self.plotted:
            self.assertIn(f'(gr_text "{text}"\n\t\t(at 110 130 0)', board)
        self.assertEqual(
            (self.kicad_dir / "demo-carrier.kicad_pcb").read_bytes(), FAB_BOARD
        )
        self.assertEqual(stamp.read_bytes(), before)
        zips = sorted(p.name for p in self.out.glob("*.zip"))
        self.assertEqual(zips, ["demo-carrier-r2-fab-0123456.zip"])
        with open(self.out / "demo-carrier-r2-fab-0123456.csv", newline="") as f:
            (row,) = list(csv.DictReader(f))
        self.assertEqual(row["git_sha"], FAB_SHA)
        self.assertEqual(row["silk_text"], text)
        self.assertEqual(
            row["zip_sha256"],
            hashlib.sha256(
                (self.out / "demo-carrier-r2-fab-0123456.zip").read_bytes()
            ).hexdigest(),
        )

    def test_dirty_tree_is_refused_before_anything_is_written(self):
        code, out = self.fab(BOM, dirty=("demo/hardware.toml",))
        self.assertEqual(code, 1, out)
        self.assertIn("uncommitted changes", out)
        self.assertIn("demo/hardware.toml", out)
        self.assertFalse(self.out.exists())

    def test_allowed_dirty_tree_marks_every_output(self):
        with mock.patch.object(provenance, "allow_dirty_from_env", return_value=True):
            code, out = self.fab(BOM, dirty=("demo/hardware.toml",))
        self.assertEqual(code, 0, out)
        self.assertIn("-dirty", out)
        names = sorted(p.name for p in self.out.iterdir() if p.is_file())
        self.assertEqual(
            names,
            [
                "demo-carrier-r2-fab-0123456-dirty.csv",
                "demo-carrier-r2-fab-0123456-dirty.zip",
            ],
        )
        text = f"r2 0123456*{self.board_sha[:8]}"
        self.assertIn(f'(gr_text "{text}"\n', self.plotted[0])
        self.assertNotIn("-dirty", self.plotted[0])
        with open(self.out / "demo-carrier-r2-fab-0123456-dirty.csv", newline="") as f:
            (row,) = list(csv.DictReader(f))
        self.assertEqual(row["dirty"], "yes")
        self.assertEqual(row["silk_text"], text)

    def test_missing_position_fails(self):
        (self.project / "hardware/carrier/board.toml").write_text(
            '[project]\nname = "demo-carrier"\n'
        )
        code, out = self.fab(BOM)
        self.assertEqual(code, 1, out)
        self.assertIn("[fab] provenance_at", out)

    def test_missing_revision_fails(self):
        (self.project / "hardware/carrier/board.toml").write_text(
            '[project]\nname = "demo-carrier"\n'
            "[outline]\norigin = [100.0, 100.0]\nsize = [50.0, 40.0]\n"
            "[fab]\nprovenance_at = [10.0, 30.0]\n"
        )
        code, out = self.fab(BOM)
        self.assertEqual(code, 1, out)
        self.assertIn("[fab] revision", out)

    def test_changed_board_under_an_ordered_revision_is_refused(self):
        revision.append_order(
            self.project / "hardware/carrier" / revision.LEDGER,
            {
                "revision": 2,
                "date": "2026-11-01",
                "vendor": "JLCPCB",
                "order": "W1",
                "git_sha": FAB_SHA,
                "pcb_sha256": "ab" * 32,
            },
        )
        code, out = self.fab(BOM)
        self.assertEqual(code, 1, out)
        self.assertIn("revision = 3", out)
        self.assertFalse(self.out.exists())

    def test_missing_column_fails(self):
        code, out = self.fab(BOM.replace('"LCSC"', '"Part"', 1))
        self.assertEqual(code, 1, out)
        self.assertIn("FAIL: ", out)
        self.assertIn("column 'LCSC' missing from bom.csv or pos.csv", out)


if __name__ == "__main__":
    unittest.main()
