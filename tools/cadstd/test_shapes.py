"""cadstd.shapes and cadstd.coupon (build123d).

Skipped where build123d is not installed (the stdlib `cadstd` pre-commit
hook); `just cadstd::test` runs them in tools/mechanism's venv and sets
CADSTD_REQUIRE_BUILD123D=1, which turns the skip into a failure.
"""

from __future__ import annotations

import importlib.util
import os
import sys
import unittest
from pathlib import Path

try:
    from build123d import Vector

    from cadstd import coupon, fits, grid, shapes
    from cadstd.fasteners import M2, M3
    from cadstd.fits import StandardError

    HAVE_B3D = True
except ModuleNotFoundError:
    if os.environ.get("CADSTD_REQUIRE_BUILD123D"):
        raise
    HAVE_B3D = False


def _thinnest():
    """tools/enclosure's wall gate, loaded by path as tools/mechanism does."""
    path = Path(__file__).resolve().parents[1] / "enclosure/enclosure/thickness.py"
    spec = importlib.util.spec_from_file_location("enclosure_thickness", path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod.thinnest


@unittest.skipUnless(HAVE_B3D, "build123d not installed")
class Shapes(unittest.TestCase):
    def test_bore_stands_on_xy_and_runs_up(self):
        bb = shapes.clearance_hole(M3, 5.0).bounding_box()
        self.assertAlmostEqual(bb.min.Z, 0.0)
        self.assertAlmostEqual(bb.max.Z, 5.0)
        self.assertAlmostEqual(bb.size.X, M3.clearance, places=6)

    def test_nut_pocket_is_the_nut_plus_a_close_fit_across_flats(self):
        bb = shapes.nut_pocket(M3, 2.4, "mjf").bounding_box()
        self.assertAlmostEqual(bb.size.Y, 5.8, places=6)  # flats parallel to X
        self.assertAlmostEqual(bb.size.X, 5.8 * 2 / 3**0.5, places=6)

    def test_insert_hole_refuses_resin(self):
        with self.assertRaises(StandardError):
            shapes.insert_hole(M3, "sla", 5.0)
        self.assertAlmostEqual(
            shapes.insert_hole(M2, "mjf", 3.0).bounding_box().size.X, 3.2, places=6
        )

    def test_slot_travels_the_float_each_way(self):
        bb = shapes.slot(M3, 3.0).bounding_box()
        self.assertAlmostEqual(bb.size.X, grid.slot_length(M3), places=6)
        self.assertAlmostEqual(bb.size.Y, M3.clearance, places=6)

    def test_grid_plate_has_a_hole_at_every_grid_point(self):
        nx, ny, t = 3, 2, grid.PLATES[0]
        p = shapes.grid_plate(nx, ny, t)
        self.assertTrue(p.is_valid)
        self.assertAlmostEqual(p.bounding_box().size.X, grid.plate_size(nx), places=6)
        for x, y in grid.points(nx, ny):
            self.assertFalse(p.is_inside(Vector(x, y, t / 2)), (x, y))
            self.assertTrue(p.is_inside(Vector(x + grid.PITCH / 2 - 1, y, t / 2)))


@unittest.skipUnless(HAVE_B3D, "build123d not installed")
class Coupon(unittest.TestCase):
    def test_every_process_builds_one_valid_solid_per_part(self):
        for process in fits.PROCESSES:
            for name, part in coupon.coupon(process).items():
                self.assertTrue(part.is_valid, (process, name))
                self.assertEqual(len(part.solids()), 1, (process, name))
                # One shell: no sealed cavity to trap powder or resin.
                self.assertEqual(len(part.shells()), 1, (process, name))

    def test_insert_holes_only_on_processes_that_take_them(self):
        """Inserts add two through holes; resin's plate keeps that material."""
        sla, mjf = coupon.plate("sla"), coupon.plate("mjf")
        self.assertGreater(sla.volume, mjf.volume)

    def test_ladder_holes_grow_from_the_chamfered_corner(self):
        p = coupon.plate("fdm")
        for (x, _), gap in zip(
            grid.points(len(coupon.LADDER), 1), coupon.LADDER, strict=True
        ):
            r = coupon.PEG_D / 2 + gap
            self.assertFalse(p.is_inside(Vector(x + r - 0.01, 0, 1)), gap)
            self.assertTrue(p.is_inside(Vector(x + r + 0.01, 0, 1)), gap)

    def test_coupon_passes_the_wall_gate(self):
        """It is ordered like any part, so JLC3DP must not flag it."""
        thinnest = _thinnest()
        for process in fits.PROCESSES:
            t = thinnest(coupon.plate(process))
            self.assertGreaterEqual(t.mm, fits.MIN_WALL - 0.05, (process, t.where))

    def test_ladder_holds_both_candidate_running_gaps_for_mjf(self):
        """ADR-035 leaves 0.5 or 0.6 open; the ladder must be able to answer."""
        self.assertIn(0.5, coupon.LADDER)
        self.assertIn(0.6, coupon.LADDER)
        for p in fits.PROCESSES.values():
            for kind, f in p.fits.items():
                self.assertIn(f.gap, coupon.LADDER, (p.name, kind))

    def test_every_process_has_a_nominal_and_a_wider_m2_pilot(self):
        """A 1.6 hole near resin's 1.5 minimum may close up; 1.8 is the retry."""
        for process in fits.PROCESSES:
            p = coupon.plate(process)
            row = [label for label, _ in coupon.back_row(process)]
            for d in coupon.M2_PILOTS:
                edge = row.index(f"M2 pilot {d}") * grid.PITCH + d / 2
                for dx, solid in ((-0.01, False), (0.01, True)):
                    at = Vector(edge + dx, grid.PITCH, coupon.THICKNESS - 1)
                    self.assertEqual(p.is_inside(at), solid, (process, d))
        self.assertEqual(coupon.M2_PILOTS[0], M2.pilot)

    def test_a_screw_seats_its_head_in_every_pilot(self):
        """In a blind hole a long screw bottoms out and feels tight. Through the
        plate its head seats, on at least the 4 mm of thread the cases give it."""
        self.assertGreaterEqual(coupon.THICKNESS, 4.0)
        for process in fits.PROCESSES:
            p = coupon.plate(process)
            for i, (label, _) in enumerate(coupon.back_row(process)):
                if "pilot" in label:
                    for z in (0.1, coupon.THICKNESS - 0.1):
                        at = Vector(i * grid.PITCH, grid.PITCH, z)
                        self.assertFalse(p.is_inside(at), (process, label, z))

    def test_peg_goes_through_the_plate_and_has_a_grip(self):
        """The `running` test turns it by hand, and JLC3DP's smallest MJF part
        is 5 x 5 x 5 mm."""
        size = coupon.peg().bounding_box().size
        self.assertGreater(min(size.X, size.Y, size.Z), 5.0)
        self.assertGreater(coupon.GRIP_D, coupon.PEG_D + 2 * max(coupon.LADDER))
        self.assertGreater(coupon.SHANK, coupon.THICKNESS)

    def test_the_sheet_lists_what_the_plate_has(self):
        """COUPON.md is read beside the print, so its hole order and sizes must
        be the plate's."""
        text = (Path(coupon.__file__).parent / "COUPON.md").read_text()
        rows = [
            [c.strip() for c in line.strip("|").split("|")]
            for line in text.splitlines()
            if line.startswith("|")
        ]
        ladder = [(r[1], r[2]) for r in rows if r[0].startswith("F")]
        self.assertEqual(
            ladder,
            [(f"{coupon.PEG_D + 2 * g:.1f}", f"{g:.2f}") for g in coupon.LADDER],
        )
        back = [r for r in rows if r[0].startswith("B") and r[0][1:].isdigit()]
        for i, process in enumerate(("fdm", "sla", "mjf"), start=1):
            listed = [r[i] for r in back if r[i] != "none"]
            self.assertEqual(
                listed, [label for label, _ in coupon.back_row(process)], process
            )


if __name__ == "__main__":
    unittest.main()
