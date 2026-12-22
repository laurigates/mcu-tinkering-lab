"""kicad.standard: the design standard's checks, and its exceptions (#970).

python3 -m unittest discover -s tools/kicad -t tools
"""

from __future__ import annotations

import contextlib
import dataclasses
import io
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from kicad import library, netlist, paths, standard, testfixture
from kicad.errors import KicadError
from kicad.paths import REPO_ROOT
from kicad.standard import TEST_HEADER, UNUSED_PIN, Allowance, Finding


def row(*names: str) -> tuple[dict, dict]:
    """A 1xN 2.54 mm header with these pins in order, as (pins, pads)."""
    pins: dict[str, tuple[str, ...]] = {}
    for n, name in enumerate(names, 1):
        pins[name] = (*pins.get(name, ()), str(n))
    return pins, {str(n): (0.0, 2.54 * n) for n in range(1, len(names) + 1)}


class AdjacentSuppliesTests(unittest.TestCase):
    def test_the_old_order_has_3v3_beside_5v(self):
        found = standard.adjacent_supplies(*row("3V3", "5V", "GND", "VBAT"))
        self.assertEqual(found, [("3V3", "5V")])

    def test_ground_between_every_pair_passes(self):
        self.assertEqual(
            standard.adjacent_supplies(*row("3V3", "GND", "5V", "GND", "VBAT")), []
        )

    def test_a_signal_or_the_same_rail_twice_is_no_pair(self):
        self.assertEqual(standard.adjacent_supplies(*row("GND", "3V3", "SDA")), [])
        self.assertEqual(standard.adjacent_supplies(*row("5V", "5V", "GND")), [])

    def test_two_rows_count_across_and_along_but_not_diagonally(self):
        pads = {"1": (0, 0), "2": (2.54, 0), "3": (0, 2.54), "4": (2.54, 2.54)}
        pins = {"3V3": ("1",), "GND": ("2", "3"), "VBAT": ("4",)}
        self.assertEqual(standard.adjacent_supplies(pins, pads), [])
        pins = {"3V3": ("1",), "GND": ("2", "4"), "VBAT": ("3",)}
        self.assertEqual(standard.adjacent_supplies(pins, pads), [("3V3", "VBAT")])


class NetlistTests(unittest.TestCase):
    """The findings on the frozen #749 balancebot: D1 and D2 were unconnected."""

    @classmethod
    def setUpClass(cls):
        cls.root, cls.project = testfixture.shared()
        cls.nl = netlist.build(cls.project, cls.root)

    def unused(self, nl: netlist.Netlist) -> list[str]:
        found = standard.unused_pin_findings(
            self.project, nl, self.root, library.VENDORED
        )
        self.assertTrue(all(f.check == UNUSED_PIN for f in found))
        return [f.at for f in found]

    def test_open_gpio_pads_are_found(self):
        self.assertEqual(self.unused(self.nl), ["D1", "D2"])

    def test_a_wired_pad_and_another_parts_open_pin_are_not(self):
        others = tuple(n for n in self.nl.no_connect if n[0] != "U1")
        self.assertTrue(others)
        self.assertEqual(
            self.unused(dataclasses.replace(self.nl, no_connect=others)), []
        )

    def test_a_board_without_the_mcu_has_none(self):
        comps = tuple(c for c in self.nl.comps if c.ref != "U1")
        self.assertEqual(self.unused(dataclasses.replace(self.nl, comps=comps)), [])


class ExceptionTests(unittest.TestCase):
    FOUND = Finding(UNUSED_PIN, "D3", "U1 pad D3 is on no net")

    def test_a_finding_without_an_exception_is_an_error(self):
        errors, excused = standard.judge("p", [self.FOUND], [])
        self.assertEqual(len(errors), 1)
        self.assertEqual(excused, [])

    def test_an_exception_excuses_its_own_project_and_check_only(self):
        for allowed, count in (
            (Allowance(UNUSED_PIN, "p", ("D3",), "why"), 0),
            (Allowance(UNUSED_PIN, "q", ("D3",), "why"), 1),
            (Allowance(TEST_HEADER, "p", ("D3",), "why"), 2),  # unused itself
        ):
            with self.subTest(allowed=allowed):
                errors, _ = standard.judge("p", [self.FOUND], [allowed])
                self.assertEqual(len(errors), count)

    def test_every_mcu_copy_is_excused_by_one_entry(self):
        copies = [self.FOUND, Finding(UNUSED_PIN, "D3", "U3 pad D3 is on no net")]
        allowed = [Allowance(UNUSED_PIN, "p", ("D3",), "why")]
        errors, excused = standard.judge("p", copies, allowed)
        self.assertEqual((errors, len(excused)), ([], 2))

    def test_an_exception_for_a_fixed_board_is_an_error(self):
        allowed = [Allowance(UNUSED_PIN, "p", ("D3", "D7"), "why")]
        (error,) = standard.judge("p", [self.FOUND], allowed)[0]
        self.assertIn("D7 excuses nothing now", error)

    def load(self, text: str) -> list[Allowance]:
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "e.toml"
            path.write_text(text, encoding="utf-8")
            return standard.load_exceptions(path)

    def test_the_file_is_checked(self):
        good = (
            '[[exceptions]]\ncheck = "unused-pin"\nproject = "p"\n'
            'at = ["D3"]\nreason = "why"\n'
        )
        self.assertEqual(self.load(good)[0].at, ("D3",))
        for old, new, why in (
            ("unused-pin", "unused", "check must be"),
            ('["D3"]', '"D3"', "at must be"),
            ('"why"', '" "', "reason must be"),
            ('reason = "why"\n', "", "exactly the keys"),
            ("[[exceptions]]", "[[exception]]", "only"),
        ):
            with self.subTest(new=new), self.assertRaisesRegex(KicadError, why):
                self.load(good.replace(old, new))


class CarrierTests(unittest.TestCase):
    """The gate itself, over every tracked carrier: CI runs it through here."""

    def run_main(self, argv: list[str]) -> tuple[int, str]:
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            code = standard.main(argv)
        return code, out.getvalue()

    def test_every_carrier_passes_or_carries_an_exception(self):
        self.assertTrue(paths.tracked_projects(REPO_ROOT))
        code, out = self.run_main([])
        self.assertEqual(code, 0, out)

    def test_it_fails_without_the_exceptions(self):
        with mock.patch.object(standard, "load_exceptions", return_value=[]):
            code, out = self.run_main(["packages/robotics/robocar/integrated"])
        self.assertEqual(code, 1)
        self.assertIn("pad D7", out)

    def test_an_exception_for_no_project_fails(self):
        stray = Allowance(TEST_HEADER, "packages/gone", ("J1",), "why")
        allowed = [*standard.load_exceptions(), stray]
        with mock.patch.object(standard, "load_exceptions", return_value=allowed):
            code, out = self.run_main([])
        self.assertEqual(code, 1)
        self.assertIn("no carrier project packages/gone", out)


if __name__ == "__main__":
    unittest.main()
