"""Tests for kicad.sourcing: every carrier BOM part has a route onto the board.

python3 -m unittest discover -s tools/kicad -t tools
"""

from __future__ import annotations

import contextlib
import dataclasses
import datetime
import io
import tomllib
import unittest
from pathlib import Path
from unittest import mock

from hardware.quote import Quote

from kicad import paths, registry, sourcing
from kicad.errors import KicadError
from kicad.paths import REPO_ROOT
from kicad.sourcing import Row

ENTRY = """\
[part]
name = "x"
source = "test"
symbol = "Device:R"
footprint = "Resistor_SMD:R_0805_2012Metric"
buy = "{buy}"

[pins]
A = 1
B = 2
"""


class ClassifyTests(unittest.TestCase):
    def test_each_route_and_its_absence(self):
        report = sourcing.classify(
            [
                Row("R1", "10k", True, "C17414", "aliexpress:32901883276"),
                Row("Q1", "ZXMP4A16G", True, "C141324", ""),
                Row("J1", "XT30", True, "", "aliexpress:1005012170140774"),
                Row("J2", "header", True, "", ""),
                Row("H1", "M3", False, "", ""),
            ]
        )
        self.assertEqual([r.ref for r in report.unsourced], ["J2"])
        self.assertEqual([r.ref for r in report.jlc_only], ["Q1"])


class QuoteAgeTests(unittest.TestCase):
    TODAY = datetime.date(2026, 12, 22)

    def row(self, days: int, in_bom: bool = True) -> Row:
        date = self.TODAY - datetime.timedelta(days=days)
        quote = Quote(1.26, "EUR", date)
        return Row("F1", "3A", in_bom, "", "aliexpress:1", quote, "aliexpress:1")

    def test_only_a_quote_past_the_limit_is_named(self):
        self.assertEqual(sourcing.stale_quotes([self.row(90)], self.TODAY), [])
        (line,) = sourcing.stale_quotes([self.row(91)], self.TODAY)
        for part in ("F1", "aliexpress:1", "1.26 EUR", "2026-09-22", "91 days"):
            self.assertIn(part, line)

    def test_a_part_outside_the_bom_or_unquoted_is_not(self):
        plain = Row("R1", "10k", True, "C17414", "")
        rows = [self.row(400, in_bom=False), plain]
        self.assertEqual(sourcing.stale_quotes(rows, self.TODAY), [])

    def test_a_stale_quote_warns_and_passes(self):
        old = Quote(1.26, "EUR", datetime.date(2020, 1, 1))
        found = [Row("F1", "3A", True, "", "aliexpress:1", old, "aliexpress:1")]
        out = io.StringIO()
        with (
            mock.patch.object(sourcing, "rows", return_value=found),
            contextlib.redirect_stdout(out),
        ):
            self.assertEqual(sourcing.main(["packages/robotics/balancebot"]), 0)
        self.assertIn("WARN: quote older than 90 days: F1", out.getvalue())

    def test_the_quote_is_the_one_for_the_part_s_own_source(self):
        # An instance with a source of its own does not show its entry's price.
        project = REPO_ROOT / "packages/robotics/balancebot"
        entry = Quote(9.0, "EUR", self.TODAY)
        load = registry.load

        def quoted(slug, *args):
            return dataclasses.replace(load(slug, *args), quote=entry)

        with mock.patch.object(sourcing.registry, "load", quoted):
            rows = {r.ref: r for r in sourcing.rows(project)}
        self.assertEqual(rows["J1"].quote, entry)
        self.assertEqual(rows["J1"].quoted, rows["J1"].buy)
        self.assertIsNone(rows["R3"].quote)  # its LCSC number is on the instance


class RegistryQuoteTests(unittest.TestCase):
    def parse(self, line: str) -> registry.PartSpec:
        text = ENTRY.format(buy="lcsc:C1").replace("\n[pins]", f"{line}\n\n[pins]")
        return registry.parse(tomllib.loads(text), "x", Path("x.toml"))

    def test_a_quote_parses(self):
        spec = self.parse('quote = { price = 1, currency = "EUR", date = 2026-10-31 }')
        self.assertEqual(spec.quote, Quote(1.0, "EUR", datetime.date(2026, 10, 31)))
        self.assertIsNone(self.parse("").quote)

    def test_a_bad_quote_is_a_kicad_error(self):
        with self.assertRaisesRegex(KicadError, "quote must be"):
            self.parse("quote = 1.26")


class RegistryBuyTests(unittest.TestCase):
    def parse(self, buy: str) -> registry.PartSpec:
        text = ENTRY.format(buy=buy)
        return registry.parse(tomllib.loads(text), "x", Path("x.toml"))

    def test_each_form_parses(self):
        for buy in ("aliexpress:1000007373786", "lcsc:C141324", "owned:a reel"):
            with self.subTest(buy=buy):
                self.assertEqual(self.parse(buy).buy, buy)

    def test_another_form_fails(self):
        for buy in ("ali:1", "C141324", "lcsc:141324", "owned:", "aliexpress:12a"):
            with self.subTest(buy=buy), self.assertRaisesRegex(KicadError, "buy"):
                self.parse(buy)


class CarrierTests(unittest.TestCase):
    """The gate itself, over every tracked carrier project."""

    def test_every_bom_part_on_every_carrier_has_a_source(self):
        projects = paths.tracked_projects(REPO_ROOT)
        self.assertTrue(projects)
        for project in projects:
            with self.subTest(project=project.name):
                report = sourcing.classify(sourcing.rows(project))
                self.assertEqual([r.ref for r in report.unsourced], [])

    def test_balancebot_leaves_f1_and_the_rev3_resistors_to_jlcpcb(self):
        # 2026-10-30: AliExpress sells no rated 24 V PTC, so a hand-built
        # balancebot must have JLCPCB or LCSC supply it
        # (.claude/rules/part-sourcing.md); Q1 left this list with the TME order
        # of 2026-10-31 (#907). 2026-11-06 (rev3): R3 (22k)
        # and R5/R6 (1k) are JLC Basic parts whose AliExpress variants were
        # not checked. Adding `buy` to any of them, or a new part with only an
        # LCSC number, changes this list on purpose.
        project = REPO_ROOT / "packages/robotics/balancebot"
        report = sourcing.classify(sourcing.rows(project))
        self.assertEqual(
            sorted(r.ref for r in report.jlc_only), ["F1", "R3", "R5", "R6"]
        )

    def test_the_cli_exit_code_follows_the_unsourced_parts(self):
        project = "packages/robotics/balancebot"
        # The failing run names the part; a part with `buy` is not listed.
        for found, code in (
            ([Row("J2", "header", True, "", "")], 1),
            ([Row("J1", "XT30", True, "", "aliexpress:1")], 0),
        ):
            out = io.StringIO()
            with (
                self.subTest(code=code),
                mock.patch.object(sourcing, "rows", return_value=found),
                contextlib.redirect_stdout(out),
            ):
                self.assertEqual(sourcing.main([project]), code)
                self.assertEqual(found[0].ref in out.getvalue(), code == 1)


if __name__ == "__main__":
    unittest.main()
