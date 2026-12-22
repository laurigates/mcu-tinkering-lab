"""hardware.quote: a dated price beside a part's source (PRD-016 FR-045)."""

from __future__ import annotations

import datetime
import tomllib
import unittest

from hardware.errors import HardwareError
from hardware.quote import Quote, parse


class QuoteTests(unittest.TestCase):
    def parse(self, text: str) -> Quote | None:
        return parse("x", tomllib.loads(text))

    def test_none_without_one(self):
        self.assertIsNone(self.parse('buy = "lcsc:C1"'))

    def test_price_currency_and_date(self):
        q = 'quote = { price = 0.15, currency = "USD", date = 2026-10-31 }'
        want = Quote(0.15, "USD", datetime.date(2026, 10, 31))
        for source in ('buy = "lcsc:C1"', 'lcsc = "C1"'):
            with self.subTest(source=source):
                self.assertEqual(self.parse(f"{source}\n{q}"), want)

    def test_rejects(self):
        for text, why in (
            ('quote = { price = 1, currency = "EUR" }', "price, currency, date"),
            ('quote = { price = -1, currency = "EUR", date = 2026-10-31 }', "price"),
            ('quote = { price = true, currency = "EUR", date = 2026-10-31 }', "price"),
            ('quote = { price = 1, currency = "€", date = 2026-10-31 }', "currency"),
            ('quote = { price = 1, currency = "EUR", date = "2026-10-31" }', "date"),
            (
                'quote = { price = 1, currency = "EUR", date = 2026-10-31T10:00:00 }',
                "date",
            ),
        ):
            with self.subTest(text=text), self.assertRaisesRegex(HardwareError, why):
                self.parse(f'buy = "lcsc:C1"\n{text}')

    def test_needs_a_source_in_its_own_table(self):
        with self.assertRaisesRegex(HardwareError, "neither"):
            self.parse('quote = { price = 1, currency = "EUR", date = 2026-10-31 }')


if __name__ == "__main__":
    unittest.main()
