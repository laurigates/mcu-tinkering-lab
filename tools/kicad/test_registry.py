"""Tests for the parts registry, docs/reference/parts/ (format: its README.md).

Every committed entry must validate against the vendored library. Each
mutation runs on a temp copy of one entry and must fail naming its cause; the
polarity tripwire cases are the ones that would otherwise produce a board on
which netlist, layout and DRC all agree with a reversed part.

    python3 -m unittest discover -s tools/kicad -t tools
"""

from __future__ import annotations

import dataclasses
import math
import re
import shutil
import tempfile
import tomllib
import unittest
from pathlib import Path

from hardware import parse_board_table
from hardware.board import _tables

from kicad import footprints, library, registry, sexpr, sockets, symbols
from kicad.errors import KicadError
from kicad.paths import REPO_ROOT

PARTS = REPO_ROOT / registry.REGISTRY_REL
XIAO_BOARD = REPO_ROOT / "docs/reference/boards/xiao-rp2350.md"
XIAO_S3_BOARD = REPO_ROOT / "docs/reference/boards/xiao-esp32s3.md"

# Two units: the writer places unit 1 only, so unit 2's pin would get no stub.
DUAL = """\
(kicad_symbol_lib
\t(version 20251024)
\t(generator "test")
\t(symbol "DUAL"
\t\t(symbol "DUAL_1_1"
\t\t\t(pin passive line
\t\t\t\t(at -7.62 0 0)
\t\t\t\t(length 2.54)
\t\t\t\t(name "IN1")
\t\t\t\t(number "1")
\t\t\t)
\t\t)
\t\t(symbol "DUAL_2_1"
\t\t\t(pin passive line
\t\t\t\t(at 7.62 0 180)
\t\t\t\t(length 2.54)
\t\t\t\t(name "OUT2")
\t\t\t\t(number "2")
\t\t\t)
\t\t)
\t)
)
"""


def text(slug: str) -> str:
    return (PARTS / f"{slug}.toml").read_text(encoding="utf-8")


# The x of each layout-table `Row`, per board page, for the `pad_xy` sockets
# whose page has no recorded pad centres; `Pos` n sits at y 2.54 (n - 1).
# CJMCU-2317: Lauri's measurement (2026-10-16), the inner column one 2.54 mm
# pitch in from the outer, the single column 15.24 mm past the inner.
_ROW_X = {
    "cjmcu-2317": {"outer": 0.0, "inner": 2.54, "single": 2.54 + 15.24},
}


def _listed_names(
    board: str, head: list[str], rows: list[list[str]]
) -> dict[str, str] | None:
    """A Row/Pos layout table's pin names, keyed by the label
    `sockets.resolve` gives a `pad_xy` pad, "[x, y]"; None for a board with no
    `_ROW_X` entry.

    A table with no Row column is one header along the bottom edge (Side B,
    `tools/hardware/layout.py`): Pos 1 at the left is [0, 0], each next Pos
    one pitch along +x.
    """
    if "Row" not in head:
        sides = {row[head.index("Side")] for row in rows}
        if sides != {"B"}:
            return None
        return {
            f"[{sockets.fmt(2.54 * (int(row[head.index('Pos')]) - 1))}, 0]": row[0]
            for row in rows
        }
    row_x = _ROW_X.get(board)
    if row_x is None:
        return None
    out = {}
    for row in rows:
        x = row_x[row[head.index("Row")]]
        y = 2.54 * (int(row[head.index("Pos")]) - 1)
        out[f"[{sockets.fmt(x)}, {sockets.fmt(y)}]"] = row[0]
    return out


class CommittedRegistryTests(unittest.TestCase):
    def test_every_entry_validates(self):
        specs = registry.load_all()
        self.assertGreaterEqual(len(specs), 11)
        for spec in specs:
            with self.subTest(slug=spec.slug):
                registry.validate(spec)

    def test_the_balancebot_entries(self):
        drv = registry.load("pololu-drv8825")
        self.assertEqual(drv.pins["GND"], ("1", "7"))
        self.assertEqual(drv.no_connect, ("FAULT",))
        self.assertEqual(drv.perfboard.height, "raised")
        self.assertEqual(drv.perfboard.footprint, drv.footprint)
        gy = registry.load("gy-521")
        self.assertEqual(gy.footprint, "Breakout_Sockets:GY521_Socket")
        self.assertEqual(
            gy.perfboard.footprint,
            "Connector_PinSocket_2.54mm:PinSocket_1x08_P2.54mm_Vertical",
        )
        diode = registry.load("b5819w")
        self.assertEqual((diode.value, diode.lcsc), ("B5819W", "C8598"))
        self.assertEqual(diode.perfboard.value, "1N5819")
        hole = registry.load("m3-mounting-hole")
        self.assertEqual(hole.pins, {})
        xiao = registry.load("seeed-xiao-rp2350-socket")
        self.assertEqual((xiao.pin_numbers, xiao.pins), ("board-dip-ccw", {}))

    def test_gy521_perfboard_body_is_its_socket_outline(self):
        """The perfboard's GY-521 body is GY521_Socket's outline, not a copy.

        The socket's frame has the pins along +x and the module toward -y; the
        perfboard's plain 1x8 socket has them along +y with the module toward
        +x. A quarter turn, socket (x, y) mm -> perfboard (-y, x) mm, then
        holes of 2.54 mm.
        """
        config = sockets.load_config(
            library.VENDORED / "breakout-sockets" / sockets.CONFIG
        )
        (socket,) = [s for s in config if s.name == "GY521_Socket"]
        x0, y0, x1, y1 = socket.outline
        want = (-y1 / 2.54, x0 / 2.54, -y0 / 2.54, x1 / 2.54)
        gy = registry.load("gy-521")
        for got, exp in zip(gy.perfboard.body, want, strict=True):
            self.assertAlmostEqual(got, exp, delta=1e-3)
        # The stand-in's pins really do run along +y from pin 1.
        pads = footprints.parse(library.footprint_file(gy.perfboard.footprint)).pads
        self.assertEqual((pads["8"].x, pads["8"].y), (0.0, 7 * 2.54))

    def test_breakout_socket_pins_are_named_as_the_board_page_names_them(self):
        """Socket pad n carries the board page's name for the n-th socketed header pad.

        The pad order is sockets.toml's (via sockets.resolve), the names are the
        page's layout table, so neither is retyped here.
        """
        config = sockets.load_config(
            library.VENDORED / "breakout-sockets" / sockets.CONFIG
        )
        by_footprint = {f"{sockets.NICK}:{s.name}": s for s in config}
        checked = []
        for spec in registry.load_all():
            socket = by_footprint.get(spec.footprint)
            if socket is None:
                continue
            page = REPO_ROOT / sockets.BOARDS_REL / f"{socket.board}.md"
            layout = [
                t
                for t in _tables(page.read_text())
                if "Side" in t[0]
                and (
                    "Header" in t[0]
                    or "Row" in t[0]
                    or (socket.pad_xy and "Pos" in t[0])
                )
            ]
            self.assertEqual(len(layout), 1, page)
            head, *rows = layout[0]
            if socket.pad_xy:
                name_of = _listed_names(socket.board, head, rows)
                if name_of is None:
                    with self.subTest(slug=spec.slug):
                        self.fail(
                            f"{socket.board}: a pad_xy socket; give the x of each "
                            "layout-table Row in _ROW_X to check its pin names"
                        )
                    continue
            else:
                name_of = {row[head.index("Header")]: row[0] for row in rows}
            want = {
                str(n): name_of[label]
                for n, (label, _, _) in enumerate(sockets.resolve(socket, page), 1)
            }
            got = {n: name for name, nums in spec.pins.items() for n in nums}
            with self.subTest(slug=spec.slug):
                self.assertEqual(got, want)
            checked.append(spec.slug)
        self.assertEqual(
            sorted(checked),
            [
                "adafruit-max98357a-socket",
                "adafruit-pca9685-socket",
                "adafruit-tca9548a-socket",
                "cjmcu-2317-socket",
                "gy-521",
                "sparkfun-tb6612fng-socket",
            ],
        )

    def test_the_robocar_carrier_entries(self):
        idc = registry.load("idc-2x07-xiao-cable")
        self.assertEqual(idc.pins["5V"], ("1", "14"))
        self.assertEqual(idc.pins["GND"], ("2", "13"))
        self.assertEqual(idc.no_connect, ())
        # Reversal-safe: a plug rotated 180 degrees takes pin n to 15 - n, and
        # each such pair is one supply, two XIAO outputs, I2C, or TX and the
        # one XIAO input (D3): TX then drives the pack divider's 18 kOhm and
        # 100 nF, and D3 reads the open UART tap.
        by_pin = {n: name for name, nums in idc.pins.items() for n in nums}
        outputs = {"D0", "D1", "D2", "D8", "D9", "D10"}
        for n in range(1, 8):
            pair = {by_pin[str(n)], by_pin[str(15 - n)]}
            with self.subTest(pins=(n, 15 - n)):
                self.assertTrue(
                    len(pair) == 1
                    or pair <= outputs
                    or pair == {"D4", "D5"}
                    or pair == {"D6", "D3"},
                    pair,
                )
        self.assertEqual(idc.lcsc, "")
        ldo = registry.load("ams1117-3.3")
        self.assertEqual((ldo.value, ldo.lcsc), ("AMS1117-3.3", "C6186"))
        mux = registry.load("adafruit-tca9548a-socket")
        for wired in ("RST", "SD0", "SC0", "SD1", "SC1", "SD3", "SC3", "SD4", "SC4"):
            self.assertNotIn(wired, mux.no_connect)

    def test_the_2x8_cable_is_reversal_safe_and_carries_the_power_latch(self):
        # The 16-way cable of the socketed carrier (ADR-038, #1270). A plug
        # rotated 180 degrees takes pin n to 17 - n; each such pair is one
        # supply, two XIAO outputs, I2C, or the one XIAO input (D3, the pack
        # divider) against the unconnected pin.
        idc = registry.load("idc-2x08-xiao-cable")
        self.assertEqual(idc.pins["5V"], ("1", "16"))
        self.assertEqual(idc.pins["GND"], ("2", "15"))
        self.assertEqual(idc.no_connect, ("NC",))
        by_pin = {n: name for name, nums in idc.pins.items() for n in nums}
        self.assertEqual(sorted(by_pin, key=int), [str(n) for n in range(1, 17)])
        outputs = {"D0", "D1", "D2", "D6", "D7", "D8", "D9", "D10"}
        for n in range(1, 9):
            pair = {by_pin[str(n)], by_pin[str(17 - n)]}
            with self.subTest(pins=(n, 17 - n)):
                self.assertTrue(
                    len(pair) == 1
                    or pair <= outputs
                    or pair == {"D4", "D5"}
                    or pair == {"D3", "NC"},
                    pair,
                )
        # Every XIAO pad the 2x7 cable carries is still carried.
        old = registry.load("idc-2x07-xiao-cable")
        self.assertLessEqual(set(old.pins), set(idc.pins))
        self.assertEqual(set(idc.pins) - set(old.pins), {"D7", "NC"})

    def test_every_entry_says_where_its_pin_order_came_from(self):
        for spec in registry.load_all():
            with self.subTest(slug=spec.slug):
                self.assertTrue(spec.source.strip())

    def test_polarised_names(self):
        self.assertEqual(registry.polarised(registry.load("r0805")), [])
        self.assertEqual(registry.polarised(registry.load("b5819w")), ["K", "A"])
        self.assertEqual(registry.polarised(registry.load("battery-xt30")), ["+", "-"])
        self.assertEqual(
            registry.polarised(registry.load("zxmp4a16g")), ["G", "D", "S"]
        )
        # an RGB LED's "G" is green, not a gate
        self.assertEqual(registry.polarised(registry.load("rgb-led-header-1x04")), [])

    def test_c_polarized_convention_matches_the_symbol_graphic(self):
        """CONVENTIONS' "+" pin is the pin nearest the "+" drawn in the symbol."""
        block = symbols.load("Device:C_Polarized")
        segments = []
        for _, _, unit in symbols._drawn(block):
            for item in sexpr.children(unit):
                if sexpr.head(item)[0] != "polyline":
                    continue
                pts = [
                    (float(x), float(y))
                    for x, y in re.findall(r"\(xy (-?[\d.]+) (-?[\d.]+)\)", item)
                ]
                if len(pts) == 2:
                    segments.append(pts)
        horizontal = [s for s in segments if s[0][1] == s[1][1]]
        vertical = [s for s in segments if s[0][0] == s[1][0]]
        crosses = [
            ((h[0][0] + h[1][0]) / 2, h[0][1])
            for h in horizontal
            for v in vertical
            if math.isclose((h[0][0] + h[1][0]) / 2, v[0][0])
            and math.isclose((v[0][1] + v[1][1]) / 2, h[0][1])
        ]
        self.assertEqual(len(crosses), 1, "expected exactly one '+' mark")
        x, y = crosses[0]
        nearest = min(symbols.pins(block), key=lambda p: math.hypot(p.x - x, p.y - y))
        self.assertEqual(
            nearest.number, registry.CONVENTIONS["Device:C_Polarized"]["+"]
        )


class PinMapTests(unittest.TestCase):
    def setUp(self):
        self.spec = registry.load("seeed-xiao-rp2350-socket")
        self.pins = symbols.pins(symbols.load(self.spec.symbol))

    def test_board_dip_ccw(self):
        mapping = registry.pin_map(self.spec, parse_board_table(XIAO_BOARD), self.pins)
        self.assertEqual(mapping["D0"], ("1",))
        self.assertEqual(mapping["D6"], ("7",))
        self.assertEqual(mapping["D7"], ("8",))
        self.assertEqual(mapping["3V3"], ("12",))
        self.assertEqual(mapping["GND"], ("13",))
        self.assertEqual(mapping["5V"], ("14",))

    def test_a_mirrored_board_page_fails_the_pin_name_rule(self):
        page = XIAO_BOARD.read_text(encoding="utf-8")
        mirrored = re.sub(
            r"\| ([LR]) \|", lambda m: "| R |" if m.group(1) == "L" else "| L |", page
        )
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "xiao.md"
            path.write_text(mirrored, encoding="utf-8")
            with self.assertRaisesRegex(KicadError, "names pin"):
                registry.pin_map(self.spec, parse_board_table(path), self.pins)

    def test_esp32s3_socket_board_dip_ccw(self):
        spec = registry.load("seeed-xiao-esp32s3-socket")
        self.assertEqual((spec.pin_numbers, spec.pins), ("board-dip-ccw", {}))
        self.assertEqual(spec.symbol, "Seeed_XIAO:XIAO-ESP32-S3-Socket")
        self.assertEqual(spec.footprint, "Seeed_XIAO:XIAO-ESP32-S3-Socket")
        pins = symbols.pins(symbols.load(spec.symbol))
        mapping = registry.pin_map(spec, parse_board_table(XIAO_S3_BOARD), pins)
        self.assertEqual(mapping["5V"], ("14",))
        self.assertEqual(mapping["GND"], ("13",))
        self.assertEqual(mapping["3V3"], ("12",))
        self.assertEqual(mapping["D0"], ("1",))
        self.assertEqual(mapping["D10"], ("11",))

    def test_top_or_bottom_row_fails_naming_the_remedy(self):
        # board-dip-ccw numbers an L/R DIP; a T/B row has no place in it (#766).
        # parse_board_table admits only L/R today, so the row is built directly:
        # the guard is for a Board from any other reader.
        board = parse_board_table(XIAO_BOARD)
        top = dataclasses.replace(board.pins[0], name="VO+", side="T", pos=1)
        board = dataclasses.replace(board, pins=(*board.pins, top))
        with self.assertRaisesRegex(
            KicadError,
            r"seeed-xiao-rp2350-socket\.toml.*pin VO\+ is on side 'T'.*"
            r"board-dip-ccw.*explicit \[pins\]",
        ):
            registry.pin_map(self.spec, board, self.pins)

    def test_needs_a_board(self):
        with self.assertRaisesRegex(KicadError, "needs a board page"):
            registry.pin_map(self.spec, None, self.pins)

    def test_may_float(self):
        board = parse_board_table(XIAO_BOARD)
        self.assertTrue(registry.may_float(self.spec, board, "D1"))
        for power in ("GND", "5V", "3V3"):
            self.assertFalse(registry.may_float(self.spec, board, power), power)
        drv = registry.load("pololu-drv8825")
        self.assertTrue(registry.may_float(drv, None, "FAULT"))
        self.assertFalse(registry.may_float(drv, None, "STEP"))


class MutationTests(unittest.TestCase):
    """Each edit of a temp copy of an entry must fail, naming the cause."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        (self.root / registry.REGISTRY_REL).mkdir(parents=True)

    def spec(self, slug: str, body: str) -> registry.PartSpec:
        registry.entry_path(slug, self.root).write_text(body, encoding="utf-8")
        return registry.load(slug, self.root)

    def fails(
        self, slug: str, body: str, msg: str, vendored: Path = library.VENDORED
    ) -> None:
        with self.assertRaisesRegex(KicadError, msg):
            registry.validate(self.spec(slug, body), vendored)

    def test_unedited_copy_passes(self):
        for slug in registry.slugs():
            registry.validate(self.spec(slug, text(slug)))

    def test_missing_pin_number(self):
        self.fails(
            "pololu-drv8825",
            text("pololu-drv8825").replace("DIR = 16\n", ""),
            r"symbol pin\(s\) \['16'\] .* not mapped",
        )

    def test_duplicate_pin_number(self):
        self.fails(
            "pololu-drv8825",
            text("pololu-drv8825").replace("DIR = 16", "DIR = 15"),
            "pin 15 is mapped by both 'STEP' and 'DIR'",
        )

    def test_unknown_pin_number(self):
        self.fails(
            "r0805",
            text("r0805").replace("B = 2", "B = [2, 3]"),
            r"has no pin\(s\) \['3'\]",
        )

    def test_pin_with_no_footprint_pad(self):
        body = text("r0805").replace(
            '"Resistor_SMD:R_0805_2012Metric_Pad1.20x1.40mm_HandSolder"',
            '"MountingHole:MountingHole_3.2mm_M3"',
        )
        self.fails(
            "r0805",
            body,
            r"\[part\] footprint .* has no pad for symbol pin\(s\) \['1', '2'\]",
        )

    def test_unknown_no_connect_name(self):
        with self.assertRaisesRegex(
            KicadError, r"no_connect \['NOPE'\] not in \[pins\]"
        ):
            self.spec(
                "gy-521", text("gy-521").replace('["XDA", "XCL"]', '["XDA", "NOPE"]')
            )

    def test_pin_numbers_with_pins(self):
        body = text("seeed-xiao-rp2350-socket") + "\n[pins]\nD0 = 1\n"
        with self.assertRaisesRegex(KicadError, "mutually exclusive"):
            self.spec("seeed-xiao-rp2350-socket", body)

    def test_unvendored_symbol(self):
        self.fails(
            "r0805",
            text("r0805").replace('"Device:R"', '"Device:Crystal"'),
            "no symbol 'Crystal'|not vendored",
        )

    def test_unvendored_footprint(self):
        body = text("r0805").replace("Pad1.20x1.40mm_HandSolder", "Pad1.30x1.40mm")
        self.fails("r0805", body, "not vendored.*just kicad::vendor")

    def test_multi_unit_symbol(self):
        vendored = self.root / "lib"
        shutil.copytree(library.VENDORED, vendored)
        (vendored / "kicad-stock/symbols/Test.kicad_sym").write_text(
            DUAL, encoding="utf-8"
        )
        body = (
            text("r0805")
            .replace('"Device:R"', '"Test:DUAL"')
            .replace("A = 1\nB = 2", "IN1 = 1\nOUT2 = 2")
        )
        self.fails("r0805", body, "unit >= 2 or body style 2", vendored)

    def test_no_connect_type_pin_must_be_listed(self):
        vendored = self.root / "lib"
        shutil.copytree(library.VENDORED, vendored)
        nc = DUAL.replace(
            '\t\t(symbol "DUAL_2_1"\n\t\t\t(pin passive',
            '\t\t(symbol "DUAL_1_0"\n\t\t\t(pin no_connect',
        )
        nc = nc.replace('(symbol "DUAL_1_0"', '(symbol "DUAL_0_1"')
        (vendored / "kicad-stock/symbols/Test.kicad_sym").write_text(
            nc, encoding="utf-8"
        )
        body = (
            text("r0805")
            .replace('"Device:R"', '"Test:DUAL"')
            .replace("A = 1\nB = 2", "IN1 = 1\nOUT2 = 2")
        )
        self.fails("r0805", body, "'OUT2' is a no_connect pin", vendored)

    def test_unknown_keys(self):
        cases = {
            "[part]": text("r0805").replace("[part]\n", "[part]\ncolour = 'red'\n"),
            "top": text("r0805") + "\n[extra]\n",
            "[perfboard]": text("r0805") + 'colour = "red"\n',
        }
        for where, body in cases.items():
            with (
                self.subTest(where=where),
                self.assertRaisesRegex(KicadError, "unknown"),
            ):
                self.spec("r0805", body)

    def test_bad_values(self):
        cases = {
            'height = "raised"': ('height = "huge"', "height 'huge'"),
            "body = [-0.5, -0.6339, 5.752, 7.6339]": (
                "body = [1, 2, 3]",
                "body must be 4 numbers",
            ),
            'source = "': (
                'lcsc = "17414"\nsource = "',
                "lcsc '17414'",
            ),
        }
        for old, (new, msg) in cases.items():
            with self.subTest(new=new), self.assertRaisesRegex(KicadError, msg):
                self.spec("gy-521", text("gy-521").replace(old, new))
        with self.assertRaisesRegex(KicadError, "pin_numbers 'dip'"):
            self.spec(
                "seeed-xiao-rp2350-socket",
                text("seeed-xiao-rp2350-socket").replace('"board-dip-ccw"', '"dip"'),
            )
        with self.assertRaisesRegex(KicadError, r"\[part\] is required"):
            self.spec("r0805", "[pins]\n")
        with self.assertRaisesRegex(KicadError, r"\[pins\] is required"):
            self.spec("r0805", text("r0805").split("[pins]")[0])
        with self.assertRaisesRegex(KicadError, "no parts-registry entry"):
            registry.load("no-such-part", self.root)
        with self.assertRaisesRegex(KicadError, "not a parts-registry slug"):
            registry.load("../r0805", self.root)

    def test_perfboard_footprint_missing_a_symbol_pin(self):
        body = text("pololu-drv8825").replace(
            '[perfboard]\nheight = "raised"',
            "[perfboard]\n"
            'footprint = "Connector_PinHeader_2.54mm:PinHeader_1x04_P2.54mm_Vertical"\n'
            'height = "raised"',
        )
        self.fails(
            "pololu-drv8825",
            body,
            r"\[perfboard\] footprint .* no pad for symbol pin\(s\) \['5'",
        )

    # Polarity tripwire: each must fail, from its own proof.

    def test_swapped_xt30_fails_on_the_footprint_text(self):
        body = text("battery-xt30").replace('"-" = 1\n"+" = 2', '"-" = 2\n"+" = 1')
        self.assertNotEqual(body, text("battery-xt30"))
        self.fails("battery-xt30", body, r"prints '[+-]' beside pad")

    def test_swapped_schottky_fails_on_the_pin_name_rule(self):
        body = text("b5819w").replace("K = 1\nA = 2", "K = 2\nA = 1")
        self.fails(
            "b5819w",
            body,
            r"'K' maps to \['2'\], but Device:D_Schottky names pin\(s\) \['1'\] 'K'",
        )

    def test_swapped_electrolytic_fails_on_the_convention(self):
        body = text("cp-elec-6.3x7.7").replace('"+" = 1\n"-" = 2', '"+" = 2\n"-" = 1')
        self.fails(
            "cp-elec-6.3x7.7",
            body,
            r"Device:C_Polarized's '\+' is pin 1 \(registry.CONVENTIONS\)",
        )

    def test_swapped_mosfet_fails_on_the_pin_name_rule(self):
        """Drain and source swapped: the body diode conducts and every net check agrees."""
        body = text("zxmp4a16g").replace("D = 2\nS = 3", "D = 3\nS = 2")
        self.assertNotEqual(body, text("zxmp4a16g"))
        self.fails(
            "zxmp4a16g",
            body,
            r"'D' maps to \['3'\], but Transistor_FET:ZXMP4A16G names pin\(s\) \['2'\] 'D'",
        )

    def test_transistor_with_no_proof_fails(self):
        body = """\
[part]
name = "Transistor on a header"
source = "test"
symbol = "Connector_Generic:Conn_01x03"
footprint = "Connector_PinHeader_2.54mm:PinHeader_1x03_P2.54mm_Vertical"

[pins]
G = 1
D = 2
S = 3
"""
        self.fails("transistor-header", body, r"'G': polarity unproven")

    def test_polarised_entry_with_no_proof_fails(self):
        body = """\
[part]
name = "Polarised header"
source = "test"
symbol = "Connector_Generic:Conn_01x02"
footprint = "Connector_PinHeader_2.54mm:PinHeader_1x02_P2.54mm_Vertical"

[pins]
"+" = 1
"-" = 2
"""
        self.fails("polarised-header", body, r"'\+': polarity unproven")

    def test_stand_in_footprint_marks_must_agree(self):
        """A [perfboard] stand-in whose own "A" sits by the cathode pad fails."""
        vendored = self.root / "lib"
        shutil.copytree(library.VENDORED, vendored)
        do41 = (
            vendored / "kicad-stock/footprints/Diode_THT.pretty"
            "/D_DO-41_SOD81_P2.54mm_Vertical_AnodeUp.kicad_mod"
        )
        src = do41.read_text(encoding="utf-8")
        self.assertEqual(src.count("(at 4.64 0 0)"), 2)
        do41.write_text(src.replace("(at 4.64 0 0)", "(at -2.1 0 0)"), encoding="utf-8")
        self.fails(
            "b5819w", text("b5819w"), r"D_DO-41.* prints 'A' beside pad 1", vendored
        )


class TariffTests(unittest.TestCase):
    """`tariff` on an entry: customs code, origin, and how well they are known (#898)."""

    def parse(self, tariff: str) -> registry.PartSpec:
        entry = tomllib.loads(text("r0805"))
        entry["part"].pop("tariff", None)
        if tariff:
            entry["part"]["tariff"] = tomllib.loads(f"t = {tariff}")["t"]
        return registry.parse(entry, "r0805", Path("r0805.toml"))

    def test_optional(self):
        self.assertIsNone(self.parse("").tariff)

    def test_declared(self):
        got = self.parse('{ code = "853400", origin = "CN", basis = "declared" }')
        self.assertEqual(got.tariff, registry.TariffSpec("853400", "CN", "declared"))

    def test_guessed_may_stop_at_the_heading(self):
        for code in ("8533", "853321"):
            with self.subTest(code=code):
                got = self.parse(
                    f'{{ code = "{code}", origin = "CN", basis = "guessed" }}'
                )
                self.assertEqual(got.tariff, registry.TariffSpec(code, "CN", "guessed"))

    def test_rejects(self):
        for tariff, why in (
            ('"8533"', "expected a table"),
            ('{ origin = "CN", basis = "guessed" }', "'code' is required"),
            ('{ code = "8533", basis = "guessed" }', "'origin' is required"),
            ('{ code = "8533", origin = "CN" }', "'basis' is required"),
            ('{ code = 8533, origin = "CN", basis = "guessed" }', "code must be"),
            ('{ code = "85.33", origin = "CN", basis = "guessed" }', "4 or 6 digits"),
            ('{ code = "85332", origin = "CN", basis = "guessed" }', "4 or 6 digits"),
            ('{ code = "8534", origin = "CN", basis = "declared" }', "all 6 digits"),
            ('{ code = "8533", origin = "China", basis = "guessed" }', "origin"),
            ('{ code = "8533", origin = "CN", basis = "known" }', "basis"),
            (
                '{ code = "8533", origin = "CN", basis = "guessed", duty = 3 }',
                "unknown key",
            ),
        ):
            with (
                self.subTest(tariff=tariff),
                self.assertRaisesRegex(KicadError, why),
            ):
                self.parse(tariff)


class UserTextTests(unittest.TestCase):
    def test_xt30_marks(self):
        path = library.footprint_file(
            "Connector_AMASS:AMASS_XT30PW-M_1x02_P2.50mm_Horizontal"
        )
        marks = {t: (x, y) for t, x, y in footprints.user_texts(path)}
        self.assertEqual(marks["+"], (-8.0, 0.0))
        self.assertEqual(marks["-"], (3.0, 0.0))
        self.assertIn("${REFERENCE}", marks)


if __name__ == "__main__":
    unittest.main()
