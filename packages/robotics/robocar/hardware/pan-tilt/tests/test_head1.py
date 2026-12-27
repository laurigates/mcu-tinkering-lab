"""common/head1.py against the committed boards that carry a head 1.

    PYTHONPATH=tools python3 -m unittest \
        packages/robotics/robocar/hardware/pan-tilt/tests/test_head1.py

Stdlib only (pre-commit hook ``pan-tilt-head``).
"""

import importlib.util
import math
import re
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[6]
ROBOCAR = ROOT / "packages/robotics/robocar"
sys.path.insert(0, str(ROOT / "tools"))

from kicad import boardcheck, sexpr  # noqa: E402

_spec = importlib.util.spec_from_file_location(
    "head1", Path(__file__).resolve().parents[1] / "common" / "head1.py"
)
head1 = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(head1)

HEAD_PANEL = ROBOCAR / "head/hardware/carrier/robocar-head/robocar-head.kicad_pcb"
INTEGRATED = (
    ROBOCAR / "integrated/hardware/carrier/robocar-integrated-carrier"
    "/robocar-integrated-carrier.kicad_pcb"
)
# Head 1's top-left corner on each board (KiCad page mm). The panel's is its
# outline's origin; on the integrated carrier head 1 starts at x 64.5.
CORNER = {HEAD_PANEL: (100.0, 100.0), INTEGRATED: (164.5, 100.0)}


def _at(block: str) -> tuple[float, float, float]:
    m = re.match(
        r"\(at ([-\d.]+) ([-\d.]+)(?: ([-\d.]+))?\)", sexpr.child(block, "at").strip()
    )
    return float(m[1]), float(m[2]), float(m[3] or 0)


class Board:
    """The parts of one board, positions in head1's (y, z) frame."""

    def __init__(self, path: Path):
        self.corner = CORNER[path]
        self.text = path.read_text()
        self.parts = {
            boardcheck.parse_footprint(b).ref: b
            for _, _, b in boardcheck.footprint_blocks(self.text)
        }

    def yz(self, x: float, y: float) -> tuple[float, float]:
        cx, cy = self.corner
        return x - cx - head1.HEAD_SIZE / 2, head1.HEAD_SIZE - (y - cy)

    def place(self, ref: str) -> tuple[float, float]:
        x, y, _ = _at(self.parts[ref])
        return self.yz(x, y)

    def layer(self, ref: str) -> str:
        return sexpr.head(sexpr.child(self.parts[ref], "layer"))[1]

    def pads(self, ref: str) -> list[tuple[float, float]]:
        x, y, deg = _at(self.parts[ref])
        c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
        out = []
        for child in sexpr.children(self.parts[ref]):
            if sexpr.head(child)[0] == "pad":
                px, py, _ = _at(child)
                out.append(self.yz(x + px * c + py * s, y - px * s + py * c))
        return out


def centre(points):
    ys, zs = zip(*points, strict=True)
    return (min(ys) + max(ys)) / 2, (min(zs) + max(zs)) / 2


class Head1MatchesTheBoards(unittest.TestCase):
    def close(self, got, want):
        self.assertEqual(len(got), len(want))
        for g, w in zip(sorted(got), sorted(want), strict=True):
            for a, b in zip(g, w, strict=True):
                self.assertAlmostEqual(a, b, places=2, msg=f"board {g}, head1.py {w}")

    def test_holes_and_xiao(self):
        for path in CORNER:
            with self.subTest(path.stem):
                b = Board(path)
                self.close([b.place("H5"), b.place("H6")], head1.HEAD_HOLES_YZ)
                self.close([centre(b.pads("U1"))], [head1.XIAO_CENTRE_YZ])
                self.close(b.pads("U1"), head1.SOCKET_PINS_YZ)
                self.assertEqual(b.layer("U1"), "F.Cu")

    def test_ribbon_header(self):
        for path, want, ways in (
            (HEAD_PANEL, head1.J2_CENTRE_YZ, head1.J2_WAYS),
            (INTEGRATED, head1.J2_INTEGRATED_CENTRE_YZ, head1.J2_INTEGRATED_WAYS),
        ):
            with self.subTest(path.stem):
                b = Board(path)
                self.assertEqual(len(b.pads("J2")), ways)
                self.close([centre(b.pads("J2"))], [want])
                self.assertEqual(b.layer("J2"), "B.Cu")

    def test_panel_width_is_the_head(self):
        text = Board(HEAD_PANEL).text
        edges = [
            b
            for _, b in sexpr.top_level_blocks(text, "\t")
            if sexpr.head(b)[0].startswith("gr_") and '(layer "Edge.Cuts")' in b
        ]
        xs = [
            float(x)
            for b in edges
            for x in re.findall(r"\((?:start|end) ([-\d.]+) ", b)
        ]
        self.assertAlmostEqual(max(xs) - min(xs), head1.HEAD_SIZE, places=2)

    def test_the_plugs_fit_the_keepout(self):
        """Both plugs' bodies, by Adam Tech's length, inside J2_KEEPOUT."""
        y0 = head1.J2_CENTRE_YZ[0] - head1.J2_KEEPOUT[1] / 2
        y1 = head1.J2_CENTRE_YZ[0] + head1.J2_KEEPOUT[1] / 2
        for path in CORNER:
            with self.subTest(path.stem):
                ys = [y for y, _ in Board(path).pads("J2")]
                self.assertLess(y0, min(ys) - head1.PLUG_OVER_PINS / 2)
                self.assertGreater(y1, max(ys) + head1.PLUG_OVER_PINS / 2)

    def test_the_14_way_ribbon_lies_inside_the_16_way(self):
        def span(centre_y, ways):
            half = ways * head1.RIBBON_PITCH / 2
            return centre_y - half, centre_y + half

        a0, a1 = span(head1.J2_CENTRE_YZ[0], head1.J2_WAYS)
        b0, b1 = span(head1.J2_INTEGRATED_CENTRE_YZ[0], head1.J2_INTEGRATED_WAYS)
        self.assertLessEqual(a0, b0)
        self.assertGreaterEqual(a1, b1)


if __name__ == "__main__":
    unittest.main()
