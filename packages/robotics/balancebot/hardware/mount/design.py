"""Rigid mount for the balancebot carrier: a plate between the board and the deck.

The carrier shifted on the chassis when the robot fell, and the IMU is on it
(#1268). The board screws to four bosses through its own M3 holes, into nuts
held in the plate's underside; the plate bolts to the deck with at least four M3
bolts whose heads sit in the plate, under the board. Nothing sticks out past
the board by more than the rim, and no joint depends on friction in the
direction a fall pushes.

The deck has not been measured. Until it is, `DECK_HOLES` is None and the plate
has round holes on the 10 mm grid (use the plate as the drill template) and
slots that run along the axle, for holes the deck already has. A slot never
runs fore and aft: a bolt could slide along it in a fall. With the deck's own
holes measured, list them in `DECK_HOLES` and rebuild: they replace the grid.

Frame: origin at the board's centre on the deck's top face, +X right, +Y
forward (board.toml's `forward = "-y"`), +Z up, mm. Board holes and outline
are read from the committed carrier layout, so they cannot drift from it. The
delivered boards (commit 8d18cd8d) have the same four holes and outline.
"""

from __future__ import annotations

import itertools
import re
import sys
from dataclasses import dataclass
from pathlib import Path

from build123d import (
    Align,
    Box,
    Cone,
    Cylinder,
    Part,
    Pos,
    export_step,
    export_stl,
)

HERE = Path(__file__).resolve().parent
sys.path[:0] = [
    str(HERE.parents[4] / "tools/mechanism"),
    str(HERE.parents[4] / "tools"),
]
from cadstd import MIN_WALL, hole, shapes  # noqa: E402
from cadstd.fasteners import M3  # noqa: E402
from mechanism.check import Body  # noqa: E402

PROCESS = "fdm"  # README: PETG on the home printer (cadstd, ADR-035)
PCB = HERE.parent / "carrier/balancebot-carrier/balancebot-carrier.kicad_pcb"

# --- The deck: measure these (README, "Measure") -------------------------------
# Centres of the deck holes to use, from the board's centre: (right, forward).
DECK_HOLES: list[tuple[float, float]] | None = None
DECK_T = 4.0  # estimate: deck thickness; sets the deck bolt's length only

# --- The board: measure these on the fitted board --------------------------------
BOARD_T = 1.6  # JLCPCB order
TAIL = 3.0  # estimate: longest solder tail or wire under the board

# --- The plate -------------------------------------------------------------------
PLATE_T = 5.0  # cadstd.grid.PLATES
STANDOFF = 4.0  # board underside above the plate: TAIL and 1 mm
RIM = 2.0  # past the board's edge, so the corner nut pockets keep their wall
BOSS_D = 8.0  # flush with the board's edge at the corner holes
BOSS_BASE_D = 11.0  # coned out toward the plate

NUT_DEPTH = M3.nut_t + 0.2  # the nut sits 0.2 inside the underside
BRIDGE = 0.2  # one print layer; see nut_pocket()

WASHER = (7.0, 0.5)  # M3, ISO 7089
RECESS_D = hole(WASHER[0], "slide", PROCESS)
RECESS_H = 2.0  # leaves a 3 mm floor under the washer

GRID = [(x, y) for y in (-20.0, 20.0) for x in (-30.0, -10.0, 10.0, 30.0)]
SLOTS = [(x, y) for y in (-10.0, 0.0, 10.0) for x in (-20.0, 20.0)]
SLOT_TRAVEL = 10.0  # each way along x

STOCK_LENGTHS = (8, 10, 12, 16, 20)  # M3 button heads, ISO 7380
MIN_ENGAGE = 2.0  # of the nut's 2.4: four threads
TIP_CLEAR = 0.3  # screw tip above the deck, or it lifts the plate


@dataclass(frozen=True)
class Board:
    size: tuple[float, float]
    holes: list[tuple[float, float]]  # from the centre, +y forward


def read_board(path: Path = PCB) -> Board:
    """The outline and M3 holes of a carrier's .kicad_pcb (KiCad's y is down)."""
    text = path.read_text()
    edge = re.search(
        r"\(gr_rect\s+\(start ([\d.-]+) ([\d.-]+)\)\s+\(end ([\d.-]+) ([\d.-]+)\)"
        r'(?:(?!\(gr_).)*?\(layer "Edge\.Cuts"\)',
        text,
        re.S,
    )
    at = re.findall(
        r'\(footprint "MountingHole:[^"]*_M3".*?\n\t\t\(at ([\d.-]+) ([\d.-]+)',
        text,
        re.S,
    )
    if edge is None or not at:
        raise ValueError(f"no rectangular outline or no M3 mounting holes in {path}")
    x0, y0, x1, y1 = (float(v) for v in edge.groups())
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    return Board(
        size=(x1 - x0, y1 - y0),
        holes=[(float(x) - cx, cy - float(y)) for x, y in at],
    )


BOARD = read_board()
PLATE = (BOARD.size[0] + 2 * RIM, BOARD.size[1] + 2 * RIM)

# The holes the plate offers a deck; a measured pattern is the deck's, not ours.
GRID_HOLES = {} if DECK_HOLES else {"mount_plate": [*GRID, *SLOTS]}

# The joint is where the slotted bolts sit: both ends of the slots and the middle.
JOINTS = ("slot",)
SWEEP = [(-SLOT_TRAVEL,), (0.0,), (SLOT_TRAVEL,)]
REST = (0.0,)
SHOWCASE_POSES: list = []


def board_screw_length(standoff: float = STANDOFF) -> int:
    """The stock M3 length that fills the nut and stops short of the deck."""
    stack = BOARD_T + standoff + PLATE_T
    for n in STOCK_LENGTHS:
        if stack - NUT_DEPTH + MIN_ENGAGE <= n + 1e-9 and n + TIP_CLEAR <= stack + 1e-9:
            return n
    raise ValueError(
        f"no stock M3 length fits a {standoff} mm standoff: it needs "
        f"{stack - NUT_DEPTH + MIN_ENGAGE:.1f} to {stack - TIP_CLEAR:.1f} mm"
    )


def deck_bolt_length(deck_t: float = DECK_T) -> int:
    """Shortest stock length through washers, plate, deck and a 4 mm nyloc nut."""
    need = PLATE_T - RECESS_H + deck_t + 2 * WASHER[1] + 4.0
    return next(n for n in STOCK_LENGTHS if n >= need)


def check_deck_holes(pts: list[tuple[float, float]]) -> None:
    """Refuse a measured pattern the plate cannot carry, saying which hole."""
    if len(pts) < 3:
        raise ValueError("use at least 3 deck holes (4 if the deck has them)")
    r = RECESS_D / 2
    for x, y in pts:
        if abs(x) + r + MIN_WALL > PLATE[0] / 2 or abs(y) + r + MIN_WALL > PLATE[1] / 2:
            raise ValueError(f"deck hole ({x}, {y}) is too near the plate's edge")
        for bx, by in BOARD.holes:
            if ((x - bx) ** 2 + (y - by) ** 2) ** 0.5 < r + BOSS_BASE_D / 2:
                raise ValueError(f"deck hole ({x}, {y}) runs into a board screw's boss")
    for (ax, ay), (bx, by) in itertools.combinations(pts, 2):
        if ((ax - bx) ** 2 + (ay - by) ** 2) ** 0.5 < RECESS_D + MIN_WALL:
            raise ValueError(f"deck holes ({ax}, {ay}) and ({bx}, {by}) are too close")


_UP = (Align.CENTER, Align.CENTER, Align.MIN)


def cyl(d: float, z0: float, z1: float, x: float = 0.0, y: float = 0.0) -> Part:
    return Pos(x, y, z0) * Cylinder(d / 2, z1 - z0, align=_UP)


def nut_pocket() -> Part:
    """An M3 nut pocket open at z 0, whose roof prints without support.

    The bore starts in the middle of the roof, where a slicer would lay loose
    strands. Two one-layer steps give every strand two ends: first a strip as
    wide as the bore, bridged the short way, then a square across the strip.
    """
    af = hole(M3.nut_af, "close", PROCESS)
    c = M3.clearance
    return (
        shapes.nut_pocket(M3, NUT_DEPTH, PROCESS)
        + Pos(0, 0, NUT_DEPTH) * Box(c, af, BRIDGE, align=_UP)
        + Pos(0, 0, NUT_DEPTH + BRIDGE) * Box(c, c, BRIDGE, align=_UP)
    )


def mount_plate(deck_holes: list[tuple[float, float]] | None = DECK_HOLES) -> Part:
    """The one printed part, underside down."""
    top = PLATE_T + STANDOFF
    p = Box(*PLATE, PLATE_T, align=_UP)
    for x, y in BOARD.holes:
        boss = Pos(x, y, PLATE_T) * Cone(
            BOSS_BASE_D / 2, BOSS_D / 2, STANDOFF / 2, align=_UP
        )
        # The cone stays inside the plate's rim.
        p += boss & (Pos(0, 0, PLATE_T) * Box(*PLATE, STANDOFF, align=_UP))
        p += cyl(BOSS_D, PLATE_T, top, x, y)
    for x, y in BOARD.holes:
        p -= cyl(M3.clearance, -1, top + 1, x, y)
        p -= Pos(x, y, 0) * nut_pocket()

    floor = PLATE_T - RECESS_H
    if deck_holes:
        check_deck_holes(deck_holes)
    for x, y in deck_holes or GRID:
        p -= cyl(M3.clearance, -1, PLATE_T + 1, x, y)
        p -= cyl(RECESS_D, floor, PLATE_T + 1, x, y)
    for x, y in [] if deck_holes else SLOTS:
        p -= Pos(x, y, -1) * shapes.slot(M3, PLATE_T + 2, SLOT_TRAVEL)
        for dx in (-SLOT_TRAVEL, SLOT_TRAVEL):
            p -= cyl(RECESS_D, floor, PLATE_T + 1, x + dx, y)
        p -= Pos(x, y, floor) * Box(2 * SLOT_TRAVEL, RECESS_D, PLATE_T, align=_UP)
    return p


def printed_parts() -> dict[str, Part]:
    return {"mount_plate": mount_plate()}


# --- Stand-ins -------------------------------------------------------------------
def board() -> Part:
    """The PCB, and a keep-out for the tails and wires under it."""
    z = PLATE_T + STANDOFF
    p = Pos(0, 0, z) * Box(*BOARD.size, BOARD_T, align=_UP)
    tails = Pos(0, 0, z - TAIL) * Box(*BOARD.size, TAIL, align=_UP)
    for x, y in BOARD.holes:
        p -= cyl(3.2, z - 1, z + BOARD_T + 1, x, y)
        tails -= cyl(BOSS_BASE_D, z - TAIL - 1, z + 0.01, x, y)
    return p + tails


def board_screw(x: float, y: float) -> Part:
    z = PLATE_T + STANDOFF + BOARD_T
    d, h = M3.button_head
    return cyl(d, z, z + h, x, y) + cyl(M3.d, z - board_screw_length(), z, x, y)


def nut(x: float, y: float) -> Part:
    z = NUT_DEPTH - M3.nut_t
    return Pos(x, y, z) * shapes.hex_prism(M3.nut_af, M3.nut_t) - cyl(
        M3.d, z - 1, NUT_DEPTH + 1, x, y
    )


def deck_bolt(x: float, y: float) -> Part:
    """Button head and washer in the recess; washer and nyloc under the deck."""
    z = PLATE_T - RECESS_H
    d, h = M3.button_head
    wd, wt = WASHER
    return (
        cyl(wd, z, z + wt, x, y)
        + cyl(d, z + wt, z + wt + h, x, y)
        + cyl(M3.d, z + wt - deck_bolt_length(), z + wt, x, y)
        + cyl(wd, -DECK_T - wt, -DECK_T, x, y)
        + Pos(x, y, -DECK_T - wt - 4.0) * shapes.hex_prism(M3.nut_af, 4.0)
    )


def deck(bolts: list[tuple[float, float]]) -> Part:
    p = Pos(0, 0, -DECK_T) * Box(PLATE[0] + 30, PLATE[1] + 30, DECK_T, align=_UP)
    for x, y in bolts:
        p -= cyl(M3.clearance, -DECK_T - 1, 1, x, y)
    return p


def bolts_at(slot: float) -> list[tuple[float, float]]:
    """Every deck position in use: the measured holes, or grid and slots."""
    if DECK_HOLES:
        return list(DECK_HOLES)
    return [*GRID, *[(x + slot, y) for x, y in SLOTS]]


def assembly(slot: float = 0.0) -> list[Body]:
    bolts = bolts_at(slot)
    return [
        Body("deck", deck(bolts), "deck"),
        *[
            Body(f"deck_bolt_{i}", deck_bolt(*b), "deck_bolts")
            for i, b in enumerate(bolts)
        ],
        *[Body(f"nut_{i}", nut(*h), "nuts") for i, h in enumerate(BOARD.holes)],
        Body(
            "mount_plate", mount_plate(), "mount_plate", printed=True, colour="#d9822b"
        ),
        Body("board", board(), "board"),
        *[
            Body(f"board_screw_{i}", board_screw(*h), "board_screws")
            for i, h in enumerate(BOARD.holes)
        ],
    ]


def write_stl(part: Part, path: Path) -> None:
    export_stl(part, str(path), tolerance=0.02, angular_tolerance=0.3)


def main() -> None:
    for name, part in printed_parts().items():
        export_step(part, str(HERE / f"{name}.step"), write_pcurves=False)
        write_stl(part, HERE / f"{name}.stl")
        s = part.bounding_box().size
        print(
            f"{name}: {part.volume / 1000:.2f} cm3, {s.X:.1f} x {s.Y:.1f} x {s.Z:.1f} mm"
        )
    print(f"board screws: M3 x {board_screw_length()}")
    print(f"deck bolts: M3 x {deck_bolt_length()} for a {DECK_T} mm deck")
    print(f"board underside {PLATE_T + STANDOFF:.1f} mm above the deck")


if __name__ == "__main__":
    main()
