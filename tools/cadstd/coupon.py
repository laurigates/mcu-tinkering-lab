"""The calibration coupon: measure a process's fits before trusting them.

Print a plate and its peg on the process and follow COUPON.md, beside this
file: what to try in each hole, and which value each reading sets. The front
row is a ladder of holes for the peg, which measures the fits; the back row
holds the hardware features.

    python -m cadstd.coupon <process> [out dir]   # just cadstd::coupon <process>

Imports build123d: not for tools/kicad or tools/hardware.
"""

from __future__ import annotations

import sys
from pathlib import Path

from build123d import Align, Box, Cylinder, Part, Pos, Rot, export_step, export_stl

from . import fits, grid, shapes
from .fasteners import M2, M3

PEG_D = 4.0  # the widest ladder hole (5.2) still leaves MIN_WALL to the edge
# Per-side gaps, front row. Up to 0.6: JLC3DP's gap for moving parts in MJF,
# which ADR-035 leaves open against the 0.5 in use.
LADDER = (0.05, 0.1, 0.15, 0.2, 0.3, 0.4, 0.5, 0.6)
THICKNESS = grid.PLATES[1]
SHANK = THICKNESS + 3.0  # the peg reaches through the plate
GRIP_D, GRIP_H = 8.0, 6.0  # to turn it by; over JLC3DP's 5 mm smallest MJF part
# The tap drill, and 0.2 wider: holes this small print undersize, by about
# 0.3 in JLC3DP's resin, whose smallest hole is 1.5.
M2_PILOTS = (M2.pilot, round(M2.pilot + 0.2, 2))
CORNER = 2.0  # chamfer legs at the smallest-gap corner, so the order reads
# Behind the back row: the M3 nut pocket's flats sit 2.9 from its centre, so
# a grid-sized plate leaves 1.85 mm there, under MIN_WALL.
BACK_MARGIN = 1.0


def plate(process: str) -> Part:
    """The coupon plate: the hole ladder in front (y 0), hardware behind (y 10)."""
    half = grid.PITCH / 2 - grid.EDGE_GAP
    body = Pos(-half, -half, 0) * Box(
        grid.plate_size(len(LADDER)),
        grid.plate_size(2) + BACK_MARGIN,
        THICKNESS,
        align=(Align.MIN, Align.MIN, Align.MIN),
    )
    through = THICKNESS + 2
    for (x, _), gap in zip(grid.points(len(LADDER), 1), LADDER, strict=True):
        body -= Pos(x, 0, -1) * shapes.bore(PEG_D + 2 * gap, through)
    # A rotated square on the corner cuts a chamfer with legs CORNER.
    body -= (
        Pos(-half, -half, -1)
        * Rot(0, 0, 45)
        * Box(
            CORNER * 2**0.5,
            CORNER * 2**0.5,
            through,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        )
    )

    for x, (_, cutter) in enumerate(back_row(process)):
        body -= Pos(x * grid.PITCH, grid.PITCH, 0) * cutter
    return body


def back_row(process: str) -> list[tuple[str, Part]]:
    """The hardware cutters, one per grid cell along the back row, labelled as
    COUPON.md lists them."""
    through = THICKNESS + 2
    pilot_depth = THICKNESS - fits.MIN_WALL + 1  # blind: a skin stays under it
    nut_z = THICKNESS - M3.nut_t

    def pilot(d: float) -> Part:
        return Pos(0, 0, fits.MIN_WALL) * shapes.bore(d, pilot_depth)

    row = [
        ("M3 clearance", Pos(0, 0, -1) * shapes.clearance_hole(M3, through)),
        ("M3 slot", Pos(0, 0, -1) * shapes.slot(M3, through)),
        (f"M3 pilot {M3.pilot}", pilot(M3.pilot)),
        *((f"M2 pilot {d}", pilot(d)) for d in M2_PILOTS),
        # The nut drops in from the top; its screw comes up through the plate.
        (
            "M3 nut pocket",
            Pos(0, 0, nut_z) * shapes.nut_pocket(M3, M3.nut_t + 1, process)
            + Pos(0, 0, -1) * shapes.clearance_hole(M3, through),
        ),
    ]
    # Through, so a long insert still seats in the 5 mm plate.
    inserts = fits.process(process).inserts
    row += [
        (
            f"{s.name} insert {inserts[s.name].hole}",
            Pos(0, 0, -1) * shapes.insert_hole(s, process, through),
        )
        for s in (M2, M3)
        if s.name in inserts
    ]
    if len(row) > len(LADDER):
        raise ValueError(f"back row has {len(row)} cells, the plate {len(LADDER)}")
    return row


def peg() -> Part:
    """The reference peg, standing on its grip: printed on the same process, so
    the ladder measures print against print, the fit printed assemblies have."""
    up = (Align.CENTER, Align.CENTER, Align.MIN)
    return Cylinder(GRIP_D / 2, GRIP_H, align=up) + Pos(0, 0, GRIP_H) * Cylinder(
        PEG_D / 2, SHANK, align=up
    )


def coupon(process: str) -> dict[str, Part]:
    return {"plate": plate(process), "peg": peg()}


def main(argv: list[str]) -> int:
    if not argv:
        print(__doc__)
        return 2
    process = argv[0]
    out = Path(argv[1]) if len(argv) > 1 else Path(__file__).parent / "output"
    out.mkdir(parents=True, exist_ok=True)
    for name, part in coupon(process).items():
        stem = out / f"coupon-{process}-{name}"
        export_stl(part, f"{stem}.stl")
        export_step(part, f"{stem}.step")
        print(f"{stem}.stl")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
