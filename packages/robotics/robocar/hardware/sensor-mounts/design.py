"""Robocar sensor mounts: floor sensors (#1010, #1033) and rangefinders.

One foot bolts to the chassis plate at its edge; a slider clamps to the foot's
upright leg and carries one sensor. Every slider fits every foot:

- `foot`: stands on top of the chassis plate, its leg going up, so nothing of
  it hangs towards the floor. Four slots along X take any two chassis holes
  10, 20 or 30 mm apart and set how far the leg sits ahead of the plate edge.
  The leg offers a 4 x 2 grid of M3 holes (ADR-035) with captive nuts.
- `foot_narrow`: the same, two holes wide, for the middle of the plate.
- `tof_slider_left`, `tof_slider_right`: a VL53L4CD breakout (Adafruit 5396),
  face down, 15 mm outboard of its slider so it sits in front of the tyre
  (ADR-040). Mirror images.
- `reflective_slider`: a TCRT5000-size reflective sensor, face down, about
  5 mm above the floor (the interim fit in docs/firmware/cliff-sensors.md).
- `ranger_slider`: an RCWL-1601, facing out. 3 mm thick, so it can share a
  foot with another slider under the same screws.

Nobody has measured the chassis. The plate's height, edge and holes are ranges
here (PLATE_TOP, REACH), and the clash gate sweeps both ends of each. README.md
lists what to measure.

Frames, mm. A slider is built with its back face on x = 0, +X outward, z = 0 at
the sensor's face (floor sensors) or at the lower clamp screw (rangefinder). A
foot has the leg's outer face on x = 0 and the plate's top at z = 0. World: the
plate's front edge at x = 0, +X forward, +Y left, the floor at z = 0.

Run `python design.py` to write <part>.step and .stl next to this file.
"""

from __future__ import annotations

import functools
import math
from pathlib import Path

from build123d import (
    Align,
    Box,
    Cone,
    Cylinder,
    Part,
    Plane,
    Polygon,
    Pos,
    Rot,
    SlotCenterToCenter,
    export_step,
    export_stl,
    extrude,
    mirror,
)
from cadstd import fit, grid, hole
from cadstd.fasteners import M2, M3
from cadstd.shapes import bore, clearance_hole, hex_prism, nut_pocket, pilot_hole
from mechanism.check import Body

HERE = Path(__file__).resolve().parent
PROCESS = "fdm"

MIN, CEN, MAX = Align.MIN, Align.CENTER, Align.MAX

# --------------------------------------------------------------------------
# The chassis: every figure is an ESTIMATE. The first two are ranges the parts
# adjust over; the rest only place stand-ins.
# --------------------------------------------------------------------------
PLATE_TOP = (28.0, 68.0)  # top of the chassis plate above the floor
REACH = (0.0, 20.0)  # leg's outer face ahead of the plate's edge
PLATE_T = 3.0  # the usual acrylic plate
PLATE_W = 100.0  # plate width between the wheels
BOLT_INSET = 12.0  # chassis bolts' distance from the plate edge, for full REACH
# From simulation/src/robocar_sim/plant.yaml, themselves estimates.
WHEEL_D = 65.0
WHEEL_W = 26.0
TRACK = 130.0
AXLE_BEHIND_EDGE = 50.0  # front_overhang_cm 11 less half of wheelbase_cm 12

# --------------------------------------------------------------------------
# The sensors.
# --------------------------------------------------------------------------
# Adafruit 5396, read from its Eagle file (docs/reference/boards/
# adafruit-vl53l4cd.md, "Source"): Dimension layer, elements U$30/31/33/34, U1.
TOF_BOARD = (25.40, 17.78)
TOF_HOLES = (20.32, 12.70)  # between centres; the sensor is at the middle
TOF_PCB_T = 1.6  # estimate
TOF_SENSOR_H = 1.0  # VL53L4CD module height above the board
TOF_CONN_H = 3.0  # STEMMA QT connector above the board, estimate
TOF_PLUG = 8.0  # STEMMA QT plug and lead bend past the short edge, estimate
TOF_FOV_HALF = 12.5  # half the 25 degree exclusion cone, DS13812 Table 16
TOF_HEIGHT = 30.0  # sensor face above the floor, where the slots allow it

# Vishay TCRT5000: 10.2 x 5.8 x 7 mm. The salvaged parts are unmarked and only
# look like it, so these are ESTIMATES for them.
REFL_BODY = (10.2, 5.8, 7.0)  # along Y, along X, height
REFL_HEIGHT = 5.0  # face above the floor, cliff-sensors.md's starting point
REFL_HEIGHTS = (3.0, 10.0)  # what the slot must reach at any PLATE_TOP

# RCWL-1601 (docs/reference/boards/rcwl-1601.md): outline from the listing. The
# corner holes are unverified on the fitted board, so nothing here uses them.
RANGER_BOARD = (40.0, 18.0)
RANGER_PCB_T = 1.6  # estimate
RANGER_CAN = (16.0, 12.0, 24.0)  # diameter, height, pitch: estimates
RANGER_BACK = 4.0  # SMD parts and header body behind the board, estimate
RANGER_BEAM_HALF = 15.0  # estimate

# --------------------------------------------------------------------------
# The parts.
# --------------------------------------------------------------------------
THIN, THICK = grid.PLATES
COLS = (-15.0, -5.0, 5.0, 15.0)  # leg holes across, grid pitch
NARROW_COLS = (-5.0, 5.0)
SLIDER_COLS = (-5.0, 5.0)
ROWS = (11.0, 21.0)  # leg holes above the plate's top
LEG_H = 26.5
SLIDER_W = grid.plate_size(2)
NUT_DEPTH = M3.nut_t + 0.2
RIB_T = 2.5  # between the foot's slots: clears a 7 mm washer in either
HEAD_R = M3.button_head[0] / 2

SLOT_BACK = BOLT_INSET + REACH[1]  # bolt centre at full reach
FOOT_L = SLOT_BACK + M3.clearance / 2 + 3.3

# VL53L4CD slider
TOF_BAR_H = 2.5  # room behind the board for header solder tails
TOF_BAR_W = 5.7
TOF_CX = THICK + 1.0 + TOF_BOARD[1] / 2  # sensor ahead of the slider's back
TOF_SHELF_Z = TOF_SENSOR_H + TOF_PCB_T + TOF_BAR_H  # shelf underside
TOF_SHELF_T = THIN
TOF_RIB_H = 10.0
TOF_RIB_Y = 6.0  # from the shelf's middle: clear of the board screws' pilots
TOF_OUT = 15.0  # sensor outboard of the slider's middle
TOF_SLOT = (22.0, 64.5)  # clamp screw centres, above the sensor's face

# reflective slider
REFL_SKIRT = 1.5  # the pocket's rim below the sensor's face: side shield
REFL_WALL = 2.5
REFL_FRONT = 4.0  # takes the M2 clamp screw's thread
REFL_LEDGE = 2.0
REFL_LIP = 1.0  # ledge over each short end of the body
REFL_POCKET = tuple(hole(v, "slide", PROCESS) for v in REFL_BODY[:2])
REFL_CX = THICK + REFL_WALL + REFL_POCKET[1] / 2
REFL_SLOT = (29.0, 86.0)

# rangefinder slider
RANGER_SLOT = (-5.0, 15.0)
RANGER_CZ = 31.0  # board centre above the lower clamp screw
RANGER_CLAMP_Y = 17.0
RANGER_CLAMP_OFF = 1.8  # screw centre past the board's long edge
RANGER_PAD_OUT = RANGER_CLAMP_OFF + M3.pilot / 2 + 2.2
RANGER_WALL = 2.3

GRID_HOLES = {
    "foot": [(y, z) for z in ROWS for y in COLS],
    "foot_narrow": [(y, z) for z in ROWS for y in NARROW_COLS],
    "tof_slider_left": [(y, 0.0) for y in SLIDER_COLS],
    "tof_slider_right": [(y, 0.0) for y in SLIDER_COLS],
    "reflective_slider": [(y, 0.0) for y in SLIDER_COLS],
    "ranger_slider": [(y, 0.0) for y in SLIDER_COLS],
}

_X = Rot(0, 90, 0)  # a +Z cutter pointing along +X


def _slab(x0, x1, y0, y1, z0, z1) -> Part:
    return Pos(x0, y0, z0) * Box(x1 - x0, y1 - y0, z1 - z0, align=(MIN, MIN, MIN))


def _rib(points, y: float, t: float) -> Part:
    """An XZ polygon, `t` thick, centred on `y`."""
    face = Plane.XZ * Polygon(*points, align=None)
    return Pos(0, y, 0) * extrude(face, t / 2, both=True)


def _strip(t: float, z0: float, z1: float, slot: tuple[float, float]) -> Part:
    """The slider's plate with its two clamp slots along Z."""
    part = _slab(0, t, -SLIDER_W / 2, SLIDER_W / 2, z0, z1)
    lo, hi = slot
    for y in SLIDER_COLS:
        profile = Plane.YZ * Pos(y, (lo + hi) / 2) * Rot(0, 0, 90)
        cut = extrude(profile * SlotCenterToCenter(hi - lo, M3.clearance), t + 2)
        part -= Pos(-1, 0, 0) * cut
    return part


@functools.cache
def foot(cols: tuple[float, ...] = COLS) -> Part:
    half = len(cols) * grid.PITCH / 2
    part = _slab(-FOOT_L, 0, -half, half, 0, THICK)
    part += _slab(-THICK, 0, -half, half, 0, LEG_H)
    # Ribs run between slots, so a washer still fits beside them.
    for y in (0.0,) if len(cols) == 2 else (-grid.PITCH, grid.PITCH):
        part += _rib(
            [(-THICK, THICK), (-FOOT_L + 8, THICK), (-THICK, LEG_H - 2)], y, RIB_T
        )
    mid = -(BOLT_INSET + SLOT_BACK) / 2
    for y in cols:
        part -= Pos(mid, y, -1) * extrude(
            SlotCenterToCenter(SLOT_BACK - BOLT_INSET, M3.clearance), THICK + 2
        )
        for z in ROWS:
            part -= Pos(-THICK - 1, y, z) * _X * clearance_hole(M3, THICK + 2)
            part -= Pos(-THICK, y, z) * _X * nut_pocket(M3, NUT_DEPTH, PROCESS)
    return part


@functools.cache
def tof_slider(side: int = 1) -> Part:
    """`side` 1 is the left one (+Y outboard), -1 its mirror image."""
    z0, z1 = TOF_SHELF_Z, TOF_SHELF_Z + TOF_SHELF_T
    front = TOF_CX + TOF_HOLES[1] / 2 + TOF_BAR_W / 2
    half = TOF_HOLES[0] / 2 + TOF_BAR_W / 2
    y0, y1 = TOF_OUT - half, TOF_OUT + half
    part = _strip(THICK, z0, TOF_SLOT[1] + 6, TOF_SLOT)
    part += _slab(0, THICK, -SLIDER_W / 2, y1, z0, z1 + TOF_RIB_H)
    part += _slab(0, front, y0, y1, z0, z1)
    for s in (-1, 1):
        y = TOF_OUT + s * TOF_HOLES[0] / 2
        # A bar, not two bosses: it prints without support, back face down.
        part += _slab(
            0, front, y - TOF_BAR_W / 2, y + TOF_BAR_W / 2, z0 - TOF_BAR_H, z1
        )
        rib = [(THICK, z1), (front - 2, z1), (THICK, z1 + TOF_RIB_H)]
        part += _rib(rib, TOF_OUT + s * TOF_RIB_Y, RIB_T)
        for x in (-TOF_HOLES[1] / 2, TOF_HOLES[1] / 2):
            part -= Pos(TOF_CX + x, y, z0 - TOF_BAR_H - 1) * pilot_hole(M2, 12)
    return part if side == 1 else mirror(part, about=Plane.XZ)


@functools.cache
def reflective_slider() -> Part:
    ly, lx = REFL_POCKET
    half = ly / 2 + REFL_WALL
    top = REFL_BODY[2]
    front = REFL_CX + lx / 2 + REFL_FRONT
    part = _strip(THICK, -REFL_SKIRT, REFL_SLOT[1] + 6, REFL_SLOT)
    part += _slab(0, front, -half, half, -REFL_SKIRT, top + REFL_LEDGE)
    x0, x1 = REFL_CX - lx / 2, REFL_CX + lx / 2
    part -= _slab(x0, x1, -ly / 2, ly / 2, -REFL_SKIRT - 1, top)
    lip = REFL_BODY[0] / 2 - REFL_LIP
    part -= _slab(x0, x1, -lip, lip, 0, top + REFL_LEDGE + 1)
    part -= Pos(x1 - 1, 0, top / 2) * _X * pilot_hole(M2, REFL_FRONT + 2)
    return part


@functools.cache
def ranger_slider() -> Part:
    w, h = RANGER_BOARD
    inner = w / 2 + fit("slide", PROCESS)
    half = inner + RANGER_WALL
    zb, zt = RANGER_CZ - h / 2, RANGER_CZ + h / 2
    face = THIN + RANGER_BACK  # the board's back
    part = _strip(THIN, RANGER_SLOT[0] - 6, zt, RANGER_SLOT)
    part += _slab(0, THIN, -half, half, zb - RANGER_PAD_OUT, zt + RANGER_PAD_OUT)
    for side in (-1, 1):
        a, b = sorted((side * (w / 2 - 6.5), side * half))
        part += _slab(0, face, a, b, zb - RANGER_PAD_OUT, zb + 3)
        part += _slab(0, face, a, b, zt - 3, zt + RANGER_PAD_OUT)
        a, b = sorted((side * inner, side * half))
        part += _slab(
            0, face + RANGER_PCB_T, a, b, zb - RANGER_PAD_OUT, zt + RANGER_PAD_OUT
        )
        for z in (zb - RANGER_CLAMP_OFF, zt + RANGER_CLAMP_OFF):
            part -= Pos(-1, side * RANGER_CLAMP_Y, z) * _X * pilot_hole(M3, face + 2)
    return part


def printed_parts() -> dict[str, Part]:
    return {
        "foot": foot(),
        "foot_narrow": foot(NARROW_COLS),
        "tof_slider_left": tof_slider(1),
        "tof_slider_right": tof_slider(-1),
        "reflective_slider": reflective_slider(),
        "ranger_slider": ranger_slider(),
    }


# --------------------------------------------------------------------------
# Stand-ins, in the frame of the part that carries them.
# --------------------------------------------------------------------------
def screw(d: float, length: float, head: tuple[float, float]) -> Part:
    """Under-head at z = 0, shank down -Z, head up."""
    shank = Cylinder(d / 2, length, align=(CEN, CEN, MAX))
    return shank + Cylinder(head[0] / 2, head[1], align=(CEN, CEN, MIN))


def tof_board() -> Part:
    """The breakout face down: its sensor's face at z = 0, back up."""
    w, d = TOF_BOARD
    z = TOF_SENSOR_H
    pcb = Pos(0, 0, z) * Box(d, w, TOF_PCB_T, align=(CEN, CEN, MIN))
    for x in (-1, 1):
        for y in (-1, 1):
            pcb -= Pos(x * TOF_HOLES[1] / 2, y * TOF_HOLES[0] / 2, 0) * bore(2.5, 5)
    pcb += Box(2.4, 4.4, z, align=(CEN, CEN, MIN))
    for y in (-1, 1):
        # connector, then the plug and its lead past the short edge
        conn = Box(6.2, 4.4, TOF_CONN_H, align=(CEN, CEN, MAX))
        pcb += Pos(0, y * (w / 2 - 2.7), z) * conn
        plug = Box(6.2, TOF_PLUG, TOF_CONN_H, align=(CEN, CEN, MAX))
        pcb += Pos(0, y * (w / 2 + TOF_PLUG / 2), z) * plug
    return pcb


def tof_view(height: float) -> Part:
    """What the sensor must see past, down to just above the floor."""
    h = height - 0.1
    r = h * math.tan(math.radians(TOF_FOV_HALF))
    return Cone(1.5 + r, 1.5, h, align=(CEN, CEN, MAX))


def reflective_sensor() -> Part:
    ly, lx, h = REFL_BODY
    body = Box(lx, ly, h, align=(CEN, CEN, MIN))
    for x in (-1.3, 1.3):
        for y in (-2.7, 2.7):
            body += Pos(x, y, h) * Box(0.5, 0.5, 12, align=(CEN, CEN, MIN))
    return body


def ranger_board() -> Part:
    """Back face on x = 0, cans along +X, centred; header out of the +Z edge."""
    w, h = RANGER_BOARD
    d, can_h, pitch = RANGER_CAN
    b = Box(RANGER_PCB_T, w, h, align=(MIN, CEN, CEN))
    for y in (-pitch / 2, pitch / 2):
        b += Pos(RANGER_PCB_T, y, 0) * _X * bore(d, can_h)
    b += Pos(0, 0, h / 2) * Box(2.6, 10.4, 6, align=(MAX, CEN, CEN))
    return b + Pos(-1.3, 0, h / 2 + 3) * Box(2.6, 10.4, 14, align=(CEN, CEN, MIN))


def ranger_beam(length: float = 40.0) -> Part:
    d, can_h, pitch = RANGER_CAN
    r = length * math.tan(math.radians(RANGER_BEAM_HALF))
    beam = (
        Pos(0, -pitch / 2, 0)
        * _X
        * Cone(d / 2, d / 2 + r, length, align=(CEN, CEN, MIN))
    )
    beam += (
        Pos(0, pitch / 2, 0)
        * _X
        * Cone(d / 2, d / 2 + r, length, align=(CEN, CEN, MIN))
    )
    return Pos(RANGER_PCB_T + can_h + 0.1, 0, 0) * beam


# --------------------------------------------------------------------------
# Adjustment, and the assembly.
# --------------------------------------------------------------------------
def heights(slot: tuple[float, float], plate_top: float) -> tuple[float, float]:
    """Lowest and highest sensor face above the floor with both clamp screws
    in the slot."""
    return plate_top + ROWS[1] - slot[1], plate_top + ROWS[0] - slot[0]


def sensor_height(kind: str, plate_top: float) -> float:
    """The wanted height, or the nearest one the slot gives."""
    slot, want = {
        "tof": (TOF_SLOT, TOF_HEIGHT),
        "reflective": (REFL_SLOT, REFL_HEIGHT),
    }[kind]
    lo, hi = heights(slot, plate_top)
    return min(max(want, lo), hi)


def _bolts(tag, at, cols, shift, stack) -> list[Body]:
    """Clamp screws and nuts through a stack of sliders `stack` mm thick."""
    length = {THIN: 10, THICK: 12, THIN + THICK: 16}[stack]
    nut = hex_prism(M3.nut_af, M3.nut_t) - Pos(0, 0, -1) * bore(M3.d, 9)
    s, n = [], []
    for y in cols:
        if round(y - shift, 3) not in SLIDER_COLS:
            continue
        for z in ROWS:
            s.append(at * Pos(stack, y, z) * _X * screw(M3.d, length, M3.button_head))
            n.append(at * Pos(-THICK + NUT_DEPTH - M3.nut_t, y, z) * _X * nut)
    return [
        *(Body(f"{tag}_clamp_{i}", b, f"{tag}_clamp") for i, b in enumerate(s)),
        *(Body(f"{tag}_nut_{i}", b, f"{tag}_nut") for i, b in enumerate(n)),
    ]


def _foot(tag, at, cols) -> list[Body]:
    """A foot with its two chassis bolts, from below, in the outer slots."""
    out = [Body(f"{tag}_foot", at * foot(cols), f"{tag}_foot", True, colour="#3a7ca5")]
    for i, y in enumerate((cols[0], cols[-1])):
        x = -BOLT_INSET - at.position.X
        bolt = Pos(x, y, -PLATE_T) * Rot(180, 0, 0) * screw(M3.d, 12, M3.button_head)
        nut = Pos(x, y, THICK) * (hex_prism(M3.nut_af, M3.nut_t) - bore(M3.d, 9))
        out.append(Body(f"{tag}_bolt_{i}", at * bolt, f"{tag}_bolt"))
        out.append(Body(f"{tag}_bolt_nut_{i}", at * nut, f"{tag}_bolt"))
    return out


def _tof(tag, at, plate_top, side) -> list[Body]:
    z = sensor_height("tof", plate_top)
    shift = side * CORNER_SHIFT
    here = at * Pos(0, shift, z - plate_top)
    board = here * Pos(TOF_CX, side * TOF_OUT, 0)
    out = [
        Body(
            f"{tag}_slider",
            here * tof_slider(side),
            f"{tag}_slider",
            True,
            colour="#d9822b",
        ),
        Body(f"{tag}_board", board * tof_board(), f"{tag}_board"),
        Body(f"{tag}_view", board * tof_view(z), f"{tag}_view", allow={f"{tag}_board"}),
    ]
    # M2 x 6 from below; the thread is drawn at its pilot, so it touches the bar.
    s = Rot(180, 0, 0) * screw(M2.pilot, 6, M2.socket_head)
    for i, (x, y) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1))):
        p = Pos(x * TOF_HOLES[1] / 2, y * TOF_HOLES[0] / 2, TOF_SENSOR_H)
        out.append(Body(f"{tag}_board_screw_{i}", board * p * s, f"{tag}_screws"))
    return out + _bolts(tag, at, COLS, shift, THICK)


def _reflective(tag, at, plate_top, stack=THICK) -> list[Body]:
    here = at * Pos(0, 0, sensor_height("reflective", plate_top) - plate_top)
    tip = REFL_CX + REFL_BODY[1] / 2
    clamp = Pos(tip + 6, 0, REFL_BODY[2] / 2) * _X * screw(M2.pilot, 6, M2.socket_head)
    return [
        Body(
            f"{tag}_slider",
            here * reflective_slider(),
            f"{tag}_slider",
            True,
            colour="#7a9e3d",
        ),
        Body(
            f"{tag}_sensor",
            here * Pos(REFL_CX, 0, 0) * reflective_sensor(),
            f"{tag}_sensor",
        ),
        Body(f"{tag}_clamp_m2", here * clamp, f"{tag}_screws"),
        *_bolts(tag, at, NARROW_COLS, 0, stack),
    ]


def _ranger(tag, at, x=0.0, bolts=True, down=False, dz=0.0) -> list[Body]:
    """`down` hangs the board below the clamp screws; `dz` moves it in its slots."""
    here = at * Pos(x, 0, ROWS[0] + dz)
    if down:
        here = at * Pos(x, 0, ROWS[1] + dz) * Rot(180, 0, 0)
    board = here * Pos(THIN + RANGER_BACK, 0, RANGER_CZ)
    out = [
        Body(
            f"{tag}_slider",
            here * ranger_slider(),
            f"{tag}_slider",
            True,
            colour="#b54a68",
        ),
        Body(f"{tag}_board", board * ranger_board(), f"{tag}_board"),
        Body(f"{tag}_beam", board * ranger_beam(), f"{tag}_beam"),
    ]
    s = _X * screw(M3.pilot, 8, M3.button_head)
    dz = RANGER_BOARD[1] / 2 + RANGER_CLAMP_OFF
    for i, (y, z) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1))):
        p = Pos(RANGER_PCB_T, y * RANGER_CLAMP_Y, z * dz)
        out.append(Body(f"{tag}_board_screw_{i}", board * p * s, f"{tag}_screws"))
    return out + (_bolts(tag, at, NARROW_COLS, 0, THIN) if bolts else [])


# Poses: which set of mounts, the plate's height, and the reach.
FRONT, INTERIM, RANGER, FRONT_DOWN = 0, 1, 2, 3
DOWN_PLATE_TOP = 45.0  # lowest plate for a rangefinder with its board down
JOINTS = ("set", "plate_top", "reach")
SWEEP = [
    (k, h, r)
    for k in (FRONT, INTERIM, RANGER)
    for h in (*PLATE_TOP, 45.0)
    for r in REACH
]
SWEEP += [(FRONT_DOWN, h, r) for h in (DOWN_PLATE_TOP, PLATE_TOP[1]) for r in REACH]
REST = (FRONT, 45.0, 15.0)
SHOWCASE_POSES = [
    ("interim", (INTERIM, 45.0, 15.0)),
    ("board-down", (FRONT_DOWN, DOWN_PLATE_TOP, 15.0)),
    ("ranger", (RANGER, 45.0, 0.0)),
    ("low-plate", (FRONT, PLATE_TOP[0], 0.0)),
    ("high-plate", (FRONT, PLATE_TOP[1], REACH[1])),
]
CORNER_Y = 31.0  # foot centre, front corners: between tyre and middle foot
CORNER_SHIFT = 20.0  # the slider moved two grid steps outward


def _chassis(plate_top: float, bolts: list[float]) -> list[Body]:
    """The front of the plate, drilled where the feet bolt on, and the wheels."""
    plate = _slab(-60, 0, -PLATE_W / 2, PLATE_W / 2, plate_top - PLATE_T, plate_top)
    for y in bolts:
        plate -= Pos(-BOLT_INSET, y, plate_top - PLATE_T - 1) * bore(M3.clearance, 9)
    out = [Body("plate", plate, "chassis")]
    for y in (-TRACK / 2, TRACK / 2):
        wheel = Rot(90, 0, 0) * Cylinder(WHEEL_D / 2, WHEEL_W)
        out.append(
            Body(
                f"wheel_{y:g}", Pos(-AXLE_BEHIND_EDGE, y, WHEEL_D / 2) * wheel, "wheels"
            )
        )
    floor = _slab(-90, 60, -90, 90, -1, 0)
    return [*out, Body("floor", floor, "floor")]


def assembly(kind: float, plate_top: float, reach: float) -> list[Body]:
    def at(y):
        return Pos(reach, y, plate_top)

    feet = {0.0: NARROW_COLS}
    if kind in (FRONT, FRONT_DOWN):
        feet |= {-CORNER_Y: COLS, CORNER_Y: COLS}
    out = _chassis(
        plate_top, [y + c for y, cs in feet.items() for c in (cs[0], cs[-1])]
    )
    for y, cols in feet.items():
        out += _foot(f"foot{y:g}", at(y), cols)
    if kind in (FRONT, FRONT_DOWN):
        # ADR-040: the pair at the front corners, the rangefinder between them.
        for tag, side in (("right", -1), ("left", 1)):
            out += _tof(tag, at(side * CORNER_Y), plate_top, side)
        out += _ranger("ranger", at(0), down=kind == FRONT_DOWN)
    elif kind == INTERIM:
        # One foot carries the reflective sensor and, outside it, the rangefinder.
        out += _reflective("reflective", at(0), plate_top, THICK + THIN)
        out += _ranger("ranger", at(0), x=THICK, bolts=False)
    else:
        out += _ranger("ranger", at(0))
    return out


def main() -> None:
    for name, part in printed_parts().items():
        assert part.is_valid, name
        export_step(part, HERE / f"{name}.step")
        export_stl(part, HERE / f"{name}.stl")
        size = " x ".join(f"{v:.1f}" for v in part.bounding_box().size)
        print(f"{name}: {size} mm, {part.volume / 1000:.1f} cm3")


if __name__ == "__main__":
    main()
