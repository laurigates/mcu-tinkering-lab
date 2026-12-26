"""Head 1 as its committed PCB has it: what ``print/design.py`` is built on.

``fixtures.py`` holds the head the tournament entries were judged against, an
older and partly wrong reading (J2's pin 1 taken as its centre and on the wrong
side, the M2 holes 0.5 mm off, a 2x7 header). It stays as it is so the entries'
results stay reproducible. This module is the current board.

Every position that is on the board is checked against ``robocar-head.kicad_pcb``
and the integrated carrier's head 1 by ``tests/test_head1.py`` (pre-commit hook
``pan-tilt-head``), so moving a part there fails until this file and the print
follow. The test needs no build123d, so this module imports it only in
``head()``.

Frame: the fixtures' head frame. Board back face at x 0, front +X, bottom edge
at z 0, centred on y 0; +Y is the board's right seen from the front, which is
KiCad's +x. "Estimate" means nobody has put calipers on it.
"""

from __future__ import annotations

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from build123d import Part

HEAD_SIZE = 29.5
HEAD_THICK = 1.6
HEAD_HOLES_YZ = [(-10.75, 26.45), (11.75, 26.45)]  # H5, H6: M2, 2.2 mm

# U1, the XIAO ESP32-S3 Sense in two 1x7 sockets.
XIAO_CENTRE_YZ = (0.5, 16.8)
# enclosure.toml: 26 mm above the board with sockets and camera; Seeed 21 x 17.8.
XIAO_STACK = (26.0, 17.8, 21.0)  # (x forward, y, z)
# The sockets are through-hole, so 14 soldered tails stand out of the BACK face,
# where the cradle plate sits. y and z of every pin, from U1's pads.
SOCKET_PINS_YZ = [
    (0.5 + sy * 7.62, 16.8 + k * 2.54) for sy in (-1, 1) for k in range(-3, 4)
]
TAIL_H = 2.0  # proud of the back face: ~3.2 mm tail - 1.6 mm board + solder; estimate
TAIL_R = 0.9  # solder fillet on U1's 1.524 mm pads; estimate

# J2, the ribbon header on the back face. 2x8 on the head panel (ADR-038); the
# integrated carrier's head 1 has a 2x7 from the same pin 1, so its ribbon and
# plug lie inside the 2x8's.
J2_CENTRE_YZ = (-0.5, 4.5)
J2_WAYS = 16
J2_INTEGRATED_CENTRE_YZ = (0.5, 4.5)
J2_INTEGRATED_WAYS = 14
RIBBON_PITCH = 1.0
# FC-16 body 21.1 mm (Adam Tech 2FCS table, head README) plus 0.45 a side. Pins
# ~6, plug ~6 and the ribbon's first bend: 16 mm behind the board, 8 mm tall.
# All estimates until a plug is measured.
PLUG_OVER_PINS = 7.1  # body length beyond the end contacts' centres
J2_KEEPOUT = (16.0, 22.0, 8.0)  # (x back, y, z)


def head(screws: bool = True) -> Part:
    """Head 1 populated: ``fixtures.head`` on this board, plus the XIAO
    sockets' soldered tails on the back face."""
    from build123d import Align, Box, Cylinder, Location, Pos

    mid = Align.CENTER
    env = Box(HEAD_THICK, HEAD_SIZE, HEAD_SIZE, align=(Align.MIN, mid, Align.MIN))
    env += Pos(HEAD_THICK, *XIAO_CENTRE_YZ) * Box(
        *XIAO_STACK, align=(Align.MIN, mid, mid)
    )
    env += Pos(0, *J2_CENTRE_YZ) * Box(*J2_KEEPOUT, align=(Align.MAX, mid, mid))
    up = (mid, mid, Align.MIN)
    for y, z in SOCKET_PINS_YZ:
        env += Location((-TAIL_H, y, z), (0, 90, 0)) * Cylinder(
            TAIL_R, TAIL_H, align=up
        )
    if screws:  # M2 button heads (ISO 7380: 3.5 x 1.3) on the front face
        for y, z in HEAD_HOLES_YZ:
            env += Location((HEAD_THICK, y, z), (0, 90, 0)) * Cylinder(
                1.75, 1.3, align=up
            )
    return env
