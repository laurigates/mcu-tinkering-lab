"""Assembly gates on synthetic pieces: can the board go in, can the screws be
driven. The box of 2026-10-23 is the control: printed, it could not take its
board, because the lid bosses stood over all four corners. `printed_box`
rebuilds it."""

import pytest
from build123d import Align, Box, Compound, Cylinder, Pos
from enclosure import assemble, case
from test_case import frame, piece

A = (Align.MIN,) * 3
C = (Align.CENTER, Align.CENTER, Align.MIN)


def slab(f, part_h: float = 10.0):
    """The piece's board with U1 as a solid block on it."""
    r = f.piece.region
    out = Pos(f.off, f.off, f.z_board) * Box(
        r.width, r.height, f.piece.thickness, align=A
    )
    for q in f.piece.parts:
        x, y, w, h = f.rect(q.courtyard)
        out += Pos(x, y, f.z_top) * Box(w, h, part_h, align=A)
    return out


def collider(fixed, moving) -> assemble.Collider:
    return assemble.Collider(assemble.mesh_of(fixed), assemble.mesh_of(moving))


def test_voxel_volume_matches_the_solid():
    cube = Pos(1.3, 2.7, 0.4) * Box(10, 6, 4, align=A)
    g = assemble.voxelize(assemble.mesh_of(cube))
    assert g.occ.sum() * g.pitch**3 == pytest.approx(240, rel=0.03)


def test_overlapping_solids_need_no_fusing():
    both = Compound(
        children=[Box(10, 6, 4, align=A), Pos(5, 0, 1) * Box(10, 6, 2, align=A)]
    )
    g = assemble.voxelize(assemble.mesh_of(both))
    assert g.occ.sum() * g.pitch**3 == pytest.approx(240 + 60, rel=0.05)


def test_a_point_inside_hits_and_one_outside_does_not():
    g = assemble.voxelize(assemble.mesh_of(Box(10, 10, 10, align=A)))
    assert g.hits([[5, 5, 5], [11, 5, 5], [-1, 5, 5]]).tolist() == [True, False, False]


def test_board_lifts_straight_out_of_the_tray():
    f = frame(piece())
    name, p = assemble.removal(collider(case.tray(f), slab(f)))
    assert p.found and name == "lift"


BOSS_R = (2.5 + 2 * case.MIN_WALL) / 2  # the 2026-10-23 lid boss: M3 pilot + walls


def printed_box(f):
    """The 2026-10-23 box base: a lid boss in each wall corner from 0.5 mm over
    the board (3.1 mm over a board screw's head) up to the lid."""
    wall_top = f.z_top + f.headroom + f.p.lid_clearance
    body = case._standoffs(f, case._shell(f, wall_top))
    c = f.p.wall + BOSS_R - 0.5
    r = f.piece.region
    for x, y in (
        (c, c),
        (f.length - c, c),
        (c, f.width - c),
        (f.length - c, f.width - c),
    ):
        bx, by = x - f.off + r.x0, r.y1 - (y - f.off)
        near = any(
            abs(h.x - bx) < BOSS_R + 3 and abs(h.y - by) < BOSS_R + 3
            for h in f.piece.holes
        )
        z = f.z_top + (3.1 if near else 0.5)
        body += Pos(x, y, z) * Cylinder(BOSS_R, wall_top - z, align=C)
    return body


def test_the_printed_box_cannot_take_its_board():
    # Control: the box as printed on 2026-10-23. Every strategy must fail.
    f = frame(piece())
    _name, p = assemble.removal(collider(printed_box(f), slab(f)))
    assert not p.found


def test_the_generated_box_takes_its_board_and_lid():
    f = frame(piece())
    base, lid = case.box(f)
    name, p = assemble.removal(collider(base, slab(f)))
    assert p.found and name == "lift"
    name, p = assemble.removal(collider(base + slab(f), lid))
    assert p.found and name == "lift"
    assert case.blocked_screws(f, base) == []


def _one_end_box(f, slot: float):
    """Walls, corner pads under the board, and lid bosses at the west end only,
    starting `slot` mm above the board."""
    wall_top = f.z_top + 15
    body = case._shell(f, wall_top)
    r = BOSS_R
    c = f.p.wall + r - 0.5
    for y in (c, f.width - c):
        body += Pos(c, y, f.z_top + slot) * Cylinder(
            r, wall_top - f.z_top - slot, align=C
        )
    for x in (f.off + 6, f.length - f.off - 6):
        for y in (f.off + 6, f.width - f.off - 6):
            body += Pos(x, y, 0) * Cylinder(2.25, f.z_board, align=C)
    return body


def test_a_board_that_needs_a_tilt_passes():
    # The board's west end tucks under the remaining bosses: no straight lift,
    # but a tilt about y while lifting frees it, and the fine check agrees.
    f = frame(piece(parts=[], holes=[]))
    col = collider(_one_end_box(f, 3.1), slab(f))
    assert not assemble.plan(col, axes=assemble.STRATEGIES["lift"]).found
    name, p = assemble.removal(col)
    assert p.found and name == "tilt-about-y"
    assert any(abs(q[4]) > 10 for q in p.path)


def test_no_tilt_gets_under_a_boss_half_a_millimetre_up():
    f = frame(piece(parts=[], holes=[]))
    _, p = assemble.removal(collider(_one_end_box(f, 0.5), slab(f)))
    assert not p.found


def test_lid_bosses_block_the_board_screws_under_them():
    f = frame(piece())
    assert case.blocked_screws(f, printed_box(f)) == ["H1", "H2"]
    assert case.blocked_screws(f, case.tray(f)) == []


def closed_box(f, room: float):
    """Walls and a flat lid in one: `room` mm free above the tallest part."""
    h = f.z_top + f.headroom + room
    return case._shell(f, h) + Pos(0, 0, h) * Box(f.length, f.width, 2, align=A)


def test_a_sealed_in_board_is_proved_blocked_without_a_long_search():
    """#912: with 35 mm of air over the board the tilt searches took minutes and
    then ran out of poses, which decides nothing."""
    f = frame(piece())
    _, p = assemble.removal(collider(closed_box(f, 35.0), slab(f)))
    assert not p.found and p.note.startswith("sealed in")
    assert p.nodes < 200


def test_sealed_in_is_claimed_only_of_a_closed_box():
    f = frame(piece())
    assert assemble.sealed_in(collider(closed_box(f, 5.0), slab(f)))
    assert not assemble.sealed_in(collider(case.box(f)[0], slab(f)))
    # Blocked, but by the board's shape: a ball inside it would get out.
    assert not assemble.sealed_in(collider(printed_box(f), slab(f)))


def test_the_quick_collision_test_agrees_with_every_sample():
    import numpy as np

    f = frame(piece(parts=[], holes=[]))
    col = collider(_one_end_box(f, 3.1), slab(f))
    rng = np.random.default_rng(1)
    got = []
    for _ in range(150):
        q = tuple(rng.uniform([-0.6, -0.6, 0, -1.5, -1.5], [0.6, 0.6, 12, 1.5, 1.5]))
        got.append(len(col.clashing(q)) > 0)
        assert col.collides(q) == got[-1], q
    assert 20 < sum(got) < 130  # both answers were exercised


def test_a_jack_overhanging_through_a_closed_window_blocks_the_board():
    # Review of #909: `gen` clipped the board to its outline, so a jack sticking
    # out through a box window was cut off and the board "lifted" straight out.
    from enclosure.board import Part, Rect

    jn = Part("JN", "fp", "top", Rect(10, -4.5, 22, 6), above=3.0, height_source="t")
    js = Part("JS", "fp", "top", Rect(38, 34, 50, 44.5), above=3.0, height_source="t")
    f = frame(piece(parts=[jn, js], openings=["JN", "JS"], holes=[]))
    base, _ = case.box(f)
    r = f.piece.region
    pcb = Pos(f.off, f.off, f.z_board) * Box(
        r.width, r.height, f.piece.thickness, align=A
    )
    for q in (jn, js):
        x, y, w, h = f.rect(q.courtyard)
        pcb += Pos(x, y, f.z_top) * Box(w, h, q.above, align=A)
    outline = Pos(f.off, f.off, -50) * Box(r.width, r.height, 200, align=A)
    # The bare outline loses the jacks (the defect); test_case has keepout
    # leaving an overhanging model whole.
    assert assemble.removal(collider(base, pcb & outline))[1].found
    assert not assemble.removal(collider(base, pcb))[1].found
