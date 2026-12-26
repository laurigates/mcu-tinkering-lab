"""Case geometry on synthetic pieces: no KiCad, no board files."""

from pathlib import Path

import pytest
from build123d import Align, Box, Pos, Vector
from cadstd import grid
from enclosure import case
from enclosure.board import Hole, Part, Piece, Rect

A = (Align.MIN,) * 3


def piece(parts=None, openings=(), holes=None, lid_windows=(), vents=()) -> Piece:
    return Piece(
        project=Path("synthetic"),
        name="p",
        region=Rect(0, 0, 60, 40),
        quantity=1,
        thickness=1.6,
        holes=holes
        if holes is not None
        else [Hole("H1", 4, 4, 3.2), Hole("H2", 56, 36, 3.2)],
        parts=parts
        if parts is not None
        else [
            Part(
                "U1",
                "fp",
                "top",
                Rect(20, 10, 40, 30),
                above=10.0,
                height_source="test",
            )
        ],
        openings=list(openings),
        lid_windows=list(lid_windows),
        vents=list(vents),
    )


def frame(p: Piece) -> case.Frame:
    return case.Frame(p, case.Params())


def test_tray_outline_is_region_plus_wall_and_gap():
    f = frame(piece())
    bb = case.tray(f).bounding_box()
    # 65 long: bolts 80 apart (the grid), and half a tab beyond each.
    assert pytest.approx(80 + f.p.tab) == bb.size.X
    assert pytest.approx(40 + 2 * (2.0 + 0.5)) == bb.size.Y
    assert pytest.approx(f.z_top + 3.0) == bb.size.Z


def test_board_y_is_flipped_into_case_y():
    f = frame(piece())
    # Board (4, 4) is near the top-left corner; in case coordinates (y up)
    # that is near the top of the case, not the bottom.
    x, y = f.xy(4, 4)
    assert x == pytest.approx(4 + 2.5)
    assert y == pytest.approx(40 - 4 + 2.5)


def test_each_standoff_has_a_blind_pilot_for_its_screw():
    f = frame(piece())
    tray = case.tray(f)
    for h in f.piece.holes:
        x, y = f.xy(h.x, h.y)
        assert not tray.is_inside(Vector(x, y, f.z_board - 0.5)), "no pilot hole"
        assert tray.is_inside(Vector(x, y, case.SKIN / 2)), (
            "pilot runs through the floor"
        )
        assert tray.is_inside(Vector(x + 2.5, y, f.z_board - 0.5)), "boss wall missing"


def test_chassis_tabs_with_holes_unless_the_piece_opts_out():
    f = frame(piece())
    tray = case.tray(f)
    bb = tray.bounding_box()
    z = f.p.floor / 2
    west, east = case.chassis_holes(f)
    assert pytest.approx(west[0] - f.p.tab / 2) == bb.min.X
    assert pytest.approx(east[0] + f.p.tab / 2) == bb.max.X
    for x, y in (west, east):
        assert not tray.is_inside(Vector(x, y, z)), "no bolt hole"
        assert tray.is_inside(Vector(x, y + case.CHASSIS_CLEARANCE / 2 + 0.5, z))
    p = piece()
    p.mount_tabs = False
    assert pytest.approx(f.length) == case.tray(frame(p)).bounding_box().size.X


def test_standoff_clears_the_deepest_back_side_part():
    deep = Part("J2", "fp", "bottom", Rect(10, 30, 20, 38), above=0.0, below=6.0)
    f = frame(piece(parts=[deep], openings=["J2"]))
    # header 6 mm + mated plug 6 mm + 1.5 mm clearance
    assert f.standoff == pytest.approx(13.5)


def test_opening_lands_on_the_nearest_edge():
    edge = Part(
        "J1", "fp", "top", Rect(55, 15, 59.5, 25), above=8.0, height_source="test"
    )
    f = frame(piece(parts=[edge], openings=["J1"]))
    tray = case.tray(f)
    _, y = f.xy(0, 20)
    east_wall_x = f.length - 1.0
    west_wall_x = 1.0
    z = f.z_top + 1.0
    assert not tray.is_inside(Vector(east_wall_x, y, z)), "no opening in the east wall"
    assert tray.is_inside(Vector(west_wall_x, y, z)), "opening cut in the wrong wall"


def wall_top(f) -> float:
    return case.lid_tabs(f)[0]


def test_nothing_in_the_base_stands_over_the_board():
    """The 2026-10-23 boxes had a lid boss over each board corner: the board
    could not get past them, nor a screwdriver to its screws."""
    f = frame(piece())
    base, _ = case.box(f)
    r = f.piece.region
    over = Pos(f.off, f.off, f.z_top + 0.1) * Box(
        r.width, r.height, wall_top(f), align=A
    )
    hit = base & over
    assert not hit or sum(s.volume for s in hit.solids()) < 1e-6


def test_two_lid_tabs_on_each_long_side_one_per_half():
    f = frame(piece())  # 60 x 40: the long sides are north and south
    _, tabs = case.lid_tabs(f)
    for side in ("north", "south"):
        us = sorted(t.u for t in tabs if t.side == side)
        assert len(us) == 2, (side, us)
        assert us[0] < 30 < us[1]
    assert {t.side for t in tabs} == {"north", "south"}


def test_each_tab_pilot_lines_up_with_a_wall_hole():
    f = frame(piece())
    base, lid = case.box(f)
    for t in case.lid_tabs(f)[1]:
        nx, ny = t.normal
        ux, uy = -ny, nx  # along the wall
        wall_pt = Vector(
            t.x + nx * (case.TAB_T / 2 + 0.3 + f.p.wall / 2),
            t.y + ny * (case.TAB_T / 2 + 0.3 + f.p.wall / 2),
            t.z,
        )
        assert not base.is_inside(wall_pt), "no screw hole in the wall"
        above = wall_pt + Vector(0, 0, case.LID_CLEARANCE / 2 + 1.0)
        assert base.is_inside(above), "the wall above the hole is gone"
        assert not lid.is_inside(Vector(t.x, t.y, t.z)), "no pilot in the tab"
        beside = Vector(t.x + ux * 2.6, t.y + uy * 2.6, t.z)
        assert lid.is_inside(beside), "tab missing round its pilot"


def test_the_lid_reaches_down_only_by_its_tabs():
    f = frame(piece())
    _, lid = case.box(f)
    assert pytest.approx(wall_top(f) - case.TAB_DROP) == lid.bounding_box().min.Z


def test_a_tab_avoids_a_tall_part_under_its_wall():
    tall = Part("U9", "fp", "top", Rect(2, 0, 26, 6), above=10.0, height_source="test")
    f = frame(piece(parts=[tall], holes=[]))
    top, tabs = case.lid_tabs(f)
    for t in tabs:
        if t.side == "north":
            assert not (2 - case.TAB_W / 2 < t.u < 26 + case.TAB_W / 2), t
    assert top == pytest.approx(f.z_top + f.headroom + f.p.lid_clearance)


def test_the_box_grows_when_no_tab_position_clears_the_parts():
    wide = Part("U9", "fp", "top", Rect(0, 0, 60, 6), above=10.0, height_source="test")
    f = frame(piece(parts=[wide], holes=[]))
    top, _ = case.lid_tabs(f)
    assert top >= f.z_top + 10.0 + 0.5 + case.TAB_DROP - 1e-6
    keep = case.keepout(f, None)
    _, lid = case.box(f)
    assert case.interference(lid, keep) == 0.0


def test_tabs_keep_off_cable_windows():
    jack = Part("J1", "fp", "top", Rect(5, 0, 25, 5), above=5.0, height_source="test")
    f = frame(piece(parts=[jack], openings=["J1"], holes=[]))
    m = f.p.opening_margin
    for t in case.lid_tabs(f)[1]:
        if t.side == "north":
            lo, hi = t.u - case.TAB_W / 2, t.u + case.TAB_W / 2
            assert hi <= 5 - m or lo >= 25 + m, t


def test_a_box_with_no_wall_pair_for_its_tabs_is_refused():
    # Jacks along the north edge and down the west edge, 1 mm in from the
    # corners so each one's nearest wall is the intended one; their windows
    # leave no 8 mm gap on either wall, so neither pair can take two tabs.
    north = [
        Part(f"N{i}", "fp", "top", Rect(x, 0, x + w, 5), above=5.0, height_source="t")
        for i, (x, w) in enumerate(((1, 17), (21, 18), (42, 17)))
    ]
    west = [
        Part(f"W{i}", "fp", "top", Rect(0, y, 5, y + h), above=5.0, height_source="t")
        for i, (y, h) in enumerate(((7, 6), (14, 12), (28, 11)))
    ]
    jacks = north + west
    f = frame(piece(parts=jacks, openings=[j.ref for j in jacks], holes=[]))
    with pytest.raises(case.EnclosureError, match=r"lid tabs on the north wall.*west"):
        case.lid_tabs(f)


def test_box_window_is_closed_above_the_plug():
    edge = Part(
        "J1", "fp", "top", Rect(55, 15, 59.5, 25), above=8.0, height_source="test"
    )
    f = frame(piece(parts=[edge], openings=["J1"]))
    base, _ = case.box(f)
    _, y = f.xy(0, 20)
    x = f.length - 1.0
    assert not base.is_inside(Vector(x, y, f.z_top + 8.0)), "window too low"
    assert base.is_inside(Vector(x, y, wall_top(f) - 1.0)), "window open to the top"


def test_lid_window_opens_over_the_part():
    f = frame(piece(lid_windows=["U1"]))
    _, lid = case.box(f)
    x, y = f.xy(30, 20)
    assert not lid.is_inside(Vector(x, y, wall_top(f) + 1.0))


def test_interference_detects_a_part_through_the_wall():
    """Control for the clash check: a part poking through the wall must clash."""
    outside = Part(
        "J9",
        "fp",
        "top",
        Rect(58, 10, 64, 20),
        above=5.0,
        height_source="enclosure.toml: test",
    )
    f = frame(piece(parts=[outside]))
    keep = case.keepout(f, None)
    assert case.interference(case.tray(f), keep) > 1.0


def test_no_interference_for_a_part_inside():
    f = frame(piece())
    keep = case.keepout(
        case.Frame(
            piece(
                parts=[
                    Part(
                        "U1",
                        "fp",
                        "top",
                        Rect(20, 10, 40, 30),
                        above=10.0,
                        height_source="enclosure.toml: test",
                    )
                ]
            ),
            case.Params(),
        ),
        None,
    )
    base, lid = case.box(f)
    assert case.interference(base, keep) == 0.0
    assert case.interference(lid, keep) == 0.0


def test_unknown_case_key_is_refused():
    with pytest.raises(Exception, match="unknown key"):
        case.Params.from_toml({"wal": 2.0})


def test_every_boss_and_lid_tab_keep_the_minimum_wall():
    for _, pilot, boss in case.SCREWS.values():
        assert (boss - pilot) / 2 >= case.MIN_WALL - 1e-9
    assert (case.TAB_W - case.LID_PILOT) / 2 >= case.MIN_WALL - 1e-9
    assert case.TAB_T >= case.MIN_THREAD
    with pytest.raises(Exception, match="under"):
        case.Params.from_toml({"wall": 1.2})


def test_a_standoff_tangent_to_the_wall_is_grown_so_the_base_meshes():
    """A standoff whose surface would touch the wall's inner face exactly."""
    from build123d import Mesher

    f = frame(piece())
    boss = case.SCREWS[3.2][2] / 2
    hole_x = f.p.wall + boss - f.off  # case x = wall + r: tangent to the west wall
    f = frame(piece(holes=[Hole("H1", hole_x, 20, 3.2)]))
    Mesher().add_shape(case.tray(f))  # raises "3mf mesh is invalid" when tangent


def test_thickness_probe_reads_a_known_plate():
    """Control for the wall gate: a 0.5 mm plate must read as 0.5 mm."""
    from enclosure import thickness

    plate = Box(20, 20, 0.5, align=A)
    assert thickness.thinnest(plate).mm == pytest.approx(0.5, abs=0.02)


def test_a_lid_window_reaching_a_corner_keeps_the_minimum_wall():
    """Head 1's camera window once left a 0.15 mm fin; a window running into a
    corner must leave MIN_WALL round the lid tabs and inside the lip."""
    from enclosure import thickness

    tall = Part("U1", "fp", "top", Rect(0, 0, 30, 30), above=15.0, height_source="test")
    f = frame(piece(parts=[tall], lid_windows=["U1"]))
    _, lid = case.box(f)
    assert thickness.thinnest(lid).mm >= case.MIN_WALL - 0.05


def test_the_plain_lid_keeps_the_minimum_wall():
    from enclosure import thickness

    _, lid = case.box(frame(piece()))
    assert thickness.thinnest(lid).mm >= case.MIN_WALL - 0.05


def test_tabs_move_to_the_short_sides_when_windows_fill_the_long_ones():
    # A square head (robocar head 1): its camera and header windows take the
    # north wall, so the tabs go west and east.
    cam = Part("U1", "fp", "top", Rect(6, 0, 24, 21), above=26.0, height_source="t")
    hdr = Part("J2", "fp", "top", Rect(1, 0, 5, 4), above=3.0, height_source="t")
    hdr2 = Part("J3", "fp", "top", Rect(25, 0, 29, 4), above=3.0, height_source="t")
    p = piece(parts=[cam, hdr, hdr2], openings=["U1", "J2", "J3"], holes=[])
    p.region = Rect(0, 0, 30, 30)
    _, tabs = case.lid_tabs(frame(p))
    assert {t.side for t in tabs} == {"west", "east"}


def test_tab_ends_keep_the_slide_fit_from_the_perpendicular_walls():
    # Jacks over both quarter points push the tabs to the ends of the wall
    # (review of #909: they sat flush against the west and east walls).
    j1 = Part("J1", "fp", "top", Rect(11, 0, 21, 5), above=5.0, height_source="t")
    j2 = Part("J2", "fp", "top", Rect(39, 0, 49, 5), above=5.0, height_source="t")
    f = frame(piece(parts=[j1, j2], openings=["J1", "J2"], holes=[]))
    for t in case.lid_tabs(f)[1]:
        if t.side in ("north", "south"):
            lo, hi = t.x - case.TAB_W / 2, t.x + case.TAB_W / 2
            assert lo >= f.p.wall + case.LIP_FIT - 1e-9, t
            assert hi <= f.length - f.p.wall - case.LIP_FIT + 1e-9, t


def test_windows_below_the_board_do_not_push_the_tabs_away():
    under = [
        Part(
            f"B{i}", "fp", "bottom", Rect(x, 0, x + w, 5), above=0.0, height_source="t"
        )
        for i, (x, w) in enumerate(((1, 17), (21, 18), (42, 17)))
    ]
    top = Part("U1", "fp", "top", Rect(20, 10, 40, 30), above=10.0, height_source="t")
    f = frame(piece(parts=[*under, top], openings=[q.ref for q in under], holes=[]))
    assert {t.side for t in case.lid_tabs(f)[1]} == {"north", "south"}


def board_step(f, *boxes):
    """A panel STEP as KiCad exports it: the bare PCB, then a model per (x, y,
    w, h, height) in board millimetres; the board's bottom face at z 0."""
    from build123d import Compound

    def block(x, y, w, h, z, height, label):
        b = Pos(x, -y - h, z) * Box(w, h, height, align=A)
        b.label = label
        return b

    t = f.piece.thickness
    pcb = block(0, 0, 100, 60, 0, t, "panel_PCB")
    models = [block(*b[:4], t, b[4], f"M{i}") for i, b in enumerate(boxes)]
    return Compound(children=[pcb, *models])


def test_a_panelized_board_is_cut_to_its_piece():
    """#979: the panel's other piece (east) and its scrap (south, in no piece's
    region) stayed on the board, and read as a clash with the walls there."""
    u1 = Part("U1", "fp", "top", Rect(20, 10, 40, 30), above=5.0, height_source="STEP")
    for region in (Rect(0, 0, 60, 40), Rect(60, 0, 90, 40)):
        x = region.x0
        mine = Part("U2", "fp", "top", Rect(x + 5, 5, x + 9, 9), above=5.0)
        p = piece(parts=[mine] if x else [mine, u1], holes=[])
        p.region = region
        f = frame(p)
        keep = case.keepout(f, board_step(f, (20, 10, 20, 20, 5), (65, 5, 4, 4, 5)))
        bb = keep.bounding_box()
        assert (
            pytest.approx(f.off) == bb.min.X
            and pytest.approx(f.off + region.width) == bb.max.X
        )
        assert (
            pytest.approx(f.off) == bb.min.Y
            and pytest.approx(f.off + region.height) == bb.max.Y
        )
        base, _ = case.box(f)
        assert case.interference(base, keep) == 0.0
        assert case.interference(case.tray(f), keep) == 0.0


def test_a_model_overhanging_the_board_edge_stays_whole():
    jack = Part("J1", "fp", "top", Rect(20, -4, 32, 6), above=8.0, height_source="STEP")
    f = frame(piece(parts=[jack], holes=[]))
    keep = case.keepout(f, board_step(f, (20, -4, 12, 10, 8)))
    assert keep.is_inside(Vector(*f.xy(26, -3), f.z_top + 1))
    assert case.interference(case.tray(f), keep) > 1.0  # it has no opening


def test_a_stand_in_is_the_body_not_the_courtyard():
    usb = Part(
        "J20",
        "fp",
        "top",
        Rect(53, 15, 61, 25),
        above=3.2,
        height_source="enclosure.toml: test",
        body=Rect(53, 15.5, 60.4, 24.5),
    )
    f = frame(piece(parts=[usb], holes=[]))
    assert case.interference(case.tray(f), case.keepout(f)) == 0.0


def test_an_opening_can_name_its_wall():
    # Nearest the north wall, but the lead leaves east.
    j = Part("J1", "fp", "top", Rect(40, 8, 48, 14), above=5.0, height_source="t")
    p = piece(parts=[j], openings=["J1"], holes=[])
    p.sides = {"J1": "east"}
    f = frame(p)
    tray = case.tray(f)
    x, y = f.xy(44, 11)
    assert not tray.is_inside(Vector(f.length - 1, y, f.z_top + 1))
    assert tray.is_inside(Vector(x, f.width - 1, f.z_top + 1))
    assert all(t.side in ("north", "south") for t in case.lid_tabs(f)[1])


def test_a_window_can_reach_below_the_board():
    # A USB-C plug's overmould is thicker than the receptacle is high.
    j = Part("J1", "fp", "top", Rect(52, 15, 60, 25), above=3.2, height_source="t")
    j.window_below = 2.5
    f = frame(piece(parts=[j], openings=["J1"], holes=[]))
    for body in (case.tray(f), case.box(f)[0]):
        _, y = f.xy(0, 20)
        assert not body.is_inside(Vector(f.length - 1, y, f.z_top - 2.4))
        assert body.is_inside(Vector(f.length - 1, y, f.z_top - 2.6))


def test_no_thin_post_between_two_windows():
    from enclosure import thickness

    # 2.2 mm between the courtyards: 0.2 mm between the windows.
    j1 = Part("J1", "fp", "top", Rect(50, 8, 59, 16), above=5.0, height_source="t")
    j2 = Part("J2", "fp", "top", Rect(50, 18.2, 59, 26), above=7.0, height_source="t")
    f = frame(piece(parts=[j1, j2], openings=["J1", "J2"], holes=[]))
    for body in (case.tray(f), case.box(f)[0]):
        _, y = f.xy(0, 17.1)
        assert not body.is_inside(Vector(f.length - 1, y, f.z_top + 1))
        assert thickness.thinnest(body).mm >= case.MIN_WALL - 0.05


@pytest.mark.parametrize("width", [55.0, 60.0, 64.5, 65.0, 90.0, 100.0])
def test_chassis_bolts_are_a_whole_number_of_grid_pitches_apart(width):
    """ADR-035: the bolts sat wherever the board's length put them, 105 mm
    apart on the balancebot, so no grid plate took both."""
    p = piece(holes=[])
    p.region = Rect(0, 0, width, 40)
    f = frame(p)
    west, east = case.chassis_holes(f)
    assert grid.off_grid([west, east]) == []
    # No further out than the next pitch, and never nearer the wall than the
    # half tab a pan head and the slot's float need.
    out = -west[0]
    assert out == pytest.approx(east[0] - f.length)
    assert f.p.tab / 2 - 1e-9 <= out < (f.p.tab + grid.PITCH) / 2


def test_one_chassis_bolt_hole_is_slotted_along_the_joint():
    f = frame(piece())
    tray = case.tray(f)
    west, east = case.chassis_holes(f)
    reach = case.CHASSIS_CLEARANCE / 2 + grid.FLOAT - 0.1
    z = f.p.floor / 2
    for s in (-1, 1):
        assert tray.is_inside(Vector(west[0] + s * reach, west[1], z)), "west slotted"
        assert not tray.is_inside(Vector(east[0] + s * reach, east[1], z)), "no slot"
        assert tray.is_inside(Vector(east[0], east[1] + s * reach, z)), "slot too wide"


def test_a_tab_too_small_for_its_slot_is_refused():
    for key in ("tab", "tab_width"):
        with pytest.raises(case.EnclosureError, match=f"{key} = 7.0"):
            case.Params.from_toml({key: 7.0})


def jack() -> Part:
    return Part("J1", "fp", "top", Rect(50, 14, 59, 26), above=5.0, height_source="t")


def driver(rect=None) -> Part:
    return Part(
        "A1", "fp", "top", rect or Rect(12, 10, 28, 30), above=10.0, height_source="t"
    )


def test_a_vent_opens_the_lid_over_its_part_and_nowhere_else():
    f = frame(piece(parts=[driver(), jack()], openings=["J1"], vents=["A1"]))
    _, lid = case.box(f)
    top, tabs = case.lid_tabs(f)
    slots = case.vents(f, tabs)
    assert slots
    x, y, w, h = f.rect(driver().courtyard)
    m = case.VENT_MARGIN + 1e-6
    for s in slots:
        assert x - m <= s.x0 and s.x1 <= x + w + m, s
        assert y - m <= s.y0 and s.y1 <= y + h + m, s
        mid = Vector((s.x0 + s.x1) / 2, (s.y0 + s.y1) / 2, top + 1.0)
        assert not lid.is_inside(mid), "slot not cut"
    # Most of the lid over the part is open.
    assert sum(s.width * s.height for s in slots) > 0.5 * w * h
    assert lid.is_inside(Vector(*f.xy(40, 20), top + 1.0)), "cut beyond the part"


def test_a_piece_without_vents_keeps_a_solid_lid():
    f = frame(piece(parts=[driver(), jack()], openings=["J1"]))
    assert case.vents(f, case.lid_tabs(f)[1]) == []


def test_no_vent_slot_is_longer_than_ten_times_its_rib():
    # 45 x 30: the short way across, grown by the margin, is over 20 mm.
    big = driver(Rect(2, 4, 47, 34))
    f = frame(piece(parts=[big, jack()], openings=["J1"], vents=["A1"], holes=[]))
    slots = case.vents(f, case.lid_tabs(f)[1])
    assert max(max(s.width, s.height) for s in slots) <= 10 * case.MIN_WALL


def test_vents_keep_the_minimum_wall_from_tabs_lip_windows_and_each_other():
    from enclosure import thickness

    # Under a lid tab on the north wall, into the corner, beside a lid window,
    # and overlapping a second vented part.
    a1 = driver(Rect(1, 1, 30, 20))
    a2 = Part("A2", "fp", "top", Rect(22, 14, 44, 38), above=8.0, height_source="t")
    cam = Part("U1", "fp", "top", Rect(34, 3, 46, 12), above=9.0, height_source="t")
    f = frame(
        piece(
            parts=[a1, a2, cam, jack()],
            openings=["J1"],
            lid_windows=["U1"],
            vents=["A1", "A2"],
            holes=[],
        )
    )
    assert len(case.vents(f, case.lid_tabs(f)[1])) > 4
    _, lid = case.box(f)
    assert len(lid.solids()) == 1
    assert thickness.thinnest(lid).mm >= case.MIN_WALL - 0.05


def test_a_vent_with_no_room_is_refused():
    f = frame(
        piece(
            parts=[driver(), jack()],
            openings=["J1"],
            lid_windows=["A1"],
            vents=["A1"],
        )
    )
    with pytest.raises(case.EnclosureError, match="no room for a vent over A1"):
        case.box(f)


def test_a_vented_box_needs_a_way_in_for_the_air():
    f = frame(piece(parts=[driver()], vents=["A1"]))
    with pytest.raises(case.EnclosureError, match="no wall opening"):
        case.box(f)


def test_vent_and_inlet_areas():
    f = frame(piece(parts=[driver(), jack()], openings=["J1"], vents=["A1"]))
    area = case.airflow(f)
    _, lid = case.box(f)
    plain = piece(parts=[driver(), jack()], openings=["J1"])
    _, solid = case.box(frame(plain))
    assert area["vent_mm2"] == pytest.approx(
        (solid.volume - lid.volume) / f.p.lid, abs=0.5
    )
    # The jack's window: 14 mm wide, from 0.5 below the board's top to
    # MIN_WALL under the wall's, which is 2 mm over the 5 + 6 mm plug.
    assert area["inlet_mm2"] == pytest.approx(14 * 11.5, abs=0.5)


def test_a_part_under_its_neighbours_slots_needs_none_of_its_own():
    # The FET beside the fuse: A1's slots leave it no room, and cover it.
    fet = Part("Q1", "fp", "top", Rect(20, 18, 24, 22), above=1.0, height_source="t")
    f = frame(piece(parts=[driver(), fet, jack()], openings=["J1"], vents=["A1", "Q1"]))
    alone = frame(piece(parts=[driver(), jack()], openings=["J1"], vents=["A1"]))
    tabs = case.lid_tabs(f)[1]
    assert case.vents(f, tabs) == case.vents(alone, tabs)


def test_a_part_with_a_sliver_of_vent_is_refused():
    """Review of #1475: slots of the parts named first left the integrated
    carrier's pack fuse 6 % open, and any slot within the margin passed."""
    fuse = Part("F1", "fp", "top", Rect(13, 31, 27, 35), above=1.0, height_source="t")
    parts = [driver(Rect(12, 10, 28, 29.5)), fuse, jack()]
    f = frame(piece(parts=parts, openings=["J1"], vents=["A1", "F1"], holes=[]))
    with pytest.raises(case.EnclosureError, match=r"F1 is only \d+ % open.*earlier"):
        case.box(f)
    f.piece.vents = ["F1", "A1"]  # named first, it gets its own slots
    slots = case.vents(f, case.lid_tabs(f)[1])
    for ref in ("A1", "F1"):
        assert case.vent_share(f, slots, ref) >= case.VENT_SHARE


def test_overlapping_windows_count_once_as_inlet():
    # Side by side, their windows overlap by 1 mm (two 1 mm margins, 1 mm gap).
    j1 = Part("J1", "fp", "top", Rect(50, 6, 59, 18), above=5.0, height_source="t")
    j2 = Part("J2", "fp", "top", Rect(50, 19, 59, 31), above=5.0, height_source="t")
    f = frame(piece(parts=[j1, j2], openings=["J1", "J2"], holes=[]))
    assert case.airflow(f)["inlet_mm2"] == pytest.approx(27 * 11.5, abs=0.5)
