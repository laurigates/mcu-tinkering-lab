"""The balancebot mount against the carrier's layout, and its settings' limits.

Runs in tools/mechanism's venv: `just balancebot::mount-test`.
"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest
import trimesh
from build123d import Box, Cylinder, Pos, import_step

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import design  # noqa: E402
from cadstd.fasteners import M3  # noqa: E402


def solid_at(part, x, y, z, r=0.05) -> bool:
    probe = Pos(x, y, z) * Box(2 * r, 2 * r, 2 * r)
    common = part & probe
    return common is not None and common.volume > 0.5 * probe.volume


@pytest.fixture(scope="module")
def plate():
    return design.mount_plate()


def test_board_holes_come_from_the_carrier_layout():
    b = design.read_board()
    assert b.size == (90.0, 62.0)
    assert sorted(b.holes) == [(-41, -27), (-41, 27), (41, -27), (41, 27)]


def test_every_board_hole_has_a_boss_with_a_clear_bore(plate):
    top = design.PLATE_T + design.STANDOFF
    for x, y in design.BOARD.holes:
        bore = Pos(x, y, top / 2) * Cylinder(M3.d / 2, top + 2)
        common = plate & bore
        assert common is None or common.volume < 1e-6
        assert solid_at(plate, x + design.BOSS_D / 2 - 0.5, y, top - 0.2)


def test_bosses_are_level_and_nothing_else_reaches_the_board(plate):
    top = design.PLATE_T + design.STANDOFF
    assert pytest.approx(top) == plate.bounding_box().max.Z
    slab = Pos(0, 0, top) * Box(200, 200, 2 * (design.STANDOFF - 0.01))
    xs = [s.center() for s in (plate & slab).solids()]
    assert len(xs) == len(design.BOARD.holes)


@pytest.mark.parametrize("standoff", [4.0, 6.0])
def test_board_screw_holds_its_nut_and_stops_short_of_the_deck(standoff):
    length = design.board_screw_length(standoff)
    stack = design.BOARD_T + standoff + design.PLATE_T
    assert length < stack - design.TIP_CLEAR + 1e-9
    nut_top = stack - design.NUT_DEPTH
    assert length - nut_top >= design.MIN_ENGAGE - 1e-9


def test_no_stock_screw_fits_is_an_error():
    with pytest.raises(ValueError, match="no stock M3"):
        design.board_screw_length(5.0)


def test_slots_run_along_the_axle_only():
    """A fall pushes the board fore and aft (y); a slot may not run that way."""
    plate = design.mount_plate(deck_holes=None)  # a measured deck has no slots
    z = 0.5
    for x, y in design.SLOTS:
        for end in (-design.SLOT_TRAVEL, 0, design.SLOT_TRAVEL):
            assert not solid_at(plate, x + end, y, z)
            for side in (-1, 1):
                assert solid_at(plate, x + end, y + side * (M3.clearance / 2 + 0.2), z)


def test_measured_deck_holes_replace_the_grid():
    pts = [(-33.0, -14.5), (33.0, -14.5), (-33.0, 17.0), (33.0, 17.0)]
    p = design.mount_plate(deck_holes=pts)
    for x, y in pts:
        assert not solid_at(p, x, y, 0.5)
    for x, y in [*design.GRID, *design.SLOTS]:
        assert solid_at(p, x, y, 0.5)


@pytest.mark.parametrize(
    ("pts", "why"),
    [
        ([(0, 0), (10, 0)], "at least 3"),
        ([(41, 27), (0, 0), (-20, 0)], "board screw"),
        ([(0, 31), (0, 0), (-20, 0)], "edge"),
        ([(0, 0), (6, 0), (-20, 0)], "too close"),
    ],
)
def test_deck_holes_that_cannot_be_cut_are_refused(pts, why):
    with pytest.raises(ValueError, match=why):
        design.check_deck_holes(pts)


def test_committed_step_is_this_design(plate):
    """The print files come from the repo: rebuild them with the design.

    Inertia too: a hole that only moved leaves volume and area as they were.
    """
    step = import_step(str(HERE / "mount_plate.step"))
    assert step.volume == pytest.approx(plate.volume, rel=1e-6)
    assert step.area == pytest.approx(plate.area, rel=1e-6)
    want, got = plate.bounding_box(), step.bounding_box()
    assert tuple(got.size) == pytest.approx(tuple(want.size), abs=1e-3)
    for a, b in zip(step.matrix_of_inertia, plate.matrix_of_inertia, strict=True):
        assert a == pytest.approx(b, rel=1e-6, abs=1.0)


def test_committed_stl_is_this_design(plate, tmp_path):
    design.write_stl(plate, tmp_path / "fresh.stl")
    want = trimesh.load_mesh(tmp_path / "fresh.stl")
    got = trimesh.load_mesh(HERE / "mount_plate.stl")
    assert got.is_watertight
    assert got.volume == pytest.approx(want.volume, rel=1e-5)
    assert got.bounds == pytest.approx(want.bounds, abs=1e-3)
    assert got.moment_inertia == pytest.approx(want.moment_inertia, rel=1e-5, abs=1.0)
