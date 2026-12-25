"""The mounts' numbers: run with the command in README.md, "Re-running"."""

import math
import sys
from pathlib import Path

import pytest
from build123d import import_step
from cadstd import grid

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import design as d  # noqa: E402

PLATES = [d.PLATE_TOP[0], 35.0, 45.0, 55.0, d.PLATE_TOP[1]]


@pytest.mark.parametrize("top", PLATES)
def test_the_reflective_sensor_reaches_its_heights_on_any_plate(top):
    lo, hi = d.heights(d.REFL_SLOT, top)
    assert lo <= d.REFL_HEIGHTS[0] and hi >= d.REFL_HEIGHTS[1]


@pytest.mark.parametrize("top", PLATES)
def test_the_tof_sensor_clears_the_floor_inside_its_linear_range(top):
    # under the 200 mm of ADR-040, and high enough to pass a threshold strip
    assert 15 <= d.sensor_height("tof", top) <= 40


@pytest.mark.parametrize("cols", [d.COLS, d.NARROW_COLS])
def test_the_foot_takes_any_two_holes_on_the_grid_and_the_whole_reach(cols):
    foot = d.foot(cols)
    for y in cols:
        for x in (-d.BOLT_INSET, -d.BOLT_INSET - d.REACH[1]):
            assert not foot.is_inside((x, y, d.THICK / 2))
    assert not grid.off_grid([(y, 0) for y in cols])


@pytest.mark.parametrize("side", [1, -1])
def test_the_tof_screws_meet_the_breakouts_holes(side):
    part = d.tof_slider(side)
    z = d.TOF_SHELF_Z - 1
    for x in (-6.35, 6.35):
        for y in (side * 15 - 10.16, side * 15 + 10.16):
            assert not part.is_inside((d.TOF_CX + x, y, z))
            assert part.is_inside((d.TOF_CX + x + 1.5, y, z))


def test_nothing_hangs_below_the_plate_at_the_foot():
    assert pytest.approx(0) == d.foot().bounding_box().min.Z


def test_the_tof_spot_lands_ahead_of_the_plate_and_the_wheels():
    r = d.TOF_HEIGHT * math.tan(math.radians(d.TOF_FOV_HALF))
    assert d.TOF_CX - r > 0
    assert d.TOF_CX > d.WHEEL_D / 2 - d.AXLE_BEHIND_EDGE


def test_the_corner_sensors_can_sit_in_front_of_the_tyres():
    # at the outermost grid step; two steps back inboard are also available
    y = d.CORNER_Y + d.CORNER_SHIFT + d.TOF_OUT
    assert abs(y - d.TRACK / 2) < d.WHEEL_W / 4


def test_the_committed_step_files_match_the_design():
    for name, part in d.printed_parts().items():
        step = import_step(HERE / f"{name}.step")
        assert step.volume == pytest.approx(part.volume, rel=1e-6), name
