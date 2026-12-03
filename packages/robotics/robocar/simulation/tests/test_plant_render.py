"""The head camera's luma render, ``Plant.render_luma()`` (ADR-041 sections 1 and 4).

The geometry here is the model's: a wall straight ahead fills the middle of the
frame, a level camera sees the horizon at the frame's middle row, and so on,
from the camera figures in plant.yaml. None of them is a measured figure for
the robot's lens.
"""

import copy
import hashlib
import io
import math
import subprocess
import sys
from typing import ClassVar

import numpy as np
import pytest

from robocar_sim.arena import Surfaces
from robocar_sim.jpeg import rgb_to_ycbcr
from robocar_sim.plant import (
    FRAME_H,
    FRAME_W,
    JPEG_H,
    JPEG_W,
    Plant,
    PlantError,
    Pose,
    WheelCmd,
    default_config,
)

CONFIG = default_config()
CAM = CONFIG["camera"]
# The lens, ahead of the axle midpoint, with the head at 0/0.
LENS_X_CM = CAM["pan_axis"]["x_cm"] + CAM["tilt_axis"]["x_cm"] + CAM["lens"]["x_cm"]
S = Surfaces()
BACKGROUND = 40
BIG = [[-2000, -2000], [2000, -2000], [2000, 2000], [-2000, 2000]]
OPEN = {"floor": BIG}
FULL = WheelCmd("forward", 4095)


def wall_ahead(x_cm: float, **extra):
    return {
        "floor": BIG,
        "walls": [{"from": [x_cm, -2000], "to": [x_cm, 2000], **extra}],
    }


def pixel(frame: bytes, col: int, row: int) -> int:
    return frame[row * FRAME_W + col]


def centre(frame: bytes) -> int:
    return pixel(frame, FRAME_W // 2, FRAME_H // 2 - 1)


def shaded(luma: int, distance_cm: float) -> int:
    return math.floor(luma * max(0.4, 1.0 - distance_cm / 400.0) + 0.5)


class TestFrame:
    def test_is_forty_by_thirty_bytes(self):
        frame = Plant(OPEN, 0).render_luma(0, 0)

        assert isinstance(frame, bytes)
        assert len(frame) == FRAME_W * FRAME_H == 1200

    def test_open_floor_shows_the_horizon_at_the_middle(self):
        frame = Plant(OPEN, 0).render_luma(0, 0)

        # Above the horizon nothing is hit; below it the floor's checker.
        assert all(pixel(frame, c, 0) == BACKGROUND for c in range(FRAME_W))
        floor = {
            S.floor_luma - S.tile_contrast // 2,
            S.floor_luma + S.tile_contrast // 2,
        }
        assert {pixel(frame, c, FRAME_H - 1) for c in range(FRAME_W)} <= floor

    def test_floor_shows_both_checker_shades(self):
        frame = Plant(OPEN, 0).render_luma(0, -20)

        bottom = set(frame[(FRAME_H // 2) * FRAME_W :])
        assert bottom == {
            S.floor_luma - S.tile_contrast // 2,
            S.floor_luma + S.tile_contrast // 2,
        }

    def test_a_wall_ahead_is_its_luma_shaded_by_distance(self):
        frame = Plant(wall_ahead(50.0), 0).render_luma(0, 0)

        # The centre ray is level, so it meets the wall at the lens's distance.
        assert abs(centre(frame) - shaded(S.wall_luma, 50.0 - LENS_X_CM)) <= 1
        assert pixel(frame, 0, 0) != BACKGROUND

    def test_a_wall_further_away_is_darker(self):
        near = centre(Plant(wall_ahead(40.0), 0).render_luma(0, 0))
        far = centre(Plant(wall_ahead(200.0), 0).render_luma(0, 0))

        assert far < near

    def test_shading_stops_at_forty_percent(self):
        frame = Plant(wall_ahead(1500.0), 0).render_luma(0, 0)

        assert centre(frame) == shaded(S.wall_luma, 1500.0)

    def test_a_wall_s_own_luma_overrides_the_default(self):
        frame = Plant(wall_ahead(50.0, luma=100), 0).render_luma(0, 0)

        assert abs(centre(frame) - shaded(100, 50.0 - LENS_X_CM)) <= 1

    def test_beyond_the_floor_is_background(self):
        table = {"floor": [[-40, -40], [40, -40], [40, 40], [-40, 40]]}
        frame = Plant(table, 0).render_luma(0, 0)

        # Level, the lowest row meets the floor plane about 30 cm ahead, on the
        # table; the row just below the horizon meets it metres away, past the
        # edge.
        assert pixel(frame, FRAME_W // 2, FRAME_H - 1) != BACKGROUND
        assert pixel(frame, FRAME_W // 2, FRAME_H // 2) == BACKGROUND

    def test_a_wall_hides_the_floor_behind_it(self):
        # A wall 20 cm tall, close: the level centre ray hits it below its top.
        arena = {**wall_ahead(20.0), "surfaces": {"wall": {"height_cm": 20}}}
        frame = Plant(arena, 0).render_luma(0, 0)

        assert abs(centre(frame) - shaded(S.wall_luma, 20.0 - LENS_X_CM)) <= 1

    def test_a_low_wall_is_seen_over(self):
        arena = {**wall_ahead(30.0), "surfaces": {"wall": {"height_cm": 2}}}
        frame = Plant(arena, 0).render_luma(0, 0)

        assert pixel(frame, FRAME_W // 2, 0) == BACKGROUND

    def test_obstacles_are_drawn(self):
        box = {"box": {"center": [40, 0], "size": [10, 10]}, "luma": 70}
        cyl = {"cylinder": {"center": [40, 0], "radius_cm": 5}}
        for obstacle, luma in ((box, 70), (cyl, S.obstacle_luma)):
            frame = Plant({"floor": BIG, "obstacles": [obstacle]}, 0).render_luma(
                0, -10
            )
            # Tilted down, the centre ray meets the 20 cm obstacle's face.
            assert abs(centre(frame) - shaded(luma, 35.0 - LENS_X_CM)) <= 6, obstacle

    def test_the_chassis_heading_turns_the_view(self):
        arena = {"floor": BIG, "walls": [{"from": [-2000, 60], "to": [2000, 60]}]}
        ahead = Plant(arena, 0).render_luma(0, 0)
        turned = Plant(arena, 0, start=Pose(0.0, 0.0, 90.0)).render_luma(0, 0)

        assert pixel(ahead, FRAME_W // 2, 0) == BACKGROUND
        assert pixel(turned, FRAME_W // 2, 0) != BACKGROUND


class TestHeadAngles:
    # A wall along y = -60, to the robot's right (y grows to the left).
    # 40 cm tall, so a ray that meets it far away passes over it.
    RIGHT_WALL: ClassVar[dict] = {
        "floor": BIG,
        "walls": [{"from": [-2000, -60], "to": [2000, -60]}],
        "surfaces": {"wall": {"height_cm": 40}},
    }

    def test_pan_positive_looks_right(self):
        plant = Plant(self.RIGHT_WALL, 0)

        assert pixel(plant.render_luma(90, 0), FRAME_W // 2, 0) != BACKGROUND
        assert pixel(plant.render_luma(-90, 0), FRAME_W // 2, 0) == BACKGROUND

    def test_the_right_of_the_frame_is_to_the_right(self):
        frame = Plant(self.RIGHT_WALL, 0).render_luma(40, 0)

        assert pixel(frame, FRAME_W - 1, 0) != BACKGROUND
        assert pixel(frame, 0, 0) == BACKGROUND

    def test_tilt_negative_looks_down(self):
        plant = Plant(OPEN, 0)

        assert centre(plant.render_luma(0, -20)) != BACKGROUND
        assert centre(plant.render_luma(0, 20)) == BACKGROUND

    @pytest.mark.parametrize("bad", ["0", None, True, float("nan"), float("inf")])
    def test_bad_angles_are_refused(self, bad):
        with pytest.raises(PlantError, match="pan_deg"):
            Plant(OPEN, 0).render_luma(bad, 0)

    def test_the_camera_section_is_required(self):
        config = copy.deepcopy(CONFIG)
        del config["camera"]
        with pytest.raises(PlantError, match="camera"):
            Plant(OPEN, 0, config=config)

    def test_a_field_of_view_outside_0_180_is_refused(self):
        config = copy.deepcopy(CONFIG)
        config["camera"]["fov_diag_deg"] = 180
        with pytest.raises(PlantError, match="fov_diag_deg"):
            Plant(OPEN, 0, config=config)


class TestDeterminism:
    def test_two_plants_render_the_same_bytes(self):
        a = Plant(wall_ahead(80.0), 7).render_luma(-40, 0)
        b = Plant(wall_ahead(80.0), 7).render_luma(-40, 0)

        assert a == b

    def test_rendering_changes_nothing_the_plant_reports(self):
        quiet = Plant(wall_ahead(80.0), 7)
        watched = Plant(wall_ahead(80.0), 7)
        for i in range(30):
            if i % 3 == 0:
                watched.render_luma(i, -i % 20)
            assert watched.step(33, FULL, FULL) == quiet.step(33, FULL, FULL)

    def test_driving_at_a_wall_changes_the_frame(self):
        plant = Plant(wall_ahead(120.0), 7)
        before = plant.render_luma(0, 0)
        for _ in range(30):
            plant.step(33, FULL, FULL)

        assert plant.render_luma(0, 0) != before

    def test_frames_match_across_processes_and_the_golden_digest(self):
        """Same bytes in two fresh processes, and the bytes this file pins.

        A change to the renderer, to plant.yaml's camera or to the surface
        defaults moves the digest; so can a numpy upgrade. Either is a plant
        finding first (ADR-041 section 1): look at the frames, then re-pin.
        """
        digests = {
            subprocess.run(
                [sys.executable, "-c", GOLDEN_SCRIPT],
                check=True,
                capture_output=True,
                text=True,
            ).stdout.strip()
            for _ in range(2)
        }

        assert digests == {GOLDEN_DIGEST}


GOLDEN_SCRIPT = """
import hashlib
from robocar_sim.plant import Plant, Pose
arena = {
    "floor": [[-50, -60], [150, -60], [150, 60], [-50, 60]],
    "walls": [{"from": [150, -60], "to": [150, 60]}],
    "obstacles": [
        {"cylinder": {"center": [60, 20], "radius_cm": 6}},
        {"box": {"center": [90, -25], "size": [12, 8], "heading_deg": 30}, "luma": 60},
    ],
}
p = Plant(arena, 7, start=Pose(10.0, -5.0, 12.5))
h = hashlib.sha256()
for pan, tilt in ((0, 0), (-40, 0), (40, 0), (0, -20), (17, 9)):
    h.update(p.render_luma(pan, tilt))
print(h.hexdigest())
"""
GOLDEN_DIGEST = "d77f64d68bad23f038aef5254826573a4d11faa51657ae40883bd7ed278ca20e"


class TestPlannerFrame:
    """``Plant.render_jpeg()``: the QVGA frame the planner sends (ADR-041)."""

    def test_the_thumbnail_is_the_y_of_the_same_cast_at_forty_by_thirty(self):
        plant = Plant(wall_ahead(80.0, rgb=[200, 40, 40]), 0)
        y, _, _ = rgb_to_ycbcr(plant.render(5, -3, FRAME_W, FRAME_H))
        assert y.astype(np.uint8).tobytes() == plant.render_luma(5, -3)

    def test_a_grey_arena_renders_equal_channels(self):
        frame = Plant(wall_ahead(80.0), 0).render(0, -10, FRAME_W, FRAME_H)
        assert frame.shape == (FRAME_H, FRAME_W, 3)
        assert (frame[..., 0] == frame[..., 1]).all() and (
            frame[..., 1] == frame[..., 2]
        ).all()

    def test_surfaces_render_in_their_colour(self):
        arena = {
            **wall_ahead(50.0, rgb=[200, 40, 40]),
            "surfaces": {"floor": {"rgb": [40, 160, 40], "tile_contrast": 0}},
        }
        frame = Plant(arena, 0).render(0, 0, FRAME_W, FRAME_H)
        wall = frame[FRAME_H // 2 - 1, FRAME_W // 2].astype(int)
        floor = frame[FRAME_H - 1, FRAME_W // 2].astype(int)
        # Shading scales every channel by the same factor.
        assert wall[0] > 4 * wall[1] and wall[1] == wall[2]
        assert floor.tolist() == [40, 160, 40]

    def test_the_frame_is_a_colour_qvga_jpeg(self):
        data = Plant(wall_ahead(80.0), 0).render_jpeg(0, 0)
        assert data[:2] == b"\xff\xd8" and data[-2:] == b"\xff\xd9"
        sof = data.index(b"\xff\xc0")
        assert data[sof + 5 : sof + 9] == JPEG_H.to_bytes(2, "big") + JPEG_W.to_bytes(
            2, "big"
        )
        assert data[sof + 9] == 3 and data[sof + 11] == 0x22  # YCbCr, 4:2:0

    def test_bad_sizes_are_refused(self):
        for width, height in ((0, 30), (40, -1), (40.0, 30)):
            with pytest.raises(PlantError):
                Plant(OPEN, 0).render(0, 0, width, height)  # type: ignore[arg-type]

    def test_the_frame_decodes_to_the_render(self):
        image = pytest.importorskip("PIL.Image")
        plant = Plant(wall_ahead(80.0, rgb=[200, 120, 40]), 0)
        decoded = np.asarray(image.open(io.BytesIO(plant.render_jpeg(10, -10))))
        rendered = plant.render(10, -10, JPEG_W, JPEG_H)
        assert decoded.shape == rendered.shape == (JPEG_H, JPEG_W, 3)
        assert np.abs(decoded.astype(int) - rendered).mean() < 3

    def test_rendering_a_frame_changes_nothing_the_plant_reports(self):
        quiet = Plant(wall_ahead(80.0), 7)
        watched = Plant(wall_ahead(80.0), 7)
        for i in range(6):
            watched.render_jpeg(i, -i)
            assert watched.step(33, FULL, FULL) == quiet.step(33, FULL, FULL)

    def test_frames_match_the_golden_digest(self):
        """The bytes a planner request carries; moving them re-keys every
        cassette recorded against a plant render."""
        plant = Plant(
            wall_ahead(120.0, rgb=[200, 120, 40]), 7, start=Pose(10.0, -5.0, 12.5)
        )
        h = hashlib.sha256()
        for pan, tilt in ((0, 0), (-40, 0), (17, 9)):
            h.update(plant.render_jpeg(pan, tilt))
        assert h.hexdigest() == FRAME_DIGEST


FRAME_DIGEST = "eebea33eb28a98c47764264e6a7972793d1076bd28cd0ba8cb10a9058f976bbb"
