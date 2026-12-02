"""Surface textures for the head camera's render (robocar_sim.texture, ADR-041 section 3)."""

import re
import subprocess
import sys
from dataclasses import replace
from typing import ClassVar

import numpy as np
import pytest

from robocar_sim.arena import Surfaces, parse_arena
from robocar_sim.plant import Plant, Pose
from robocar_sim.texture import (
    BRICK_CM,
    COURSE_CM,
    GRAIN_CM,
    MORTAR_RGB,
    face_colour,
    floor_colour,
    solid_colour,
    unit_hash,
)

BASE = (150, 110, 70)


def grid(x0, x1, y0, y1, step=1.0):
    xs = np.arange(x0, x1, step) + step / 2
    ys = np.arange(y0, y1, step) + step / 2
    return np.meshgrid(xs, ys)


class TestHash:
    def test_is_in_unit_range_and_repeatable(self):
        a = unit_hash(3, np.arange(-500, 500), 7)
        assert a.min() >= 0.0 and a.max() <= 1.0
        assert np.array_equal(a, unit_hash(3, np.arange(-500, 500), 7))

    def test_spreads_over_the_range(self):
        a = unit_hash(1, np.arange(10_000))
        assert 0.45 < a.mean() < 0.55
        assert len(np.unique(np.floor(a * 10))) == 10

    def test_salt_and_key_order_matter(self):
        keys = np.arange(100)
        assert not np.array_equal(unit_hash(1, keys), unit_hash(2, keys))
        assert not np.array_equal(unit_hash(keys, 5), unit_hash(5, keys))

    def test_pinned_values(self):
        """The hash is part of every textured frame's bytes."""
        got = unit_hash(1, np.array([0.0, 1.0, -1.0, 12345.0]), 2)
        assert np.array_equal(np.floor(got * 1e9), PINNED)


PINNED = np.array([496114875.0, 55880816.0, 138990931.0, 984739386.0])


class TestFloor:
    def test_checker_without_grain_is_the_old_checker(self):
        x, y = grid(-40, 40, -40, 40)
        got = floor_colour(Surfaces(), BASE, x, y)
        odd = np.mod(np.floor(x / 20) + np.floor(y / 20), 2.0) != 0.0
        want = np.where(odd[..., None], np.array(BASE) + 12.0, np.array(BASE) - 12.0)
        assert np.array_equal(got, want)

    def test_planks_tone_boards_and_darken_seams(self):
        s = replace(
            Surfaces(),
            floor_pattern="planks",
            tile_cm=14.0,
            plank_cm=90.0,
            tile_contrast=30,
        )
        x, y = grid(0, 400, 0, 140, 0.25)
        got = floor_colour(s, BASE, x, y)[..., 0] - BASE[0]
        # Board tones fall within the contrast; seams sit at -contrast.
        assert got.min() == -30.0
        assert np.all((got == -30.0) | (np.abs(got) <= 15.0))
        # A seam runs along every board edge in y.
        on_edge = np.isclose(np.mod(y, 14.0), 0.125)
        assert np.all(got[on_edge] == -30.0)
        # Rows of boards are toned apart.
        mid = got[np.isclose(np.mod(y, 14.0), 7.125)]
        assert len(np.unique(mid)) > 10

    def test_tiles_have_light_grout(self):
        s = replace(Surfaces(), floor_pattern="tiles", tile_cm=30.0, tile_contrast=20)
        x, y = grid(0, 120, 0, 120, 0.25)
        got = floor_colour(s, BASE, x, y)[..., 1] - BASE[1]
        assert got.max() == 20.0
        assert np.all((got == 20.0) | (np.abs(got) <= 10.0))
        inside = got[(np.mod(x, 30.0) > 1) & (np.mod(y, 30.0) > 1)]
        assert len(np.unique(inside)) == 16  # one tone per tile

    def test_grain_is_bounded_per_cell_and_grey(self):
        s = replace(Surfaces(), floor_grain=10)
        x, y = grid(0.5, 19.5, 0.5, 19.5, 0.25)  # inside one even checker tile
        got = floor_colour(s, BASE, x, y) - (np.array(BASE) - 12.0)
        assert np.abs(got).max() <= 5.0
        assert np.allclose(got[..., 0], got[..., 2], atol=1e-9)
        # Constant within a grain cell.
        cell = (np.floor(x / GRAIN_CM) == 7) & (np.floor(y / GRAIN_CM) == 9)
        assert len(np.unique(got[cell][:, 0])) == 1
        assert len(np.unique(got[..., 0])) > 50


class TestFace:
    def test_plain_without_grain_is_the_colour(self):
        s, z = grid(0, 50, 0, 30)
        assert np.array_equal(
            face_colour(BASE, "plain", 24, 0, 0, s, z),
            np.broadcast_to(BASE, (*s.shape, 3)),
        )

    def test_brick_courses_are_staggered_in_mortar(self):
        s, z = grid(0, 96, 0, 30, 0.25)
        got = face_colour(BASE, "brick", 30, 0, 0, s, z)
        mortar = np.all(got == MORTAR_RGB, axis=-1)
        assert np.all(mortar[np.mod(z, COURSE_CM) < 1.0])

        # Head joints of course 0 at multiples of BRICK_CM, of course 1 half a brick on.
        def joint(course, at):
            row = (np.floor(z / COURSE_CM) == course) & (np.mod(z, COURSE_CM) > 2)
            return mortar[row & np.isclose(s, at + 0.125)]

        assert np.all(joint(0, BRICK_CM)) and not np.any(joint(1, BRICK_CM))
        assert np.all(joint(1, BRICK_CM / 2)) and not np.any(joint(0, BRICK_CM / 2))
        brick = got[~mortar][:, 0] - BASE[0]
        assert np.abs(brick).max() <= 15.0 and len(np.unique(brick)) > 5

    def test_salt_sets_one_face_apart_from_another(self):
        s, z = grid(0, 96, 0, 30, 0.5)
        assert not np.array_equal(
            face_colour(BASE, "brick", 30, 8, 0, s, z),
            face_colour(BASE, "brick", 30, 8, 1, s, z),
        )

    def test_solid_grain(self):
        x, y = grid(0, 10, 0, 10, 0.5)
        got = solid_colour(BASE, 12, 3, x, y, np.zeros_like(x)) - np.array(BASE)
        assert 0 < np.abs(got).max() <= 6.0


class TestSchema:
    def test_defaults_are_untextured(self):
        s = parse_arena({"floor": [[0, 0], [1, 0], [1, 1]]}).surfaces
        assert (
            s.floor_pattern,
            s.floor_grain,
            s.wall_pattern,
            s.wall_grain,
            s.obstacle_grain,
        ) == (
            "checker",
            0,
            "plain",
            0,
            0,
        )

    def test_textures_parse_and_a_wall_may_set_its_own(self):
        arena = parse_arena(
            {
                "floor": [[0, 0], [100, 0], [100, 100]],
                "surfaces": {
                    "floor": {"pattern": "planks", "plank_cm": 90, "grain": 8},
                    "wall": {"pattern": "plain", "contrast": 30, "grain": 4},
                    "obstacle": {"grain": 6},
                },
                "walls": [
                    {"from": [0, 0], "to": [100, 0]},
                    {"from": [0, 0], "to": [0, 100], "pattern": "brick"},
                ],
            }
        )
        s = arena.surfaces
        assert (s.floor_pattern, s.plank_cm, s.floor_grain) == ("planks", 90.0, 8)
        assert (s.wall_contrast, s.wall_grain, s.obstacle_grain) == (30, 4, 6)
        assert [arena.wall_pattern(w) for w in arena.walls] == ["plain", "brick"]

    @pytest.mark.parametrize(
        ("surfaces", "walls", "message"),
        [
            (
                {"floor": {"pattern": "carpet"}},
                [],
                "arena.surfaces.floor.pattern: expected one of",
            ),
            (
                {"wall": {"pattern": "planks"}},
                [],
                "arena.surfaces.wall.pattern: expected one of",
            ),
            (
                {"floor": {"grain": 300}},
                [],
                "arena.surfaces.floor.grain: expected an integer",
            ),
            (
                {"floor": {"plank_cm": 0}},
                [],
                "arena.surfaces.floor.plank_cm: expected a size",
            ),
            (
                {"obstacle": {"pattern": "brick"}},
                [],
                "arena.surfaces.obstacle: unknown key(s) pattern",
            ),
            (
                {},
                [{"from": [0, 0], "to": [1, 0], "pattern": 3}],
                "arena.walls[0].pattern: expected one of",
            ),
        ],
    )
    def test_bad_textures_are_refused(self, surfaces, walls, message):
        from robocar_sim.arena import ArenaError

        with pytest.raises(ArenaError, match=re.escape(message)):
            parse_arena(
                {
                    "floor": [[0, 0], [1, 0], [1, 1]],
                    "surfaces": surfaces,
                    "walls": walls,
                }
            )


TEXTURED = {
    "floor": [[-50, -60], [150, -60], [150, 60], [-50, 60]],
    "surfaces": {
        "floor": {
            "rgb": [176, 132, 86],
            "pattern": "planks",
            "tile_cm": 14,
            "grain": 10,
        },
        "wall": {"rgb": [222, 216, 204], "grain": 6},
        "obstacle": {"grain": 8},
    },
    "walls": [
        {"from": [150, -60], "to": [150, 60], "pattern": "brick", "rgb": [158, 78, 58]},
        {"from": [-50, 60], "to": [150, 60]},
    ],
    "obstacles": [
        {"cylinder": {"center": [60, 20], "radius_cm": 6}, "rgb": [40, 90, 160]},
        {"box": {"center": [90, -25], "size": [12, 8], "heading_deg": 30}},
    ],
}


class TestRender:
    def test_texture_changes_the_frame_but_not_the_readings(self):
        plain = {k: v for k, v in TEXTURED.items() if k != "surfaces"}
        a = Plant(TEXTURED, 7, start=Pose(10.0, -5.0, 12.5))
        b = Plant(plain, 7, start=Pose(10.0, -5.0, 12.5))
        assert a.render_luma(0, 0) != b.render_luma(0, 0)
        assert a.step(33, *_full()) == b.step(33, *_full())

    def test_the_brick_wall_shows_its_mortar(self):
        p = Plant(TEXTURED, 7, start=Pose(100.0, 0.0, 0.0))
        rgb = p.render(0, 10, 320, 240).astype(int)
        # Mortar is greyer than brick: some pixels near-neutral, most red-dominant.
        spread = rgb[..., 0] - rgb[..., 2]
        assert (spread > 50).mean() > 0.3 and (spread < 30).mean() > 0.05

    def test_frames_match_across_processes_and_the_golden_digest(self):
        digests = {
            subprocess.run(
                [sys.executable, "-c", SCRIPT],
                check=True,
                capture_output=True,
                text=True,
            ).stdout.strip()
            for _ in range(2)
        }
        assert digests == {TEXTURED_DIGEST}


def _full():
    from robocar_sim.plant import WheelCmd

    return WheelCmd("forward", 4095), WheelCmd("forward", 4095)


SCRIPT = f"""
import hashlib
from robocar_sim.plant import Plant, Pose
p = Plant({TEXTURED!r}, 7, start=Pose(10.0, -5.0, 12.5))
h = hashlib.sha256()
for pan, tilt in ((0, 0), (-40, 0), (40, 0), (0, -20), (17, 9)):
    h.update(p.render_jpeg(pan, tilt))
print(h.hexdigest())
"""
TEXTURED_DIGEST = "6b195082822668c025f0403049c6d68a4c1fa84f64683880995bb6894ba4d3f6"


class TestCeiling:
    def test_absent_by_default_and_parsed_with_a_room_height(self):
        floor = [[0, 0], [1, 0], [1, 1]]
        assert parse_arena({"floor": floor}).surfaces.ceiling_height_cm is None
        arena = parse_arena({"floor": floor, "surfaces": {"ceiling": {}}})
        assert arena.surfaces.ceiling_height_cm == 250.0
        assert arena.ceiling_rgb() == (235, 235, 235)
        arena = parse_arena(
            {
                "floor": floor,
                "surfaces": {"ceiling": {"rgb": [240, 236, 228], "height_cm": 180}},
            }
        )
        assert (arena.surfaces.ceiling_height_cm, arena.ceiling_rgb()) == (
            180.0,
            (240, 236, 228),
        )

    @pytest.mark.parametrize(
        ("ceiling", "message"),
        [
            ({"height_cm": 0}, "arena.surfaces.ceiling.height_cm: expected a size"),
            (
                {"luma": 1, "rgb": [1, 1, 1]},
                "arena.surfaces.ceiling: give luma or rgb, not both",
            ),
            ({"pattern": "brick"}, "arena.surfaces.ceiling: unknown key(s) pattern"),
            ([], "arena.surfaces.ceiling: expected a mapping"),
        ],
    )
    def test_bad_ceilings_are_refused(self, ceiling, message):
        from robocar_sim.arena import ArenaError

        with pytest.raises(ArenaError, match=re.escape(message)):
            parse_arena(
                {"floor": [[0, 0], [1, 0], [1, 1]], "surfaces": {"ceiling": ceiling}}
            )

    def test_a_rising_ray_meets_the_ceiling(self):
        big = [[-2000, -2000], [2000, -2000], [2000, 2000], [-2000, 2000]]
        open_room = Plant({"floor": big}, 7)
        roofed = Plant(
            {
                "floor": big,
                "surfaces": {"ceiling": {"rgb": [240, 230, 200], "height_cm": 100}},
            },
            7,
        )
        sky = open_room.render(0, 0, 40, 30)
        top = roofed.render(0, 0, 40, 30)
        assert np.all(sky[0] == 40)  # nothing above without a ceiling
        # The ceiling's colour, unshaded like the floor.
        assert top[0, 20].tolist() == [240, 230, 200]
        # Below the horizon nothing changes.
        assert np.array_equal(sky[-5:], top[-5:])

    def test_the_viewer_carries_the_ceiling(self):
        from robocar_sim.trace_view import surface_textures

        arena = parse_arena(
            {
                "floor": [[0, 0], [10, 0], [10, 10]],
                "surfaces": {"ceiling": {"height_cm": 200}},
            }
        )
        assert surface_textures(arena)["ceiling"] == {
            "height_cm": 200.0,
            "rgb": [235, 235, 235],
        }
        assert (
            surface_textures(parse_arena({"floor": [[0, 0], [1, 0], [1, 1]]}))[
                "ceiling"
            ]
            is None
        )


class TestGround:
    TABLE: ClassVar[list] = [[-40, -50], [60, -50], [60, 50], [-40, 50]]

    def test_absent_by_default_and_continues_the_floor(self):
        floor = [[0, 0], [1, 0], [1, 1]]
        assert parse_arena({"floor": floor}).surfaces.ground is None
        arena = parse_arena(
            {
                "floor": floor,
                "surfaces": {
                    "floor": {"rgb": [1, 2, 3], "pattern": "planks"},
                    "ground": {},
                },
            }
        )
        g = arena.surfaces.ground
        assert (g.depth_cm, g.rgb, g.pattern, g.tile_cm) == (
            0.0,
            (1, 2, 3),
            "planks",
            20.0,
        )

    def test_its_own_look_and_depth(self):
        arena = parse_arena(
            {
                "floor": [[0, 0], [1, 0], [1, 1]],
                "surfaces": {
                    "ground": {"depth_cm": 75, "luma": 120, "pattern": "tiles"}
                },
            }
        )
        g = arena.surfaces.ground
        assert (g.depth_cm, g.rgb, g.pattern) == (75.0, (120, 120, 120), "tiles")

    @pytest.mark.parametrize(
        ("ground", "message"),
        [
            ({"depth_cm": -1}, "arena.surfaces.ground.depth_cm: expected a depth"),
            ({"pattern": "brick"}, "arena.surfaces.ground.pattern: expected one of"),
            (
                {"luma": 1, "rgb": [1, 1, 1]},
                "arena.surfaces.ground: give luma or rgb, not both",
            ),
            ({"height_cm": 3}, "arena.surfaces.ground: unknown key(s) height_cm"),
        ],
    )
    def test_bad_grounds_are_refused(self, ground, message):
        from robocar_sim.arena import ArenaError

        with pytest.raises(ArenaError, match=re.escape(message)):
            parse_arena(
                {"floor": [[0, 0], [1, 0], [1, 1]], "surfaces": {"ground": ground}}
            )

    def test_past_the_table_edge_the_room_floor_shows(self):
        bare = Plant({"floor": self.TABLE}, 7, start=Pose(44.0, 0.0, 0.0))
        roomy = Plant(
            {
                "floor": self.TABLE,
                "surfaces": {"ground": {"depth_cm": 75, "rgb": [150, 146, 138]}},
            },
            7,
            start=Pose(44.0, 0.0, 0.0),
        )
        a, b = bare.render(0, 0, 40, 30), roomy.render(0, 0, 40, 30)
        assert np.all(a[-1] == 40)  # past the edge: nothing
        assert np.all(
            np.abs(b[-1].astype(int) - [150, 146, 138]) <= 12
        )  # the room's checker
        assert np.array_equal(a[:15], b[:15])  # above the horizon nothing changes

    def test_at_depth_zero_the_floor_is_unchanged_where_it_covers(self):
        floor = {
            "floor": self.TABLE,
            "surfaces": {"floor": {"pattern": "planks", "grain": 6}},
        }
        roomy = {**floor, "surfaces": {**floor["surfaces"], "ground": {}}}
        a = Plant(floor, 7, start=Pose(0.0, 0.0, 0.0)).render(0, -20, 80, 60)
        b = Plant(roomy, 7, start=Pose(0.0, 0.0, 0.0)).render(0, -20, 80, 60)
        hit = np.any(a != 40, axis=-1)
        assert hit.any() and np.array_equal(a[hit], b[hit])
        assert not np.any(np.all(b[30:] == 40, axis=-1))  # no gaps below the horizon

    def test_the_viewer_bakes_the_ground_around_the_floor(self):
        from robocar_sim.trace_view import (
            GROUND_MARGIN_CM,
            GROUND_MAX_TEXELS,
            surface_textures,
        )

        arena = parse_arena(
            {"floor": self.TABLE, "surfaces": {"ground": {"depth_cm": 75, "luma": 120}}}
        )
        g = surface_textures(arena)["ground"]
        assert (g["depth_cm"], g["base"]) == (75.0, [120, 120, 120])
        assert (g["x0"], g["y0"]) == (-40 - GROUND_MARGIN_CM, -50 - GROUND_MARGIN_CM)
        assert max(g["w"], g["h"]) <= GROUND_MAX_TEXELS
        assert g["w"] * g["cm"] >= 100 + 2 * GROUND_MARGIN_CM
        assert surface_textures(parse_arena({"floor": self.TABLE}))["ground"] is None
