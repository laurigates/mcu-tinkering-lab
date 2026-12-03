"""The arena schema: what parses, what is refused and why (ADR-036)."""

import re

import pytest

from robocar_sim.arena import (
    Arena,
    ArenaError,
    Box,
    Cylinder,
    Surfaces,
    Wall,
    load_arena,
    parse_arena,
)

SQUARE = [[-50, -60], [150, -60], [150, 60], [-50, 60]]


def test_parses_the_adr_example():
    arena = parse_arena(
        {
            "floor": SQUARE,
            "walls": [{"from": [150, -60], "to": [150, 60]}],
            "obstacles": [
                {"box": {"center": [80, 0], "size": [20, 30], "heading_deg": 0}},
                {"cylinder": {"center": [40, 30], "radius_cm": 5}},
            ],
        }
    )

    assert arena == Arena(
        floor=((-50.0, -60.0), (150.0, -60.0), (150.0, 60.0), (-50.0, 60.0)),
        walls=(Wall((150.0, -60.0), (150.0, 60.0)),),
        obstacles=(Box((80.0, 0.0), (20.0, 30.0), 0.0), Cylinder((40.0, 30.0), 5.0)),
    )


def test_walls_and_obstacles_are_optional():
    arena = parse_arena({"floor": SQUARE})

    assert arena.walls == ()
    assert arena.obstacles == ()


def test_box_heading_defaults_to_zero():
    arena = parse_arena(
        {"floor": SQUARE, "obstacles": [{"box": {"center": [0, 0], "size": [1, 2]}}]}
    )

    assert arena.obstacles == (Box((0.0, 0.0), (1.0, 2.0), 0.0),)


@pytest.mark.parametrize(
    ("data", "message"),
    [
        ([], "arena: expected a mapping"),
        ({}, "arena: missing key(s) floor"),
        ({"floor": SQUARE, "wall": []}, "arena: unknown key(s) wall"),
        ({"floor": SQUARE, "size": [5, 5]}, "arena: unknown key(s) size"),
        ({"floor": "square"}, "arena.floor: expected a list"),
        ({"floor": [[0, 0], [1, 0]]}, "arena.floor: a polygon needs at least 3 points"),
        ({"floor": [[0, 0], [1, 0], [2, 0]]}, "arena.floor: the polygon has no area"),
        ({"floor": [[0, 0], [1, 0], [1]]}, "arena.floor[2]: expected [x, y]"),
        ({"floor": [[0, 0], [1, 0], [1, "1"]]}, "arena.floor[2][1]: expected a number"),
        (
            {"floor": [[0, 0], [1, 0], [1, True]]},
            "arena.floor[2][1]: expected a number",
        ),
        (
            {"floor": [[0, 0], [1, 0], [1, float("inf")]]},
            "arena.floor[2][1]: expected a finite",
        ),
        (
            {"floor": [[0, 0], [1, 0], [1, float("nan")]]},
            "arena.floor[2][1]: expected a finite",
        ),
        (
            {"floor": [[0, 0], [1, 0], [1, 1e9]]},
            "arena.floor[2][1]: 1000000000.0 is outside",
        ),
        ({"floor": SQUARE, "walls": None}, "arena.walls: expected a list"),
        (
            {"floor": SQUARE, "walls": [[0, 0, 1, 1]]},
            "arena.walls[0]: expected a mapping",
        ),
        (
            {"floor": SQUARE, "walls": [{"from": [0, 0]}]},
            "arena.walls[0]: missing key(s) to",
        ),
        (
            {"floor": SQUARE, "walls": [{"from": [0, 0], "to": [1, 1], "height": 3}]},
            "arena.walls[0]: unknown key(s) height",
        ),
        (
            {"floor": SQUARE, "walls": [{"from": [0, 0], "to": [0, 0]}]},
            "arena.walls[0]: from and to are the same point",
        ),
        (
            {"floor": SQUARE, "obstacles": [{}]},
            "arena.obstacles[0]: expected exactly one of",
        ),
        (
            {"floor": SQUARE, "obstacles": [{"sphere": {"center": [0, 0]}}]},
            "arena.obstacles[0]: unknown key(s) sphere",
        ),
        (
            {
                "floor": SQUARE,
                "obstacles": [
                    {
                        "box": {"center": [0, 0], "size": [1, 1]},
                        "cylinder": {"center": [0, 0], "radius_cm": 1},
                    }
                ],
            },
            "arena.obstacles[0]: expected exactly one of",
        ),
        (
            {
                "floor": SQUARE,
                "obstacles": [{"box": {"center": [0, 0], "size": [0, 1]}}],
            },
            "arena.obstacles[0].box.size[0]: expected a size",
        ),
        (
            {"floor": SQUARE, "obstacles": [{"box": {"center": [0, 0]}}]},
            "arena.obstacles[0].box: missing key(s) size",
        ),
        (
            {
                "floor": SQUARE,
                "obstacles": [{"box": {"center": [0, 0], "size": [1, 1], "angle": 9}}],
            },
            "arena.obstacles[0].box: unknown key(s) angle",
        ),
        (
            {
                "floor": SQUARE,
                "obstacles": [{"cylinder": {"center": [0, 0], "radius_cm": -1}}],
            },
            "arena.obstacles[0].cylinder.radius_cm: expected a size",
        ),
        (
            {
                "floor": SQUARE,
                "obstacles": [{"cylinder": {"center": [0, 0], "radius": 1}}],
            },
            "arena.obstacles[0].cylinder: unknown key(s) radius",
        ),
    ],
)
def test_refuses_with_the_key_named(data, message):
    with pytest.raises(ArenaError) as error:
        parse_arena(data)

    assert str(error.value).startswith(message)


@pytest.mark.parametrize(
    ("point", "inside"),
    [
        ((0, 0), True),
        ((149.9, 59.9), True),
        ((150.1, 0), False),
        ((0, -60.1), False),
        ((-50.1, 0), False),
    ],
)
def test_on_floor_of_a_rectangle(point, inside):
    arena = parse_arena({"floor": SQUARE})

    assert arena.on_floor(*point) is inside


def test_on_floor_of_a_concave_floor():
    # An L: the notch at the top right is not floor.
    arena = parse_arena(
        {"floor": [[0, 0], [100, 0], [100, 50], [50, 50], [50, 100], [0, 100]]}
    )

    assert arena.on_floor(25, 75)
    assert arena.on_floor(75, 25)
    assert not arena.on_floor(75, 75)
    # Left of the L, level with its upper arm: the edges that close the
    # polygon (the fifth and sixth) are what put this point outside.
    assert not arena.on_floor(-10, 75)


def test_load_arena_reads_yaml(tmp_path):
    path = tmp_path / "table.yaml"
    path.write_text("floor:\n  - [0, 0]\n  - [80, 0]\n  - [80, 60]\n  - [0, 60]\n")

    assert load_arena(path) == Arena(
        floor=((0.0, 0.0), (80.0, 0.0), (80.0, 60.0), (0.0, 60.0))
    )


def test_load_arena_reports_bad_yaml(tmp_path):
    path = tmp_path / "broken.yaml"
    path.write_text("floor: [unclosed\n")

    with pytest.raises(ArenaError, match="not valid YAML"):
        load_arena(path)


# --- surfaces (ADR-041 section 3) ---------------------------------------------


def test_surfaces_default_when_absent():
    arena = parse_arena({"floor": SQUARE})

    assert arena.surfaces == Surfaces()
    assert arena.surfaces.floor_luma == 90
    assert arena.surfaces.wall_luma == 230
    assert arena.surfaces.obstacle_luma == 170


def test_surfaces_take_partial_overrides():
    arena = parse_arena(
        {
            "floor": SQUARE,
            "surfaces": {
                "floor": {"tile_cm": 30},
                "wall": {"luma": 180, "height_cm": 60},
                "obstacle": {},
            },
        }
    )

    assert arena.surfaces == Surfaces(tile_cm=30.0, wall_luma=180, wall_height_cm=60.0)


def test_walls_and_obstacles_take_their_own_luma():
    arena = parse_arena(
        {
            "floor": SQUARE,
            "walls": [{"from": [150, -60], "to": [150, 60], "luma": 170}],
            "obstacles": [
                {"box": {"center": [80, 0], "size": [20, 30]}, "luma": 60},
                {"cylinder": {"center": [40, 30], "radius_cm": 5}},
            ],
        }
    )

    assert arena.walls[0].luma == 170
    assert arena.obstacles[0].luma == 60
    assert arena.obstacles[1].luma is None
    assert arena.wall_rgb(arena.walls[0]) == (170, 170, 170)
    assert arena.obstacle_rgb(arena.obstacles[1]) == (170, 170, 170)
    assert arena.floor_rgb() == (90, 90, 90)


def test_rgb_stands_in_for_luma_and_an_item_s_own_wins():
    arena = parse_arena(
        {
            "floor": SQUARE,
            "surfaces": {
                "floor": {"rgb": [120, 100, 80]},
                "wall": {"rgb": [200, 190, 160]},
            },
            "walls": [
                {"from": [150, -60], "to": [150, 60]},
                {"from": [-50, -60], "to": [-50, 60], "rgb": [10, 20, 30]},
                {"from": [0, -60], "to": [0, 60], "luma": 40},
            ],
            "obstacles": [
                {"cylinder": {"center": [40, 30], "radius_cm": 5}, "rgb": [255, 0, 0]}
            ],
        }
    )

    assert arena.floor_rgb() == (120, 100, 80)
    assert [arena.wall_rgb(w) for w in arena.walls] == [
        (200, 190, 160),
        (10, 20, 30),
        (40, 40, 40),
    ]
    assert arena.obstacle_rgb(arena.obstacles[0]) == (255, 0, 0)


@pytest.mark.parametrize(
    ("surfaces", "message"),
    [
        ([], "arena.surfaces: expected a mapping"),
        ({"sky": {}}, "arena.surfaces: unknown key(s) sky"),
        ({"floor": {"colour": 1}}, "arena.surfaces.floor: unknown key(s) colour"),
        ({"wall": {"tile_cm": 1}}, "arena.surfaces.wall: unknown key(s) tile_cm"),
        (
            {"floor": {"luma": 256}},
            "arena.surfaces.floor.luma: expected an integer 0..255",
        ),
        (
            {"floor": {"luma": 1.5}},
            "arena.surfaces.floor.luma: expected an integer 0..255",
        ),
        (
            {"floor": {"luma": True}},
            "arena.surfaces.floor.luma: expected an integer 0..255",
        ),
        ({"floor": {"tile_cm": 0}}, "arena.surfaces.floor.tile_cm: expected a size"),
        (
            {"floor": {"tile_contrast": -1}},
            "arena.surfaces.floor.tile_contrast: expected",
        ),
        (
            {"obstacle": {"height_cm": -2}},
            "arena.surfaces.obstacle.height_cm: expected a size",
        ),
        (
            {"wall": {"luma": 1, "rgb": [1, 1, 1]}},
            "arena.surfaces.wall: give luma or rgb, not both",
        ),
        ({"floor": {"rgb": [1, 2]}}, "arena.surfaces.floor.rgb: expected [r, g, b]"),
        (
            {"floor": {"rgb": [1, 2, 300]}},
            "arena.surfaces.floor.rgb[2]: expected an integer",
        ),
    ],
)
def test_bad_surfaces_are_refused(surfaces, message):
    with pytest.raises(ArenaError, match=re.escape(message)):
        parse_arena({"floor": SQUARE, "surfaces": surfaces})


@pytest.mark.parametrize(
    ("entry", "message"),
    [
        (
            {"walls": [{"from": [0, 0], "to": [1, 0], "luma": -1}]},
            "arena.walls[0].luma: expected an integer 0..255",
        ),
        (
            {"obstacles": [{"luma": 3}]},
            "arena.obstacles[0]: expected exactly one of box, cylinder",
        ),
        (
            {
                "obstacles": [
                    {"cylinder": {"center": [0, 0], "radius_cm": 1}, "luma": "x"}
                ]
            },
            "arena.obstacles[0].luma: expected an integer 0..255",
        ),
        (
            {"walls": [{"from": [0, 0], "to": [1, 0], "luma": 1, "rgb": [1, 1, 1]}]},
            "arena.walls[0]: give luma or rgb, not both",
        ),
        (
            {"obstacles": [{"rgb": [1, 1, 1]}]},
            "arena.obstacles[0]: expected exactly one of box, cylinder",
        ),
        (
            {
                "obstacles": [
                    {"cylinder": {"center": [0, 0], "radius_cm": 1}, "rgb": "red"}
                ]
            },
            "arena.obstacles[0].rgb: expected [r, g, b]",
        ),
    ],
)
def test_bad_item_luma_is_refused(entry, message):
    with pytest.raises(ArenaError, match=re.escape(message)):
        parse_arena({"floor": SQUARE, **entry})
