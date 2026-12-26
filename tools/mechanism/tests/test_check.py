"""The clash sweep on synthetic designs: no servo, no board."""

from types import SimpleNamespace

import pytest
from build123d import Box, Cylinder, Part, Pos, Rot
from mechanism import check
from mechanism.check import Body


def two_blocks(gap: float, same_group=False, allow=()):
    a = Body("a", Box(10, 10, 10), "g1", printed=True, allow=set(allow))
    b = Body("b", Pos(10 + gap, 0, 0) * Box(10, 10, 10), "g1" if same_group else "g2")
    return [a, b]


def test_overlap_between_groups_is_a_clash_with_its_volume():
    (c,) = check.clashes(two_blocks(-2))
    assert (c["a"], c["b"]) == ("a", "b")
    assert abs(c["mm3"] - 200) < 0.01


def test_touching_faces_are_not_a_clash():
    assert check.clashes(two_blocks(0)) == []


def test_bodies_in_one_group_may_overlap():
    assert check.clashes(two_blocks(-2, same_group=True)) == []


def test_an_allowed_pair_is_excused_and_listed():
    bodies = two_blocks(-2, allow=["b"])
    assert check.clashes(bodies) == []
    assert check.excused(bodies) == ["a / b"]


def arm_design():
    """A 30 mm arm on a pan joint that swings into a post at +90 only."""

    def assembly(pan, tilt):
        arm = Rot(0, 0, pan) * Pos(15, 0, 0) * Box(30, 4, 4)
        post = Pos(0, 25, 0) * Box(4, 4, 10)
        return [Body("arm", arm, "moving", printed=True), Body("post", post, "base")]

    return SimpleNamespace(assembly=assembly)


def test_the_sweep_names_the_pose_that_clashes():
    result = check.sweep(arm_design())
    assert set(result) == {f"pan 90 tilt {t}" for t in check.TILT_SWEEP}


def test_a_design_can_name_its_own_joints_and_poses():
    d = arm_design()
    d.JOINTS = ("yaw", "unused")
    d.SWEEP = [(0, 0), (90, 0)]
    assert list(check.sweep(d)) == ["yaw 90 unused 0"]


def test_the_wall_gate_is_tools_enclosures():
    thinnest = check._enclosure_thickness().thinnest
    assert abs(thinnest(Box(20, 20, 0.5)).mm - 0.5) < 0.02


def test_a_design_without_grid_holes_has_no_grid_report():
    """Existing designs opt out by not declaring GRID_HOLES; check.json keeps
    its old shape for them."""
    assert check.grid_report(SimpleNamespace()) is None


def test_grid_holes_on_the_10_mm_grid_pass():
    d = SimpleNamespace(GRID_HOLES={"plate": [(0, 0), (10, 0), (10, 20)]})
    assert check.grid_report(d) == {}


def test_an_off_grid_hole_is_named_by_part_and_fails_the_gate():
    d = SimpleNamespace(
        GRID_HOLES={"ok": [(0, 0), (20, 0)], "bad": [(5, 5), (15.4, 5)]}
    )
    assert check.grid_report(d) == {"bad": [[15.4, 5]]}
    assert check.failed({"clashes": {}, "grid_off": {"bad": [[15.4, 5]]}})
    assert not check.failed({"clashes": {}, "grid_off": {}})
    assert not check.failed({"clashes": {}})


def test_the_wall_floor_defaults_to_cadstd_min_wall():
    floor = check.wall_floor(SimpleNamespace())
    assert floor == {"mm": 2.0, "reason": "cadstd.MIN_WALL"}


def test_a_design_may_lower_its_wall_floor_with_a_reason():
    d = SimpleNamespace(WALL_FLOOR=1.0, WALL_FLOOR_REASON="MJF webs, see README")
    assert check.wall_floor(d) == {"mm": 1.0, "reason": "MJF webs, see README"}


def test_a_lowered_wall_floor_without_a_reason_is_refused():
    with pytest.raises(ValueError, match="WALL_FLOOR_REASON"):
        check.wall_floor(SimpleNamespace(WALL_FLOOR=1.0))


def test_a_design_importing_cadstd_min_wall_keeps_the_default_floor():
    """pan-tilt/print does ``from cadstd import MIN_WALL``; that name must not
    be read as a floor declaration."""
    assert check.wall_floor(SimpleNamespace(MIN_WALL=2.0))["mm"] == 2.0


def parts(**mm):
    return {name: {"thinnest_mm": v} for name, v in mm.items()}


def test_walls_under_the_floor_are_named_by_part():
    floor = {"mm": 2.0, "reason": "cadstd.MIN_WALL"}
    assert check.thin_walls(parts(a=2.0, b=1.2, c=3.0), floor) == {"b": 1.2}


def test_a_wall_at_the_floor_within_the_gate_tolerance_passes():
    """thinnest() samples on a grid, so a 2.0 mm wall can read 1.97."""
    floor = {"mm": 2.0, "reason": "cadstd.MIN_WALL"}
    assert check.thin_walls(parts(a=1.97), floor) == {}


def test_a_thin_wall_fails_the_gate():
    assert check.failed({"clashes": {}, "thin_walls": {"b": 1.2}})
    assert not check.failed({"clashes": {}, "thin_walls": {}})


def turning_design(gap: float, allow=()):
    """A disc turning in a fixed ring, ``gap`` per side, and a cap screwed to
    the ring 0.1 mm above it: only the disc moves."""

    def assembly(pan, tilt):
        disc = Rot(0, 0, pan) * Cylinder(10, 5)
        ring = Cylinder(20, 5) - Cylinder(10 + gap, 5)
        cap = Pos(0, 0, 5.1) * (Cylinder(20, 5) - Cylinder(12, 5))
        return [
            Body("disc", disc, "moving", printed=True, allow=set(allow)),
            Body("ring", ring, "base", printed=True),
            Body("cap", cap, "cap", printed=True),
        ]

    return SimpleNamespace(assembly=assembly, SWEEP=[(0, 0), (30, 0), (90, 0)])


def test_a_small_gap_between_moving_parts_is_a_near_miss():
    clashes, near = check.walk(turning_design(0.05))
    assert clashes == {}
    (n,) = near  # not ring/cap: 0.1 mm apart, but neither moves
    assert (n["a"], n["b"]) == ("disc", "ring")
    assert abs(n["mm"] - 0.05) < 0.001
    assert n["pose"] == "pan 0 tilt 0"
    assert len(n["at"]) == 3


def test_a_gap_at_the_limit_is_not_a_near_miss():
    assert check.walk(turning_design(check.NEAR_MISS_MM))[1] == []


def test_an_allowed_pair_is_not_a_near_miss():
    assert check.walk(turning_design(0.05, allow=["ring"]))[1] == []


def passing_design():
    """An arm that passes a post: 5 mm away at rest, 0.3 mm at pan 90."""

    def assembly(pan, tilt):
        arm = Rot(0, 0, pan) * Pos(15, 0, 0) * Box(30, 4, 4)
        post = Pos(0, 32.3, 0) * Box(4, 4, 10)
        return [Body("arm", arm, "moving", printed=True), Body("post", post, "base")]

    return SimpleNamespace(assembly=assembly, SWEEP=[(0, 0), (45, 0), (90, 0)])


def test_a_near_miss_names_the_pose_where_the_gap_is_smallest():
    (n,) = check.walk(passing_design())[1]
    assert (n["pose"], n["mm"]) == ("pan 90 tilt 0", 0.3)


def test_two_bodies_with_one_name_are_refused():
    """Gaps are kept by name, so a repeat would hide one of the two."""
    d = passing_design()
    one = d.assembly
    d.assembly = lambda *pose: [*one(*pose), Body("post", Box(1, 1, 1), "base")]
    with pytest.raises(ValueError, match="post"):
        check.walk(d)


def test_a_clashing_pair_is_a_clash_and_not_a_near_miss():
    d = arm_design()
    clashes, near = check.walk(d)
    assert clashes == check.sweep(d) != {}
    assert near == []


def test_a_pair_that_stays_put_is_measured_once(monkeypatch):
    """The distance query is slow on real parts, so a relative position seen
    before is not measured again."""
    d = turning_design(0.05)
    d.SWEEP = [(0, 0), (0, 10), (30, 0), (0, 20)]
    calls = []
    real = check._gap
    monkeypatch.setattr(check, "_gap", lambda *p: calls.append(p) or real(*p))
    check.walk(d)
    # ring/cap once; disc/ring and disc/cap at pan 0 and at pan 30.
    assert len(calls) == 5


def test_near_misses_do_not_fail_the_gate():
    """Report only: the 0.5 or 0.6 mm limit waits for the coupon (ADR-035)."""
    assert not check.failed({"clashes": {}, "near_misses": [{"mm": 0.0}]})


def hollow() -> Part:
    return Box(20, 20, 20) - Pos(2, 0, 0) * Box(4, 5, 6)


def test_a_sealed_cavity_is_found_with_its_volume_and_place():
    (c,) = check.cavities(hollow())
    assert c == {"mm3": 120.0, "at": [2.0, 0.0, 0.0]}


def test_an_escape_hole_opens_the_cavity():
    assert check.cavities(hollow() - Pos(2, 0, 5) * Cylinder(1.25, 12)) == []


def test_holes_and_pockets_are_not_cavities():
    part = Box(20, 20, 20) - Cylinder(3, 20) - Pos(7, 7, 8) * Box(3, 3, 6)
    assert check.cavities(part) == []


def test_every_solid_of_a_part_is_searched():
    pair = Part(children=[Box(5, 5, 5), Pos(40, 0, 0) * hollow()])
    assert [c["mm3"] for c in check.cavities(pair)] == [120.0]


@pytest.mark.parametrize("process", ["mjf", "sla", None])
def test_a_sealed_cavity_fails_where_it_traps_material(process):
    d = SimpleNamespace(**({"PROCESS": process} if process else {}))
    found = {"box": {"cavities": check.cavities(hollow())}, "lid": {}}
    sealed = check.sealed_cavities(d, found)
    assert list(sealed) == ["box"]
    assert check.failed({"clashes": {}, "sealed_cavities": sealed})


def test_a_sealed_cavity_in_fdm_is_reported_only():
    """Filament leaves nothing in a void, so it is a note there."""
    found = {"box": {"cavities": check.cavities(hollow())}}
    assert check.sealed_cavities(SimpleNamespace(PROCESS="fdm"), found) == {}


def test_the_report_holds_both_and_fails_on_the_cavity(tmp_path):
    design = tmp_path / "hollow"
    design.mkdir()
    (design / "design.py").write_text(
        """
from build123d import Box, Pos, Rot
from mechanism.check import Body

SWEEP = [(0, 0), (90, 0)]
PART = Box(20, 20, 20) - Box(5, 5, 5)


def printed_parts():
    return {"block": PART}


def assembly(pan, tilt):
    other = Pos(20.2, 0, 0) * Rot(pan, 0, 0) * Box(20, 20, 20)
    return [Body("block", PART, "a", printed=True), Body("other", other, "b")]
"""
    )
    assert check.main([str(design)]) == 1
    r = check.report(design)
    assert r["sealed_cavities"]["block"][0]["mm3"] == 125.0
    assert r["parts"]["block"]["cavities"] == r["sealed_cavities"]["block"]
    assert [n["mm"] for n in r["near_misses"]] == [0.2]
    assert r["near_miss_limit_mm"] == check.NEAR_MISS_MM
