"""The plant: determinism, rangefinders, floor sensors, contacts, motors (ADR-036).

Distances here are properties of the model's geometry (a wall 150 cm away
reads 150 cm less the sensor's mount). None of them is a measured figure for
the robot: plant.yaml holds estimates.
"""

import copy
import itertools

import pytest

from robocar_sim.arena import ArenaError
from robocar_sim.plant import (
    DRIVES,
    Floor,
    Plant,
    PlantError,
    Pose,
    Ranges,
    WheelCmd,
    default_config,
)

TICK_MS = 33
FULL = WheelCmd("forward", 4095)
COAST = WheelCmd("coast")
BRAKE = WheelCmd("brake")

# The default robot description's geometry, read once so the tests below state
# distances from the same figures the plant uses.
CONFIG = default_config()
FRONT_EDGE_CM = CONFIG["chassis"]["front_overhang_cm"]
FRONT_SENSOR_CM = CONFIG["rangefinders"]["front"]["x_cm"]
REAR_SENSOR_CM = -CONFIG["rangefinders"]["rear"]["x_cm"]
HALF_TRACK_CM = CONFIG["wheels"]["track_cm"] / 2
HALF_WHEELBASE_CM = CONFIG["wheels"]["wheelbase_cm"] / 2

# A room 200 cm long with a wall across each end and none along the sides.
ROOM = {
    "floor": [[-50, -60], [150, -60], [150, 60], [-50, 60]],
    "walls": [
        {"from": [150, -60], "to": [150, 60]},
        {"from": [-50, -60], "to": [-50, 60]},
    ],
}
# Open floor: nothing to see and nothing to hit.
OPEN = {"floor": [[-1000, -1000], [1000, -1000], [1000, 1000], [-1000, 1000]]}
# A table top: the floor ends and there is no wall.
TABLE = {"floor": [[-50, -50], [50, -50], [50, 50], [-50, 50]]}


def quiet_config(**rangefinders):
    """The default robot with no rangefinder noise, so a range is exact."""
    config = copy.deepcopy(CONFIG)
    config["rangefinders"]["noise_cm"] = 0.0
    config["rangefinders"].update(rangefinders)
    return config


def hold(plant, command, ms, right=None):
    """Hold one command for ``ms`` in 33 ms steps; return every reading."""
    return [
        plant.step(TICK_MS, command, right or command) for _ in range(ms // TICK_MS)
    ]


def script(plant):
    """Every driver state, a turn, and a run into the far wall."""
    readings = hold(plant, WheelCmd("forward", 2457), 1000)
    readings += hold(
        plant, WheelCmd("forward", 3000), 500, right=WheelCmd("forward", 1500)
    )
    readings += hold(plant, COAST, 500)
    readings += hold(
        plant, WheelCmd("reverse", 2457), 300, right=WheelCmd("forward", 2457)
    )
    readings += hold(plant, BRAKE, 300)
    readings += hold(plant, FULL, 4000)
    return readings


class TestDeterminism:
    def test_two_plants_with_the_same_arguments_give_identical_readings(self):
        first = script(Plant(ROOM, 7, start=Pose(0.0, 0.0, 0.0)))
        second = script(Plant(ROOM, 7, start=Pose(0.0, 0.0, 0.0)))

        assert first == second
        assert any(r.collided for r in first), "the script should reach the wall"

    def test_the_seed_changes_the_range_noise_and_nothing_else(self):
        first = script(Plant(ROOM, 7))
        second = script(Plant(ROOM, 8))

        assert [r.pose for r in first] == [r.pose for r in second]
        assert [r.range_cm for r in first] != [r.range_cm for r in second]

    def test_a_long_step_equals_the_same_time_in_short_steps(self):
        long_step = Plant(OPEN, 1)
        short_steps = Plant(OPEN, 1)

        after_long = long_step.step(TICK_MS, FULL, WheelCmd("forward", 2000))
        for _ in range(TICK_MS):
            after_short = short_steps.step(1, FULL, WheelCmd("forward", 2000))

        assert after_long.pose == after_short.pose
        assert after_long.at_ms == after_short.at_ms == TICK_MS

    def test_nothing_is_written_to_the_working_directory(self, tmp_path, monkeypatch):
        monkeypatch.chdir(tmp_path)

        script(Plant(ROOM, 3))

        assert list(tmp_path.iterdir()) == []


class TestRangefinders:
    def test_front_and_rear_read_the_distance_to_a_wall(self):
        plant = Plant(ROOM, 0, start=Pose(0.0, 0.0, 0.0), config=quiet_config())

        reading = plant.step(1, COAST, COAST)

        # The walls are 150 cm ahead of and 50 cm behind the centre of the wheels.
        assert reading.range_cm == Ranges(
            front=round(150 - FRONT_SENSOR_CM), rear=round(50 - REAR_SENSOR_CM)
        )

    def test_the_default_noise_stays_within_a_centimetre_or_two(self):
        plant = Plant(ROOM, 5)

        fronts = {r.range_cm.front for r in hold(plant, COAST, 3300)}

        assert fronts <= {137, 138, 139, 140, 141}
        assert len(fronts) > 1, "noise_cm is above zero by default"

    def test_the_ray_ignores_the_robots_own_chassis(self):
        # Both sensors mounted at the centre of the wheels, well inside the outline.
        inside = quiet_config(
            front={"x_cm": 0.0, "y_cm": 0.0, "heading_deg": 0.0},
            rear={"x_cm": 0.0, "y_cm": 0.0, "heading_deg": 180.0},
        )
        plant = Plant(ROOM, 0, config=inside)

        reading = plant.step(1, COAST, COAST)

        assert reading.range_cm == Ranges(front=150, rear=50)

    @pytest.mark.parametrize(
        ("wall_cm", "expected"),
        [
            (1.0, None),  # closer than the sensor's 2 cm
            (2.0, 2),
            (250.0, 250),
            (400.0, 400),
            (401.0, None),  # past the sensor's 400 cm
            (900.0, None),
        ],
    )
    def test_reads_none_outside_2_to_400_cm(self, wall_cm, expected):
        wall_x = FRONT_SENSOR_CM + wall_cm
        arena = {
            "floor": [[-50, -60], [1000, -60], [1000, 60], [-50, 60]],
            "walls": [{"from": [wall_x, -60], "to": [wall_x, 60]}],
        }
        plant = Plant(arena, 0, config=quiet_config())

        reading = plant.step(1, COAST, COAST)

        assert reading.range_cm == Ranges(front=expected, rear=None)

    @pytest.mark.parametrize(
        ("drive", "sensor", "near_x", "far_x"),
        [("forward", "front", 150, 250), ("reverse", "rear", -150, -250)],
    )
    def test_held_against_a_wall_the_sensor_does_not_read_through_it(
        self, drive, sensor, near_x, far_x
    ):
        # The sensors sit on the chassis edges, and a chassis held on a wall
        # rests a fraction of a millimetre past the wall's line.
        arena = {
            "floor": [[-300, -60], [300, -60], [300, 60], [-300, 60]],
            "walls": [
                {"from": [near_x, -60], "to": [near_x, 60]},
                {"from": [far_x, -60], "to": [far_x, 60]},
            ],
        }
        plant = Plant(arena, 0, config=quiet_config())

        readings = hold(plant, WheelCmd(drive, 4095), 6000)

        held = [getattr(r.range_cm, sensor) for r in readings if r.collided]
        assert len(held) > 30, "the run should end held against the near wall"
        assert set(held) == {None}

    def test_nothing_in_sight_reads_none(self):
        reading = Plant(OPEN, 0).step(1, COAST, COAST)

        assert reading.range_cm == Ranges(front=None, rear=None)

    @pytest.mark.parametrize(
        "obstacle",
        [
            {"box": {"center": [60, 0], "size": [20, 30], "heading_deg": 0}},
            {"cylinder": {"center": [60, 0], "radius_cm": 10}},
        ],
    )
    def test_sees_obstacles(self, obstacle):
        arena = {**OPEN, "obstacles": [obstacle]}
        plant = Plant(arena, 0, config=quiet_config())

        reading = plant.step(1, COAST, COAST)

        # Both obstacles' near faces are 50 cm from the centre of the wheels.
        assert reading.range_cm == Ranges(front=round(50 - FRONT_SENSOR_CM), rear=None)

    def test_a_turned_box_is_seen_at_its_corner(self):
        square = {"box": {"center": [60, 0], "size": [20, 20], "heading_deg": 0}}
        diamond = {"box": {"center": [60, 0], "size": [20, 20], "heading_deg": 45}}

        flat = Plant({**OPEN, "obstacles": [square]}, 0, config=quiet_config()).step(
            1, COAST, COAST
        )
        turned = Plant({**OPEN, "obstacles": [diamond]}, 0, config=quiet_config()).step(
            1, COAST, COAST
        )

        # The corner of the turned box is 10 * sqrt(2) cm from its centre.
        assert flat.range_cm.front == round(50 - FRONT_SENSOR_CM)
        assert turned.range_cm.front == round(60 - 14.142 - FRONT_SENSOR_CM)

    @pytest.mark.parametrize(
        ("mount", "expected"),
        [
            # 40 cm to the left, level with the box, whose near face is at x = 50.
            ({"x_cm": 8.0, "y_cm": 40.0, "heading_deg": 0.0}, 42),
            ({"x_cm": 8.0, "y_cm": -40.0, "heading_deg": 0.0}, None),
            # At the centre of the wheels, turned to the left toward the box's centre
            # (atan2(40, 60) = 33.69 deg): 50 / cos(33.69 deg) = 60.1 cm.
            ({"x_cm": 0.0, "y_cm": 0.0, "heading_deg": 33.69}, 60),
            ({"x_cm": 0.0, "y_cm": 0.0, "heading_deg": -33.69}, None),
        ],
    )
    def test_a_mount_off_the_centre_line_or_turned_looks_from_where_it_is(
        self, mount, expected
    ):
        # One box, ahead of the robot and to its left: y is left, and a
        # mount's heading grows counter-clockwise like every other angle.
        arena = {**OPEN, "obstacles": [{"box": {"center": [60, 40], "size": [20, 20]}}]}
        plant = Plant(arena, 0, config=quiet_config(front=mount))

        assert plant.step(1, COAST, COAST).range_cm.front == expected

    def test_a_side_mount_turns_with_the_robot(self):
        # Facing +y, a mount 8 cm ahead and 40 cm to the left is at (-40, 8)
        # and looks along +y at the box's near face, y = 50.
        arena = {
            **OPEN,
            "obstacles": [{"box": {"center": [-40, 60], "size": [20, 20]}}],
        }
        mount = {"x_cm": 8.0, "y_cm": 40.0, "heading_deg": 0.0}
        plant = Plant(
            arena, 0, start=Pose(0.0, 0.0, 90.0), config=quiet_config(front=mount)
        )

        assert plant.step(1, COAST, COAST).range_cm.front == 42

    @pytest.mark.parametrize(("heading_deg", "expected"), [(30, 42), (-30, 76)])
    def test_a_long_box_turns_counter_clockwise_with_its_heading(
        self, heading_deg, expected
    ):
        # 60 x 10 cm, centred 10 cm to the left of the ray along y = 0. Turned
        # counter-clockwise its near end comes down across the ray, which
        # enters it at x = 80 - 27.3; turned clockwise the far end does, at
        # x = 80 + 7.3. The sensor is 11 cm ahead of the centre of the wheels.
        box = {
            "box": {"center": [80, 10], "size": [60, 10], "heading_deg": heading_deg}
        }
        plant = Plant({**OPEN, "obstacles": [box]}, 0, config=quiet_config())

        assert plant.step(1, COAST, COAST).range_cm.front == expected

    def test_the_rear_sensor_looks_along_the_heading_reversed(self):
        # Facing +y in the room: no wall ahead or behind, only at the x ends.
        reading = Plant(
            ROOM, 0, start=Pose(0.0, 0.0, 90.0), config=quiet_config()
        ).step(1, COAST, COAST)
        assert reading.range_cm == Ranges(front=None, rear=None)

        # Facing the near wall: the far one is behind.
        reading = Plant(
            ROOM, 0, start=Pose(0.0, 0.0, 180.0), config=quiet_config()
        ).step(1, COAST, COAST)
        assert reading.range_cm == Ranges(
            front=round(50 - FRONT_SENSOR_CM), rear=round(150 - REAR_SENSOR_CM)
        )


class TestFloorSensors:
    def test_on_the_table_both_sensors_read_floor(self):
        reading = Plant(TABLE, 0).step(1, COAST, COAST)

        assert reading.floor == Floor(front=True, rear=True)
        assert not reading.off_floor

    def test_the_front_sensor_passes_the_edge_before_the_wheels_do(self):
        plant = Plant(TABLE, 0, start=Pose(20.0, 0.0, 0.0))

        readings = hold(plant, WheelCmd("forward", 2000), 3000)

        first_no_floor = next(i for i, r in enumerate(readings) if not r.floor.front)
        first_off = next(i for i, r in enumerate(readings) if r.off_floor)
        assert first_no_floor < first_off
        at_edge = readings[first_no_floor]
        assert at_edge.floor.rear, "the rear sensor is still over the table"
        assert not at_edge.off_floor
        # The front wheels are past the edge at x = 50.
        assert readings[first_off].pose.x_cm > 50.0 - HALF_WHEELBASE_CM
        assert not any(r.collided for r in readings), "a table edge is not a wall"

    def test_the_rear_sensor_passes_the_edge_when_reversing(self):
        plant = Plant(TABLE, 0, start=Pose(-20.0, 0.0, 0.0))

        readings = hold(plant, WheelCmd("reverse", 2000), 3000)

        first_no_floor = next(i for i, r in enumerate(readings) if not r.floor.rear)
        first_off = next(i for i, r in enumerate(readings) if r.off_floor)
        assert first_no_floor < first_off
        assert readings[first_no_floor].floor.front

    @pytest.mark.parametrize(("mount_y_cm", "floor"), [(30.0, False), (-30.0, True)])
    def test_a_sensor_off_the_centre_line_turns_with_the_robot(self, mount_y_cm, floor):
        # At (-30, 0) facing +y, a sensor 7 cm ahead and 30 cm to the left is
        # at (-60, 7), past the table's edge at x = -50; 30 cm to the right it
        # is at (0, 7). Both wheels are on the table.
        config = copy.deepcopy(CONFIG)
        config["floor_sensors"]["front"] = {"x_cm": 7.0, "y_cm": mount_y_cm}
        plant = Plant(TABLE, 0, start=Pose(-30.0, 0.0, 90.0), config=config)

        reading = plant.step(1, COAST, COAST)

        assert reading.floor == Floor(front=floor, rear=True)
        assert not reading.off_floor

    @pytest.mark.parametrize("side", [1, -1])
    def test_one_side_past_the_edge_is_off_the_floor(self, side):
        # The centre of the wheels and both sensors are on the table; the
        # front and rear wheels on one side are not.
        y = side * (50.0 - HALF_TRACK_CM + 1.0)

        reading = Plant(TABLE, 0, start=Pose(0.0, y, 0.0)).step(1, COAST, COAST)

        assert reading.off_floor
        assert reading.floor == Floor(front=True, rear=True)

    def test_both_front_wheels_past_the_edge_are_off_the_floor(self):
        x = 50.0 - HALF_WHEELBASE_CM + 1.0

        reading = Plant(TABLE, 0, start=Pose(x, 0.0, 0.0)).step(1, COAST, COAST)

        assert reading.off_floor

    def test_on_three_wheels_the_robot_stands(self):
        # A table with its front left quarter cut away from (4, 4): the front
        # left wheel is over the gap, the other three and both sensors are not.
        arena = {"floor": [[-50, -50], [50, -50], [50, 4], [4, 4], [4, 50], [-50, 50]]}
        alone = {"floor": [[-50, -50], [4, -50], [4, 50], [-50, 50]]}

        three = Plant(arena, 0).step(1, COAST, COAST)
        rear_only = Plant(alone, 0).step(1, COAST, COAST)

        assert not three.off_floor
        assert rear_only.off_floor, "with both front wheels out it tips"

    def test_off_floor_clears_when_the_wheels_are_back(self):
        plant = Plant(TABLE, 0, start=Pose(49.0, 0.0, 0.0))

        went_off = hold(plant, WheelCmd("forward", 2000), 1000)
        came_back = hold(plant, WheelCmd("reverse", 2000), 3000)

        assert went_off[-1].off_floor
        assert not came_back[-1].off_floor


class TestContacts:
    def test_full_duty_at_a_wall_for_five_seconds_does_not_enter_it(self):
        plant = Plant(ROOM, 0)

        readings = hold(plant, FULL, 5000)

        front_edge = readings[-1].pose.x_cm + FRONT_EDGE_CM
        assert abs(front_edge - 150.0) <= 1.0
        assert readings[-1].collided
        assert not readings[0].collided
        deepest = max(r.pose.x_cm for r in readings) + FRONT_EDGE_CM
        assert deepest - 150.0 <= 1.0, "nor at any step on the way"

    def test_blocked_wheels_stall_at_the_wall_face(self):
        """A blocked chassis stalls its wheels (they do not slip).

        Free-running wheels behind a blocked chassis would push it about
        0.6 cm into the wall, where the overlap correction balances the drive.
        """
        plant = Plant(ROOM, 0)

        readings = hold(plant, FULL, 5000)

        assert abs(readings[-1].pose.x_cm + FRONT_EDGE_CM - 150.0) <= 0.2
        # Held still against the wall, to the 0.001 the stepper reports.
        assert readings[-1].to_message()["pose"] == readings[-30].to_message()["pose"]

    @pytest.mark.parametrize(
        "obstacle",
        [
            {"box": {"center": [70, 0], "size": [20, 60], "heading_deg": 0}},
            {"cylinder": {"center": [70, 0], "radius_cm": 10}},
        ],
    )
    def test_does_not_enter_an_obstacle(self, obstacle):
        plant = Plant({**OPEN, "obstacles": [obstacle]}, 0)

        readings = hold(plant, FULL, 5000)

        # Both near faces are at x = 60 on the robot's centre line.
        assert abs(readings[-1].pose.x_cm + FRONT_EDGE_CM - 60.0) <= 1.0
        assert readings[-1].collided

    def test_collided_clears_after_backing_off(self):
        plant = Plant(ROOM, 0, start=Pose(120.0, 0.0, 0.0))

        at_wall = hold(plant, FULL, 2000)
        backed_off = hold(plant, WheelCmd("reverse", 3000), 1000)

        assert at_wall[-1].collided
        assert not backed_off[-1].collided
        assert backed_off[-1].pose.x_cm < at_wall[-1].pose.x_cm - 5.0

    def test_a_step_that_starts_in_contact_reports_it_though_it_ends_clear(self):
        # The front edge starts 0.1 cm from the wall at x = 150.
        plant = Plant(ROOM, 0, start=Pose(150.0 - FRONT_EDGE_CM - 0.1, 0.0, 0.0))
        back = WheelCmd("reverse", 4095)

        into = plant.step(300, FULL, FULL)
        away = plant.step(1000, back, back)
        after = plant.step(TICK_MS, back, back)

        assert into.collided
        # Touching for the first part of this step and far from the wall at its end.
        assert away.collided
        assert away.pose.x_cm < into.pose.x_cm - 20.0
        assert not after.collided

    def test_free_running_never_reports_a_collision(self):
        assert not any(r.collided for r in hold(Plant(OPEN, 0), FULL, 3000))

    def test_a_start_inside_a_wall_is_refused(self):
        with pytest.raises(PlantError, match="start: the chassis overlaps"):
            Plant(ROOM, 0, start=Pose(148.0, 0.0, 0.0))


def speeds_cm_s(readings):
    xs = [0.0] + [r.pose.x_cm for r in readings]
    return [(b - a) / (TICK_MS / 1000) for a, b in itertools.pairwise(xs)]


class TestMotors:
    def test_brake_stops_shorter_than_coast_from_the_same_speed(self):
        distances = {}
        for name, stop in (("coast", COAST), ("brake", BRAKE)):
            plant = Plant(OPEN, 0)
            at_speed = hold(plant, FULL, 2000)[-1]
            stopping = hold(plant, stop, 5000)
            assert stopping[-1].pose == stopping[-10].pose, f"{name} comes to rest"
            distances[name] = stopping[-1].pose.x_cm - at_speed.pose.x_cm

        assert 0.0 < distances["brake"] < distances["coast"]

    def test_a_coasting_gearbox_drags(self):
        def coasted(config):
            plant = Plant(OPEN, 0, config=config)
            at_speed = hold(plant, FULL, 2000)[-1]
            return hold(plant, COAST, 5000)[-1].pose.x_cm - at_speed.pose.x_cm

        free = copy.deepcopy(CONFIG)
        free["motor"]["coast_drag_nm"] = 0.0

        assert coasted(CONFIG) < coasted(free) / 2

    def test_a_timed_quarter_turn_ends_short_of_ninety_degrees(self):
        # The firmware's rotate as the twin traces it: ccw at 60 % duty after
        # its five-tick ramp, for motion_bound_rotate_ms(90) = 819 ms
        # (MOTION_ROTATE_DEG_PER_S 110, 25 ticks), then coast. The estimate is
        # set a little above the plant's steady 109 deg/s on purpose
        # (head_aim.h), and the ramp costs more, so the turn ends short (about
        # 72), not past.
        plant = Plant(OPEN, 0)
        for duty in (546, 996, 1446, 1896, 2346) + (2457,) * 20:
            plant.step(TICK_MS, WheelCmd("reverse", duty), WheelCmd("forward", duty))
        heading = hold(plant, COAST, 3000)[-1].pose.heading_deg

        assert 60.0 < heading < 90.0

    def test_33_ms_steps_are_stable(self):
        config = CONFIG
        no_load_cm_s = (
            config["supply_v"]
            / config["motor"]["back_emf_v_s_per_rad"]
            * config["wheels"]["diameter_cm"]
            / 2
        )

        speeds = speeds_cm_s(hold(Plant(OPEN, 0), FULL, 10000))

        # Bounded by the speed where the back EMF equals the supply.
        assert max(speeds) < no_load_cm_s
        # Rises to a steady speed with no overshoot and no growth.
        assert all(b >= a - 1e-6 for a, b in itertools.pairwise(speeds))
        assert speeds[-1] > 0.8 * no_load_cm_s
        assert max(speeds[-30:]) - min(speeds[-30:]) < 1e-3 * speeds[-1]

    def test_speed_follows_the_duty(self):
        half = speeds_cm_s(hold(Plant(OPEN, 0), WheelCmd("forward", 2048), 4000))[-1]
        full = speeds_cm_s(hold(Plant(OPEN, 0), FULL, 4000))[-1]

        assert 0.4 * full < half < 0.6 * full

    def test_speed_follows_the_supply_voltage(self):
        low = copy.deepcopy(CONFIG)
        low["supply_v"] = 3.0

        at_3v = speeds_cm_s(hold(Plant(OPEN, 0, config=low), FULL, 4000))[-1]
        at_5v = speeds_cm_s(hold(Plant(OPEN, 0), FULL, 4000))[-1]

        assert 0.5 * at_5v < at_3v < 0.7 * at_5v

    def test_a_duty_too_small_to_overcome_friction_does_not_move_the_robot(self):
        readings = hold(Plant(OPEN, 0), WheelCmd("forward", 100), 2000)

        assert readings[-1].pose == Pose(0.0, 0.0, 0.0)

    def test_coast_and_brake_leave_a_resting_robot_at_rest(self):
        for stop in (COAST, BRAKE):
            readings = hold(Plant(OPEN, 0, start=Pose(3.0, 4.0, 30.0)), stop, 1000)
            assert readings[-1].pose == Pose(3.0, 4.0, pytest.approx(30.0))

    def test_reverse_drives_backward(self):
        readings = hold(Plant(OPEN, 0), WheelCmd("reverse", 3000), 2000)

        assert readings[-1].pose.x_cm < -20.0
        assert readings[-1].pose.y_cm == pytest.approx(0.0, abs=1e-9)

    def test_opposite_wheels_turn_in_place_counter_clockwise(self):
        plant = Plant(OPEN, 0)

        readings = hold(
            plant, WheelCmd("reverse", 3000), 500, right=WheelCmd("forward", 3000)
        )

        assert readings[-1].pose.heading_deg > 30.0
        assert readings[-1].pose.x_cm == pytest.approx(0.0, abs=1e-6)
        assert readings[-1].pose.y_cm == pytest.approx(0.0, abs=1e-6)

    def test_a_slower_right_wheel_curves_to_the_right(self):
        # Slowed by well over the turn scrub (a 17 % difference would not
        # curve at all: test_with_the_turn_scrub_...).
        readings = hold(Plant(OPEN, 0), FULL, 500, right=WheelCmd("forward", 1500))

        assert -90.0 < readings[-1].pose.heading_deg < -5.0
        assert readings[-1].pose.y_cm < 0.0
        assert readings[-1].pose.x_cm > 0.0

    def test_with_the_turn_scrub_a_gentle_curve_needs_a_larger_difference(self):
        # A gentle curve drags the tyres sideways as a sharp one does: the
        # sides need a torque difference above the turn scrub to curve at all.
        config = with_figures(motor=SCRUBBING)

        def heading(right_duty):
            plant = Plant(OPEN, 0, config=config)
            readings = hold(plant, FULL, 500, right=WheelCmd("forward", right_duty))
            return readings[-1].pose.heading_deg

        assert heading(2000) > -2.0
        assert heading(1500) < -5.0

    def test_heading_90_drives_along_y(self):
        readings = hold(Plant(OPEN, 0, start=Pose(0.0, 0.0, 90.0)), FULL, 1000)

        assert readings[-1].pose.y_cm > 20.0
        assert readings[-1].pose.x_cm == pytest.approx(0.0, abs=1e-6)
        assert readings[-1].pose.heading_deg == pytest.approx(90.0)

    def test_heading_wraps_into_plus_minus_180(self):
        plant = Plant(OPEN, 0, start=Pose(0.0, 0.0, 170.0))

        readings = hold(
            plant, WheelCmd("reverse", 3000), 600, right=WheelCmd("forward", 3000)
        )

        assert all(-180.0 <= r.pose.heading_deg <= 180.0 for r in readings)
        assert readings[-1].pose.heading_deg < 0.0, "turned past 180 and wrapped"


def with_figures(wheels=None, motor=None):
    config = copy.deepcopy(CONFIG)
    config["wheels"].update(wheels or {})
    config["motor"].update(motor or {})
    return config


# The turn scrub plant.yaml derives, stated here so the tests below hold
# whatever the shipped estimate becomes.
SCRUB_NM = 0.02
SCRUBBING = {"turn_scrub_nm": SCRUB_NM}
SPIN_LEFT = WheelCmd("reverse", 3000)
SPIN_RIGHT = WheelCmd("forward", 3000)


class TestSkidSteer:
    """Four wheels, two motors per channel: the turn is slower and loads the motors."""

    def test_the_yaw_rate_is_divided_by_the_skid_factor(self):
        # Without the scrub load the wheels turn alike whatever the skid
        # factor, so the heading scales by its inverse.
        def heading(skid_factor):
            config = with_figures({"skid_factor": skid_factor}, {"turn_scrub_nm": 0.0})
            plant = Plant(OPEN, 0, config=config)
            return hold(plant, SPIN_LEFT, 330, right=SPIN_RIGHT)[-1].pose.heading_deg

        assert heading(1.5) == pytest.approx(heading(1.0) / 1.5, rel=1e-9)

    def test_the_skid_factor_leaves_a_straight_run_alone(self):
        def run(skid_factor):
            plant = Plant(OPEN, 0, config=with_figures({"skid_factor": skid_factor}))
            return hold(plant, FULL, 1000)[-1].pose

        assert run(1.5) == run(1.0)

    def test_the_turn_scrub_slows_a_turn_in_place(self):
        def heading(scrub):
            plant = Plant(OPEN, 0, config=with_figures(motor={"turn_scrub_nm": scrub}))
            return hold(plant, SPIN_LEFT, 330, right=SPIN_RIGHT)[-1].pose.heading_deg

        assert 0.0 < heading(SCRUB_NM) < 0.8 * heading(0.0)

    def test_the_turn_scrub_leaves_a_straight_run_alone(self):
        def run(scrub):
            plant = Plant(OPEN, 0, config=with_figures(motor={"turn_scrub_nm": scrub}))
            return hold(plant, FULL, 1000)[-1].pose

        assert run(SCRUB_NM) == run(0.0)

    def test_a_turn_needs_more_duty_to_start_than_a_straight_run(self):
        duty = WheelCmd("forward", 700)
        back = WheelCmd("reverse", 700)

        config = with_figures(motor=SCRUBBING)

        straight = hold(Plant(OPEN, 0, config=config), duty, 1000)[-1].pose
        turn = hold(Plant(OPEN, 0, config=config), back, 1000, right=duty)[-1].pose

        assert straight.x_cm > 1.0
        assert abs(turn.heading_deg) < 1.0

    def test_the_turn_scrub_never_turns_the_robot_further(self):
        # It pulls the two sides toward one speed: a coasting turn slows to a
        # stop and never reverses.
        plant = Plant(OPEN, 0, config=with_figures(motor=SCRUBBING))
        hold(plant, SPIN_LEFT, 330, right=SPIN_RIGHT)
        headings = [r.pose.heading_deg for r in hold(plant, COAST, 2000)]

        assert all(b >= a - 1e-9 for a, b in itertools.pairwise(headings))
        assert headings[-1] == headings[-2], "at rest"

    def test_a_braked_side_is_dragged_round_by_the_other(self):
        # A pivot: the left side brakes and the right drives. The scrub pulls
        # the braked side forward, so the robot curves about a point inside
        # the left wheels rather than pivoting on them.
        plant = Plant(OPEN, 0, config=with_figures(motor=SCRUBBING))

        readings = hold(plant, BRAKE, 1000, right=WheelCmd("forward", 4095))

        assert readings[-1].pose.heading_deg > 10.0
        assert readings[-1].pose.x_cm > 0.0

    def test_a_channel_carries_both_its_motors_stall_current(self):
        # Held against a wall at full duty both sides stall; each channel
        # carries two motors' stall current (WIRING.md, "The 5 V current
        # budget"): about 3.3 A, against the TB6612FNG's 1.2 A continuous.
        plant = Plant(ROOM, 0, start=Pose(150.0 - FRONT_EDGE_CM - 0.1, 0.0, 0.0))
        hold(plant, FULL, 1000)

        stall = CONFIG["motor"]["stall_current_a"]
        left, right = plant.channel_current_a()
        assert left == pytest.approx(2 * stall, rel=0.02)
        assert right == pytest.approx(2 * stall, rel=0.02)

    def test_one_motor_per_channel_halves_the_channel_current(self):
        plant = Plant(ROOM, 0, start=Pose(150.0 - FRONT_EDGE_CM - 0.1, 0.0, 0.0))
        single = Plant(
            ROOM,
            0,
            start=Pose(150.0 - FRONT_EDGE_CM - 0.1, 0.0, 0.0),
            config=with_figures(motor={"per_channel": 1}),
        )
        hold(plant, FULL, 1000)
        hold(single, FULL, 1000)

        assert single.channel_current_a()[0] == pytest.approx(
            plant.channel_current_a()[0] / 2
        )


class TestStep:
    def test_at_ms_is_the_sum_of_the_steps(self):
        plant = Plant(OPEN, 0)

        first = plant.step(33, COAST, COAST)
        second = plant.step(7, COAST, COAST)

        assert (first.at_ms, second.at_ms, plant.at_ms) == (33, 40, 40)

    @pytest.mark.parametrize("dt_ms", [0, -1, 1001, 33.0, "33", True, None])
    def test_refuses_a_bad_dt(self, dt_ms):
        with pytest.raises(PlantError, match="dt_ms"):
            Plant(OPEN, 0).step(dt_ms, COAST, COAST)

    def test_refuses_a_command_that_is_not_a_wheel_cmd(self):
        with pytest.raises(PlantError, match="WheelCmd"):
            Plant(OPEN, 0).step(33, "forward", COAST)

    def test_the_message_has_the_stepper_fields(self):
        message = (
            Plant(ROOM, 0, config=quiet_config()).step(33, COAST, COAST).to_message()
        )

        assert message == {
            "t": "reading",
            "at_ms": 33,
            "pose": {"x_cm": 0.0, "y_cm": 0.0, "heading_deg": 0.0},
            "range_cm": {
                "front": round(150 - FRONT_SENSOR_CM),
                "rear": round(50 - REAR_SENSOR_CM),
            },
            "floor": {"front": True, "rear": True},
            "collided": False,
            "off_floor": False,
        }


class TestWheelCmd:
    @pytest.mark.parametrize("drive", DRIVES)
    def test_accepts_the_four_driver_states(self, drive):
        assert WheelCmd(drive, 4095).drive == drive

    @pytest.mark.parametrize("drive", ["stop", "FORWARD", "", None, 1])
    def test_refuses_another_drive(self, drive):
        with pytest.raises(PlantError, match="drive"):
            WheelCmd(drive, 0)

    @pytest.mark.parametrize("duty", [-1, 4096, 100.0, "100", True, None])
    def test_refuses_a_duty_outside_the_pca9685_counts(self, duty):
        with pytest.raises(PlantError, match="duty"):
            WheelCmd("forward", duty)


class TestArguments:
    @pytest.mark.parametrize("seed", [-1, 1.5, "7", True, None])
    def test_refuses_a_bad_seed(self, seed):
        with pytest.raises(PlantError, match="seed"):
            Plant(OPEN, seed)

    def test_refuses_a_start_that_is_not_a_pose(self):
        with pytest.raises(PlantError, match="start"):
            Plant(OPEN, 0, start=(0, 0, 0))

    def test_refuses_a_start_that_is_not_finite(self):
        with pytest.raises(PlantError, match=r"start\.x_cm"):
            Plant(OPEN, 0, start=Pose(float("nan"), 0.0, 0.0))

    def test_an_invalid_arena_is_an_arena_error(self):
        with pytest.raises(ArenaError, match="arena: missing key"):
            Plant({}, 0)


class TestConfig:
    def test_the_default_description_states_what_the_repo_holds(self):
        # 5 V from the buck (WIRING.md); 2..400 cm accepted (ultrasonic_core.h).
        assert CONFIG["supply_v"] == 5.0
        assert (CONFIG["rangefinders"]["min_cm"], CONFIG["rangefinders"]["max_cm"]) == (
            2,
            400,
        )
        assert set(CONFIG["rangefinders"]) >= {"front", "rear"}
        assert set(CONFIG["floor_sensors"]) == {"front", "rear"}

    def test_the_default_description_is_read_from_the_package(
        self, tmp_path, monkeypatch
    ):
        (tmp_path / "plant.yaml").write_text("supply_v: 99\n")
        monkeypatch.chdir(tmp_path)

        assert default_config() == CONFIG

    def test_refuses_an_unknown_key(self):
        config = copy.deepcopy(CONFIG)
        config["chassis"]["mass_kg"] = 0.6

        with pytest.raises(
            PlantError, match=r"config\.chassis: unknown key\(s\) mass_kg"
        ):
            Plant(OPEN, 0, config=config)

    def test_refuses_a_missing_key(self):
        config = copy.deepcopy(CONFIG)
        del config["wheels"]["track_cm"]

        with pytest.raises(
            PlantError, match=r"config\.wheels: missing key\(s\) track_cm"
        ):
            Plant(OPEN, 0, config=config)

    @pytest.mark.parametrize(
        ("section", "key", "value"),
        [
            ("wheels", "diameter_cm", 0),
            ("wheels", "track_cm", -13),
            ("wheels", "wheelbase_cm", 0),
            ("wheels", "skid_factor", 0.9),
            ("motor", "per_channel", 0),
            ("motor", "per_channel", 1.5),
            ("motor", "turn_scrub_nm", -0.001),
            ("motor", "resistance_ohm", 0),
            ("motor", "inertia_kg_m2", float("inf")),
            ("motor", "rolling_resistance_nm", -0.001),
            ("motor", "coast_drag_nm", -0.001),
            ("rangefinders", "noise_cm", -1),
            ("rangefinders", "max_cm", 1),
            ("rangefinders", "min_cm", 2.5),
            ("chassis", "width_cm", "15"),
        ],
    )
    def test_refuses_a_figure_out_of_range(self, section, key, value):
        config = copy.deepcopy(CONFIG)
        config[section][key] = value

        with pytest.raises(PlantError, match=rf"config\.{section}\.{key}"):
            Plant(OPEN, 0, config=config)

    def test_refuses_an_inductance_the_integration_step_cannot_follow(self):
        config = copy.deepcopy(CONFIG)
        config["motor"]["inductance_h"] = 0.0001

        with pytest.raises(PlantError, match="integration step overshoots"):
            Plant(OPEN, 0, config=config)


# --- sense: the sensors at a pose, for a viewer ------------------------------


def test_sense_reads_the_sensors_at_a_pose_without_noise():
    plant = Plant(ROOM, seed=1, config=None)

    reading = plant.sense(Pose(30.0, 0.0, 0.0))

    # The default config's 0.3 cm noise would move a reading here by a
    # centimetre now and then; sense() adds none.
    assert reading.range_cm == Ranges(
        front=round(150 - 30 - FRONT_SENSOR_CM), rear=round(30 + 50 - REAR_SENSOR_CM)
    )
    assert reading.floor == Floor(front=True, rear=True)
    assert reading.pose == Pose(30.0, 0.0, 0.0)
    assert reading.collided is False
    assert reading.off_floor is False


def test_sense_turns_the_sensors_with_the_heading():
    plant = Plant(ROOM, seed=1, config=None)

    # Facing the -x wall at 50 cm: front and rear swap walls.
    reading = plant.sense(Pose(0.0, 0.0, 180.0))

    assert reading.range_cm.front == round(50 - FRONT_SENSOR_CM)
    assert reading.range_cm.rear == round(150 - REAR_SENSOR_CM)


def test_sense_reports_an_edge_under_the_sensors():
    plant = Plant(TABLE, seed=1, config=None)

    reading = plant.sense(Pose(49.0, 0.0, 0.0))

    assert reading.floor.front is False
    assert reading.range_cm == Ranges(front=None, rear=None)


def test_sense_draws_no_noise_and_leaves_time_alone():
    stepped = Plant(ROOM, seed=3, config=None)
    sensed = Plant(ROOM, seed=3, config=None)

    expected = hold(stepped, FULL, 330)
    sensed.sense(Pose(0.0, 0.0, 0.0))
    got = hold(sensed, FULL, 330)

    assert sensed.at_ms == stepped.at_ms
    assert [r.range_cm for r in got] == [r.range_cm for r in expected]
    assert [r.pose for r in got] == [r.pose for r in expected]


def test_sense_refuses_a_pose_that_is_not_a_number():
    plant = Plant(ROOM, seed=1, config=None)

    with pytest.raises(PlantError, match=r"pose\.x_cm"):
        plant.sense(Pose("far", 0.0, 0.0))  # type: ignore[arg-type]
