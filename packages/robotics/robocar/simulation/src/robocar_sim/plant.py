"""The robocar plant: wheels, contacts, rangefinders and floor sensors (ADR-036).

A :class:`Plant` is stepped with one wheel command per side and returns what
the robot's sensors would see. It is deterministic: no wall clock, no threads,
no process-wide state, no file written, and one numpy generator seeded from
``seed``. Two plants built with the same arguments give identical readings.

.. code-block:: python

    plant = Plant(arena, seed=7, start=Pose(0.0, 0.0, 0.0))
    reading = plant.step(33, left=WheelCmd("forward", 2409), right=WheelCmd("forward", 2409))

Run as ``python -m robocar_sim.plant`` it is the JSONL stepper of ADR-036
section 3, which has the behaviour twin's harness start it as a child process:
one ``init`` line, then one ``step`` line per executor tick, each answered with
one line on stdout.

:meth:`Plant.render_luma` renders the head camera's 40x30 luma thumbnail, the
picture the firmware's scene gates decode a frame to, and
:meth:`Plant.render_jpeg` the QVGA JPEG the planner sends (ADR-041). The
stepper answers a ``render`` line with both between steps.

The plant reports geometric truth every step. The read cycle, the smoothing
and the fail-closed rules stay in the firmware's ``ultrasonic_core`` and
``cliff_core``, which the twin runs.
"""

from __future__ import annotations

import base64
import io
import json
import math
import sys
from collections.abc import Callable, Iterable, Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any, TextIO

import numpy as np
import pymunk
import yaml

from .arena import Arena, ArenaError, Box, Cylinder, Rgb, parse_arena
from .jpeg import encode_rgb, rgb_to_ycbcr
from .robot_model import DCMotor, PhysicsEngine
from .texture import face_colour, floor_colour, solid_colour

DRIVES = ("forward", "reverse", "coast", "brake")
DUTY_MAX = 4095  # the largest PCA9685 count the driver writes
PWM_STEPS = 4096  # PCA9685 counts per PWM period: a count of n is on for n/4096
MAX_DT_MS = 1000  # one step() call; the twin steps 33 ms at a time

# The motors and the contacts advance in fixed sub-steps, so a step of any
# length gives the same motion as the same time in 1 ms steps.
SUBSTEP_MS = 1
SUBSTEP_S = SUBSTEP_MS / 1000.0

# Chipmunk lets shapes overlap by `collision_slop` before it pushes them apart,
# and its default (0.1) is sized for pixels: in metres it is 10 cm.
COLLISION_SLOP_M = 0.0005
# Share of an overlap beyond the slop that is corrected in each sub-step.
OVERLAP_CORRECTION_PER_SUBSTEP = 0.1
# A start pose may touch an obstacle but not overlap it by more than this.
START_OVERLAP_M = 0.001

# Shapes in the same non-zero group ignore each other, in collisions and in
# queries. The robot's own shape is in this group and so are the rangefinder
# rays, which start inside the chassis outline.
ROBOT_GROUP = 1
# A rangefinder ray has this radius. A ray of no width that passes exactly
# through a box's corner misses the box, and an arena written in whole
# centimetres puts corners on the robot's centre line.
RAY_RADIUS_M = 0.001
# A ray starts this far behind its sensor, along the ray, and the distance is
# taken off the result. A chassis held on a wall rests past the wall's line by
# the collision slop, and a ray that started at a sensor on the chassis edge
# would start beyond the wall and read whatever lies behind it.
RAY_BACKOFF_M = 0.01
# Contacts are against static shapes, so the body's mass changes nothing: the
# inertia the motors accelerate is motor.inertia_kg_m2.
BODY_MASS_KG = 1.0

# Below this wheel speed (rad/s) DCMotor applies static friction.
REST_BAND_RAD_S = 0.01
# The turn scrub (motor.turn_scrub_nm) rises linearly to its full value over
# this difference between a side's wheel speed and the mean of both (rad/s at
# the wheel, 0.65 cm/s at the tyre): sliding friction, nearly constant once the
# tyres slide. A step change at zero would chatter between the two sides in
# the 1 ms sub-steps; inside the band the scrub is a damping whose time
# constant (inertia * band / turn_scrub, about 3 ms) the sub-step resolves.
SCRUB_BAND_RAD_S = 0.2

# The head camera's thumbnail: the 1/8-scale decode of a QVGA frame that
# frame_stats_log() and scene_fingerprint_from_luma() read (scene_change.h).
FRAME_W = 40
FRAME_H = 30
# The frame the planner sends: QVGA (camera.c FRAMESIZE_QVGA), rendered by the
# same ray cast at full size and JPEG-encoded by robocar_sim.jpeg. ESTIMATE:
# the quality is IJG's 80; camera.c's jpeg_quality 15 is the OV3660's own
# 0..63 scale, which maps to no IJG figure. Measure: the size of a `snap`
# frame of a known scene against renders of it at several qualities.
JPEG_W = 320
JPEG_H = 240
JPEG_QUALITY = 80
# Luma where a ray meets nothing: past the floor's edge where the arena has
# no ground, over every wall where it has no ceiling.
BACKGROUND_LUMA = 40
# Walls and obstacles darken with distance to this share of their luma, at
# SHADE_RANGE_CM and beyond (ADR-041 section 3).
SHADE_FLOOR = 0.4
SHADE_RANGE_CM = 400.0
# A hit nearer the lens than this is the ray's own start, not a surface.
RAY_EPS_CM = 1e-6

_DEFAULT_CONFIG = Path(__file__).with_name("plant.yaml")


class PlantError(ValueError):
    """A plant argument, robot description or stepper message is not valid."""


@dataclass(frozen=True)
class WheelCmd:
    """What the TB6612FNG does with one motor.

    ``drive`` is ``forward``, ``reverse``, ``coast`` (IN1 = IN2 = low: the
    winding is open) or ``brake`` (IN1 = IN2 = high: the winding is shorted).
    ``duty`` is the PCA9685 count on the PWM pin, 0..4095; it has no effect on
    ``coast`` and ``brake``.
    """

    drive: str
    duty: int = 0

    def __post_init__(self) -> None:
        if self.drive not in DRIVES:
            raise PlantError(
                f"drive: expected one of {', '.join(DRIVES)}, got {self.drive!r}"
            )
        if isinstance(self.duty, bool) or not isinstance(self.duty, int):
            raise PlantError(
                f"duty: expected an integer 0..{DUTY_MAX}, got {self.duty!r}"
            )
        if not 0 <= self.duty <= DUTY_MAX:
            raise PlantError(f"duty: expected 0..{DUTY_MAX}, got {self.duty}")


@dataclass(frozen=True)
class Pose:
    """The midpoint between the drive wheels, in cm, and the heading in degrees.

    Heading 0 points along +x and grows counter-clockwise.
    """

    x_cm: float = 0.0
    y_cm: float = 0.0
    heading_deg: float = 0.0


@dataclass(frozen=True)
class Ranges:
    """Rangefinder readings in whole cm; None where nothing is within 2..400 cm."""

    front: int | None
    rear: int | None


@dataclass(frozen=True)
class Floor:
    """Whether each floor sensor has floor under it."""

    front: bool
    rear: bool


@dataclass(frozen=True)
class Reading:
    """The world at the end of a step.

    ``collided`` is true when the chassis touched a wall or an obstacle during
    the step. ``off_floor`` is true while a drive wheel's contact point is
    outside the floor polygon; the plant does not model the fall and keeps
    moving the robot in the plane.
    """

    at_ms: int
    pose: Pose
    range_cm: Ranges
    floor: Floor
    collided: bool
    off_floor: bool

    def to_message(self) -> dict[str, Any]:
        """The stepper's ``reading`` line. Pose figures are rounded to 0.001."""

        def figure(value: float) -> float:
            return round(value, 3) + 0.0  # adding 0.0 turns -0.0 into 0.0

        return {
            "t": "reading",
            "at_ms": self.at_ms,
            "pose": {
                "x_cm": figure(self.pose.x_cm),
                "y_cm": figure(self.pose.y_cm),
                "heading_deg": figure(self.pose.heading_deg),
            },
            "range_cm": {"front": self.range_cm.front, "rear": self.range_cm.rear},
            "floor": {"front": self.floor.front, "rear": self.floor.rear},
            "collided": self.collided,
            "off_floor": self.off_floor,
        }


# --- validation ---------------------------------------------------------------


def _number(
    value: Any, where: str, *, minimum: float | None = None, positive: bool = False
):
    # bool is an int in Python; "true" is never a figure.
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise PlantError(f"{where}: expected a number, got {value!r}")
    number = float(value)
    if not math.isfinite(number):
        raise PlantError(f"{where}: expected a finite number, got {value!r}")
    if positive and number <= 0:
        raise PlantError(f"{where}: expected a number above 0, got {value!r}")
    if minimum is not None and number < minimum:
        raise PlantError(f"{where}: expected at least {minimum:g}, got {value!r}")
    return number


def _integer(value: Any, where: str, low: int, high: int) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise PlantError(f"{where}: expected an integer {low}..{high}, got {value!r}")
    if not low <= value <= high:
        raise PlantError(f"{where}: expected {low}..{high}, got {value}")
    return value


def _mapping(value: Any, where: str, keys: Iterable[str]) -> Mapping:
    """A mapping with exactly ``keys``: nothing missing, nothing unknown."""
    if not isinstance(value, Mapping):
        raise PlantError(f"{where}: expected a mapping, got {value!r}")
    wanted = set(keys)
    unknown = sorted(str(key) for key in value if key not in wanted)
    if unknown:
        allowed = ", ".join(sorted(wanted))
        raise PlantError(
            f"{where}: unknown key(s) {', '.join(unknown)} (allowed: {allowed})"
        )
    missing = sorted(wanted - set(value))
    if missing:
        raise PlantError(f"{where}: missing key(s) {', '.join(missing)}")
    return value


@dataclass(frozen=True)
class _Mount:
    """A sensor's place in the robot frame (m, rad)."""

    x: float
    y: float
    heading: float = 0.0


@dataclass(frozen=True)
class _Camera:
    """The head camera, in cm: half-width and half-height of the image plane at
    unit distance, and the three offsets of plant.yaml's ``camera`` section."""

    tan_half_w: float
    tan_half_h: float
    pan_axis: tuple[float, float, float]
    tilt_axis: tuple[float, float, float]
    lens: tuple[float, float, float]


@dataclass(frozen=True)
class _Robot:
    """The robot description, validated and in SI units."""

    supply_v: float
    front_overhang: float
    rear_overhang: float
    width: float
    track: float
    wheelbase: float
    wheel_radius: float
    skid_factor: float
    motor: dict[str, float]
    per_channel: int
    rolling_resistance: float
    coast_drag: float
    turn_scrub: float
    range_min_cm: int
    range_max_cm: int
    range_noise_cm: float
    range_front: _Mount
    range_rear: _Mount
    floor_front: _Mount
    floor_rear: _Mount
    camera: _Camera


def _point3(value: Any, where: str) -> tuple[float, float, float]:
    entry = _mapping(value, where, ("x_cm", "y_cm", "z_cm"))
    return (
        _number(entry["x_cm"], f"{where}.x_cm"),
        _number(entry["y_cm"], f"{where}.y_cm"),
        _number(entry["z_cm"], f"{where}.z_cm"),
    )


def _camera(value: Any) -> _Camera:
    where = "config.camera"
    entry = _mapping(
        value, where, ("fov_diag_deg", "aspect", "pan_axis", "tilt_axis", "lens")
    )
    fov = _number(entry["fov_diag_deg"], f"{where}.fov_diag_deg", positive=True)
    if fov >= 180.0:
        raise PlantError(f"{where}.fov_diag_deg: expected below 180, got {fov!r}")
    aspect = entry["aspect"]
    if not isinstance(aspect, list) or len(aspect) != 2:
        raise PlantError(f"{where}.aspect: expected [width, height], got {aspect!r}")
    w = _number(aspect[0], f"{where}.aspect[0]", positive=True)
    h = _number(aspect[1], f"{where}.aspect[1]", positive=True)
    tan_half_diag = math.tan(math.radians(fov) / 2.0)
    diag = math.hypot(w, h)
    return _Camera(
        tan_half_w=tan_half_diag * w / diag,
        tan_half_h=tan_half_diag * h / diag,
        pan_axis=_point3(entry["pan_axis"], f"{where}.pan_axis"),
        tilt_axis=_point3(entry["tilt_axis"], f"{where}.tilt_axis"),
        lens=_point3(entry["lens"], f"{where}.lens"),
    )


def _mount(value: Any, where: str, with_heading: bool) -> _Mount:
    keys = ("x_cm", "y_cm", "heading_deg") if with_heading else ("x_cm", "y_cm")
    entry = _mapping(value, where, keys)
    heading = (
        _number(entry["heading_deg"], f"{where}.heading_deg") if with_heading else 0.0
    )
    return _Mount(
        _number(entry["x_cm"], f"{where}.x_cm") / 100.0,
        _number(entry["y_cm"], f"{where}.y_cm") / 100.0,
        math.radians(heading),
    )


def default_config() -> dict[str, Any]:
    """The robot description shipped with the package (``plant.yaml``)."""
    with open(_DEFAULT_CONFIG, encoding="utf-8") as f:
        return yaml.safe_load(f)


def _parse_config(data: Any) -> _Robot:
    top = _mapping(
        data,
        "config",
        (
            "supply_v",
            "chassis",
            "wheels",
            "motor",
            "rangefinders",
            "floor_sensors",
            "camera",
        ),
    )
    chassis = _mapping(
        top["chassis"],
        "config.chassis",
        ("front_overhang_cm", "rear_overhang_cm", "width_cm"),
    )
    wheels = _mapping(
        top["wheels"],
        "config.wheels",
        ("track_cm", "wheelbase_cm", "diameter_cm", "skid_factor"),
    )
    motor = _mapping(
        top["motor"],
        "config.motor",
        (
            "resistance_ohm",
            "inductance_h",
            "back_emf_v_s_per_rad",
            "stall_torque_nm",
            "stall_current_a",
            "speed_limit_rpm",
            "inertia_kg_m2",
            "per_channel",
            "rolling_resistance_nm",
            "coast_drag_nm",
            "turn_scrub_nm",
        ),
    )
    rangers = _mapping(
        top["rangefinders"],
        "config.rangefinders",
        ("min_cm", "max_cm", "noise_cm", "front", "rear"),
    )
    floor = _mapping(top["floor_sensors"], "config.floor_sensors", ("front", "rear"))

    def motor_figure(key: str) -> float:
        return _number(motor[key], f"config.motor.{key}", positive=True)

    resistance = motor_figure("resistance_ohm")
    inductance = motor_figure("inductance_h")
    # DCMotor.update's current step overshoots past 10 * L / R.
    if 10.0 * inductance / resistance < SUBSTEP_S:
        raise PlantError(
            "config.motor.inductance_h: below resistance_ohm * "
            f"{SUBSTEP_S / 10.0:g} H the {SUBSTEP_MS} ms integration step overshoots"
        )
    skid_factor = _number(wheels["skid_factor"], "config.wheels.skid_factor")
    # Below 1 a turn would be faster than rolling without slip allows.
    if skid_factor < 1.0:
        raise PlantError(
            f"config.wheels.skid_factor: expected 1 or more, got {skid_factor!r}"
        )
    range_min = _integer(rangers["min_cm"], "config.rangefinders.min_cm", 0, 10_000)
    range_max = _integer(
        rangers["max_cm"], "config.rangefinders.max_cm", range_min, 10_000
    )
    return _Robot(
        supply_v=_number(top["supply_v"], "config.supply_v", positive=True),
        front_overhang=_number(
            chassis["front_overhang_cm"],
            "config.chassis.front_overhang_cm",
            positive=True,
        )
        / 100.0,
        rear_overhang=_number(
            chassis["rear_overhang_cm"],
            "config.chassis.rear_overhang_cm",
            positive=True,
        )
        / 100.0,
        width=_number(chassis["width_cm"], "config.chassis.width_cm", positive=True)
        / 100.0,
        track=_number(wheels["track_cm"], "config.wheels.track_cm", positive=True)
        / 100.0,
        wheelbase=_number(
            wheels["wheelbase_cm"], "config.wheels.wheelbase_cm", positive=True
        )
        / 100.0,
        wheel_radius=_number(
            wheels["diameter_cm"], "config.wheels.diameter_cm", positive=True
        )
        / 200.0,
        skid_factor=skid_factor,
        motor={
            "resistance": resistance,
            "inductance": inductance,
            "back_emf_constant": motor_figure("back_emf_v_s_per_rad"),
            "stall_torque": motor_figure("stall_torque_nm"),
            "stall_current": motor_figure("stall_current_a"),
            "max_rpm": motor_figure("speed_limit_rpm"),
            "inertia": motor_figure("inertia_kg_m2"),
            # DCMotor stores this figure and never reads it.
            "no_load_current": 0.0,
        },
        rolling_resistance=_number(
            motor["rolling_resistance_nm"],
            "config.motor.rolling_resistance_nm",
            minimum=0.0,
        ),
        per_channel=_integer(motor["per_channel"], "config.motor.per_channel", 1, 4),
        coast_drag=_number(
            motor["coast_drag_nm"], "config.motor.coast_drag_nm", minimum=0.0
        ),
        turn_scrub=_number(
            motor["turn_scrub_nm"], "config.motor.turn_scrub_nm", minimum=0.0
        ),
        range_min_cm=range_min,
        range_max_cm=range_max,
        range_noise_cm=_number(
            rangers["noise_cm"], "config.rangefinders.noise_cm", minimum=0.0
        ),
        range_front=_mount(
            rangers["front"], "config.rangefinders.front", with_heading=True
        ),
        range_rear=_mount(
            rangers["rear"], "config.rangefinders.rear", with_heading=True
        ),
        floor_front=_mount(
            floor["front"], "config.floor_sensors.front", with_heading=False
        ),
        floor_rear=_mount(
            floor["rear"], "config.floor_sensors.rear", with_heading=False
        ),
        camera=_camera(top["camera"]),
    )


def _parse_pose(value: Any, where: str) -> Pose:
    entry = _mapping(value, where, ("x_cm", "y_cm", "heading_deg"))
    return Pose(
        _number(entry["x_cm"], f"{where}.x_cm"),
        _number(entry["y_cm"], f"{where}.y_cm"),
        _number(entry["heading_deg"], f"{where}.heading_deg"),
    )


# --- the plant ----------------------------------------------------------------


class Plant:
    """The robot in an arena, advanced one :meth:`step` at a time.

    ``arena`` is an :class:`~robocar_sim.arena.Arena` or the mapping
    :func:`~robocar_sim.arena.parse_arena` accepts. ``seed`` seeds the one
    random generator (the rangefinder noise). ``config`` is a robot description
    with the keys of ``plant.yaml``; None loads that file from the package.
    """

    def __init__(
        self,
        arena: Arena | Mapping,
        seed: int,
        start: Pose = Pose(),
        config: Mapping | None = None,
    ) -> None:
        self._arena = arena if isinstance(arena, Arena) else parse_arena(arena)
        if isinstance(seed, bool) or not isinstance(seed, int) or seed < 0:
            raise PlantError(f"seed: expected a non-negative integer, got {seed!r}")
        if not isinstance(start, Pose):
            raise PlantError(f"start: expected a Pose, got {start!r}")
        for name in ("x_cm", "y_cm", "heading_deg"):
            _number(getattr(start, name), f"start.{name}")
        self._robot = _parse_config(default_config() if config is None else config)
        self._rng = np.random.default_rng(seed)
        self._at_ms = 0

        robot = self._robot
        self._left = DCMotor(robot.motor)
        self._right = DCMotor(robot.motor)

        # PhysicsEngine reads the legacy environment layout, in metres and
        # radians. Without a `size` it adds no boundary walls.
        obstacles = [
            {
                "type": "box",
                "position": (o.center[0] / 100.0, o.center[1] / 100.0),
                "size": (o.size[0] / 100.0, o.size[1] / 100.0),
                "angle": math.radians(o.heading_deg),
            }
            if isinstance(o, Box)
            else {
                "type": "cylinder",
                "position": (o.center[0] / 100.0, o.center[1] / 100.0),
                "radius": o.radius_cm / 100.0,
            }
            for o in self._arena.obstacles
        ]
        self._engine = PhysicsEngine(
            {"simulation": {"environment": {"obstacles": obstacles}}}
        )
        space = self._engine.space
        space.collision_slop = COLLISION_SLOP_M
        # Chipmunk keeps `collision_bias` of an overlap after one second.
        space.collision_bias = (1.0 - OVERLAP_CORRECTION_PER_SUBSTEP) ** (
            1.0 / SUBSTEP_S
        )
        for wall in self._arena.walls:
            self._engine.add_wall(
                (wall.start[0] / 100.0, wall.start[1] / 100.0),
                (wall.end[0] / 100.0, wall.end[1] / 100.0),
            )

        self._body, self._shape = self._engine.add_robot(
            "plant",
            BODY_MASS_KG,
            {
                "length": robot.front_overhang + robot.rear_overhang,
                "width": robot.width,
            },
            position=(start.x_cm / 100.0, start.y_cm / 100.0),
            offset=((robot.front_overhang - robot.rear_overhang) / 2.0, 0.0),
        )
        self._body.angle = math.radians(start.heading_deg)
        self._ray_filter = pymunk.ShapeFilter(group=ROBOT_GROUP)
        self._shape.filter = self._ray_filter

        space.reindex_shapes_for_body(self._body)
        for hit in space.shape_query(self._shape):
            # shape_query reports only overlapping shapes; the sign of the
            # distance depends on the order of the pair.
            depth = max(
                (abs(p.distance) for p in hit.contact_point_set.points), default=0.0
            )
            if depth > START_OVERLAP_M:
                raise PlantError(
                    f"start: the chassis overlaps a wall or an obstacle by {depth * 100.0:.1f} cm"
                )

    @property
    def at_ms(self) -> int:
        """Simulated time: the sum of every ``dt_ms`` stepped so far."""
        return self._at_ms

    def step(self, dt_ms: int, left: WheelCmd, right: WheelCmd) -> Reading:
        """Hold the two wheel commands for ``dt_ms`` and return the world after it."""
        _integer(dt_ms, "dt_ms", 1, MAX_DT_MS)
        if not isinstance(left, WheelCmd) or not isinstance(right, WheelCmd):
            raise PlantError("left and right: expected WheelCmd")

        collided = False
        for _ in range(dt_ms // SUBSTEP_MS):
            scrub_left, scrub_right = self._turn_scrub()
            self._advance_wheel(self._left, left, scrub_left)
            self._advance_wheel(self._right, right, scrub_right)
            self._scrub_hold()
            self._drive_body()
            self._engine.step(SUBSTEP_S)
            if self._in_contact():
                collided = True
                self._wheels_follow_body()
        self._at_ms += dt_ms
        return self._read(collided)

    def sense(self, pose: Pose) -> Reading:
        """Place the robot at ``pose`` and read every sensor, without noise.

        For a viewer that redraws what the sensors saw from a trace of poses.
        Time does not advance, no random number is drawn and the motors keep
        their state, so a plant used this way stays as deterministic as one
        that only steps; the next :meth:`step` starts from ``pose``.
        ``collided`` is always false: contacts are resolved only by a step.
        """
        if not isinstance(pose, Pose):
            raise PlantError(f"pose: expected a Pose, got {pose!r}")
        for name in ("x_cm", "y_cm", "heading_deg"):
            _number(getattr(pose, name), f"pose.{name}")
        self._body.position = (pose.x_cm / 100.0, pose.y_cm / 100.0)
        self._body.angle = math.radians(pose.heading_deg)
        self._engine.space.reindex_shapes_for_body(self._body)
        return self._read(False, noise=(0.0, 0.0))

    def render_luma(self, pan_deg: float, tilt_deg: float) -> bytes:
        """The head camera's 40x30 luma thumbnail at the plant's current pose.

        1,200 bytes, row-major, row 0 at the top: the Y channel of
        :meth:`render`, by libjpeg's integer conversion, which is what the
        firmware's decoder hands the gates. A grey surface's Y is its luma.
        See :meth:`render` for the conventions and the guarantees.
        """
        y, _, _ = rgb_to_ycbcr(self.render(pan_deg, tilt_deg, FRAME_W, FRAME_H))
        return y.astype(np.uint8).tobytes()

    def render_jpeg(self, pan_deg: float, tilt_deg: float) -> bytes:
        """The frame the planner sends: a QVGA colour (YCbCr 4:2:0) JPEG of :meth:`render`.

        Encoded with integer arithmetic only (robocar_sim.jpeg), so the bytes,
        and the request body that carries them, are the same on every machine.
        """
        return encode_rgb(self.render(pan_deg, tilt_deg, JPEG_W, JPEG_H), JPEG_QUALITY)

    def render(
        self, pan_deg: float, tilt_deg: float, width: int, height: int
    ) -> np.ndarray:
        """The head camera's view at the plant's current pose, ``width`` x ``height``.

        ``pan_deg`` and ``tilt_deg`` are the head's angles in the firmware's
        convention: pan + = right, tilt + = up. The result is a (height, width, 3)
        uint8 RGB array, row 0 at the top and column 0 at the left.

        Read-only, like :meth:`sense`: time does not advance, no random number
        is drawn and nothing the next :meth:`step` reads changes. One ray per
        pixel is cast from the lens; the nearest wall, obstacle side or floor
        point it meets sets the pixel (ADR-041 sections 1 and 3). Obstacles
        have no tops: a ray that passes over one sees what lies behind it.

        For repeatable bytes the arithmetic is element-wise in float64, with no
        matrix product or reduction, equal hit distances go to the surface met
        first in the order walls, obstacles, floor, and the luma is rounded
        once, at the end.
        """
        pan = math.radians(_number(pan_deg, "pan_deg"))
        tilt = math.radians(_number(tilt_deg, "tilt_deg"))
        if not (
            isinstance(width, int)
            and isinstance(height, int)
            and width > 0
            and height > 0
        ):
            raise PlantError(
                f"render size must be positive integers, got {width!r}x{height!r}"
            )
        cam = self._robot.camera
        arena = self._arena
        surfaces = arena.surfaces

        # The lens in the chassis frame: tilt about the tilt axis, then pan
        # (+ = right, so a turn by -pan in the counter-clockwise frame).
        cos_t, sin_t = math.cos(tilt), math.sin(tilt)
        lx, ly, lz = cam.lens
        hx = lx * cos_t - lz * sin_t + cam.tilt_axis[0]
        hy = ly + cam.tilt_axis[1]
        hz = lx * sin_t + lz * cos_t + cam.tilt_axis[2]
        cos_p, sin_p = math.cos(-pan), math.sin(-pan)
        cx = hx * cos_p - hy * sin_p + cam.pan_axis[0]
        cy = hx * sin_p + hy * cos_p + cam.pan_axis[1]
        cz = hz + cam.pan_axis[2]
        # ... then in the arena frame.
        heading = float(self._body.angle)
        cos_h, sin_h = math.cos(heading), math.sin(heading)
        position = self._body.position
        ox = float(position.x) * 100.0 + cx * cos_h - cy * sin_h
        oy = float(position.y) * 100.0 + cx * sin_h + cy * cos_h
        oz = cz

        # The camera's axes in the arena frame.
        yaw = heading - pan
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        fwd = (cos_t * cos_y, cos_t * sin_y, sin_t)
        right = (sin_y, -cos_y, 0.0)
        up = (-sin_t * cos_y, -sin_t * sin_y, cos_t)

        cols = (
            (np.arange(width, dtype=np.float64) + 0.5) * (2.0 / width) - 1.0
        ) * cam.tan_half_w
        rows = (
            1.0 - (np.arange(height, dtype=np.float64) + 0.5) * (2.0 / height)
        ) * cam.tan_half_h
        u = cols[np.newaxis, :]
        v = rows[:, np.newaxis]
        dx = fwd[0] + u * right[0] + v * up[0]
        dy = fwd[1] + u * right[1] + v * up[1]
        dz = fwd[2] + u * right[2] + v * up[2]
        length = np.sqrt(dx * dx + dy * dy + dz * dz)

        best = np.full((height, width), np.inf)
        rgb = np.full((height, width, 3), float(BACKGROUND_LUMA))

        def take(t: np.ndarray, hit: np.ndarray, value: np.ndarray) -> None:
            nearer = hit & (t < best)
            best[nearer] = t[nearer]
            rgb[nearer] = value[nearer]

        def shade(t: np.ndarray, colour: np.ndarray) -> np.ndarray:
            factor = np.maximum(SHADE_FLOOR, 1.0 - t * length / SHADE_RANGE_CM)
            return factor[..., np.newaxis] * colour

        def segment(
            p0: tuple[float, float],
            p1: tuple[float, float],
            height: float,
            colour: Callable[[np.ndarray, np.ndarray], np.ndarray],
        ) -> None:
            ex, ey = p1[0] - p0[0], p1[1] - p0[1]
            wx, wy = p0[0] - ox, p0[1] - oy
            denom = dx * ey - dy * ex
            ok = denom != 0.0
            safe = np.where(ok, denom, 1.0)
            t = (wx * ey - wy * ex) / safe
            s = (wx * dy - wy * dx) / safe
            z = oz + t * dz
            hit = (
                ok
                & (t > RAY_EPS_CM)
                & (s >= 0.0)
                & (s <= 1.0)
                & (z >= 0.0)
                & (z <= height)
            )
            span = math.sqrt(ex * ex + ey * ey)
            take(
                t,
                hit,
                shade(t, colour(np.where(hit, s, 0.0) * span, np.where(hit, z, 0.0))),
            )

        def face(base: Rgb, pattern: str, contrast: int, grain: int, salt: int):
            return lambda s_cm, z_cm: face_colour(
                base, pattern, contrast, grain, salt, s_cm, z_cm
            )

        for i, wall in enumerate(arena.walls):
            segment(
                wall.start,
                wall.end,
                surfaces.wall_height_cm,
                face(
                    arena.wall_rgb(wall),
                    arena.wall_pattern(wall),
                    surfaces.wall_contrast,
                    surfaces.wall_grain,
                    i,
                ),
            )

        for j, obstacle in enumerate(arena.obstacles):
            base = arena.obstacle_rgb(obstacle)
            obstacle_cm = surfaces.obstacle_height_cm
            salt = len(arena.walls) + j
            if isinstance(obstacle, Box):
                a = math.radians(obstacle.heading_deg)
                ca, sa = math.cos(a), math.sin(a)
                hl, hw = obstacle.size[0] / 2.0, obstacle.size[1] / 2.0
                corners = [
                    (
                        obstacle.center[0] + px * ca - py * sa,
                        obstacle.center[1] + px * sa + py * ca,
                    )
                    for px, py in ((hl, hw), (-hl, hw), (-hl, -hw), (hl, -hw))
                ]
                for i in range(4):
                    segment(
                        corners[i],
                        corners[(i + 1) % 4],
                        obstacle_cm,
                        face(base, "plain", 0, surfaces.obstacle_grain, salt),
                    )
            elif isinstance(obstacle, Cylinder):
                qx, qy = ox - obstacle.center[0], oy - obstacle.center[1]
                a2 = dx * dx + dy * dy
                b = 2.0 * (qx * dx + qy * dy)
                c = qx * qx + qy * qy - obstacle.radius_cm * obstacle.radius_cm
                disc = b * b - 4.0 * a2 * c
                ok = (disc >= 0.0) & (a2 > 0.0) & (c > 0.0)
                t = (-b - np.sqrt(np.where(ok, disc, 0.0))) / np.where(
                    ok, 2.0 * a2, 1.0
                )
                z = oz + t * dz
                hit = ok & (t > RAY_EPS_CM) & (z >= 0.0) & (z <= obstacle_cm)
                tt = np.where(hit, t, 0.0)
                colour = solid_colour(
                    base,
                    surfaces.obstacle_grain,
                    salt,
                    ox + tt * dx,
                    oy + tt * dy,
                    oz + tt * dz,
                )
                take(t, hit, shade(t, colour))

        # The floor plane, where the floor polygon covers it.
        down = dz < 0.0
        t = np.where(down, -oz / np.where(down, dz, -1.0), np.inf)
        fx = ox + t * dx
        fy = oy + t * dy
        on = down & _inside(
            arena.floor, np.where(down, fx, 0.0), np.where(down, fy, 0.0)
        )
        floor = floor_colour(
            surfaces, arena.floor_rgb(), np.where(on, fx, 0.0), np.where(on, fy, 0.0)
        )
        take(t, on, floor)

        # The ground: the room's floor past the polygon, a level, unbounded
        # plane depth_cm below it. Where the polygon covers it, the floor is
        # met first (at depth 0 at the same distance, and ties keep the first).
        ground = surfaces.ground
        if ground is not None:
            gz = -ground.depth_cm
            t = np.where(down, (gz - oz) / np.where(down, dz, -1.0), np.inf)
            gx = np.where(down, ox + t * dx, 0.0)
            gy = np.where(down, oy + t * dy, 0.0)
            colour = floor_colour(arena.ground_surfaces(), ground.rgb, gx, gy)
            take(t, down & (t > RAY_EPS_CM), colour)

        # The ceiling: a level plane at its height, unbounded, so a table top
        # or an open bay still has a room over it. Like the floor, and unlike
        # the vertical faces, it is not shaded with distance.
        ceiling_cm = surfaces.ceiling_height_cm
        if ceiling_cm is not None:
            up = dz > 0.0
            t = np.where(up, (ceiling_cm - oz) / np.where(up, dz, 1.0), np.inf)
            colour = np.broadcast_to(
                np.array(arena.ceiling_rgb(), dtype=np.float64), (height, width, 3)
            )
            take(t, up & (t > RAY_EPS_CM), colour)

        return np.clip(np.floor(rgb + 0.5), 0.0, 255.0).astype(np.uint8)

    # -- motion --

    def _advance_wheel(self, motor: DCMotor, cmd: WheelCmd, scrub: float) -> None:
        """One sub-step of a side's motors under a driver state.

        ``motor`` stands for each of the side's ``per_channel`` motors: they
        share one driver channel and, through the ground, one speed, so each
        carries an equal share of the side's load. ``scrub`` is that share of
        the turn scrub (:meth:`_turn_scrub`).
        """
        before = float(motor.angular_velocity)
        resistance = self._robot.rolling_resistance
        # Rolling resistance opposes the motion; at rest it is part of the
        # holding torque checked below.
        load = (
            math.copysign(resistance, before) if abs(before) > REST_BAND_RAD_S else 0.0
        )
        load += scrub
        if cmd.drive == "coast":
            # With the winding open the wheel back-drives the gearbox, whose
            # losses under power are folded into the motor's torque constant.
            if abs(before) > REST_BAND_RAD_S:
                load += math.copysign(self._robot.coast_drag, before)
            motor.update(0.0, load, SUBSTEP_S, open_circuit=True)
        else:
            duty = cmd.duty / PWM_STEPS
            voltage = {
                "forward": self._robot.supply_v * duty,
                "reverse": -self._robot.supply_v * duty,
                # A shorted winding: 0 V across it, and the back EMF brakes.
                "brake": 0.0,
            }[cmd.drive]
            motor.update(voltage, load, SUBSTEP_S)

        # Friction stops a wheel, it does not reverse it. Where the motor
        # cannot overcome the holding torque, a wheel that has slowed into the
        # rest band, or that an explicit step carried through zero, is at rest.
        after = float(motor.angular_velocity)
        held = abs(float(motor.torque)) <= resistance + motor.FRICTION_STATIC
        if held and (abs(after) <= REST_BAND_RAD_S or before * after < 0.0):
            motor.angular_velocity = 0.0

    def _turn_scrub(self) -> tuple[float, float]:
        """The load each motor on the left and right sides carries from turning.

        A skid-steer chassis turns by dragging its tyres sideways. With the
        weight on four wheels at +-wheelbase/2, the floor's sideways friction
        resists the turn, and the two sides' tractive forces have to overcome
        it. Seen at one motor it is a load that pulls its side's wheel speed
        toward the mean of both sides: it slows the faster side and helps the
        slower one, so it takes energy out of the turn and never puts any in.
        It is zero when the sides run at one speed (driving straight).
        """
        half_difference = (
            float(self._right.angular_velocity) - float(self._left.angular_velocity)
        ) / 2.0
        share = max(-1.0, min(1.0, half_difference / SCRUB_BAND_RAD_S))
        load = self._robot.turn_scrub * share
        return (-load, load)

    def _scrub_hold(self) -> None:
        """Sliding friction holds a turn that the motors cannot drive.

        Inside the scrub's band, where the sides run at nearly one speed, the
        tyres grip sideways unless the two sides' torques differ by more than
        the scrub: the sides then run at their mean speed. This is what stops
        a coasting turn, and what keeps a duty that drives the robot straight
        from turning it in place.
        """
        if self._robot.turn_scrub <= 0.0:
            return
        left, right = (
            float(self._left.angular_velocity),
            float(self._right.angular_velocity),
        )
        if abs(right - left) / 2.0 > SCRUB_BAND_RAD_S:
            return
        twist = (float(self._right.torque) - float(self._left.torque)) / 2.0
        if abs(twist) > self._robot.turn_scrub:
            return
        mean = (left + right) / 2.0
        self._left.angular_velocity = mean
        self._right.angular_velocity = mean

    def channel_current_a(self) -> tuple[float, float]:
        """The current each TB6612FNG channel carries (A), left and right.

        A channel drives ``per_channel`` motors in parallel, so it carries that
        many times one motor's winding current. Not part of the stepper
        protocol: a figure for checking the driver and the 5 V rail against
        (WIRING.md, "The 5 V current budget").
        """
        n = self._robot.per_channel
        return (n * float(self._left.current), n * float(self._right.current))

    def _drive_body(self) -> None:
        """Skid-steer kinematics: wheel speeds to the body's velocity.

        The speed is the mean of the two sides. The yaw rate is the
        differential-drive figure divided by the skid factor: the tyres slip
        sideways in a turn, so the chassis turns as if its track were
        ``skid_factor`` times as wide (the instantaneous centres of rotation
        lie outside the wheels).
        """
        radius = self._robot.wheel_radius
        v_left = float(self._left.angular_velocity) * radius
        v_right = float(self._right.angular_velocity) * radius
        speed = (v_left + v_right) / 2.0
        heading = self._body.angle
        self._body.velocity = (speed * math.cos(heading), speed * math.sin(heading))
        self._body.angular_velocity = (v_right - v_left) / (
            self._robot.skid_factor * self._robot.track
        )

    def _in_contact(self) -> bool:
        contacts: list[pymunk.Arbiter] = []
        self._body.each_arbiter(contacts.append)
        return bool(contacts)

    def _wheels_follow_body(self) -> None:
        """The wheels do not slip: a blocked chassis stalls them.

        After contact resolution the body moves only as far as the wall or the
        obstacle lets it. Taking the wheel speeds from that velocity is what
        keeps the chassis out of the obstacle: the next sub-step starts from
        the resolved motion plus one sub-step of motor torque, not from the
        free-running wheel speed.
        """
        heading = self._body.angle
        velocity = self._body.velocity
        speed = velocity.x * math.cos(heading) + velocity.y * math.sin(heading)
        robot = self._robot
        half_turn = self._body.angular_velocity * robot.skid_factor * robot.track / 2.0
        radius = robot.wheel_radius
        self._left.angular_velocity = (speed - half_turn) / radius
        self._right.angular_velocity = (speed + half_turn) / radius

    # -- sensing --

    def _world(self, mount: _Mount) -> tuple[float, float]:
        """A robot-frame point in the arena frame (m)."""
        heading = self._body.angle
        cos_h, sin_h = math.cos(heading), math.sin(heading)
        position = self._body.position
        return (
            position.x + mount.x * cos_h - mount.y * sin_h,
            position.y + mount.x * sin_h + mount.y * cos_h,
        )

    def _range(self, mount: _Mount, noise_cm: float) -> int | None:
        robot = self._robot
        # The ray reaches past the sensor's range by the noise it could lose.
        reach_cm = robot.range_max_cm + 1.0 + 4.0 * robot.range_noise_cm
        direction = self._body.angle + mount.heading
        x, y = self._world(mount)
        origin = (
            x - RAY_BACKOFF_M * math.cos(direction),
            y - RAY_BACKOFF_M * math.sin(direction),
        )
        distance = self._engine.raycast_distance(
            origin,
            direction,
            reach_cm / 100.0 + RAY_BACKOFF_M,
            self._ray_filter,
            RAY_RADIUS_M,
        )
        if distance is None:
            return None
        reading = math.floor((distance - RAY_BACKOFF_M) * 100.0 + noise_cm + 0.5)
        if not robot.range_min_cm <= reading <= robot.range_max_cm:
            return None
        return reading

    def _on_floor(self, mount: _Mount) -> bool:
        x, y = self._world(mount)
        return self._arena.on_floor(x * 100.0, y * 100.0)

    def _read(
        self, collided: bool, noise: tuple[float, float] | None = None
    ) -> Reading:
        robot = self._robot
        heading = self._body.angle
        position = self._body.position
        if noise is None:
            # Two draws every step, whatever the rays hit, so the noise a step
            # gets depends on the seed and the step count alone.
            drawn = self._rng.normal(0.0, robot.range_noise_cm, size=2)
            noise = (float(drawn[0]), float(drawn[1]))
        half_track = robot.track / 2.0
        half_base = robot.wheelbase / 2.0
        front_left, front_right, rear_left, rear_right = (
            self._on_floor(_Mount(x, y))
            for x, y in (
                (half_base, half_track),
                (half_base, -half_track),
                (-half_base, half_track),
                (-half_base, -half_track),
            )
        )
        return Reading(
            at_ms=self._at_ms,
            pose=Pose(
                position.x * 100.0,
                position.y * 100.0,
                math.degrees(math.atan2(math.sin(heading), math.cos(heading))),
            ),
            range_cm=Ranges(
                front=self._range(robot.range_front, noise[0]),
                rear=self._range(robot.range_rear, noise[1]),
            ),
            floor=Floor(
                front=self._on_floor(robot.floor_front),
                rear=self._on_floor(robot.floor_rear),
            ),
            collided=collided,
            # The robot stands while the wheels on the floor hold it up: one of
            # each front/rear pair and one of each left/right pair. It tips
            # once both front, both rear, both left or both right wheels are
            # past an edge; on three wheels it stands.
            off_floor=not (
                (front_left or front_right)
                and (rear_left or rear_right)
                and (front_left or rear_left)
                and (front_right or rear_right)
            ),
        )


def _inside(
    polygon: tuple[tuple[float, float], ...], x: np.ndarray, y: np.ndarray
) -> np.ndarray:
    """Arena.on_floor() for arrays of points: the even-odd rule, element-wise."""
    inside = np.zeros(x.shape, dtype=bool)
    n = len(polygon)
    for i in range(n):
        x1, y1 = polygon[i]
        x2, y2 = polygon[(i + 1) % n]
        if y1 == y2:
            continue  # a horizontal edge never changes the parity
        crosses = (y1 > y) != (y2 > y)
        x_cross = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
        inside ^= crosses & (x < x_cross)
    return inside


# --- the JSONL stepper --------------------------------------------------------


def _wheel(value: Any, where: str) -> WheelCmd:
    entry = _mapping(value, where, ("drive", "duty"))
    try:
        return WheelCmd(entry["drive"], entry["duty"])
    except PlantError as e:
        raise PlantError(f"{where}.{e}") from e


def _expect(message: Any, kind: str, keys: tuple[str, ...]) -> Mapping:
    """A protocol message of one kind with exactly its keys."""
    if not isinstance(message, Mapping):
        raise PlantError(f"{kind}: expected a JSON object, got {message!r}")
    if message.get("t") != kind:
        raise PlantError(f"expected t={kind!r}, got t={message.get('t')!r}")
    return _mapping(message, kind, ("t", *keys))


def _init(message: Any) -> Plant:
    entry = _expect(message, "init", ("seed", "arena", "start"))
    return Plant(
        entry["arena"], entry["seed"], start=_parse_pose(entry["start"], "init.start")
    )


def _step(plant: Plant, message: Any) -> dict[str, Any]:
    entry = _expect(message, "step", ("dt_ms", "left", "right"))
    reading = plant.step(
        entry["dt_ms"],
        left=_wheel(entry["left"], "step.left"),
        right=_wheel(entry["right"], "step.right"),
    )
    return reading.to_message()


def _render(plant: Plant, message: Mapping) -> dict[str, Any]:
    entry = _expect(message, "render", ("pan_deg", "tilt_deg"))
    for key in ("pan_deg", "tilt_deg"):
        _number(entry[key], f"render.{key}")
    luma = plant.render_luma(entry["pan_deg"], entry["tilt_deg"])
    jpeg = plant.render_jpeg(entry["pan_deg"], entry["tilt_deg"])
    return {
        "t": "frame",
        "luma": base64.b64encode(luma).decode("ascii"),
        "jpeg": base64.b64encode(jpeg).decode("ascii"),
    }


def run_stepper(lines: Iterable[str], out: TextIO) -> int:
    """Answer ``init``, then ``step`` and ``render`` lines, until the input ends.

    Returns the process exit status: 0 at end of input, 1 after a bad message,
    which is answered with one ``error`` line. Nothing else is written to
    ``out``.
    """

    def send(message: dict[str, Any]) -> None:
        out.write(json.dumps(message, separators=(",", ":"), allow_nan=False) + "\n")
        out.flush()

    plant: Plant | None = None
    for line in lines:
        if not line.strip():
            continue
        try:
            try:
                message = json.loads(line)
            except (json.JSONDecodeError, RecursionError) as e:
                raise PlantError(f"not a JSON line: {e}") from e
            if plant is None:
                plant = _init(message)
                reply: dict[str, Any] = {"t": "ready"}
            elif isinstance(message, Mapping) and message.get("t") == "render":
                reply = _render(plant, message)
            else:
                reply = _step(plant, message)
        except (ArenaError, PlantError) as e:
            send({"t": "error", "message": str(e)})
            return 1
        send(reply)
    return 0


def main() -> int:
    # Bytes that are not UTF-8 reach json.loads as U+FFFD and are answered as
    # a bad line; a strictly decoding stdin would raise while reading instead.
    if isinstance(sys.stdin, io.TextIOWrapper):
        sys.stdin.reconfigure(encoding="utf-8", errors="replace")
    return run_stepper(sys.stdin, sys.stdout)


if __name__ == "__main__":
    raise SystemExit(main())
