"""
ESP32 Robot Car Model with Differential Drive Kinematics

This module implements the robot model for the ESP32-based robot car with
differential drive kinematics, motor dynamics, and sensor simulation.
"""

from dataclasses import dataclass, field
from pathlib import Path
from typing import TYPE_CHECKING

import numpy as np
import pymunk
import yaml

from .error_handling import ErrorEvent, ErrorSeverity, get_error_handler

if TYPE_CHECKING:
    # camera_simulation needs OpenCV and spatialmath (the viz extra), so it is
    # imported at run time only by enable_camera().
    from .camera_simulation import CameraSimulation


@dataclass
class RobotState:
    """Robot state representation"""

    # Position and orientation
    x: float = 0.0  # meters
    y: float = 0.0  # meters
    theta: float = 0.0  # radians

    # Linear and angular velocities
    v: float = 0.0  # m/s
    omega: float = 0.0  # rad/s

    # Motor states
    motor_left_pwm: float = 0.0  # PWM value (-255 to 255)
    motor_right_pwm: float = 0.0  # PWM value (-255 to 255)
    motor_left_rpm: float = 0.0  # RPM
    motor_right_rpm: float = 0.0  # RPM

    # Sensor readings
    camera_frame: np.ndarray | None = None
    ultrasonic_distance: float = 0.0  # meters
    imu_accel: np.ndarray = field(
        default_factory=lambda: np.zeros(3)
    )  # [ax, ay, az] m/s²
    imu_gyro: np.ndarray = field(
        default_factory=lambda: np.zeros(3)
    )  # [gx, gy, gz] rad/s

    # Servo positions
    camera_pan_angle: float = 0.0  # degrees


class DCMotor:
    """DC Motor model with electrical and mechanical dynamics"""

    # Friction parameters (realistic for small DC motor)
    FRICTION_STATIC = 0.001  # N⋅m static friction threshold
    FRICTION_KINETIC = 0.0005  # N⋅m kinetic friction torque
    FRICTION_VISCOUS = 0.0001  # N⋅m⋅s/rad viscous damping coefficient

    def __init__(self, config: dict):
        self.resistance = config["resistance"]  # Ohms
        self.inductance = config["inductance"]  # H
        self.back_emf_constant = config["back_emf_constant"]  # V⋅s/rad
        # Torque constant derived from stall specifications for consistency
        self.torque_constant = config["stall_torque"] / config["stall_current"]  # N⋅m/A
        self.max_rpm = config["max_rpm"]
        self.stall_torque = config["stall_torque"]  # N⋅m
        self.no_load_current = config["no_load_current"]  # A
        self.stall_current = config["stall_current"]  # A
        # Inertia the motor torque accelerates (kg⋅m²). The default is the
        # value this model always used for a small DC motor rotor; the plant
        # sets it to the inertia reflected to the wheel.
        self.inertia = config.get("inertia", 0.001)

        # State variables
        self.current = 0.0  # A
        self.angular_velocity = 0.0  # rad/s
        self.torque = 0.0  # N⋅m

    def _calculate_friction_torque(
        self, motor_torque: float, load_torque: float
    ) -> float:
        """Calculate friction torque based on current motion state"""
        if abs(self.angular_velocity) > 0.01:  # Moving
            return np.sign(self.angular_velocity) * self.FRICTION_KINETIC
        # Static friction - only applies if motor torque exceeds static friction
        static_threshold = abs(motor_torque - load_torque)
        if static_threshold > self.FRICTION_STATIC:
            return np.sign(motor_torque - load_torque) * self.FRICTION_STATIC
        return motor_torque - load_torque  # Static friction prevents motion

    def update(
        self, voltage: float, load_torque: float, dt: float, open_circuit: bool = False
    ) -> tuple[float, float]:
        """
        Update motor state based on applied voltage and load torque

        Args:
            voltage: Applied voltage (V). 0 V is a shorted winding: the back
                EMF drives a current that brakes the motor.
            load_torque: External load torque (N⋅m)
            dt: Time step (s). The current update overshoots when dt exceeds
                10 * inductance / resistance; callers sub-step below that.
            open_circuit: The winding is open (the driver coasts): no current
                flows whatever the voltage, and only friction acts.

        Returns:
            Tuple of (angular_velocity, torque)
        """
        if open_circuit:
            self.current = 0.0
        else:
            # Back EMF
            back_emf = self.back_emf_constant * self.angular_velocity

            # Current calculation using more stable integration
            # di/dt = (V - back_emf - R*i) / L
            # Use implicit integration for better stability
            time_constant = self.inductance / self.resistance
            target_current = (voltage - back_emf) / self.resistance
            self.current += (
                (target_current - self.current) * (dt / time_constant) * 0.1
            )  # Damping factor for stability

            # Limit current to stall current
            self.current = np.clip(
                self.current, -self.stall_current, self.stall_current
            )

        # Motor torque
        motor_torque = self.torque_constant * self.current

        friction_torque = self._calculate_friction_torque(motor_torque, load_torque)

        # Viscous friction
        viscous_torque = self.FRICTION_VISCOUS * self.angular_velocity

        # Net torque
        net_torque = motor_torque - load_torque - friction_torque - viscous_torque

        # Angular acceleration: J * dw/dt = net_torque
        angular_acceleration = net_torque / self.inertia
        self.angular_velocity += angular_acceleration * dt

        # Limit to maximum RPM
        max_angular_velocity = self.max_rpm * 2 * np.pi / 60  # rad/s
        self.angular_velocity = np.clip(
            self.angular_velocity, -max_angular_velocity, max_angular_velocity
        )

        self.torque = motor_torque

        return self.angular_velocity, self.torque


class PhysicsEngine:
    """Physics engine wrapper for pymunk"""

    def __init__(self, config: dict):
        self.space = pymunk.Space()
        # Top-down 2D simulation: gravity is irrelevant for a ground robot and
        # causes the body to fall/bounce, so disable it.
        self.space.gravity = (0, 0)

        # Environment setup
        self.environment_config = config["simulation"]["environment"]
        self.robots: dict[str, dict] = {}
        self.obstacles: list[dict] = []

        # Create environment boundaries and obstacles
        self._setup_environment()

    def _setup_environment(self):
        """Set up environment boundaries and obstacles"""
        # Boundary walls exist only when the environment gives a size. The
        # plant leaves it out and adds its own walls with add_wall().
        if "size" in self.environment_config:
            self._create_boundary(self.environment_config["size"])

        # Add obstacles
        for obstacle in self.environment_config.get("obstacles", []):
            self._create_obstacle(obstacle)

    def _create_boundary(self, env_size):
        """Create the four boundary walls around a rectangular environment"""
        width, height = env_size[0], env_size[1]

        # Add a small margin around the configured environment so the robot can
        # start at the origin without its bounding box overlapping the walls.
        margin = 0.5

        # Create boundaries
        walls = [
            pymunk.Segment(
                self.space.static_body,
                (-margin, -margin),
                (width + margin, -margin),
                0.1,
            ),  # Bottom
            pymunk.Segment(
                self.space.static_body,
                (-margin, -margin),
                (-margin, height + margin),
                0.1,
            ),  # Left
            pymunk.Segment(
                self.space.static_body,
                (width + margin, -margin),
                (width + margin, height + margin),
                0.1,
            ),  # Right
            pymunk.Segment(
                self.space.static_body,
                (-margin, height + margin),
                (width + margin, height + margin),
                0.1,
            ),  # Top
        ]

        for wall in walls:
            wall.friction = 0.7
            wall.collision_type = 1  # Wall collision type
            self.space.add(wall)

    def add_wall(
        self, start: tuple[float, float], end: tuple[float, float], radius: float = 0.0
    ) -> pymunk.Segment:
        """Add a static wall segment. With radius 0 its face is the line itself."""
        wall = pymunk.Segment(self.space.static_body, start, end, radius)
        wall.friction = 0.7
        wall.collision_type = 1  # Wall collision type
        self.space.add(wall)
        return wall

    def _create_obstacle(self, obstacle_config: dict):
        """Create a physics obstacle from configuration"""
        if obstacle_config["type"] == "box":
            pos = obstacle_config["position"]
            size = obstacle_config["size"]

            # Create box body
            mass = 1000  # Static obstacle (high mass)
            moment = pymunk.moment_for_box(mass, size)
            body = pymunk.Body(mass, moment, body_type=pymunk.Body.STATIC)
            body.position = pos
            body.angle = obstacle_config.get("angle", 0.0)  # radians

            # Create box shape
            shape = pymunk.Poly.create_box(body, size)
            shape.friction = 0.7
            shape.collision_type = 2  # Obstacle collision type

            self.space.add(body, shape)
            self.obstacles.append(
                {"body": body, "shape": shape, "config": obstacle_config}
            )

        elif obstacle_config["type"] == "cylinder":
            pos = obstacle_config["position"]
            radius = obstacle_config["radius"]

            # Create cylinder body
            mass = 1000  # Static obstacle
            moment = pymunk.moment_for_circle(mass, 0, radius)
            body = pymunk.Body(mass, moment, body_type=pymunk.Body.STATIC)
            body.position = pos

            # Create circle shape
            shape = pymunk.Circle(body, radius)
            shape.friction = 0.7
            shape.collision_type = 2  # Obstacle collision type

            self.space.add(body, shape)
            self.obstacles.append(
                {"body": body, "shape": shape, "config": obstacle_config}
            )

    def add_robot(
        self,
        robot_id: str,
        mass: float,
        dimensions: dict,
        position: tuple[float, float] = (0.0, 0.0),
        offset: tuple[float, float] = (0.0, 0.0),
    ):
        """Add a robot to the physics simulation.

        ``offset`` is where the centre of the chassis rectangle sits in the
        body frame. The body turns about its origin, so a non-zero offset
        puts the rectangle off the turning centre.
        """
        # Robot dimensions
        length = dimensions["length"]
        width = dimensions["width"]

        # Create robot body
        moment = pymunk.moment_for_box(mass, (length, width))
        body = pymunk.Body(mass, moment)
        body.position = position

        # Create robot shape (rectangle)
        if offset == (0.0, 0.0):
            shape = pymunk.Poly.create_box(body, (length, width))
        else:
            half_l, half_w = length / 2.0, width / 2.0
            ox, oy = offset
            shape = pymunk.Poly(
                body,
                [
                    (ox - half_l, oy - half_w),
                    (ox + half_l, oy - half_w),
                    (ox + half_l, oy + half_w),
                    (ox - half_l, oy + half_w),
                ],
            )
        shape.friction = 0.3
        shape.collision_type = 3  # Robot collision type

        self.space.add(body, shape)
        self.robots[robot_id] = {
            "body": body,
            "shape": shape,
            "mass": mass,
            "dimensions": dimensions,
        }

        return body, shape

    def get_robot_state(self, robot_id: str) -> dict:
        """Get robot physics state"""
        if robot_id not in self.robots:
            return {}

        robot = self.robots[robot_id]
        body = robot["body"]

        return {
            "position": (body.position.x, body.position.y),
            "angle": body.angle,
            "velocity": (body.velocity.x, body.velocity.y),
            "angular_velocity": body.angular_velocity,
        }

    def raycast_distance(
        self,
        start_pos: tuple[float, float],
        direction: float,
        max_range: float,
        shape_filter: pymunk.ShapeFilter | None = None,
        radius: float = 0.0,
    ) -> float | None:
        """Distance along a ray to the first shape it hits, or None within max_range.

        The default filter matches every shape, the robot's own included. A
        ray that starts inside the chassis then stops there at once; pass a
        filter in the robot shape's group to look past it.

        A ray of radius 0 that passes exactly through a polygon's corner
        misses the polygon; a small radius does not.
        """
        end_pos = (
            start_pos[0] + max_range * np.cos(direction),
            start_pos[1] + max_range * np.sin(direction),
        )
        if shape_filter is None:
            shape_filter = pymunk.ShapeFilter()

        # Perform segment query (raycast)
        query_info = self.space.segment_query_first(
            start_pos, end_pos, radius, shape_filter
        )

        if query_info is not None and query_info.shape:
            # Calculate distance to hit point
            hit_point = query_info.point
            return float(
                np.sqrt(
                    (hit_point.x - start_pos[0]) ** 2
                    + (hit_point.y - start_pos[1]) ** 2
                )
            )

        return None  # No collision detected

    def raycast_sensor(
        self, start_pos: tuple[float, float], direction: float, max_range: float
    ) -> float:
        """Perform raycast for ultrasonic sensor simulation"""
        distance = self.raycast_distance(start_pos, direction, max_range)
        if distance is None:
            return max_range  # No collision detected
        return max(0.02, distance)  # Minimum 2cm

    def step(self, dt: float):
        """Step the physics simulation"""
        self.space.step(dt)


class DifferentialDriveRobot:
    """Differential drive robot model with realistic motor dynamics"""

    def __init__(self, config_path: str):
        """Initialize robot model from configuration file.

        The camera is NOT started here. Call ``enable_camera()``
        explicitly, or use :meth:`enable_subsystems_from_config` to
        activate it based on the configuration file.
        """
        # Initialize error handling
        self.error_handler = get_error_handler()
        self.error_handler.register_component("robot_model")
        self._register_recovery_strategies()

        self.config_path = config_path
        self.config = self._load_config(config_path)
        self.state = RobotState()

        # Robot physical parameters
        robot_config = self.config["robot"]
        self.wheelbase = robot_config["dimensions"]["wheelbase"]
        self.track_width = robot_config["dimensions"]["track_width"]
        self.wheel_radius = robot_config["dimensions"]["wheel_radius"]
        self.mass = robot_config["mass"]
        self.inertia = robot_config["inertia"]

        # Initialize motors
        self.motor_left = DCMotor(robot_config["motors"]["left"])
        self.motor_right = DCMotor(robot_config["motors"]["right"])

        # Initialize motor controllers with PID if configured
        self.use_motor_controllers = (
            self.config["simulation"].get("motor_control", {}).get("enabled", False)
        )
        from .motor_controller import MotorController

        self.motor_left_controller: MotorController | None = None
        self.motor_right_controller: MotorController | None = None

        if self.use_motor_controllers:
            control_config = self.config["simulation"]["motor_control"]

            self.motor_left_controller = MotorController(
                robot_config["motors"]["left"], control_config
            )
            self.motor_right_controller = MotorController(
                robot_config["motors"]["right"], control_config
            )

        # Simulation parameters
        self.dt = self.config["simulation"]["timestep"]

        # Noise parameters for sensors
        self.imu_noise = robot_config["sensors"]["imu"]["noise"]

        # Initialize random number generator for sensor noise
        self.rng = np.random.RandomState(42)

        # Initialize physics engine if configured
        self.physics_engine = None
        self.robot_body = None
        self.robot_shape = None
        self.use_physics = self.config["simulation"].get("physics_engine") == "pymunk"

        if self.use_physics:
            self.physics_engine = PhysicsEngine(self.config)
            self.robot_body, self.robot_shape = self.physics_engine.add_robot(
                "main", self.mass, robot_config["dimensions"]
            )
            # Sync physics body with the robot's initial state (origin by default)
            self.robot_body.position = (self.state.x, self.state.y)
            self.robot_body.angle = self.state.theta

        # Camera placeholder, activated via enable_camera()
        self.camera_simulation: CameraSimulation | None = None

    def _register_recovery_strategies(self):
        """Register recovery strategies for robot model errors"""

        def motor_recovery(error: ErrorEvent) -> bool:
            """Recovery strategy for motor-related errors"""
            try:
                # Reset motor states to safe defaults
                self.state.motor_left_pwm = 0.0
                self.state.motor_right_pwm = 0.0

                # Reset motor internal states if they exist
                if hasattr(self, "motor_left"):
                    self.motor_left.current = 0.0
                    self.motor_left.angular_velocity = 0.0
                    self.motor_left.torque = 0.0

                if hasattr(self, "motor_right"):
                    self.motor_right.current = 0.0
                    self.motor_right.angular_velocity = 0.0
                    self.motor_right.torque = 0.0

                return True
            except Exception:
                return False

        def physics_recovery(error: ErrorEvent) -> bool:
            """Recovery strategy for physics engine errors"""
            try:
                # Fall back to simplified kinematics if physics fails
                if hasattr(self, "use_physics"):
                    self.use_physics = False
                    self.physics_engine = None
                return True
            except Exception:
                return False

        def sensor_recovery(error: ErrorEvent) -> bool:
            """Recovery strategy for sensor-related errors"""
            try:
                # Reset sensor readings to safe defaults
                self.state.ultrasonic_distance = 2.0  # 2m default
                self.state.imu_accel = np.array([0.0, 0.0, -9.81])
                self.state.imu_gyro = np.zeros(3)
                return True
            except Exception:
                return False

        # Register strategies (will be called after error_handler is initialized)
        if hasattr(self, "error_handler"):
            self.error_handler.register_recovery_strategy("robot_model", motor_recovery)
            self.error_handler.register_recovery_strategy(
                "robot_model", physics_recovery
            )
            self.error_handler.register_recovery_strategy(
                "robot_model", sensor_recovery
            )

    def _load_config(self, config_path: str) -> dict:
        """Load configuration from YAML file"""
        with open(config_path) as f:
            return yaml.safe_load(f)

    # ------------------------------------------------------------------
    # Opt-in subsystem activation
    # ------------------------------------------------------------------

    def enable_camera(self) -> None:
        """Start the camera simulation subsystem (needs the ``viz`` extra).

        Safe to call multiple times — subsequent calls are no-ops.
        """
        if self.camera_simulation is not None:
            return
        from .camera_simulation import CameraSimulation

        self.camera_simulation = CameraSimulation(self.config_path)
        self.camera_simulation.start_capture(lambda: self.state)
        print("Robot: camera simulation initialized")

    def enable_subsystems_from_config(self) -> None:
        """Activate subsystems according to the ``simulation`` section of the config.

        Reads ``simulation.camera.enabled`` and calls :meth:`enable_camera`
        when it is ``true``. This is a convenience helper for callers that
        want to honour the config without inspecting it.
        """
        sim_cfg = self.config.get("simulation", {})
        if sim_cfg.get("camera", {}).get("enabled", False):
            self.enable_camera()

    def pwm_to_voltage(self, pwm: float | int) -> float:
        """Convert PWM value to voltage (assuming 3.3V logic, 7.4V motor supply)"""
        # PWM range: -255 to 255
        # Motor supply voltage: 7.4V
        return (pwm / 255.0) * 7.4

    def set_motor_commands(self, left_pwm: int, right_pwm: int):
        """Set motor PWM commands"""
        try:
            if self.use_motor_controllers:
                # Set PWM commands to controllers (they handle the control internally)
                assert self.motor_left_controller is not None
                assert self.motor_right_controller is not None
                self.motor_left_controller.set_pwm_command(left_pwm)
                self.motor_right_controller.set_pwm_command(right_pwm)

            self.state.motor_left_pwm = np.clip(left_pwm, -255, 255)
            self.state.motor_right_pwm = np.clip(right_pwm, -255, 255)
            self.error_handler.report_component_success("robot_model")
        except Exception as e:
            self.error_handler.handle_error(
                "robot_model",
                "motor_command_failed",
                f"Failed to set motor commands: {e!s}",
                e,
                ErrorSeverity.MEDIUM,
            )

    def set_velocity_commands(self, left_velocity: float, right_velocity: float):
        """Set motor velocity commands in rad/s (PID mode)"""
        if self.use_motor_controllers:
            assert self.motor_left_controller is not None
            assert self.motor_right_controller is not None
            self.motor_left_controller.set_velocity_setpoint(left_velocity)
            self.motor_right_controller.set_velocity_setpoint(right_velocity)
        else:
            # Convert velocity to approximate PWM for non-PID mode
            # This is a rough approximation
            max_velocity = self.motor_left.max_rpm * 2 * np.pi / 60  # rad/s
            left_pwm = (left_velocity / max_velocity) * 255
            right_pwm = (right_velocity / max_velocity) * 255
            self.set_motor_commands(left_pwm, right_pwm)

    def set_position_commands(self, left_position: float, right_position: float):
        """Set motor position commands in degrees (PID mode)"""
        if self.use_motor_controllers:
            assert self.motor_left_controller is not None
            assert self.motor_right_controller is not None
            self.motor_left_controller.set_position_setpoint(left_position)
            self.motor_right_controller.set_position_setpoint(right_position)
        else:
            # Position control not available without PID controllers
            print("Warning: Position control requires PID controllers to be enabled")

    def get_encoder_positions(self) -> tuple[float, float]:
        """Get encoder positions in degrees"""
        if self.use_motor_controllers:
            assert self.motor_left_controller is not None
            assert self.motor_right_controller is not None
            left_pos = self.motor_left_controller.get_encoder_position()
            right_pos = self.motor_right_controller.get_encoder_position()
            return left_pos, right_pos
        else:
            # Estimate from motor angular velocity integration
            # This is less accurate than actual encoders
            return 0.0, 0.0  # Not available without controllers

    def get_encoder_velocities(self) -> tuple[float, float]:
        """Get encoder velocities in rad/s"""
        if self.use_motor_controllers:
            assert self.motor_left_controller is not None
            assert self.motor_right_controller is not None
            left_vel = self.motor_left_controller.get_encoder_velocity()
            right_vel = self.motor_right_controller.get_encoder_velocity()
            return left_vel, right_vel
        else:
            # Use actual motor velocities
            return self.motor_left.angular_velocity, self.motor_right.angular_velocity

    def update_kinematics(self, dt: float):
        """Update robot kinematics based on wheel velocities"""
        # Always compute desired velocities from the differential-drive
        # kinematic model first; this is the authoritative robot velocity and
        # is what the kinematics tests assert against.
        v_left = self.motor_left.angular_velocity * self.wheel_radius
        v_right = self.motor_right.angular_velocity * self.wheel_radius

        self.state.v = (v_left + v_right) / 2.0  # Linear velocity
        self.state.omega = (v_right - v_left) / self.track_width  # Angular velocity

        if self.use_physics and self.physics_engine and self.robot_body:
            # Drive the physics body from the kinematic velocities. This gives
            # us stable differential-drive motion while still using pymunk for
            # collision detection and obstacle interaction.
            self.robot_body.velocity = (
                self.state.v * np.cos(self.state.theta),
                self.state.v * np.sin(self.state.theta),
            )
            self.robot_body.angular_velocity = self.state.omega

            # Step physics and read back pose
            self.physics_engine.step(dt)
            physics_state = self.physics_engine.get_robot_state("main")
            if physics_state:
                self.state.x = physics_state["position"][0]
                self.state.y = physics_state["position"][1]
                self.state.theta = physics_state["angle"]
        else:
            # Pure kinematic integration (fallback when physics is disabled)
            self.state.x += self.state.v * np.cos(self.state.theta) * dt
            self.state.y += self.state.v * np.sin(self.state.theta) * dt
            self.state.theta += self.state.omega * dt

            # Normalize theta to [-pi, pi]
            self.state.theta = np.arctan2(
                np.sin(self.state.theta), np.cos(self.state.theta)
            )

    def update_motors(self, dt: float):
        """Update motor dynamics with optional PID control"""
        if self.use_motor_controllers:
            # Use PID controllers
            # Get current motor angular velocities
            omega_left = self.motor_left.angular_velocity
            omega_right = self.motor_right.angular_velocity

            assert self.motor_left_controller is not None
            assert self.motor_right_controller is not None

            # Update controllers (they handle PWM commands internally)
            controlled_pwm_left = self.motor_left_controller.update(omega_left, dt)
            controlled_pwm_right = self.motor_right_controller.update(omega_right, dt)

            # Convert controlled PWM to voltage
            voltage_left = self.pwm_to_voltage(controlled_pwm_left)
            voltage_right = self.pwm_to_voltage(controlled_pwm_right)

            # Update motor states for feedback to next controller update
            self.state.motor_left_pwm = controlled_pwm_left
            self.state.motor_right_pwm = controlled_pwm_right
        else:
            # Direct PWM control (original behavior)
            voltage_left = self.pwm_to_voltage(self.state.motor_left_pwm)
            voltage_right = self.pwm_to_voltage(self.state.motor_right_pwm)

        # Calculate load torque (simplified - resistance from ground friction)
        # In reality, this would depend on terrain, robot weight, etc.
        load_torque = 0.01  # N⋅m (constant friction)

        # Update motors
        omega_left, _ = self.motor_left.update(voltage_left, load_torque, dt)
        omega_right, _ = self.motor_right.update(voltage_right, load_torque, dt)

        # Convert to RPM for state
        self.state.motor_left_rpm = omega_left * 60 / (2 * np.pi)
        self.state.motor_right_rpm = omega_right * 60 / (2 * np.pi)

    def update_sensors(self, environment: dict | None = None):
        """Update sensor readings with noise"""
        # IMU simulation
        # Accelerometer: measure linear acceleration + gravity
        ax = 0.0  # Assume no linear acceleration for now
        ay = 0.0
        az = -9.81  # Gravity

        # Add noise
        accel_noise = self.rng.normal(0, self.imu_noise["accelerometer"], 3)
        self.state.imu_accel = np.array([ax, ay, az]) + accel_noise

        # Gyroscope: measure angular velocity
        gyro_noise = self.rng.normal(0, self.imu_noise["gyroscope"], 3)
        self.state.imu_gyro = np.array([0, 0, self.state.omega]) + gyro_noise

        # Ultrasonic sensor (placeholder - would need environment collision detection)
        if environment:
            # Simulate distance measurement (simplified)
            self.state.ultrasonic_distance = self._simulate_ultrasonic(environment)
        else:
            self.state.ultrasonic_distance = 2.0  # Default 2m

    def _simulate_ultrasonic(self, environment: dict) -> float:
        """Simulate ultrasonic sensor reading"""
        # Sensor position and orientation (8cm forward from robot center)
        sensor_x = self.state.x + 0.08 * np.cos(self.state.theta)
        sensor_y = self.state.y + 0.08 * np.sin(self.state.theta)
        sensor_angle = self.state.theta

        max_range = 4.0  # Max sensor range

        if self.use_physics and self.physics_engine:
            # Use physics engine for accurate raycast
            distance = self.physics_engine.raycast_sensor(
                (sensor_x, sensor_y), sensor_angle, max_range
            )
        else:
            # Fallback to simplified collision detection
            min_distance = max_range

            # Check distance to obstacles
            if "obstacles" in environment:
                for obstacle in environment["obstacles"]:
                    if obstacle["type"] == "box":
                        # Simple box collision (simplified)
                        obs_x, obs_y = obstacle["position"]
                        distance = np.sqrt(
                            (sensor_x - obs_x) ** 2 + (sensor_y - obs_y) ** 2
                        )
                        if distance < min_distance:
                            min_distance = distance

            distance = min_distance

        # Add noise
        noise = self.rng.normal(0, 0.01)  # 1cm noise
        return max(0.02, distance + noise)  # Minimum 2cm range

    def update(self, dt: float | None = None):
        """Update complete robot state"""
        try:
            if dt is None:
                dt = self.dt

            # Update motor dynamics
            self.update_motors(dt)

            # Update kinematics
            self.update_kinematics(dt)

            # Update sensors
            environment = self.config["simulation"]["environment"]
            self.update_sensors(environment)

            # Update camera frame if camera simulation is enabled
            if self.camera_simulation is not None:
                latest_frame = self.camera_simulation.get_latest_frame()
                if latest_frame is not None:
                    self.state.camera_frame = latest_frame

            self.error_handler.report_component_success("robot_model")

        except Exception as e:
            handled = self.error_handler.handle_error(
                "robot_model",
                "update_failed",
                f"Robot update failed: {e!s}",
                e,
                ErrorSeverity.HIGH,
            )
            if not handled:
                # Emergency stop if update fails critically
                self.state.motor_left_pwm = 0.0
                self.state.motor_right_pwm = 0.0

    def get_state(self) -> RobotState:
        """Get current robot state"""
        return self.state

    def get_pose(self) -> tuple[float, float, float]:
        """Get robot pose (x, y, theta)"""
        return self.state.x, self.state.y, self.state.theta

    def get_velocity(self) -> tuple[float, float]:
        """Get robot velocity (linear, angular)"""
        return self.state.v, self.state.omega

    def reset(self, x: float = 0.0, y: float = 0.0, theta: float = 0.0):
        """Reset robot to initial state"""
        self.state = RobotState()
        self.state.x = x
        self.state.y = y
        self.state.theta = theta

        # Reset motors
        self.motor_left = DCMotor(self.config["robot"]["motors"]["left"])
        self.motor_right = DCMotor(self.config["robot"]["motors"]["right"])

        # Reset physics engine state if enabled
        if self.use_physics and self.robot_body:
            self.robot_body.position = (x, y)
            self.robot_body.angle = theta
            self.robot_body.velocity = (0, 0)
            self.robot_body.angular_velocity = 0


if __name__ == "__main__":
    # Test the robot model
    config_path = str(
        Path(__file__).resolve().parents[2] / "config" / "robot_config.yaml"
    )
    robot = DifferentialDriveRobot(config_path)

    print("ESP32 Robot Car Simulation Test")
    print("=" * 40)

    # Test motor commands
    robot.set_motor_commands(100, 100)  # Forward

    # Run simulation for 5 seconds
    duration = 5.0
    steps = int(duration / robot.dt)

    for i in range(steps):
        robot.update()

        if i % 100 == 0:  # Print every second
            x, y, theta = robot.get_pose()
            v, omega = robot.get_velocity()
            print(
                f"t={i * robot.dt:.1f}s: pos=({x:.3f}, {y:.3f}), "
                f"θ={np.degrees(theta):.1f}°, v={v:.3f}m/s, ω={np.degrees(omega):.1f}°/s"
            )

    print("\nSimulation complete!")
