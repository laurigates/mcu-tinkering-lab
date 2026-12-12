"""The motor and contact models the plant steps (ADR-036).

``DCMotor`` is one brushed DC motor: back EMF, a first-order current lag and
friction. ``PhysicsEngine`` wraps the Pymunk space: static walls and
obstacles, the chassis body, and ray queries for the rangefinders.
"""

import numpy as np
import pymunk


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
