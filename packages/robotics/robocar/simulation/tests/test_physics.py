"""DCMotor on its own, outside the plant (moved from the legacy model's tests)."""

import numpy as np

from robocar_sim.physics import DCMotor


class TestDCMotor:
    """Test DC motor simulation"""

    def test_motor_initialization(self):
        """Test motor initialization"""
        config = {
            "resistance": 3.0,
            "inductance": 0.001,
            "back_emf_constant": 0.01,
            "max_rpm": 200,
            "stall_torque": 0.5,
            "no_load_current": 0.1,
            "stall_current": 2.0,
        }

        motor = DCMotor(config)
        assert motor.resistance == 3.0
        assert motor.inductance == 0.001
        assert motor.current == 0.0
        assert motor.angular_velocity == 0.0

    def test_motor_dynamics(self):
        """Test motor dynamics update"""
        config = {
            "resistance": 3.0,
            "inductance": 0.001,
            "back_emf_constant": 0.01,
            "max_rpm": 200,
            "stall_torque": 0.5,
            "no_load_current": 0.1,
            "stall_current": 2.0,
        }

        motor = DCMotor(config)

        # Apply voltage and update
        voltage = 5.0
        load_torque = 0.1
        dt = 0.01

        omega, torque = motor.update(voltage, load_torque, dt)

        # Motor should start spinning
        assert omega > 0
        assert torque > 0
        assert motor.current > 0

    def test_motor_limits(self):
        """Test motor current and speed limits"""
        config = {
            "resistance": 1.0,
            "inductance": 0.001,
            "back_emf_constant": 0.01,
            "max_rpm": 100,
            "stall_torque": 0.5,
            "no_load_current": 0.1,
            "stall_current": 1.0,
        }

        motor = DCMotor(config)

        # Apply very high voltage
        voltage = 100.0
        load_torque = 0.0
        dt = 0.01

        for _ in range(1000):  # Run for a while
            omega, _torque = motor.update(voltage, load_torque, dt)

        # Current should be limited
        assert motor.current <= config["stall_current"]

        # Speed should be limited
        max_omega = config["max_rpm"] * 2 * np.pi / 60
        assert abs(omega) <= max_omega * 1.01  # Allow small tolerance
