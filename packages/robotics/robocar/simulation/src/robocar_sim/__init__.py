"""Robocar simulation.

``robocar_sim.plant`` is the deterministic plant the behaviour twin steps in
lockstep (ADR-036); it needs numpy, pymunk and pyyaml. ``robocar_sim.arena``
owns the arena schema. ``robocar_sim.trace_view`` writes a replay page for a
behaviour-twin trace. ``robot_model``, ``motor_controller``, ``error_handling``
and ``camera_simulation`` are the legacy model of the removed dual-ESP32 car;
the camera needs the ``viz`` extra.

Nothing is imported here, so importing one module does not pull in another's
dependencies.
"""
