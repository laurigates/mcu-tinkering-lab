---
name: sim
description: Run robocar physics simulation environment
argument-hint: "[options]"
allowed-tools: Bash(python:*), Bash(cd:*), Bash(uv:*), Bash(just:*), Read
---

# Robocar Physics Simulation

Run the robocar simulation: $ARGUMENTS

The project is `packages/robotics/robocar/simulation/`, import package
`robocar_sim`. It holds two things (its README has the detail):

- **The plant** (`robocar_sim.plant`, ADR-036): wheels, contacts, rangefinders
  and floor sensors, stepped with wheel commands. Needs numpy, pymunk and
  pyyaml only.
- **The trace viewer** (`robocar_sim.trace_view`): a self-contained HTML page
  per behaviour-twin trace, the robot in 3D on the arena above a timeline of
  wheels, sensors and planner records. Core dependencies only.

## Steps

1. Decide which one is asked for. A request about motion, an arena, the
   rangefinders or the floor sensors of the current robot is the plant. A
   request to see or replay a scenario, or for the 3D viewer, is the trace
   viewer.
2. From the repo root, list the recipes: `just --list sim`.
3. The plant:
   - `just sim::plant-demo` steps it through a scripted drive and writes the
     pose trace to `tmp/plant_demo_trace.jsonl` in the project directory (and
     `tmp/plant_demo.png` where matplotlib is installed). Extra arguments go
     through, for example `just sim::plant-demo --arena path/to/arena.yaml --seed 3`.
   - `just sim::plant` is the JSONL stepper on stdin/stdout: one `init` line,
     then `step` lines (protocol in the README).
   - From Python: `uv run python -c "from robocar_sim.plant import Plant, Pose, WheelCmd; ..."`
     in the project directory.
4. The trace viewer: `just robocar-twin::view [scenarios/<file>.yaml ...]`
   runs the scenarios (all by default), keeps their traces and writes
   `packages/robotics/robocar/twin/build/view/<id>.html` plus `index.html`.
   On traces already written: `just sim::trace-view <traces dir> <out dir>
   <scenario.yaml>...`. A page opens at a time and view with
   `#t=<ms>&view=orbit|chase|top`. For a screenshot in a cloud session, where
   jsDelivr is blocked, serve three.js from `npm pack three@0.170.0` through a
   Playwright route.
5. Tests: `just sim::test` after `uv sync --extra dev` in the project directory.

Every chassis, motor and mounting figure in the plant's robot description
(`src/robocar_sim/plant.yaml`) is an estimate. Report a distance or a time
from the plant as the model's, not as a measurement of the robot.

Report any errors or missing dependencies clearly.
