# CLAUDE.md — robocar-simulation

The robocar plant (wheels, contacts, rangefinders, floor sensors) that the
behaviour twin steps in lockstep, the viewer for the twin's traces, and the
legacy model of the removed dual-ESP32 car. Design: [ADR-036](../../../../docs/decisions/ADR-036-robocar-twin-plant-port.md).
Usage, the stepper protocol and the arena schema: [README.md](README.md).

## Quick Reference

```bash
just --list          # All available recipes (from the repo root: just --list sim)
just plant-demo      # Step the plant through scripted wheel commands
just plant           # The JSONL stepper on stdin/stdout
just test            # Run test suite
just test-plant      # Plant, arena and stepper tests only
just lint            # Ruff check
just format          # Ruff format
just type-check      # ty (astral)
just robocar-twin::view   # Run the twin scenarios and write a replay page per trace
```

**Package manager**: `uv`. `uv sync --extra dev` installs the plant, the robot
model and the test tools. Python is pinned to 3.12 (`.python-version`).

**Import package**: `robocar_sim`, at `src/robocar_sim/`, with relative imports
inside it. Tests and scripts import `robocar_sim.<module>`; nothing edits
`sys.path`.

---

## Modules (`src/robocar_sim/`)

| Module | Purpose | Needs |
|--------|---------|-------|
| `plant.py` | `Plant`, `WheelCmd`, `Pose`, `Reading`; `Plant.render()` is the head camera's RGB view, `render_luma()` its 40×30 Y thumbnail and `render_jpeg()` the colour QVGA planner frame (ADR-041); `python -m robocar_sim.plant` is the JSONL stepper | core |
| `jpeg.py` | The baseline JPEG encoder behind `Plant.render_jpeg()` (YCbCr 4:2:0; grayscale too): libjpeg's integer colour conversion, downsampling, DCT and rounding, Annex K tables, so its bytes are platform-independent | core |
| `arena.py` | The arena schema and its validation (`parse_arena`, `load_arena`) | core |
| `texture.py` | Surface patterns (checker, planks, tiles, brick) and grain for the render and the viewer's baked textures; element-wise, hash-based, no trigonometry (ADR-041 §8) | core |
| `plant.yaml` | The plant's robot description, package data. Every chassis, motor and mounting figure is an estimate | — |
| `trace_view.py` | Twin trace + scenario to a self-contained HTML replay page; Jinja2 templates in `templates/` | core + view (page: a browser, three.js from a CDN) |
| `templates/` | The viewer's pages: `base.html` (layout), `components.html` (macros), `theme.css` (the colour tokens both pages include), `trace_view.html`, `trace_index.html`; `assets/` holds the stylesheet and the page script's parts, inlined verbatim | — |
| `plant_demo.py` | Scripted drive, pose trace, plot where matplotlib is installed | core (plot: viz) |
| `robot_model.py` | `DCMotor` and `PhysicsEngine` (used by the plant), `DifferentialDriveRobot` (legacy) | core |
| `motor_controller.py` | Legacy PID control and encoder model | core |
| `error_handling.py` | Legacy error handler; a process singleton that writes `simulation_errors.log` | core |
| `camera_simulation.py` | Legacy synthetic camera feed | viz (OpenCV, spatialmath) |

Core is numpy, pymunk and pyyaml. The optional runtime extras are `view`
(Jinja2, for the trace viewer; `dev` includes it) and `viz` (the legacy camera
and the plant demo's plot).

## Rules

- **The plant stays deterministic.** One numpy generator seeded from `seed`,
  no wall clock, no threads, no process-wide state, no file written, no
  swallowed exception. `tests/test_plant.py` and `tests/test_plant_stepper.py`
  hold it, in-process and across processes.
- **The plant does not go through `DifferentialDriveRobot`**, `error_handling`
  or `motor_controller`. It reuses `DCMotor` and `PhysicsEngine` only.
- **Keep the core light.** ADR-036 section 3 has the twin harness start the
  plant with `uv run --project <this directory> --locked`, so a dependency
  added to `[project] dependencies` is installed for every coupled scenario. Anything
  the trace viewer needs goes in the `view` extra, and the viewer recipes pass
  `--extra view`.
- **Viewer markup goes in the templates, not in Python.** A page extends
  `base.html`, repeated markup is a macro in `components.html`, and CSS and
  JavaScript are files under `templates/assets/` inlined with `asset()`, which
  does not parse them. The page script's parts share one module scope, in the
  order `trace_view.html` lists them. Templates autoescape; data for a script
  goes through the `script_json` filter.
- **A module that imports a `viz` package at module level** is listed with
  that package in `tests/test_imports.py`, which imports every module in the
  package. `ty` ignores unresolved imports (`import-not-found = "ignore"`), so
  that test is what catches an import of a removed module. CI does not install
  `viz`, so `ty` there checks the legacy camera only against the core.
- **The trace viewer draws the plant's robot.** Its sensor rays and floor reads
  come from `Plant.sense()` and its mounts from `plant.yaml`; do not give the
  page its own copy of a figure the plant has, the camera's included. Its
  floor and wall textures are baked from `texture.py`
  (`trace_view.surface_textures()`), not drawn by the page.
  `sense()` and `render_luma()` draw no random number and do not advance time
  (`tests/test_plant.py`, `tests/test_plant_render.py`).
- **The render stays bit-identical.** Element-wise float64, no matmul or
  reductions, a fixed tie order and one rounding at the end (ADR-041 §1).
  Textures (`texture.py`) follow the same rule: no trigonometry, and noise
  from the integer cell hash, never the generator.
  `tests/test_plant_render.py` pins a golden digest; a change that moves it is
  a plant finding: look at the frames, then re-pin.
- **The planner frame's bytes are a cassette key.** The twin hashes the request
  body that carries `render_jpeg()`, so `jpeg.py` stays integer-only (no float
  DCT, no `cos`), and `tests/test_jpeg.py` and `FRAME_DIGEST` in
  `tests/test_plant_render.py` pin its output. Where Pillow is installed the
  scan is checked byte for byte against libjpeg's.
- **The stepper's stdout carries protocol lines only.** Diagnostics go to
  stderr. Its messages and the arena schema are an interface with the twin
  harness (`../twin/harness`): change them together with ADR-036.
- **A new figure in `plant.yaml` is marked as an estimate** with the
  measurement that replaces it, unless the repo holds a measured value to cite.
- **`DCMotor` and `PhysicsEngine` are shared with the legacy model.** The
  plant's additions to them are optional arguments whose defaults keep the
  legacy behaviour; `tests/test_robot_model.py` holds that.
- **release-please owns** `version.txt`, `CHANGELOG.md`, the `version` line in
  `pyproject.toml` and this project's entry in `uv.lock`.
- **Regenerate `uv.lock` with the uv version CI pins**
  (`.github/actions/setup-tools/action.yml`).

## Physics

- **Motors**: `DCMotor` (back EMF, a first-order current lag, friction),
  integrated in 1 ms sub-steps. `coast` opens the winding and adds the
  back-driven gearbox's drag (`coast_drag_nm`), `brake` shorts it,
  `forward`/`reverse` apply `supply_v * duty / 4096`.
- **Kinematics**: four-wheel skid-steer, two motors per driver channel.
  `v = (v_L + v_R) / 2`, `ω = (v_R - v_L) / (skid_factor * track)`, written to
  a Pymunk body each sub-step. One `DCMotor` per side stands for each of its
  `per_channel` motors, which share the side's load; `channel_current_a()`
  multiplies back. The turn scrub (`turn_scrub_nm`) is a load that pulls the
  two sides toward one speed and holds a turn the motors cannot drive; its
  0.02 N·m is derived, not measured (bench queue #1292).
- **off_floor**: once both front, both rear, both left or both right wheels
  are past the floor's edge.
- **Contacts**: Pymunk resolves them, and the pose is read back from the body.
  While the chassis is in contact the wheel speeds are taken from the resolved
  body velocity (blocked wheels stall), which is what keeps the chassis at the
  obstacle's face. The plant sets Chipmunk's `collision_slop` to 0.5 mm; the
  default of 0.1 is 10 cm in metres.
- **Rangefinders**: one ray per sensor, 1 mm in radius, in the robot shape's
  filter group so it does not hit the chassis. The ray starts 1 cm behind the
  sensor, so a sensor on the edge of a chassis held against a wall still sees
  that wall (and reads `None`, under 2 cm) and not what lies behind it.

## Tests

```bash
just test
uv run --extra dev pytest tests/ --cov=src --cov-report=term --cov-fail-under=25 -v   # what CI runs
```

CI enforces `--cov-fail-under=25` over the whole package on the core and `dev`
dependencies; do not omit a module from the measurement to meet it. The floor
is passed without the plant's tests too (see `.claude/rules/testing.md`), so
read `plant.py` and `arena.py` in the coverage table when changing them.
Tests that need a `viz` package skip where it is not installed.
The legacy robot-model tests write `simulation_errors.log` to the working
directory (git-ignored).

**Test markers**: `slow`, `integration`, `hardware`

## Legacy model

`config/robot_config.yaml` describes the removed dual-ESP32 car and is read
only by the legacy modules. The `debug_*.py` scripts at the project root are
standalone analyses of the legacy motor model. The viewer moved onto the plant
(`trace_view.py`, replacing the Genesis viewer and `main.py`); deleting the
remaining legacy model is #1189.
