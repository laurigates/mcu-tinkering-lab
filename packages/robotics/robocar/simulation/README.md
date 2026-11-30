# Robocar Simulation

Three things live in this project, in one import package, `robocar_sim`:

- **The plant** (`robocar_sim.plant`): a deterministic model of the robocar's
  four-wheel skid-steer chassis (two motors in parallel per driver channel),
  contacts, two rangefinders and two floor sensors. It is stepped with one
  wheel command per side and returns what the sensors would see. It runs
  alone for work on the motor model, an arena or the sensor geometry. Design:
  [ADR-036](../../../../docs/decisions/ADR-036-robocar-twin-plant-port.md),
  whose section 3 has the behaviour twin's harness ([`../twin`](../twin))
  start it as a child process for scenarios that name a physics plant.
- **The trace viewer** (`robocar_sim.trace_view`): turns the behaviour twin's
  traces into one self-contained HTML page per scenario, with the robot in 3D
  driving the arena and a timeline of its wheels, sensors and planner
  records ([The trace viewer](#the-trace-viewer)).
- **The legacy model** (`robot_model.DifferentialDriveRobot`,
  `motor_controller`, `error_handling`, `camera_simulation`): the removed
  dual-ESP32 car, read from `config/robot_config.yaml`. Its Genesis viewer and
  demo loop were replaced by the trace viewer; deleting the rest is #1189.

The plant needs numpy, pymunk and pyyaml. The trace viewer also needs the
`view` extra (Jinja2). The legacy camera and the plant demo's plot need the
`viz` extra (OpenCV, matplotlib).

The firmware is [`robocar`](../) (XIAO ESP32-S3 Sense). Nothing here talks to
hardware: the WebSocket and serial bridge, the WiFi and OTA models and the
Claude/Ollama client were removed with ADR-036.

## Setup

```bash
cd packages/robotics/robocar/simulation
uv sync --extra dev        # the plant, the robot model, the trace viewer and the test tools
uv sync --extra dev --extra viz   # also the legacy camera and the plant demo's plot
```

`.python-version` pins Python 3.12. From the repo root every recipe is
`just sim::<recipe>` (`just --list sim`).

## The plant

```python
from robocar_sim.plant import Plant, Pose, WheelCmd

arena = {
    "floor": [[-50, -60], [150, -60], [150, 60], [-50, 60]],
    "walls": [{"from": [150, -60], "to": [150, 60]}],
}
plant = Plant(arena, seed=7, start=Pose(x_cm=0, y_cm=0, heading_deg=0))
reading = plant.step(33, left=WheelCmd("forward", 2409), right=WheelCmd("forward", 2409))
# reading.at_ms, reading.pose, reading.range_cm.front / .rear (int or None),
# reading.floor.front / .rear (bool), reading.collided, reading.off_floor
```

- `WheelCmd.drive` is what the TB6612FNG does: `forward`, `reverse`, `coast`
  (winding open) or `brake` (winding shorted). `duty` is the PCA9685 count,
  0..4095.
- The pose is the centre of the four wheels, in centimetres, with the heading
  in degrees: 0 along +x, growing counter-clockwise. A turn is slower than the
  wheel speeds would turn a two-wheel robot, by `wheels.skid_factor`.
- A range is whole centimetres, or `None` when nothing is within 2..400 cm of
  that sensor. The ray ignores the robot's own chassis.
- A floor sensor reads floor while its point is inside the arena's floor
  polygon. `off_floor` is true once both front, both rear, both left or both
  right wheels' contact points are outside it. The plant does not model the
  fall.
- `collided` is true when the chassis touched a wall or an obstacle during the
  step. The chassis stops at the face: blocked wheels stall.
- `Plant.channel_current_a()` is each driver channel's current, both of its
  motors together, for checking the TB6612FNG and the 5 V rail against
  (WIRING.md, "The 5 V current budget"). It is not in the stepper protocol.
- Two plants built with the same arguments give identical readings. The seed
  feeds the rangefinder noise and nothing else. There is no wall clock, no
  thread and no file written.
- A step of any length is integrated in 1 ms sub-steps, so 33 ms ticks are
  stable and one 33 ms step equals thirty-three 1 ms steps.

The plant reports geometric truth every step. The rangefinders' read cycle,
the smoothing and the fail-closed rules are the firmware's (`ultrasonic_core`,
`cliff_core`), which the twin runs.

### The robot description

[`src/robocar_sim/plant.yaml`](src/robocar_sim/plant.yaml) is package data,
loaded from the package and never from the working directory. **Every chassis,
motor and mounting figure in it is an estimate**: the repo holds no measured
value for the current chassis. Each one is commented with the measurement that
replaces it. A distance or a time read off the plant is as good as those
estimates.

`Plant(..., config=mapping)` takes another description with the same keys.
Unknown and missing keys are errors.

### The arena

`robocar_sim.arena` owns the schema; its module docstring is the reference.
Centimetres and degrees, unknown keys refused:

```yaml
floor:                                   # required: polygon the robot stands on
  - [-50, -60]
  - [150, -60]
  - [150, 60]
  - [-50, 60]
walls:                                   # optional: rangefinders see them, the chassis hits them
  - {from: [150, -60], to: [150, 60]}
obstacles:                               # optional
  - {box: {center: [80, 0], size: [20, 30], heading_deg: 0}, luma: 60}
  - {cylinder: {center: [40, 30], radius_cm: 5}}
surfaces:                                # optional: what the head camera sees; defaults shown
  floor: {luma: 90, tile_cm: 20, tile_contrast: 24, pattern: checker, plank_cm: 120, grain: 0}
  wall: {luma: 230, height_cm: 100, pattern: plain, contrast: 24, grain: 0}   # or rgb: [r, g, b] in place of any luma
  obstacle: {luma: 170, height_cm: 20, grain: 0}
  ceiling: {luma: 235, height_cm: 250}  # optional; without it a rising ray meets the background
  ground: {depth_cm: 0}                # optional; the floor's keys too, defaulting to the floor's
```

The floor's edge is not a wall: a table top is a floor with no walls.

`surfaces` and the per-item `luma` only change the head camera's render
(ADR-041 §3). Wherever a `luma` is allowed, `rgb: [r, g, b]` may stand
instead, not beside it; a `luma` is the grey `[luma, luma, luma]`. The render
is RGB, the thumbnail is its Y channel (libjpeg's conversion, so a grey
surface's Y is its luma) and the planner frame is a colour JPEG (ADR-041 §7).
The floor is a world-anchored checker of `tile_cm` squares,
walls and obstacles are faces up to `height_cm`, shaded darker with distance,
and anything the ray misses is luma 40. The contacts and the rangefinders
ignore heights.

Texture is optional (`robocar_sim.texture`, ADR-041 §8). The floor's
`pattern` is `checker`, `planks` (boards `tile_cm` wide and `plank_cm` long,
dark seams) or `tiles` (`tile_cm` squares, light grout), each board or tile
toned within `tile_contrast`. A wall's `pattern` is `plain` or `brick`,
toned within `contrast`, and a wall may set its own (`{from: ..., to: ...,
pattern: brick}`). A `grain` adds noise of that range per 0.5 cm cell. The
patterns and the noise come from an integer hash of the cell, so a render
draws no random number and its bytes are the same everywhere. A `ceiling` is a
level, unbounded plane at `height_cm`, unshaded like the floor. A `ground` is
the room's floor past the polygon, `depth_cm` below it: `ground: {}` lets the
floor run on, `{depth_cm: 75, rgb: [...]}` is the room under a table. The twin's
arenas (`../twin/arenas/`) use them.

### The stepper

`python -m robocar_sim.plant` (`just sim::plant`) reads JSON lines on stdin
and answers each with one line on stdout. Nothing else is written to stdout.

```json
{"t":"init","seed":7,"arena":{"floor":[[-50,-60],[150,-60],[150,60],[-50,60]]},"start":{"x_cm":0,"y_cm":0,"heading_deg":0}}
{"t":"ready"}
{"t":"step","dt_ms":33,"left":{"drive":"forward","duty":2409},"right":{"drive":"forward","duty":2409}}
{"t":"reading","at_ms":33,"pose":{"x_cm":0.124,"y_cm":0.0,"heading_deg":0.0},"range_cm":{"front":null,"rear":null},"floor":{"front":true,"rear":true},"collided":false,"off_floor":false}
```

- The first line must be `init`; every later line is a `step` or a
  `render`. `dt_ms` is an integer 1..1000.
- `{"t":"render","pan_deg":-40,"tilt_deg":0}` is answered with
  `{"t":"frame","luma":"<base64>","jpeg":"<base64>"}`: `luma` is
  `Plant.render_luma()`, the head camera's 40×30 luma thumbnail of the current
  state, 1,200 bytes row-major; `jpeg` is `Plant.render_jpeg()`, the same view
  rendered at QVGA and encoded as a baseline YCbCr 4:2:0 JPEG, the frame the
  twin's planner request carries (ADR-041). The encoder
  (`robocar_sim.jpeg`) uses integer arithmetic only, so the bytes are the same
  on every machine. Angles take the firmware's signs, pan + = right and
  tilt + = up.
  It does not step or draw from the generator, so the readings of a run do
  not depend on how many frames it takes.
- Each message carries exactly the keys shown. A missing or unknown key, a
  value out of range, an invalid arena or a line that is not JSON is answered
  with `{"t":"error","message":"..."}` and the process exits with status 1.
- Pose figures are rounded to 0.001 on the wire.
- End of input exits with status 0.

### The demo

```bash
just sim::plant-demo
```

steps the plant through a fixed list of wheel commands in a walled room and
writes one `reading` line per step to `tmp/plant_demo_trace.jsonl`. Where
matplotlib is installed (the `viz` extra) it also draws the arena and the path
to `tmp/plant_demo.png`; otherwise it says the plot was skipped.
`python -m robocar_sim.plant_demo --help` lists the options (`--arena`,
`--seed`, `--out`, `--plot`).

## The trace viewer

```bash
just robocar-twin::view                               # every scenario
just robocar-twin::view scenarios/us-d5-stops-short-of-wall.yaml
```

runs the scenarios with the harness's `--traces`, then writes
`../twin/build/view/<scenario id>.html` for each and an `index.html` that
forwards to the first page. Each page's header has a scenario selector and
previous/next buttons (`[` and `]`) that move between the pages written
together, keeping the camera view. Directly, on traces already written:

```bash
uv run --extra view python -m robocar_sim.trace_view --traces ../twin/build/traces \
    --out ../twin/build/view ../twin/scenarios/*.yaml
```

![us-d5-stops-short-of-wall at 18 s: 19 cm from the wall and closing, the head camera inset top right](docs/trace-view/us-d5-stops-short-of-wall.png)

Each page embeds the trace, the scenario's arena and the robot description, so
it can be copied or attached on its own. It shows:

- **The robot in 3D** on the arena, posed from the trace's `pose` records.
  The chassis, wheels, rangefinder and floor-sensor mounts come from
  `plant.yaml`, so the drawing follows any change there; the carrier PCB, the
  motors and the pan/tilt head are drawn at nominal sizes. The
  head turns with the `head` records. Orbit, chase and top views.
- **The arena's surfaces as the plant renders them**: the floor and wall
  textures are baked with `robocar_sim.texture` and walls are as tall as the
  plant's, so the scene and the inset show what the planner's frames show
  (the page lights them itself). Obstacles take their colour.
- **The head camera's view**, an inset rendered from the lens as the pan/tilt
  and the pose place it, at QVGA's 4:3 (`C` toggles it). The lens's field of
  view is not in the repo; the 66° diagonal and the head's offsets are
  `plant.yaml`'s `camera:` estimates, the figures `Plant.render_luma()` uses
  for the twin's planner frames (ADR-041).
- **What the sensors saw.** The trace does not carry the plant's readings, so
  the page redraws them at every pose with `Plant.sense()`: the same rays and
  floor test the plant steps with, without the noise. A front ray inside the
  reflex distance turns red, a floor sensor over an edge turns red.
- **A timeline** of the wheels (signed duty, brake bands), both ranges with
  the 15 cm reflex threshold, the floor sensors, the speed, contacts, and a
  tick per planner record. Click or drag to seek, wheel to zoom.
- **The records** in order, the current one highlighted; click one to seek.

A scripted scenario has no plant, so its robot stays at the origin and only
the timeline moves. The page loads three.js 0.170.0 from jsDelivr; offline it
falls back to a 2D top view. `#t=<ms>&view=top` in the URL opens it at a time
and view.

Why a static page rather than a Python viewer: it needs no dependency beyond
the core, opens in any browser without a running process, keeps the whole run
in one file to scrub back and forth, and a scenario's page can be shared as is.
Genesis needed torch and several GB for the same picture.

## The legacy model

The root-level `debug_*.py` scripts are standalone analyses of the legacy
motor model (`uv run python debug_differential.py`).

Known limits of the legacy model, which the plant does not share: with Pymunk
on, its one rangefinder ray starts inside the chassis and never sees an
obstacle; the chassis sinks about 10 cm into an obstacle it drives at; it writes `simulation_errors.log` to the
working directory.

## Tests

```bash
just sim::test           # everything
just sim::test-plant     # the plant, the arena schema, the stepper
uv run --extra dev pytest tests/ --cov=src --cov-report=term   # with coverage, as CI runs it
```

CI (`test.yml`, the Python Simulation Tests job) runs the suite on the core and `dev`
dependencies with `--cov-fail-under=25`. Tests of the viewer and the camera
are skipped there because the `viz` extra is not installed.
`tests/test_imports.py` imports every module in the package, since `ty`
ignores unresolved imports and would not report a module that imports one
that was removed. The viewer, the camera and `main` cannot be imported there,
so the same file also reads every module's source and checks that each import
from within the package names a module and a name that exist.

```bash
just sim::lint           # ruff check
just sim::format         # ruff format
just sim::type-check     # ty check src/
```

## Releases

release-please owns `version.txt`, `CHANGELOG.md`, the `version` line in
`pyproject.toml` and the project's entry in `uv.lock` (component
`robocar-simulation`, distribution `esp32-robot-simulation`). Do not edit them
by hand.
