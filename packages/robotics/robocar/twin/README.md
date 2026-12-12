# robocar-twin — behaviour twin for the robocar planner and executor

The robocar's planner loop and its 30 Hz executor compiled for the host and
run on a virtual clock, driven by scripted scenarios and checked against what
the robot should do. A scenario's range and floor readings are scripted, or
come from the physics plant in [`../simulation`](../simulation/README.md),
stepped once per executor tick ([The plant](#the-plant)).
Requirements are in [PRD-017](../../../../docs/requirements/PRD-017-robocar-behaviour-twin.md),
the design in [ADR-030](../../../../docs/decisions/ADR-030-robocar-behaviour-twin.md)
and [ADR-036](../../../../docs/decisions/ADR-036-robocar-twin-plant-port.md).
This README covers how to use it.

The twin runs the firmware's own C, unmodified: `planner_cycle_core.c` (the
per-cycle decisions extracted from `planner_task.c`), `plan_activity`,
`plan_budget`, `scene_change`, `ambient_audio`, `speech_budget`,
`dialogue_style`, `goal_state` and `gemini_parse` for the planner, and
`reactive_controller.c` (its host path), `motor_controller.c`,
`ultrasonic_core.c`, `head_aim.c`, `idle_gaze.c`, `cliff_core.c` and
`cliff_sensor.c` for the executor, built against the host shims in
`../test/include` (see [`CMakeLists.txt`](CMakeLists.txt)). Python never
reimplements gate or reflex logic: the harness supplies the world and the
model's replies and reads the trace.

```
harness (Python) ──JSONL stdin──▶ robocar-twin (C) ──JSONL stdout──▶ harness
 scenario world events            planner_cycle_core, the executor   assertions,
 model replies                    and firmware modules on a          scorecard
 plant readings                   virtual clock
      ▲
      │ JSONL, one step per executor tick (only with plant: physics)
      ▼
 robocar_sim.plant (Python, ../simulation, its own uv project and process)
```

## Quickstart

Needs CMake, a C compiler, `libcjson-dev` (`brew install cjson` on macOS) and
`uv`. From the repo root:

```sh
just robocar-twin::test          # build, ctest, harness unit tests, every scripted scenario
just robocar-twin::test-physics  # build, then the scenarios that run against the physics plant
just robocar-twin::run           # every scenario of both kinds, scorecard at build/scorecard.json
just robocar-twin::unit          # harness unit tests only; scenario files validated, not run
just robocar-twin::build         # build/robocar-twin
just robocar-twin::clean
```

`test` never starts the plant and installs nothing from `../simulation`.
`test-physics` and `run` first build the plant's environment from the
simulation's `uv.lock` (its core dependencies: numpy, pymunk and pyyaml), so
a stale lock fails there and not inside a scenario.

CI runs both in the Python Suites job of
[`.github/workflows/test.yml`](../../../../.github/workflows/test.yml):
`just robocar-twin::test` on any change here, under `../main/` or to the
`../test/` files the twin compiles, and `just robocar-twin::test-physics` on
those and on the plant's sources, lock and interpreter pin
(`../simulation/src/`, `pyproject.toml`, `uv.lock`, `.python-version`). The
entries and trigger paths are `robocar-twin`
and `robocar-twin-physics` in
[`.github/python-suites.json`](../../../../.github/python-suites.json).

To keep each scenario's trace, run the harness directly:

```sh
cd harness && uv run python -m robocar_twin run --scenarios ../scenarios/*.yaml --traces ../build/traces
```

That runs the physics scenarios too, so the plant must be installable; name
only the scripted files to do without it.

## Layout

| Path | Contents |
|---|---|
| `src/twin_main.c` | virtual clock, event loop, JSONL protocol, the glue that stands in for the FreeRTOS tasks (each piece cites the firmware lines it mirrors) |
| `src/twin_exec.c` | what sits under the executor: the rangefinder bus over `ultrasonic_core.c`, the PCA9685 that `motor_controller.c` writes, the floor sensors' sample, and the executor's bring-up and tick |
| `src/twin_signals.c` | deterministic synthetic camera luma (from the scene name) and microphone PCM (from the seed) |
| `src/twin_sha256.c` | SHA-256 for the request key |
| `tests/smoke.sh` | ctest smoke test: no link, no request, a `no_link` stop |
| `tests/plant.sh` | ctest for the plant exchange: one request per tick, after that tick's `wheels` record; which range values are readings and which are failed reads, to the wheels and to the planner; and the error exits (wrong id, wrong record, closed stdin, a range that is not a number, a scripted reading with an external plant) |
| `tests/drift_guard.py`, `tests/test_drift_guard.py` | The drift guard (issue #981), run by ctest and the `robocar-twin-drift-guard` pre-commit hook: a `main/` file the twin compiles (the sources in `CMakeLists.txt` and the `main/` headers they include, in the branches the twin's definitions select) includes no FreeRTOS header and nothing that resolves only in ESP-IDF, and every `main/*_core.c` is built here or in `../test/CMakeLists.txt` |
| `harness/` | uv project: scenario loader, model ports, plant ports, runner, assertions, scorecard ([harness README](harness/README.md)) |
| `scenarios/*.yaml` | one file per user story |
| `arenas/*.yaml` | the arenas the physics scenarios name; the schema is the plant's ([simulation README](../simulation/README.md)) |

## Protocol

One JSON object per line. The harness writes `config`, every world event in
time order, then `{"t":"run"}`.

| Direction | Records |
|---|---|
| harness → twin, before `run` | `config` (`seed`, `duration_ms`, `planner_period_ms`, optional `plan_budget_max_requests`, `plan_budget_max_tokens`, `head`, `cliff`, `plant`, `persona`); world events `frame`, `range`, `range_fail`, `floor`, `sound`, `voice_turn`, `console`, `link`, `flag` (`key`, `value`: `toy-greetings` only, driving the latch `feature_flags.c` uses), each with `at_ms` |
| twin → harness | `model_request` (`id`, `at_ms`, `kind`, `descriptor`, `key`, and `body` against a rendered frame), after which the twin blocks for one `model_response` (`id`, `status`, `latency_ms`, `body`) |
| twin → harness, with `"plant":"external"` | `plant_request` (`id`, `at_ms`, `dt_ms`, `left`, `right`) after every executor tick, after which the twin blocks for one `plant_response` (`id`, `range_cm`, `floor`); and `render_request` (`id`, `at_ms`, `pan_deg`, `tilt_deg`) at every planner tick, answered by one `render_response` (`id`, `luma`, optional `jpeg`); see [The plant](#the-plant) |
| twin → harness, trace | `cycle`, `goal`, `force_stop`, `utterance`, `suppressed`, `announce`, `backoff`, `speak_not_offered`, `note_offered`, `note`, `note_not_offered`, `toy_greeting` (`verdict`, `toy`), `wheels`, `head`, and a final `done`. A planner `utterance` carries `speakers` (2 for a toy banter transcript); `model_request`'s descriptor carries `toy`, the mode `greet_toy` was declared under |

World events whose `at_ms` falls inside a reply's latency window are applied
before the reply is handled, which is what lets a scenario put a voice turn in
the middle of a planner request (US-A4). `cycle` records use the field names of
the planner log line in `planner_task.c` (`why`, `step`, `still`, `scene`,
`gate`, `spent_*`).

### The executor

The executor ticks every 33 ms from `t = 0`, after any world event, voice-turn
end or microphone frame at the same instant. Ticks inside a reply's latency
window run against the previous goal, as on the robot. There is no switch that
turns it off; two `config` keys add inputs to it:

| `config` key | Default | Effect |
|---|---|---|
| `head` | `false` | Servos present: the executor aims the head and `head` records are traced. Each planner tick samples the servo position and `head_settled`, as `planner_task.c` does at capture, for the frame's pose (`-` when unsettled or between dwell poses) and the goal's head angles. The idle gaze faces forward while a voice turn runs. `pose` on a `frame` is ignored |
| `cliff` | `false` | Cliff reflex armed. It starts as "no floor" under both sensors and holds the wheels until `floor` events say otherwise |

The world events that feed it:

| Event | Fields |
|---|---|
| `range` | `cm` (2..400, the bounds `ultrasonic_core_decode()` accepts), optional `sensor`: `front` (default) or `rear` |
| `range_fail` | optional `sensor`; the sensor's reads fail from then on |
| `floor` | `front`, `rear`: whether there is floor under each sensor |

A rangefinder ranges what is in front of it at its trigger and is read 132 ms
later; triggers are 165 ms apart (`ULTRASONIC_CONVERSION_MS` plus a tick to
read and a tick to re-trigger). A range held for less than 165 ms can fall
between two triggers and never be read. Until the first `range` event for a
sensor its reads fail. The obstacle reflex is the executor's reaction to a
front reading, so a scenario scripts the obstacle; there is no `reflex` event.

The planner's evidence comes from `reactive_controller_get_telemetry()`, as in
`planner_task.c`: range, range validity, `robot_moving` and reflex trips. Its
tick at `t = 0` runs before any read has completed, when the executor reports
no valid range (`distance_valid`, #1187), so the first real reading becomes
`plan_activity`'s range reference and does not wake the planner. A scenario
that needs the planner awake at 15 s wakes it some other way, such as a
`console` line at 5 s.

Two trace records, written when the state changes:

```json
{"t":"wheels","at_ms":20262,"left":{"drive":"brake","duty":0},"right":{"drive":"brake","duty":0}}
{"t":"head","at_ms":4290,"pan_deg":-24,"tilt_deg":0,"mode":"gaze","settled":false}
```

`drive` is `forward`, `reverse`, `coast` (IN1 = IN2 = low) or `brake`
(IN1 = IN2 = high), decoded from the direction channels `motor_controller.c`
wrote; `duty` is the PCA9685 count, 0..4095, after the driver's 300 ms rise
ramp. Both wheels coast at duty 0 after `motor_controller_init()`; that state
is not traced. With `head` set the first `head` record is the state after
tick 0. `mode` is `reactive_head_mode_name()`.

### The plant

By default the world is the scenario's script. With `"plant":"external"` in
`config` the range and floor readings come from outside instead: after each
executor tick, and after that tick's `wheels` and `head` records, the twin
writes one `plant_request` and blocks for the `plant_response`, as it does for
a model request.

```json
{"t":"plant_request","id":607,"at_ms":20031,"dt_ms":33,
 "left":{"drive":"forward","duty":2409},"right":{"drive":"forward","duty":2409}}
{"t":"plant_response","id":607,"range_cm":{"front":38,"rear":null},
 "floor":{"front":true,"rear":true}}
```

| Field | Meaning |
|---|---|
| `id` | the tick's index, from 0; the response must carry the same one |
| `at_ms`, `dt_ms` | the tick's time and the executor's period, 33 ms; the response is the world at `at_ms + dt_ms` |
| `left`, `right` | the wheels as that tick left them, in the form of a `wheels` record |
| `range_cm.front`, `.rear` | what each rangefinder's next trigger ranges: whole centimetres in 2..400. `null`, a value outside that range or one with a fraction is a failed read |
| `floor.front`, `.rear` | what the next tick's floor sample reads; it has an effect only with `cliff` set |

Before the first response both rangefinders' reads fail and the floor sample
is invalid, which the cliff reflex takes as no floor. A reading still takes the
firmware's read cycle, so the first range is readable at 297 ms. Requests are
strictly sequential with model requests: the ticks inside a reply's latency
window each exchange with the plant before the reply is handled.

Each planner tick's frame comes from the plant too (ADR-041). After sampling
the head, the twin writes one `render_request` with the head angles of that
sample (firmware signs: pan + = right, tilt + = up; 0/0 without `head`) and
blocks for the `render_response`:

```json
{"t":"render_request","id":2,"at_ms":30000,"pan_deg":0,"tilt_deg":0}
{"t":"render_response","id":2,"luma":"<base64 of 1200 bytes>","jpeg":"<base64 JPEG>"}
```

`luma` is the 40×30 thumbnail `scene_fingerprint_from_luma()` reads, rendered
from the plant's state after the last `plant_response`. It must decode to
exactly 1,200 bytes. The frame's scene in the model request's descriptor is
`r:` and the first 8 hex digits of its SHA-256. `jpeg` is the same view at
QVGA as a colour (YCbCr 4:2:0) JPEG (`Plant.render_jpeg()`), the image the planner
request carries (ADR-041 §7). With it, the twin builds the request body with
the firmware's `gemini_request.c` and keys the request by the body's SHA-256;
without it, by the descriptor.

With an external plant the twin refuses `range`, `range_fail`, `floor` and
`frame` world events. A `plant_response` with another id, a line of another type, or
stdin closing while the twin waits ends the run with an error message and a
non-zero exit status, as for a model response.

The harness sets the key for a scenario whose `plant:` is `physics` and
relays each request to `python -m robocar_sim.plant`, started as a child
process: the plant has its own `uv.lock`, and the harness's does not depend on
it. The step exchange is not copied into the trace; each render is, as
`{"t":"render","at_ms","pan_deg","tilt_deg","luma"}`. The harness also adds a
`pose` record whenever the plant's pose, `collided` or `off_floor` changes:

```json
{"t":"pose","at_ms":19965,"x_cm":82.549,"y_cm":0.0,"heading_deg":0.0,"collided":false,"off_floor":false}
```

The pose is the centre of the four wheels in the arena's frame, in centimetres and
degrees (heading 0 along +x, counter-clockwise positive), at the time of the
reading, one tick after the request. `collided` is true while the chassis
touches a wall or an obstacle and `off_floor` once both front, both rear,
both left or both right wheels are outside the floor polygon. Every chassis, motor and sensor-mount figure the plant uses is
an estimate (`../simulation/src/robocar_sim/plant.yaml`), so a physics
scenario asserts ordering and wide bounds, not distances (ADR-036 §4). The
scenario key, the arena and the plant's command are in the
[harness README](harness/README.md#the-plant-port).

The virtual clock is 64-bit milliseconds, like `esp_timer`; firmware modules
take their own `uint32` casts, so a run can cross the day-49 wrap. Microphone
frames are noted at the end of their 64 ms, as `ambient_listener.c` stamps
them, so a sound starting exactly on a tick is heard by the next tick, not
that one. A `voice_turn` holds the microphone only for its `record_ms` (the
whole turn when omitted); a second turn requested while one runs is queued
and starts when it ends, as the depth-1 queue does once the task has taken
the first. The field-level details are in the
[harness README](harness/README.md) and in `src/twin_main.c`.

## Adding a scenario

1. Pick the user story in PRD-017 and write `scenarios/us-<id>-<slug>.yaml`:
   a world timeline, a model binding and `expect:` assertions. The format and
   the assertion list are in the [harness README](harness/README.md#scenario-format).
2. Work out the expected timings from the firmware (`plan_activity.c` for the
   ladder, `planner_task.c` for announces, `reactive_controller.h`,
   `ultrasonic_core.h`, `cliff_core.h` and `head_aim.h` for the executor), and
   say in the file's header comment where each number comes from. The planner
   boots dormant, so a scenario needs an event before it plans at all; a
   `range` at 0 s is one (see [The executor](#the-executor)).
   For a story about where the wheels take him (a wall reached, an edge
   avoided), name the physics plant with `plant:` and an arena under
   `arenas/`. Say in the header which numbers are the firmware's and which are
   the plant's estimates, and assert the second kind as ordering and wide
   bounds. Hours-long scenarios stay scripted: a coupled run exchanges about
   1,800 messages per simulated minute.
3. `cd harness && uv run python -m robocar_twin check --scenarios ../scenarios/<file>`
   validates it without running it; `just robocar-twin::test` runs it, or
   `just robocar-twin::test-physics` if it names the plant.
4. Check that it can fail: break the behaviour it targets under `../main/`
   (`planner_cycle_core.c` for a planner story, `reactive_controller.c`,
   `cliff_core.c` or `idle_gaze.c` for an executor one), rebuild, and confirm
   the scenario goes red, then restore.

## Model replies and cassettes

A scenario binds `models.planner` to `inline` (replies written in the
scenario, including a shorthand for Gemini `functionCall` parts) or to
`replay:<dir>`, which reads `<dir>/<key>.json` (`{status, latency_ms, body}`)
and fails, naming the key and descriptor, when a cassette is missing. Reply
bodies are raw `generateContent` JSON parsed by the firmware's
`gemini_parse_response()`. The scenarios all use `inline`; there are no
recorded cassettes yet.

Against the physics plant, each planner request carries the body the
firmware would send: `gemini_request.c` (ADR-030 §2) builds it around the
plant's JPEG, with the speech inputs from `planner_cycle_speak_inputs()`, the
rangefinder clause from the executor's telemetry and the scenario's
`persona` (default `fi-1950`, the firmware's default). Quests are not
modelled. The key is the body's SHA-256, so a changed prompt, tool, persona,
gate or frame is a new cassette. Recording (`RecordPort`, behind
`GEMINI_API_KEY` and a spend guard) sends that body byte for byte. The trace
keeps the descriptor and `body_bytes`, not the body. A scripted frame has no
image, so its requests are keyed by the descriptor and cannot be recorded.

## Limitations

- **A scripted frame's request key is a proxy.** It is the SHA-256 of a
  canonical descriptor the twin builds (`gate`, `kind`, `pose`, `scene`,
  `speak_allowed`; sorted keys, no whitespace), not of a request body, since a
  scripted frame has no image. Against the physics plant the key is the body
  hash (ADR-041 §7).
- **The planner frame is a render of estimates.** The JPEG is the plant's
  ray cast of the arena at QVGA, in the arena's estimated colours, at an
  estimated IJG quality; a
  recorded reply is evidence of how the model reads that picture, not the
  robot's camera.
- **Voice turns are scripted world events.** The twin glue mirrors what
  `voice_turn.c` does to the counters the planner reads (turn count, busy flag,
  `speech_budget_notes()`), with line citations in `src/twin_main.c`;
  `voice_turn_core` is phase 2.
- **Not modelled:** TTS playback time (a planner line never quarantines the
  microphone), the start cue, manual leases, and the microphone's quarantine
  after a head movement (`ambient_head_quiet()`): with `head` set the twin
  hears sounds the robot's listener would drop while the head moves.
- **No reflex horn.** On the robot a reflex that stops a drive requests the
  horn clip (`sound_clips_request()` in `reactive_task()`), and its playback
  quarantines the microphone for the clip and
  `AMBIENT_PLAYBACK_HANGOVER_MS`. The executor's host tick has no such step
  and the twin's microphone never sees playback, so a `sound` scripted just
  after a reflex or cliff trip is heard here where the robot's listener is
  muted. No scenario does that today.
- **The head is modelled only with `head` set.** Without it the servos read as
  absent, the head as unavailable, and a frame's pose is the scripted one.
- **A scripted world does not move with the robot.** In a scenario without
  `plant: physics`, range and floor readings are what the scenario scripts,
  whatever the wheels do: a back-off from an edge does not bring the floor
  back, and a drive toward a wall does not shorten the range. With the plant
  they follow the pose, and are as good as the plant's estimates: nothing in
  `plant.yaml` is measured (ADR-036, open question 1). With the plant the
  planner's frames are renders of the arena from those estimates (camera
  field of view and mount, surface lumas; ADR-041), a picture good enough to
  move the gates, not the room's. Sounds and voice turns are scripted either
  way.
- **A timed turn is open loop.** The firmware times `rotate` at
  `MOTION_ROTATE_DEG_PER_S` (110°/s, a little above the plant's in-place rate
  at 60 %) and then coasts; in the plant a `rotate` of 90 ends near 72°
  (`us-b1-wall-turns-into-view`). Both figures are estimates, so a scenario
  asserts a heading after a `rotate` only within a wide margin.
- **Under 2 cm the plant reports no reading**, and a failed read leaves the
  last good reading standing (#1185), so a robot that reaches a wall keeps
  whatever that reading said. The datasheet page gives a 2 cm blind zone and not what the sensor
  returns inside it, so this is an assumption (`plant.yaml` `min_cm`), and
  the outcome of any scenario in which he touches a wall depends on it.
- **Two start-up rules have no test**, because nothing the trace records
  depends on them. A rangefinder trigger latched before the first `range`
  event or plant response is a failed read and not a 400 cm reading: either
  way the path counts as clear, and the planner has no valid range until a
  read succeeds. With an external plant the floor sample is invalid until
  the first response, 33 ms in, and no goal exists that early. The scripted
  case, armed with no `floor` event at all, is
  `scenarios/us-d4-cliff-fails-closed.yaml`.
- **A link coming up does not wake the planner**, matching `main.c`, so a
  scenario that expects a request on link-up depends on the dormancy state at
  that moment.
