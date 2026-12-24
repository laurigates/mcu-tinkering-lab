# ADR-041: Rendered Head-Camera Frames in the Robocar Twin

**Status**: accepted
**Date**: 2026-11-28
**Confidence**: 7/10 (built and held by the scenarios in §6, whose rendered
fingerprints clear both gate thresholds; the camera figures and the surface
lumas are still estimates, not measurements of the robot or the room)
**Issue**: [#1340](https://github.com/laurigates/mcu-tinkering-lab/issues/1340) (phase 1; phase 2 in §7, 2026-11-29)
**Amends**: [ADR-036](ADR-036-robocar-twin-plant-port.md) §3 (the plant
port gains a render exchange; `step` and `plant_request` are unchanged), §2
(the arena schema gains surfaces, `plant.yaml` gains a camera), and its open
question 3
**Related**: [ADR-030](ADR-030-robocar-behaviour-twin.md) §2 (phase 2 waits
on `gemini_request.c`), [ADR-029](ADR-029-idle-gaze-and-wander.md) (dwell
poses)

---

## Context

In a twin scenario a camera frame is a scripted `frame: {scene, pose}` event.
`twin_scene_luma()` (`twin/src/twin_signals.c`) hashes the scene name into a
fixed 40×30 luma thumbnail, and `scene_fingerprint_from_luma()` turns it into
the 8×6 block fingerprint that `scene_change` and `plan_activity` compare.
With `plant: physics` the robot can drive up to a wall while its scripted
scene stays `hallway`. The trace viewer (#1338) already draws the head's view
from the pose and the head angles, after the run and for display only.

Phase 1 of #1340 replaces the scripted thumbnail with a render of the arena
from the head's pose at capture, for the gates only. Phase 2 (JPEGs for
recorded model replies) was blocked on extracting `gemini_request.c`; it is
decided in §7, added once that extraction landed.

Facts the decisions rest on:

- The fingerprint stores each block as its deviation from the frame mean
  (`scene_change.h`), to cancel AGC/AEC drift. A frame that is one flat luma
  everywhere has a zero fingerprint, whatever that luma is.
- References are kept per dwell pose (C, L, R, F). A frame between poses is
  neither compared nor adopted, and a pose with no reference yet takes its
  first view as novel (`scene_change_novel()`). A pan from C to L therefore
  compares L with L's own reference, or with none.
- The twin's main loop is planner-driven. `advance_to(t)` runs every executor
  tick with `at_ms <= t`, each with its `plant_request`/`plant_response`
  exchange, and then `planner_tick(t)` samples the servo position for the
  fingerprint pose. Each `plant_response` is the world at `at_ms + dt_ms`, so
  at `planner_tick(t)` the plant has been stepped to the first 33 ms boundary
  at or after `t`. Planner captures come seconds apart; plant steps come
  1,800 a minute.
- `Plant.sense(pose)` already reads every sensor at a pose without advancing
  time or drawing from the generator.
- The lens field of view and the camera's mount on the head are not measured.
  The viewer uses a 66° diagonal at QVGA 4:3, a constant in
  `trace_view.html`, with the lens offset hard-coded there too.

The five questions were put to a PAL consensus run (gemini-4-argon for,
deepseek-v4-pro against, kimi-k3 neutral) on 2026-11-28, and the protocol
question again, with the scheduling facts above, to the same three models,
all neutral. Where the decision differs from the brief, the run changed it;
the record is under "How this was decided".

## Decision

### 1. The plant renders, with a numpy ray-caster

`Plant.render_luma(pan_deg, tilt_deg) -> bytes` casts one ray per thumbnail
pixel from the lens and returns 1,200 bytes, row-major, 40 wide and 30 high.
It uses numpy only, adds no dependency, and lives with the geometry it
renders. Like `sense()`, it is read-only: it does not step, draw from the
generator or change the motors, so a run's readings do not depend on how many
frames were taken.

Determinism is the plant's existing contract: same arguments, same bytes,
across processes on one locked environment. To hold it at a `uint8`
boundary the renderer:

- computes ray directions element-wise in `float64`, with no `matmul`, `dot`
  or reductions (`sum`, `mean`), whose order can change with SIMD or BLAS;
- breaks ties between equal hit distances by a fixed surface order (walls,
  then obstacles, then floor, each in arena order);
- quantises once, at the end, with `np.floor(x + 0.5)` and a clip to 0..255.

A golden test hashes the thumbnails of a fixed set of poses in a fresh
process, beside `tests/test_plant_stepper.py`'s readings check. Bit-identity
across operating systems or numpy versions is not promised; the golden hash
is what CI checks, and a numpy bump that changes it is a plant finding.

### 2. A separate render exchange; `step` is unchanged

The plant port gains one blocking request, sent by `planner_tick(t)` after it
samples the servo position, only when `plant: physics` and only on a tick
that captures:

```json
{"t":"render_request","id":12,"at_ms":30000,"pan_deg":-40,"tilt_deg":0}
{"t":"render_response","id":12,"luma":"<base64 of 1200 bytes>"}
```

The harness relays it to the plant as

```json
{"t":"render","pan_deg":-40,"tilt_deg":0}
{"t":"frame","luma":"<base64 of 1200 bytes>"}
```

- `id` counts render requests from 0, separately from the executor tick ids.
  `at_ms` is the planner tick's time, for the trace.
- The plant renders its current state, which is the state the last
  `plant_response` reported. No step can come between that response and the
  render, so the frame is the world at the first executor boundary at or
  after `t`, the same skew the rangefinders have.
- `luma` is standard base64 with padding (1,600 characters), and decodes to
  exactly 1,200 bytes. Anything else from the plant ends the run, as a range
  of the wrong JSON type does: a bad frame would read to the gates as a scene.
- Exact keys, as for `init` and `step`. `render` is valid at any point after
  `ready`, before the first `step` too (a capture at `t = 0`).
- `step`, `reading`, `plant_request` and `plant_response` keep their keys.
- The harness writes each exchange to the trace as
  `{"t":"render","at_ms","pan_deg","tilt_deg","luma"}`, and the twin names the
  frame's scene `r:<first 8 hex of its SHA-256>` in the model request's
  descriptor, so a trace shows which frames were the same.

The twin takes the pan and tilt from the same servo sample that sets the
fingerprint's pose, so the picture and the pose letter agree.

### 3. Surfaces carry luma and shading

Every floor, wall and obstacle gets a base luma, and every render shades it,
because flat surfaces give a zero fingerprint whenever one surface fills the
frame: an all-wall view and an all-floor view would read the same. The arena
schema (`robocar_sim.arena`) gains optional keys, still with unknown keys an
error:

```yaml
surfaces:                       # optional; defaults shown
  floor: {luma: 90, tile_cm: 20, tile_contrast: 24}
  wall: {luma: 230, height_cm: 100}
  obstacle: {luma: 170, height_cm: 20}
floor: [...]
walls:
  - {from: [150, -60], to: [150, 60], luma: 170}     # per-item override
obstacles:
  - {box: {center: [80, 0], size: [20, 30], heading_deg: 0}, luma: 60}
```

- The floor is a world-anchored checker of `tile_cm` squares, base luma plus
  or minus half of `tile_contrast`. It is low-frequency on purpose: at 40×30 a
  fine texture would alias as the robot moves and the gates would read motion
  as change.
- Walls and obstacles darken with distance, `luma × max(0.4, 1 − d / 400 cm)`,
  so driving at a wall changes the frame before the wall fills it.
- Beyond the arena (no hit) is a fixed background, luma 40.
- Walls and obstacles are vertical faces from the floor to `height_cm`, so a
  low wall is seen over. Obstacles have no top face; a ray that passes over
  one meets the floor or the background.

The first defaults (floor 150, wall 200, obstacle 90) gave a wall too little
contrast against the floor; the built ones above are what the scenarios in
§6 ran with. They are a starting point. The scenario in §6 checks that they move a
fingerprint past the thresholds (`scene_change` 8, `plan_activity` 6), and the
thresholds are judged against rendered fingerprints, not against luma
differences on paper.

### 4. Camera figures go in `plant.yaml`

`plant.yaml` gains a `camera:` section, marked as estimates with what to
measure, as every other figure there is:

```yaml
camera:
  fov_diag_deg: 66            # estimate: XIAO Sense stock lens; measure on the bench
  aspect: [4, 3]              # QVGA
  pan_pivot: {x_cm: ..., y_cm: ..., z_cm: ...}   # chassis origin -> pan axis
  lens: {x_cm: ..., y_cm: ..., z_cm: ...}        # tilt axis -> lens, head at 0/0
```

The section states the convention: pan about the chassis +z first, then tilt
about the panned head's left-right axis. Angles take the firmware's signs
(`goal_state.h`): pan + = right, tilt + = up, so in the arena frame, where
headings grow counter-clockwise, the head's yaw is the heading minus pan. The
built section names three offsets, `pan_axis` (axle midpoint to pan axis),
`tilt_axis` (pan axis to tilt axis) and `lens` (tilt axis to lens), each at
head 0/0. The viewer had turned the head counter-clockwise for a positive
pan; it now turns it clockwise, as the robot does. `trace_view.py`
writes these figures into the page, and the page's `HEAD_FOV_DIAG_DEG` and
lens offsets go, so the viewer and the gates draw the same picture.

### 5. Frames exist only at planner captures

- With `plant: physics`, the twin sends `render_request` on every planner
  tick that captures, and the loader refuses `frame` events: two sources of
  a frame would let a scripted scene hide the render.
- With `plant: scripted` nothing changes: `frame` events and
  `twin_scene_luma()` stay, and no render exchange happens.
- The capture has no latency. The frame is rendered from the state at the
  boundary after `t` with the head angles sampled at `t`. That is exact for a
  settled head, which is the only frame the gates compare or adopt. A
  mid-slew frame may show the head a little ahead of where the exposure saw
  it, and the gates discard it anyway. Exposure and readout time are a
  follow-up if a scenario ever depends on them.

### 6. The acceptance scenario holds the pose

A pan from open floor to a wall does not test the render: the new pose has
its own reference, or none, and its first view is novel whatever the pixels.
The scenario that does:

1. At pose C, facing open floor, the robot speaks, which sets C's reference.
2. A `drive` (or a turn in place) brings a wall into the C view, the head
   still at C.
3. The scenario asserts that `scene_change` is novel at C on a later capture,
   with a score at or above the threshold.

A control run with the robot standing still asserts the opposite: same pose,
no change, no `speak`.

As built, these are `us-b1-wall-turns-into-view` and
`us-b3-still-room-stays-quiet`, in an arena open ahead and walled on both
sides and behind (`twin/arenas/walled-bay.yaml`). B1 turns in place; the
30 s frame differs from the 15 s one and plan_activity requests on it, and at
45 s, once `speech_budget`'s 20 s gap since the 16 s line has passed,
`speak` is offered on the view alone (gate `V`). B3 is the same run without
the turn, and its 45 s gate is closed (`.`). The 30 s tick cannot carry the
`speak` assertion: the gap still holds it back there in both runs. When B1
was built the plant turned the timed `rotate` of −90 about 250°, which is why
the arena is walled on both sides; a coasting-gearbox drag in the plant and a
firmware yaw estimate taken from the plant (300°/s) since bring it to about
80°. A pan scenario can still check reference isolation
(a first view at L is novel, a frame mid-slew is not compared), but it is not
the evidence that frames come from the render.

### 7. Phase 2: a planner request carries the rendered JPEG, keyed by its body

Added 2026-11-29, after `gemini_request.c` was extracted (ADR-030 §2).

- **The plant renders the frame the planner sends.** `Plant.render_jpeg()`
  casts the same rays as the thumbnail at QVGA (320×240, `camera.c`'s
  `FRAMESIZE_QVGA`) and encodes a baseline YCbCr 4:2:0 JPEG, the layout the
  OV3660 sends, with `robocar_sim.jpeg`. The stepper's `frame` carries it as
  `jpeg` beside `luma`, and the harness relays it in `render_response`.
- **Colour.** The model is shown a colour frame on the robot, so the render
  is RGB: every surface takes `rgb: [r, g, b]` where it took `luma`, and a
  `luma` is the grey triple. The gates read the 40×30 thumbnail as the Y of
  the same cast through libjpeg's integer conversion, as the firmware's
  decoder gives them Y; a grey surface's Y is its luma exactly, so every
  phase-1 frame and digest is unchanged.
- **The encoder is integer-only.** A cassette is keyed by the bytes of the
  body that carries the frame, so the bytes must not depend on the machine.
  The encoder follows libjpeg's integer colour conversion (`jccolor.c`), its
  2×2 downsampling with alternating bias (`jcsample.c`), its integer DCT
  (`jfdctint.c`) and its sign-symmetric quantization with the Annex K
  tables, so it uses no float and no `cos`; where Pillow is installed its
  scan is checked byte for byte against libjpeg's at qualities 15 to 95, in
  colour and in grey. It is about 300 lines of numpy,
  where Pillow would be a core dependency of every coupled scenario's plant
  (ADR-036 §3). The quality, IJG 80, is an estimate: `camera.c`'s
  `jpeg_quality` 15 is the OV3660's own scale.
- **The twin builds the body the firmware would send.** It compiles
  `gemini_request.c`, `gemini_tools_core.c` and the persona table
  (`voice_persona_table.c`, split from `voice_persona.c` so it needs no NVS),
  and takes the speech inputs from `planner_cycle_speak_inputs()`, which
  `gemini_backend.c` now calls too. The rangefinder clause comes from the
  executor's telemetry, the persona from the scenario's `persona` (default
  `fi-1950`, the firmware's `VOICE_PERSONA_DEFAULT`), and quests are not
  modelled. The twin stops the run if the speech inputs disagree with the gate
  verdict it logs.
- **The key is the body's sha256.** `model_request` carries `body` and `key`
  beside the descriptor; the harness checks the key against the body, and
  the live port (`RecordPort` until #982, `LivePort` since) sends the body byte for byte, so a cassette is keyed by what
  Gemini received. Any change to the prompt, the tools, the persona, the gates
  or the frame is a new key. The trace keeps the descriptor and `body_bytes`,
  not the body.
- **A scripted frame keeps the descriptor key.** It has no image to send, so
  its requests stay keyed by the descriptor (ADR-030 §5) and cannot be
  recorded live. No committed cassette was keyed against a rendered frame, so
  nothing is re-recorded.

The source of the JPEG was put to Lauri, who chose this numpy encoder over
Pillow in the plant or stored JPEG fixtures that do not follow the pose, and
asked for colour (2026-11-29). Other encoders were weighed and not taken:
esp32-camera's software encoder (`fmt2jpg`, a jpge port) is not what the
robot runs, since `camera.c` asks for `PIXFORMAT_JPEG` and the OV3660
encodes on the sensor, so compiling it would trade one stand-in for another;
libjpeg-turbo bindings or OpenCV add a native dependency whose bytes can
move between versions; an encoder compiled into the C twin adds vendored
code for no gain over this one. A closer match to the robot's frames is a
measurement (a `snap` frame against a render of the same scene), not a
different encoder.

### 8. Surfaces take patterns and grain

Added 2026-11-29, at Lauri's request for colour and texture in the scenarios.

- **The schema.** `surfaces.floor.pattern` is `checker` (the default, §3),
  `planks` (boards `tile_cm` wide and `plank_cm` long along x, each row offset
  and each board toned within `tile_contrast`, dark seams) or `tiles`
  (`tile_cm` squares toned within `tile_contrast`, light grout).
  `surfaces.wall.pattern` is `plain` (the default) or `brick` (staggered
  24 × 7.5 cm courses toned within `wall.contrast`, mortar joints), and a wall
  may set its own `pattern`. Every surface takes a `grain`: noise of that range
  per 0.5 cm cell, on every channel alike. With none of these keys an arena
  renders as before, so the phase-1 and phase-2 digests do not move.
- **Determinism.** `robocar_sim.texture` draws the patterns element-wise with
  no trigonometry; tones and grain come from an unsigned 32-bit hash of the
  cell a point falls in (MurmurHash3's finaliser), not from the generator, so
  a render still draws no random number and its bytes are the same on every
  machine. A floor pattern is anchored to the arena's origin, a wall's to its
  `from` end and the floor line, a cylinder's grain to the hit point.
- **The gates still read the scene, not the texture.** §3 kept the floor
  low-frequency so that motion would not read as change. Grain and joints are
  fine detail, but the fingerprint averages 5 × 5 thumbnail pixels per block:
  on the scenario arenas, at the four dwell poses, removing the grain moves
  the fingerprint by 0, and a 0.3 cm, 0.3° drift moves it by at most 4
  (the brick wall at 15 cm), against 7 for the grey checker at the same pose
  and thresholds of 6 and 8.
- **The viewer draws the same texels.** `trace_view.surface_textures()`
  samples the floor and each wall with the render's own functions at texel
  centres, one texel per grain cell, and the page maps them onto the floor and
  onto walls as tall as the plant's; obstacles take their colour. The page
  lights the texels itself, so its shading is not the render's.
- **A ceiling, optional.** `surfaces.ceiling: {luma | rgb, height_cm}`
  (default 235 at 250 cm) puts a level, unbounded plane over the arena, so a
  rising ray meets the room rather than the luma-40 background. Like the
  floor it is not shaded with distance; the viewer draws it as an unlit plane
  facing down, invisible from the orbit, chase and top views. The scenario
  arenas take a ceiling at 250 cm with walls to it, and `table-1m` one 165 cm
  over the table top; the gates' readings at the dwell poses are unchanged by
  it.
- **A ground, optional.** `surfaces.ground` is a level, unbounded plane
  `depth_cm` below the floor (default 0), drawn with the floor's keys; those
  it leaves out are the floor's, so `ground: {}` lets the floor run on past
  where the robot may drive, and a world-anchored pattern continues without a
  seam. Inside the polygon the floor is met first, so the floor sensors, the
  cliff reflex and the drivable area are unchanged. The viewer bakes the
  ground 2 m around the floor and draws its base colour beyond. The room
  arenas take `ground: {}`; `table-1m` a grey tiled floor 75 cm below the top.
  With the ceiling, no ray in the scenarios meets the background any more,
  and the gates' readings at the dwell poses move by at most 1.
- **The scenario arenas are furnished.** `walled-bay` has oak boards,
  plaster walls and a sage-green wall on the left; `wall-1m` a brick wall over
  grey tiles; `wall-behind-1m` a pale blue wall over walnut boards;
  `table-1m` a birch top. Colours and textures are plausible rooms, not
  measured ones, and every scenario passes unchanged.

## Consequences

- `twin_scene_luma()` stays, for scripted scenarios only.
- The plant port gains a second request type. A harness that does not know
  `render_request` would block the twin, so the twin and harness change in
  one PR, and a twin that gets a non-`render_response` line back fails the
  run, as it does for the plant today.
- The arena schema and `plant.yaml` grow; every existing arena stays valid,
  because the new keys are optional.
- Physics scenarios exercise the gates against a picture of the arena, which
  is still a picture of estimates: FOV, mount, surface lumas and shading are
  not the real room. A physics scenario's gate outcome is evidence about the
  firmware's logic, not about its thresholds on the robot.
- Phase 2 reuses the ray cast at QVGA (§7). A frame is a picture of the
  arena's estimates, so a recorded reply is evidence of how the model reads
  that picture, not the robot's camera.

## Alternatives considered

- **Extend `step` with head angles and a capture flag, and return `luma` on
  `reading` and `plant_response`** (the first round's consensus). The twin
  would have to know, while running an executor tick inside `advance_to(t)`,
  that the tick is the last one before a capture, and it misses a capture
  when `advance_to(t)` runs no tick (two captures within 33 ms, or one at
  `t = 0`). Every one of 1,800 step messages a minute would carry head angles,
  a flag and `luma: null`. All three models preferred the separate exchange
  once the scheduling was put to them.
- **A separate renderer process** (headless three.js like the viewer, or a
  software rasteriser). Another process and dependency, GPU or driver
  variance against the plant's determinism, and more than a 40×30 thumbnail
  needs. For phase 2's JPEGs too: the ray cast already renders the view at any
  size (§7).
- **Render in the C twin.** A second owner of the arena geometry, beside the
  plant's.
- **A flat luma per surface.** A single surface filling the frame gives a zero
  fingerprint after the mean is removed, so the gate sees no change between a
  wall and the floor (all three models, independently).
- **Model the camera's exposure latency now.** Changes nothing the gates
  compare, since they discard mid-slew frames; one model asked for it, two
  did not.

## How this was decided

PAL consensus, 2026-11-28.

| Question | gemini-4-argon (for) | deepseek-v4-pro (against) | kimi-k3 (neutral) | Decided |
|---|---|---|---|---|
| 1. Who renders | plant, agree | plant; integer-safe final path | plant; golden hashes | plant, §1 |
| 2. Protocol (round 1) | extend `step`, `luma: null` | extend `step`, `luma` absent | extend `step`, `luma: null` | — |
| 2. Protocol (round 2) | separate render | separate render | separate render | separate render, §2 |
| 3. Surfaces | flat fails; checker + distance | flat fails; shading | flat fails; low-frequency tiles | §3 |
| 4. Camera figures | agree; state Euler order | agree | agree; state axes | §4 |
| 5. When frames exist | capture ticks; no latency | capture ticks; model latency | capture ticks; zero latency, documented | §5 |
| Acceptance | fixed pose C | fixed pose C | fixed pose C + still control | §6 |

The brief's own acceptance test (a pan from floor to a wall) was rejected by
all three for the per-pose reason in §6.
