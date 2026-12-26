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
`cliff_sensor.c` for the executor, and `voice_turn_core.c`, `voice_budget.c`,
`voice_history.c`, `ambient_listener_core.c`, `speech_trigger.c`,
`voice_preroll.c` and `voice_endpoint.c` for the voice path, and `gemini_gate.c`
for the attended window, built against the host shims in `../test/include` and
`src/shims` (see [`CMakeLists.txt`](CMakeLists.txt)).
Python never reimplements gate, reflex or voice logic: the harness supplies
the world and the model's replies and reads the trace.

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
| `src/twin_playback.c` | when the speaker is busy: the speech queue, the TTS task and the player as times on the virtual clock |
| `src/twin_gate.c`, `src/shims/` | what `gemini_gate.c` reads from ESP-IDF: the reset reason, NVS integers and `sdkconfig.h`, whose values are the Kconfig defaults (`harness/tests/test_sdkconfig_shim.py`) |
| `src/twin_signals.c` | deterministic synthetic camera luma (from the scene name) and microphone PCM (from the seed): room tone, broadband sound bursts, voice-band speech, and the robot's own cue, speaker and servos |
| `src/twin_sha256.c` | SHA-256 for the request key |
| `tests/smoke.sh` | ctest smoke test: no link, no request, a `no_link` stop |
| `tests/plant.sh` | ctest for the plant exchange: one request per tick, after that tick's `wheels` record; which range values are readings and which are failed reads, to the wheels and to the planner; and the error exits (wrong id, wrong record, closed stdin, a range that is not a number, a scripted reading with an external plant) |
| `tests/test_twin_playback.c` | ctest for the speaker's timing rules, the full queue among them, which no scenario can reach |
| `tests/drift_guard.py`, `tests/test_drift_guard.py` | The drift guard (issue #981), run by ctest and the `robocar-twin-drift-guard` pre-commit hook: a `main/` file the twin compiles (the sources in `CMakeLists.txt` and the `main/` headers they include, in the branches the twin's definitions select) includes no FreeRTOS header and nothing that resolves only in ESP-IDF, and reads no `CONFIG_` symbol the twin's `sdkconfig.h` lacks; and every `main/*_core.c` is built here or in `../test/CMakeLists.txt` |
| `harness/` | uv project: scenario loader, model ports, plant ports, runner, assertions, scorecard ([harness README](harness/README.md)) |
| `scenarios/*.yaml` | one file per user story, and converted captures |
| `models.yaml`, `rubrics/*.md` | the models a live run compares, the judge and the ceilings; what the judge scores by |
| `fixtures/<id>/` | a captured scenario's frames: the JPEG and its 40x30 luma thumbnail |
| `arenas/*.yaml` | the arenas the physics scenarios name; the schema is the plant's ([simulation README](../simulation/README.md)) |

## Protocol

One JSON object per line. The harness writes `config`, every world event in
time order, then `{"t":"run"}`.

| Direction | Records |
|---|---|
| harness → twin, before `run` | `config` (`seed`, `duration_ms`, `planner_period_ms`, optional `plan_budget_max_requests`, `plan_budget_max_tokens`, `head`, `cliff`, `attended_boot`, `plant`, `persona`, `sound_events`); world events `frame` (`scene`, `pose`, and for a captured picture `luma` and `jpeg`, both base64), `range`, `range_fail`, `floor`, `sound` (`peak_db`, `dur_ms`), `speech` (`peak_db`, `dur_ms`), `sound_event` (`class`, `score`, `dur_ms`), `alarm` (`pattern`, `band`, `peak_db`, `dur_ms`), `voice_turn` (optional `record_ms`), `console` (`line`), `link`, `flag` (`key`, `value`: `toy-greetings` only, driving the latch `feature_flags.c` uses), each with `at_ms` |
| twin → harness | `model_request` (`id`, `at_ms`, `kind`: `plan` or `voice_turn`, `descriptor`, `key`, and `body` for a voice turn and for a frame with a picture), after which the twin blocks for one `model_response` (`id`, `status`, `latency_ms`, `body`) |
| twin → harness, with `"plant":"external"` | `plant_request` (`id`, `at_ms`, `dt_ms`, `left`, `right`) after every executor tick, after which the twin blocks for one `plant_response` (`id`, `range_cm`, `floor`); and `render_request` (`id`, `at_ms`, `pan_deg`, `tilt_deg`) at every planner tick, answered by one `render_response` (`id`, `luma`, optional `jpeg`); see [The plant](#the-plant) |
| twin → harness, trace | `cycle`, `goal`, `force_stop`, `utterance`, `suppressed`, `announce`, `backoff`, `speak_not_offered`, `note_offered`, `note`, `note_not_offered`, `toy_greeting` (`verdict`, `toy`), `wheels`, `head`, `led`, `voice_request`, `voice_turn`, `vad`, `playback` ([The voice path](#the-voice-path)), `alarm`, `sound_window`, `sound_event`, `sound_state` ([Sound events](#sound-events)), and a final `done`. A planner `utterance` carries `speakers` (2 for a toy banter transcript); a planner `model_request`'s descriptor carries `toy`, the mode `greet_toy` was declared under |

World events whose `at_ms` falls inside a reply's latency window are applied
before the reply is handled, which is what lets a scenario put a voice turn in
the middle of a planner request (US-A4). A voice turn's own request is made
when its recording ends, and may fall inside a planner request's window: the
two exchanges are sequential on stdin. `cycle` records use the field names of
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
take their own `uint32` casts, so a run can cross the day-49 wrap. The
field-level details are in the [harness README](harness/README.md) and in
`src/twin_main.c`.

### Sound events

`alarm_detect_core.c` and `sound_event_core.c` (ADR-045 step 1) run on the
frames the listener reads. The firmware does not call them yet, so **nothing
here acts on them**: `sound_state` records what the rules ask for (hold the
wheels, withhold speech, offer no drive), and the executor, the planner and the
speech gates do not read it. The US-G scenarios check those requests. When the
firmware is wired (step 2) the glue moves with it and the scenarios gain the
wheels, the requests and the utterances.

The alarm detector hears real PCM: an `alarm` event is added to the microphone's
frames sample by sample. The classifier is not here. A `sound_event` says what
it would have scored, in every 0.96 s window the event overlaps.

| Record | Fields |
|---|---|
| `alarm` | `edge` (`started`, `ended`), `pattern` (`t3`, `t4`), `band` (`high`, `low`) |
| `sound_window` | `verdict` (`listening`, `blind`), for windows a `sound_event` overlaps |
| `sound_event` | `class`, `score`, `acts` (`none` in shadow) |
| `sound_state` | `wheels_held`, `speech_withheld`, `drive_withheld`, when one changes |

### The voice path

The microphone and the voice-turn task run as on the robot (issue #981):
`ambient_listener.c`'s loop around `ambient_listener_core`, and
`voice_turn.c`'s task around `voice_turn_core`, with `twin_main.c` owning only
the queue, the order of the steps and the microphone lock.

**Frames.** The listener reads 64 ms frames back to back
(`AMBIENT_FRAME_SAMPLES` at 16 kHz), each stamped at its end, so a sound that
starts on a tick is first heard one frame later. A frame's PCM is the room
tone, or the `sound` (white noise) or `speech` (four partials inside the
300-3400 Hz voice band) it overlaps at all, `peak_db` over the room. Each frame
goes through `ambient_listener_core_screen()` (playback, the start cue and a
head move mute it, the pre-roll ring is offered it), `_hear()` (`ambient_audio_note()`,
`speech_trigger_note()`) and `_vad()`, which asks for a hands-free turn after
`SPEECH_TRIGGER_SUSTAIN_MS_DEFAULT` of speech-shaped frames, outside the
listener's cooldowns. `speech` is what triggers it; `sound` at any level does
not (about 40% of white noise is in the band).

**A turn.** A `voice_turn` event, or the console line `listen [s]`, asks for a
push-to-talk turn with that window (`voice_turn_request()`); the listener asks
for a hands-free one (`voice_turn_request_vad()`). `voice_turn_core_enqueue()`
decides, and the request takes the depth-1 queue's slot, refused with
`queue_full` when a turn is already waiting. The task then runs
`voice_turn_core_task_begin()` and `_start()`; plays the start cue for
`BUZZER_BEEP_MS` + `VOICE_TURN_BEEP_SETTLE_MS` (320 ms); takes the microphone
at the next frame boundary, when the listener's read in progress ends; and
records. A `listen` window records exactly its window. A hands-free turn starts
with the pre-roll (up to `VOICE_PREROLL_MS`, the cue's frames as silence) and
records frames until `voice_endpoint` ends it, on 700 ms of silence after at
least 1 s, or at `VOICE_TURN_VAD_MAX_MS`; with too little speech after the cue
`voice_turn_core_drop_if_too_little()` drops it unsent (#949). Otherwise the
clip is normalised and framed as a WAV (`audio_clip.c`), and
`voice_turn_core_build_body()` builds the request body, which is charged
(`voice_turn_core_charge()`) and posted as a `model_request` of kind
`voice_turn`, keyed by the body's SHA-256. The reply lands after its latency
and goes through `voice_turn_core_reply()`: `__IGNORE__` is counted and not
spoken, anything else is posted through `speech_tags_sanitize()` as
`speech_queue_post()` does and spoken (`utterance`, source `voice_turn`),
then `voice_turn_core_spoken()`. `voice_turn_core_task_end()` closes the turn
and wakes the planner if it was answered. While the turn records, the
listener misses its frames.

**His own noise.** A frame carries what the robot adds to the room, on top of
everything else: the start cue (1 kHz for `BUZZER_BEEP_MS`), the speaker, and
the servos on each tick that moves the head. The levels are estimates
(`twin_signals.h` `TWIN_CUE_PEAK_DB`, `TWIN_SPEAKER_PEAK_DB`,
`TWIN_SERVO_PEAK_DB`). The listener should drop every such frame, so a
scenario in which it does not hears an event, or a voice.

**Playback.** Every line posted, the planner's or a voice turn's, goes to a
queue `SPEECH_QUEUE_DEPTH` (2) deep; a line that finds it full is dropped
(`suppressed`, reason `queue_full`, or a turn's outcome `post_failed`). One
TTS task takes the lines in turn, splits off a clip with
`sound_clips_split()`, and fetches the words unless there is no key, no link or
the attended window is shut, when only the clip plays. Playback starts when a
second of audio has banked or the fetch has ended, or follows straight on from
a line still playing. `audio_player_is_active()` is true from the start of the
fetch until 300 ms after the last sample, and that is what mutes the listener
and has a voice turn refused as `speaking`. A line's length and the speed of
its fetch are estimates (`twin_playback.h` `TWIN_TTS_*`: one measured TTS
request and an assumed 16 characters a second); a clip's length is its PCM
file's. A TTS request is not a `model_request`: no model answers it, and it
does not fail.

**The horn.** When a reflex stops a drive the executor asks for the horn, at
most every `SOUND_REFLEX_COOLDOWN_MS` (`sound_clips_reflex_due()`), and the
idle TTS task takes it within 50 ms. The trigger is `reflex_horn()` in
`reactive_controller.c`, which the device loop and the host tick share;
`twin_exec.c` supplies the `sound_clips_request()` it calls.

**Console lines** the twin acts on, through `console_cmd_lookup()` and the
same calls as `console_voice.c` and `console_planner.c`: `listen [1..8]`,
`listen clear`, `voice vad on|off`, `voice ration <n> <s>`, `voice turns <n>`,
`voice resume` and `plan resume`; and `gemini gate auto|on|off` and
`gemini window <minutes>`, which `main.c` matches itself. Every console line
first wakes the planner and counts as a sign of a person (`main.c`).

Four trace records:

```json
{"t":"voice_request","at_ms":20160,"vad":true,"window_ms":6000,"verdict":"ok"}
{"t":"vad","at_ms":20160,"verdict":"triggered","run_ms":192,"share_pct":90,"above_floor_db":20}
{"t":"voice_turn","at_ms":23708,"began_ms":20160,"vad":true,"start":"ok","outcome":"spoken","rec_start_ms":20480,"rec_end_ms":22208,"clip_ms":3228,"preroll_ms":1500,"end":"silence","speech_frames":16,"tripped":false,"woke":true}
{"t":"playback","at_ms":23708,"source":"line","tts":"ok","clip":"-","speech_ms":1875,"start_ms":25534,"end_ms":27409}
```

`voice_request` is every request for a turn with its verdict (`ok`,
`queue_full`, or `voice_turn_core_enqueue()`'s refusal: `no_link`,
`rationed`, `ceiling`, ...). `vad` is the listener acting on speech
(`triggered`, `rationed`, `failed`, `gate_closed`; cooldown and idle frames
are not traced). `voice_turn` is written when a turn ends: its start verdict,
its `outcome` (`spoken`, `ignored`, `dropped`, `unusable`, `http_error`, `gated`,
`refused`, `no_key`, `post_failed`, `record_failed`), the recording
(`rec_*_ms` and `end` are `-1` and `-` when nothing was recorded), whether
its charge reached the ceiling (`tripped`) and whether it woke the planner.
`gated` is a turn whose window lapsed while it recorded: charged, not sent.
`playback` is written when the TTS task takes a line or a reflex clip
(`source`: `line` or `reflex`), with what became of its words (`tts`: `ok`,
`no_words`, `no_key`, `no_link`, `gated`), its `clip` and when it is on the
speaker (`-1` when nothing plays).

### The activity LEDs

`activity_led_core.c` decides what the two LEDs show and `activity_trace.c`
only writes it, so the twin runs the same rule. It notes each capture, each
planner request and each voice turn's request, looks every 40 ms as the
indicator task does, and writes a record when a colour changes:

```json
{"t":"led","at_ms":30040,"camera":"white","network":"blue"}
```

`camera` is `off`, `white` or `red`; `network` is `off`, `blue`, `green`,
`yellow` or `red` ([activity-trace.md](../docs/firmware/activity-trace.md)).
A TTS request also lights the network LED on the robot and does not here.

### The attended window

Every request, the planner's, a voice turn's or TTS, asks `gemini_gate.c`,
which the twin compiles unmodified: in mode `auto` one may go out within 30
minutes of the last sign of a person, a console line or a boot a person
caused. The twin boots from a power-on, so a run starts with the window open;
`"attended_boot": false` boots from a panic, which leaves it closed. NVS starts
empty in every run. A `voice_turn` event is the call to
`voice_turn_request()` alone and no sign of a person. A planner request the
gate refuses ends in a `force_stop` with reason `gated`; the firmware takes the
same path there as with no link.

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
   `cliff_core.c` or `idle_gaze.c` for an executor one, `voice_turn_core.c`,
   `voice_budget.c`, `ambient_listener_core.c` or `speech_trigger.c` for a
   voice one), rebuild, and confirm the scenario goes red, then restore.

## Model replies and cassettes

A scenario binds `models.planner` to `inline` (replies written in the
scenario, including a shorthand for Gemini `functionCall` parts) or to
`replay:<dir>`, which reads `<dir>/<key>.json` (`{status, latency_ms, body}`)
and fails, naming the key and descriptor, when a cassette is missing. Reply
bodies are raw `generateContent` JSON parsed by the firmware's
`gemini_parse_response()`. `models.voice` binds the voice turn's requests the
same way (`voice_responses:` for inline, with a `reply:` text shorthand),
parsed by `gemini_parse_voice_reply()`. The scenarios all use `inline`; there
are no recorded cassettes yet. A live run writes them
([Live and judged runs](#live-and-judged-runs)).

A voice turn's request always carries the body the firmware sends:
`voice_turn_core_build_body()` around the recorded clip (the scenario's
`persona`, the conversation history, telemetry and body state), keyed by its
SHA-256. A changed prompt, persona, history or clip is a new key, and a
replayed scenario fails on the missing cassette.

Against the physics plant, each planner request carries the body the
firmware would send: `gemini_request.c` (ADR-030 §2) builds it around the
plant's JPEG, with the speech inputs from `planner_cycle_speak_inputs()`, the
rangefinder clause from the executor's telemetry and the scenario's
`persona` (default `fi-1950`, the firmware's default). Quests are not
modelled. The key is the body's SHA-256, so a changed prompt, tool, persona,
gate or frame is a new cassette. The trace
keeps the descriptor and `body_bytes`, not the body. A scripted frame with a
`jpeg` carries a body in the same way. One that is only a scene name has no
image, so its requests are keyed by the descriptor and cannot go to a model.

## Live and judged runs

These run by hand and never in CI, and they inform; they gate nothing
(ADR-030 §6). `matrix` runs every scenario that has a `live:` block against
each model in [`models.yaml`](models.yaml):

```sh
just robocar-twin::matrix --dry-run          # what it would send and cost; sends nothing
just robocar-twin::matrix                    # SENDS PAID REQUESTS
just robocar-twin::matrix --only opus --no-judge
just robocar-twin::matrix --offline          # from committed cassettes only
just robocar-twin::rate                      # rate the judged lines by hand
just robocar-twin::matrix-diff               # against baselines/matrix.json on origin/main
just robocar-twin::matrix-baseline           # make this run the baseline, then commit it
```

- **Keys.** The Gemini models read `GEMINI_API_KEY`. The Claude models and the
  judge use the Anthropic SDK's own credentials (`ant auth login`, or
  `ANTHROPIC_API_KEY`).
- **Ceilings.** `limits` in `models.yaml` bounds a run's requests and tokens,
  the judge's included. The guard reserves the most a request can use before it
  goes out, and one that could pass a ceiling is not sent: the run stops,
  writes a partial scorecard and exits 3. `--max-requests` and `--max-tokens`
  override the limits.
- **Cassettes.** Each reply is written to `cassettes/` under the model it came
  from, and a request that has one is not sent again. A changed prompt, frame
  or tool is a new key.
- **Adapters.** `gemini` sends the firmware's body as it is. `claude` translates
  it and translates the reply back to `functionCall` parts. The robot gives up
  on a request after 15 s, and so does a live run.
- **The scorecard** is `build/matrix/matrix.json`: per model the pass rate over
  `live.expect`, the judge's mean and spread, p50 and p95 latency, tokens and
  cost. A model whose price nobody has checked (`prices: null`) has an unknown
  cost.
- **The judge** scores each [rubric](rubrics/) from 1 to 5, three times, from the
  frames and lines alone, without the model's name. Its scores are marked
  uncalibrated until a person has rated 20 runs with `rate`, for the same
  judge and rubric version.

A live run covers the planner. A voice turn's clip in the twin is a synthetic
signal and not words, so live voice turns wait for speech fixtures.

## A bench capture as a scenario

```sh
just robocar::capture 600 bench.log --reset --send 20:snap   # record the robot
just robocar-twin::capture bench.log my-bench-run            # convert and run
```

`capture` reads the serial log and writes `scenarios/<id>.yaml`, with the world
the log shows, the model's replies as inline responses, and what the robot did
as expectations. It then runs it. A failure is a place where the twin and the
robot differ, or something the log does not hold, and either is worth a look.
The header of the file lists what was lost or stood in for:

- A frame is the robot's own picture only at a tick with a `snap` dump (the
  first three after boot, and one per `snap`). Other frames are named scenes,
  with a new name when `still:` passed its threshold.
- A goal's arguments are not logged, so a `drive`, `rotate` or `track` gets
  stand-in ones. Edit them if the scenario is about where he goes.
- A range is known only where the front reflex trips and clears.
- Notes, quests, toy greetings, cliff trips and Live goals are counted and not
  converted.

Before committing one, look at its frames: they are pictures of a real room.
Give it a `stories:` list, and a `live:` block if every frame has a picture.
`scenarios/bench-synthetic.yaml` is **not** a bench run. It converts a log
written by hand in the firmware's formats
(`harness/tests/captures/synthetic-bench.txt`), so that CI covers the
converter until a real capture is committed.

## Limitations

- **A named scene's request key is a proxy.** It is the SHA-256 of a
  canonical descriptor the twin builds (`gate`, `kind`, `pose`, `scene`,
  `speak_allowed`, `note`, `toy`; sorted keys, no whitespace), not of a request body, since a
  scene name has no image. With a picture, rendered or captured, the key is the
  body hash (ADR-041 §7).
- **The planner frame is a render of estimates.** The JPEG is the plant's
  ray cast of the arena at QVGA, in the arena's estimated colours, at an
  estimated IJG quality; a
  recorded reply is evidence of how the model reads that picture, not the
  robot's camera.
- **Speech is a synthetic signal.** A `speech` event is four steady partials
  in the voice band, not a voice: it exercises the trigger's band-share,
  level and duration rules and the endpointer's level rule, and the clip a
  voice request carries is that signal, not words.
- **When he speaks is an estimate.** A scenario asserts the start and end of a
  spoken line only within wide bounds. Clips are exact.
- **Not modelled:** the OLED, TTS requests that fail, manual leases, MQTT commands, the
  shared context ring (`context.c`), Gemini Live sessions, failed microphone reads, the `voice endpoint` and
  `voice trigger` knobs, and the camera frame in a voice request (the body
  carries none, as when `camera_capture()` fails).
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
  move the gates, not the room's. Sounds, speech and voice turns are
  scripted either way.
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
