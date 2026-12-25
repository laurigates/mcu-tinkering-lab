# CLAUDE.md - robocar

Project-specific guidance for Claude Code. See repo-root `CLAUDE.md` for monorepo-wide conventions.

`head/`, `integrated/`, `bringup/`, `simulation/` and `twin/` are separate projects with their own README and justfile; this file is loaded for work in them too, and its rules describe the firmware in this directory, not those projects.

## What this project is

Single-board consolidation of the dual-ESP32 robocar onto a **XIAO ESP32-S3 Sense**. Replaces the separate `robocar-main` (Heltec) + `robocar-camera` (ESP32-CAM) boards — camera, AI, motors, peripherals, WiFi, MQTT, and OTA all run on one module.

## Architecture

Implements a hierarchical AI controller pattern: a **slow planner** (Core 1, every `PLANNER_LOOP_PERIOD_MS` — 15 s by default, bounded by the Gemini free-tier quota) that emits structured goals, and a **fast reactive executor** (Core 0, ~30 Hz) that drives the robot toward those goals. See [ADR-016](../../../docs/decisions/ADR-016-hierarchical-ai-controller.md) for the canonical design.

Core affinity is load-bearing — do not change without understanding the trade-offs:

- **Core 0** (motor-critical, timing-sensitive, ~30 Hz):
  - `reactive_controller` — reads `goal_state`, implements visual servo and heading hold, owns all motor PWM output and the pan/tilt head
  - `motor_task` — low-level PWM driver for motors and servos
  - `peripheral_task` — I2C devices (OLED, LEDs), buzzer
  - `command_task` — serial console command dispatch
  - `ultrasonic` driver — front and rear RCWL-1601 over I2C, polled by the
    executor; a reading completes every ~165 ms (`ULTRASONIC_CONVERSION_MS` plus
    a tick to read and a tick to re-trigger). The front one drives the reflex,
    which trips on a single reading below `STOP_THRESHOLD_CM` and releases once
    the reading and the running mean reach `STOP_RELEASE_CM` (3 cm above it,
    #1312), so the worst case from an obstacle appearing to the brake is
    `(2·ceil(ULTRASONIC_CONVERSION_MS / 33) + 1) · 33` ms = 297 ms
    (`REACTIVE_REFLEX_WORST_CASE_MS`, pinned by `test_reflex_latency.c`). That is
    still above the GPIO driver's ~100 ms until the conversion wait is measured
    on the bench and shortened (issue #791)

- **Core 1** (bursty, I/O-bound):
  - `planner_task` — captures frames on a schedule, calls Gemini Robotics-ER, writes `goal_state`
  - `camera_task` — OV3660 frame capture (DMA pinned to Core 1 via `CONFIG_CAMERA_CORE1=y`)
  - `mic_capture` — moves the mic DMA into a PSRAM ring at priority 6, above the TLS tasks that starved its readers (#1346)
  - `network_task` — WiFi, MQTT, credentials
  - OTA manager

Camera DMA is pinned to Core 1 so motor PWM jitter on Core 0 isn't degraded by frame captures.

Tasks communicate via FreeRTOS queues and the shared `goal_state` struct (mutex-protected).

## I2C topology

All I2C devices sit behind a **TCA9548A multiplexer** on GPIO5/6. Always select the channel through `i2c_bus.c` first: ch0 PCA9685 (motors, servos, LEDs), ch1 SSD1306 OLED, ch2 MCP23017 (optional; GPA7/GPB7 output-only; GPA0/GPA1 the front/rear floor sensors), ch3/ch4 RCWL-1601 front/rear (0x57), ch5/ch6 VL53L4CD cliff sensors front left/right (0x29, ADR-040; not read yet), ch7 reserved. Every peripheral is non-fatal, and the self-report names any that did not initialise. Details: [docs/firmware/i2c-and-motors.md](docs/firmware/i2c-and-motors.md).

## Subsystem docs

Each subsystem's design notes, measurements and the reasoning behind the rules below are in `docs/firmware/`. Read the matching doc before changing that subsystem.

| Doc | Covers |
|---|---|
| [i2c-and-motors.md](docs/firmware/i2c-and-motors.md) | Mux channel map, non-fatal peripherals and the `i2c_peripherals=` fact, PCA9685 channel layout, coast vs brake, bus clock and PWM phase, the managed I2C drivers and the `pca9685` version floor |
| [console-and-mqtt.md](docs/firmware/console-and-mqtt.md) | Serial console command table (including `mqtt auth` and `gemini auth`), MQTT remote commands and read-only mode, `servo exercise`, the boot wheel exercise |
| [error-reporting.md](docs/firmware/error-reporting.md) | GlitchTip error events on `robocar/events`: setup, the development loop, reset events and the RTC breadcrumb ring, core-dump crash events, planner notes, `report` |
| [head-aiming.md](docs/firmware/head-aiming.md) | How the executor satisfies `track` with the head, the wheels or both; head leases |
| [activity-trace.md](docs/firmware/activity-trace.md) | LED colour meanings, `trace` counters, the I2C bus counter |
| [planner.md](docs/firmware/planner.md) | Planner tools, dormancy ladder (`plan_activity`), spend fuse (`plan_budget`), planner notes to GlitchTip (`note_gate`), reading the planner log |
| [memory.md](docs/firmware/memory.md) | What people told Teuvo (ADR-047): the fact store, its caps and expiry, what a voice conversation sees and may store, the `memory` command |
| [camera-and-log.md](docs/firmware/camera-and-log.md) | Frame stats and `snap` dumps, the UART0 log mirror on J15 and the log over MQTT, why the sensor is an OV3660 |
| [voice.md](docs/firmware/voice.md) | TTS streaming and preroll, personas and dialogue pools, speech gates (scene, ambient audio, budget), voice FX, sound clips (`[horn]`, the `sound` tool, the reflex horn), push-to-talk and VAD voice turns, voice budget, memory peak |
| [cliff-sensors.md](docs/firmware/cliff-sensors.md) | Front and rear floor sensors on the MCP23017, the cliff reflex (brake, back off, refuse motion toward an edge), wiring, `cliff on\|off`, bench checks |
| [power.md](docs/firmware/power.md) | The carrier's soft latch (HOLD at boot), the pack divider, the low-pack cutoff and long-press shutdown, the `power monitor on|off` NVS setting, the pack voltage on the OLED, MQTT and GlitchTip |
| [feature-flags.md](docs/firmware/feature-flags.md) | Remote flags over OFREP from flagd (`ofrep-client`), the flag table, where a value comes from (server, NVS cache, Kconfig default), `flags`, running flagd |
| [wifi-and-ota.md](docs/firmware/wifi-and-ota.md) | Improv Serial provisioning over USB-Serial-JTAG, the network supervisor (nothing waits on WiFi), the known networks and which one is joined, where the Gemini key comes from, OTA manifest polling, the build-SHA install decision, dev OTA (`just robocar::ota-dev`) |

## Build & flash

Containerized ESP-IDF (the version the root `Dockerfile` pins) via `just robocar::*`. XIAO uses native USB-Serial-JTAG — `just` auto-detects VID `0x303a`. If flashing fails, hold BOOT and tap RESET to enter download mode.

```bash
just robocar::build
just robocar::flash-monitor
```

`flash` builds first and refuses unless the image embeds the expected build SHA; `flash <commit|branch|version tag>` writes that version instead, built in `tmp/flash/<sha>` or downloaded from the release (`tools/flash-source.py`). When a bench result looks wrong, read the boot banner's `build <sha>` before debugging the code.

Do not invoke `idf.py` directly on the host — there's no local ESP-IDF install. Use `just robocar::shell` for an interactive container.

## sdkconfig rules

See repo `.claude/rules/esp-idf-sdkconfig.md`. If you change `sdkconfig.defaults`, delete the generated `sdkconfig` and run `just robocar::clean` before rebuilding — ESP-IDF preserves existing `sdkconfig` values and silently ignores new defaults otherwise.

Key settings that matter:

- `CONFIG_SPIRAM_MODE_OCT=y` — XIAO ESP32-S3 Sense has **octal** PSRAM (not quad); wrong mode = boot loop
- `CONFIG_ESP_MAIN_TASK_STACK_SIZE=8192` — bumped from default 3584 for WiFi + BLE + camera init
- `CONFIG_ESP_BROWNOUT_DET=n` — disabled; motor inrush was tripping it. The chip still resets on a deep enough dip, and reports it: the boot banner reads `reset BROWNOUT` and the ROM prints `rst:0xf (BROWNOUT_RST)` on J15 (20 times on battery on 2026-11-07, each at a motor start; issue #991)
- `CONFIG_MBEDTLS_EXTERNAL_MEM_ALLOC=y` — mbedTLS buffers go to PSRAM. On the internal allocator the planner, TTS stream and voice turn each hold a TLS connection with a 16 kB RX buffer, and overlapping handshakes ran internal RAM down to 259 bytes and failed with `-0x7F00` / `-0x2880` / `-0x0010` (`*_ALLOC_FAILED`). It presented as a robot that does not hear: the voice turn recorded fine and never reached Gemini. `gemini_http.c` logs internal free/largest/min-ever and the DMA-capable free/largest on every failed request so a regression is visible at the failure point
- `CONFIG_MBEDTLS_HARDWARE_AES=n` — software AES for TLS. With the record buffers in PSRAM, hardware AES still took internal DMA-capable memory per record (descriptors, 1600-byte bounce buffers), the pool camera, I2S and WiFi DMA share; when it ran out mid-stream TTS failed with `esp-aes: Failed to allocate memory` (#1312). Software AES allocates nothing per record and costs about 82 instructions a byte (AES-256-GCM, `-Og`, counted in QEMU 2026-12), an estimated 8–10 % of core 1 at 200 kB/s
- `CONFIG_SPIRAM_TRY_ALLOCATE_WIFI_LWIP=y` — WiFi and lwIP buffers go to PSRAM. With them internal, overlapping planner, TTS, voice-turn and MQTT connections held internal RAM at a few hundred bytes (DMA-capable free 19 B) with software AES already in place: handshakes, DNS and MQTT writes failed, and MQTT dropped and reconnected about once a minute with no reset (2026-11-28)
- `CONFIG_SPIRAM_ALLOW_BSS_SEG_EXTERNAL_MEMORY=y` — static buffers marked `EXT_RAM_BSS_ATTR` live in PSRAM, and ESP-IDF's own linker fragments move the WiFi, lwIP and wpa_supplicant `.bss` there too. Together they cut internal DIRAM use from 162151 to 126151 bytes (`idf.py size`, 2026-12): about 22 kB of app buffers and 14 kB of library `.bss`. Mark a buffer only if it is never a DMA target (copies through `i2s_channel_read`/`write` are fine), never touched from an ISR, and holds no atomic, mutex or spinlock; the host shim `test/include/esp_attr.h` defines the attribute empty
- `CONFIG_ESP_WIFI_IRAM_OPT=n`, `CONFIG_ESP_WIFI_RX_IRAM_OPT=n`, `CONFIG_ESP_WIFI_SOFTAP_SUPPORT=n`, only the OV3660/OV2640 camera drivers, mDNS in PSRAM — internal RAM is the scarce pool: on the S3, IRAM code and `.data` come out of the same SRAM as the heap. Together they moved idle internal free from ~14 kB to ~30–35 kB, with the lowest point 8–9.5 kB instead of 16 B, and let the OTA task start at boot (2026-11-29). `self_report` logs `heap: internal free=… min=…` every 15 s; read it before adding a task, a buffer or an IRAM option
- `CONFIG_SPIRAM_ALLOW_STACK_EXTERNAL_MEMORY=y`, `CONFIG_FREERTOS_TASK_CREATE_ALLOW_EXT_MEM=y` — the planner, `gemini_tts`, `voice_turn` and `mic_capture` stacks live in PSRAM (`xTaskCreatePinnedToCoreWithCaps`, deleted with `vTaskDeleteWithCaps`). None of them may read or write flash or NVS, directly or through a lazy loader: a flash operation turns the cache, and with it PSRAM, off and asserts on a PSRAM stack. `app_main` loads the Gemini key before they start for this reason, and `init_hierarchical_ai()` refuses to create them if `credentials_gemini_key_loaded()` says it has not (#1346). `self_report` stays internal because `get_wifi_ssid()` reads NVS until WiFi credentials load
- `CONFIG_CAMERA_JPEG_MODE_FRAME_SIZE=65536` (with `_AUTO=n`, `_CUSTOM=y`) — the AUTO default computes `width*height/5`, a hard **15360-byte** ceiling at QVGA. Past it the driver aborts accumulation, queues the truncated frame, finds no EOI marker and retries until a 4 s timeout — surfacing as `Camera capture failed` and a forced STOP, not as a bad image. Any detailed or bright scene exceeds it at quality 15, and raising the AGC gain ceiling makes it worse because noise inflates JPEG size
- `CONFIG_ESP_COREDUMP_ENABLE_TO_FLASH=y` (ELF, SHA256) — a panic writes an ELF core dump to the 128 kB `coredump` partition, and the next boot sends its summary to GlitchTip (ADR-033). The partition table only changes on a USB or web-flasher flash, never over OTA. `CONFIG_ESP_TASK_WDT_PANIC` stays off: it would make a stuck task reboot the robot
- mDNS (`robocar.local`) needs **no** Kconfig switch — it comes from the `espressif/mdns` managed component. There is no `CONFIG_MDNS_ENABLED` symbol; a line setting one is reported as an unknown symbol and silently ignored

## Rules

One line per rule. Each group's doc has the full reasoning and the tests that hold it, under its `## Don't` heading.

**Motors, I2C, PCA9685** ([why](docs/firmware/i2c-and-motors.md#dont))

- Motor output goes through `reactive_controller.c` alone. Console and manual movement use `reactive_controller_manual()`, a lease applied after the obstacle and cliff reflexes.
- Every motor, servo and LED output goes through the PCA9685, reached by selecting its TCA9548A channel in `i2c_bus.c`.
- `set_motors()` skips identical idle re-writes and re-sends after `MOTOR_REFRESH_INTERVAL_MS`; keep both halves.
- `init_hardware()` returns `void` and logs each peripheral failure, so the boot always reaches the console (#500).
- Each peripheral keeps its `*_is_initialized()` accessor, and `self_report_collect()` reads it live.
- `motor_stop()` coasts (low/low) and `motor_brake()` brakes (high/high). Keep them separate; only the obstacle and cliff reflexes brake, from `apply_wheels()`.
- The rangefinders hold only motion toward what they see: the front reflex brakes forward motion, the rear reading brakes a reverse, turns in place run unless both are blocked (`apply_wheels()`, #1026).
- Call `pin_bus_clock()` after every driver's `init_desc()`, including for devices added later.
- Change the PCA9685 frequency through `servo_set_pwm_frequency()`, which re-sends both servo pulses.
- Full-on and full-off channels (the motor direction pins) keep phase 0 in `pca9685_phase.c`.
- Driver behaviour we add lives in our own sources, such as `pca9685_phase.c`; `managed_components/` is refetched as-is. Keep the `esp-idf-lib/pca9685` floor at `'^1.0.8'`.
- The motor channel `#define`s follow the TB6612FNG header order and describe soldered wires; keep that order.

**Cliff reflex** ([why](docs/firmware/cliff-sensors.md#dont))

- The cliff state starts as "no floor" and a failed read counts as no floor (fail closed); arming is not an edge.
- `apply_wheels()` is the one wheel arbiter; `goal_motion()` mirrors `execute_goal()`'s branches and changes with it.

**Console and MQTT** ([why](docs/firmware/console-and-mqtt.md#dont))

- `mqtt_command.c` classifies a line and calls `dispatch_movement()` or `execute_console_line()`, the functions the serial console uses. New behaviour goes into those.
- The MQTT read-only allow-list holds exact whole lines. Add a command only after reading its handler (`main.c` or a `console_*.c`, listed in `console_handlers.h`) end to end (#626).
- `mqtt` is serial-only: `command_task()` handles it, outside the console command table (`console_cmd_core.c`) that `execute_console_line()` and `mqtt_command.c` share.
- Every MQTT payload passes through `mqtt_command_extract_line()`, fragmentation check included.

**Error reporting** ([why](docs/firmware/error-reporting.md#dont))

- `event_report_breadcrumb()` runs inside the log hook: no logging calls, no waiting. `event_report_boot_capture()` runs before the first ESP_LOG line in `app_main` (ADR-033).
- The core dump is erased only after the broker acknowledges its crash event, on `event_report`'s task, never the MQTT one; `EVENT_REPORT_CRASH_COMMAND` stays 0 in commits.

**Planner** ([why](docs/firmware/planner.md#dont))

- The planner requests only on evidence, backing off 15 s → 300 s before going dormant. Keep the gate and the ladder (ADR-022).
- The dormancy gate reads `ambient_audio_event()`.
- `plan_activity` keeps its own scene references (the frame last planned on), separate from `scene_change`'s (last spoken about), with separate `scene:` and `still:` log fields.
- Both gates keep one reference per dwell pose and neither compare nor adopt a frame taken off one (ADR-029 §2).
- A response whose `usageMetadata` cannot be read is charged `PLAN_BUDGET_ASSUMED_TOKENS`.
- The planner and voice-turn budget fuses stay tripped until `plan resume`/`voice resume` or a reboot.
- Goals have two sources, both through `goal_state_write()`: `planner_task.c` and the Live body tools in `live_session.c` (ADR-043 step 3). A Live goal is look-only (`track`, max speed 0, inside the body-turn edge) or STOP, and holds the planner's goals off for `ATTENTION_LIVE_GOAL_HOLD_MS`; reflexes outrank both. A new source writes `goal_state` the same way.
- A second AI backend is a newly designed abstraction; the removed `claude_*`/`ollama_*` code stays removed.
- Per-cycle decision logic goes in `planner_cycle_core.c`, not `planner_task.c`, so the behaviour twin (`packages/robotics/robocar/twin`, ADR-030) runs it.
- The quest log's records, caps and file format live in `quest_log_core.c`; `quest_store.c` rewrites the file whole through `log.new` and a rename (ADR-039).
- Told facts live in `memory_core.c` and `memory_store.c`, and what a conversation sees and may change in `memory_voice_core.c` (ADR-047, [memory.md](docs/firmware/memory.md#dont)). Only the Live setup carries them: the planner and the old voice turn send a camera frame. Their text never reaches a log line: log ids, and log a console line through `console_cmd_log_text()`.
- `log_discovery` and `quest_done` are declared only when `quest_prompt_build()` offers them, and `quest_prompt_apply()` takes a reply only for the quest that is still active (ADR-039 §3).
- Every Gemini request asks `gemini_gate_check()` (attended window, `gemini_gate_core.c`): `gemini_http_post()` and the Live connect do; a new endpoint goes through one of them. A console line and an authenticated MQTT command call `gemini_gate_note_presence()` beside `plan_activity_wake()`.
- Planner tool declarations are rows of `k_tools` in `gemini_tools_core.c`, each with its gate; `build_tools()` maps the request's offers to the gate mask.
- Request bodies are built in `gemini_request.c` from inputs passed in; `gemini_backend.c` reads the clock, telemetry and persona, takes the speech gates from `planner_cycle_speak_inputs()`, and sends. The twin builds the same body from the same calls (ADR-030 §2, ADR-041 §7).
- The persona table lives in `voice_persona_table.c`, with no NVS or RTOS dependency, so the twin and the host tests build prompts from the shipped personas.
- The `note` tool is declared only when `note_gate` offers a trigger (`planner_cycle_note_offer()`); the gate's per-boot count stays spent until `plan resume` or a reboot (ADR-033).
- `greet_toy` is declared only when `toy-greetings` is not `off` and `speak` is offered; a greeting is screened by the toy cooldown ring and the person check, not the near-repeat check (`toy_greet_core.c`, #1380).

**Pan/tilt head** ([why](docs/firmware/head-aiming.md#dont))

- Only `reactive_controller.c` and the console lease path (`reactive_controller_head_hold()`, `reactive_controller_head_external()`) write the servos.
- `track` is the planner's only aiming primitive; the executor chooses head, wheels or both (ADR-025).
- Latch a track goal's bearing once per `goal_state_read_seq()` write.
- `planner_task` fills `goal_t.head_pan_deg`/`head_tilt_deg` at frame capture; keep both fields.
- With no fresh `track` goal or lease, the head runs the idle gaze (or re-centres with `idle gaze off`), moving only between `scene_pose_t` dwell poses (ADR-029).
- A frame gets a dwell pose only while the executor reports `head_settled`.

**Voice** ([why](docs/firmware/voice.md#dont))

- Speech travels through `speech_queue`, separate from `goal_t`.
- Hands-free voice turns are rationed by `voice_budget`, which counts requests (#623).
- Phrase-shaped flavour (openers, fillers) goes in the persona's `openers`/`shapes` pools; `text_brief` describes the register.
- `audio_player_set_volume_pct()` has one caller, `auto_volume.c`: the console holds, a flag sets the bounds, and the room moves the volume only between them.
- `voice_fx_core.c` is a full-bandwidth comb plus saturation, and the comb keeps its `(1-g)` input trim.
- `tts_style` names audible traits (enunciation, tempo, held geminates), not an era.
- To stop repetition, withhold the `speak` tool and re-check the reply against the recall ring.
- Scene fingerprints are relative to the frame mean, and mic level is measured against the adaptive floor.
- The PDM RX channel gets its own `i2s_new_channel()` call.
- When audio evidence opens `speak`, the prompt names that evidence.
- Audio clauses say only that the sound changed and its source is unknown (#618), built from `speech_sense_from_gate()` with each gate's `*_compared()` (#631).
- The audio gate compares the latched peak and receives only successful mic reads.
- Mic frames are judged by their capture stamp (`mic_stamp_t`), not by the state when they are read: the capture task's ring can be 8 s behind (#1346).
- A VAD turn reads on from the mic ring without flushing, and the listener offers frames to the pre-roll while it holds the mic lock (#616).
- The voice clip is WAV-wrapped and sent as `audio/wav`.
- Each audio stage is freed once the next exists, and the request is built from string references with a presized `cJSON_PrintBuffered`.
- Voice turns run on a flash model; Robotics-ER belongs to the planner.
- Voice-turn replies, `voice say` and the self-report bypass `dialogue_style_is_repetitive()`, and a voice turn leaves the scene reference where it is.
- A voice turn consumes the audio latch whether it answers or ignores, and a planner line is dropped if a voice turn ran or anything was spoken during its request.
- Gemini error bodies are logged at ERROR.
- Record only once `ambient_capture_allowed()` clears the amp and its `AMBIENT_PLAYBACK_HANGOVER_MS` tail; start-cue frames pass through `ambient_gate_accepts()`, and frames within `AMBIENT_SERVO_HANGOVER_MS_DEFAULT` of a head movement (`servo_last_move_ms()`, changed angles only) fail `ambient_head_quiet()`.
- The scene reference is the frame last spoken about at the same dwell pose. Only valid on-pose fingerprints update it, and `!s_current.valid` and the off-pose check come before the first-impression branch (#690).
- Check `PLANNER_TASK_STACK_SIZE` whenever `GEMINI_SYSTEM_PROMPT_MAX`, a persona brief or `DIALOGUE_RECALL_*` grows.
- The model places delivery tags, and the `speech_tags.h` allow-list filters every one.
- Sound tags (`[horn]`) leave the line in `sound_clips_split()` before TTS; the `sound` tool is declared only beside `speak`, and the reflex requests its horn with `sound_clips_request()`, never `speech_queue_post()`.
- TTS uses `:streamGenerateContent?alt=sse` at 24 kHz, decoded incrementally into the ring.
- Playback waits for `AUDIO_PREROLL_BYTES` or the end of the fetch, and PCM is batched (`TTS_PCM_BATCH_BYTES`) before `audio_player_write()`.
- `s_written_total` counts each successful `ring_send()`.
- A Live session (on at boot, `voice live on|off`) sends nothing upstream from the first reply audio until the playback hangover ends, always declares the `wait` tool, answers every call of a message, and runs on the voice-turn task (ADR-032).
- The attention state (`attention_core.c`, ADR-043) is reported by `voice_turn.c` and `planner_cycle_decide()` and read by `planner_cycle_speak_inputs()`: no planner `speak` or `greet_toy` while a session runs or within `ATTENTION_QUIET_AFTER_MS` of its end. Live replies do not spend `speech_budget`; an answered Live turn extends the attended window only through `gemini_gate_note_voice_presence()`, capped by `CONFIG_ROBOCAR_GEMINI_VOICE_PRESENCE_CAP_MIN`.
- The shared context ring (`context_core.c`, ADR-043 step 2) takes only what happened: an answered Live turn's transcript and answer, posted planner lines and toy greetings; a `wait` turn leaves nothing. The planner clause and the Live snapshot both render it with `context_ring_lines()`, and the follow-up evidence is offered once per session.
- Live body tools (`look`, `stop`, `describe_view`) are declared only with `CONFIG_ROBOCAR_LIVE_BODY_TOOLS`. `describe_view` goes through `gemini_backend_describe()`, which takes the planner's fuse, link, key and gate checks and charges `plan_budget`; the Live session stays audio-only.

**Camera and log mirror** ([why](docs/firmware/camera-and-log.md#dont))

- The camera keeps `fb_count` at 2 or more.
- Exposure and gain are left to the sensor's own loops (`set_exposure_ctrl(1)`, `set_gain_ctrl(1)`). The sensor is an OV3660, so `set_gainceiling()` takes a raw 10-bit ceiling.
- Branch on the logged PID before reading sensor registers, and A/B `set_aec2()` against measured luma before changing it.
- Re-verify motor PWM jitter whenever camera core pinning changes.
- `log_mirror.c`'s hook and drain task make no logging calls, and the hook drops and counts a line rather than waiting on the UART. `log_mqtt.c` follows the same rules and forwards only with broker credentials (ADR-046).
- The console stays on USB-Serial-JTAG.

**Feature flags** ([why](docs/firmware/feature-flags.md#dont))

- No safety path reads a flag (reflexes, motor output, the pack cutoff, the attended window), and every flag getter is passed a Kconfig default. A budget fuse takes a flag only through a tighten-only row of `k_int_flags`.
- A Gemini request takes its model id from `model_select_get()`/`model_select_url()` and reports its status with `model_select_note_http()`, so a flagged id falls back to the build's after repeated 404s.
- A new integer tunable is a row in `k_int_flags` (`feature_flags.c`), a Kconfig symbol and a flagd entry with `defaultVariant: null`; `test_flag_defaults.py` holds them in step.

**WiFi, OTA, repo hygiene** ([why](docs/firmware/wifi-and-ota.md#dont))

- Credentials live in NVS (Improv, `gemini auth`, `mqtt auth`, `mqtt broker`); `main/credentials.h` is the CMake stub or a local fallback, gitignored either way, and release-please owns `version.txt`.
- The release OTA installs only a strictly newer version; the build SHA only qualifies an equal version or refuses. Keep `-c safe.directory=*` in the `CMakeLists.txt` git lookup.
- `ota dev` (`ota_dev.c`, ADR-046) installs any build whose SHA-256 matches, only after the serial-only `mqtt ota on`; the image is confirmed only once MQTT is up and reverts by itself otherwise.
- Before a release install the robot announces, keeps a postpone window, parks (`ota_park.c`) and holds still (`reactive_controller_set_hold()`); a failed install releases the hold. Keep the manifest's `notes` under the old 2048-byte manifest buffer (`changelog-notes.py --max-bytes`).
- The OLED's views are formatted in `oled_view_core.c` (`oled view <name>`), host-tested at their widest values, since the panel clips a long row without a sign. The choice is never stored: a boot shows `status`, the view that says what is missing.
- The robot knows up to five WiFi networks (`wifi_networks_core.c`). Only the network supervisor task scans or joins, through `wifi_join.c`; nothing else calls `wifi_connect()` or `wifi_scan_start()`. The `wifi` command is serial-only.
- Set the Improv writer (`improv_console_write()`) before any `improv_wifi_send_*()` call; Improv replies go through the VFS console, without the usb_serial_jtag driver.
- Console lines are built by `console_line_feed()`, which keeps every byte `improv_wifi_process_byte()` claims out of the line: a credentials packet holds the Wi-Fi password, and lines are logged.
- Improv is armed and disarmed only by bumping `s_improv_session` (odd while armed), which `console_line_feed()` reads per byte, with the read time, to finish a packet in flight across an edge and to drop the rest of a packet's burst (#1087).
- The Improv announcement is `improv_wifi_announce()`, and a failed attempt ends with `improv_wifi_fail_provisioning()`.
- The MQTT client is created at boot before the network supervisor and connected only on link-up, so OTA's subscription on the first link-up finds it (ADR-028 §2, #1054).
