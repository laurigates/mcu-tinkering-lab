# Feature flags (OFREP, flagd)

The robot reads remote feature flags from an [OFREP](https://github.com/open-feature/protocol)
server, normally [flagd](https://flagd.dev), through the shared
[`ofrep-client`](../../../../components/ofrep-client/README.md) component. The
flag definitions live in git (`flags/robocar.flagd.json`), so a flag changes
by commit, and flagd serves whatever the checkout holds. Design: [ADR-042](../../../../../docs/decisions/ADR-042-ofrep-feature-flags.md).

## What reads flags

| Flag | Type | Default (no server, no cache) | Effect |
|---|---|---|---|
| `voice-live-at-boot` | bool | `CONFIG_ROBOCAR_VOICE_LIVE_AT_BOOT` (y) | Hands-free turns open Gemini Live sessions ([voice.md](voice.md), ADR-032) |
| `self-report-speech` | bool | `CONFIG_ROBOCAR_SELF_REPORT_SPEECH` (n) | The status monitor speaks its self-introduction once the robot can speak, and a line when subsystem health changes. The status line is logged and published either way |
| `toy-greetings` | string `off` · `greet` · `banter` | `CONFIG_ROBOCAR_TOY_GREETINGS_*` (`banter`) | The planner may greet a toy it sees; `banter` adds the toy's imagined reply in a second voice ([planner.md](planner.md#toy-greetings), #1380) |
| `toy-voice` | string, a prebuilt voice | `CONFIG_ROBOCAR_TOY_VOICE` (`Puck`) | The toy's voice in banter; never the robot's own (then Leda, or Puck). An unknown name is ignored |
| `voice-fx` | bool | `CONFIG_ROBOCAR_VOICE_FX` (n) | Retro-robot resonance; console `voice fx on\|off` |

### Tunables

Integer flags, one row each in `k_int_flags` (`feature_flags.c`): key, Kconfig
default, range and the setter the console command calls. A value outside the
range reads as the default and logs a warning; it is not clamped, because the
NVS cache keeps a bad value across reboots and a clamped typo (a gap in ms
instead of s) still acts. The flagd file lists them with `defaultVariant:
null`, so the robot keeps its Kconfig value until you pick a variant (or add
targeting).

| Flag | Kconfig (`CONFIG_ROBOCAR_*`) | Default | Range | Console |
|---|---|---|---|---|
| `speech-min-gap-s` | `SPEECH_MIN_GAP_S` | 20 | 0..600 | `voice quiet` |
| `speech-max-per-window` | `SPEECH_MAX_PER_WINDOW` | 6 | 0..12 | `voice budget` |
| `speech-window-s` | `SPEECH_WINDOW_S` | 300 | 10..3600 | `voice budget` |
| `dialogue-repeat-pct` | `DIALOGUE_REPEAT_PCT` | 60 | 1..100 | `voice repeat` |
| `live-idle-s` | `LIVE_IDLE_S` | 7 | 2..120 | `voice live idle` |
| `live-max-s` | `LIVE_MAX_S` | 300 | 30..540 | `voice live cap` |
| `endpoint-silence-ms` | `ENDPOINT_SILENCE_MS` | 700 | 100..5000 | `voice endpoint` |
| `endpoint-margin-db` | `ENDPOINT_MARGIN_DB` | 6 | 0..40 | `voice endpoint` |
| `trigger-share-pct` | `TRIGGER_SHARE_PCT` | 65 | 0..100 | `voice trigger` |
| `trigger-margin-db` | `TRIGGER_MARGIN_DB` | 9 | 0..40 | `voice trigger` |
| `trigger-sustain-ms` | `TRIGGER_SUSTAIN_MS` | 150 | 0..2000 | `voice trigger` |
| `plan-wake-scene` | `PLAN_WAKE_SCENE` | 6 | 0..255 | `plan scene` |
| `plan-wake-range-cm` | `PLAN_WAKE_RANGE_CM` | 20 | 0..255 | `plan range` |
| `voice-scene-threshold` | `VOICE_SCENE_THRESHOLD` | 8 | 0..255 | `voice scene` |
| `voice-volume-pct` (in a quiet room) | `VOICE_VOLUME_PCT` | 30 | 0..100 | `voice volume` |
| `voice-volume-max-pct` (in a noisy one) | `VOICE_VOLUME_MAX_PCT` | 60 | 0..100 | `voice volume max` |
| `voice-fx-body` | `VOICE_FX_BODY` (0.1 ms) | 65 | 10..200 | `voice fx body` |
| `voice-fx-metal` | `VOICE_FX_METAL` (%) | 72 | 0..85 | `voice fx metal` |
| `voice-fx-drive` | `VOICE_FX_DRIVE` (%) | 150 | 10..400 | `voice fx drive` |
| `gaze-dwell-min-ms` | `GAZE_DWELL_MIN_MS` | 3000 | 500..60000 | — |
| `gaze-dwell-max-ms` | `GAZE_DWELL_MAX_MS` | 8000 | 500..60000 | — |
| `plan-max-requests` | `PLAN_MAX_REQUESTS` | 500 | 1..default | `plan requests` |
| `plan-max-tokens` | `PLAN_MAX_TOKENS` | 2000000 | 1..default | `plan tokens` |
| `voice-max-requests` | `VOICE_MAX_REQUESTS` | 200 | 1..default | `voice turns` |

The last three are fuses and **tighten-only**: a flag can lower the ceiling,
never raise it or set 0 (no ceiling). With a Kconfig default of 0 any ceiling
up to the row's maximum is accepted. Lowering a fuse below what has already
been spent trips it at the next request, as `plan requests` does.

The tunables are applied once their subsystems are up
(`feature_flags_apply_tunables()`, after `init_hierarchical_ai()`), with or
without a server, and then on every change. As for the other flags, a console
command overrides a value until the flag changes. `flags` lists each
tunable's last applied value and whether it came from the flag or the
default. `twin/harness/tests/test_flag_defaults.py` fails when a row, its
Kconfig symbol, the header default the host suites use, or a flagd variant
disagree.

### Model ids

Each Gemini request kind takes its model id from `model_select.h`: the
build's id (a Kconfig string) or the one a `model-*` flag names. A preview
model is retired on Google's schedule, and this moves the robot to its
successor without an OTA.

| Flag | Kconfig | Build's id | Falls back after |
|---|---|---|---|
| `model-planner` | `CONFIG_ROBOCAR_MODEL_PLANNER` | `gemini-robotics-er-2-preview` | 3 HTTP 404s in a row |
| `model-narrate` | `CONFIG_ROBOCAR_MODEL_NARRATE` | `gemini-flash-latest` | 3 HTTP 404s |
| `model-voice-turn` | `CONFIG_ROBOCAR_MODEL_VOICE_TURN` | `gemini-flash-latest` | 3 HTTP 404s |
| `model-tts` | `CONFIG_ROBOCAR_MODEL_TTS` | `gemini-3.8-flash-tts` | 3 HTTP 404s |
| `model-live` | `CONFIG_ROBOCAR_MODEL_LIVE` | `gemini-3.8-live` | 2 sessions closed after the setup was sent |

A flagged id that keeps answering "not found" falls back to the build's id
and stays there until the flag's value changes (`model_choice_core.c`), so a
typo in the flag file costs a few requests, not the planner or the voice.
Only a 404 counts; a 429, a 5xx or a network error does not, and a success
resets the run. The Live threshold is below live mode's own three-failure
switch to the old voice path, so the build's id gets a session first. An id
that is not a bare model id (lower case, digits, `.`, `-`, `_`; no `models/`
prefix) is ignored. `flags` prints each id in use and where it came from.

Pick a model that does what the request needs: the planner sends an image,
function calling with `mode=ANY` and `thinkingBudget=0`; the voice turn sends
inline audio; the TTS request uses the 3.8 angle-bracket delivery tags and
multi-speaker. To move to a successor, add a variant and select it:

```json
"model-planner": {
  "variants": { "er-2-preview": "gemini-robotics-er-2-preview", "er-3-preview": "gemini-robotics-er-3-preview" },
  "defaultVariant": "er-3-preview"
}
```

`voice-live-at-boot` is applied at boot, from the NVS cache or the default,
and again each time its value changes. `voice live on|off` overrides it until
the flag changes; a poll that returns the same value does not undo the
override (`feature_flag_latch_update()`, `test_feature_flags_core.c`).
`toy-greetings` works the same way through `feature_flag_int_latch_update()`,
with `toys off|greet|banter` as the override; an unknown variant reads as the
Kconfig default. `flags` prints the mode in effect and where it came from
(`default`, `cache`, `remote` or `console`), and it applies from the next
planner request.

`self-report-speech` is off by default because the introduction is spoken on
every boot, which gets in the way of flash-and-test iteration. Turning it on at
runtime speaks the introduction then.

## Where a value comes from

1. The server's latest bulk evaluation, polled every `CONFIG_ROBOCAR_FLAGS_POLL_S`
   (300 s) and on every WiFi link-up. Unchanged flags come back as `304`.
2. Else the last good response, kept in NVS (namespace `ofrep`), when it came
   from the same URL and the same evaluation context. The context includes the
   firmware version, so the first boot after an OTA starts from defaults until
   the server answers.
3. Else the Kconfig default the code passes.

A 429 waits out its `Retry-After`; other failures back off from 5 s, doubling,
up to the poll interval.

## Running flagd

```sh
docker run --rm -p 8016:8016 \
  -v "$PWD/packages/robotics/robocar/flags:/flags:ro" \
  ghcr.io/open-feature/flagd:v0.18.2 start --uri file:/flags/robocar.flagd.json
```

flagd watches the file, so a `git pull` on the host is a deploy. Check what the
robot will see:

```sh
curl -s -X POST http://localhost:8016/ofrep/v1/evaluate/flags \
  -H 'Content-Type: application/json' \
  -d '{"context":{"targetingKey":"robocar-a1b2c3","device":"robocar","version":"0.3.0"}}'
```

Point the robot at it once, from the serial console, then reboot:

```text
flags url http://flagd.lan:8016
```

Or bake it in with `CONFIG_ROBOCAR_FLAGS_URL`. `flags` prints the source
(`defaults`/`cache`/`server`), the last HTTP status, the ETag and every flag.

## Targeting one robot

The context carries `targetingKey` (`robocar-` and the last three bytes of
the STA MAC, printed by `flags`), `device` and `version`. To turn Live off on
one robot only:

```json
"targeting": {
  "if": [{ "in": [{ "var": "targetingKey" }, ["robocar-a1b2c3"]] }, "off", null]
}
```

## Don't

- Read a flag in a safety path. The obstacle, cliff and ToF reflexes, motor
  output, the low-pack cutoff and the Gemini attended window take no flag: a
  flag can be stale, missing or set by mistake, and the server is on the
  network. A budget fuse reads one only through a tighten-only row.
- Clamp a tunable. An out-of-range value reads as the default.
- Add a flag without a Kconfig default the code passes to the getter. The robot
  must behave sensibly with no server ever configured.
- Make `flags` reachable over MQTT. The URL decides what the robot is told to
  do, so it is serial-only like `mqtt` and `power`.
