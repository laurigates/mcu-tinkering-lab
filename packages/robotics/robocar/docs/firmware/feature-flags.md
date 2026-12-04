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
| `toy-greetings` | string `off` · `greet` · `banter` | `CONFIG_ROBOCAR_TOY_GREETINGS_*` (`off`) | The planner may greet a toy it sees; `banter` adds the toy's imagined reply in a second voice ([planner.md](planner.md#toy-greetings), #1380) |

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
  output, the budget fuses and the Gemini attended window take no flag: a flag
  can be stale, missing or set by mistake, and the server is on the network.
- Add a flag without a Kconfig default the code passes to the getter. The robot
  must behave sensibly with no server ever configured.
- Make `flags` reachable over MQTT. The URL decides what the robot is told to
  do, so it is serial-only like `mqtt` and `power`.
