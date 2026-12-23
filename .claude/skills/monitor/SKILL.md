---
name: monitor
description: Start serial monitor for MCU device
argument-hint: "[project-name] [port]"
allowed-tools: Bash(just:*), Bash(uvx:*)
---

# Serial Monitor

Start serial monitor for the specified project: $ARGUMENTS

## Available Projects
- `robocar` - Monitor the robocar firmware: `just robocar::monitor`
- `webserver` - Monitor ESP32-CAM webserver: `just webserver::monitor`
- `audio` - Monitor ESP32-CAM audio: `just i2s-audio::monitor`
- `telegram` - Monitor LLM Telegram bot: `just telegram::monitor`
- `xbox` - Monitor xbox-switch-bridge: `just xbox::monitor`

Ports are auto-detected. Override with: `PORT=/dev/... just <module>::monitor`

Note: Press Ctrl-C to exit the monitor.

## Robocar: record instead of watching a terminal

An agent cannot press Ctrl-C, so use these for the robocar rather than
`monitor` or a script of your own:

- **Serial, fixed time:** `just robocar::capture 30 boot.log --reset` records
  the raw console for 30 s from a reset and ends by itself. Repeatable
  `--send 20:voice` types a console line 20 s in.
- **MQTT, no cable and no reset:** `just robocar::watch` prints error events,
  status changes, and when the robot goes silent and resumes; the full stream
  goes to a file. Run it in the background, or under `timeout 60`.

Details: [`console-and-mqtt.md`](../../../packages/robotics/robocar/docs/firmware/console-and-mqtt.md#recording-a-bench-session).
