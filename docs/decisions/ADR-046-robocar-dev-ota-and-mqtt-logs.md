# ADR-046: Dev OTA and Logs over MQTT for an Untethered Robocar

**Status**: accepted (layer 1; layer 2 deferred)
**Date**: 2026-12-22
**Confidence**: 7/10 (parsing, trial and message packing are host-tested, the
workstation tool ran against a real broker with a stand-in robot, and the
firmware builds; no image has been pushed to a board yet)
**Issue**: #956
**Extends**: [ADR-010](ADR-010-mqtt-logging-architecture.md) (MQTT logging)

---

## Context

Every flash and every log read of the robocar needs the USB cable, and opening
the port resets the board. The release OTA cannot help: it installs only a
strictly newer released version, so it refuses a dev build by design. The log
goes to USB and to UART0 on J15, both wires.

Issue #956 proposed two layers: dev OTA and logs over MQTT in the firmware, and
a companion ESP32-S3 that can flash the XIAO when its firmware cannot. Lauri
decided on 2026-11-20 to do layer 1 and defer layer 2 until a robot actually
bricks on the floor. Two questions were left to this ADR: whether a dev image
must reach MQTT before it is confirmed, and whether `ota dev` needs more than
full MQTT mode.

## Decision

### 1. `ota dev <url> <sha256>` installs any build

The command arrives like every other console line, over MQTT or serial. The OTA
task downloads the image over plain HTTP from the LAN, hashes it as it writes
the idle slot, and makes the slot bootable only when the SHA-256 matches. The
hash came through the authenticated MQTT session, so it vouches for the image
and the transport need not. There is no version check, announcement, postpone
window or parking: whoever pushes is standing by. The wheels are held still
from before the download until the reboot.

The release path is untouched. `CONFIG_ESP_HTTPS_OTA_ALLOW_HTTP` stays off, so
`esp_https_ota()` still takes HTTPS only; `ota_dev.c` uses `esp_http_client` and
`esp_ota_ops` directly.

### 2. A dev image is confirmed only once it has reached MQTT

A dev image boots on trial. It is confirmed after 60 s of uptime with MQTT
connected. If that has not happened after 5 minutes it reverts by itself, and a
crash or a reset before then reverts through the bootloader's rollback.

An image that runs but cannot reach the broker cannot be replaced over the air,
which is the failure this loop has to survive. The trial starts right after NVS
init rather than on link-up, because a build with broken WiFi never links up.

The cost: with the broker down for 5 minutes, a good build reverts too. Pushing
it needs the broker, so this is a rare and harmless loss.

### 3. `ota dev` is off until switched on over serial

`mqtt ota on` stores a flag in NVS; it is off by default and is needed once per
robot. `mqtt` is a serial-only command, so nobody can set the flag over MQTT.

Full MQTT mode alone was not enough. The broker login crosses the LAN in clear
text (`mqtt://`), and until now the worst it gave was driving the robot and
spending Gemini quota. Replacing the firmware exposes the WiFi password and the
Gemini key in NVS as well.

A build-time flag was rejected: a release build would not have it, so each
release that installs would end the untethered loop until the next USB flash.

### 4. A dev image switches the automatic release check off

A dev build carries the version of the last release, so the next release counts
as newer and would replace it 15 s after a boot. While a dev image runs, only
an explicit `ota check` (or the MQTT nudge) looks for a release. For the same
reason, a dev image that rolls back does not mark its version as rolled back,
which would block the real release of that number.

### 5. The log goes to `robocar/logs/console`

The UART mirror's log hook also queues each line in PSRAM, and a low-priority
task packs lines into messages of up to 960 bytes at QoS 0. The hook never
waits: a line that does not fit is dropped and counted, and the count is
published. Lines queue until MQTT connects, so the boot log arrives too.

Forwarding runs only with broker credentials. The log contains what was said to
and by the robot, which does not belong on an anonymous broker.

## Consequences

- `just robocar::ota-dev` builds, pushes and reports the outcome, and
  `just robocar::logs` follows the log.
- The first firmware with this in it has to arrive over USB or as a release.
- An unconfirmed image cannot be replaced: ESP-IDF refuses to overwrite its
  rollback target. A second push has to wait for the first one's minute.
- A robot left on a dev build stays on it until someone runs `ota check` with a
  newer release out, or pushes or flashes another build.
- A dev image that hangs without resetting before the trial task starts needs
  a power cycle. That is the gap layer 2 would close.
- Panic dumps still print only on USB. The next boot reports them to GlitchTip
  ([ADR-033](ADR-033-robocar-error-reporting.md)).

## Alternatives considered

- **`esp_https_ota()` with HTTP allowed**: the switch is global, so the release
  path would accept HTTP too, and it does not check a hash of the file.
- **Signed images (Secure Boot signing without the hardware part)**: protects
  against a stolen broker login as well, but every build and release would need
  the key. Worth revisiting for robots other people own (PRD-015).
- **Companion flasher (layer 2)**: deferred; see the decision on #956.
