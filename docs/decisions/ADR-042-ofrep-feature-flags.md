# ADR-042: Remote Feature Flags over OFREP from flagd, Cached in NVS

**Status**: accepted
**Date**: 2026-12-02
**Confidence**: 7/10 (the protocol, parser, cache order and schedule are
host-tested; the client has not yet run against flagd on the robot)
**Extends**: [ADR-032](ADR-032-robocar-live-conversation.md) (the first flag
switches Live mode at boot)

---

## Context

Behaviour that has to change between robots or between days (Live voice on
or off, later cadences and thresholds) is set by Kconfig, which takes a
rebuild and an OTA, or by a console command, which does not survive a reboot.
We want such switches defined in git and picked up by the robot without a
release, while a robot with no server, or out of WiFi, still boots into a
known state.

OpenFeature's Remote Evaluation Protocol (OFREP,
[open-feature/protocol](https://github.com/open-feature/protocol),
`service/openapi.yaml` v0.4.0) is a small HTTP API any flag system can serve;
flagd serves it on port 8016 and reads flags from a JSON file it watches.
There is no OpenFeature SDK for ESP-IDF C.

## Decision

1. **A thin, reusable C component**, `packages/components/ofrep-client`, not an
   SDK port. Bulk evaluation only (`POST /ofrep/v1/evaluate/flags` with a static
   context), which is the spec's client-side mode: evaluate everything, cache,
   read locally. No single-flag endpoint, no event streams (SSE), no object
   flags.
2. **Lookup order**: the server's latest evaluation, else the last good
   response stored in NVS, else the caller's default, which is the Kconfig
   value. The cache is used only when it came from the same URL and the same
   request body (an FNV-1a hash of both); the body includes the firmware
   version, so an OTA re-evaluates before trusting it.
3. **Polling with conditional requests**: at start, every poll interval
   (300 s on the robocar) and on each WiFi link-up. The ETag goes back as
   `If-None-Match`, so an unchanged set is a 304 with no body. A 429 waits its
   `Retry-After` (seconds, RFC 3339 or IMF-fixdate, clamped to an hour); other
   failures back off from 5 s, doubling, up to the poll interval; 400/401/403/404
   wait the full interval.
4. **The logic is in `ofrep_core.c`**, ESP-IDF-free over cJSON, with a host
   suite under ASan/UBSan (`just components::test`). `ofrep_client.c` adds only
   the task, HTTP, NVS and the mutex.
5. **Safety paths never read a flag.** The obstacle, cliff and ToF reflexes,
   motor output and the Gemini attended window take no flag. The budget fuses
   read one only to lower their ceiling (amended 2026-12-04: the flag's range
   is [1, Kconfig default], so a flag cannot raise or remove a fuse).
8. **Tunables are a typed table** (amended 2026-12-04). Each integer tunable
   is one row in `feature_flags.c`: key, Kconfig default, range, and the
   setter its console command already calls. A value outside the range reads
   as the default rather than being clamped, because the NVS cache keeps a bad
   value across reboots and a clamped typo still acts.
   `twin/harness/tests/test_flag_defaults.py` holds the row, the Kconfig
   symbol, the header default and the flagd variants in step. flagd lists the
   tunables with `defaultVariant: null`, so the robot keeps its own Kconfig
   value until a variant is chosen.
6. **Flags apply on change.** A consumer applies a flag at boot and whenever
   its value changes, so a console override lasts until the flag itself
   changes. The first consumer is `voice-live-at-boot`, defaulting to
   `CONFIG_ROBOCAR_VOICE_LIVE_AT_BOOT`.
7. **The server URL** is set from the serial console only (`flags url`) or
   Kconfig; it decides what the robot is told to do, so MQTT cannot reach it.

## Consequences

- One more task on the robocar: 4 kB of internal stack, plus two flag sets
  (~2.5 kB each) and a transient 4 kB body buffer, both from PSRAM. Plain
  HTTP only on the default stack; https needs 8192.
- A flag change reaches the robot within one poll interval, or at once on a
  link-up or `flags refresh`.
- The first boot after an OTA, with the server unreachable, runs on Kconfig
  defaults rather than the cached values.
- flagd runs somewhere on the LAN; with it down, robots keep their cached
  values indefinitely.

## Not done

- [ ] SSE change notifications (`eventStreams`), instead of polling
- [ ] `flags` over MQTT as a read-only line, once its handler is reviewed for the allow-list
- [x] A check that every tunable key exists in `flags/robocar.flagd.json` (`test_flag_defaults.py`)
