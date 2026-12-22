---
name: wifi-sta-setup
description: Apply or audit the canonical ESP-IDF WiFi STA configuration for a monorepo project
argument-hint: "audit|apply <project-path>"
user-invocable: true
allowed-tools: Read, Write, Edit, Grep, Glob
---

## Task

Bring an ESP-IDF project's WiFi STA setup into line with the monorepo canonical
pattern, or audit it without modifying anything.

Invocation:

- `audit <project-path>` — read-only drift report against canonical.
- `apply <project-path>` — migrate source + sdkconfig to canonical.

`<project-path>` is relative to repo root, typically
`packages/<domain>/<project-name>`.

The canonical source is the shared component
[`packages/components/wifi-sta`](../../../packages/components/wifi-sta/README.md).
It sets the country, power save, security threshold, PMF and scan method, logs
the disconnect reason, and reconnects with backoff. Its README has the
settings with their reasons and the code to call it. A project should not
carry its own copy of any of that.

robocar still does (`packages/robotics/robocar/main/wifi_manager.c`), with the
same settings and backoff. Do not migrate it as part of another task.

## Canonical `sdkconfig.defaults` WiFi block

```
CONFIG_ESP_WIFI_STATIC_RX_BUFFER_NUM=10
CONFIG_ESP_WIFI_DYNAMIC_RX_BUFFER_NUM=32
CONFIG_ESP_WIFI_TX_BUFFER_TYPE=1
CONFIG_ESP_WIFI_DYNAMIC_TX_BUFFER_NUM=32
CONFIG_ESP_WIFI_AMPDU_TX_ENABLED=y
CONFIG_ESP_WIFI_AMPDU_RX_ENABLED=y
CONFIG_ESP_WIFI_AMSDU_TX_ENABLED=y
CONFIG_ESP_WIFI_NVS_ENABLED=y
```

**Anti-pattern to remove:** `CONFIG_ESP_PHY_MAX_WIFI_TX_POWER=<N>` (below
default). Reducing TX power only loses link margin. It's sometimes justified
as a brownout mitigation, but on a board with `CONFIG_ESP_BROWNOUT_DET=n` the
brownout justification is moot — if brownout is disabled, you aren't going to
get a brownout-triggered reset regardless of TX power. Only keep this setting
if `CONFIG_ESP_BROWNOUT_DET=y` AND you've measured USB supply dips correlated
with TX bursts.

## Credentials contract

`credentials.h` must define:

```c
#define WIFI_SSID "..."
#define WIFI_PASSWORD "..."
```

This is the compile-time fallback. The canonical project, robocar, reads WiFi
from NVS first (written by Improv Serial, only after the network connects) and
builds release and OTA images with an empty `credentials.h` stub, so a released
board has no compiled-in network
(`packages/robotics/robocar/docs/firmware/wifi-and-ota.md`). An audit reports a
project that has Improv but still requires `credentials.h` to connect.

See sibling skill `credential-setup` for standardized credential handling
(`.example` template, gitignore, pre-commit protection).

## Disconnect reason → diagnosis

When connection still fails, wifi-sta's log line
`WiFi disconnected. Reason: <N> (<name>)` tells you what to fix:

| Reason | Likely cause |
|---|---|
| `WIFI_REASON_NO_AP_FOUND` | SSID wrong, out of range, 5 GHz-only AP (ESP32/S3 is 2.4 GHz), country code blocks channel (fixed by canonical `FI`/`1-13`) |
| `WIFI_REASON_AUTH_FAIL` | Password wrong, or `threshold.authmode` stricter than AP advertises (canonical `WPA_WPA2_PSK` accepts both) |
| `WIFI_REASON_ASSOC_FAIL` | AP rejected (MAC filter, client cap) |
| `WIFI_REASON_HANDSHAKE_TIMEOUT` / `WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT` | PMF mismatch, TX power too low, brownout during handshake |
| `WIFI_REASON_BEACON_TIMEOUT` | Link lost after connect (roaming, interference) |

A hidden SSID needs `WIFI_ALL_CHANNEL_SCAN`, which wifi-sta does not offer. Add
an option to the component rather than copying it.

## Audit process (`audit <project-path>`)

1. Read `CMakeLists.txt`, `main/CMakeLists.txt`, `main/main.c` and any
   `wifi_manager.c`.
2. Read `sdkconfig.defaults` and `main/credentials.h.example`.
3. Compare against the table; report drift with `file:line` references.
4. Do **not** modify any files.

| Check | Canonical |
|---|---|
| `wifi-sta` in `EXTRA_COMPONENT_DIRS` and `REQUIRES` | Yes |
| Own calls to `esp_wifi_init`, `esp_wifi_set_config`, `esp_wifi_connect`, or an own `WIFI_EVENT` handler | None |
| `components/wifi-sta` in the project's `extra_paths` (`.github/project-matrix.json`) | Yes |
| `CONFIG_ESP_PHY_MAX_WIFI_TX_POWER` | Not set (unless justified by brownout+measurement) |
| `CONFIG_ESP_WIFI_AMPDU_*` / `AMSDU_TX_ENABLED` | `y` (ESP-IDF default; materially improves STA throughput) |
| SoftAP-on-S3 exception | If the project runs `WIFI_MODE_AP` on ESP32-S3, keep AMPDU off — see espressif/esp-idf#13508 (clients can't see the AP with AMPDU on) |

## Apply process (`apply <project-path>`)

1. Add `wifi-sta` to `EXTRA_COMPONENT_DIRS` and to main's `REQUIRES`. Drop
   `esp_wifi`, `esp_netif` and `esp_event` from `REQUIRES` where nothing else
   in the project includes them.
2. Replace the project's own WiFi code with `wifi_link_init(hostname)`,
   `wifi_link_connect(ssid, password)` and, where the boot must wait,
   `wifi_link_wait_connected(timeout_ms)`. Delete a `wifi_manager` that holds
   nothing else. `nvs_flash_init()` stays in the project, before these.
3. A project that also uses ESP-NOW sets its channel between `wifi_link_init`
   and `wifi_link_connect`.
4. Add `components/wifi-sta` to the project's `extra_paths` in
   `.github/project-matrix.json`.
5. Update `sdkconfig.defaults`:
   - Add any missing entries from the canonical WiFi block.
   - Remove `CONFIG_ESP_PHY_MAX_WIFI_TX_POWER=N` unless brownout is enabled
     and the user confirms a measurement.
6. Delete the generated `sdkconfig` (ESP-IDF preserves existing values in
   `sdkconfig` and silently ignores new defaults — see
   `.claude/rules/esp-idf-sdkconfig.md`).
7. Report each file modified, and cross-reference:
   - `.claude/skills/sdkconfig-audit` — further sdkconfig drift review
   - `.claude/skills/credential-setup` — `credentials.h` contract
   - `.claude/rules/mdns-hostname.md` — every STA project should also
     advertise an mDNS hostname

## Output format

Bullet list of changes per file (use `file:line` form), with the delta
between before/after for each. End with a "Next steps" block:

```
- Build: just <project>::clean && just <project>::build
- Flash + monitor: just <project>::flash-monitor
- On failure: the log will now show `WiFi disconnected. Reason: <N> (<name>)` —
  cross-reference the diagnosis table in this skill.
```
