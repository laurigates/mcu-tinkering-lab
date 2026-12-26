# wifi-sta

The WiFi station setup the STA projects here share: driver init, joining a
network, and reconnecting after a drop. Credentials and the hostname are
passed in.

## Use

```cmake
# CMakeLists.txt of the project, before include(.../project.cmake)
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../../components/wifi-sta")
# main/CMakeLists.txt
REQUIRES nvs_flash wifi-sta
```

```c
#include "wifi_sta.h"

ESP_ERROR_CHECK(nvs_flash_init());
ESP_ERROR_CHECK(wifi_link_init("my-project"));   /* DHCP hostname */
wifi_link_connect(WIFI_SSID, WIFI_PASSWORD);     /* returns at once */
if (wifi_link_wait_connected(30000) != ESP_OK) {
    /* Not up yet. Retrying goes on in the background. */
}
```

Add `components/wifi-sta` to the project's `extra_paths` in
`.github/project-matrix.json`; `tools/check-component-extra-paths.py` fails
without it.

mDNS stays in the project
([`mdns-hostname.md`](../../../.claude/rules/mdns-hostname.md)). It is a
managed component, and robocar and the ThinkPack boxes compile every directory
under `packages/components`, so a dependency here would reach boxes that have
no use for it.

## Settings

| Setting | Value | Why |
|---|---|---|
| Country | `FI`, channels 1-13 | The default stops at 11 and hides APs on 12 and 13 |
| Power save | `WIFI_PS_NONE` | Steady latency |
| Weakest security accepted | `WIFI_AUTH_WPA_WPA2_PSK`; open when no password is given | Joins mixed-mode APs |
| PMF | capable, not required | APs that advertise it otherwise time out the 4-way handshake |
| Scan | `WIFI_FAST_SCAN` | Joins the first match. A hidden SSID needs another method, which this component does not offer |

SSIDs of 32 bytes and keys of 64 are passed whole; both fields go without a
terminating NUL at full length.

## Reconnecting

After a drop it retries five times, a second apart, then after 10 s, doubling
to at most 5 minutes, for as long as the board runs. Once the five are spent
`wifi_link_wait_connected()` returns `ESP_FAIL`. Getting an address resets the
count. Each drop logs its reason; the `wifi-sta-setup` skill maps reasons to
causes.

A task that must not wait polls `wifi_link_is_connected()` and
`wifi_link_failed()` instead. The second is true once the five are spent, or
when the join could not start.

## Choosing between networks

The component joins the one network it is given. A project that knows several
scans first and decides itself:

```c
wifi_link_scan_start();              /* leaves the network, stops reconnecting */
/* later, once wifi_link_scan_done() */
char ssid[WIFI_LINK_SSID_SIZE];
int8_t rssi;
while (wifi_link_scan_next(ssid, &rssi)) { /* one per access point */ }
wifi_link_connect(best_ssid, best_password);
```

A scan of all channels takes about 2 s. Nothing reconnects until the next
`wifi_link_connect()`, so a caller needs its own limit for a scan that never
finishes. robocar's `wifi_join.c` and `wifi_networks_core.c` are the example.

## Why `wifi_link_*`

ESP-IDF's closed WiFi library defines `wifi_sta_disconnect`,
`wifi_sta_connect_internal_process` and others. A function of ours with such a
name could replace the library's own at link time.

## With ESP-NOW

`wifi_link_init()` starts the radio and joins nothing. Set the ESP-NOW channel
between it and `wifi_link_connect()`: the driver refuses a channel change
while a join is in progress. After the join, the radio is on the access
point's channel.

## Consumers

- `packages/camera-vision/cam-webserver`, `gemini-vision`, `llm-telegram`
- `packages/games/nfc-scavenger-hunt`
- `packages/networking/it-troubleshooter`
- `packages/thinkpack/brainbox` (its `wifi_manager` adds stored credentials
  and Improv)
- `packages/robotics/robocar` (its `wifi_join` picks between several networks)

release-please has no package for
this directory, so a behaviour change needs a `fix` or `feat` commit under
each consumer's path to ship.

## Tests

`make -C packages/components/wifi-sta/test test`, or `just components::test`
for every suite. It runs `wifi_sta.c` against faked ESP-IDF calls, so it covers
the state handling and not the radio.
