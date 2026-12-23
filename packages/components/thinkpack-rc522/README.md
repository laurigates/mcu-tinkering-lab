# thinkpack-rc522

MFRC522 NFC reader driver (SPI) for ThinkPack firmware. Pure ESP-IDF
component: no project-specific includes, safe to consume from any
ThinkPack box.

## What it does

- Initialises the RC522 over SPI (bus + device + hardware reset).
- Polls for ISO14443A tags and reads either a 4-byte or 7-byte UID.
- Handles MIFARE cascaded-UID anticollision and the select handshake.

## Public API

```c
#include "thinkpack_rc522.h"

esp_err_t thinkpack_rc522_init(void);
bool      thinkpack_rc522_poll_tag(uint8_t *uid, uint8_t *uid_len);
```

UIDs are up to `RC522_MAX_UID_LEN` (7) bytes. Mapping a UID to a
behaviour is the caller's responsibility — see `thinkpack-nfc` for a
registry and NVS blob format.

## Consumers

- `packages/thinkpack/finderbox/` — NFC scan-to-chime firmware.
- `packages/games/nfc-scavenger-hunt/` — the scavenger-hunt game.

Ported from the driver nfc-scavenger-hunt used to carry in its
`main/rc522_driver.{c,h}`. That project now uses this component, so this
is the only copy.

## Pin mapping

Each consumer picks its board in `sdkconfig.defaults`. There is no default:
including `thinkpack_rc522.h` without a choice is a compile error.

| Board | `sdkconfig.defaults` line | SCK | MISO | MOSI | CS | RST |
|---|---|---|---|---|---|---|
| XIAO ESP32-S3 | `CONFIG_THINKPACK_RC522_BOARD_XIAO_ESP32S3=y` | 7 | 8 | 9 | 5 | 4 |
| ESP32-S3 SuperMini | `CONFIG_THINKPACK_RC522_BOARD_SUPERMINI=y` | 12 | 13 | 11 | 10 | 14 |

A project that has the component on its path but does not use it sets
nothing, and the driver is left out of its build. `test/` checks the pins each
consumer's `sdkconfig.defaults` gives (`just components::test`).

See the consuming firmware's `WIRING.md` for the full wiring and any
board-specific notes.
