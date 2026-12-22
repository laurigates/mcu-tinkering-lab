---
reviewed: 2026-12-22
paths:
  - 'packages/components/improv-wifi/**'
  - '**/wifi_manager.*'
  - '**/console_line.*'
wrong-claims:
  - patterns:
      - 'Improv\s+\w*\s*BLE'
      - '(?:WiFi|provisioning)\s+over\s+Bluetooth'
      - 'advertises\s+an?\s+\*?Improv'
    source: 'main/*.c'
    source-matches: 'improv_wifi_process_byte'
    why: >-
      The firmware feeds console bytes to improv_wifi_process_byte(), which is
      Improv Serial over USB. No BLE service is advertised, so a builder
      following this doc waits for a device that never appears.
---
# Improv Here Is the Serial Variant, Not BLE

Improv has two transports, and most descriptions of it online are of the BLE
one. `packages/components/improv-wifi` implements **Improv Serial**: the
browser sends the credentials over the USB port used for flashing. Nothing is
advertised or paired. A project that calls `improv_wifi_process_byte()` is
using it.

- Write "Improv Serial" in a doc, not "Improv", and never "over Bluetooth".
- RPC numbers differ between the two specs: serial `0x02` is *Request current
  state*, BLE `0x02` is *Identify*. Read the serial spec
  (<https://www.improv-wifi.com/serial/>) when changing the parser (#1056).

ADR-034 proposes adding the BLE transport beside it. When that lands, narrow
the claim above to the projects that still have only Serial.
