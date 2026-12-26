# ADR-048: Balancebot Gets a XIAO ESP32-S3 Companion on Its Own Board

**Status**: proposed (co-processor over MCU swap decided by Lauri, 2026-11-20, #1217)
**Date**: 2026-12-22
**Confidence**: 6/10 (pins, footprints and the drive timeout are read from the
repo. The supply under WiFi, audio and motor load is not measured, and the link
code has run on the host only)
**Extends**: [ADR-018](ADR-018-pico-sdk-balancebot.md) (the RP2350 keeps the
balance loop)
**Related**: [ADR-037](ADR-037-balancebot-untethered-run-log.md) (flash
layout), [ADR-027](ADR-027-kicad-carrier-generation.md) (carrier generation),
[ADR-014](ADR-014-thinkpack-espnow-mesh.md) (ESP-NOW), epic #1216, #960

---

## Context

The XIAO RP2350 has no radio, and every feature in epic #1216 except the
obstacle sensors needs WiFi, audio or spare pins. **Decided on 2026-11-20
(Lauri, #1217):** add an ESP32-S3 beside it. The RP2350 keeps the 500 Hz loop
and the PIO step pulses and accepts speed and turn commands. The S3 owns WiFi,
updates, audio, game sensors and games. This record picks the module, where it
sits, how it is powered and what the link carries.

What is already there:

| Fact | Consequence |
|---|---|
| Carrier rev3 has J6: 5V, GND, D2, D1, with 1 kΩ in series on both signals | The link needs no carrier change |
| The delivered boards (8d18cd8d layout) have no J6 | They need two wires soldered to the XIAO socket |
| J6's 5V shares the 1 A diode D1 with the RP2350; the carrier README budgets about 0.5 A for J6 | Not enough margin for WiFi peaks and an amplifier together |
| `drive.c` ramps speed and turn, and drops both to 0 when a command's own time runs out | The link-loss behaviour already exists on core 1 |
| No rev3 board has been ordered (`orders.toml`) | The carrier could still change, but nothing here requires it |

## Decision

### 1. Module: Seeed XIAO ESP32-S3

| | XIAO ESP32-S3 | Waveshare ESP32-S3-Zero | ESP32-S3 SuperMini |
|---|---|---|---|
| Flash / PSRAM | 8 MB / 8 MB | 4 MB / 2 MB | 4 MB / 2 MB on the documented variants |
| Header GPIOs | 11 | 15 | 15 |
| Antenna | external, on a U.FL lead | ceramic, on the board | on the board |
| Socket footprint and parts entry in the repo | yes | no | no |
| On hand | yes, many (Lauri, 2026-12-22) | yes | yes |

The XIAO is chosen for three reasons:

- **Flash.** Two update slots plus sound clips fit in 8 MB. With two 2.5 MB
  slots about 2.8 MB is left, around 6 minutes of 16 kHz IMA-ADPCM. On 4 MB, two
  1.5 MB slots leave under 1 MB, and the robocar's Gemini and TTS code would be
  hard to fit.
- **Antenna.** Its lead lets the antenna sit away from the motors and pack.
- **Reuse.** Same module family as the robocar, so its sdkconfig, I2S pins,
  footprint and web-flasher setup carry over.

Eleven pins are enough:

| Pins | Use |
|---|---|
| D6, D7 | Link to the RP2350 (UART0) |
| D8, D9, D10 | I2S to a MAX98357A: BCLK, LRCLK, DIN, as on the robocar |
| D4, D5 | I2C for game sensors (distance, thermal) |
| D0–D3 | Free: a microphone, a button. D2 is a strapping pin |

The link takes D6 on purpose. The ROM prints boot text on D6 at every reset. A
framed link with a checksum discards it, and an amplifier would play it. The
S3's own console is on USB.

The Sense version adds a camera, which #1216 rules out as far as possible. Its
PDM microphone could still suit the sound game (#1223), and it has the same
header, so it can go in the same socket later.

### 2. Mounting: a separate board on the upper deck

The S3, the amplifier and the sensor connectors go on their own small board,
fixed with M3 standoffs on the robot's upper deck. A three-wire cable joins it
to J6: GND, D2, D1.

- The balance board stays as designed and works with the companion unplugged.
- The sensors and speaker need the front, rear and top of the robot. The
  carrier sits at axle height, because the IMU is on it.
- The parts for the games are not chosen yet. A second board can be redone
  without re-routing the first.

Start on perfboard: S3 in a socket, MAX98357A breakout, link cable. Once the
speaker and distance sensors have been tried, generate a PCB for it with
`tools/kicad` under `packages/robotics/balancebot/companion/hardware/`.

The board adds mass above the axle. Re-measure `l_eff_m` and re-tune after
fitting it (the `balancebot-tuning` skill).

On a delivered carrier, solder the two signal wires to U1's D1 and D2 socket
pins with 1 kΩ in series in each, and take GND from the socket's GND pin.

### 3. Power: its own lead from the 5 V buck

The companion takes 5 V from the LM2596's output on its own two wires, not from
J6. J6 pin 1 stays out of the cable.

- WiFi transmit peaks are about 310 mA. The amplifier adds a few hundred mA with
  the 1 W 8 Ω speakers in stock (an estimate). Together they can pass J6's
  0.5 A budget and pull down the RP2350's supply.
- The amplifier takes the buck's 5 V directly. A B5819W feeds the S3's 5V pin.
  The amplifier gets its own bulk capacitor.
- The S3's 5V pin is its USB-C VBUS, as on the RP2350. So the companion needs the
  same USB / BAT jumper as the carrier (#1252), or USB may not enumerate with
  the pack connected (#1230).

**Before relying on it,** measure the buck's output with the motors holding,
WiFi sending and the speaker at full level together. Its rating on the fitted
module has not been checked. If the 5 V rail dips, give the companion its own
buck from the pack.

### 4. Link: hardware UARTs, 460800 baud, framed and checksummed

**The two hardware UARTs replace the PIO UART** named in the 2026-11-20
decision. That choice rested on D1 and D2 belonging to different UARTs. The
RP2350 can use both, one direction each: UART0 transmits on D2 (GPIO28) and
UART1 receives on D1 (GPIO27, function F11). They bring 32-byte FIFOs and
error flags and need no PIO program. The wires are the same, so a PIO UART on
PIO2 remains a firmware-only fallback.

- 460800 baud, 8N1. The 1 kΩ resistors are no obstacle at that speed on a short
  cable (about 0.1 µs with 100 pF, against a 2.2 µs bit).
- RX has a pull-up on both ends, so an unplugged cable reads idle. The RP2350's
  internal pull-up is usable; the A2 silicon fault affects pull-downs.
- Frames are COBS-encoded with a type, a sequence number and a CRC-16. A bad
  frame is dropped and counted.
- Messages are a small typed set, not console text. The console prints free
  text, which is awkward to parse and changes often.

| Message | Direction | Content |
|---|---|---|
| `HELLO` | both, at start and on request | protocol version, firmware version |
| `DRIVE` | S3 → RP2350, 20 Hz while moving | speed, turn, valid-for time (at most 300 ms) |
| `STOP` | S3 → RP2350 | speed and turn to 0, keep balancing |
| `DISARM` | S3 → RP2350 | motors off; the robot falls |
| `STATE` | RP2350 → S3, 50 Hz | state, fault cause, pitch, wheel steps left and right, pack voltage, drive in force |
| `EVENT` | RP2350 → S3 | armed, fell, low pack, update result |

**The S3 cannot arm the robot, change gains or write its flash while it runs.**
Arming stays with the upright-hold gesture and the USB console.

`STATE` needs two values the snapshot lacks: separate left and right step
counts. The heatmap (#1224) computes heading from their difference.

### 5. When something fails

| Failure | What happens |
|---|---|
| S3 crashes, reboots or the cable falls out | The last `DRIVE` runs out within 300 ms. Core 1 ramps to 0 and keeps balancing |
| Corrupted bytes | The CRC drops the frame; the next one is 50 ms later |
| Core 0 is busy | `DRIVE` is not renewed, so the robot stops |
| Protocol versions differ | The RP2350 accepts only `HELLO`, `STOP` and `DISARM`, and `stat` says so |
| RP2350 resets | Motors go off as today; the S3 sees `STATE` stop and ends its game |

Core 0 decodes frames and sends the existing `CMD_DRIVE`. Core 1 does not
change except for the step counters. A dead link therefore never cuts the
motors.

At the top drive speed (2000 steps/s) and the 1000 steps/s² ramp, stopping
takes 2000 steps, about 0.26 m on 65 mm wheels. Add up to 0.08 m before the
timeout. Obstacle sensing (#1221) must allow for that 0.34 m.

The USB console's `drive` and the link share one drive state, and the latest
command wins. `link off` on the console ignores the S3 for a tuning session.

**As built in step 2** (`src/link_session.c`, `src/link_uart.c`):

- `link off` ignores `DRIVE`, `STOP` and `DISARM` until `link on` or a reset.
  `HELLO` and `STATE` go on, so the S3 can still show the angle and the steps.
- The time core 0 was away comes off a `DRIVE`'s valid-for time, so one that
  waited in the receive buffer does not run longer than the S3 meant.
- `DRIVE` and `STOP` are dropped unless the robot is balancing, and `DISARM`
  while core 1 starts. Core 1's queue also carries the console's commands and
  the pack cutoff, and a repeated command must not fill it.
- The RP2350 asks for a `HELLO` after 1 s without a frame. An S3 that is not
  driving sends nothing else, and `stat` should tell a quiet one from a missing
  one.
- `STATE`'s steps are counted from the commanded rate, as the LQR's position
  is. Skipped steps and wheel slip do not show.
- `DISARM` also clears a FAULT and holds off the auto-arm gesture for 5 s, as
  the console's `disarm` does.

### 6. Radio and updates

- **WiFi and ESP-NOW (#960)** share the S3's radio and must share a channel.
  Teuvo and the companion are on the same channel when they are on the same
  access point. If the home has several, fall back to MQTT.
- **The S3** updates itself with `ota-github`.
- **The RP2350** is updated by the S3 over this link, into the other half of an
  A/B pair of flash partitions, only while disarmed. The RP2350's boot ROM
  can start a new image once and keep it only if that image confirms itself
  (`rom_explicit_buy` in the Pico SDK's `bootrom.h`). The space is there: 480 KB
  sit below the run log, and the image is about 131 KB. The partition
  table changes the flash layout, so the first install needs USB.
- SWD from the S3 is the fallback. The XIAO's debug pads are not on its header,
  so it would need extra wires to a socketed module.

The update path needs its own design before it is built, including how the
partition table coexists with the fixed run-log and parameter offsets.

## Consequences

- WiFi, audio and games arrive without touching the balance loop, and a fault
  in any of them ends with a robot standing still.
- Two firmwares and a protocol version have to be kept in step.
- One more board, cable and 5 V lead on a robot that falls over. The cable
  needs a latching connector or strain relief.
- No carrier change is needed, so the rev3 board work can go ahead unaffected.
- PRD-012 listed wireless and updates as non-goals for v1. Its v2 section came
  with step 2.

## Alternatives considered

- **Swap the RP2350 for an ESP32-S3:** rejected on 2026-11-20 (#1217). It
  rewrites the balance firmware and puts WiFi beside the control loop.
- **S3 socket on the carrier:** one board and no cable. It means re-placing a
  full 90 × 62 mm board before the companion's other parts are known, with
  the antenna and amplifier at axle height between the motors.
- **ESP32-C3 or C6 (#960's first idea):** enough for the radio. One core and no
  PSRAM on the C3 make it a poor fit for audio plus games.
- **XIAO ESP32-S3 Plus:** 16 MB and more pads, but the extra pads are on the
  underside, out of a socket's reach.
- **I2C or SPI link:** needs more pins than J6 has, or puts the S3 on the IMU's
  bus.

## Implementation order

Each step is one PR, tracked on #1216 until someone starts it.

- [x] 1. Link codec in pure C, shared by both firmwares, with host tests: frame
      loss, corruption, boot-text noise, version mismatch.
      `packages/robotics/balancebot/link/`; its header holds the byte layout.
- [x] 2. RP2350 side: UART on J6, `DRIVE`, `STOP` and `DISARM` into the
      existing queue, step counters, `STATE`, `link` in the console (#1218).
      Not on the robot yet. Bench: pull the cable while driving, and the robot
      stops and stays up.
- [ ] 3. `packages/robotics/balancebot/companion/`: ESP-IDF project with WiFi,
      `ota-github`, `log-udp` and the link. Perfboard build, 5 V load
      measurement.
- [ ] 4. RP2350 update over the link, after its own design.
- [ ] 5. Speaker, then distance sensing, then the companion PCB.

Bench lines for steps 2 and 3 go on #1293 with their PRs.

## Open questions

1. Can the LM2596 module carry both boards and the amplifier? §3's measurement
   answers it.
2. How much does the upper board change `l_eff_m`?

## Sources

- [ADR-018](ADR-018-pico-sdk-balancebot.md), `packages/robotics/balancebot/src/drive.h`, `config.h`, `pin_config.h`, and the [carrier README](../../packages/robotics/balancebot/hardware/carrier/README.md)
- Board pages: [XIAO ESP32-S3](../reference/boards/xiao-esp32s3.md), [ESP32-S3-Zero](../reference/boards/waveshare-esp32-s3-zero.md), [ESP32-S3 SuperMini](../reference/boards/esp32-s3-supermini.md), [XIAO RP2350](../reference/boards/xiao-rp2350.md)
- [Seeed wiki, XIAO ESP32-S3](https://wiki.seeedstudio.com/xiao_esp32s3_getting_started/): 5 V input needs a series diode; antenna supplied
- [Pico SDK `bootrom.h`](https://sourcevu.sysprogs.com/rp2040/picosdk/files/src/rp2_common/pico_bootrom/include/pico/bootrom.h): `rom_explicit_buy`, `rom_pick_ab_partition` (read 2026-12-22)
