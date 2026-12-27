# Balancebot Wiring

Board: Seeed XIAO RP2350. Pin-map source of truth: `src/pin_config.h`.
The pin table and the power diagram marked `GENERATED` are emitted from
[`hardware.toml`](hardware.toml), the header and the board reference by
`just hardware::gen` (ADR-021), and CI fails when they are stale — change
those sources, not the generated blocks.

![Schematic](../../../docs/schematics/images/balancebot.png)

Schematic source: [`docs/schematics/circuits/balancebot.py`](../../../docs/schematics/circuits/balancebot.py). Re-render with `just schematics::render-one balancebot` after pin changes.

## Overview

```
            3S 18650 pack + BMS (9.0–12.6 V)
                     │
        ┌────────────┼───────────────┐
        │            │               │
   VMOT (left    VMOT (right    LM2596 5 V buck
   DRV8825)      DRV8825)           │
   + 100 µF      + 100 µF           └─→ XIAO 5V pin
                                        (NOT the battery pads — the
                                         onboard charger is ~370 mA
                                         and must not power motors)

   All grounds common: battery −, both DRV8825 GND, buck GND, XIAO GND.
```

### Power and signal topology

Solid edges are supply rails, labelled with the rail and the pin it lands on;
dotted edges are the XIAO's signal nets, each with its GPIO and header pad;
unlabelled edges are loads a part drives from its own terminals. Ground is not
drawn: every part shares it.

<!-- BEGIN GENERATED: power-diagram -->
<!-- Generated from hardware.toml, src/pin_config.h and the board reference by `just hardware::gen` — edit those, not this block. -->

```mermaid
graph TD
    pack["3S 18650 pack + BMS<br/>9.0–12.6 V"]
    buck["LM2596 5 V buck"]
    drv_left["Left DRV8825"]
    drv_right["Right DRV8825"]
    mcu["XIAO RP2350"]
    imu["GY-521 MPU6050<br/>I2C 0x68"]
    pullup["10 kΩ resistor<br/>nENABLE pull-up"]
    stepper_left["Left NEMA17"]
    stepper_right["Right NEMA17"]
    pack -->|"VBAT → IN+"| buck
    pack -->|"VBAT → VMOT"| drv_left
    pack -->|"VBAT → VMOT"| drv_right
    buck -->|"5V → 5V"| mcu
    mcu -->|"3V3 → VCC"| imu
    mcu -->|"3V3 → A"| pullup
    mcu -->|"3V3 → nSLEEP"| drv_left
    mcu -->|"3V3 → nRESET"| drv_left
    mcu -->|"3V3 → M0"| drv_left
    mcu -->|"3V3 → M1"| drv_left
    mcu -->|"3V3 → nSLEEP"| drv_right
    mcu -->|"3V3 → nRESET"| drv_right
    mcu -->|"3V3 → M0"| drv_right
    mcu -->|"3V3 → M1"| drv_right
    mcu -.->|"GPIO6 (D4) → SDA<br/>GPIO7 (D5) → SCL<br/>GPIO5 (D3) → INT"| imu
    mcu -.->|"GPIO2 (D8) → STEP<br/>GPIO4 (D9) → DIR<br/>GPIO1 (D7) → nENABLE"| drv_left
    mcu -.->|"GPIO3 (D10) → STEP<br/>GPIO0 (D6) → DIR<br/>GPIO1 (D7) → nENABLE"| drv_right
    mcu -.->|"GPIO1 (D7) → B"| pullup
    drv_left --> stepper_left
    drv_right --> stepper_right
```

<!-- END GENERATED -->

## XIAO RP2350 connections

<!-- BEGIN GENERATED: pin-table -->
<!-- Generated from hardware.toml, src/pin_config.h and the board reference by `just hardware::gen` — edit those, not this block. -->

| Pin | GPIO | Macro | Wired to | Notes |
|-----|------|-------|----------|-------|
| D0 | GPIO26 | `PIN_PACK_SENSE` | — | only the carrier PCB has the pack divider (R2/R3/C3); the hand-wired harness leaves D0 free |
| D1 | GPIO27 | `PIN_EXP_D1` | — | only the carrier PCB has the expansion header (J6); the hand-wired harness leaves D1 free |
| D2 | GPIO28 | `PIN_EXP_D2` | — | only the carrier PCB has the expansion header (J6); the hand-wired harness leaves D2 free |
| D3 | GPIO5 | `PIN_IMU_INT` | GY-521 MPU6050 INT | Data-ready, active high, push-pull; no internal pull (RP2350-E9) |
| D4 | GPIO6 | `PIN_IMU_SDA` | GY-521 MPU6050 SDA | I2C1 SDA |
| D5 | GPIO7 | `PIN_IMU_SCL` | GY-521 MPU6050 SCL | I2C1 SCL |
| D6 | GPIO0 | `PIN_DIR_RIGHT` | Right DRV8825 DIR |  |
| D7 | GPIO1 | `PIN_MOTOR_NENABLE` | Left DRV8825 nENABLE, Right DRV8825 nENABLE, 10 kΩ resistor B | Active low, shared by both drivers; the pull-up holds the drivers disabled while the XIAO boots, resets or sits in BOOTSEL |
| D8 | GPIO2 | `PIN_STEP_LEFT` | Left DRV8825 STEP | PIO0 SM0 |
| D9 | GPIO4 | `PIN_DIR_LEFT` | Left DRV8825 DIR |  |
| D10 | GPIO3 | `PIN_STEP_RIGHT` | Right DRV8825 STEP | PIO0 SM1 |

<!-- END GENERATED -->

The power pads are not in the table: **3V3** feeds the MPU6050 VCC, the
DRV8825 nSLEEP/nRESET/M0/M1 straps (see below) and the nENABLE pull-up; **5V**
takes the buck converter's output; **GND** is the common ground. D0
(GPIO26, `PIN_PACK_SENSE`) carries the carrier PCB's pack-voltage divider
(R2/R3/C3); the hand-wired harness leaves it free, and `stat` then says
`pack: absent`. Set `pack_r_kohm` to the board's R3 (27 delivered, 22 rev3). D1–D2 (GPIO27–28) are the link to the ESP32-S3 companion
([ADR-048](../../../docs/decisions/ADR-048-balancebot-esp32-s3-companion.md)):
D2 transmits, D1 receives, 460800 baud. The carrier PCB (rev3) brings them out
on its expansion header J6, each through a 1 kΩ resistor
([`hardware/carrier/README.md`](hardware/carrier/README.md#headers)). The
hand-wired harness leaves them free, and the firmware runs the same without a
companion. To connect one:

| J6 pin | Balance controller | Companion (XIAO ESP32-S3) |
|---|---|---|
| 2 | GND | GND |
| 3 | D2, transmits | D7 (RX) |
| 4 | D1, receives | D6 (TX) |

Leave J6 pin 1 (5V) out of the cable: the companion has its own 5 V lead from
the buck.

The GY-521 MPU6050 breakout has an onboard 3.3 V regulator, and it works
fed from 3V3. The regulator is not bypassed: VCC is its input, so the chip
runs from 3V3 minus the regulator's dropout, which is unmeasured (the
[GY-521 page](../../../docs/reference/boards/gy-521.md) carries the schematic
and the check). INT is push-pull at that rail, below 3.3 V, safe for the
RP2350.

## DRV8825 carriers (each)

| DRV8825 pin | Connect to |
|-------------|-----------|
| VMOT / GND MOT | battery + / − (100 µF electrolytic across, close to the pins) |
| B2 B1 A1 A2 | stepper coils (one coil pair per letter; swap one pair to reverse a motor in hardware — firmware also mirrors the right motor) |
| GND LOGIC | common ground |
| STEP / DIR | XIAO, per table above |
| nENABLE | shared GPIO1 line with 10 kΩ pull-up to 3V3 |
| nSLEEP + nRESET | tie both to 3V3 (or bridge nSLEEP–nFAULT on carriers with that route) |
| M0 M1 M2 | 1/8 microstep strap — M0=HIGH, M1=HIGH, M2=LOW |

**Why the nENABLE pull-up matters**: the DRV8825 EN input has an internal
pulldown, i.e. a floating nENABLE means *enabled*. During boot, reset and
BOOTSEL the XIAO's GPIOs are hi-Z — without the pull-up the motors would
be live while nothing is in control. Verify strapping against the TI
DRV8825 datasheet table when assembling.

**Do not substitute the RP2350's internal pulls for external resistors
anywhere in this harness**: on the A2 stepping the internal pull-downs
cannot hold an undriven pin low (silicon erratum RP2350-E9 — a floating
input latches at ~2.2 V). The firmware assumes the MPU6050 INT line is
actively driven (push-pull) and uses no internal pull on it.

### Current limit (Vref)

Set per driver before the first `arm`: the procedure, limits and traps are in
[`BRINGUP.md`](BRINGUP.md) § 3, after setting the buck and checking the
straps.

## MPU6050 mounting

- Rigidly mounted (no foam) at **axle height**, near the wheel axis.
  The IMU is on the carrier, so the carrier must not move either: the printed
  plate in [`hardware/mount/`](hardware/mount/README.md) bolts it to the deck.
- **X axis pointing forward**, Z up — the filter computes pitch as
  `atan2(accel_x, accel_z)` and integrates gyro Y.
- Fitted **component side down** (turned 180° about the axle, as the
  8d18cd8d carrier needs), X and Z both read inverted: run `mount down`
  then `save`. See the README's IMU mounting section.
- If the robot drives *into* the fall on first arm, flip `IMU_PITCH_SIGN`
  in `src/config.h` (or rotate the sensor 180°).

## Bring-up checklist

1. No motor power: flash, `just balancebot::stat` shows `imu: ok`;
   `just balancebot::cli "stream on"`, then `just balancebot::monitor`:
   tilt → angle tracks, level ≈ 0°.
2. `cal` with the robot still; verify no drift over a minute.
3. Motor power, wheels off the ground: `rate l 400`, `rate r 400` — both
   spin the same direction (as the robot would drive); reverse cleanly
   with `rate l -400`.
4. The signs: tilting toward FWD reads positive, and `rate -400` rolls
   toward FWD ([`BRINGUP.md`](BRINGUP.md) §4).
5. `disarm`, robot upright on the ground, `arm` (or hold upright 3 s) —
   tune per the README "Tuning loop". Not with the wheels in the air: the
   LQR runs away there by design (BRINGUP §4).
