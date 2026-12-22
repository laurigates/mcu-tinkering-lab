# ADR-040: Robocar Cliff Detection with Two Downward VL53L4CD Time-of-Flight Sensors on Mux Channels 5 and 6

**Status**: accepted
**Date**: 2026-11-28
**Confidence**: 6/10 (the sensor's range, field of view and interface fit the
job on paper; no VL53L4CD has been bought, and none has been benched on the
robot's floors, on black or glossy tables, or on glass)
**Issue**: [#1010](https://github.com/laurigates/mcu-tinkering-lab/issues/1010)
**Extends**: [ADR-016](ADR-016-hierarchical-ai-controller.md) (the reactive
executor that runs the reflex)

---

## Context

Nothing on robocar looks at the floor in a way that can be trusted near a
table edge. Both RCWL-1601 rangefinders aim horizontally (front on TCA9548A
channel 3, rear on channel 4). There is no IMU and no odometry, and the
planner runs every 15 s or more, far too slowly to stop the robot.

The cliff reflex itself exists. `cliff_core.c` debounces two floor readings,
brakes, backs away from the edge, and refuses motion toward an edge that has
no floor, failing closed on a bad read
([`cliff-sensors.md`](../../packages/robotics/robocar/docs/firmware/cliff-sensors.md)).
Its sensors today are an interim fit: two TCRT5000-style reflective sensors
salvaged from soap dispensers, on MCP23017 GPA0/GPA1. They read a binary
floor/no-floor, work only a few millimetres above the surface, are sensitive
to daylight and surface colour, and sit at the front and rear centre line.

Constraints that shaped the choice:

- **The I2C bus runs at 100 kHz**, not 400, because the RCWL-1601s NACK at
  400 kHz (`pin_config.h`, `sensor--rcwl-1601.md`). Anything on the bus shares
  that clock and the executor's ~33 ms tick.
- **Mux channels 5–7 are free** and were reserved for sensors (`pin_config.h`).
  Every XIAO pad is already in use.
- **The carrier r1 was ordered on 2026-10-23** and r2 is already required by
  later changes (`hardware/carrier/orders.toml`, #1336), so connectors added
  now cost no extra board revision.
- **Every peripheral is non-fatal** and reports through `self_report`
  (`init_hardware()` returns `void`, #500).

## Decision

### Sensor: ST VL53L4CD on the Adafruit 5396 breakout

Two VL53L4CD time-of-flight sensors, aimed nearly straight down, replace the
salvaged reflective pair as the cliff reflex's inputs. From
[`sensor--vl53l4cd.md`](../reference/datasheets/sensor--vl53l4cd.md)
(DS13812 Rev 3):

- No blind zone: detection from 0 mm, linear from 1 mm (§5.2), so the mounting
  height is free within the first 200 mm.
- A narrow cone: 22° detection volume at 100 mm (Table 16), a spot of roughly
  4 cm under a sensor mounted 10 cm up.
- Up to 100 Hz ranging, with a 10–200 ms timing budget (ULD `SetRangeTiming`).
- A distance, not a reflectance threshold: "regardless of the target color and
  reflectance" (Description), within the ranges of Table 14.
- ST's Ultra Lite Driver (STSW-IMG026) is small and its platform layer is
  three I2C and wait functions, which fit `i2c_bus.c`'s channel selection.

The breakout ([`adafruit-vl53l4cd.md`](../reference/boards/adafruit-vl53l4cd.md))
takes 3–5 V, regulates 2.8 V for the sensor (LP5907-2.8) and level-shifts I2C
with BSS138s, so the sensor's 3.6 V absolute maximum (Table 9) is never
exposed to the bus.

### Wiring: one sensor per mux channel, 5 and 6

Both sensors answer only at 0x29. Each sits alone on its own TCA9548A channel:

| Sensor | Mux channel | `pin_config.h` macro | Carrier connector |
|---|---|---|---|
| Front left | 5 | `I2C_BUS_CHANNEL_TOF_LEFT` | J22 |
| Front right | 6 | `I2C_BUS_CHANNEL_TOF_RIGHT` | J23 |

The carrier gains two 4-pin JST-XH connectors in the style of J7/J8 (the
rangefinder leads), from carrier revision r2:

- **Pin order is GND, VIN, SCL, SDA**, as the OLED lead's
  (`ssd1306-091-cable.toml`), so swapping the two leads cannot reverse a supply
  (changed 2026-12-22, #1315).
  The breakout's header is VIN, GND, SCL, SDA (Adafruit's board file,
  `JP2.1`–`JP2.4`), so wires 1 and 2 of the lead cross at the breakout end; a
  straight lead reverses the sensor's supply
  (`docs/reference/parts/vl53l4cd-i2c-cable.toml`). Before that change the
  connectors followed the breakout's header.
- **VIN is the carrier's 3V3**, from the main board's LDO, not 5V. The
  breakout's host-side 10 kΩ pull-ups go to VIN, so a 5V VIN would pull mux
  channels 5 and 6 above the 3.3 V the carrier's own pull-ups and the TCA9548A
  channel use. The sensor's 24 mA average and 40 mA peak each (Table 12) add
  less than 0.1 A to the LDO.
- **Each channel gets the carrier's 2.2 kΩ pull-ups to 3V3**, like channels
  0–4 (#750, #810). With the breakout's own 10 kΩ in parallel the line is
  about 1.8 kΩ, 1.8 mA at 0.4 V, inside Fast-mode's 3 mA.
- **XSHUT and GPIO1 are not wired.** The sensors are separated by the mux, so
  no address sequencing needs XSHUT, and no XIAO pad is free for an interrupt.
  The breakout holds XSHUT high (sensor enabled) and the firmware polls the
  ULD's data-ready flag. GPIO1 is left unconnected, which ST allows (§1.4).

### Mounting

At the front corners, ahead of the wheels, nearly straight down. Corners
rather than the centre line, because a turn in place swings a wheel over an
edge a centre sensor never sees. The rear stays on the reflective sensor (or
a third ToF on channel 7) until the robot is seen reversing on tables; the
rear rangefinder looks only for walls.

### Reflex

The decision logic stays in `cliff_core.c`, host-tested, with the executor's
existing brake, back-off and refusal behaviour. The ToF front end adds:

- A learned floor distance per sensor.
- Cliff when a **valid reading is much longer than the floor**, or when the
  status is not valid (no target, signal too weak, sigma too high). The
  datasheet shows a floor a metre down can still return a valid status 0, so
  status alone is not enough; a long distance alone is not either, because
  a missing return reads as no target. Both count, and a failed I2C read stays
  "no floor" (fail closed).

The firmware is the rest of #1010 and lands with it; this ADR and the
connectors come first so r2 can carry them.

## Consequences

**Positive**

- A distance per corner instead of a binary floor read, usable at any
  mounting height up to about 200 mm, and largely independent of floor colour
  and daylight.
- The corners cover a turn in place, which the centre-line sensors miss.
- No XIAO pad is used; the sensors ride on two free mux channels.
- The connectors cost nothing extra: r2 is already a new board.

**Negative**

- **Two more transactions per tick on a 100 kHz bus.** Reading a result is a
  few bytes per sensor plus a mux select. Check the extra time against the
  executor's ~33 ms tick before enabling both (#1010's bus item).
- **Unbenched on the surfaces that matter.** The datasheet characterises only
  17 % grey and 88 % white (Table 14). Black, glossy and glass tables are
  open; light through a glass table can read the floor below.
- **A board page with every check open.** The breakout's pin order is read
  from Adafruit's board file, not a fitted board, and the LP5907's dropout at
  3.3 V in is not looked up (`adafruit-vl53l4cd.md`, "Check on the physical
  board"). The connectors are on r2 before those checks are ticked; #1010 asked
  for parts in `hardware.toml` only after them. The lead's pin order is the one
  thing a fitted board can disprove; a wrong order is a re-crimped lead, not a
  new board.
- **Offset calibration.** ST requires offset calibration in every application
  (§2.3), and crosstalk calibration if a cover window is fitted.
- **Speed and braking distance are unmeasured**, so the look-ahead the
  mounting gives cannot yet be checked against reflex latency plus braking.

## Alternatives Considered

- **Keep the salvaged reflective sensors** (TCRT5000-style): kept as the
  interim fit, rejected as the end state. They need a millimetre-scale gap to
  the floor, read reflectance rather than distance, and sit on the centre
  line.
- **VL53L8CX multizone (4×4 / 8×8)**, one sensor seeing across the robot's
  width ([`sensor--vl53l8cx.md`](../reference/datasheets/sensor--vl53l8cx.md)):
  rejected. The host uploads its ~86 kB firmware at every power-up (UM3109
  §4.7); at 100 kHz the comparable VL53L5CX upload takes about 9.4 s, on the
  bus the motors and servos share. The ULD and its image are version-coupled
  and the API uses over 90 KB of program memory. It also draws 43–50 mA when
  ranging.
- **VL53L9** ([`sensor--vl53l9.md`](../reference/datasheets/sensor--vl53l9.md)):
  rejected. Its frame output is MIPI CSI-2 or I3C, neither of which the
  ESP32-S3 has, and its I/O is 1.2 or 1.8 V with a 1.98 V absolute maximum,
  so it needs level shifting on every line.
- **Both VL53L4CDs on one channel**, with XSHUT sequencing and an address
  change at boot: rejected. It needs two XIAO pads for XSHUT, which robocar
  does not have, and a sensor that browns out returns to 0x29 and collides.
- **One VL53L4CD at the centre**: rejected for the turn-in-place reason above.
- **Wiring GPIO1 for an interrupt**: deferred. No XIAO pad is free; an
  MCP23017 input could take it later, but the executor polls every tick anyway.

## Related

- [ADR-016](ADR-016-hierarchical-ai-controller.md): the planner/executor split;
  the reflex is the executor's
- [ADR-021](ADR-021-hardware-source-of-truth.md) and
  [ADR-027](ADR-027-kicad-carrier-generation.md): the `hardware.toml` join and
  the generated carrier the connectors are added to
- [ADR-038](ADR-038-carrier-power-architecture.md): the 3V3 LDO and the r2
  carrier's power stage
- `packages/robotics/robocar/docs/firmware/cliff-sensors.md`: the reflex and
  the interim sensors
- #1010 (the feature), #1186 (hold until a new goal), #1336 (carrier revisions
  and the order ledger)
