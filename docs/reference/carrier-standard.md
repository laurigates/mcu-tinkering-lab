# Carrier design standard

What every KiCad carrier in this repo does the same way: connectors, input
protection, preferred parts, spare pins and debug access (#970). Read it before
adding a connector or a stage to a carrier's `hardware.toml`; the `carrier-pcb`
skill covers how the board is then generated.

Two rules are checked by `just kicad::standard`, which `just kicad::check` and
the `tools/kicad` tests in CI also run. The rest are for the design and the
pre-fab review. The [last section](#what-is-checked) says which is which.

## Connectors

One registry entry (`docs/reference/parts/`) per function, so that a cable made
for one carrier fits the next.

| Function | Entry | Pin order |
|---|---|---|
| Pack input, main robot pack | `battery-xt30` | − is pad 1 |
| Pack input, small pack | `battery-jst-xh2` | BAT+, BAT− |
| Buck module lead, up to about 3 A | `lm2596-buck-module` (JST-XH 4) | IN+, IN−, OUT+, OUT− |
| Buck module lead, motor-stall current | `lm2596-buck-module-vh4` (JST-VH 4) | the same |
| Brushed motor | `dc-motor-jst-xh2` | 1, 2 |
| Stepper motor | `nema17-stepper` | in the entry |
| I2C to an off-board device or a tap | `testpoint-qwiic-1x4` | GND, 3V3, SDA, SCL (Qwiic order) |
| I2C and mux reset, logic analyser | `testpoint-i2c-1x4` | GND, SDA, SCL, RST |
| UART or a companion board | `exp-header-1x4` | 5V, GND, D2, D1 |
| UART console, transmit only | `uart0-tap-1x2` | GND, TX |
| Supply test header | `testpoint-power-1x5` | 3V3, GND, 5V, GND, VBAT |
| Scope ground clip | `gnd-post-1x2` | GND, GND |

Pin-order rules for a new entry:

- **No two supplies side by side on a test header.** Put GND between them, so a
  slipping probe shorts a rail to ground and never to another rail.
  `testpoint-power-1x4` has 3V3 beside 5V and is not for new boards (#969).
- **On a header that carries 5V or the pack, only GND sits beside the supply**,
  so a lead put on one pin over cannot reach a GPIO.
- **One pin order per connector type and function.** Two leads that fit the same
  connector and differ in order can be swapped, and that reverses a supply. A
  device whose module fixes another order needs its function printed at the
  connector.
- **Every off-board connector has its function and its pins on the
  silkscreen.** A JST-XH footprint prints no polarity.

## Protection

**Pack input.** Use a block (`docs/reference/blocks/`), not a hand-copied
stage:

| Need | Block |
|---|---|
| Fuse and reverse-polarity FET with gate clamp | `pack-input-pfet-ptc` |
| The same, with an on/off switch | `pack-input-pfet-switched` |
| Push-button latch for the switched input | `soft-latch` |

The FET, zener and fuse ratings in a block are for the pack it names. For
another cell count, work through `.claude/rules/power-stage-checklist.md` row 3
again.

**Headers that leave the board:**

- **Supply out:** a header that feeds another board gets a series Schottky, so
  a companion with its own USB or supply cannot back-feed this one. The
  balancebot's J6 is the example (D3, B5819W). The diode does not stop current
  from flowing out into the companion.
- **Never the MCU's raw 5V pad.** On a XIAO that pad is USB VBUS.
- **USB and the pack together:** decide what happens when both are connected,
  in either order. The buck's diode into the XIAO's 5V pad stops USB feeding the
  buck; it does not stop the buck holding VBUS up (#1230, #1252).
- **Signals:** 1 kΩ in series with each GPIO, which limits the current if the
  far end drives the same line or is powered while this board is not. For an
  ADC input, check the added source impedance.

## Preferred parts

Use these JLCPCB Basic values where the circuit allows. An Extended part adds a
fee of about €2.75 per part number to each order, so it needs a reason in the
comment above it in `hardware.toml`: a rating, a package, or no Basic
equivalent.

| Value | LCSC |
|---|---|
| 1 kΩ 0805 | C17513 |
| 10 kΩ 0805 | C17414 |
| 22 kΩ 0805 | C17560 |
| 100 nF 0805 | C49678 |
| Schottky B5819W, SOD-123 | C8598 |

`just kicad::parts` prints the class of every number in use, read from JLCPCB
that day. A part's class can change, so trust it over this table.
`.claude/rules/part-sourcing.md` decides which part to choose.

## Spare pins

**Every MCU header pad with a GPIO is on a net, or is listed as deliberately
unused.** Break a spare pin out to a header through a series resistor (see
[Protection](#protection)). If there is no room, or the pin has a boot function
that a lead could upset, list it with the reason in
[`tools/kicad/carrier-standard.toml`](../../tools/kicad/carrier-standard.toml).

A socketed XIAO reaches only its 14 edge pads. The pads on its underside are out
of reach on every carrier here, so do not plan a function on them.

## Debug access

Each carrier's README says how the MCU is flashed, where its log comes out and
whether a debugger can be attached.

| MCU | Flash and console | Second console | Debugger |
|---|---|---|---|
| XIAO ESP32-S3 | USB-C (USB Serial/JTAG) | UART0 TX on D6: `uart0-tap-1x2`. The ROM prints there at every reset | JTAG over the same USB-C, no header needed. Not available while firmware uses USB OTG |
| XIAO RP2350 | USB-C (BOOTSEL, `picotool`, USB serial) | A UART on spare pins, as the balancebot's J6 | SWD is on underside pads, which the socket does not reach (#970): attach it with the XIAO out of the carrier, or with wires soldered to it |

So:

- the USB-C connector stays reachable with the board in its case;
- a carrier with an ESP32-S3 has the UART0 tap, because the USB console is gone
  while the USB peripheral is in use or the chip is resetting;
- a bare MCU, not on a module, has its SWD or JTAG on a header.

## What is checked

| Rule | Checked by |
|---|---|
| Test header: no two supplies side by side | `kicad.standard` (`test-header`), every `testpoint-*` entry |
| Every spare GPIO pad on a net or listed | `kicad.standard` (`unused-pin`), every MCU copy |
| Every BOM part has a source | `kicad.sourcing` |
| Basic or Extended class, stock | `just kicad::parts` (network, local); the reason for an Extended part is for review |
| Back-feed path on a supply header, series resistors, silkscreen, debug access | Review: the `pcb-reviewer` agent and the project README |

A board that breaks a checked rule needs an entry in
`tools/kicad/carrier-standard.toml` with the reason. An entry that excuses
nothing also fails, so the change that fixes the board removes it.

Current exceptions: J11 on both robocar carriers (#969), and D3 and D7 on the
integrated carrier's head boards.
