# Balancebot carrier PCB

A 90 × 62 mm, 2-layer carrier that replaces the hand-wired harness in
[`WIRING.md`](../../WIRING.md). Every module sits in a socket or plugs into a
connector, so any of them can be swapped without desoldering. The passives are
SMD on the top side; the sockets and connectors are through-hole.

KiCad 10 project: [`balancebot-carrier/`](balancebot-carrier/). Its schematic is
generated from [`hardware.toml`](../../hardware.toml) and the parts registry
([`docs/reference/parts/`](../../../../../docs/reference/parts/)) by `tools/kicad`
([ADR-027](../../../../../docs/decisions/ADR-027-kicad-carrier-generation.md)):
never edit `balancebot-carrier.kicad_sch` in KiCad; change `hardware.toml` or a
registry entry and regenerate. The board is placed and routed from the same
netlist and [`board.toml`](board.toml) (placement, silkscreen, net classes, pour).

## Revision

This is **rev3** (2026-11), printed "rev3 2026-11" beside the board's title.
It adds the expansion header J6 with its 5V diode D3 and series resistors R5
and R6, the drivers' VIO links R7 and R8, the I2C tap J7, the supply test header J8 and the
ground post J9, and changes R3 from 27 kΩ to 22 kΩ so D0 can read a 4S pack.
In December 2026, before any order, it also got the USB / BAT jumper JP1, a 2920 fuse in
place of the 1812 (#906), and the motor warning beside J4 and J5 (#1254).

Since 2026-11-09 J3 is the generated `Breakout_Sockets:GY521_Socket`, whose
F.Fab outline puts the module in front of the header. Its pads are where the
plain 1×8 socket's were, and the re-route laid every track where it was
before. The silkscreen no longer has the hand-drawn rectangle where the module
lies; "GY-521: X arrow to FWD" stays. The module outline is back on F.SilkS,
drawn from the footprint's F.Fab (`[silk] module_outlines`; its rear edge is
the socket strip's own outline), with VCC left of pin 1 and INT below pin 8.
`kicad.orientation` holds every module socket to having such marks: J3 fits
its socket three wrong ways (turned 180°, flipped end to end, or face down
across the row), A1 and A2 three each. `carrier-silk` added them with the copper
unchanged (same 247 track segments, 95 vias, 2 zones and 32 footprints).

The boards delivered from the 2026-10-23 order (JLCPCB W2026102320533303,
PCB line Y5-13829495A, file `balancebot-carrier-fab_Y5`) are the
**commit 8d18cd8d layout** (#753, 2026-10-13), not the board this README
described until rev3. JLCPCB built Y5, an upload left in the cart since
13–14 October. The order history's thumbnail of Y5 matches a render of
8d18cd8d: XT30 J1, J3 at the front edge of the GY-521 outline, no F1, Q1,
D2 or R4, and no stitching vias. The delivered boards, inspected by hand,
lack the F1, Q1, D2 and R4 footprints. The 2026-10-23 hand-off CSV
attributed that line to `main@9735477d` because it recorded the zip on disk,
not the file JLCPCB had in the cart.

- **8d18cd8d, the delivered boards:** XT30 J1, pad 1 GND and pad 2 VBAT,
  with no polarity printed; 7 SMD parts (R1–R3, C1–C3, D1) and no F1, Q1, D2
  or R4, so no fuse and no reverse-polarity protection; R3 27 kΩ (ratio
  27/127). J3 is on the front edge of the GY-521 outline (board y 33). Fitted
  component side up, the module's pins land reversed (VCC on INT), so it is
  fitted component side down, hanging rearward: the wiring is then correct,
  but accel X and Z read inverted (a 180° turn about Y). The firmware computes
  pitch with X forward and Z up (`src/balance_control.c`), so this layout
  needs an IMU-flip option before it can balance.
- **684bb7de** (#822, 2026-10-21) and **6d4aaa68** (#770, 2026-10-14): JST-XH
  J1 layouts in git history that were never fabricated. 684bb7de adds F1, Q1,
  D2 and R4 (11 SMD parts); its R3 is 27 kΩ, so a 4S pack would put 3.57 V on
  D0.

Everything below describes rev3.

## What is on it

| Ref | Part | Connects |
|---|---|---|
| U1 | Seeed XIAO RP2350, in two 1×7 female headers | USB-C toward the top edge |
| A1, A2 | Pololu-format DRV8825 carriers, in 1×8 female headers | Left / right stepper |
| J3 | GY-521 (MPU6050), in a 1×8 female header | Lies flat, component side up, in front of the header (toward FWD); the header is on its rear edge |
| J1 | JST-XH 2-pin (B2B-XH-A) | 3S pack (through its BMS); BAT+ on pad 1 (the square pad, right), marked "+" below it |
| F1 | 3 A hold PTC, 2920 (BSMD2920-300-24V) | Pack input: limits a short on VBAT |
| Q1 | ZXMP4A16G P-MOSFET, SOT-223 | Reverse-polarity switch: drain (tab) to F1, source to VBAT |
| R4 | 10 kΩ, 0805 | Q1's gate to GND |
| D2 | BZT52C15 15 V zener, SOD-123 | Q1's gate to source: cathode to VBAT, anode to the gate |
| J2 | JST-XH 4-pin | LM2596 module: IN+, IN−, OUT+, OUT− |
| J4, J5 | JST-XH 4-pin | Motor coils A1, A2, B1, B2 |
| C1, C2 | 100 µF 35 V SMD electrolytic, 6.3 × 7.7 mm | VMOT bulk at each driver |
| R1 | 10 kΩ, 0805 | nENABLE pull-up to 3V3 (motors off until firmware drives it low) |
| D1 | B5819W (SMD 1N5819), SOD-123 | LM2596 output, through JP1 → XIAO 5V pad, so USB cannot back-feed the buck |
| JP1 | Solder jumper, open as delivered | In D1's feed: open for USB work, bridged to run from the pack (below) |
| R2, R3, C3 | 100 kΩ, 22 kΩ, 100 nF, 0805 | Pack voltage divider into D0 (GPIO26, ADC0); C3 sits at the pin |
| J6 | 1×4 male header | Expansion: 5V (XIAO 5V through D3), GND, D2, D1 (front left) |
| D3 | B5819W, SOD-123 | XIAO 5V → J6's 5V pin, so nothing on the expansion cable can back-feed the board |
| R5, R6 | 1 kΩ, 0805 | In series with D1 and D2 at the XIAO's pins, to J6 |
| R7, R8 | 0805 pads, left open | VIO links: each driver socket's pin 2 to 3V3, between its pin rows |
| J7 | 1×4 male header | I2C tap on the IMU bus, Qwiic order: GND, 3V3, SDA, SCL; also the IMU's test points |
| J8 | 1×5 male header | Supply test points: 3V3, GND, 5V (the buck's output), GND, VBAT |
| J9 | 1×2 male header, both pins GND | Ground post for a scope probe's clip |
| H1–H4 | M3 | Mounting holes on a 82 × 54 mm rectangle |

The DRV8825 straps are on the board: M0 and M1 to 3V3 and M2 to GND (1/8
microstep), nSLEEP and nRESET to 3V3, FAULT left open unless its VIO link is
bridged (below). The Pololu carrier has no VDD pin. Pin 2 is FAULT, which
settles the hardware half of #738.

The divider is 100 kΩ over 22 kΩ, a ratio of 0.1803: a full 3S pack (12.6 V)
reads 2.27 V and a full 4S pack (16.8 V) 3.03 V, under the RP2350 ADC's 3.3 V
reference. It draws about 0.1 mA from a 3S pack. Firmware reads it with
`pack_r_kohm` set to R3 (27 on the delivered boards, 22 here) and stops the motors
below 3.0 V per cell (#747). The supported pack is 3S: "4S max" on the silkscreen by J1 is the
highest pack the divider can read, not a supported pack. The board's other
parts are chosen for 3S; on 4S, D2 conducts through R4 (below), F1's 24 V
rating leaves 7.2 V over a full pack instead of 11.4 V, and an undamped
hot-plug ring to twice the pack (33.6 V) would reach C1 and C2's 35 V. Before
running 4S, scope a hot-plug at C1 or fit 50 V capacitors in the same
6.3 × 7.7 mm footprint.

### Headers

Each header is a 2.54 mm 1×4 (J8 1×5, J9 1×2), labelled pin by pin on the
silkscreen. Pin 1 is the square pad.

| Header | Pin 1 | Pin 2 | Pin 3 | Pin 4 | Pin 5 | Silkscreen |
|---|---|---|---|---|---|---|
| J6, expansion | EXP_5V (XIAO 5V through D3) | GND | D2 (GPIO28) through R6 | D1 (GPIO27) through R5 | | 5V G TX RX |
| J7, I2C tap | GND | 3V3 | SDA | SCL | | G 3V3 SDA SCL |
| J8, supply test | 3V3 | GND | 5V (BUCK_5V) | GND | VBAT | 3V3 G 5V G VBAT |
| J9, ground post | GND | GND | | | | GND |

- **J6** is for a cable to an ESP-NOW companion XIAO (#960), or a servo's PWM
  or an ADC input; both pins are ADC-capable. XIAO D2 is GPIO28, UART0 TX (GPIO
  function F2), and XIAO D1 is GPIO27, UART1 RX (F11): the silkscreen's TX and
  RX are the RP2350's side, so they cross to the companion's RX and TX. They
  are on two different UARTs, so a hardware-UART link sets up uart0 for TX
  and uart1 for RX (`GPIO_FUNC_UART_AUX`) at one baud rate, or runs a PIO UART
  on PIO1 or PIO2 (PIO0 drives the steppers). 5V sits only beside GND, so a
  lead one pin over cannot put 5V on a GPIO; R5 and R6 (1 kΩ) limit the
  current if the far end drives the same line.
- **J6's 5V pin** is EXP_5V: XIAO_5V (the XIAO's 5V pad, which is its USB-C
  VBUS; [board page](../../../../../docs/reference/boards/xiao-rp2350.md))
  through diode D3, a B5819W with its cathode on J6. The companion gets
  XIAO_5V minus one Schottky drop. With the buck at 5.0–5.3 V that is about
  4.4–4.7 V at light load (about 0.3 V across each of D1 and D3) and about
  4.1–4.4 V at 0.5 A (B5819W typical: 0.32 V at 0.1 A, 0.40 V at 0.5 A).
  D3 blocks current into this board, so a companion powered from its own USB
  or supply cannot back-feed this XIAO or the buck. It does not block the
  other way: this board's 5V, which is its USB host's VBUS when the XIAO is on
  USB, still reaches the companion's 5V pin, and if the companion has no
  diode between its own USB-C and that pin, the two hosts' VBUS are joined
  through D3. While developing with USB on both boards, leave pin 1 out of
  the cable. The companion still shares diode D1 (B5819W, 1 A) with this
  XIAO: budget about 0.5 A for J6, and power a servo from its own supply,
  using only J6's GND and signal pins.
- **J7** sits on the MPU6050's bus, which core 1 owns (I2C1, 400 kHz); it
  adds no pull-ups (the GY-521 has its own). A Qwiic device plugged in shares
  the bus, so its address must not be 0x68, and firmware may reach it only
  from core 1 (the project's CLAUDE.md). It is also where to meter the IMU
  ([#1253](https://github.com/laurigates/mcu-tinkering-lab/issues/1253)): SDA, SCL and the GY-521's 3V3 with GND
  beside them, next to J3. No separate test pads were added.
- **J8** brings out the rails for a meter, each with only GND beside it (3V3,
  GND, 5V, GND, VBAT), so a slipped probe can short a rail only to GND,
  through the probe, never to another rail. VBAT is on the end pin, and the
  VBAT trunk passes through it (pin 5). 5V is BUCK_5V, the LM2596's output
  before D1.

### USB / BAT jumper (JP1)

With the pack connected, the buck holds the XIAO's 5V pad, which is its USB-C
VBUS, at about 4.9 V through D1. A USB-C host that finds VBUS already present
does not enumerate the board ([#1230](https://github.com/laurigates/mcu-tinkering-lab/issues/1230)).
JP1 breaks that feed, so the pack and USB can be connected in either order
([#1252](https://github.com/laurigates/mcu-tinkering-lab/issues/1252)).

| JP1 | USB | Pack |
|---|---|---|
| Open (as delivered, "USB: OPEN") | Enumerates with the pack connected | Powers the motors and the buck, not the XIAO: it needs USB |
| Bridged ("BAT: CLOSE") | Connect USB before the pack, as before | Powers everything: the robot runs untethered |

With JP1 open, don't leave the pack connected without USB: R2 (100 kΩ) still
feeds the unpowered XIAO's D0 from VBAT, about 0.1 mA.

Bridge it with a drop of solder across the two pads and clear it with wick. J8's
5V pin is on the buck's side, so the buck can be metered either way.

### VIO links (R7, R8)

Each driver socket's pin 2 has an 0805 pad pair to 3V3, between the socket's
pin rows (silkscreen "VIO"), under the module once it is fitted. JLCPCB never
fits it: the pads have no LCSC number. Pin 2 is FAULT on a DRV8825 carrier, VDD
on an A4988 and VIO on some TMC2209 carriers.

- **Bridge a link** (a 0 Ω 0805 or a wire offcut) only for an A4988, or a
  TMC2209 whose pin 2 is VIO, and only if every DRV8825 carrier that may later
  go in that socket has the 1.5 kΩ series resistor between the chip's nFAULT
  and pin 2 (Pololu's does; check a clone against its board). A bridged link
  ties that resistor's far end to 3V3, so a DRV8825 reporting a fault pulls
  about 2.2 mA from 3V3; without the resistor, an asserted nFAULT shorts 3V3
  to ground.
- **TMC2209 carriers are not supported in general.** This board straps the
  socket for a DRV8825: pin 10 (M0, MS1) and 11 (M1, MS2) to 3V3, pin 12 (M2,
  MS3) to GND, and pins 13 and 14 (RESET, SLEEP) to 3V3. TMC2209 carriers put
  UART, PDN or SPREAD functions on some of these positions, differently from
  vendor to vendor (BigTreeTech's PDN_UART at MS3, Watterott's SPREAD,
  FYSETC's UART pins near RESET and SLEEP; not checked here against each
  vendor's pin-out), and MS1 = MS2 = high is a different microstep setting on
  a TMC2209 than the DRV8825's 1/8. Check the carrier's own pin-out against
  these straps before fitting one, whatever its pin 2.

### Pack input protection

J1's BAT+ reaches VBAT through F1 and Q1, with D2 clamping Q1's gate; the
hand-wired harness has none of them.
The values below are from the datasheets, not measured on this board.

- **Q1** is a P-MOSFET high-side switch: drain to F1, source to VBAT, gate to
  GND through R4. With the pack the right way round its body diode conducts
  first, the gate sits up to 12.6 V below the source and the channel turns on.
  Reversed, the gate is above the source and the body diode is reverse-biased,
  so nothing downstream sees the reversed pack. ZXMP4A16G (Diodes DS33584
  Rev. 6-2): VDSS −40 V, VGSS ±20 V, RDS(on) ≤ 60 mΩ at VGS −10 V and
  ≤ 100 mΩ at −4.5 V. At F1's 3 A hold current Q1 dissipates up to 0.54 W,
  about a 34 °C rise at the datasheet's 62.5 °C/W (25 × 25 mm of 1 oz copper;
  the board gives it less). The robot's real pack current is not measured yet.
- **D2** clamps Q1's gate. A steady pack puts |VGS| at the pack voltage, at
  most 12.6 V, but a hot-plug overshoot lands on Q1's source while R4 holds
  the gate at GND, and above 20 V it would exceed VGSS. D2 is a BZT52C15
  (C2104; JSCJ datasheet Rev. 2.1: VZ 13.8–15.6 V at 5 mA, IR ≤ 0.1 µA at
  10.5 V, +9.2 to +13 mV/°C), cathode to VBAT, anode to the gate, with R4
  limiting its current (0.8 mA at a 24 V spike). Its 13.8 V minimum is above
  a full 3S pack, so on 3S it does not conduct and |VGS| follows the pack:
  9.0–12.6 V over the BMS's range, 8.2 V at the DRV8825's minimum supply, all
  past the −4.5 V that the 100 mΩ maximum is given at. On 4S it conducts
  whenever the pack is above about 13.8 V, so over most of a discharge (4S
  nominal is 14.8 V): on a full pack (16.8 V), 0.12–0.3 mA through R4 over
  its VZ spread, 4 mW at most, holding |VGS| at 13.8–15.6 V, under VGSS. VZ
  is specified at 5 mA and sits a little lower at these currents, so the
  current is a little higher. In an overshoot it
  holds |VGS| at 15.6 V or less at 25 °C, about 16.9 V at 125 °C. A 12 V
  zener (11.4–12.7 V) would conduct on a full 3S pack.
- **F1** is a 3 A hold, 5 A trip PTC in 2920 (BSMD2920-300-24V, BHFUSE
  datasheet; Ihold falls to 2.52 A at 40 °C). The 2920 pads also take Bourns
  MF-LSMF300/24X-2 and Littelfuse SMDC300F/24-2; in 1812 this rating comes only
  from Chinese makers (#906). A 16 V part leaves 3.4 V over a full 3S
  pack, 24 V leaves 11.4 V for a hot-plug overshoot into 200 µF of bulk
  capacitance. An undamped plug-in rings to twice the pack, 25.2 V; the bulk
  capacitors' ESR (600 mΩ each at 100 kHz, KNSCHA RVE) damps it fully for
  lead inductance under about 8 µH, so the real overshoot should be much
  smaller (an estimate; not measured).
- **Hot-plug inrush** (an estimate, not measured): with the two capacitors'
  ESR in parallel (0.3 Ω), F1 (12 mΩ) and an assumed 0.1 Ω for the pack and
  its lead, plugging in a full pack peaks near 30 A and decays with a time
  constant of about 80 µs (0.4 Ω × 200 µF). Q1's body diode carries it until
  R4 pulls the gate down (R4 × Ciss ≈ 10 µs, DS33584 Ciss 1007 pF), and the
  current stays above the datasheet's 21 A pulsed source current (ISM, a
  repetitive rating at 5 % duty) for about 30 µs. That is one pulse per
  plug-in of about 1 mJ in the diode, and the ESR is higher at the pulse's
  frequency than at 100 kHz, which lowers the peak, so the board has no
  inrush limiter. A scope on VBAT and the pack current at plug-in would
  settle it.
- **Power-stage checklist** (`.claude/rules/power-stage-checklist.md`): items
  1–2 and 4–7 (dropout, low-battery cutoff, sink capability, current limit,
  capacitance, inductor) belong to the off-board LM2596 module; 3 (input
  protection) is F1, Q1 and D2; 8 (layout) is the fixed 1.5 mm PACK_IN, PACK_FUSED
  and VBAT tracks in [`board.toml`](board.toml).
- **Low-battery cutoff.** The DRV8825 runs from 8.2 V (TI SLVSA73F, section 1),
  and the pack's BMS cuts off lower than that. Firmware should stop the motors
  near 9 V on the pack divider (#747).

### VBAT and ground

VBAT is laid down as fixed F.Cu tracks, 1.5 mm wide except the 1.0 mm feed to
the divider (R2) and the 0.5 mm tie to D2's cathode, with no via: Q1's source
to A1's VMOT and C1, to the buck lead's IN+ (J2), and from there round the
east edge to C2 and A2's VMOT. The trunk passes through J8's VBAT pin, where
its 1.0 mm drill leaves 0.69 mm of copper per layer until J8 is soldered (about
0.5 mΩ over 1 mm, negligible). Measured
on the routed board (`just balancebot::carrier-measure path VBAT Q1:3 A2:8`),
the path from Q1's source pad to A2's VMOT pad is 129.4 mm of 1.5 mm F.Cu
track, with no via and no VBAT copper on B.Cu. GND is poured on both layers,
with a via beside each SMD ground pad and stitching vias on a 5 mm grid
wherever both layers' pour holds one (104 GND vias). `carrier-measure plane`
finds one GND plane component, and `carrier-measure cuts GND J1:2` no via
whose loss would disconnect a ground pad. The pour stays 3.5 mm from each M3
hole's centre.

## Check before ordering

These come from library footprints and from memory, not from your parts. Hold
each part against the board render (`just balancebot::carrier-fab`, then open
the Gerbers, or open the board in KiCad):

1. **Battery lead polarity.** JST-XH has no polarity of its own: the board
   prints "+" below pad 1 (BAT+, the square pad, on the right) and "−" below
   pad 2. Crimp the pack lead to match. A reversed lead is blocked by Q1
   rather than reaching VBAT, but check it anyway. JST-XH is rated 3 A, which
   leaves little headroom with both steppers drawing at once.
2. **DRV8825 pin order.** The footprint is the Pololu layout: one row GND, FAULT,
   A2, A1, B1, B2, GND, VMOT; the other EN, M0, M1, M2, RST, SLP, STEP, DIR.
   Confirmed 2026-10-14 against the HW-216 carriers on hand (labels on the
   bottom: EN faces VMOT, DIR faces GND). A module also fits its socket
   turned 180°, so the board prints VMOT, EN and DIR at those ends of each
   socket: **the "VMOT" text must be at the module's VMOT pin** before you
   power it.
3. **GY-521 pin order.** VCC, GND, SCL, SDA, XDA, XCL, AD0, INT, with pin 1 at
   the left end of J3. Confirmed 2026-10-14 against the module on hand. With J3
   on the rear edge of the module and the module component side up, VCC lands
   on pin 1 and the X arrow points to FWD. J3's footprint,
   `Breakout_Sockets:GY521_Socket`, carries the module's outline with its pads
   (F.Fab and the courtyard, not the silkscreen), so the board, the case render
   and the courtyard check read one copy of where the module lies. The board
   size, 21.00 × 15.88 mm, is measured; where the holes sit in it is an
   estimate ([`gy-521.md`](../../../../../docs/reference/boards/gy-521.md),
   "Check on the physical board").
   Which way the sensor faces is gated, not checked by eye: the footprint's
   entry in `sockets.toml` declares the MPU-6050's axes (X away from the
   header, Z out of the component face), `board.toml` declares `[outline]
   forward = "-y"` and `[imu] mount = "up"`, and `kicad.boardcheck` (in
   `just kicad::check` and CI) derives the sensor's rotation on the robot from
   J3's placement (`tools/kicad/mount.py`). It fails unless that rotation is
   the declared firmware mount, naming the `mount` setting that would match,
   or saying no firmware mount does. On rev3 it is `mount up`, the firmware
   default. The gate cannot see a module fitted the wrong way in a correct
   socket: fit it component side up, X arrow to FWD.
4. **The buck lead.** J2 is labelled IN+, −, 5V, − (the registry's IN+, IN−,
   OUT+, OUT−). Meter the LM2596 lead's four wires against those labels
   before the first plug-in: OUT+ on IN+ puts the pack on the buck's output.
5. **The motor leads.** J4 and J5 are labelled A1, A2, B1, B2 by their pads.
   Beside each the board says "POWER OFF BEFORE PLUGGING MOTORS": opening a
   coil under current can destroy its DRV8825.

## Assembly notes

The board is meant to be hand-soldered (a bare PCB order). The SMD parts use
KiCad's hand-solder pads, and each symbol still carries an LCSC part number,
so JLCPCB assembly remains possible:

- **JLCPCB assembly**: `carrier-fab` writes `balancebot-carrier/output/assembly/balancebot-carrier-r<N>-bom-jlc-<sha7>.csv` and
  `balancebot-carrier-r<N>-cpl-jlc-<sha7>.csv` with only the fourteen SMD parts that carry an LCSC number;
  the VIO link pads R7 and R8 have none and stay empty. Upload them with the
  Gerber zip (Economic PCBA, top side). Everything else is hand-soldered
  afterwards. C1/C2 (C2836437), D2 (C2104), F1 (C2977527) and Q1 (C141324)
  are JLC Extended parts (a feeder fee each); the rest, including R3 (22 kΩ,
  C17560), R5/R6 (1 kΩ, C17513) and D3 (D1's B5819W, C8598), are Basic.
  JLC's rotation convention differs from KiCad's for some packages, so check
  the polarity of C1, C2 and D1–D3 in JLC's placement preview: C1/C2 "+" on
  the pad marked "+" on the silkscreen, D1's cathode bar on the left (pad 1,
  XIAO 5V side), D2's at the top (pad 1, on the VBAT track), D3's on the left
  (pad 1, toward J6, marked "K"). Correct the rotation there if the preview shows one flipped.
- **By hand**: skip the two CSVs. Any 1 A / 40 V Schottky in SOD-123 (D1, D3) and any
  100 µF ≥ 25 V 6.3 mm SMD electrolytic fit; D2 needs a 15 V zener in
  SOD-123 (BZT52C15 or MMSZ5245B), cathode bar toward the VBAT track. Solder Q1's tab (its drain)
  as well as its three pins.
  Parts from the 2026-10-31 TME order, checked against the designed ones (#907):

  | Ref | Designed | Stand-in | Verdict |
  |---|---|---|---|
  | D1 | B5819W | Diodes 1N5819HW-7-F | Accepted: 40 V, 1 A, Vf ≤ 0.45 V at 1 A, SOD-123 |
  | D2 | BZT52C15 (JSCJ) | Diotec BZT52C15, SOD-123F | Accepted: VZ 13.8–15.6 V, 500 mW. Inspect both solder joints, since the flat-lead package is not drawn for these pads |
  | C1, C2 | C2836437 (KNSCHA RVE) | Nichicon UWT1V101MCL1GS | Hand-built board only: same size and voltage, but 84 mA ripple (120 Hz), 1000 h and no stated ESR. Check that they stay cool while driving |
  | Q1 | ZXMP4A16G | ZXMP4A16GTA | The designed part |

  Do not substitute R3 (22 kΩ) or R5/R6 (1 kΩ) from an assortment by nearest
  value: buy those values. R3 sets the pack reading, and firmware's `pack_r_kohm`
  has to match it. At R5 and R6 a 10 kΩ would let the RP2350's input leakage
  (erratum E9) hold a pin off its level.
  AliExpress does not sell Q1 or F1 as designed (2026-10-30). The ZXMP3A16G
  (owned)
  fits Q1's footprint with the same pin-out (G, D, S, tab drain; Diodes
  DS33575 Rev. 6): VDSS −30 V against −40 V, VGS ±20 V, RDS(on) ≤ 45 mΩ at
  −10 V and ≤ 70 mΩ at −4.5 V, against 60 and 100 mΩ. Its 30 V is for a
  hand-built 3S board only: a 4S hot-plug ring can pass it. F1's 2920 is sold by
  LCSC (C2977527) and, as the Bourns and Littelfuse parts, by the large
  distributors. Leaving Q1 and F1
  on the PCBA BOM avoids both (`.claude/rules/part-sourcing.md`).
  R3 (22 kΩ, C17560) and R5/R6 (1 kΩ, C17513) have an LCSC number and no
  other recorded source, so `kicad.sourcing` lists them with F1 as
  parts JLCPCB must place: keep them on the PCBA BOM, or add them to an LCSC
  parts order in the same cart.

- Set the LM2596 to 5.0–5.3 V on the bench **before** plugging it into J2. D1
  drops about 0.3 V, so the XIAO's 5V pad sees roughly 4.7–5.0 V.
- Mount the GY-521 flat, component side up, on straight pins pushed down into
  J3, so the module lies over the board in front of the header and its X
  arrow points to the board's FWD mark; the firmware computes pitch from X and
  Z (Z up). The carrier must sit at axle height for
  the IMU placement the build guide describes.
- Set each DRV8825's Vref before the first `arm`, with the motors connected
  before power-up, as in [`BRINGUP.md`](../../BRINGUP.md) § 3.

## Regenerate and check

```sh
just balancebot::carrier-schematic  # schematic + library tables from hardware.toml (no KiCad)
just balancebot::carrier-board      # place from scratch, autoroute (Freerouting), pour GND
just balancebot::carrier-check      # ERC, DRC + schematic parity, netlist parity, board check,
                                    # then the check stamp CI verifies
just balancebot::carrier-fab        # Gerbers + drill files → balancebot-carrier/output/*-r<N>-fab-<sha7>.zip
just balancebot::carrier-lib        # socket XIAO footprint + symbol from Seeed's DIP ones
```

`carrier-check` and `carrier-fab` need KiCad 10.0.6 (`kicad-cli`).
`carrier-board` also needs KiCad's bundled Python (it provides `pcbnew`), Java
25 or later, and the Freerouting 2.5.0 jar at
`~/.cache/freerouting/freerouting-2.5.0.jar` (or `FREEROUTING_JAR`). Freerouting
does not route the same way twice, so a re-run gives a different, equally
checked board: commit the board you checked.

`carrier-check` fails if the committed schematic or board no longer matches the
join (ADR-021): `kicad.parity` compares KiCad's own netlist of the schematic
with the join's, and `kicad.boardcheck` compares every board pad's net, value,
LCSC number and footprint path with it. So renumbering a pin in
`src/pin_config.h` without regenerating and re-routing fails here. Only when
every gate passes does it write `balancebot-carrier.check.json`, which records
the hashes of the files it checked; CI (`carrier-check.yml`, no KiCad) fails
when the committed files differ from it.

### Why the board is built by script

- **Placement** is the table in [`board.toml`](board.toml); parts and nets come
  from the netlist `tools/kicad` builds from `hardware.toml`.
- **The XIAO footprint** is derived from Seeed's `XIAO-RP2350-DIP`
  ([OSHW-XIAO-Series @ cc7f3bb](https://github.com/Seeed-Studio/OSHW-XIAO-Series),
  MIT), which is kept unmodified in
  [`tools/kicad/lib/seeed-xiao/`](../../../../../tools/kicad/lib/seeed-xiao/),
  by `tools/kicad/derive_xiao.py`. The DIP version mills a cutout under the
  module and plates holes for its bottom pads; a socketed XIAO needs neither.
- **`balancebot-carrier.kicad_dru`** lets a GND thermal relief resolve to one
  spoke. `route_board.py` refuses to pour unless every GND pad also has a routed
  track, so the spoke is never the only connection.

## Ordering

The board options and form labels below are from JLCPCB's order page as it was
when this was written; if the page differs, follow the page and check the
detected size and layer count.

1. **Settle the pre-order checks** above (#748): battery lead polarity,
   DRV8825 rows and VMOT marks, GY-521 header, buck and motor leads.
2. **Start from the committed board.** Opening the project in KiCad and saving
   rewrites the `.kicad_pcb`. `git status` must show nothing under
   `hardware/carrier/`; `git restore` the board if KiCad changed it and you did
   not mean to.
3. **Generate the files:**

   ```sh
   just balancebot::carrier-fab
   ```

   It runs `carrier-check` (ERC, DRC with schematic parity, netlist parity,
   the board check) first and stops if any fails. It also stops on
   uncommitted changes to anything that feeds the board, and writes the
   commit and the stamp's board-hash prefix (`r<N> <sha7> <pcb8>`) on the
   silkscreen below J3's pins (`board.toml` `[fab] provenance_at`), on a
   plotting copy of the board. `<sha7>` is the commit's first 7 hex digits.
   A `CARRIER_FAB_ALLOW_DIRTY=1` run writes `r<N> <sha7>*<pcb8>` instead, the
   same width, and puts `-dirty` in every file name; never order from it.
   Outputs:

   | File | For |
   |---|---|
   | `balancebot-carrier/output/balancebot-carrier-r<N>-fab-<sha7>.zip` | The board: Gerbers and drill files |
   | `balancebot-carrier/output/assembly/balancebot-carrier-r<N>-bom-jlc-<sha7>.csv` | Assembly only: the fourteen SMD parts with LCSC numbers |
   | `balancebot-carrier/output/assembly/balancebot-carrier-r<N>-cpl-jlc-<sha7>.csv` | Assembly only: their positions and rotations |
   | `balancebot-carrier/output/balancebot-carrier-r<N>-fab-<sha7>.csv` | The hand-off row: the commit and the zip's sha256 |

4. **Upload the zip** at jlcpcb.com (Order now). It should detect 2 layers and
   90 × 62 mm; stop if it does not. Then:

   | Option | Choose |
   |---|---|
   | Base material | FR-4 |
   | Layers | 2 |
   | Quantity | 5 (the minimum) |
   | Thickness | 1.6 mm |
   | Surface finish | HASL, or lead-free HASL |
   | Outer copper | 1 oz (the track widths assume it) |
   | Mark on PCB / order number | JLCPCB prints one by default; remove it for a fee, or leave it |

   Check the outline, the four M3 holes, the "+"/"−" beside J1, JP1's two labels, and the
   `r<N> <sha7> <pcb8>` text below J3's pins (it must match the zip's name) in the
   Gerber preview.

5. **Choose who solders the fourteen SMD parts** (R1–R6, C1–C3, D1–D3, F1,
   Q1):

   - **JLCPCB**: turn on *PCB Assembly*, *Economic*, top side. Upload
     the `-bom-jlc-<sha7>.csv` and `-cpl-jlc-<sha7>.csv` files when asked. All fourteen should match; C1/C2,
     D2, F1 and Q1 are Extended parts and add a feeder fee each. In the placement
     preview, check C1, C2 and D1–D3's polarity, and Q1's tab, as described in
     [Assembly notes](#assembly-notes) before confirming.
   - **By hand**: leave *PCB Assembly* off and buy the parts listed in
     [Assembly notes](#assembly-notes).

6. **Buy the through-hole parts**, which you solder either way. LCSC orders can
   usually ship with the JLCPCB order:

   | Qty | Part |
   |---|---|
   | 2 | 1×7 female header, 2.54 mm (XIAO) |
   | 5 | 1×8 female header, 2.54 mm (four for the DRV8825s, one for the GY-521) |
   | 1 | JST-XH B2B-XH-A, with a mating 2-pin housing and crimps (battery) |
   | 3 | JST-XH B4B-XH-A, with mating 4-pin housings and crimps |
   | 1 | 1×40 male header strip, 2.54 mm, cut to two 1×4 (J6, J7), one 1×5 (J8) and one 1×2 (J9) |
   | 4 | M3 standoffs and screws |

7. **Check out.** Choose shipping and pay.

Minimums on this board, for the fab's capability check (measured on the
routed board): 0.225 mm track (three necked NENABLE segments and one PACK_SENSE), 0.6/0.3 mm
via (0.15 mm annular ring), 0.32 mm annular ring on through-hole pads, 1.0 mm
silkscreen text and 0.15 mm silkscreen lines.
