# Robocar: integrated carrier

The [robocar](../) carrier PCB with the chips on the board itself:
no breakout modules and no buck module. It exists to compare the two approaches.
The firmware, the pin header (`../main/pin_config.h`) and the three head
boards are robocar's, unchanged. There is no firmware here.

> **PROVISIONAL: do not order.** The board is placed by hand, routed by Freerouting
> and passes every carrier gate (ERC, DRC with schematic parity, netlist parity,
> the board check and its stamp). Eight adversarial layout reviews have been run;
> the last found no fault in the copper. Measure the motors' stall current before
> ordering: it can change the driver (see [Before ordering](#before-ordering)).

## What changes

| Socketed carrier (`../hardware/carrier`) | Integrated carrier (here) |
|---|---|
| A3 Adafruit TCA9548A breakout | U5 TCA9548APWR (TSSOP-24), C5, upstream I2C pull-ups R14/R15, RESET pull-up R16 |
| A2 Adafruit PCA9685 breakout | U6 PCA9685PW (TSSOP-28), C4; series R17-R24 on the LED and servo channels (220 Ω, 47 Ω on green and blue) |
| A1 SparkFun TB6612FNG breakout | U7 TB6612FNG (SSOP-24), C15 (VCC), C16 (VM) |
| A4 Adafruit MAX98357A breakout | U8 MAX98357AETE+ (TQFN-16), C17, C18, ferrite bead FB1 on its supply |
| A5 CJMCU-2317 (MCP23017) module | U9 MCP23017-E/SS (SSOP-28), C6 |
| J4 lead to an LM2596 module | U10 TPS563208 (SOT-23-6, 3 A), L1 4.7 µH, C9-C14 and C20, feedback R12/R13, EN cutoff divider R25/R26, input bulk C19 |
| (no fuse) | Q1 reverse-polarity P-FET and F1 3 A PTC between the XT30 and VBAT, [below](#design-notes) |
| C1-C3 470 µF electrolytics (8 x 10.5 mm) | C1-C3 22 µF tantalums (3528), [below](#design-notes) |
| Servos and LEDs on the PCA9685 breakout's 3-pin columns | J20/J21 servo headers, J22/J23 RGB LED headers |
| Speaker on the MAX98357A breakout's screw terminal | J19 JST-XH 2 |

Everything else keeps its reference, value and role: the connectors, the test
headers, the LDO, the mux channel pull-ups, the buzzer, the mounting holes and
the three head boards (U1/J2, and the spares U3/J16 and U4/J17). Net names are the socketed carrier's, so the two netlists compare
by name.

## Footprint comparison

The laid-out boards, as cut apart (by hand saw, [below](#panel-hand-saw):
the line between the main board and the heads
takes about 1 mm from each, so the main board is 63.5 mm wide once separated):

| Main board | Socketed | Integrated |
|---|---|---|
| Size | about 70.5 x 100 mm | 64.5 x 77 mm |
| Area | about 7050 mm² | 4967 mm² (−30 %) |

| Whole PCB | Socketed | Integrated |
|---|---|---|
| Outline | 100 x 100 mm | 94 x 100 mm |

Both PCBs carry the same three head boards, the 29.5 mm square for the pan-tilt
cradle, in a column on the right: the integrated column is the socketed one moved
6 mm left. The integrated main board ends at y 77, so the strip below it
(64.5 x 23 mm) is waste; the outline stays 100 mm tall for the heads. The cut
was at y 76 until #1315, 0.06 mm from J3's courtyard; at 77 it clears it by 1.06 mm. The integrated main board keeps
the socketed one's layout habits (connectors along the front and rear edges, M3
holes in the corners, 0.5 mm edge keepouts), so the difference is the chips, not a
tighter layout style. Its parts' courtyards fill half of it; the socketed board's
fill three quarters.

The parts alone:

```bash
just robocar-integrated::compare
```

prints each carrier's courtyard area, grouped into main board, head board and
mounting holes, then every main-board part only one carrier has
(`tools/kicad/area.py`). Each part counts its courtyard's bounding box: for a
breakout socket that is the module's outline, for a bare chip the package and its
pads. The sum is a lower bound on board area; it leaves out routing and the gaps a
placement leaves. As of this commit:

| Main board | Socketed | Integrated |
|---|---|---|
| Parts | 105 | 83 |
| Courtyard area | 6763 mm² | 2358 mm² (−65 %) |
| SMD / through-hole parts | 76 / 29 | 63 / 20 |
| Pads | 389 | 332 |

The socketed board has since gained the USB-C charger, the soft power switch,
the headlights and the ToF sockets, none of which this board carries, so the
area it saves by integrating the chips is less than the table says.

Where the area went when both boards had the same functions (before the
charger and the r2 additions, so 40 and 77 parts):

- The 31 parts the two main boards share take 1362 mm². Most of it is the
  connectors, the 2x10 GPIO mirror header and the M3 holes' surroundings, none of
  which shrink.
- The five breakout sockets and the buck lead take 3687 mm²; the PCA9685 breakout
  alone is 63 x 26 mm (1625 mm²). Their replacements, 46 parts, take 936 mm²:
  the six chips 356 mm², the buck's inductor 46 mm² and input bulk capacitor
  67 mm², 29 0805 passives and the ferrite bead 208 mm², the tantalums 52 mm²,
  D1 11 mm², and the new servo, LED and speaker connectors 197 mm².
- The three 470 µF electrolytics (332 mm²) became 22 µF tantalums (52 mm²).
- The socketed carrier's buck converter is off the board: the LM2596 module (about
  43 x 21 mm) sits on the chassis at the end of J4's lead. The integrated buck
  (U10, L1, eight capacitors, four resistors) adds about 220 mm² of courtyard
  to the board and removes the module.

Other differences the numbers do not show:

- **Assembly.** Every new part is SMD. TSSOP and SSOP at 0.65 mm pitch hand-solder
  with flux and care; the MAX98357A's TQFN with its exposed pad needs hot air or
  JLCPCB assembly. The socketed carrier needs no fine-pitch soldering.
- **Repair.** A dead breakout unplugs; a dead chip is a rework job.
- **Debug.** The breakouts' own pins are no longer there to probe. J11 and J12
  (supply and I2C test headers) are unchanged; there is no test point on the
  motor-driver inputs or the I2S lines.
- **Height.** The breakouts sat on sockets, about 10-15 mm above the board. The
  tallest integrated parts are the headers and the XT30; C19 is 7.7 mm.

## JLCPCB assembly

Every SMD part on the front carries an LCSC number (#808), so JLCPCB can
assemble the whole main board. `just robocar-integrated::carrier-fab`
writes `output/assembly/<name>-bom-jlc-<sha7>.csv` and
`<name>-cpl-jlc-<sha7>.csv`, named for the commit: 26 BOM lines, 63
placements, one per SMD part. The chips and the inductor take their number
from their registry entry (`docs/reference/parts/`), the passives from
`hardware.toml`.

| Ref | Part | LCSC | Library |
|---|---|---|---|
| U5 | TCA9548APWR | C130026 | Extended |
| U6 | PCA9685PW,118 | C2678753 | Extended |
| U7 | TB6612FNG (SSOP-24, 5.3 mm) | C88224 | Extended |
| U8 | MAX98357AETE+T | C910544 | Extended |
| U9 | MCP23017-E/SS | C506653 | Extended |
| U10 | TPS563208DDCR | C468250 | Extended |
| U2 | AMS1117-3.3 | C6186 | Basic |
| L1 | Bourns SRN6045TA-4R7M | C2044594 | Extended |
| F1 | BSMD1812-300-16V, 3 A hold, 16 V | C883162 | Extended |
| Q1 | DMP3018SFV-7 P-MOSFET, PowerDI3333-8 | C461075 | Extended |
| D1 | B5819W Schottky, SOD-123 | C8598 | Basic |
| FB1 | Murata BLM18PG121SN1D, 0603, 120 Ω, 2 A, 50 mΩ | C14709 | Basic |
| C19 | 100 µF 35 V electrolytic, 6.3 x 7.7 mm | C2836437 | Extended |
| C1-C3, C7, C8 | 22 µF 16 V tantalum, 3528 | C8020 | Extended |
| C13, C14, C20 | 22 µF 25 V X5R 0805 | C45783 | Basic |
| C9, C11, C16, C17, C21 | 10 µF 25 V X5R 0805 | C15850 | Basic |
| C4-C6, C10, C12, C15, C18, C22 | 100 nF 50 V X7R 0805 | C49678 | Basic |
| R2-R11, R14, R15 | 2.2 kΩ 0805 | C17520 | Basic |
| R13, R16, R27 | 10 kΩ | C17414 | Basic |
| R12 | 56 kΩ | C17756 | Extended |
| R25, R28 | 100 kΩ | C149504 | Basic |
| R29 | 22 kΩ | C17560 | Basic |
| R26 | 36 kΩ | C4360 | Extended |
| R17, R20, R23, R24 | 220 Ω | C17557 | Basic |
| R18, R19, R21, R22 | 47 Ω | C17714 | Basic |
| R1 | 100 Ω | C17408 | Basic |

Stock and library type are JLCPCB's listing on 2026-10-19. The thinnest stock
is the inductor (179) and the MCP23017 (424); check both before ordering.
Q1 (C461075) is Extended, 573 in stock on 2026-12-12 (C264098, the DMP3013SFV, had none). 56 kΩ
(R12, see Buck converter) has no Basic part and costs one Extended fee, as TI's
54.9 kΩ did; so does 36 kΩ (R26, see Pack voltage), 93,700 in stock on
2026-10-21. JLCPCB lists no 56.2 kΩ.

### Placement rotation

JLCPCB places each part as LCSC's own footprint draws it, and LCSC draws most of
these chips with pin 1 bottom-left where KiCad has it top-left.
[`docs/reference/jlcpcb-rotations.toml`](../../../../docs/reference/jlcpcb-rotations.toml)
holds the offset per LCSC number, derived by `kicad.lcsc_rotation` from LCSC's
footprint pad by pad, and `kicad.jlc` adds it to KiCad's rotation in
`cpl-jlc.csv`: 270° for U5, U7, U8, U9, U10 and Q1, 180° for U2, 0° for U6
(the PCA9685PW's LCSC footprint has pin 1 top-left) and for every two-pad part;
FB1's (C14709) is still marked "not checked".
Without it the CPL would have put five chips at 90° and the LDO at 180°.
`carrier-fab` fails on a placed LCSC number with no checked offset, FB1's included
until it is derived. JLCPCB's
preview is still the last check: compare each chip's pin-1 dot with the
silkscreen before paying.

### Fiducials

Three fiducials, FID1-FID3 (1 mm copper, 2 mm mask opening), sit on the main
board in an asymmetric triangle: top-left (3.5, 9.5), top-right (60.5, 10.0)
and bottom-left (3.5, 66.5), each 2 mm clear of every courtyard. JLCPCB does not
require them for a board this size; they let the machine correct for board
stretch, which the 0.5 mm-pitch TQFN is least tolerant of.

### What is still hand-soldered

The through-hole parts: the XT30 (J3), the motor, speaker, rangefinder and OLED
connectors (J5-J9, J19), the ribbon header (J1), the servo and LED headers
(J20-J23), the test and ground headers (J11-J15), the GPIO mirror header (J18),
the buzzer (BZ1), and on the heads the XIAO sockets (U1, U3, U4) and their
ribbon headers (J2, J16, J17). All are 2.5 mm pitch or wider.

After soldering the XT30 (J3), inspect it for solder bridges: the unfused
pack input (PACK_IN, the 1.2 mm track from J3's + pin to Q1) runs between
J3's GND pin and F1's pad 1 at close to the board's 0.2 mm minimum
clearance, and a bridge there shorts the pack ahead of F1. Moving Q1 and F1
to open the gap does not fit: F1 would land on the 5V trunk.

### Cost

The order is five PCBs, the minimum, of which 2 or 5 can be assembled. The
outline is 94 x 100 mm on two layers, but that does not settle the price:
JLCPCB counts the pieces of one file as separate designs "as long as it can be
separated, no matter by v-cut, millings, or drill holes", and says it will
"usually charge more for this"
([Different Design in Your PCB Files](https://jlcpcb.com/help/article/different-design-in-your-pcb-files)).
The same page treats designs inside one outline with no v-cut lines, tabs or
milling slots, separated by the customer, as one design: that is this board,
cut apart by hand ([below](#panel-hand-saw)). A mouse-bite panel of the same
four pieces would count as four. No price has been seen, and coupons and
other offers change it from order to order. The part prices are fixed:

- **Parts:** about $11.50 per board at JLCPCB's listed unit prices
  (2026-10-19), plus Q1 at $1.23 (2026-10-22). The chips are most of it: PCA9685 $3.33, MCP23017 $1.77,
  MAX98357A $1.32, TB6612FNG $1.15, TCA9548A $0.81. Attrition parts come on
  top.
- **Extended parts:** 13 BOM lines, each with a per-order loading fee unless an
  offer waives it: the six chips, Q1, L1, F1, C19, the tantalums (C8020),
  R12 and R26. The other 13 lines are Basic, D1 included (JLCPCB's parts
  search, 2026-10-22).

## Panel: hand-saw

The main board and the three heads share one 94 x 100 mm PCB with a single
outline, cut apart by hand after delivery: `board.toml [panel] mode = "saw"`.
JLCPCB counts one outline with no slots, tabs or v-cuts as one design
([Cost](#cost)). The six cut lines are silkscreen (`[silk] cut_lines`), each
inside a copper-free keepout band.

**Saw on the waste side of each line, then file to the line.** On the y 70.5
line (head 2 above, head 3 below) the nearest copper is HEAD3_XIAO_5V, 0.85 mm
from the line; on every other line it is 1.00 mm or more (`carrier-review`).
A saw kerf of about 1 mm centred on the y 70.5 line would leave about 0.3 mm of
board over that track. The
x 64.5 line between the main board and the heads has no waste strip: the two
share it, so saw on the line and the kerf comes out of both (about 1 mm each,
[Footprint comparison](#footprint-comparison)). Check a cut head against the
cradle's 30 x 30 mm square before relying on the fit. Cutting FR-4 makes
glass-fibre dust; cut wet or with a mask.

Head 3's band keepout ends at y 71.0, not the 71.5 a saw kerf would want: at
71.5, with the keepouts under head 3's screw heads (H9, H10), HEAD3_PIEZO (J17:8
to U4:2) stayed unrouted on 5 of 5 routes.

The board's outputs, checked after `carrier-fab`: 10 non-plated holes (the
mounting holes), a 4-segment outline, no slots.

The mouse-bite panel (#809, `tools/kicad/panel.py`) is still in `board.toml`
as `[[panel.lines]]`: `mode = "mousebites"` turns the cut lines into 2 mm
Edge.Cuts slots and 14 tabs of 0.6 mm non-plated holes. It was this board's
mode until the seventh review; JLCPCB would count that panel as four designs.

**Quotes:** not taken yet. Record the bare and assembled prices here.

## Design notes

The circuit choices that are not a copy of a breakout:

- **Buck converter.** TPS563208: 4.5-17 V in, 3 A out, matching the LM2596
  module's rating. It is the forced-continuous sibling of the TPS563201, with
  the same pins and the same TI SLVSD90B Table 7-2 values, chosen because it
  sinks current as well as sourcing it: a motor that brakes or reverses pushes
  energy back into 5 V through the TB6612FNG, and a pulse-skipping converter
  would leave that to charge the rail (whose absolute maximum, at the
  MAX98357A, is 6 V). For 5 V: R12 56 kΩ over R13 10 kΩ (TI's R1 and R2,
  whose Table 7-2 gives 54.9 kΩ for 4.98 V). VFB is 0.768 V (749-787 mV), so
  5V is 5.07 V (4.94-5.19 V). At typical VFB, less the trunk's roughly 50 mV
  at 2 A, VM stays in the TB6612FNG's VM >= 5 V row (1.0 A per channel); at
  VFB's minimum, 4.94 V, it falls in the 0.4 A row. Those rows are the
  datasheet's 2007-06-30 revision, read as the conservative case: the
  2026-05-13 revision starts the 1.0 A row at 4.5 V, which puts 4.94 V in it,
  but still prints a 4.5 V minimum on p. 7 (`docs/reference/datasheets/driver--tb6612fng.md`).
  Either way it stays under
  the MAX98357A's 5.5 V. The 5 V and 6.5 V rows share L1 and Cout. L1 4.7 µH ±20 % (Bourns SRN6045TA-4R7M: Isat 6.8 A, Irms 4.5 A,
  above the 5.5 A peak at the 5.1 A maximum current limit), since the 3.3 µH
  part is ±30 % and can fall below the table's 3.3 µH minimum; 3 x 22 µF 0805
  out (C13, C14, C20), since an 0805 keeps roughly half its capacitance at
  5 V and two can fall under the table's 20 µF minimum.
- **Pack voltage.** The converter's maximum recommended duty cycle is 75 %
  (SLVSD90B §7.3, Power Supply Recommendations), so 5 V needs VIN ≥ 6.7 V, 3.3 V per cell; below that 5 V sags with
  the pack. EN goes through a 100 kΩ / 36 kΩ divider (R25/R26), with EN's own
  resistance to GND (600-2400 kΩ, SLVSD90B 5.5) in parallel with R26: EN rises at
  1.38-1.47 V typical (VENH 1.6 V maximum) and falls at 1.05-1.2 V, so the buck
  turns on at about 5.5 V typical, is guaranteed on by 6.3 V, and turns off at
  about 4.0-4.6 V, below TI's 4.5 V minimum recommended input (SLVSD90B 5.3),
  so between about 4.0 and 4.5 V the buck runs outside its specified range
  until it stops. With 30 kΩ the guarantee was 7.2 V, so a part-charged pack
  could fail to start it. The cutoff is coarse, with no specified falling
  threshold: the pack carries an external 2S protection board (BMS) for its
  cells' undervoltage, overcurrent and short protection, and is charged with
  a 2S charger. R28 (100 kΩ) over R29 (22 kΩ), with C22, puts VBAT on the XIAO's
  D3 for firmware's own cutoff (#1270), over the ribbon's pin 9: 8.4 V reads
  1.51 V, as on the socketed carrier. F1, a 3 A hold PTC between Q1 and VBAT, limits a short on
  VBAT.
- **USB / BAT jumper.** JP1, a solder jumper in D1's feed, is open as delivered:
  open for USB work, bridged to run from the pack
  ([why](../hardware/carrier/README.md#the-usb--bat-jumper)).
- **No power switch.** The socketed carrier's latch is not here, so D7 stays open.
- **Reverse polarity.** Q1, a P-MOSFET high-side switch between the XT30 and
  F1 (drain to the XT30's +, source to F1, gate to GND through R27, 10 kΩ),
  as on the balancebot carrier: plugged in the right way the body diode
  conducts first and the gate sits the pack's voltage below the source, so
  the channel turns on; reversed, the body diode is reverse-biased and nothing
  on the board sees the pack. It is sized for this board's current, not the
  balancebot's SOT-223 ZXMP4A16G (100 mΩ at VGS −4.5 V, 0.9 W at 3 A):
  DMP3018SFV (Diodes DS40134 Rev. 3-2) has VDSS −30 V, VGSS ±25 V and
  RDS(on) at most 12 mΩ at −10 V and 21 mΩ at −4.5 V, so 0.19 W at 3 A and
  0.64 W at 5.5 A, the buck's current-limit peak; at the minimum-pad 134 °C/W
  that is about 25 °C and 85 °C over ambient. |VGS| follows the pack, 8.4 V
  charged and 6.7 V where the buck stops regulating; below 4.5 V, as the EN
  cutoff nears, RDS(on) is not specified. No gate zener: a 2S pack's undamped
  hot-plug ring reaches at most 16.8 V, under the 25 V VGSS (the balancebot's
  3S ring reaches 25.2 V against a 20 V part). Not measured on a board.
- **5 V current budget.** Nothing in the repo names the drive motors; the
  simulation's plant assumes 3 Ω windings, a 1.67 A stall at 5 V
  (`stall_current_a` in `../simulation/src/robocar_sim/plant.yaml`), so
  about 1.7 A each. The robot has four, two in parallel on each TB6612FNG
  channel ([WIRING.md](../WIRING.md#the-5-v-current-budget)): 3.4 A per
  stalled channel and 6.7 A for both. One stalled channel alone passes the
  buck's 3.3 A minimum current limit, before the servos (about 0.7 A each at
  stall), the head (about 0.5 A) and the amplifier (about 1 A peaks). Past the
  limit the converter hiccups (10 ms restarts) and resets the XIAO. The driver
  is rated for 1.0 A per channel, 1.2 A absolute maximum average
  ([datasheet notes](../../../../docs/reference/datasheets/driver--tb6612fng.md)).
  Measure one channel's stall current, both its wheels held. Above 1.2 A, cap
  the PWM duty in firmware, or fit a larger driver or a separate motor supply,
  which changes this board.
- **Bulk capacitors.** D-CAP2 regulates on the output ripple, and its stability
  rests on the L x Cout double pole; TI bounds Cout at 68 µF of low-ESR
  capacitance. The socketed carrier's three 470 µF electrolytics made up for an
  LM2596 module at the end of a lead; next to this buck, a low-ESR polymer of the
  same value would sit inside the loop and could make it unstable, and so could
  the electrolytics. C1-C3 are 22 µF MnO2 tantalums (3528, the LDO's part). Their
  ESR (about 1.5 Ω) is not enough to take them out of the loop: at the LC
  double pole, near 18 kHz, the tantalums on 5V look like about 0.4 Ω in
  parallel, about the ceramics' reactance there, so they damp the pole rather
  than move it. That is probably benign but outside TI's table: bench-test a
  0.2-2 A load step before trusting it. On AMP_5V the tantalum damps FB1
  against C17, a ferrite and a ceramic alone being a resonant LC. The input side has no such
  limit, so C19 (100 µF 35 V, 6.3 x 7.7 mm) is an aluminium electrolytic on VBAT:
  its ESR damps the ringing of the battery lead's inductance against the ceramic
  input capacitors when the XT30 is plugged in, which a polymer would not, and a
  tantalum takes that surge badly. The motors' stall current now draws on the
  buck's 3 A and C2 rather than a 470 µF reservoir; check for brown-outs on the
  bench.
- **Strapping.** Mux, PWM driver and expander address pins go straight to GND
  (0x70, 0x40, 0x20, as `pin_config.h` expects). The PCA9685's OE and EXTCLK go to
  GND, the MCP23017's RESET to 3V3. The MAX98357A keeps the socketed carrier's
  straps: SD_MODE to VDD (left channel), GAIN_SLOT to GND (12 dB).
- **PCA9685 outputs.** The Adafruit breakout has a 220 Ω resistor on every output;
  they are kept only on the channels that leave the board (LEDs, servos). The six
  motor-driver channels go straight to the TB6612FNG.
- **Amplifier supply.** The MAX98357A takes 5 V through a ferrite bead (FB1) as
  its own net, AMP_5V, with SD_MODE, its decoupling and its 22 µF bulk capacitor.
  It keeps the class-D switching off the motor and logic rail, and it is what lets
  5 V have tracks wider than the amplifier's pins allow (below). Choose a bead
  rated for at least 2 A.
- **RGB LEDs.** Common anode on 3V3, the PCA9685's own supply, so an output driven
  high leaves no forward voltage across the LED. The LEDs' resistors are on this
  board (R17-R22): 220 Ω on red (about 6 mA at 2 V), 47 Ω on green and blue,
  whose 2.9-3.2 V forward voltage leaves next to nothing across 220 Ω from 3V3
  (about 4-6 mA through 47 Ω).
- **I2C pull-ups** are 2.2 kΩ, upstream (R14/R15) and on every mux channel
  (R2-R11), as on the socketed carrier since #810: at 400 kHz, Fast-mode's
  300 ns rise time allows 10 kΩ only below about 35 pF of bus. RESET's R16
  stays 10 kΩ.
- **LCSC numbers** are set on every SMD part: see
  [JLCPCB assembly](#jlcpcb-assembly).

## Layout

`hardware/carrier/board.toml` holds the placement, the fixed tracks, the net
classes, the pour and the silkscreen. The buck converter follows TI's layout
order: SW straight into L1, the input capacitors beside VIN, the output
capacitors on L1's output pad, the bootstrap capacitor along VBST's side and
straight down to the switch node at L1, the feedback divider beside FB with
its own sense track from the output capacitors.

Freerouting gives each net one track width, so a net class is the widest track every
pin on its nets accepts:

| Class | Nets | Track | Limited by |
|---|---|---|---|
| input_power | PACK_IN, VBAT, BUCK_SW | 0.8 mm | TPS563208 pads, 0.6 mm at 0.95 mm pitch |
| five_volt | +5V, XIAO_5V | 0.8 mm, 1.0/0.5 mm vias | none: the 0.8 mm track lands on the TB6612FNG's 0.4 mm pins, 0.202 mm from their neighbours |
| motor_power | MOT_* | 0.45 mm | TB6612FNG pads |
| head_power | HEAD*_XIAO_5V, HEAD*_GND | 0.5 mm | |
| head_signal | the heads' signals | 0.2 mm | the ribbon header's 0.65 mm between pads |
| logic_power | +3V3, BAT_5V | 0.35 mm | |
| signal | everything else | 0.25 mm | MAX98357A pads, 0.25 mm at 0.5 mm pitch |

Tracks laid down before routing (`[[tracks]]`, locked on the board):

- **Pack input**, 1.2 mm from the XT30 to Q1's drain, through the 1.65 mm
  slot between F1's pad 1 and the XT30's GND pin (a 3.5 mm rounded square),
  then Q1's source pads tied along their row and 1.5 mm into F1: it carries
  the whole robot's current. `carrier-measure path`/`resistance`: J3:2 to
  Q1:5 3.48 mm, ~1.53 mΩ; Q1:1 to F1:1 2.30 mm, ~0.53 mΩ.
- **Q1's gate**, 0.3 mm to R27.
- **Servo ground**, 0.8 mm on F.Cu from U6's GND pin 1 to the servo header
  J21:3, between R17 and R18 (R17 sits 0.6 mm north of the column pitch to
  make the gap). Routed, the servos' ground reached the plane through one
  0.25 mm track (seventh review, SF2).
- **Buck output node**, C13 to C14 to C20 to L1's output pad (1 mm, then 2 mm):
  the output capacitors on the inductor, which every 5 V load hangs off.
- **5V trunk**, 1.5 mm on F.Cu from L1's output pad west and north to C2, beside
  the TB6612FNG's VM pins and C16.
- **East 5V branch**, 1 mm from C20 to C7, then on to the LDO (U2) and up to
  the amplifier's ferrite (FB1).
- **Head 5V**, 1.2 mm on F.Cu from FB1 straight north to the USB / BAT jumper
  (JP1), with no via. The pack divider (R28, R29, C22) sits below J11 to leave it
  the lane beside C6.
  That makes PACK_SENSE, from the divider to the XIAO's ADC, 84 mm with 4 vias
  instead of 28 mm with 2; check it for noise in the next layout review.
- **Head ground**, on B.Cu under that feed: 1 mm from J18:1 to J14, then 1.2 mm
  south to the unbroken plane at y 30.5. It ties the pour round the ribbon's
  ground (J1:13, J15:1, J18:1) and J14 to the main plane.
- **5V sense**, 0.25 mm from C20 to the feedback divider's top (R12), east of
  the input capacitors, carrying no load current.
- **Bootstrap to switch node**, C12 straight down into L1, which leaves U10's
  GND pin room for a via of its own (`[fanout] own`).
- **Buck GND**, 0.4 mm from U10's GND pin, under the package between its pin
  rows, to input capacitor C11's GND pad: the input loop, TI's first layout rule.
- **U8 ground ties**, from the MAX98357A's GND pins (3, 11, 15) and GAIN_SLOT
  (2) straight across to its exposed pad. Pin 3 also takes a via of its own
  (`[fanout] own`), so the exposed pad's via is not the amplifier ground's
  only way to the plane.

GND is poured on both layers of the main board (each head's ground on its
head), and each region stops 1 mm or more short of a cut line (2.0 mm on the
vertical line, where it once cleared a centred mouse-bite slot). There is no 5 V pour:
the first layout poured 5 V on F.Cu above GND, which cut F.Cu GND into islands
around every chip in the power half and left their ground pads joined to the
B.Cu plane only through 0.19-0.25 mm tracks (the board had one GND via). Now
`[fanout]` puts a 0.6/0.3 mm via, on a 0.4 mm stub, beside every SMD pad of a
poured net after routing, outward from its part, wherever it clears
everything; the exposed pad takes its via in the pad. `route_board.py` fails
if a `required` pad (the buck, the motor driver's PGND and VM capacitors, the
amplifier's and the LDO's capacitors) finds no room; a logic chip's ground
pin or strap without one keeps its routed track. An `own` pad (U10's GND pin)
takes a via of its own even though its fixed track already reaches C11's
(and U8:3, beside the exposed pad's). A fanout stub is no wider than the
narrow side of its pad: from a 0.25 mm TQFN pin at 0.5 mm pitch a 0.4 mm
stub's end cap alone came 0.175 mm from the next pin. `[pour] stitch` adds a
GND via at each point of a 5 mm grid where both layers' pour holds one.
`[[route_keepouts]]` (router-only) keep B.Cu GND under the 5 V trunk except
for a gap where VBAT may cross it, keep GPB7's track off U9's pin 9, keep Freerouting off the B.Cu under U8's exposed-pad
via and out from under head 3's screw heads (H9, H10), and hold room for
U8:3's via.
The one beside U9's pin 9 is not proven yet: on this board that track was moved
10 µm by hand after routing, and no full route has been run with the keepout.
Freerouting necks tracks down to 0.15 mm at some
fine-pitch pads, so the `.kicad_pro` sets a 0.15 mm minimum track width (JLCPCB's
two-layer minimum is 0.127 mm).

```bash
just kicad::setup                                 # KiCad 10.0.6, Freerouting, Java 25
just robocar-integrated::carrier-board    # place, route, pour
just robocar-integrated::carrier-check    # every gate, then the stamp
```

## Files

| Path | What it is |
|---|---|
| [`hardware.toml`](hardware.toml) | Parts and nets; the join's input. Pin roles come from `../main/pin_config.h` |
| `hardware/carrier/board.toml` | Placement, keepouts, fixed tracks, net classes, pour, fanout, silkscreen |
| `hardware/carrier/robocar-integrated-carrier/` | The KiCad project. The `.kicad_sch` and both library tables are generated, the `.kicad_pcb` comes from `carrier-board`, and `.check.json` is the stamp `carrier-check` writes; the `.kicad_pro` is hand-kept, copied from the socketed carrier's, with the ERC change below and a 0.15 mm minimum track |
| `docs/reference/parts/*-tssop24.toml` and siblings | Registry entries for the bare chips, the inductor and the new connectors |
| `docs/reference/jlcpcb-rotations.toml` | JLCPCB's placement offset for every LCSC number, read by `carrier-fab` |

The `.kicad_pro` sets ERC's pin-conflict matrix to OK for an "Unspecified" pin
against any pin type but No-connect. KiCad's MAX98357A symbol types its exposed pad
(pin 17) Unspecified, so tying it to GND otherwise fails ERC (`--severity-all`)
against the ground net's power-input, passive and input pins. It is the only
Unspecified pin in the vendored library, so the change covers that pad and nothing
else. An ERC exclusion would be narrower
still, but KiCad matches one only against its own serialisation of the marker,
which `kicad-cli` cannot write.

Never edit the schematic in KiCad: `just kicad::check` fails on any difference from
what `hardware.toml` generates. Change `hardware.toml` and run:

```bash
just robocar-integrated::carrier-schematic
```

## Before ordering

Eight adversarial pre-fabrication reviews (`pcb-reviewer`, against the
datasheets and the routed board) have run. The first found the ground vias
missing and the issues fixed above; the later ones, of the placement and
tracks and of each round of fixes, found the power paths below. Every "After"
cell is `carrier-measure` or `carrier-review` output on the board as committed
now. The sixth and seventh reviews' rows (from S1 on, at the end) take their
"Before" from the board before the sixth review's fixes (origin/main at
83905f69), and the seventh's SF rows from the board the seventh review read.
Each is fixed in
`board.toml`, `hardware.toml` or `tools/kicad` and measured on the routed board
with layer-aware scripts (copper path length, vias, narrowest track):

| Finding | Before | After |
|---|---|---|
| B1: output capacitors not on L1 | L1 to C13: 75.1 mm, 2 vias, 0.45 mm | 4.6 mm, no via, 1 mm |
| B1: feedback sense | R12 on the amplifier branch | its own 0.25 mm track from C20, 26.9 mm, no load current |
| B2: pack input | J3 to F1 0.25 mm | J3:2 to Q1:5 3.48 mm at 1.2 mm, Q1:1 to F1:1 2.30 mm at 1.5 mm (N9) |
| M1: 5 V through one 0.8/0.4 mm via | LDO 67.6 mm, FB1 45.2 mm, 2 vias each; VM1 and the servos through the same via | LDO (U2:3) 19.02 mm, FB1 31.57 mm, 1 mm, no via; VM1 (U7:24) 41.21 mm, 0.4 mm at its narrowest, no via; the servos (J20:2, J21:2) 68.72 / 64.92 mm, 0.4 mm at their narrowest, two vias each; JP1 (the head cable's feed) 76.71 mm, 1 mm at its narrowest, no via, then 5.76 mm to D1. DC resistance: see the S4f row |
| M2: U10's GND pin had no via | nearest 4.3 mm, through C11 | its own, 1.11 mm away, centre to centre (`[fanout] own`) |
| m1: C18 to the amplifier's VDD | 18.4 mm, 2 vias | 2.2 mm |
| m2: C5 / C6 to their VCC pins | 9.5 mm / 11.7 mm, 2 vias | 4.93 mm / 2.99 mm, no via |
| m3: no capacitor at VM1 | C16, 11.6 mm away | C21, 1.87 mm |
| m5, S8: pour to the mouse-bite holes | 0.25 mm | 0.70 mm, every pour, while the board was a mouse-bite panel; now hand-sawn, with no holes |
| m6: EN guaranteed on | 7.2 V | 6.3 V (R26 36 kΩ) |
| S1: VBAT into the buck | one 0.6/0.3 mm via (input_power asks 1.0/0.5) | every VBAT via 1.0/0.5 mm |
| S3: vias inside SMD pads | 7 holes in 6 pads (U5:1, U6:4, U6:25, U7:3, U7:4, U7:10) | none but the exposed pad's |
| S4: VBAT under the feedback divider | 0.94 mm² over R12's FB pad | kept off B.Cu there (`[[route_keepouts]]`) |
| S5: 5 V setpoint | 4.98 V typical | 5.07 V typical (R12 56 kΩ); 4.94 V at VFB's minimum |
| S6: input capacitor nearest VIN | 100 nF | 10 µF (C11 and C10 swapped) |
| BL-2 (socketed carrier's review): the XIAO's 5V pad, its USB-C VBUS, on +5V with no diode | USB and the buck feed each other | D1 (B5819W) from +5V to a new XIAO_5V net on the ribbon's 5V conductors, as the balancebot carrier's D1 |
| S7: C15's GND to U7's GND pin | 20.6 mm | U7:18 to C16's GND pad and via on a fixed 0.3 mm track, 2.15 mm |
| S1: silkscreen lines under JLCPCB's 0.15 mm | thinnest 0.100 mm, 83 parts under 0.15 mm (`carrier-review`); Gerber apertures 0.100/0.120/0.127 mm | thinnest 0.150 mm; F.Silkscreen apertures 0.150, 0.160, 0.504 mm (`pcb/silk.py`, rebuilt) |
| S3: U8's ground to the plane | `cuts GND J3:1`: the via at (48.00, 49.00) alone cuts U8:2, 3, 11, 15, 17 | `cuts: none`; U8:3 takes its own via |
| S4a: top-left GND piece | 141.7 mm² tracks-only piece at J7:4; U5:12 no via within 2.5 mm | J7:4 and J11:2 on the main plane (`plane`), and U5:12 has a fixed via; no tracks-only piece of 5 mm² or more is left (0 plane flags) |
| S4b: B.Cu under the 5 V trunk | VBAT ran under it on B.Cu, x 24.76, y 55.79-69.05 | kept GND by `[[route_keepouts]]`; no VBAT under it, and one VBAT B.Cu run, (28.09, 51.48) to (20.73, 54.69), passes under C2's +5V pad just past the trunk's end |
| S4d: VBAT, F1:2 to U10:3 (`path`, `resistance`) | 39.98 mm, 2 vias, 0.600 mm narrowest, ~28.2 mΩ | 27.55 mm, 2 vias, 0.800 mm narrowest, ~16.9 mΩ |
| S4f: DC resistance from L1:2 (`resistance`) | D1 ~50.0 mΩ, J20:2 ~36.3, J21:2 ~34.0, U7:24 (VM1) ~15.9 | JP1:1 ~33.2 mΩ (76.71 mm, no via) and ~6.5 on from JP1:2 to D1, J20:2 ~36.0, J21:2 ~33.7, U7:24 ~19.5 (41.21 mm, no via, necked to 0.4 mm at the pins) |
| Head ground and +5V feed (#1315), on the board before this route | J1:13 in a 196.2 mm² tracks-only piece, ~19.5 mΩ from J3:1; J14:2 in one of 10.3 mm²; JP1:1 ~71.4 mΩ from L1:2, 123.70 mm and 3 vias | both on the main plane, J1:13 ~8.2 mΩ and J14:2 ~2.7 (0.1 mm raster, as the before figure); JP1:1 ~33.2 mΩ |
| N1, SF2: servo GND piece (J20:3, J21:3, C1:2) | 85.3 mm² tracks-only, joined through one 0.25 mm F.Cu track; J20:3 ~12.50 mΩ from J3:1 on the board the seventh review read | J21:3 tied to U6's GND pin 1 by a fixed 0.8 mm F.Cu track; J20:3 ~3.3 mΩ, J21:3 ~3.2, C1:2 ~4.3 from J3:1 |
| SF1: VBAT under L1 | 0.6 mm on B.Cu, (27.38, 69.38) to (37.71, 69.38) | the router keepout beside VBAT's input via stood 0.18 mm from an 0.8 mm track; VBAT no longer runs under L1 and is 0.8 mm throughout (S4d) |
| N-a: J11's GND to J3:1 | ~11.06 mΩ on the board the seventh review read (`resistance`) | ~3.0 mΩ from J11:2 and ~3.4 from J11:4, both on the main plane (J11 is 1x5 since #969, GND on 2 and 4) |
| N7: copper under head 3's M2 screw heads | H10 0.563 mm to HEAD3_MOTOR_STBY, H9 0.640 mm to HEAD3_UART0_TX (`clearance-to-holes`) | nearest copper to each is HEAD3_GND pour at 0.250 mm; no track within the 4 mm router keepout square round either |
| N9: reverse-polarity protection | none | Q1 DMP3018SFV between the XT30 and F1, gate to GND through R27 ([Design notes](#design-notes)) |

How S1 and S3 were fixed, since a gate now holds both: Freerouting treats
every via in the DSN as available to every net and drops to the 0.6/0.3 mm
signal via where a class's does not fit, so `route_board.py` grows each
undersized via to its class's size and DRC checks the fit. It also tells
Freerouting `(via_at_smd off)`, a fanout via now clears its own net's SMD pads
(U7:4's had landed in U7:3), and a route fails on any via left inside an SMD
pad but `[fanout] in_pad`.

Not changed: Freerouting still necks +5V to 0.6 mm on its way to J11 and to
0.4 mm at U7's VM pins (13, 14, 24). The servos' feed passes through that neck
at pins 13 and 14 (see below). R13's
ground goes to its own via on the B.Cu plane, not straight to U10's GND pin.
The amplifier's exposed-pad via stays open, not filled and capped (a paid
option on two layers; the MAX98357A dissipates about 0.2 W and its GND pins
also tie to the pad, so voids under it cost little). The y 77 saw
line has 1.00 mm to the GND pour and 1.06 mm to J3's courtyard
(`carrier-review`); the closest copper to any saw line is head 3's 5V track,
0.85 mm from the y 70.5 line: saw that one on the head 2 side.

Still open:

- **Measure one motor channel's stall current first** (both wheels of one side
  held, 5 V, full duty; see the current budget above). Above 1.2 A the driver or
  its supply has to change, and with it the layout.
- FB1 (C14709) has no checked placement rotation, so `carrier-fab` refuses to
  export. Run `kicad.lcsc_rotation` for it where LCSC is reachable
  ([Placement rotation](#placement-rotation)).
- The +5V feed to the servos goes through two 1.0/0.5 mm vias in series,
  (16.75, 42.12) and (9.80, 39.12) (`cuts`). The head cable and J11 no longer
  share them.
- F1 (3 A hold) derates to about 2.55 A at 40 °C and 2.28 A at 50 °C
  (BSMD1812 datasheet), under the 2.4-3.1 A input at a 3 A load. The
  BSMD1812-400-16V (C47263807, 4 A hold) fits the same pads, but trips only at
  8 A, and VBAT is 0.8 mm: about 225 °C over ambient at 8 A by IPC-2221,
  against about 117 °C at the present part's 6 A. The socketed carrier went to
  2 mm tracks with its 4 A fuse. Choose the fuse and VBAT's width together.
- For the next route (eighth review; none needs a re-route by itself):
  - a fixed 1 mm +5V track from C2 to C21, so the servos' current does not pass
    U7's pins 13 and 14;
  - a fixed 3V3 spine and 10 µF near U6. U2 to U6 is 154 mm through single
    0.6/0.3 mm vias, about 230 mΩ (118.6 mm before this route).
- Measure U10's case temperature at 2 A. At 3 A its conduction loss alone is
  about 0.75 W, 70 °C over ambient at TI's 92.6 °C/W.
- Bench-test a 0.2-2 A load step on 5 V with the tantalums fitted.
- Fit the pack's 2S protection board (BMS) and charge it with a 2S charger.
- Check the stock of R12 (C17756), the inductor and the MCP23017.
- Get a live JLCPCB quote for 2 and 5 assembled boards (upload the zip, the
  BOM and the CPL), check the placement preview part by part against
  [the rotation table](#placement-rotation), and record the quote here.
- Quote the bare and assembled board (hand-sawn, one design) and record the
  prices under [Panel: hand-saw](#panel-hand-saw).
