# Battery Charging and BMS Modules for 2S and 3S Packs

Which USB-C charger board and which protection board (BMS) suit the robots'
18650 packs. Checked 2026-12-31 and 2027-01-01 against the datasheets linked
below. Nothing here has been measured on a board.

The split between pack, carrier and charger is decided in
[ADR-038](../decisions/ADR-038-carrier-power-architecture.md); this page only
covers picking the modules.

| Label | Meaning |
|-------|---------|
| **datasheet** | Read from the manufacturer's PDF, often a distributor's copy |
| **listing** | Stated by an AliExpress listing or a reseller |
| **estimate** | Calculated here, with the assumption given |
| **unverified** | No primary source found |

## Picks

| Pack | Charger | BMS |
|------|---------|-----|
| Robocar, 2S | The r2 carrier has its own ([BQ25887 block](blocks/bq25887-2s-usb-charger.toml)). Without that carrier: an IP2326 board built for 2S | 2S, a version sold as balancing |
| Balancebot, 3S, charged off the robot | An IP2326 board built for 3S | 3S, a version sold as balancing. **Required**: neither the IP2326 nor the IP2363 balances a 3S pack |
| Packs with cells in parallel, or cells rated for the current | An IP2363 board, 2S to 5S | As above |

The IP2363 is the faster charger, and too fast for some single-string packs: see
[Charge current](#charge-current). Balancebot may still move to 4S (#1273),
which the IP2326 cannot charge.

## A charger is not a BMS

- The **BMS** is wired to every cell and cuts the pack off on over-charge,
  over-discharge and over-current. It stays on the pack.
- The **charger** sees the whole pack and stops at the pack voltage. "BMS" in a
  charger listing's title does not mean it protects cells.
- **Balancing is a separate feature of each.** Listings sell the same BMS in
  balancing and non-balancing versions ("Balance" against "Standard" or
  "Enhance"), at almost the same price. (listing)

Put the power switch after the BMS and charge with it off. None of the modules
here has a power path, so a running robot takes part of the charge current and
the charger may never see the current fall to its stop threshold.

## Charger ICs

| IC | Cells | Power | Converter | Balancing | Direction | Standby from pack |
|----|-------|-------|-----------|-----------|-----------|-------------------|
| IP2326 | 2S, 3S | 15 W | Boost, FETs inside | **2S only**, under 40 mA | Charge | not read |
| IP2363 | 2S–5S | 20 or 30 W | Buck-boost, external FETs | none mentioned | Charge | 5 µA typ |
| IP2366 | 2S–6S | 140 W | Buck-boost, external FETs | none mentioned | Both | 5 µA typ |
| IP2368 | 2S–5S (`_BZ`: 2S–6S) | 100 W | Buck-boost, external FETs | none mentioned | Both | about 180 µA |
| IP2369 | 2S–6S | 45 W | Buck-boost, power FETs inside | none mentioned | Both | 100 µA |

All figures: datasheet, in the revisions under [Sources](#sources).

- **The IP2326 is a 15 W part.** Listings quote up to 19 W at 9 V. Its input
  request over D+/D− is 5.4–7 V for 2S and 7–9 V for 3S; the datasheet names no
  fast-charge protocol, so "QC" and "PD" are listing claims.
- **Bidirectional parts** (IP2366, IP2368, IP2369) can also feed a USB device
  from the pack. The robots do not need that.
- **Battery telemetry over I2C** is not unique to the IP2366: the IP2368's I2C
  variant and the IP2369 also have a 14-bit ADC. On the IP2366 and IP2368 it is
  a separate part variant, so a generic module may lack it. No state-of-charge
  register was confirmed.

### Setting the cell count

A charger set for too many cells overcharges the pack until the BMS cuts it
off. Measure the board's output limit before connecting cells.

The cell-count resistor is **one step different on the IP2368** from its
relatives, so a value copied from one board to the other selects one cell too
many or too few:

| Cells | IP2363, IP2366, IP2369 (datasheet) | IP2368 (listing; 3S confirmed by the datasheet's example) |
|-------|------------------------------------|-----------------------------------------------------------|
| 2S | 3.6 kΩ | 6.2 kΩ |
| 3S | 6.2 kΩ | 9.1 kΩ |
| 4S | 9.1 kΩ | 13 kΩ |
| 5S | 13 kΩ | 18 kΩ |
| 6S | 18 kΩ (not IP2363) | 27 kΩ |

- The IP2326 takes its count from `CON_SEL`: open is 2S, 1 kΩ to ground is 3S.
  (datasheet) Boards are sold preset, so buy the right variant.
- IP2368 boards are sold preset for 3S, 4S or 5S. The chip itself supports 2S.
- The "30W 2S–5S" boards carry an IP2363 and a four-way DIP switch for the
  count. Remove power before changing it. (listing)

### Charge current

An NCR18650B is rated for 0.5C, 1.625 A, per cell in parallel
([datasheet](https://files.batteryjunction.com/frontend/files/Panasonic-NCR18650B.pdf)).
Use the fitted cells' own datasheet; the robots' cells are not recorded here.

- **IP2326:** set by a resistor, 0.5–1.5 A. (datasheet)
- **IP2363:** set by input power, not by battery current. `PSET` selects 30 W
  (13 kΩ) or 20 W (6.2 kΩ) for 4.2 V cells. (datasheet)

Estimated IP2363 current at 90 % efficiency and nominal pack voltage:

| Input power | 2S (7.4 V) | 3S (11.1 V) |
|-------------|------------|-------------|
| 30 W | 3.6 A | 2.4 A |
| 20 W | 2.4 A | 1.6 A |
| 15 W (5 V, 3 A source) | 1.8 A | 1.2 A |

So one string of NCR18650B is over its rating on 2S at every setting, and on 3S
needs the 20 W setting or a 5 V source. The full 30 W needs a 20 V source.

### Thermistor

- **IP2363, IP2366, IP2368, IP2369:** 10 kΩ NTC taped to the cells. On the
  IP2363, fit 10 kΩ to ground if it is unused. (datasheet)
- **IP2326:** different thresholds, and 51 kΩ to ground if unused. Do not fit a
  10 kΩ NTC without working out its trip temperatures. (datasheet)

## BMS boards

| Board | Current | Over-charge | Over-discharge | Balance current |
|-------|---------|-------------|----------------|-----------------|
| HX-2S-JH20 (2S) | 20 A | 4.28 V | 2.9 V | 110 mA |
| HX-3S-FL25A-A (3S) | 25 A | 4.25–4.35 V ± 0.05 V | 2.3–2.7 V or 2.3–3.0 V ± 0.05 V | 40–50 mA |

All figures: listing or reseller. Measure the thresholds of the board you
receive, and record robocar's on #1305.

- **Over-charge has to sit above the charger's highest voltage**, or the BMS
  ends the charge instead. The robocar carrier's charger can reach 4.221 V per
  cell ([block](blocks/bq25887-2s-usb-charger.toml)). At the bottom of its
  tolerance the HX-3S board trips at 4.20 V, the normal full-charge voltage.
- **Over-discharge has to sit below the firmware cutoff**, so the BMS stays the
  backup (ADR-038). Robocar's is 6.6 V, 3.3 V per cell.
- **10–25 A is enough.** The carriers' input fuses hold 3 A (balancebot) and
  4 A (robocar). The 40 A and 60 A boards only add size.
- **2S versions of the 3S/4S boards exist**; each board is fixed to its cell
  count. (listing)

## Running while charging

This needs a power-path charger on a custom board, not a module:

| Part | Cells | Current | Notes (datasheet or product page) |
|------|-------|---------|-----------------------------------|
| MAX77960B / MAX77961B | 2S, 3S | 3 A / 6 A | FETs inside, 97 % peak, Smart Power Selector |
| MP2650 | 2S–4S | 5 A | FETs inside, NVDC, I2C, ADC |
| MP2760 | **1S–4S** | 6 A | NVDC with an external battery FET, I2C, ADC, JEITA |

## Parts that are not chargers for this job

- **SW3518:** a 5 A converter from a battery to USB. **SW2303:** only a USB
  protocol controller, with no converter.
- **IP5389:** a 100 W, 2S–5S power-bank chip with several ports.
- **SC8815:** a charger that needs a host to configure it over I2C, and powers
  up set for 1S. **SC8802:** a controller for external FETs; its brief does not
  mention I2C.
- **CH224K:** a USB-PD trigger that asks for 5, 9, 12, 15 or 20 V. It feeds a
  charger but does not charge.

## Unverified

- **IP2336:** no datasheet found. Listings describe a 2S bidirectional part. A
  related IP2336H is described as 2S–6S, 18 W. The 22.5 W figure and the pairing
  with a CM1325 protection chip have no source.
- **"2S 3S 15W Type-C BMS Balanced" boards:** the chip is not identified. If it
  is an IP2326, "balanced" is only true at 2S.
- **Balance current and thresholds** of any BMS above: no datasheet, only
  sellers' figures.

## Sources

| Part | Revision read |
|------|---------------|
| IP2326 | [V1.11](https://www.laskakit.cz/user/related_files/ip2326-datasheet.pdf); module notes at [done.land](https://done.land/components/power/powersupplies/battery/chargers/charge/powermanagementics/ip2326/) |
| IP2363 | [V1.00, 2023-04](https://www.chipsourcetek.com/DataSheet/IP2363.pdf) |
| IP2366 | V1.20, 2024-09 |
| IP2368 | [V1.40, 2023](https://energo-shop.com/content/files/ip2368-datasheet-8175550.pdf) |
| IP2369 | V1.10, 2024-03. V1.21 and V1.27 exist and were not read |
| IP5389 | V1.2, 2021 |
| SC8815, SC8802 | 2017 datasheet; 2016 brief |
| MAX77960B / MAX77961B | Rev 0, 2021-06 |
| MP2760, MP2650 | Rev 1.2, 2023; distributor product page |
| HX-2S-JH20 | AliExpress listing 1005005994370774 |
| HX-3S-FL25A-A | [makerbazar.in](https://makerbazar.in/products/12-6v-bms-3s-25a-18650-lithium-battery-protection-board), [elektroda.com](https://www.elektroda.com/rtvforum/topic3470330.html), AliExpress listing 1005007021865944 |
| IP2363 DIP-switch board | AliExpress listing 1005009111898944 |
