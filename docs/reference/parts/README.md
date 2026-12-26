# Parts registry

One TOML file per physical part a carrier PCB can mount. A project's
`hardware.toml` names an entry with `part = "<slug>"` (the file stem), on a
`[parts.<id>]` table or on `[source]` for the MCU. `tools/kicad` reads the
entry to turn the pin names `hardware.toml` uses, such as a breakout's
silkscreen names (`drv_left.STEP`, `imu.SDA`), into a KiCad symbol, a footprint
and symbol pin numbers. The result is the carrier netlist
(`PYTHONPATH=tools python3 -m kicad.netlist <project>`).

Two parts on the same connector can need two entries. The pin-*name* map
belongs to the module on the cable, not to the connector, so the LM2596 lead
and the stepper lead are separate entries on the same JST-XH 4.

## Format

```toml
[part]
name        = "..."                # required, display
source      = "..."                # required: where the pin order came from
symbol      = "Lib:Name"           # required; vendored under tools/kicad/lib/
footprint   = "Lib:Name"           # required; vendored
value       = "..."                # optional default Value
lcsc        = "C123"               # optional default LCSC (JLCPCB) number
buy         = "aliexpress:123"     # optional default hand-assembly source (below)
tariff      = { code = "8533", origin = "CN", basis = "guessed" }  # optional (below)
no_connect  = ["FAULT"]            # optional: pin names allowed to stay unconnected
pin_numbers = "board-dip-ccw"      # optional; replaces [pins] (MCU sockets)

[pins]                             # pin name -> symbol pin number(s): int, str or list
GND = [1, 7]

[perfboard]                        # optional; the perfboard layout's stand-in
footprint = "Lib:Name"             # through-hole stand-in; default: [part] footprint
value     = "..."                  # default: the instance's value
height    = "low"                  # "low" | "raised" | "tall"; default "low"
body      = [x0, y0, x1, y1]       # outline in holes from pin 1; default: F.CrtYd box

[stock]                            # optional; how kicad.stock finds it in the inventory
mpn      = "ZXMP4A16GTA"           # a branded part, or, for a generic part:
category = "capacitor"             #   an inventory category (parts-stock schema v1)
package  = "0805"                  #   and the package
needs    = ["voltage"]             # optional: specs an item must state to count
```

A `hardware.toml` instance can override `value`, `lcsc` and `buy`. Without a
`value` anywhere, the instance's `name` is used.

## Where a part comes from

`lcsc` and `buy` are two separate facts. `lcsc` says JLCPCB can place the
part. `buy` says where it is bought or held for hand assembly:
`aliexpress:<listing id>`, `lcsc:C<n>` (loose parts from LCSC) or
`owned:<what>`. For a socketed module, `buy` names what is soldered to the
board (the headers or connector), not the module fitted later. Put a value- or
variant-specific source (a resistor's value, a capacitor's rating) on the
instance, with the variant in a comment.

Every part in a carrier's BOM needs at least one of the two:
`PYTHONPATH=tools python3 -m kicad.sourcing` (`just kicad::sourcing`, run by
`carrier-check.yml`) fails on a part with neither, and lists the parts with only
`lcsc`, which a hand-built board must leave to JLCPCB or an LCSC order.
`.claude/rules/part-sourcing.md` says how to choose a part with a source.

Every LCSC number, here or on an instance, needs a checked JLCPCB placement
rotation for its footprint in
[`../jlcpcb-rotations.toml`](../jlcpcb-rotations.toml): `kicad.fab` refuses to
write a CPL without one, and `test_jlc` fails on any LCSC number in use that
has none. `PYTHONPATH=tools python3 -m kicad.lcsc_rotation <C123> <Lib:Name>`
derives the entry. `just kicad::parts` asks JLCPCB whether each number in use
is basic, preferred or extended, in stock and orderable (`kicad.lcsc`).

`pin_numbers = "board-dip-ccw"` takes the numbers from the part's board page
under `docs/reference/boards/`: the MCU's `[source] board`, or the part's own
`board`. The page's Side/Pos columns give the number, counter-clockwise like a
DIP. Side L position *n* is pin *n*, and Side R position *n* is pin 2N+1−*n*,
where N is the number of pads per side. A pad whose row has a GPIO may stay off
every net, as a spare I/O. A power pad (5V, GND, 3V3) must be on a rail.

## Tariff code and origin

`tariff` says which customs goods item a part belongs to. EU duty on a small
parcel is counted per goods item: lines with the same code **and** origin
(PRD-016 R1). It describes what `buy` or `lcsc` delivers, so a socketed module's
entry carries the code of the header strips or connector, not the module's.

- `code`: the HS code, 6 digits. A guess may stop at the 4-digit heading.
- `origin`: the two-letter country code.
- `basis`: `declared` when the code was read off a customs invoice, else `guessed`.

Every code here is `guessed` so far, from PRD-016's open question 1: 8533
resistors, 8541 diodes, LEDs and transistors, 8536 connectors, and origin CN. The
other entries have none. The four codes JLCPCB's invoice declared (392690,
950300, 853400, 902300) are for cases, a bare PCB and an assembled one, which are not parts
in this registry; they are in the `jlcpcb-order` skill § 4.

## Whether a part is already on hand

`[stock]` links an entry to Lauri's parts inventory, the separate `parts-stock`
tree of TOML files (schema v1, `items/<category>/<slug>.toml`). Give exactly
one form:

- `mpn` for a branded part, the full ordering code (`ZXMP4A16GTA`,
  `TPS563208DDCR`). An inventory item matches only by its own `mpn`, exact and
  case-insensitive; a sister part is never counted.
- `category` and `package` for a generic part (resistors, capacitors). The
  item's category and package must be equal, and the instance value's first
  word must equal the item's `[specs] value` or one of a kit's `[[contents]]`
  values, after normalising (`100n` = `100nF` = `0.1 µF`, `10k` = `10kΩ`,
  `4k7` = `4.7k`). A voltage in the instance value (`100uF 35V`) needs an item
  rated at least that. `category` is one of the inventory's categories,
  copied into `registry.STOCK_CATEGORIES` from `parts-stock/inv/schema.py`.

`needs` lists the `[specs]` names an item must state for the part to count as
on hand. A kit whose voltage is under `[specs] unknown` is reported as "rating
unknown", not on hand.

Pieces bought on an order that has not arrived are incoming, never on hand: an
item's `[[sources]]` `qty` whose `order` file (`orders/<shop>/<date>-<id>.toml`)
has `status` `placed` or `shipped`, the rule `parts-stock`'s own
`Store.incoming` applies. The report shows them beside the status ("x0 on hand,
+100 incoming (enough for 100 board(s) once delivered)") without changing it.

`just kicad::stock <project> [--boards N] [--inventory PATH]` prints each BOM
line as on hand, rating unknown, short, none (with its `buy`/`lcsc` route) or
no stock key, and lists near matches (same category and package, or an mpn
sharing its first four characters) that it does not count. The inventory
defaults to `$INVENTORY_DIR`, else `../parts-stock` beside the main checkout.
It is a local report and exits 0; CI does not run it. Replacing a part with a
near match is a datasheet decision: the `part-substitution` skill.

## Where a pin order comes from

`source` must say where the pin order came from: a vendor board file, the KiCad
library, the fitted part's silkscreen (`gy-521`), or memory plus the issue that
tracks checking it.
A recalled pin order reads exactly like a checked one. For a breakout, take it
from the vendor's board file, as
[`.claude/rules/board-layout-from-vendor-files.md`](../../../.claude/rules/board-layout-from-vendor-files.md)
explains. A part with a vendor-sourced board page should derive its entry from
that page, as the XIAO socket does with `pin_numbers`. The robocar carrier will
do the same with its breakout pages (follow-up to #750).

## What `tools/kicad` checks

`tools/kicad/registry.py` validates every entry against the vendored library,
in the unit tests and in CI:

- unknown tables and keys are rejected;
- `symbol`, `footprint` and `[perfboard] footprint` resolve under
  `tools/kicad/lib/`; vendor a new one with `just kicad::vendor`;
- every symbol pin number is mapped exactly once, and is a pad of both
  footprints;
- a `[pins]` name that is also a symbol pin's name maps to that pin;
- the symbol has one unit and no De Morgan body, and no hidden `power_in` pins;
- every `no_connect` name is a pin, and a `no_connect`-type symbol pin is listed;
- **polarity**: every `"+"`/`"-"`, `"K"`/`"A"` on a part with a `"K"`, and
  `"G"`/`"D"`/`"S"` on a part with all three (a MOSFET), is proved. The proof is the symbol's own pin name (`D_Schottky` names K and A),
  the footprint's silkscreen (the XT30 prints "−" beside pad 1), or a pinned
  convention in `registry.CONVENTIONS` (`C_Polarized` pin 1 is "+"). An
  unproved pin fails. A reversed electrolytic or diode would otherwise agree
  with the netlist, the board and DRC alike.

`tools/kicad/test_registry.py` holds a failing mutation for each rule.
