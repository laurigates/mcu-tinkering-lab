# Balancebot board mount

A printed plate that holds the carrier by all four of its M3 holes and bolts to
the chassis deck, so a fall cannot shift the board and the IMU on it
([#1268](https://github.com/laurigates/mcu-tinkering-lab/issues/1268)).

![Parts](output/showcase/parts.png)

It fits the delivered boards (commit 8d18cd8d) and rev3: both have the holes
82 × 54 mm apart on a 90 × 62 mm outline. `design.py` reads them from the
committed layout.

**Not printed yet, and the deck is not measured.** The plate below is the
version for an unknown deck.

| | |
|---|---|
| Size | 94 × 66 × 9 mm, 27 cm³ |
| Board underside | 9 mm above the deck |
| MPU6050 | about 21–24 mm above the deck (estimate: header 8.5, pin plastic 2.5, module 1.6 mm) |
| Board joint | four M3 × 10 screws from above into nuts held in the plate's underside |
| Deck joint | at least four M3 bolts, heads and washers recessed under the board |

## Two ways to fix it to the deck

1. **Drill the deck, using the plate as the template (default).** Use the four
   outer round holes, 60 × 40 mm. The other round holes are spares for when
   something is in the way. Nothing needs measuring first.
2. **Use holes the deck already has.** Measure their centres from the board's
   centre and list them in `DECK_HOLES` in `design.py` as (right, forward), then
   rebuild. They replace the grid holes and slots. A hole that would hit a board
   screw or the plate's edge is refused with the reason.

**Solder tails over the bolts.** A bolt's head reaches to 3.8 mm below the board,
so a longer tail above it touches metal, and a head under two pins can short
them. Trim the tails over every bolt you fit:

| Bolt at (right, forward) | Under it |
|---|---|
| (±30, −20), (−30, 20), (30, 20) | nothing on the delivered board; on rev3, J6's 5V pin is over (−30, 20) |
| (−10, 20) | the XIAO's D1 and D2 pins |
| (10, 20) | the XIAO's 3V3 and GND pins, both over one head |
| (±10, −20) | nothing within the head |
| any slot | motor driver, XIAO or IMU pins, depending on where the bolt sits: VBAT, 3V3 and GND are among them |

The slots take existing holes that happen to line up. They run along the axle,
never fore and aft, so a fall pushes a bolt against the slot's wall and not
along it. Do not rely on slots alone: use at least two round holes, which also
stop the plate from moving sideways.

## Measure

| What | Setting | If it is wrong |
|---|---|---|
| Deck hole centres, only for way 2 | `DECK_HOLES` | the bolts do not line up |
| Deck thickness | `DECK_T`, 4.0 (estimate) | only the deck bolt's length changes |
| Longest solder tail or wire under the board | `TAIL`, 3.0 (estimate) | above 3.8 mm it can touch a deck bolt's head (see the table above): trim it, or set `STANDOFF = 6.0`, which takes M3 × 12 board screws |
| Free deck area round the board | plate is 94 × 66 mm | the plate does not fit |
| Free space under the deck at each bolt | none | no room for the nut |
| Axle height against the deck's top | none | the IMU should sit at axle height ([WIRING.md](../../WIRING.md)); this plate can only raise it |

## Print

- `mount_plate.stl`, flat side down, no supports. The nut pockets' roofs are
  stepped so that they bridge.
- PETG, 0.2 mm layers, 4 or more walls, 40 % infill or more. PLA is stiff
  enough, but softens at about 55–60 °C and creeps more under a tight screw.
- Try an M3 nut in a pocket first. The fits are ADR-035's estimates until the
  coupon is measured (#1050).

## Fit

Parts: 4 M3 × 10 button heads, 4 M3 nuts, and for the deck 4 M3 bolts (× 12 for
a 4 mm deck), 8 M3 washers and 4 M3 nyloc nuts.

1. Press the four plain nuts into the underside. Bolt the plate to the deck.
   The nuts cannot fall out after that.
2. Put the board on the bosses, FWD mark forward, and drive the four screws
   from above. No washers under the heads: they cost thread in the nut.
3. Check that the screws stop short of the deck. A longer screw lifts the plate.
4. Tighten the screws again after a day, since the plastic settles. If they
   work loose, put threadlocker on the nut only.

Then calibrate, since the board's angle has changed: with the robot still, `cal`
until `stat` shows `gyro cal: ok`, then `trim capture` and `save`. The mount is
proven when the robot has fallen both ways and neither the board nor the trim
has moved (bench queue #1293).

## Rebuild and check

```sh
just mechanism::build packages/robotics/balancebot/hardware/mount      # STEP + STL
just balancebot::mount-test                                            # layout, limits, STEP and STL are current
just mechanism::check packages/robotics/balancebot/hardware/mount      # clashes, walls, grid
just mechanism::showcase packages/robotics/balancebot/hardware/mount   # renders
```

`output/check.json`: no clashes with the slotted bolts at both ends and the
middle of their slots, nothing excused, thinnest wall 2.3 mm (the bosses).
