# Calibration Coupon: Print, Measure, Record

The coupon replaces the estimated fits in [`fits.py`](fits.py) with measured
ones, one process at a time ([ADR-035](../../docs/decisions/ADR-035-printed-part-dimension-standard.md),
issue #1050). Do not adjust the model to hit a size: every reading is the size
**as drawn**, so the printer's error is already in it.

## Print

```sh
just cadstd::coupon fdm   # or sla, mjf; writes STL and STEP to tools/cadstd/output/
```

One plate (79.5 x 20.5 x 5 mm) and one peg per process, both from the same print or order.

| Process | Where | Material | Settings |
|---|---|---|---|
| `fdm` | at home | the PLA or PETG used for real parts | 0.4 mm nozzle, the usual profile and hole compensation, scale 100 %, no supports. Plate flat, peg standing on its wide grip |
| `sla` | JLC3DP | 9600 resin, as the carrier cases | as uploaded |
| `mjf` | JLC3DP | PA12-HP dyed black, as the pan-tilt | as uploaded |

Have ready: calipers, an M3 x 10 machine screw and nut, an M3 and an M2 screw of
the kind the real parts use, and the M2 and M3 heat-set inserts.
Clean off strings, supports and loose powder. Do not sand or ream anything.

## Which hole is which

Lay the plate with the nut pocket's hexagon facing up and the cut corner at the
front left. The front row is F1 to F8, left to right; the back row is B1 to B8.
Where a cell says "none", the plate is solid there.

## 1. Front row: the fits

Push the peg in from the top. Start at F1 and note the **first** hole where
each line is true.

- **close**: goes in with a light tap or firm push, and does not wobble.
- **slide**: goes in and out by hand, without force.
- **running**: turns freely by its grip, with no drag anywhere in a full turn.

| Hole | Drawn diameter (mm) | Gap per side (mm) |
|---|---|---|
| F1 | 4.1 | 0.05 |
| F2 | 4.2 | 0.10 |
| F3 | 4.3 | 0.15 |
| F4 | 4.4 | 0.20 |
| F5 | 4.6 | 0.30 |
| F6 | 4.8 | 0.40 |
| F7 | 5.0 | 0.50 |
| F8 | 5.2 | 0.60 |

If even F8 drags, write "over 0.6".

## 2. Back row: the hardware

| Hole | `fdm` | `sla` | `mjf` | Passes when |
|---|---|---|---|---|
| B1 | M3 clearance | M3 clearance | M3 clearance | the M3 screw drops through |
| B2 | M3 slot | M3 slot | M3 slot | the screw drops through and slides about 1 mm along |
| B3 | M3 pilot 2.5 | M3 pilot 2.5 | M3 pilot 2.5 | the screw cuts a thread and its head tightens down on the plate, with no crack and no stripping |
| B4 | M2 pilot 1.6 | M2 pilot 1.6 | M2 pilot 1.6 | the same with the M2 screw |
| B5 | M2 pilot 1.8 | M2 pilot 1.8 | M2 pilot 1.8 | the same; try it whatever B4 did |
| B6 | M3 nut pocket | M3 nut pocket | M3 nut pocket | the nut goes in by finger and does not turn when the screw, put in from below, is tightened |
| B7 | M3 insert 4.0 | none | M2 insert 3.2 | the insert goes in straight with the iron and holds a tightened screw |
| B8 | none | none | M3 insert 4.2 | the same |

The pilots go right through, so the head seats whatever the screw's length. The
cases' own pilots are blind, so check those for uncured resin before driving a screw.

In `mjf`, tap B3 and B4 first if the real part will be tapped, and note which you did.

## 3. Calipers

- Plate length (drawn 79.5) and width (20.5).
- Peg shank diameter (4.0), at two places a quarter turn apart.

These set no value. They tell a scale error from a hole error: if the length is
off by more than 0.3 mm, fix the scale and print again before using the rest.

## Write it down

| Reading | `fdm` | `sla` | `mjf` | Sets |
|---|---|---|---|---|
| close, gap | | | | `fits.PROCESSES[...]` `close` (now 0.15) |
| slide, gap | | | | the same, `slide` (now 0.3) |
| running, gap | | | | the same, `running` (now 0.5). For `mjf` it also settles 0.5 or 0.6 in ADR-035, and the limit for `near_misses` in `mechanism::check` |
| B1, B2 pass? | | | | `fasteners.M3.clearance` (3.4), `grid.FLOAT` (0.5) |
| B3 pass? | | | | `fasteners.M3.pilot` (2.5) |
| B4 or B5 better? | | | | `fasteners.M2.pilot` (1.6). It is shared by all processes, so if only one needs 1.8, `fits.Process` needs a pilot of its own, as it has for inserts |
| B6 pass? | | | | a check on `close`: the pocket is the nut plus the current value |
| B7, B8 pass? | | | | `inserts` in `fits.PROCESSES[...]` |
| length, width, peg | | | | nothing; a scale check |
| date, material, printer or order | | | | `source` of each value set |

Post the filled column as a comment on #1050. Whoever enters it sets
`measured=True` with the date in `source`, updates the pins in
[`test_cadstd.py`](test_cadstd.py), and lists the committed parts that move
(`just mechanism::check`, `just enclosure::gen`).
