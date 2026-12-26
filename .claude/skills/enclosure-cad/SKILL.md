---
name: enclosure-cad
description: Generate, check, render and quote 3D-printed cases for the KiCad carriers with tools/enclosure (build123d), and the traps that read as success. Use when adding a case for a board, changing tools/enclosure or an enclosure.toml, rendering a board in its case, or pricing cases at JLC3DP.
argument-hint: <project path, e.g. packages/robotics/balancebot>
allowed-tools: Bash, Read, Grep, Glob, Edit, Write
---

# Carrier Cases: build123d From the Committed Board

`tools/enclosure` is a uv project (build123d 0.13.0, Python 3.14.8) that
builds two cases for each piece of a carrier board: an open **tray** and a
closed **box** with lid. It reads the board, never a second copy of it.

| Fact | Source |
|---|---|
| Footprint positions, courtyards, mounting holes, board thickness | the committed `.kicad_pcb`, through the stdlib `kicad.sexpr` reader |
| Part heights and pin depth under the board | a `kicad-cli pcb export step` of that board |
| Heights of parts with no 3D model | the project's `hardware/enclosure/enclosure.toml` `[heights]`, each with a `source` |
| Pieces, wall openings, lid windows, vents, chassis tabs | `enclosure.toml` `[[pieces]]` |

```sh
just enclosure::test                 # pytest: synthetic pieces + the balancebot board (CI: test.yml Python Suites)
just enclosure::gen <project> ...    # STEP/STL/3MF per piece and style, report.json
just enclosure::render <project>     # isometric line drawings (SVG/PNG)
just enclosure::assembly <project>   # Blender renders: the populated board in each case
just enclosure::sequence <project>   # VTK video of each assembly motion gen found
```

## The design (2026-10-23, lid 2026-10-31)

Its sizes (pilots, clearances, `LIP_FIT`, `MIN_WALL`) come from `tools/cadstd`
as its `sla` process (ADR-035); change them there, where `test_cadstd.py`
pins the values the cases were built with.

- The board screws onto short solid standoffs: a self-tapping screw into a
  blind pilot hole (M3 2.5 mm, M2 1.6 mm), `min_standoff` 4 mm of thread.
  Resin takes a thread; it does not take a heat-set insert.
- The case bolts to the chassis through two floor tabs (M3 clearance), or
  none: `mount = "none"` (a piece held some other way). The bolts are the
  fewest 10 mm grid pitches apart that fit the case (`case.chassis_holes`,
  ADR-035), and the east hole is slotted ±0.5 mm along the joint, so any grid
  plate takes them: 110 mm on the balancebot, 120 robocar, 80 integrated.
- `vents = [...]` on a piece names the parts that run hot. The box lid gets
  3 mm slots with 2 mm ribs over each one's courtyard and 2 mm round it,
  clear of the lip, the lid tabs and the lid windows (`case.vents`). `gen`
  stops when less than 20 % of a named part's courtyard is open (parts
  named earlier get their slots first, so put small ones first), or when the box has no cable
  window to let air in, and `report.json` gives both open areas (`airflow`).
  The areas are geometry, not a thermal result: see "Heat". The tray is open.
- The box lid hangs four tabs inside the walls, two on each long side, and an
  M3 x 6 self-tapping screw goes through each wall into its tab from outside
  (`case.lid_tabs`, 2026-10-31, #903). Nothing in the base stands over the
  board, so it drops in and every board screw is driven before the lid goes
  on. A tab is 4 mm thick (`MIN_THREAD` of thread), 8 mm wide and hangs
  6.95 mm under the lid. Positions keep off the cable windows and sit as near
  the quarter points as the parts under them allow; when the windows leave a
  long side no room, the tabs go on the short sides (robocar head 1). The box
  grows taller only when no pair of positions clears its parts. The corner
  lid bosses of 2026-10-23 are gone (trap 0).
- Box cable windows close 1 mm above the connector plus a mated plug
  (`plug`, 6 mm), with `MIN_WALL` above; the tray's low walls keep open
  notches. A back-side connector's window is below the board. A window is cut
  in the wall nearest the connector unless the piece's `sides` names another
  (`sides = { J22 = "east" }`); two windows less than `MIN_WALL` apart are
  joined; `window_below` under `[heights]` takes one below the board's top, for
  a plug thicker than its receptacle (USB-C).

## Heat

- **The case resin softens at about 50–65 °C.** JLC3DP's blog gives a heat
  deflection temperature (0.45 MPa) of 50–60 °C for standard resin, 55–65
  for ABS-like and 58–69 for its Black Resin; MJF PA12 is about 175 °C
  (`docs/reference/jlc-blog/3dp-enclosure-mechanism.md` B7, C1; 9600's own
  figure was not read). PLA printed at home is no better: it softens near
  60 °C.
- **"Hot but holdable" is already in that range.** The balancebot's DRV8825
  heatsinks sit 2 mm under the lid (`lid_clearance`).
- **Vent, then measure.** Name every part that dissipates about 0.4 W or
  more, and a PTC fuse whose load comes near its hold current, which falls as
  the case warms (the pack fuses; not robocar's F2 on the charger). With
  the lid on and the robot at full load for 10 minutes, read the lid over the
  hottest part. Over 45 °C, order the box in MJF PA12 instead (the fits are
  the same in `cadstd` until a coupon says otherwise; 45 is a margin chosen
  here, not a published limit).

## The gates `gen` enforces (it exits non-zero on any)

1. **Clash**: case ∩ `case.keepout` must be empty. The keep-out is this piece's
   PCB (the board's STEP cut to the piece's `region`), its parts' models whole,
   overhangs included, and a stand-in box per model-less part (its F.Fab
   outline, else its courtyard). Until 2026-12 the panel's other pieces and
   scrap stayed on the board and read as a clash (#979).
2. **Wall thickness**: rays cast inward from 20 000 surface points
   (`enclosure/thickness.py`, fixed seed); any part under `MIN_WALL` (2.0 mm)
   fails, with the point printed. The 64 thinnest readings are each checked
   against a ring of points round them on the same face; one under half the
   ring's median is a graze along a tessellated facet, not a wall (a pan-tilt
   yoke read 0.01 mm where it is 1.0). tools/mechanism uses this same gate.

3. **Assembly** (`enclosure/assemble.py`): the board, then the lid, must come
   out of the case by some chain of lifts, slides and tilts: the reverse of
   putting it in. A best-first search on voxel grids tries a straight lift,
   then a tuck in each vertical plane (tilt about y sliding in x, tilt about
   x sliding in y), so a board that has to go in tilted, one edge under an
   overhang first, passes. Each found path is re-checked at 0.25 mm with
   fine samples. "Blocked" means no path on that lattice within 60° of tilt;
   a found path is a proof. When the lift fails, `sealed_in` first asks whether
   a ball inside the part could get out at all; if not, no tilt is searched
   (#912). The motion goes to
   `<piece>-{tray-board,box-board,box-lid}.json` for `sequence`.
4. **Screwdriver path** (`case.blocked_screws`): a cylinder of the pan
   head's diameter over each board screw, from the board to the case top,
   must miss the case.

All have controls in the suite (a part through the wall must clash; a 0.5 mm
plate must read 0.5 mm; a 0.15 mm fin must still read 0.15 mm; the box as
printed on 2026-10-23 must fail gates 3 and 4), and every geometry fix has a
test that fails on the pre-fix code.

## Traps

0. **A case can pass the clash gate and still not take its board.** The
   2026-10-23 boxes were printed with a lid boss over each board corner, 0.5
   to 3.1 mm above the board: the board fits seated but no motion gets it
   there, and each boss also stood over a board screw. Gates 3 and 4 exist
   for this.

1. **build123d must stay out of `tools/kicad`.** Its unittest discover runs on
   stdlib-only Python in CI and pre-commit; one import breaks both.
2. **KiCad 10's 3D library has no Pololu breakout, 1812 fuse or breakout-socket
   models, and the XIAO sockets point at `${AMZPATH}`.** The STEP silently
   lacks them; `load_pieces` refuses a top-side part with no height rather
   than treating it as flat. Estimates stay marked as estimates.
3. **The STEP labels models by footprint name, not reference.** Heights are
   assigned by which courtyard holds the model's centre; a model that lands on
   none raises, which is also the check on the placement transform.
4. **JLC3DP's upload check misses real defects and flags non-defects.** It
   passed a lid with a 0.15 mm fin (a camera window cut through a pillar) and
   flagged "Thin walls detected" on lids whose thinnest wall measured 1.6 mm,
   although its page asks only for over 1.2 mm. Trust the thickness gate, and
   keep `MIN_WALL` at 2.0.
5. **A cylinder tangent to a plane makes a 3MF the mesher rejects** ("3mf mesh
   is invalid") while the B-rep is valid. `_untangent` grows a boss 0.1 mm
   within 0.05 mm of tangency.
6. **A circular cut through a thin band leaves points that taper to nothing**
   (the lid lip round a boss: 0.004 mm). Cut bands square.
7. **A blind hole's skin counts as a wall.** It is `SKIN = MIN_WALL`.
8. **`kicad-cli` writes non-ASCII to stderr**; decode as UTF-8 with
   `errors="replace"`, or `subprocess` fails under an ASCII locale.
9. **Python 3.14.8 is not downloadable everywhere.** uv has no build of it in
   the cloud sessions, so `uv run` here fails before any test. The suite runs
   on 3.13 (`PYTHONPATH=..:. python -m pytest` from `tools/enclosure`, in a
   venv with build123d 0.13.0, trimesh, rtree and pytest); `gen` and the board
   tests also need `kicad-cli`.
10. **Blender is not only the macOS app.** `bpy` 5.2.3 installs from PyPI on
   Python 3.13 and renders headless: Cycles on CPU about 7 s for 800×600 at 32
   samples, EEVEE about 46 s through software GL. The recipes below still call
   `/Applications/Blender.app`; porting them means running the scripts under
   that interpreter with `import bpy`, not `blender -b -P`.
11. **A stand-in board without `kicad-cli` misleads in three ways** (2026-10-31,
   #909). The cloud runs that checked the gates replaced the STEP with
   courtyard blocks.
   - A back-side part drawn on top of the board clashes with whatever sits
     over it: hang it under the board.
   - Heights estimated by footprint family are estimates.
   A stand-in run can say a design is broken; only the real STEP can say it
   is fine.
12. **pyvista off-screen `screenshot()` reuses the last image** unless the
   plotter renders first. Every frame of the first assembly video showed the
   board at its first pose. `sequence.py` calls `pl.render()` before each frame.
13. **The assembly gate reads an overlap within 0.25 mm (one voxel) as
   contact**, so it accepts a 0 mm fit; a lid tab flush against a wall passed
   (#909 review). Clearances the print needs (`LIP_FIT`) are enforced in the
   geometry, not left to the gate.

14. **The M2 pilot may close up in resin.** `cadstd`'s 1.6 mm is just over
   JLC3DP's 1.5 mm minimum for a resin hole, and their case notes give about
   0.3 mm of shrink (C3 in the JLC notes), so it can print near 1.3 mm: an M2
   screw then splits the boss. A blind hole that small can also hold uncured
   resin. None of the three cases uses M2 (all their boards have M3 holes).
   Before one does, print the `sla` coupon (`just cadstd::coupon sla`, #1050),
   and until then run a 1.6 mm drill through the pilot by hand.

## Renders (`enclosure.assembly` + `blender/render_assembly.py`)

`kicad-cli pcb export glb` gives the populated board with real colours; it
imports into Blender in metres, top-left corner at the origin, bottom face at
z 0 (the STEP's frame). Scale ×1000 and apply the clash check's offset.

- **Blender `-b -P` exits 0 when the script raises.** Pass
  `--python-exit-code 1`.
- Blender 5's boolean solvers are `FLOAT`, `EXACT`, `MANIFOLD`; `FAST` is gone.
- `read_factory_settings` deletes materials made before it: make them after.

## Product renders and photos (`enclosure.product`, `blender/render_product.py`)

```sh
just enclosure::product <project> [view-id ...]   # output/product/: 7 views per piece
just enclosure::photo <project> --style studio    # Fibo 2.0 on popos, per plate
```

Views per piece: bare carrier (sockets only), breakouts fitted, empty tray,
board in tray, empty box with lid lifted, board in box with lid lifted,
closed box. Each gives `<id>.png` (transparent, shadow catcher),
`<id>-plate.png` (flattened, **no text**: the edit model's source; a caption in
the image would be "kept") and `<id>-captioned.png`, plus `captions.md` and
`contact-sheet.png`. Titles come from `[[pieces]] title` in `enclosure.toml`.

- **The breakouts are look-alikes**, not KiCad models: `modules.toml` maps each
  footprint to a kind (PCB colour, chip, heatsink, USB-C, camera, terminal,
  servo headers), placed from the footprint's pads and F.Fab outline by
  `enclosure/modules.py`. A plain socket footprint, with no F.Fab outline of
  the module, names its `module` and `outline` in `enclosure.toml [heights]`;
  give the module a `Breakout_Sockets` footprint instead where you can
  (balancebot J3, the GY-521, since 2026-11-09). Sizes are
  typical package sizes and colours the common retail boards, not measured.
  The clash and wall gates never see them.
- **Perspective framing needs a lens shift.** The bounding-box centre does not
  project to the frame centre; without `shift_x/y` from the projected bounds
  every view sits low.
- **Fibo 2.0 is CC BY-NC 4.0**: the photos are non-commercial only. The graph
  is the lab's reference (comfyui-nodes `fibo2` skill): `TextEncodeFibo2`
  emits the latent, euler/simple 8 steps cfg 1, width/height 0. Each
  instruction spells out what must not change (shape, layout, colours,
  camera); styles `studio`, `workbench`, `dark` live in `enclosure/product.py`.

## Pricing

JLC3DP (9600 resin, white) priced every tray at €0.58–1.76 and a box at
€1.42–4.34 on 2026-10-22/23; the quoted volume matched `report.json` to
0.01 cm³. Upload and cart steps are in the `jlcpcb-order` skill.

## Related

- [ADR-035](../../../docs/decisions/ADR-035-printed-part-dimension-standard.md) and `tools/cadstd`: the shared sizes and fits
- `carrier-pcb` skill: the boards these cases fit
- `jlcpcb-order` skill: JLC3DP upload, product description, cart
- `.claude/rules/enclosure-generation.md`: the edit-time pointer here
