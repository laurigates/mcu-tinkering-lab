---
name: printed-mechanism
description: Design, gate, render and order 3D-printed servo mechanisms (pan-tilts, brackets, linkages, eyebrows) with tools/mechanism (build123d), including the multi-agent design tournament. Use when designing or changing a printed part that moves or carries a servo, comparing mechanism designs, or ordering one from JLC3DP.
argument-hint: <design dir, e.g. packages/robotics/robocar/hardware/pan-tilt/print>
allowed-tools: Bash, Read, Grep, Glob, Edit, Write
---

# Printed Mechanisms: Envelopes, a Clash Sweep, and Renders

`tools/mechanism` checks any directory holding a `design.py`. Cases for a
carrier board are the `enclosure-cad` skill; this one is for parts that move.
The worked example is robocar's MG90D pan-tilt
(`packages/robotics/robocar/hardware/pan-tilt/`): five tournament entries, the
refined winner in `print/`, and the record in its README.

```sh
just mechanism::setup                 # libosmesa6 for headless VTK, and the venv
just mechanism::test                  # pytest: clash, servo envelopes, one render (CI: test.yml Python Suites)
just mechanism::check <design dir>    # clash sweep, near misses, wall floor, sealed cavities -> output/check.json
just mechanism::showcase <design dir> # assembled x5, travel poses, exploded x2, parts
just mechanism::animate <design dir>  # the sweep as AV1 video + contact sheet, and clashes between gate poses
just mechanism::quickview <design dir># matplotlib, while iterating
```

## The design contract

`design.py` exposes:

| Name | Meaning |
|---|---|
| `printed_parts() -> dict[str, Part]` | every part to order |
| `assembly(*pose) -> list[Body]` | printed parts and stand-ins at one pose, world frame |
| `JOINTS`, `SWEEP`, `REST`, `SHOWCASE_POSES` | optional; default a pan/tilt: pan ±90 by 30, tilt ±45, rest (0, 0), one view at (60, 30) |
| `GRID_HOLES` | optional; `{part: [(x, y), ...]}`, the mounting holes a part offers other parts. `check` fails (`grid_off`) on any not on the 10 mm grid |

Every `Body` in an assembly needs its own `name`; `check` refuses a repeat. A
`Body` has a `group`: bodies that move together. Only pairs from different
groups are clash-tested, and the exploded render lifts whole groups. `allow`
excuses a named pair for a deliberate interface (a spline in its hub); every
excuse is listed in `check.json`, so read that list in review.

`check.json` also lists `near_misses`: pairs that move against each other and
come closer than `near_miss_limit_mm` (0.6), closest first, with the pose and
the place. 0.0 is contact, which is right for a bearing or a slide and wrong
for anything else. They never fail the gate, since ADR-035 leaves 0.5 or
0.6 mm open until the `mjf` coupon is measured, so read the list. Pairs that
never move against each other are assembled fits and are not in it, nor is an
`allow`ed pair.

A printed part with a sealed cavity fails (`sealed_cavities`): it traps powder
in MJF and liquid resin in SLA. `PROCESS = "fdm"` in `design.py` turns that
into a note under the part. `check` finds only cavities with no opening at
all. Give every opened one a hole of at least 2.5 mm (JLC3DP's MJF minimum),
better 3 to 5.

`check` tests only the `SWEEP` poses. `animate` walks them one joint step at
a time with `--between` (default 5) interpolated poses per step, runs the same
clash test at every frame, and writes `output/animation/`: `sweep.mp4` (AV1
through the system ffmpeg), `sweep-sheet.png` and `sweep.json`. A clash only
between gate poses lands in `between_clashes`: either tighten `SWEEP` so the
gate sees it, or fix it. Every frame is one `assembly()` call, so a slow
design is slow here: the pan-tilt's `print/` takes about 25 s a pose.

Dimensions come from `tools/cadstd` (ADR-035): name the part's `PROCESS`
(`fdm`, `sla`, `mjf`), take holes from `cadstd.fasteners` (`M3.clearance`,
`M2.pilot`), fits by class (`fit("slide", PROCESS)`, `hole(d, "close",
PROCESS)`), insert holes from `insert_hole(M2, PROCESS)` and the default wall
from `MIN_WALL`. A part other parts bolt to puts its holes on the grid
(`cadstd.grid.points`, `cadstd.shapes.grid_plate`) and declares them in
`GRID_HOLES`. Only numbers tied to one bought part (a servo window, a bearing
pocket) stay local. `just cadstd::coupon <process>` writes the coupon that
measures a process's fits; [`COUPON.md`](../../../tools/cadstd/COUPON.md) is the
sheet to print and read it by.

Stand-ins are keep-out envelopes from `mechanism.servos` (MG90D, SG90, horns),
each dimension with its source and "estimate" where nobody measured. A
project adds its own (the pan-tilt's head board is in its `common/fixtures.py`).

## Before designing: write the shared fixtures yourself

When several designs will be compared (a tournament, or before/after), write
the stand-ins and gates first and make every design use them. Otherwise each
designer models the servo slightly differently and the comparison measures
the models, not the designs. Make the dimensions a design depends on
parameters at the top of its `design.py`, and list them in its README under
"measure before ordering".

## Mechanism checklist

Items 1 to 8 were real findings on the pan-tilt, most by an inspector after the
designer reported success.

1. **Horn capture and torque path.** Which stock horn, which screw, and does
   torque reach the part through the spline and horn, not through friction?
2. **The opposite-side pivot.** A tilt stage hung off the spline alone
   cantilevers the servo's bearing. Put a pin or bearing on the far side.
3. **Cables over the whole sweep.** Model servo leads and ribbons as bodies
   and sweep them; the pan-tilt's taut-ribbon model found a ribbon through
   the head mount when looking down. A taut model is still not the slack loop:
   say so and hand-sweep a real cable before closing up.
4. **Fasteners in their own group.** A screw in the same group as the servo it
   sits beside is never checked against it; the brow-pod screw clashed with
   the SG90's tab and the gate passed.
5. **Driver access per assembly step.** Walk the steps in order with a hex key
   or screwdriver: can each screw be reached when its step comes? Chassis
   screws under a fitted yoke and a cap whose screws touch down before the
   bearing seats were both missed by the gates.
6. **Tolerance stacks need a take-up.** A gap set by four toleranced parts
   (tab thickness, horn height, MJF twice) needs a shim, slot or feeler-set
   adjustment, not a modelled 0.4 mm. JLC3DP's MJF figures: ±0.2 mm or ±0.2 %
   of the length, whichever is greater; through holes ±0.15 to 0.30, blind
   holes ±0.20 to 0.40, bosses ±0.20 to 0.35, long slender features ±0.40 or
   more, walls under 1.5 mm ±0.3 or worse.
7. **Sanding only removes material.** Print a pin oversize and sand to fit, or
   sleeve an undersize one; "undersize, then sand to a slide fit" cannot work.
8. **Walls against the process, not the case convention.** `MIN_WALL` 2.0 mm is
   for resin cases; MJF holds about 1.0 mm, and a tapped hole beside a window
   loses about 0.2 mm more to the thread. Print a coupon of the thinnest webs
   and the press-fit ribs before the full set. `check` fails a printed part
   under the design's floor: `MIN_WALL` unless `design.py` sets `WALL_FLOOR`
   (mm) with a `WALL_FLOOR_REASON`, as the MJF pan-tilt does at 1.0 (#1051).
   Name it `WALL_FLOOR`, not `MIN_WALL`: designs import that from cadstd.
9. **Small holes print undersize.** In MJF a hole under 5 mm comes out 0.2 to
   0.3 mm small, in resin about 0.3. Draw a hole that must be exact that much
   wider, or leave material and drill or ream it. Smallest hole 1.5 mm in both;
   smallest MJF pillar 2.0 mm. `cadstd`'s holes carry no allowance until the
   coupon measures one, so do not add it twice.
10. **A press fit is not reliable as printed.** MJF's ±0.2 mm and its rough
    surface (Ra 10 to 15 µm) are as large as a 0.1 to 0.15 mm crush rib's
    interference. Prove the ribs on a coupon and keep an adhesive or a clamp as
    the fallback. A sliding fit wants 0.1 mm more than the tolerance alone says.
11. **Fillet the roots.** 0.5 to 1 mm on inside corners, at least 0.5 mm at
    the root of a snap or hinge, and a base fillet on every MJF boss over 5 mm
    tall. A fillet changes the wall readings, so run `check` after adding one.

Items 6 and 9 to 11 are JLC3DP's published figures, not findings from a print
here: sources in [3dp-enclosure-mechanism.md](../../../docs/reference/jlc-blog/3dp-enclosure-mechanism.md)
(B1, B2, B3, B6). A measured coupon replaces them.

## Materials at JLC3DP

- **MJF PA12-HP** for rigid structure (dyed black is cheap); **PA11** for
  anything that flexes at assembly (snap-fits), since PA12 snap-fits fatigue.
- **Resin** for cosmetic parts only: it cracks as a snap-fit and does not hold
  heat-set inserts (`enclosure-cad`). Self-tapping into MJF holds; tap and wick
  thin CA for screws beside thin webs.
- Price ballpark used on the pan-tilt: about $0.28/g of MJF PA12 with a $1
  minimum per part (an agent's estimate, check the quote). One order with a
  material per line, and a geometry-identical cheap fallback for any
  cosmetic upgrade, so styling never holds up the structure.

## The design tournament

`.claude/workflows/design-tournament.js` runs N designers with distinct
briefs → an independent inspector each → a revision → a panel of judges with
distinct lenses → the winner refined with grafts from the runners-up → an
adversarial review → fixes. Run it only when the user asks for a multi-agent
run. Write the shared fixtures first (above), and pass the brief, entrants,
lenses and paths as `args`; the script's header documents them. The pan-tilt
run used 36 agents and about 5.3M subagent tokens and hit a session limit
once; see the `multi-agent-workflows` skill for surviving that.

## Environment traps

1. **tools/enclosure pins Python 3.14.8**, which uv cannot download in cloud
   sessions. tools/mechanism needs only >=3.13 and loads the wall gate from
   tools/enclosure by path. To run tools/enclosure's own tests on 3.13:
   `cd tools/enclosure && PYTHONPATH=..:. python -m pytest` in a venv with
   build123d 0.13.0, trimesh, rtree and pytest.
2. **Headless VTK needs `libosmesa6`** (no X, no EGL): without it pyvista warns
   about OSMesa and EGL and renders nothing. `just mechanism::setup`.
3. **Blender runs headless from PyPI** (`bpy` 5.2.3 on Python 3.13): Cycles CPU
   about 7 s for 800×600 at 32 samples, Workbench 1 s, EEVEE about 46 s through
   software GL. That suits product renders; VTK is the right tool for checking
   a mechanism (under 3 s a view, feature edges, exact geometry). tools/enclosure's
   recipes still call the macOS Blender app.
4. **matplotlib sorts faces, not pixels**: parts show through each other in
   `quickview`. Send `showcase` images to people.
5. **One ray can lie about a wall.** A sample on a convex rim cast its ray along
   a tessellated side facet and read 0.01 mm on a 1.0 mm yoke. The gate now
   checks its thinnest readings against a ring of nearby points; a reading
   under half the ring's median is a graze (`thickness.py`, tested on the
   yoke's own facets).
6. **A full `animate` run outlasts a cloud background task.** The pan-tilt's
   `print/` takes about 25 s a pose (16 s of it its own `assembly()`), so its
   205 poses run 1.5 h alone and over 2 h with three designs in parallel on 4
   cores. That is past the 2 h limit on a background command, which kills
   the run at the limit. Launch it detached (`setsid nohup <script> &`), have
   the script append a line per finished design to a file, and wait on that
   file. Commit each design's `output/animation/` only once its run has
   exited: until then `sweep.mp4` is half-written.

## Related

- [ADR-035](../../../docs/decisions/ADR-035-printed-part-dimension-standard.md) and `tools/cadstd`: fasteners, fits per process, the grid, the coupon
- `enclosure-cad` skill: cases for carrier boards, the wall gate's home
- `jlcpcb-order` skill: JLC3DP upload and cart
- `docs/reference/servo-selection.md`: why the MG90D does not fit the 9 g kits
