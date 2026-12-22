"""KiCad carrier boards generated from the hardware join (#750).

    <project>/hardware.toml ─┐ hardware.join(view=CARRIER)
    docs/reference/parts/    ─┼─> netlist ─> .kicad_sch, board checks, perfboard
    tools/kicad/lib/         ─┘ (vendored KiCad 10.0.6 symbols and footprints)

Stdlib only (Python 3.11+), so CI checks a carrier without KiCad installed.
Modules, one responsibility each:

- `errors`      KicadError, the one exception raised
- `paths`       REPO_ROOT, a project's carrier directory and board.toml, the
                git-tracked carrier projects, and the shared project-argument
                handling every per-project CLI uses
- `sexpr`       s-expression spans and blocks of KiCad files; not a full parser
- `library`     where a symbol library or footprint file is found: the vendored
                copy first, the installed KiCad only for `vendor`
- `symbols`     a symbol's pins, flags and extent, and its `lib_symbols` embedding
- `footprints`  a footprint's pads, courtyard, attributes and user text
- `registry`    the parts registry (docs/reference/parts/): pin maps, checked
                against the vendored library, polarity included
- `netlist`     CLI: the carrier netlist, from the join's carrier view and the
                registry; KiCad's no-connect net names
- `parity`      CLI (local, kicad-cli): the committed schematic's netlist
                against the join's
- `layout`      where the schematic's parts, wires and labels go, by the groups
                of board.toml's `[schematic]` table
- `schematic`   CLI: the carrier `.kicad_sch` and library tables, written from
                the netlist; `--check` fails when they are stale
- `libtables`   the project sym-lib-table / fp-lib-table, every nickname
                pointed at the vendored copy
- `boardcheck`  CLI: the committed `.kicad_pcb` footprints and pad nets against
                the join, and board.toml against the netlist; `--relink`
- `stamp`       CLI: the check stamp; `--write` locally after every gate,
                verified KiCad-free in CI
- `check`       CLI (local, kicad-cli): every local carrier gate in order,
                ending in `stamp --write`
- `area`        CLI: each part's courtyard area, grouped into main board, head
                and mechanical; given two projects, the main-board parts only
                one has
- `boardinput`  CLI: the JSON the pcbnew scripts read (netlist, placement,
                silkscreen, net classes, pour), from the join and board.toml
- `fab`         CLI (local, kicad-cli): gerbers, drill files and their zip,
                BOM and CPL, then `jlc`, all named for the revision and commit
- `provenance`  the revision and commit on a plotting copy's silkscreen, in
                the fab file names and the hand-off row; refuses a dirty tree
- `revision`    CLI: board.toml's `[fab] revision`, its agreement with the
                silkscreen, and `orders.toml`, which forbids a changed board
                under an ordered revision; `record` appends an order
- `cartcheck`   the Claude Code PreToolUse hook before a fab cart: the export
                each cart line must match, and why one is unfit to order
- `jlc`         CLI: kicad-cli's BOM and CPL cut to JLCPCB's assembly format
- `vendor`      CLI: pin, compare and rebuild the vendored library subtrees
- `sourcing`    CLI: each BOM part's source, and quotes past their age limit
- `standard`    CLI: the carrier design standard's checks (test headers, unused
                MCU pins) and `carrier-standard.toml`, their exceptions
- `derive_xiao` CLI: the socket XIAO parts derived from Seeed's DIP ones
- `sockets`     CLI: breakout socket footprints from the board pages' pad
                centres (`lib/breakout-sockets/`)
- `orientation` the ways a module fits its socket wrong (turned, face down)
                and boardcheck's gate on the silkscreen marks that answer
                them; module outlines placed for the silkscreen
- `mount`       a socketed sensor module's axes on the robot, from the socket's
                declared axes, its placement and `[outline] forward`; the
                matrix boardcheck compares with board.toml `[imu] mount`
- `perfboard`   CLI (a subpackage): a carrier laid out on a pad-per-hole
                perfboard, drawing and wire list, from the netlist and
                `hardware/perfboard/perfboard.toml`
- `measure`     CLI: layer-aware copper measurements over `pcb/dump.py`'s
                JSON (path, cuts, vias in pads, hole clearance, plane
                connectivity, resistance); `resistance` alone needs numpy and
                scipy, imported only when it runs
- `testfixture` for the unit tests: the frozen balancebot inputs behind
                #749's netlist export (`testdata/balancebot-749/`)

`pcb/` is not part of the package: `build_board.py` (place, assign nets,
silkscreen), `route_board.py` (Freerouting, then the pour), `dsn.py` (the
DSN net-class rewrite), `precheck.py` (fixed tracks too close to another net and
walled-in pads, before routing), `review.py` and `dump.py` (the copper as JSON for
`measure`) run as scripts under KiCad's bundled Python 3.9, read
`boardinput`'s JSON, and import nothing from here (test_pcb_py39 pins that).
`pcb/pcbnew_tests.py` tests them under that Python; `test_pcbnew` runs it.

Import nothing here: `python3 -m kicad.<module>` must not pay for, or fail on,
modules it does not use.
"""
