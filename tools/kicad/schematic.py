"""The carrier schematic, written from the netlist: KiCad 10 format, deterministic.

    PYTHONPATH=tools python3 -m kicad.schematic [project ...] [--check] [--allow-none]

Writes, in `<carrier>/<name>/` (`name` from board.toml `[project]`):

- `<name>.kicad_sch`: every component of `netlist.build()`, placed and wired by
  `kicad.layout` in the groups of board.toml's `[schematic]` table, supplies
  and grounds as power symbols, each other net named by global labels, each
  no-connect pin a no-connect mark, and a PWR_FLAG on every net that has a
  `power_in` pin and no `power_out` pin (ERC needs a driver);
- `sym-lib-table` and `fp-lib-table` (`kicad.libtables`): every library
  nickname the schematic uses, pointed at the vendored copy.

`--check` writes nothing and fails when any of the three differs from what it
would write, or when the hand-kept `<name>.kicad_pro` no longer names
`<name>.kicad_sch` as its top-level sheet (the KiCad GUI can rewrite that list
to `[]`).

The schematic is not hand-editable: a GUI edit is exactly what `--check`
reports. To move a part, change `[[schematic.groups]]` (`layout.groups_from`).
Every UUID is uuid5 under a namespace keyed by the project's carrier
directory; a symbol's depends on its reference alone, so the board's footprint
paths survive a new layout.
"""

from __future__ import annotations

import argparse
import json
import sys
import uuid
from pathlib import Path
from typing import Any

from . import layout, library, libtables, netlist, paths, symbols
from .errors import KicadError
from .layout import UNIT, UPRIGHT, Drawing, Item, Orient, Point
from .paths import REPO_ROOT

VERSION = "20260306"
GENERATOR = "mcu-tinkering-lab tools/kicad"
GENERATOR_VERSION = "10.0"
COMMENT = "Generated from hardware.toml by tools/kicad; do not edit"
FLAG = "power:PWR_FLAG"
FLAG_PREFIX = "#FLG"
# Symbols whose own pin names are Pin_1, Pin_2: the registry's are written beside.
NAMELESS = "Connector_Generic:Conn_01x"

POWER = {True: "power:GND", False: "power:VCC"}  # is_ground(net) -> its symbol
POWER_PREFIX = "#PWR"

BORDER = 15.24  # clear of the sheet's frame
TITLE_BLOCK = (111.76, 35.56)  # kept free in the lower right corner
# Turned symbols on which KiCad shows a "left" field running left.
FLIPPED = frozenset({(90, False), (180, False), (0, True)})
LINE = 1.905  # between a part's reference and its value
# Landscape sizes in mm, smallest first: a sheet that overflows moves to the next.
PAPERS = {
    "A4": (297.0, 210.0),
    "A3": (420.0, 297.0),
    "A2": (594.0, 420.0),
    "A1": (841.0, 594.0),
}


def q(s: str) -> str:
    """A KiCad string literal: `"` and `\\` escaped."""
    return '"' + s.replace("\\", "\\\\").replace('"', '\\"') + '"'


def fmt(v: float) -> str:
    """4-decimal fixed point, trailing zeros stripped, never `-0`."""
    s = f"{v:.4f}".rstrip("0").rstrip(".")
    return "0" if s in ("-0", "") else s


def namespace(key: str) -> uuid.UUID:
    """The uuid5 namespace for a carrier: `key` is its repo-relative carrier dir."""
    return uuid.uuid5(uuid.NAMESPACE_URL, f"mcu-tinkering-lab/kicad/{key}")


def project_key(project: Path, repo_root: Path = REPO_ROOT) -> str:
    """The namespace key of `project`: its carrier dir, repo-relative, POSIX."""
    carrier = paths.carrier_dir(project).resolve()
    try:
        return carrier.relative_to(repo_root.resolve()).as_posix()
    except ValueError:
        raise KicadError(f"{carrier}: not inside the repo {repo_root}") from None


class _Writer:
    def __init__(self, ns: uuid.UUID, project_name: str):
        self.ns = ns
        self.project = project_name
        self.root = self.uid("sheet")

    def uid(self, key: str) -> str:
        return str(uuid.uuid5(self.ns, key))

    def prop(
        self,
        name: str,
        value: str,
        at: tuple[float, float],
        hide: bool,
        justify: str = "",
        angle: int = 0,
        ind: str = "\t\t",
    ) -> str:
        lines = [
            f"{ind}(property {q(name)} {q(value)}",
            f"{ind}\t(at {fmt(at[0])} {fmt(at[1])} {angle})",
        ]
        if hide:
            lines.append(f"{ind}\t(hide yes)")
        lines += [
            f"{ind}\t(show_name no)",
            f"{ind}\t(do_not_autoplace no)",
            *_effects(ind + "\t", justify),
            f"{ind})",
        ]
        return "\n".join(lines)

    def symbol(
        self,
        item: Item,
        at: tuple[float, float],
        orient: Orient = UPRIGHT,
        text: tuple[float, float, str] = (0.0, 0.0, "side"),
    ) -> str:
        """The instance at `at` (mm); `text` is where its reference and value go.

        "side": two lines from there, "above": two lines ending there, "along":
        centred over and under a part lying in a row ("along tall": further out,
        for a body more than a unit high). A power symbol shows its
        value alone: centred ("flag"), or running "left" or "right" from there.
        """
        x, y = at
        tx, ty, how = text
        flag = item.ref.startswith("#")
        flags = symbols.flags(item.block)
        yn = {True: "yes", False: "no"}
        above, below = {
            "side": (-LINE / 2, LINE / 2),
            "above": (-LINE, 0.0),
            "along": (-2 * UNIT, 2 * UNIT),
            "along tall": (-2.75 * UNIT, 2.75 * UNIT),
        }.get(how, (0.0, 0.0))
        # KiCad turns a field with its symbol: on one lying down a horizontal
        # field is stored at 90, and a flip swaps left and right.
        turned = 90 if orient[0] in (90, 270) else 0
        justify = {"side": "left", "above": "left", "left": "right", "right": "left"}
        justify = justify.get(how, "")
        if justify and orient in FLIPPED:
            justify = {"left": "right", "right": "left"}[justify]
        props = [
            self.prop(
                "Reference",
                item.ref,
                at if flag else (tx, ty + above),
                hide=flag,
                justify="" if flag else justify,
                angle=0 if flag else turned,
            ),
            self.prop("Value", item.value, (tx, ty + below), False, justify, turned),
            self.prop("Footprint", item.footprint, at, True),
            self.prop("Datasheet", "", at, True),
            self.prop("Description", "", at, True),
            *(self.prop(k, v, at, True) for k, v in item.fields),
        ]
        pins = [
            f"\t\t(pin {q(p.number)}\n"
            f'\t\t\t(uuid "{self.uid(f"pin/{item.pin_key}/{p.number}")}")\n'
            "\t\t)"
            for p in item.pins
        ]
        return "\n".join(
            [
                "\t(symbol",
                f"\t\t(lib_id {q(item.lib_id)})",
                f"\t\t(at {fmt(x)} {fmt(y)} {orient[0]})",
                *(["\t\t(mirror y)"] if orient[1] else []),
                "\t\t(unit 1)",
                "\t\t(body_style 1)",
                f"\t\t(exclude_from_sim {yn[flags['exclude_from_sim']]})",
                f"\t\t(in_bom {yn[flags['in_bom']]})",
                f"\t\t(on_board {yn[flags['on_board']]})",
                f"\t\t(in_pos_files {yn[flags['in_pos_files']]})",
                "\t\t(dnp no)",
                f'\t\t(uuid "{self.uid(item.uid)}")',
                *props,
                *pins,
                "\t\t(instances",
                f"\t\t\t(project {q(self.project)}",
                f'\t\t\t\t(path "/{self.root}"',
                f"\t\t\t\t\t(reference {q(item.ref)})",
                "\t\t\t\t\t(unit 1)",
                "\t\t\t\t)",
                "\t\t\t)",
                "\t\t)",
                "\t)",
            ]
        )

    def wire(self, key: str, a: tuple[float, float], b: tuple[float, float]) -> str:
        return "\n".join(
            [
                "\t(wire",
                "\t\t(pts",
                f"\t\t\t(xy {fmt(a[0])} {fmt(a[1])}) (xy {fmt(b[0])} {fmt(b[1])})",
                "\t\t)",
                "\t\t(stroke",
                "\t\t\t(width 0)",
                "\t\t\t(type solid)",
                "\t\t)",
                f'\t\t(uuid "{self.uid(key)}")',
                "\t)",
            ]
        )

    def label(self, key: str, net: str, at: tuple[float, float], angle: int) -> str:
        justify = "left" if angle in (0, 90) else "right"
        return "\n".join(
            [
                f"\t(global_label {q(net)}",
                "\t\t(shape passive)",
                f"\t\t(at {fmt(at[0])} {fmt(at[1])} {angle})",
                *_effects("\t\t", justify),
                f'\t\t(uuid "{self.uid(key)}")',
                self.prop("Intersheetrefs", "${INTERSHEET_REFS}", at, True),
                "\t)",
            ]
        )

    def no_connect(self, key: str, at: tuple[float, float]) -> str:
        return "\n".join(
            [
                "\t(no_connect",
                f"\t\t(at {fmt(at[0])} {fmt(at[1])})",
                f'\t\t(uuid "{self.uid(key)}")',
                "\t)",
            ]
        )

    def junction(self, key: str, at: tuple[float, float]) -> str:
        return "\n".join(
            [
                "\t(junction",
                f"\t\t(at {fmt(at[0])} {fmt(at[1])})",
                "\t\t(diameter 0)",
                "\t\t(color 0 0 0 0)",
                f'\t\t(uuid "{self.uid(key)}")',
                "\t)",
            ]
        )

    def text(
        self, key: str, s: str, at: tuple[float, float], justify: str, size: float
    ) -> str:
        return "\n".join(
            [
                f"\t(text {q(s)}",
                "\t\t(exclude_from_sim no)",
                f"\t\t(at {fmt(at[0])} {fmt(at[1])} 0)",
                *_effects("\t\t", justify, size),
                f'\t\t(uuid "{self.uid(key)}")',
                "\t)",
            ]
        )

    def frame(self, key: str, a: tuple[float, float], b: tuple[float, float]) -> str:
        return "\n".join(
            [
                "\t(rectangle",
                f"\t\t(start {fmt(a[0])} {fmt(a[1])})",
                f"\t\t(end {fmt(b[0])} {fmt(b[1])})",
                "\t\t(stroke",
                "\t\t\t(width 0)",
                "\t\t\t(type dash)",
                "\t\t)",
                "\t\t(fill",
                "\t\t\t(type none)",
                "\t\t)",
                f'\t\t(uuid "{self.uid(key)}")',
                "\t)",
            ]
        )


def _effects(ind: str, justify: str = "", size: float = 1.27) -> list[str]:
    lines = [
        f"{ind}(effects",
        f"{ind}\t(font",
        f"{ind}\t\t(size {fmt(size)} {fmt(size)})",
        f"{ind}\t)",
    ]
    if justify:
        lines.append(f"{ind}\t(justify {justify})")
    lines.append(f"{ind})")
    return lines


def pins_at(
    item: Item, x: int, y: int, orient: Orient
) -> list[tuple[symbols.Pin, Point]]:
    """Each pin and the point, in units, where the sheet has it."""
    out = []
    for p in item.pins:
        dx, dy = layout.pin_offset(p, orient)
        out.append((p, (x + dx, y + dy)))
    return out


def _item(
    ref: str,
    lib_id: str,
    value: str,
    footprint: str,
    fields: tuple[tuple[str, str], ...],
    block: str,
    uid: str,
    pin_key: str,
    part_key: str = "",
    names: tuple[tuple[str, str], ...] = (),
) -> Item:
    return Item(
        ref=ref,
        lib_id=lib_id,
        value=value,
        footprint=footprint,
        fields=fields,
        block=block,
        pins=tuple(symbols.pins(block)),
        extent=symbols.extent(block),
        uid=uid,
        pin_key=pin_key,
        part_key=part_key,
        names=names,
    )


def _check_stacked(item: Item, net_of: dict[tuple[str, str], str]) -> None:
    """Pins at one point must share a net; otherwise the drawing would short them."""
    at: dict[tuple[float, float], tuple[str, str]] = {}
    for p in item.pins:
        point = (p.x, p.y)
        net = net_of.get((item.ref, p.number), "")
        if point in at and at[point][1] != net:
            other = at[point][0]
            raise KicadError(
                f"{item.ref}: pins {other} and {p.number} of {item.lib_id} are stacked at "
                f"({fmt(p.x)}, {fmt(p.y)}) but on nets {at[point][1] or 'none'!r} and "
                f"{net or 'none'!r}"
            )
        at.setdefault(point, (p.number, net))


def render(
    nl: netlist.Netlist,
    project_name: str,
    key: str,
    paper: str = "A3",
    vendored: Path = library.VENDORED,
    groups: Any = None,
) -> str:
    """The `.kicad_sch` text of `nl`; `key` is the uuid namespace key (`project_key`).

    `groups` is board.toml's `[schematic]` table, or None to group by anchor.
    """
    return _render(nl, project_name, key, paper, vendored, groups)[0]


def compose(
    nl: netlist.Netlist,
    project_name: str,
    paper: str,
    vendored: Path = library.VENDORED,
    groups: Any = None,
) -> tuple[Drawing, str]:
    """The sheet's drawing, checked against `nl`, and the paper it needs."""
    if paper not in PAPERS:
        raise KicadError(f"paper {paper!r}: expected one of {sorted(PAPERS)}")
    net_of = {node: name for name, nodes in nl.nets.items() for node in nodes}
    no_connect = set(nl.no_connect)
    blocks: dict[str, str] = {}

    def block_of(lib_id: str) -> str:
        if lib_id not in blocks:
            blocks[lib_id] = symbols.load(lib_id, vendored=vendored)
        return blocks[lib_id]

    comps = [
        _item(
            c.ref,
            c.lib_id,
            c.value,
            c.footprint,
            c.fields,
            block_of(c.lib_id),
            f"sym/{c.ref}",
            c.ref,
            c.part_key,
            c.pin_names if c.lib_id.startswith(NAMELESS) else (),
        )
        for c in nl.comps
    ]
    etypes: dict[str, set[str]] = {}
    for item in comps:
        _check_stacked(item, net_of)
        for p in item.pins:
            node = (item.ref, p.number)
            if node in net_of:
                etypes.setdefault(net_of[node], set()).add(p.etype)
            elif node not in no_connect:
                raise KicadError(
                    f"{item.ref}.{p.number}: on no net and not a no-connect"
                )
    size = {name: len(nodes) for name, nodes in nl.nets.items()}
    for net, count in size.items():
        if layout.is_ground(net) or layout.is_supply(net, count):
            etypes.setdefault(net, set()).add("power_in")  # its power symbols
    flagged = sorted(
        n for n, t in etypes.items() if "power_in" in t and "power_out" not in t
    )
    flags = []
    for i, net in enumerate(flagged, 1):
        ref = f"{FLAG_PREFIX}{i:02d}"
        flags.append(
            _item(
                ref,
                FLAG,
                "PWR_FLAG",
                "",
                (),
                block_of(FLAG),
                f"flag/{net}",
                f"flag/{net}",
            )
        )
        for p in flags[-1].pins:
            net_of[(ref, p.number)] = net

    if groups is None:
        split = layout.auto_groups(comps, net_of)
    else:
        split = layout.groups_from(groups, comps, f"{project_name}: board.toml")
    by_ref = {item.ref: item for item in comps}
    frames = [layout.draw_group(g, by_ref, net_of, size) for g in split]
    if flags:
        frames.append(layout.flag_group(list(zip(flags, flagged, strict=True)), size))
    sheet, paper = _sheet(frames, paper, project_name)
    layout.check_nets(sheet, net_of, pins_at)
    drawn = sorted(i.ref for i, *_ in sheet.syms)
    if drawn != sorted([*by_ref, *(f.ref for f in flags)]):
        raise KicadError(f"{project_name}: the layout lost or repeated a part: {drawn}")

    return sheet, paper


def _render(
    nl: netlist.Netlist,
    project_name: str,
    key: str,
    paper: str,
    vendored: Path,
    groups: Any = None,
) -> tuple[str, list[str]]:
    """The schematic text and the sorted lib_ids it embeds."""
    w = _Writer(namespace(key), project_name)
    sheet, paper = compose(nl, project_name, paper, vendored, groups)
    blocks = {i.lib_id: i.block for i, *_ in sheet.syms}
    for lib_id in {POWER[layout.is_ground(net)] for net, *_ in sheet.powers}:
        blocks[lib_id] = symbols.load(lib_id, vendored=vendored)
    powers = [_power(net, n, blocks) for n, (net, *_) in enumerate(sheet.powers, 1)]
    body = _body(w, sheet, powers)
    used = sorted(blocks)
    lib_symbols = [symbols.embed(blocks[lib_id], lib_id) for lib_id in used]
    text = "\n".join(
        [
            "(kicad_sch",
            f"\t(version {VERSION})",
            f"\t(generator {q(GENERATOR)})",
            f"\t(generator_version {q(GENERATOR_VERSION)})",
            f'\t(uuid "{w.root}")',
            f"\t(paper {q(paper)})",
            "\t(title_block",
            f"\t\t(title {q(project_name)})",
            f"\t\t(comment 1 {q(COMMENT)})",
            "\t)",
            "\t(lib_symbols",
            *lib_symbols,
            "\t)",
            *body,
            "\t(sheet_instances",
            '\t\t(path "/"',
            '\t\t\t(page "1")',
            "\t\t)",
            "\t)",
            "\t(embedded_fonts no)",
            ")",
            "",
        ]
    )
    return text, used


def _sheet(frames: list[Drawing], paper: str, name: str) -> tuple[Drawing, str]:
    """The frames packed on `paper`, or the first larger size that holds them.

    In the order given if that fits, else tallest first, before a larger sheet.
    """
    order = list(PAPERS)
    tallest = sorted(frames, key=lambda f: -f.boxes[0][3])
    for size in order[order.index(paper) :]:
        area = [int((v - 2 * BORDER) // UNIT) for v in PAPERS[size]]
        corner = (round(TITLE_BLOCK[0] / UNIT), round(TITLE_BLOCK[1] / UNIT))
        for queue in (frames, tallest):
            spots = layout.pack(queue, area[0], area[1], corner)
            if spots is not None:
                out = Drawing()
                offset = round(BORDER / UNIT)
                for frame, (x, y) in zip(queue, spots, strict=True):
                    out.add(frame, x + offset, y + offset)
                return out, size
    raise KicadError(f"{name}: {len(frames)} groups do not fit on {order[-1]}")


def _power(net: str, number: int, blocks: dict[str, str]) -> Item:
    ref = f"{POWER_PREFIX}{number:03d}"
    lib_id = POWER[layout.is_ground(net)]
    key = f"pwr/{number}"
    return _item(ref, lib_id, net, "", (), blocks[lib_id], key, key)


def _body(w: _Writer, d: Drawing, powers: list[Item]) -> list[str]:
    """Every element of the sheet. A net's wires and labels are keyed by count."""

    def mm(p: tuple[float, float]) -> tuple[float, float]:
        return (round(p[0] * UNIT, 4), round(p[1] * UNIT, 4))

    seen: dict[str, int] = {}

    def key(kind: str, net: str) -> str:
        k = f"{kind}/{net}"
        seen[k] = seen.get(k, 0) + 1
        return f"{k}/{seen[k]}"

    out = [w.frame(key("frame", ""), mm(b[:2]), mm(b[2:])) for b in d.frames]
    out += [w.text(key("text", s), s, mm((x, y)), j, z) for s, x, y, j, z in d.texts]
    points: list[Point] = []
    for item, x, y, orient, (tx, ty, how) in d.syms:
        out.append(w.symbol(item, mm((x, y)), orient, (*mm((tx, ty)), how)))
        points += sorted({at for _, at in pins_at(item, x, y, orient)})
    for item, (net, at, way) in zip(powers, d.powers, strict=True):
        out.append(w.symbol(item, mm(at), *_power_pose(net, at, way)))
        points.append(at)
    out += [w.wire(key("wire", n), mm(a), mm(b)) for a, b, n in d.wires]
    out += [w.junction(key("junction", ""), mm(p)) for p in layout.junctions(d, points)]
    out += [w.label(key("label", n), n, mm(p), angle) for n, p, angle in d.labels]
    out += [w.no_connect(f"nc/{ref}/{pin}", mm(p)) for ref, pin, p in d.ncs]
    return out


def _power_pose(
    net: str, at: Point, way: Point
) -> tuple[Orient, tuple[float, float, str]]:
    """A power symbol's rotation, and where its name goes, for a body `way` of `at`."""
    # Upright, a supply's body is above its pin and a ground's below.
    up = {(0, -1): 0, (-1, 0): 90, (0, 1): 180, (1, 0): 270}[way]
    angle = (up + 180) % 360 if layout.is_ground(net) else up
    reach = 3.0 if way[1] else 2.5
    x, y = (at[0] + way[0] * reach) * UNIT, (at[1] + way[1] * reach) * UNIT
    how = {0: "flag", 1: "right", -1: "left"}[way[0]]
    return (angle, False), (round(x, 4), round(y, 4), how)


def outputs(project: Path, repo_root: Path = REPO_ROOT) -> dict[Path, str]:
    """Each file `kicad.schematic` writes for `project` -> its content."""
    vendored = repo_root / library.VENDORED.relative_to(REPO_ROOT)
    cfg = paths.load_board_config(project)
    kicad_dir = paths.carrier_dir(project) / cfg.name
    nl = netlist.build(project, repo_root, vendored)
    sch, used = _render(
        nl,
        cfg.name,
        project_key(project, repo_root),
        cfg.paper,
        vendored,
        cfg.data.get("schematic"),
    )
    return {
        kicad_dir / f"{cfg.name}.kicad_sch": sch,
        kicad_dir / "sym-lib-table": libtables.render_sym_lib_table(
            kicad_dir, used, vendored
        ),
        kicad_dir / "fp-lib-table": libtables.render_fp_lib_table(
            kicad_dir, sorted({c.footprint for c in nl.comps}), vendored
        ),
    }


def check_project_file(project: Path) -> list[str]:
    """The hand-kept `.kicad_pro` must exist and name the schematic as its top sheet."""
    cfg = paths.load_board_config(project)
    pro = paths.carrier_dir(project) / cfg.name / f"{cfg.name}.kicad_pro"
    want = f"{cfg.name}.kicad_sch"
    try:
        data = json.loads(pro.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return [f"{pro}: missing; it is hand-kept (DRC/ERC severities, netclasses)"]
    except json.JSONDecodeError as e:
        return [f"{pro}: not JSON ({e})"]
    sheets = (data.get("schematic") or {}).get("top_level_sheets") or []
    got = sheets[0].get("filename") if sheets and isinstance(sheets[0], dict) else None
    if got != want:
        return [
            f"{pro}: schematic.top_level_sheets[0].filename is {got!r}, expected {want!r} "
            "(the KiCad GUI rewrites the list to []; restore it)"
        ]
    return []


def main(argv: list[str] | None = None, repo_root: Path = REPO_ROOT) -> int:
    parser = argparse.ArgumentParser(
        prog="kicad.schematic", description=__doc__.split("\n")[0]
    )
    paths.add_project_args(parser)
    parser.add_argument(
        "--check", action="store_true", help="write nothing; fail if stale"
    )
    args = parser.parse_args(argv)
    failed = False
    try:
        for project in paths.select_projects(args.projects, args.allow_none, repo_root):
            files = outputs(project, repo_root)
            stale = [
                p
                for p, text in files.items()
                if not p.is_file() or p.read_text(encoding="utf-8") != text
            ]
            shown = [_rel(p, repo_root) for p in stale]
            if args.check:
                errors = check_project_file(project)
                for e in errors:
                    print(f"FAIL: {e}")
                if stale:
                    print(
                        f"FAIL: stale: {shown}; run "
                        f"`just {paths.just_module(project, repo_root)}::carrier-schematic` "
                        "(the schematic is generated from hardware.toml; do not edit it)"
                    )
                if errors or stale:
                    failed = True
                else:
                    print(
                        f"OK: {_rel(paths.carrier_dir(project), repo_root)}: up to date"
                    )
                continue
            for p in stale:
                p.write_text(files[p], encoding="utf-8")
            print(f"wrote {shown}" if stale else "up to date")
    except KicadError as e:
        print(f"FAIL: {e}")
        return 1
    return 1 if failed else 0


def _rel(path: Path, repo_root: Path) -> str:
    try:
        return path.resolve().relative_to(repo_root.resolve()).as_posix()
    except ValueError:
        return str(path)


if __name__ == "__main__":
    sys.exit(main())
