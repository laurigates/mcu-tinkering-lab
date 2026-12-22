"""Place a carrier board from tools/kicad's board input: footprints, nets, silkscreen.

Run with KiCad's bundled Python (3.9; it provides ``pcbnew``):

    $KICAD_PYTHON tools/kicad/pcb/build_board.py <board-input.json>
    $KICAD_PYTHON tools/kicad/pcb/build_board.py --silk-only <board-input.json>

``python3 -m kicad.boardinput <project>`` writes the JSON from the hardware
join's carrier netlist and the project's ``hardware/carrier/board.toml``;
``just <project>::carrier-board`` runs both, then route_board.py. This script
decides nothing: parts, footprints (always the vendored copies), symbol paths,
footprint UUIDs, nets (KiCad's ``unconnected-(...)`` net for each no-connect
pin included), placement, silkscreen, keepouts, cutouts and pre-routed tracks
all come from the JSON.

Each keepout becomes a KiCad rule area on every copper layer that allows no
tracks, vias, pads, footprints or zone fill, so DRC, the zone filler and
Freerouting (through the Specctra export) all see it. Each footprint's
silkscreen strokes under JLCPCB's 0.15 mm minimum (KiCad's stock footprints
draw 0.12 mm, polarity marks included) are widened to it (silk.py), and
their lines are cut back to 0.15 mm from every pad's mask opening, where
JLCPCB's CAM would delete them (clip_silk). Each silkscreen cut line
is drawn on both silkscreen layers with a "CUT" label beside it. Each cutout
is a circle on Edge.Cuts inside the outline: a hole milled through the board.
Each board.toml [[tracks]] entry is laid down as locked segments and each
[[vias]] entry as a locked via; the Specctra export writes them as fixed
wiring, and Freerouting routes around them.

With a mouse-bite panel (board.toml ``[panel] mode = "mousebites"``, #809) the
cut lines are not drawn: each slot is a rectangle on Edge.Cuts, milled out, and
each tab a board-only footprint (MB1, MB2, ...) of non-plated holes, which go to
the drill file. A tab's ``clear`` rectangle is cut out of every keepout rule
area it overlaps: a rule area that forbids pads forbids a non-plated hole too.

It rewrites the board from scratch, so routing (route_board.py) must run after
it. ``--silk-only`` instead re-applies the reference positions and sizes and
the pad clipping to the routed board, adds any board.toml text or module
outline segment it lacks, and leaves its copper as it is. A module outline
(board.toml ``[silk] module_outlines``) is the footprint's F.Fab outline,
placed by kicad.boardinput (``silk.outline_lines``) and drawn on F.SilkS.
Python 3.9 and the stdlib plus ``pcbnew`` and its sibling ``silk`` only; it
imports nothing from tools/kicad (see tools/kicad/test_pcb_py39.py).
"""

import json
import math
import os
import shutil
import sys
import tempfile

import pcbnew

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import silk


def mm(v):
    return pcbnew.FromMM(v)


# One reader for every load. pcbnew.FootprintLoad() works as well: the untyped
# SwigPyObject errors once blamed on it came from board.Remove() (see build()
# and the carrier-pcb skill, trap 1), and 200 FootprintLoad() calls without
# it all return FOOTPRINT.
SEXPR_IO = pcbnew.PCB_IO_KICAD_SEXPR()


def load_footprint(comp):
    lib, name = comp["footprint"].split(":", 1)
    fp = SEXPR_IO.FootprintLoad(comp["fp_dir"], name)
    if fp is None:
        sys.exit(f"footprint {comp['footprint']} not found in {comp['fp_dir']}")
    fp.SetFPID(pcbnew.LIB_ID(lib, name))
    return fp


def widen_silk(fp):
    """Each silkscreen line, shape and text of a footprint at the 0.15 mm floor.

    Returns how many items were widened.
    """
    layers = (pcbnew.F_SilkS, pcbnew.B_SilkS)
    n = 0
    for item in [*fp.GraphicalItems(), fp.Reference(), fp.Value()]:
        if item.GetLayer() not in layers:
            continue
        if item.GetClass() == "PCB_SHAPE":
            w = item.GetWidth()
            if silk.widened(w) != w:
                item.SetWidth(silk.widened(w))
                n += 1
        elif hasattr(item, "GetTextThickness"):
            w = item.GetTextThickness()
            if silk.widened(w) != w:
                item.SetTextThickness(silk.widened(w))
                n += 1
    return n


def rect(board, origin, x1, y1, x2, y2, layer, width):
    x0, y0 = origin
    shape = pcbnew.PCB_SHAPE(board)
    shape.SetShape(pcbnew.SHAPE_T_RECT)
    shape.SetStart(pcbnew.VECTOR2I(mm(x0 + x1), mm(y0 + y1)))
    shape.SetEnd(pcbnew.VECTOR2I(mm(x0 + x2), mm(y0 + y2)))
    shape.SetLayer(layer)
    shape.SetWidth(mm(width))
    board.Add(shape)


MODULE_OUTLINE_WIDTH = 0.15


def silk_layer(side):
    """board.toml's side of a [silk] line or text: "back", or the front."""
    return pcbnew.B_SilkS if side == "back" else pcbnew.F_SilkS


def silk_segment(board, origin, line, width=MODULE_OUTLINE_WIDTH):
    """One straight silkscreen line, [x0, y0, x1, y1] relative to the origin,
    on F.SilkS, or on B.SilkS with a fifth item "back"."""
    x0, y0 = origin
    ax, ay, bx, by = line[:4]
    shape = pcbnew.PCB_SHAPE(board)
    shape.SetShape(pcbnew.SHAPE_T_SEGMENT)
    shape.SetStart(pcbnew.VECTOR2I(mm(x0 + ax), mm(y0 + ay)))
    shape.SetEnd(pcbnew.VECTOR2I(mm(x0 + bx), mm(y0 + by)))
    shape.SetLayer(silk_layer("back" if line[4:] == ["back"] else None))
    shape.SetWidth(mm(width))
    board.Add(shape)


def silk_text(board, origin, text, x, y, size=1.0, side=None):
    t = pcbnew.PCB_TEXT(board)
    t.SetText(text)
    t.SetPosition(pcbnew.VECTOR2I(mm(origin[0] + x), mm(origin[1] + y)))
    t.SetLayer(silk_layer(side))
    t.SetMirrored(side == "back")
    t.SetTextSize(pcbnew.VECTOR2I(mm(size), mm(size)))
    # JLCPCB's silkscreen minimums are ~1.0 mm height and ~0.15 mm stroke.
    t.SetTextThickness(mm(max(0.16, size * 0.15)))
    board.Add(t)


# A cut line's "CUT" label sits this far from the line, on its left-hand side.
CUT_LABEL_OFFSET = 1.0
CUT_LABEL_SIZE = 1.0
CUT_LINE_WIDTH = 0.15


def keepout(board, origin, k, clears=()):
    """A rule area over board.toml keepout `k`: no copper of any kind inside,
    less each mouse-bite tab's `clears` rectangle."""
    x0, y0 = origin
    zone = pcbnew.ZONE(board)
    zone.SetIsRuleArea(True)
    zone.SetDoNotAllowTracks(True)
    zone.SetDoNotAllowVias(True)
    zone.SetDoNotAllowPads(True)
    zone.SetDoNotAllowFootprints(True)
    zone.SetDoNotAllowZoneFills(True)
    zone.SetLayerSet(pcbnew.LSET.AllCuMask(board.GetCopperLayerCount()))
    zone.SetZoneName(k["name"])
    rx0, ry0, rx1, ry1 = k["rect"]
    outline = zone.Outline()
    outline.NewOutline()
    for x, y in ((rx0, ry0), (rx1, ry0), (rx1, ry1), (rx0, ry1)):
        outline.Append(mm(x0 + x), mm(y0 + y))
    for cx0, cy0, cx1, cy1 in clears:
        if cx0 >= rx1 or rx0 >= cx1 or cy0 >= ry1 or ry0 >= cy1:
            continue
        cut = pcbnew.SHAPE_POLY_SET()
        cut.NewOutline()
        for x, y in ((cx0, cy0), (cx1, cy0), (cx1, cy1), (cx0, cy1)):
            cut.Append(mm(x0 + x), mm(y0 + y))
        outline.BooleanSubtract(cut)
    board.Add(zone)


def mouse_bite_tab(board, origin, tab, hole_mm):
    """A board-only footprint of non-plated holes: one mouse-bite tab."""
    x0, y0 = origin
    fp = pcbnew.FOOTPRINT(board)
    # A named, library-less id: with an empty one KiCad's Specctra export names
    # the image "", Freerouting writes it back unquoted, and the session import
    # fails. No library nickname, so DRC's library check skips it.
    fp.SetFPID(pcbnew.LIB_ID("", "MouseBites"))
    fp.SetReference(tab["name"])
    fp.SetValue("MouseBites")
    fp.SetAttributes(
        pcbnew.FP_BOARD_ONLY
        | pcbnew.FP_EXCLUDE_FROM_BOM
        | pcbnew.FP_EXCLUDE_FROM_POS_FILES
    )
    fp.SetUuid(pcbnew.KIID(tab["uuid"]))
    ax, ay = tab["at"]
    fp.SetPosition(pcbnew.VECTOR2I(mm(x0 + ax), mm(y0 + ay)))
    board.Add(fp)
    fp.Reference().SetVisible(False)
    fp.Value().SetVisible(False)
    for hx, hy in tab["holes"]:
        pad = pcbnew.PAD(fp)
        pad.SetAttribute(pcbnew.PAD_ATTRIB_NPTH)
        pad.SetShape(pcbnew.PAD_SHAPE_CIRCLE)
        pad.SetSize(pcbnew.VECTOR2I(mm(hole_mm), mm(hole_mm)))
        pad.SetDrillSize(pcbnew.VECTOR2I(mm(hole_mm), mm(hole_mm)))
        pad.SetLayerSet(pcbnew.PAD.UnplatedHoleMask())
        pad.SetNumber("")
        fp.Add(pad)
        pad.SetPosition(pcbnew.VECTOR2I(mm(x0 + hx), mm(y0 + hy)))


def _segment(board, start, end, width, layer, net):
    seg = pcbnew.PCB_TRACK(board)
    seg.SetStart(start)
    seg.SetEnd(end)
    seg.SetWidth(width)
    seg.SetLayer(layer)
    seg.SetNet(net)
    seg.SetLocked(True)
    board.Add(seg)


def _pad_under(board, at, net_name, layer):
    for fp in board.GetFootprints():
        for pad in fp.Pads():
            if (
                pad.GetNetname() == net_name
                and pad.IsOnLayer(layer)
                and pad.HitTest(at)
            ):
                return pad
    return None


def fixed_track(board, origin, tr):
    """board.toml [[tracks]] entry `tr`, as locked segments: the DSN exports
    them in (wiring ...) as fixed, and Freerouting routes around them.

    An end on a pad of the track's net also gets a short segment on to the
    pad's exact centre, no wider than the pad: Freerouting joins a wire to a
    pin only where the wire ends on the pin's centre, and board.toml's points
    are rounded (an 0805 pad sits at +-1.0375 mm), so without it every fixed
    track counted as unconnected and Freerouting never finished a route
    (#1280). The segment stays inside the pad, so the copper is unchanged.
    """
    x0, y0 = origin
    net = board.FindNet(tr["net"])
    if net is None:
        sys.exit(f"[[tracks]] {tr['name']!r}: net {tr['net']!r} is not on the board")
    layer = board.GetLayerID(tr["layer"])
    width = mm(tr["width_mm"])
    pts = [pcbnew.VECTOR2I(mm(x0 + x), mm(y0 + y)) for x, y in tr["points"]]
    for a, b in zip(pts, pts[1:]):
        _segment(board, a, b, width, layer, net)
    for end in (pts[0], pts[-1]):
        pad = _pad_under(board, end, tr["net"], layer)
        if pad is None or pad.GetPosition() == end:
            continue
        size = pad.GetSize(layer)
        _segment(board, end, pad.GetPosition(), min(width, size.x, size.y), layer, net)


def fixed_via(board, origin, v):
    """board.toml [[vias]] entry `v`, a locked through via: the DSN exports it
    in (wiring ...) as fixed, beside the [[tracks]] segments that end on it."""
    x0, y0 = origin
    net = board.FindNet(v["net"])
    if net is None:
        sys.exit(f"[[vias]] {v['name']!r}: net {v['net']!r} is not on the board")
    via = pcbnew.PCB_VIA(board)
    via.SetPosition(pcbnew.VECTOR2I(mm(x0 + v["at"][0]), mm(y0 + v["at"][1])))
    via.SetWidth(mm(v["via_um"][0] / 1000.0))
    via.SetDrill(mm(v["via_um"][1] / 1000.0))
    via.SetNet(net)
    via.SetLocked(True)
    board.Add(via)


def cutout(board, origin, c):
    """A circular hole through the board: board.toml cutout `c` on Edge.Cuts."""
    x0, y0 = origin
    cx, cy = c["center"]
    shape = pcbnew.PCB_SHAPE(board)
    shape.SetShape(pcbnew.SHAPE_T_CIRCLE)
    shape.SetCenter(pcbnew.VECTOR2I(mm(x0 + cx), mm(y0 + cy)))
    shape.SetEnd(pcbnew.VECTOR2I(mm(x0 + cx + c["diameter"] / 2), mm(y0 + cy)))
    shape.SetLayer(pcbnew.Edge_Cuts)
    shape.SetWidth(mm(0.1))
    board.Add(shape)


def cut_line(board, origin, line):
    """The saw line on F.SilkS and B.SilkS, each with a "CUT" label beside it."""
    x0, y0 = origin
    ax, ay, bx, by = line
    dx, dy = bx - ax, by - ay
    length = math.hypot(dx, dy)
    # Readable text: an angle in (-90, 90]; KiCad angles run counter-clockwise
    # with y down.
    angle = -math.degrees(math.atan2(dy, dx))
    if angle <= -90:
        angle += 180
    elif angle > 90:
        angle -= 180
    nx, ny = dy / length, -dx / length
    mx = (ax + bx) / 2 + nx * CUT_LABEL_OFFSET
    my = (ay + by) / 2 + ny * CUT_LABEL_OFFSET
    for layer, mirrored in ((pcbnew.F_SilkS, False), (pcbnew.B_SilkS, True)):
        shape = pcbnew.PCB_SHAPE(board)
        shape.SetShape(pcbnew.SHAPE_T_SEGMENT)
        shape.SetStart(pcbnew.VECTOR2I(mm(x0 + ax), mm(y0 + ay)))
        shape.SetEnd(pcbnew.VECTOR2I(mm(x0 + bx), mm(y0 + by)))
        shape.SetLayer(layer)
        shape.SetWidth(mm(CUT_LINE_WIDTH))
        board.Add(shape)
        t = pcbnew.PCB_TEXT(board)
        t.SetText("CUT")
        t.SetPosition(pcbnew.VECTOR2I(mm(x0 + mx), mm(y0 + my)))
        t.SetLayer(layer)
        t.SetTextSize(pcbnew.VECTOR2I(mm(CUT_LABEL_SIZE), mm(CUT_LABEL_SIZE)))
        t.SetTextThickness(mm(0.16))
        t.SetTextAngleDegrees(angle)
        t.SetMirrored(mirrored)
        board.Add(t)


def place(board, spec):
    """Load, annotate and place every component; ref -> footprint."""
    origin = spec["origin"]
    silk = spec["silk"]
    hidden = set(silk["hidden_refs"])
    footprints = {}
    for comp in spec["components"]:
        ref = comp["ref"]
        fp = load_footprint(comp)
        widen_silk(fp)
        fp.SetReference(ref)
        fp.SetValue(comp["value"])
        fp.SetPath(pcbnew.KIID_PATH(comp["path"]))
        # KiCad saves footprints, and exports the DSN, in UUID order; a fixed
        # UUID makes every run order them the same (#763).
        fp.SetUuid(pcbnew.KIID(comp["uuid"]))
        # Custom symbol fields (LCSC) go onto the footprint for the BOM and DRC
        # parity. SetField() creates them visible on F.Silkscreen, so hide them.
        for name, text in comp["fields"]:
            if not text:
                continue
            fp.SetField(name, text)
            fp.GetField(name).SetLayer(pcbnew.F_Fab)
            fp.GetField(name).SetVisible(False)
        x, y, rot = comp["at"][:3]
        fp.SetPosition(pcbnew.VECTOR2I(mm(origin[0] + x), mm(origin[1] + y)))
        fp.SetOrientationDegrees(rot)
        board.Add(fp)
        if comp["at"][3:] == ["back"]:
            # KiCad's own flip, about the anchor; with the rotation then set as
            # seen from the top, the footprint ends up mirrored top to bottom.
            # Flip() before Add() segfaults: it needs the board's layer stack.
            # The silk below comes after it, or the flip would mirror a
            # reference position too.
            fp.Flip(fp.GetPosition(), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
            fp.SetOrientationDegrees(rot)
        if ref in hidden:
            fp.Reference().SetVisible(False)
        ref_silk(fp, ref, silk, origin)
        footprints[ref] = fp
    # After every footprint is placed: a line is clipped against all the
    # board's pads, as the XIAO's outline crosses the header J2 under it.
    for fp in footprints.values():
        clip_silk(fp, board)
    return footprints


def ref_silk(fp, ref, silk_spec, origin):
    """The reference's board.toml position and size, if it sets them."""
    if ref in silk_spec["ref_positions"]:
        rx, ry = silk_spec["ref_positions"][ref]
        fp.Reference().SetPosition(
            pcbnew.VECTOR2I(mm(origin[0] + rx), mm(origin[1] + ry))
        )
    if ref in silk_spec["ref_sizes"]:
        size = mm(silk_spec["ref_sizes"][ref])
        fp.Reference().SetTextSize(pcbnew.VECTOR2I(size, size))
        fp.Reference().SetTextThickness(max(mm(0.16), int(size * 0.15)))


SILK_MASK = ((pcbnew.F_SilkS, pcbnew.F_Mask), (pcbnew.B_SilkS, pcbnew.B_Mask))
# Marks a footprint clip_silk() edited; kicad.check.SILK_FIELD reads it.
SILK_FIELD = "Silk"


def silk_lines(item):
    """A footprint silkscreen shape as straight lines, or None if it is curved."""
    shape = item.GetShape()
    if shape == pcbnew.SHAPE_T_SEGMENT:
        a, b = item.GetStart(), item.GetEnd()
        return [((a.x, a.y), (b.x, b.y))]
    if shape in (pcbnew.SHAPE_T_RECT, pcbnew.SHAPE_T_POLY):
        points = (
            item.GetRectCorners()
            if shape == pcbnew.SHAPE_T_RECT
            else item.GetPolyPoints()
        )
        corners = [(c.x, c.y) for c in points]
        return list(zip(corners, corners[1:] + corners[:1]))
    return None


# How far inside the board outline clip_silk() keeps footprint silkscreen.
EDGE_SILK_INSET_MM = 0.25


def clip_silk(fp, board):
    """Cut every piece of a footprint's silkscreen lines that JLCPCB would delete.

    Run on a placed footprint (the pads' mask expansion needs the board). A
    line within silk.clearance() of any board pad's mask opening on its own
    side, the footprint's or another's, loses that piece; a rectangle or
    polygon outline is first split into its edges. What is left of the original
    is drawn as new line segments and the original moves to Cmts.User, not
    removed (Remove() breaks later SWIG calls, the carrier-pcb skill's trap 1).
    Arcs and circles are left alone; the DRC rule reports any that come too
    close. A line also loses whatever lies outside the board outline less
    EDGE_SILK_INSET_MM: a part that overhangs an edge on purpose (a USB-C
    receptacle flush with it, #1280) would otherwise fail DRC's
    silk_edge_clearance. Returns how many shapes were cut.
    """
    n = 0
    edge = board.GetBoardEdgesBoundingBox()
    inset = mm(EDGE_SILK_INSET_MM)
    edge.Inflate(-inset)

    def off_board(a, b):
        return not (
            edge.Contains(pcbnew.VECTOR2I(*a)) and edge.Contains(pcbnew.VECTOR2I(*b))
        )

    for silk_layer, mask_layer in SILK_MASK:
        box = fp.GetBoundingBox(False)
        box.Inflate(mm(1))
        pads = [
            p
            for p in board.GetPads()
            if p.IsOnLayer(mask_layer) and box.Intersects(p.GetBoundingBox())
        ]
        if not pads and edge.Contains(fp.GetBoundingBox(False)):
            continue
        for item in list(fp.GraphicalItems()):
            if item.GetClass() != "PCB_SHAPE" or item.GetLayer() != silk_layer:
                continue
            if item.IsAnyFill():
                continue
            lines = silk_lines(item)
            if lines is None:
                continue
            width = item.GetWidth()
            shapes = [
                (
                    p.GetEffectiveShape(mask_layer),
                    silk.clearance(width, p.GetSolderMaskExpansion(mask_layer)),
                )
                for p in pads
            ]

            def blocked(a, b, shapes=shapes):
                if off_board(a, b):
                    return True
                seg = pcbnew.SEG(pcbnew.VECTOR2I(*a), pcbnew.VECTOR2I(*b))
                return any(shape.Collide(seg, gap) for shape, gap in shapes)

            kept = [
                piece
                for a, b in lines
                for piece in silk.clip_segment(a, b, blocked, mm(0.05), mm(0.2))
            ]
            if kept == lines:
                continue
            n += 1
            for (ax, ay), (bx, by) in kept:
                seg = pcbnew.PCB_SHAPE(fp)
                seg.SetShape(pcbnew.SHAPE_T_SEGMENT)
                seg.SetStart(pcbnew.VECTOR2I(ax, ay))
                seg.SetEnd(pcbnew.VECTOR2I(bx, by))
                seg.SetLayer(silk_layer)
                seg.SetWidth(width)
                fp.Add(seg)
            item.SetLayer(pcbnew.Cmts_User)
    if n:
        # KiCad now reports the footprint as differing from its library copy;
        # kicad.check excuses that for footprints carrying this field.
        fp.SetField(
            SILK_FIELD,
            "clipped 0.15 mm clear of pads and inside the edge (build_board.clip_silk)",
        )
        fp.GetField(SILK_FIELD).SetLayer(pcbnew.F_Fab)
        fp.GetField(SILK_FIELD).SetVisible(False)
    return n


def assign_nets(board, spec, footprints):
    for net in spec["nets"]:
        info = pcbnew.NETINFO_ITEM(board, net["name"])
        board.Add(info)
        for ref, pin in net["nodes"]:
            if ref not in footprints:
                sys.exit(f"net {net['name']}: {ref} is not a component")
            pads = [p for p in footprints[ref].Pads() if p.GetNumber() == pin]
            if not pads:
                sys.exit(f"{ref} has no pad {pin}")
            for pad in pads:
                pad.SetNet(info)


def save(board, pcb):
    """board.Save(pcb), keeping the hand-kept .kicad_pro beside it byte for byte.

    Saving a NewBoard() board over an existing project rewrites that project's
    schematic.top_level_sheets to [] (KiCad 10.0.6), which unlinks the
    schematic and fails `kicad.schematic --check`.
    """
    pro = os.path.splitext(pcb)[0] + ".kicad_pro"
    kept = None
    if os.path.exists(pro):
        with open(pro, "rb") as f:
            kept = f.read()
    board.Save(pcb)
    if kept is not None:
        with open(pro, "wb") as f:
            f.write(kept)


def build(spec):
    origin = spec["origin"]
    width, height = spec["size"]
    # A fresh board every run. Clearing a loaded one does not work: after
    # board.Remove() of its footprints, SWIG returns untyped objects for every
    # later call (KiCad 10.0.6). NewBoard() also writes a .kicad_pro beside the
    # file, so it is created in a scratch directory and saved to the pcb path.
    scratch = tempfile.mkdtemp(prefix="carrier-")
    try:
        board = pcbnew.NewBoard(os.path.join(scratch, "carrier.kicad_pcb"))
        rect(board, origin, 0, 0, width, height, pcbnew.Edge_Cuts, 0.1)
        for c in spec["cutouts"]:
            cutout(board, origin, c)
        panel = spec.get("panel")
        for x1, y1, x2, y2 in panel["slots"] if panel else ():
            rect(board, origin, x1, y1, x2, y2, pcbnew.Edge_Cuts, 0.1)
        for x1, y1, x2, y2 in spec["silk"]["rects"]:
            rect(board, origin, x1, y1, x2, y2, pcbnew.F_SilkS, 0.15)
        for line in silk_lines_of(spec):
            silk_segment(board, origin, line)
        footprints = place(board, spec)
        assign_nets(board, spec, footprints)
        for text in spec["silk"]["texts"]:
            x, y = text["at"]
            silk_text(board, origin, text["text"], x, y, text["size"], text.get("side"))
        if panel:
            for tab in panel["tabs"]:
                mouse_bite_tab(board, origin, tab, panel["hole_mm"])
        else:
            for line in spec["silk"]["cut_lines"]:
                cut_line(board, origin, line)
        clears = [tab["clear"] for tab in panel["tabs"]] if panel else []
        for k in spec["keepouts"]:
            keepout(board, origin, k, clears)
        for tr in spec.get("tracks", []):
            fixed_track(board, origin, tr)
        for v in spec.get("vias", []):
            fixed_via(board, origin, v)
        save(board, spec["pcb"])
    finally:
        shutil.rmtree(scratch)
    return len(footprints)


def move_texts(board, spec):
    """Each board.toml [silk] texts entry's position on a loaded board.

    A text is found by its content on its side; content used more than once
    ("GND") is left where it is, as nothing says which copy moved. An entry
    the board does not have yet, by content and position, is added. Returns
    how many texts were added.
    """
    origin = spec["origin"]
    wanted = {}
    sizes = {}
    for t in spec["silk"]["texts"]:
        key = (t["text"], t.get("side"))
        wanted.setdefault(key, []).append(t["at"])
        sizes[(key, tuple(t["at"]))] = t["size"]
    found = {}
    for d in board.GetDrawings():
        if d.GetClass() == "PCB_TEXT":
            found.setdefault((d.GetText(), d.GetLayer()), []).append(d)
    added = 0
    for key, ats in wanted.items():
        text, side = key
        items = found.get((text, silk_layer(side)), [])
        if len(ats) == 1 and len(items) == 1:
            x, y = ats[0]
            items[0].SetPosition(pcbnew.VECTOR2I(mm(origin[0] + x), mm(origin[1] + y)))
            continue
        placed = [(i.GetPosition().x, i.GetPosition().y) for i in items]
        for x, y in ats:
            here = (mm(origin[0] + x), mm(origin[1] + y))
            if not any(
                abs(px - here[0]) <= SAME_NM and abs(py - here[1]) <= SAME_NM
                for px, py in placed
            ):
                silk_text(board, origin, text, x, y, sizes[(key, (x, y))], side)
                added += 1
    return added


# Two silkscreen items this close (nm) are the same item: KiCad's 1 nm drift.
SAME_NM = 5


def silk_lines_of(spec):
    """The module outlines' segments and board.toml's own [silk] lines."""
    return [*spec["silk"].get("outline_lines", []), *spec["silk"].get("lines", [])]


def add_outline_lines(board, spec):
    """Each silkscreen line the board lacks on its side; returns how many."""
    origin = spec["origin"]
    have = []
    for d in board.GetDrawings():
        if (
            d.GetClass() == "PCB_SHAPE"
            and d.GetLayer() in (pcbnew.F_SilkS, pcbnew.B_SilkS)
            and d.GetShape() == pcbnew.SHAPE_T_SEGMENT
        ):
            a, b, on = d.GetStart(), d.GetEnd(), d.GetLayer()
            have += [(on, a.x, a.y, b.x, b.y), (on, b.x, b.y, a.x, a.y)]
    added = 0
    for line in silk_lines_of(spec):
        ax, ay, bx, by = line[:4]
        on = silk_layer("back" if line[4:] == ["back"] else None)
        want = (
            mm(origin[0] + ax),
            mm(origin[1] + ay),
            mm(origin[0] + bx),
            mm(origin[1] + by),
        )
        if not any(
            h[0] == on and all(abs(u - v) <= SAME_NM for u, v in zip(want, h[1:]))
            for h in have
        ):
            silk_segment(board, origin, line)
            added += 1
    return added


def resilk(spec):
    """Re-apply reference and text placement and pad clipping to the routed board.

    For a silkscreen-only change (board.toml [silk] ref_positions, ref_sizes,
    a text's position, a new text or module outline, or a change to
    clip_silk) to a board already routed and
    reviewed: its copper is left exactly as it is, where `build` would need
    a new Freerouting run. A clipped footprint's moved-aside originals are
    skipped, so a second run cuts nothing more. Returns how many shapes
    were cut.
    """
    board = pcbnew.LoadBoard(spec["pcb"])
    by_ref = {fp.GetReference(): fp for fp in board.GetFootprints()}
    texts = move_texts(board, spec)
    lines = add_outline_lines(board, spec)
    print(f"added {texts} silkscreen texts and {lines} silkscreen lines")
    n = 0
    for comp in spec["components"]:
        fp = by_ref[comp["ref"]]
        ref_silk(fp, comp["ref"], spec["silk"], spec["origin"])
        n += clip_silk(fp, board)
    save(board, spec["pcb"])
    return n


def main(argv):
    args = [a for a in argv[1:] if a != "--silk-only"]
    if len(args) != 1:
        sys.exit(__doc__)
    with open(args[0]) as f:
        spec = json.load(f)
    if "--silk-only" in argv:
        n = resilk(spec)
        print(f"clipped {n} silkscreen shapes, wrote {spec['pcb']}")
        return
    n = build(spec)
    print(f"placed {n} footprints, wrote {spec['pcb']}")


if __name__ == "__main__":
    main(sys.argv)
