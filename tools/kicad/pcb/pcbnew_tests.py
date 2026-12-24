"""Unit tests of the pcb/ scripts that need pcbnew: boards built in memory.

    $KICAD_PYTHON tools/kicad/pcb/pcbnew_tests.py

Runs under KiCad 10.0.6's Python (3.9), so it lives beside the scripts, which
`unittest discover` does not reach; `tools/kicad/test_pcbnew.py` runs it from
the ordinary suite, or skips where that KiCad is missing (CI). Nothing is
routed: Freerouting is not needed.
"""

import os
import sys
import tempfile
import unittest

import pcbnew

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import precheck
import route_board

SIGNAL = {"track_um": 300, "clearance_um": 200, "via_um": [600, 300]}
POWER = {
    "name": "power",
    "nets": ["VBAT"],
    "track_um": 1000,
    "clearance_um": 300,
    "via_um": [1000, 500],
}
FANOUT = {
    "nets": ["GND"],
    "via_um": [600, 300],
    "track_um": 400,
    "reach_mm": 2.0,
    "in_pad": [],
    "in_pad_vias": {},
    "exempt": [],
    "own": [],
    "required": [],
}

POUR = {
    "clearance_mm": 0.3,
    "min_thickness_mm": 0.25,
    "thermal_gap_mm": 0.3,
    "spoke_mm": 0.35,
    "stitch": {"pitch_mm": 5.0, "via_um": [600, 300]},
}


def mm(v):
    return pcbnew.FromMM(v)


def at(x, y):
    return pcbnew.VECTOR2I(mm(x), mm(y))


class Layout:
    """A 40 x 40 mm board with its origin at (0, 0), and the parts put on it."""

    def __init__(self, **spec):
        self.board = pcbnew.BOARD()
        edge = pcbnew.PCB_SHAPE(self.board, pcbnew.SHAPE_T_RECT)
        edge.SetStart(at(0, 0))
        edge.SetEnd(at(40, 40))
        edge.SetLayer(pcbnew.Edge_Cuts)
        self.board.Add(edge)
        self.spec = {
            "origin": [0, 0],
            "classes": [],
            "signal": SIGNAL,
            "tracks": [],
            "vias": [],
            "fanout": None,
        }
        self.spec.update(spec)

    def net(self, name):
        net = self.board.FindNet(name)
        if net is None:
            net = pcbnew.NETINFO_ITEM(self.board, name)
            self.board.Add(net)
        return net

    def part(self, ref, x, y, pads):
        """A footprint at (x, y); `pads` is [(number, net, dx, dy, w, h)], SMD, F.Cu."""
        fp = pcbnew.FOOTPRINT(self.board)
        fp.SetReference(ref)
        fp.SetPosition(at(x, y))
        self.board.Add(fp)
        for number, net, dx, dy, w, h in pads:
            pad = pcbnew.PAD(fp)
            pad.SetNumber(number)
            pad.SetAttribute(pcbnew.PAD_ATTRIB_SMD)
            pad.SetShape(pcbnew.PAD_SHAPE_RECTANGLE)
            pad.SetSize(pcbnew.VECTOR2I(mm(w), mm(h)))
            pad.SetLayerSet(pcbnew.PAD.SMDMask())
            fp.Add(pad)
            pad.SetPosition(at(x + dx, y + dy))
            pad.SetNet(self.net(net))
        return fp

    def track(self, net, *points, width=0.3, locked=True, name="t"):
        for a, b in zip(points, points[1:]):
            seg = pcbnew.PCB_TRACK(self.board)
            seg.SetStart(at(*a))
            seg.SetEnd(at(*b))
            seg.SetWidth(mm(width))
            seg.SetLayer(pcbnew.F_Cu)
            seg.SetNet(self.net(net))
            seg.SetLocked(locked)
            self.board.Add(seg)
        if locked:
            self.spec["tracks"].append(
                {
                    "name": name,
                    "net": net,
                    "layer": "F.Cu",
                    "width_mm": width,
                    "points": [list(p) for p in points],
                }
            )

    def via(self, net, x, y, diameter=0.6, drill=0.3, locked=False):
        via = pcbnew.PCB_VIA(self.board)
        via.SetPosition(at(x, y))
        via.SetWidth(mm(diameter))
        via.SetDrill(mm(drill))
        via.SetNet(self.net(net))
        via.SetLocked(locked)
        self.board.Add(via)
        return via

    def vias(self):
        return [t for t in self.board.GetTracks() if t.GetClass() == "PCB_VIA"]


def capacitor(layout, ref, x, y, first, second):
    """An 0805 on end: pad 1 above pad 2."""
    return layout.part(
        ref, x, y, [("1", first, 0, -1, 1.4, 1.0), ("2", second, 0, 1, 1.4, 1.0)]
    )


class FixedConflicts(unittest.TestCase):
    def conflicts(self, layout):
        # Saved and loaded, as route_board.py gets it: a board built in memory
        # answers GetOwnClearance() with 0 until it is.
        with tempfile.TemporaryDirectory(prefix="precheck-") as tmp:
            path = os.path.join(tmp, "t.kicad_pcb")
            pcbnew.NewBoard(path)  # writes the .kicad_pro beside it
            pcbnew.SaveBoard(path, layout.board)
            board = pcbnew.LoadBoard(path)
            return precheck.fixed_conflicts(board, layout.spec)

    def test_a_track_through_its_own_parts_other_pad(self):
        # #1280: "charger BAT, C17 to J3 +" ran from C17's "+" down through its
        # GND pad
        b = Layout()
        capacitor(b, "C17", 20, 10, "PACK_IN", "GND")
        b.part("J3", 20, 20, [("2", "PACK_IN", 0, 0, 2, 2)])
        b.track("PACK_IN", (20, 9), (20, 20), name="charger BAT, C17 to J3 +")
        (found,) = self.conflicts(b)
        self.assertIn("'charger BAT, C17 to J3 +'", found)
        self.assertIn("touches pad C17:2 (GND)", found)

    def test_the_boards_clearance_is_the_limit(self):
        # pad edge at x 20.7; a 0.3 mm track's edge is 0.15 mm short of its centre
        for gap, count in ((0.19, 1), (0.2, 0), (0.25, 0)):
            with self.subTest(gap=gap):
                b = Layout()
                capacitor(b, "C1", 20, 10, "A", "GND")
                b.track("B", (20.85 + gap, 5), (20.85 + gap, 15))
                found = self.conflicts(b)
                self.assertEqual(len(found), 2 * count, found)
                for line in found:
                    self.assertIn("comes within 0.2 mm of", line)

    def test_two_fixed_tracks_are_one_conflict(self):
        # Each ends on pads: KiCad gives crossing tracks that reach none one net
        b = Layout()
        for ref, net, x, y in (("P1", "A", 5, 5), ("P2", "B", 10, 2)):
            b.part(ref, x, y, [("1", net, 0, 0, 1, 1)])
        b.track("A", (5, 5), (15, 5), name="a")
        b.track("B", (10, 2), (10, 8), name="b")
        (found,) = self.conflicts(b)
        self.assertIn("[[tracks]] 'a'", found)
        self.assertIn("[[tracks]] 'b'", found)

    def test_a_fixed_via_is_checked_on_both_layers(self):
        b = Layout(vias=[{"name": "v", "net": "A", "at": [10, 10]}])
        b.via("A", 10, 10, locked=True)
        b.track("B", (5, 10.5), (15, 10.5))
        self.assertEqual(len(self.conflicts(b)), 1)

    def test_its_own_net_and_the_other_layer_do_not_count(self):
        b = Layout()
        capacitor(b, "C1", 20, 10, "A", "A")
        b.track("A", (20, 5), (20, 15))
        other = capacitor(b, "C2", 10, 10, "GND", "GND")
        for pad in other.Pads():
            layers = pcbnew.LSET()
            layers.AddLayer(pcbnew.B_Cu)
            pad.SetLayerSet(layers)
        b.track("B", (10, 5), (10, 15))
        self.assertEqual(self.conflicts(b), [])


class WalledIn(unittest.TestCase):
    def walled(self, layout):
        rules = precheck.net_rules(layout.board, layout.spec)
        return precheck.walled_in(layout.board, layout.spec, rules)

    def boxed(self, gap, **spec):
        """R1:1 (net A) with a fixed B track round it, `gap` mm open at the top,
        and the rest of A elsewhere."""
        b = Layout(**spec)
        b.part("R1", 20, 20, [("1", "A", 0, 0, 1.0, 1.0)])
        b.part("R2", 5, 5, [("1", "A", 0, 0, 1.0, 1.0)])
        half = gap / 2 + 0.15
        b.track(
            "B",
            (20 - half, 19),
            (19, 19),
            (19, 21),
            (21, 21),
            (21, 19),
            (20 + half, 19),
        )
        return b

    def test_an_open_pad_is_not_reported(self):
        b = Layout()
        b.part("R1", 20, 20, [("1", "A", 0, 0, 1.0, 1.0)])
        b.part("R2", 5, 5, [("1", "A", 0, 0, 1.0, 1.0)])
        self.assertEqual(self.walled(b), [])

    def test_the_way_out_must_take_the_track_and_two_clearances(self):
        # 0.3 mm track + 2 x 0.2 mm clearance = 0.7 mm
        (found,) = self.walled(self.boxed(0.6))
        self.assertTrue(found.startswith("R1:1 (A): no 0.3 mm track with 0.2 mm"))
        self.assertEqual(self.walled(self.boxed(0.75)), [])

    def test_the_nets_class_sets_the_width(self):
        power = dict(POWER, nets=["A"])
        self.assertEqual(self.walled(self.boxed(1.4)), [])
        self.assertEqual(len(self.walled(self.boxed(1.4, classes=[power]))), 1)

    def test_a_pad_whose_net_is_already_joined_is_not_reported(self):
        b = self.boxed(0.6)
        b.board.FindFootprintByReference("R2").Pads()[0].SetNet(b.net("C"))
        self.assertEqual(self.walled(b), [])

    def test_a_fixed_track_that_leads_out_is_a_way_out(self):
        b = self.boxed(0.7)
        b.track("A", (20, 20), (20, 17))
        self.assertEqual(self.walled(b), [])

    def test_a_route_keepout_walls_a_pad_in(self):
        b = Layout(
            route_keepouts=[
                {"name": "ring", "layer": "F.Cu", "rect": r}
                for r in (
                    [18, 18, 22, 19.3],
                    [18, 20.7, 22, 22],
                    [18, 19, 19.3, 21],
                    [20.7, 19, 22, 21],
                )
            ]
        )
        b.part("R1", 20, 20, [("1", "A", 0, 0, 1.0, 1.0)])
        b.part("R2", 5, 5, [("1", "A", 0, 0, 1.0, 1.0)])
        self.assertEqual(len(self.walled(b)), 1)

    def test_an_in_pad_pad_is_left_out(self):
        fan = dict(FANOUT, in_pad=["R1:1"])
        self.assertEqual(self.walled(self.boxed(0.6, fanout=fan)), [])

    def test_a_fine_pitch_pin_may_be_left_by_a_necked_track(self):
        # a power net on a 0.3 mm pin at 0.65 mm pitch: Freerouting necks it
        b = Layout(classes=[POWER])
        pins = [
            (str(n + 1), net, (n - 1) * 0.65, 0, 0.3, 1.5)
            for n, net in enumerate(("A", "VBAT", "B"))
        ]
        b.part("U1", 20, 20, pins)
        b.part("C1", 5, 5, [("1", "VBAT", 0, 0, 1, 1)])
        self.assertEqual(self.walled(b), [])


class GrowVias(unittest.TestCase):
    def size(self, via):
        return via.GetWidth(pcbnew.F_Cu), via.GetDrillValue()

    def test_a_small_via_grows_to_its_nets_class(self):
        b = Layout(classes=[POWER])
        small, signal = b.via("VBAT", 10, 10), b.via("A", 20, 10)
        (grown,) = route_board.grow_vias(b.board, b.spec)
        self.assertEqual(grown, "VBAT (10.00, 10.00)")
        self.assertEqual(self.size(small), (mm(1.0), mm(0.5)))
        self.assertEqual(self.size(signal), (mm(0.6), mm(0.3)))

    def test_a_small_drill_alone_grows(self):
        b = Layout(classes=[POWER])
        via = b.via("VBAT", 10, 10, diameter=1.0, drill=0.3)
        self.assertEqual(len(route_board.grow_vias(b.board, b.spec)), 1)
        self.assertEqual(self.size(via), (mm(1.0), mm(0.5)))

    def test_a_via_already_that_size_or_larger_stays(self):
        b = Layout(classes=[POWER])
        b.via("VBAT", 10, 10, diameter=1.0, drill=0.5)
        large = b.via("VBAT", 20, 10, diameter=1.2, drill=0.6)
        self.assertEqual(route_board.grow_vias(b.board, b.spec), [])
        self.assertEqual(self.size(large), (mm(1.2), mm(0.6)))

    def test_a_fixed_via_and_an_in_pad_via_keep_their_own_size(self):
        b = Layout(classes=[POWER], fanout=dict(FANOUT, in_pad=["U1:9"]))
        b.part("U1", 20, 20, [("9", "VBAT", 0, 0, 3, 3)])
        b.via("VBAT", 10, 10, locked=True)
        b.via("VBAT", 21, 21)
        self.assertEqual(route_board.grow_vias(b.board, b.spec), [])


class ViasInPads(unittest.TestCase):
    def problems(self, x, **spec):
        # the pad's edge is at x 20.7, a 0.6 mm via's ring reaches 0.3 mm
        b = Layout(**spec)
        capacitor(b, "C3", 20, 10, "GND", "A")
        b.via("GND", x, 9)
        return route_board.vias_in_pads(b.board, b.spec)

    def test_a_ring_over_the_pads_edge_is_inside(self):
        self.assertEqual(
            self.problems(20.95), ["GND via at (20.95, 9.00) overlaps SMD pad C3:1"]
        )

    def test_clear_of_the_pad(self):
        self.assertEqual(self.problems(21.05), [])

    def test_an_in_pad_pad_may_hold_one(self):
        self.assertEqual(self.problems(20, fanout=dict(FANOUT, in_pad=["C3:1"])), [])
        self.assertEqual(len(self.problems(20, fanout=FANOUT)), 1)

    def test_a_grown_via_can_reach_its_pad(self):
        # trap 42: placed at 0.6 mm beside C3, grown to 1.0 mm over it
        b = Layout(classes=[POWER])
        capacitor(b, "C3", 20, 10, "VBAT", "A")
        b.via("VBAT", 21.1, 9)
        self.assertEqual(route_board.vias_in_pads(b.board, b.spec), [])
        route_board.grow_vias(b.board, b.spec)
        self.assertEqual(len(route_board.vias_in_pads(b.board, b.spec)), 1)

    def test_a_through_hole_pad_is_no_smd_pad(self):
        b = Layout()
        fp = capacitor(b, "J1", 20, 10, "GND", "A")
        for pad in fp.Pads():
            pad.SetAttribute(pcbnew.PAD_ATTRIB_PTH)
            pad.SetDrillSize(pcbnew.VECTOR2I(mm(0.8), mm(0.8)))
            pad.SetLayerSet(pcbnew.PAD.PTHMask())
        b.via("GND", 20, 9)
        self.assertEqual(route_board.vias_in_pads(b.board, b.spec), [])


class FanoutOwnPad(unittest.TestCase):
    """A fanout via clears every pad but its own, its own net's included, and an
    `own` pad takes a via of its own whatever chain already reaches one."""

    def fanout(self, layout, **fan):
        return route_board.fanout(layout.board, dict(FANOUT, **fan), mm(0.2))

    def test_a_via_lands_beside_the_pad_and_clear_of_it(self):
        b = Layout()
        capacitor(b, "C1", 20, 20, "GND", "A")
        self.assertEqual(self.fanout(b), (1, []))
        (via,) = b.vias()
        self.assertEqual(via.GetNetname(), "GND")
        self.assertEqual(route_board.vias_in_pads(b.board, b.spec), [])

    def test_a_via_keeps_out_of_the_next_pin_of_its_own_net(self):
        # trap 37: U7:4's diagonal candidate sat inside U7:3, both GND
        b = Layout()
        pins = [(str(n), "GND", 0, (n - 2) * 0.65, 1.5, 0.4) for n in (1, 2, 3)]
        b.part("U7", 20, 20, pins)
        added, failed = self.fanout(b)
        self.assertEqual((added, failed), (3, []))
        self.assertEqual(route_board.vias_in_pads(b.board, b.spec), [])
        pads = precheck._pads(b.board)
        for via in b.vias():
            # each via's own pad is the one its stub starts in
            stub = next(
                t
                for t in b.board.GetTracks()
                if t.GetClass() == "PCB_TRACK" and t.GetEnd() == via.GetPosition()
            )
            for pad in pads:
                if not pad.HitTest(stub.GetStart()):
                    ring = pcbnew.SHAPE_CIRCLE(via.GetPosition(), mm(0.3))
                    shape = pad.GetEffectiveShape(pcbnew.F_Cu)
                    self.assertFalse(shape.Collide(ring, mm(0.199)))

    def chained(self):
        b = Layout()
        b.part("U1", 20, 20, [("1", "GND", 0, 0, 1, 1)])
        b.via("GND", 25, 20)
        b.track("GND", (20, 20), (25, 20))
        return b

    def test_a_fixed_track_to_a_via_is_enough(self):
        self.assertEqual(self.fanout(self.chained()), (0, []))

    def test_an_own_pad_takes_its_own_as_well(self):
        b = self.chained()
        self.assertEqual(self.fanout(b, own=["U1:1"]), (1, []))
        self.assertEqual(len(b.vias()), 2)

    def test_a_routed_track_to_a_via_is_not(self):
        b = Layout()
        b.part("U1", 20, 20, [("1", "GND", 0, 0, 1, 1)])
        b.via("GND", 25, 20)
        b.track("GND", (20, 20), (25, 20), locked=False)
        self.assertEqual(self.fanout(b), (1, []))

    def test_an_exempt_pad_takes_none(self):
        b = Layout()
        b.part("U1", 20, 20, [("1", "GND", 0, 0, 1, 1)])
        self.assertEqual(self.fanout(b, exempt=["U1:1"]), (0, []))

    def test_a_pad_with_no_room_is_named(self):
        b = Layout()
        b.part("U1", 20, 20, [("1", "GND", 0, 0, 1, 1)])
        b.part("U2", 20, 20, [("1", "A", 0, 1.2, 12, 1), ("2", "A", 0, -1.2, 12, 1)])
        b.part("U3", 20, 20, [("1", "A", 1.2, 0, 1, 12), ("2", "A", -1.2, 0, 1, 12)])
        self.assertEqual(self.fanout(b), (0, ["U1:1"]))


class IslandVias(unittest.TestCase):
    """A pocket of pour that a closed track fences off on F.Cu, B.Cu whole."""

    def pocket(self, side, pads=()):
        b = Layout(pour=POUR)
        far = 10 + side
        b.track("A", (10, 10), (far, 10), (far, far), (10, far), (10, 10))
        b.part("U1", 0, 0, [("1", "GND", 35, 35, 1, 1), *pads])
        return b

    def islands(self, b):
        zones = [
            route_board.pour_zone(
                b.board, layer, b.spec["pour"], "GND", (0, 0, mm(40), mm(40)), 0
            )
            for layer in (pcbnew.F_Cu, pcbnew.B_Cu)
        ]
        pcbnew.ZONE_FILLER(b.board).Fill(zones)
        before = len(b.vias())
        added = route_board.island_vias(b.board, b.spec, zones)
        self.assertEqual(len(b.vias()), before + added)
        return [
            (pcbnew.ToMM(v.GetPosition().x), pcbnew.ToMM(v.GetPosition().y))
            for v in b.vias()[before:]
        ]

    def test_a_pocket_with_a_pad_gets_one_via(self):
        b = self.pocket(5, [("2", "GND", 12.5, 12.5, 1, 1)])
        ((x, y),) = self.islands(b)
        self.assertTrue(10.45 < x < 14.55 and 10.45 < y < 14.55, (x, y))

    def test_the_via_stays_off_the_pads(self):
        # the pad covers the pocket's top-left corner, where the scan starts
        b = self.pocket(5, [("2", "GND", 11.75, 11.75, 2.5, 2.5)])
        self.assertEqual(len(self.islands(b)), 1)
        self.assertEqual(route_board.vias_in_pads(b.board, b.spec), [])

    def test_no_room_no_via(self):
        # a 2.5 mm pad fills the 2.1 mm wide pocket
        b = self.pocket(3, [("2", "GND", 11.5, 11.5, 2.0, 2.0)])
        self.assertEqual(self.islands(b), [])


if __name__ == "__main__":
    unittest.main()
