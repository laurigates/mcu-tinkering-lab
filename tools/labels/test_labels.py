"""Tests for tools/labels: layout invariants, data validation, cut files, candidates.

python3 -m unittest discover -s tools/labels
"""

import io
import json
import re
import subprocess
import sys
import tempfile
import unittest
import unittest.mock
import xml.etree.ElementTree as ET
from pathlib import Path

import labels
import probe
import sendto

HERE = Path(__file__).resolve().parent
DATA = HERE / "data" / "drawers-2026-10.toml"
SVG = "{http://www.w3.org/2000/svg}"
INK = "{http://www.inkscape.org/namespaces/inkscape}"
# sendto_silhouette.py's regmark_settings_from_group() pattern (driver bd63aa8).
DRIVER_NOTES_RE = re.compile(
    r"Left\s*=\s*([-+0-9.eE]+)\s*mm.*?Top\s*=\s*([-+0-9.eE]+)\s*mm.*?"
    r"X\s*=\s*([-+0-9.eE]+)\s*mm.*?Y\s*=\s*([-+0-9.eE]+)\s*mm",
    re.DOTALL,
)


def write_data(text: str) -> Path:
    d = tempfile.mkdtemp()
    p = Path(d) / "d.toml"
    p.write_text(text)
    return p


def synthetic(n_labels: int, n_lids: int, n_strips: int) -> dict:
    lab = {
        "cat": "C",
        "color": "#123456",
        "value": "V",
        "spec": ["s"],
        "foot": "f",
        "render": None,
        "stock": "",
    }
    labs = [
        dict(lab, lid={"value": "V", "spec": ["s"]}) if i < n_lids else dict(lab)
        for i in range(n_labels)
    ]
    strips = [{"color": "#123456", "title": "T", "detail": "D"}] * n_strips
    return {
        "title": "t",
        "regmarks": dict(labels.DEFAULT_REG),
        "gap": labels.DEFAULT_GAP,
        "labels": labs,
        "strips": strips,
    }


class LayoutInvariants(unittest.TestCase):
    def assert_valid(self, data, pages):
        reg, gap = data["regmarks"], data["gap"]
        area = labels.Rect(reg["x"], reg["y"], reg["x"] + reg["w"], reg["y"] + reg["l"])
        blocked = labels.keepouts(reg)
        for page in pages:
            for i, p in enumerate(page):
                r = p.rect
                self.assertTrue(
                    area.x0 <= r.x0
                    and r.x1 <= area.x1
                    and area.y0 <= r.y0
                    and r.y1 <= area.y1,
                    p,
                )
                for b in blocked:
                    self.assertFalse(b.overlaps(r), f"{p} enters a mark keep-out {b}")
                for q in page[i + 1 :]:
                    grown = labels.Rect(
                        r.x0 - gap + 1e-6,
                        r.y0 - gap + 1e-6,
                        r.x1 + gap - 1e-6,
                        r.y1 + gap - 1e-6,
                    )
                    self.assertFalse(
                        grown.overlaps(q.rect), f"{p} and {q} closer than {gap} mm"
                    )

    def test_real_data(self):
        data = labels.load(DATA)
        pages = labels.layout(data)
        self.assert_valid(data, pages)
        self.assertEqual(sum(len(p) for p in pages), 55 + 19 + 8)

    def test_many_stickers_paginate(self):
        data = synthetic(120, 60, 30)
        pages = labels.layout(data)
        self.assertGreater(len(pages), 3)
        self.assert_valid(data, pages)
        self.assertEqual(sum(len(p) for p in pages), 120 + 60 + 30)

    def test_order_kept_and_kind_starts_row(self):
        pages = labels.layout(synthetic(2, 1, 1))
        kinds = [p.kind for p in pages[0]]
        self.assertEqual(kinds, ["label", "label", "lid", "strip"])
        lid, last_label = pages[0][2], pages[0][1]
        self.assertGreater(lid.y, last_label.y, "a new kind starts a new row")

    def test_clear_of_the_printed_marks(self):
        # Mark geometry stated independently of labels.keepouts(), from
        # render_silhouette_regmarks.py: a 5 mm square at (10, 10); 20 mm L arms
        # meeting at (200, 10) and (10, 287). Every sticker stays 2 mm off them.
        marks = [
            labels.Rect(10, 10, 15, 15),
            labels.Rect(180, 10, 200, 10),
            labels.Rect(200, 10, 200, 30),
            labels.Rect(10, 287, 30, 287),
            labels.Rect(10, 267, 10, 287),
        ]
        # The square's whole arm-length corner is the sensor's search window.
        marks.append(labels.Rect(10, 10, 30, 30))
        for page in labels.layout(labels.load(DATA)) + labels.layout(
            synthetic(120, 60, 30)
        ):
            for p in page:
                r = p.rect
                near = labels.Rect(r.x0 - 2, r.y0 - 2, r.x1 + 2, r.y1 + 2)
                for m in marks:
                    hit = (
                        near.x0 < m.x1
                        and m.x0 < near.x1
                        and near.y0 < m.y1
                        and m.y0 < near.y1
                    )
                    self.assertFalse(
                        hit, f"{p.kind} at ({p.x}, {p.y}) within 2 mm of a mark {m}"
                    )

    def test_sizes(self):
        self.assertEqual(
            labels.SIZES["label"][:2], (35.0, 35.0)
        )  # 2.5 mm in from a 40 mm face
        self.assertEqual(
            labels.SIZES["lid"][:2], (18.0, 18.0)
        )  # 1 mm in from a 20 mm face
        self.assertEqual(labels.SIZES["strip"][:2], (80.0, 20.0))  # full size

    def test_inside_portrait2_cut_width(self):
        # Graphtec.py declares the Portrait 2 at 203 mm cutting width.
        pages = labels.layout(labels.load(DATA))
        self.assertLessEqual(max(p.rect.x1 for page in pages for p in page), 203)


class DataValidation(unittest.TestCase):
    BASE = 'schema = 1\n[colors]\nc = "#112233"\n'

    def test_unknown_colour(self):
        p = write_data(
            self.BASE
            + '[[label]]\ncat="a"\ncolor="nope"\nvalue="v"\nspec="s"\nfoot="f"\n'
        )
        with self.assertRaisesRegex(labels.DataError, "not in \\[colors\\]"):
            labels.load(p)

    def test_unknown_render_kind(self):
        p = write_data(
            self.BASE
            + '[[label]]\ncat="a"\ncolor="c"\nvalue="v"\nspec="s"\nfoot="f"\nrender={kind="blob"}\n'
        )
        with self.assertRaisesRegex(labels.DataError, "render kind"):
            labels.load(p)

    def test_bad_band_colour(self):
        p = write_data(
            self.BASE + '[[label]]\ncat="a"\ncolor="c"\nvalue="v"\nspec="s"\nfoot="f"\n'
            'render={kind="axial",bands=["#000000","brown"]}\n'
        )
        with self.assertRaisesRegex(labels.DataError, r"bands\[1\]"):
            labels.load(p)

    def test_missing_field(self):
        p = write_data(
            self.BASE + '[[label]]\ncat="a"\ncolor="c"\nvalue="v"\nfoot="f"\n'
        )
        with self.assertRaisesRegex(labels.DataError, "missing spec"):
            labels.load(p)

    def test_schema(self):
        with self.assertRaisesRegex(labels.DataError, "schema"):
            labels.load(write_data("schema = 2\n"))

    def test_lid_defaults_to_label_value(self):
        p = write_data(
            self.BASE
            + '[[label]]\ncat="a"\ncolor="c"\nvalue="10 nF"\nspec="s"\nfoot="f"\nlid={spec="x"}\n'
        )
        self.assertEqual(
            labels.load(p)["labels"][0]["lid"], {"value": "10 nF", "spec": ["x"]}
        )

    def test_actual_size_default(self):
        p = write_data(
            self.BASE + '[[label]]\ncat="a"\ncolor="c"\nvalue="v"\nspec="s"\nfoot="f"\n'
            'render={kind="chip",l=2,w=1,term=0.4}\n'
            '[[label]]\ncat="a"\ncolor="c"\nvalue="v"\nspec="s"\nfoot="f"\n'
            'render={kind="module",l=20,w=10,pins=0,pcb="#000000"}\n'
        )
        a, b = labels.load(p)["labels"]
        self.assertTrue(a["render"]["actual"])
        self.assertFalse(b["render"]["actual"])

    def test_template_draws_every_kind(self):
        src = (HERE / "render.typ").read_text()
        for kind in labels.RENDER_KINDS:
            self.assertIn(f'r.kind == "{kind}"', src, f"render.typ cannot draw {kind}")


class CutFiles(unittest.TestCase):
    def setUp(self):
        self.out = Path(tempfile.mkdtemp())
        self.pages = labels.build(DATA, self.out)

    def test_one_file_per_page_one_path_per_sticker(self):
        kiss = [f for f in self.out.glob("cut-p*.svg") if "-through" not in f.name]
        self.assertEqual(len(kiss), len(self.pages))
        for n, page in enumerate(self.pages, 1):
            root = ET.parse(self.out / f"cut-p{n}.svg").getroot()
            self.assertEqual(root.get("width"), "210mm")
            self.assertEqual(root.get("viewBox"), "0 0 210 297")
            cut = next(g for g in root.iter(f"{SVG}g") if g.get(f"{INK}label") == "Cut")
            paths = cut.findall(f"{SVG}path")
            self.assertEqual(len(paths), len(page))
            for path, p in zip(paths, page, strict=True):
                d = path.get("d")
                self.assertTrue(d.endswith("Z"), "cut paths are closed")
                x, y = (float(v) for v in d.split()[1].split(","))
                self.assertAlmostEqual(x, p.x + p.r)
                self.assertAlmostEqual(y, p.y)

    def test_regmark_layer_matches_driver(self):
        root = ET.parse(self.out / "cut-p1.svg").getroot()
        layer = next(
            g for g in root.iter(f"{SVG}g") if g.get(f"{INK}label") == "Regmarks"
        )
        ids = {e.get("id") for e in layer}
        self.assertTrue({"regmark-tl", "regmark-tr", "regmark-bl"} <= ids)
        notes = "".join(layer.find(f"{SVG}text").itertext())
        m = DRIVER_NOTES_RE.search(notes)
        self.assertIsNotNone(
            m, "the driver must be able to read the mark geometry back"
        )
        self.assertEqual(
            tuple(float(v) for v in m.groups()), (10.0, 10.0, 190.0, 277.0)
        )

    def test_plan_and_cut_share_positions(self):
        plan = json.loads((self.out / "plan.json").read_text())
        self.assertEqual(len(plan["pages"]), len(self.pages))
        for page_plan, page in zip(plan["pages"], self.pages, strict=True):
            self.assertEqual(
                [(s["x"], s["y"], s["w"], s["h"]) for s in page_plan],
                [(p.x, p.y, p.w, p.h) for p in page],
            )
        self.assertEqual(plan["regmarks"]["arm"], labels.REG_ARM)

    def test_limit_cuts_first_stickers_only(self):
        out = Path(tempfile.mkdtemp())
        labels.build(DATA, out, limit=1)
        root = ET.parse(out / "cut-p1.svg").getroot()
        self.assertEqual(
            len(
                [
                    p
                    for p in root.iter(f"{SVG}path")
                    if p.get("id", "").startswith("cut-")
                ]
            ),
            1,
        )

    def test_rebuild_drops_stale_pages(self):
        (self.out / "cut-p9.svg").write_text("stale")
        labels.build(DATA, self.out)
        self.assertFalse((self.out / "cut-p9.svg").exists())


class Candidates(unittest.TestCase):
    def setUp(self):
        self.stock = Path(tempfile.mkdtemp())
        (self.stock / "items" / "capacitor").mkdir(parents=True)
        (self.stock / "items" / "capacitor" / "c-labelled.toml").write_text(
            'schema = 1\n[item]\nname = "x"\ncategory = "capacitor"\n'
            '[stock]\nmode = "count"\nqty = 1\nverified = "2026-11-01"\n'
        )
        (self.stock / "items" / "capacitor" / "c0603-1u.toml").write_text(
            'schema = 1\n[item]\nname = "0603 ceramic capacitor, 1 µF"\n'
            'category = "capacitor"\npackage = "0603"\n'
            '[stock]\nmode = "count"\nqty = 50\nverified = ""\n'
            '[specs]\nvalue = "1uF"\ndielectric = "X5R"\nunknown = ["voltage"]\n'
            '[[sources]]\norder = "aliexpress/2026-09-19-123"\nqty = 50\n'
        )
        self.data = write_data(
            'schema = 1\n[colors]\nc = "#112233"\n'
            '[[label]]\ncat="a"\ncolor="c"\nvalue="v"\nspec="s"\nfoot="f"\nstock="c-labelled"\n'
        )

    def test_only_unlabelled_items(self):
        out = labels.candidates([self.data], self.stock)
        self.assertIn("1 of 2 parts-stock items", out)
        self.assertNotIn('stock = "c-labelled"', out)
        self.assertIn('stock = "c0603-1u"', out)

    def test_draft_content(self):
        out = labels.candidates([self.data], self.stock)
        self.assertIn('value = "1uF"', out)
        self.assertIn('spec = ["0603 · X5R"]', out)
        self.assertIn('foot = "50 pcs · Aliexpress 09/2026"', out)
        self.assertIn("listing does not state: voltage", out)
        self.assertIn("not counted", out)

    def test_drafts_parse_as_data(self):
        out = labels.candidates([self.data], self.stock).replace(
            'color = "mech"', 'color = "c"'
        )
        p = write_data('schema = 1\n[colors]\nc = "#112233"\n' + out)
        self.assertEqual(len(labels.load(p)["labels"]), 1)

    def test_empty_stock_is_an_error(self):
        with self.assertRaisesRegex(labels.DataError, "no item files"):
            labels.candidates([self.data], Path(tempfile.mkdtemp()))


class ThroughCut(unittest.TestCase):
    """#1110: a second cut file per page, each outline grown by a margin."""

    def setUp(self):
        self.out = Path(tempfile.mkdtemp())
        self.pages = labels.build(DATA, self.out)

    def outlines(self, name: str) -> list[str]:
        root = ET.parse(self.out / name).getroot()
        cut = next(g for g in root.iter(f"{SVG}g") if g.get(f"{INK}label") == "Cut")
        return [path.get("d") for path in cut.findall(f"{SVG}path")]

    def test_one_through_file_per_page(self):
        self.assertEqual(
            len(list(self.out.glob("cut-p*-through.svg"))), len(self.pages)
        )
        self.assertEqual(len(list(self.out.glob("cut-p*.svg"))), 2 * len(self.pages))

    def test_outline_grows_by_the_margin(self):
        m = labels.DEFAULT_THROUGH_MARGIN
        for n, page in enumerate(self.pages, 1):
            for d, p in zip(self.outlines(f"cut-p{n}-through.svg"), page, strict=True):
                x, y = (float(v) for v in d.split()[1].split(","))
                # Starts on the top edge, after the grown corner radius.
                self.assertAlmostEqual(x, p.x - m + p.r + m)
                self.assertAlmostEqual(y, p.y - m)
                self.assertIn(f"A {p.r + m:g},{p.r + m:g}", d)

    def test_same_marks_as_the_kiss_cut(self):
        def marks(name):
            root = ET.parse(self.out / name).getroot()
            layer = next(
                g for g in root.iter(f"{SVG}g") if g.get(f"{INK}label") == "Regmarks"
            )
            return ET.tostring(layer)

        self.assertEqual(marks("cut-p1.svg"), marks("cut-p1-through.svg"))

    def test_neighbouring_through_cuts_do_not_meet(self):
        data = labels.load(DATA)
        m = data["through_margin"]
        for page in self.pages:
            for i, p in enumerate(page):
                a = labels.grow(p.rect, m)
                for q in page[i + 1 :]:
                    self.assertFalse(a.overlaps(labels.grow(q.rect, m)), (p, q))

    def test_margin_must_leave_room_between_stickers(self):
        base = "schema = 1\n[sheet]\ngap = 3\nthrough_margin = {}\n"
        self.assertEqual(
            labels.load(write_data(base.format(1.0)))["through_margin"], 1.0
        )
        for bad in ("1.5", "0", "-1"):
            with self.assertRaisesRegex(labels.DataError, "through_margin"):
                labels.load(write_data(base.format(bad)))

    def test_margin_stays_clear_of_the_marks(self):
        data = "schema = 1\n[sheet]\ngap = 8\nthrough_margin = 3\n"
        with self.assertRaisesRegex(labels.DataError, "mark"):
            labels.load(write_data(data))

    def test_limit_applies_to_the_through_cut(self):
        out = Path(tempfile.mkdtemp())
        labels.build(DATA, out, limit=1)
        root = ET.parse(out / "cut-p1-through.svg").getroot()
        self.assertEqual(
            len(
                [
                    p
                    for p in root.iter(f"{SVG}path")
                    if p.get("id", "").startswith("cut-")
                ]
            ),
            1,
        )

    def test_plan_names_the_margin(self):
        plan = json.loads((self.out / "plan.json").read_text())
        self.assertEqual(plan["through_margin"], labels.DEFAULT_THROUGH_MARGIN)


class Matless(unittest.TestCase):
    """#1134: a layout for a sheet loaded without the mat."""

    def data(self):
        return labels.load(write_data("schema = 1\n[sheet]\nmat = false\n"))

    def test_marks_stay_clear_of_both_sheet_edges(self):
        reg = self.data()["regmarks"]
        # No sticker within the first 30 mm, where a matless cut tore.
        self.assertGreaterEqual(reg["y"], labels.MATLESS_LEAD_MM)
        # The bottom mark well short of the trailing edge, so the rollers
        # still hold the sheet when the sensor reads it.
        self.assertGreaterEqual(
            labels.PAGE_H - (reg["y"] + reg["l"]), labels.MATLESS_TRAIL_MM
        )

    def test_the_mat_layout_is_unchanged(self):
        self.assertEqual(labels.load(DATA)["regmarks"], labels.DEFAULT_REG)
        self.assertTrue(labels.load(DATA)["mat"])

    def test_explicit_marks_win(self):
        d = labels.load(
            write_data("schema = 1\n[sheet]\nmat = false\n[sheet.regmarks]\ny = 40\n")
        )
        self.assertEqual(d["regmarks"]["y"], 40)

    def test_plan_says_matless(self):
        out = Path(tempfile.mkdtemp())
        p = write_data(
            'schema = 1\n[sheet]\nmat = false\n[colors]\nc = "#112233"\n'
            '[[label]]\ncat="a"\ncolor="c"\nvalue="v"\nspec="s"\nfoot="f"\n'
        )
        labels.build(p, out)
        plan = json.loads((out / "plan.json").read_text())
        self.assertFalse(plan["mat"])
        self.assertGreaterEqual(plan["pages"][0][0]["y"], labels.MATLESS_LEAD_MM)


class CandidatesAcrossFiles(unittest.TestCase):
    """#1049: a slug labelled in any data file counts as labelled."""

    def setUp(self):
        self.stock = Path(tempfile.mkdtemp())
        (self.stock / "items" / "ic").mkdir(parents=True)
        for slug in ("in-first", "in-second", "in-none"):
            (self.stock / "items" / "ic" / f"{slug}.toml").write_text(
                f'schema = 1\n[item]\nname = "{slug}"\ncategory = "ic"\n'
                '[stock]\nmode = "count"\nqty = 1\n'
            )
        entry = '[[label]]\ncat="a"\ncolor="#112233"\nvalue="v"\nspec="s"\nfoot="f"\nstock="{}"\n'
        self.first = write_data("schema = 1\n" + entry.format("in-first"))
        self.second = write_data("schema = 1\n" + entry.format("in-second"))

    def test_a_slug_labelled_only_in_the_second_file(self):
        out = labels.candidates([self.first, self.second], self.stock)
        self.assertIn('stock = "in-none"', out)
        self.assertNotIn('stock = "in-second"', out)
        self.assertNotIn('stock = "in-first"', out)
        self.assertIn("1 of 3 parts-stock items have no label in 2 data files", out)

    def test_defaults_to_every_data_file(self):
        self.assertEqual(
            labels.default_data_files(), sorted((HERE / "data").glob("*.toml"))
        )
        self.assertGreater(len(labels.default_data_files()), 1)

    def test_cli_takes_several_files(self):
        buf = io.StringIO()
        with unittest.mock.patch("sys.stdout", buf):
            rc = labels.main(
                [
                    "candidates",
                    str(self.first),
                    str(self.second),
                    "--stock",
                    str(self.stock),
                ]
            )
        self.assertEqual(rc, 0)
        self.assertNotIn('stock = "in-second"', buf.getvalue())


def stub_driver(graphtec: str, sendto: str) -> Path:
    """A driver tree: silhouette/Graphtec.py and sendto_silhouette.py."""
    d = Path(tempfile.mkdtemp())
    (d / "silhouette").mkdir()
    (d / "silhouette" / "__init__.py").write_text("")
    (d / "silhouette" / "Graphtec.py").write_text(graphtec)
    (d / "sendto_silhouette.py").write_text(sendto)
    return d / "sendto_silhouette.py"


def run_sendto(driver: Path, *args: str, **env: str) -> subprocess.CompletedProcess:
    return subprocess.run(
        [sys.executable, str(HERE / "sendto.py"), str(driver), *args, "x.svg"],
        capture_output=True,
        text=True,
        env={"PATH": "/usr/bin:/bin", "LABEL_READY_WAIT": "0.2"} | env,
    )


class SendtoWrapper(unittest.TestCase):
    """sendto.py against stand-ins for the driver (inkscape-silhouette bd63aa8).

    Like the real driver, SilhouetteCameo.__init__ wraps what _find_usb_device()
    returns in a transport; SendtoSilhouette.run() asks require_media_loaded()
    before setup, report(..., 'error') prints and returns, and the script ends
    with sys.exit(0) whether or not the job ran.
    """

    GRAPHTEC = """
import sys

class Portrait2OnUsb:
    pass

class SilhouetteCameo:
    STATES = []

    def __init__(self, dry_run=False):
        self.log = sys.stderr
        self.dry_run = dry_run
        self.hardware = {}
        self.transport = self._find_usb_device()

    def _find_usb_device(self):
        print("USB-PROBED")
        self.hardware = {"name": "Silhouette_Portrait2"}
        return Portrait2OnUsb()

    def status(self):
        return SilhouetteCameo.STATES.pop(0) if SilhouetteCameo.STATES else "ready"
"""
    SENDTO = """
import os
import sys
from silhouette.Graphtec import SilhouetteCameo

class SendtoSilhouette:
    def report(self, message, level):
        print(message, file=sys.stderr if level == "error" else sys.stdout)

    def require_media_loaded(self, dev):
        state = dev.status()
        if state in ("ready", "moving"):
            return state
        raise ValueError("no media")

    def run(self, args=None):
        SilhouetteCameo.STATES[:] = [s for s in os.environ.get("STUB_STATES", "").split(",") if s]
        dev = SilhouetteCameo(dry_run="--dry_run=True" in sys.argv)
        print("hardware:", dev.hardware["name"])
        if os.environ.get("STUB_ERROR"):
            self.report("Job aborted.", "error")
            return
        try:
            self.require_media_loaded(dev)
        except Exception as e:
            self.report(e, "error")
            return
        print("JOB SENT")

    def stop_macos_sleep_inhibitor(self):
        pass

if __name__ == "__main__":
    SendtoSilhouette().run()
    sys.exit(0)
"""

    def driver(self, graphtec=GRAPHTEC, sendto=SENDTO) -> Path:
        return stub_driver(graphtec, sendto)

    def test_an_attached_cutter_is_never_opened_in_a_dry_run(self):
        # #1104: the driver probes USB in a dry run too.
        r = run_sendto(self.driver(), "--dry_run=True")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn("hardware: Crashtest Dummy Device", r.stdout)
        self.assertNotIn("USB-PROBED", r.stdout)

    def test_a_live_job_probes_usb(self):
        r = run_sendto(self.driver())
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn("USB-PROBED", r.stdout)
        self.assertIn("JOB SENT", r.stdout)

    def test_a_driver_without_the_usb_probe_is_refused(self):
        # #1129: patching a method the driver no longer has would add an
        # attribute nothing calls, and the real probe would run again.
        g = self.GRAPHTEC.replace("_find_usb_device", "_probe_usb")
        r = run_sendto(self.driver(graphtec=g), "--dry_run=True")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("_find_usb_device", r.stderr)
        self.assertNotIn("JOB SENT", r.stdout)

    def test_a_driver_without_the_media_check_is_refused(self):
        s = self.SENDTO.replace("require_media_loaded", "check_media")
        r = run_sendto(self.driver(sendto=s))
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("require_media_loaded", r.stderr)

    def test_a_driver_error_exits_non_zero(self):
        # #1129: the driver reports an aborted job and still exits 0.
        r = run_sendto(self.driver(), STUB_ERROR="1")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("Job aborted", r.stderr)

    def test_waits_for_a_moving_cutter_to_become_ready(self):
        # #1135: a job started while the cutter reported "moving" ended
        # with the blade at 10 and 31 stickers cut through.
        r = run_sendto(self.driver(), STUB_STATES="moving,moving,ready")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn("JOB SENT", r.stdout)

    def test_refuses_a_cutter_that_stays_moving(self):
        r = run_sendto(self.driver(), STUB_STATES=",".join(["moving"] * 50))
        self.assertNotEqual(r.returncode, 0)
        self.assertNotIn("JOB SENT", r.stdout)
        self.assertIn("moving", r.stderr)

    def test_refuses_an_unloaded_cutter(self):
        r = run_sendto(self.driver(), STUB_STATES="unloaded")
        self.assertNotEqual(r.returncode, 0)
        self.assertNotIn("JOB SENT", r.stdout)


class WaitReady(unittest.TestCase):
    def wait(self, states, timeout=3.0):
        seq = iter(states)
        clock = [0.0]

        def sleep(s):
            clock[0] += s

        return sendto.wait_ready(
            lambda: next(seq),
            timeout=timeout,
            poll=1.0,
            sleep=sleep,
            now=lambda: clock[0],
        )

    def test_ready_at_once(self):
        self.assertEqual(self.wait(["ready"]), "ready")

    def test_ready_after_moving(self):
        self.assertEqual(self.wait(["moving", "moving", "ready"]), "ready")

    def test_gives_up_on_moving(self):
        with self.assertRaisesRegex(ValueError, "moving"):
            self.wait(["moving"] * 10)

    def test_unloaded_fails_at_once(self):
        with self.assertRaisesRegex(ValueError, "load"):
            self.wait(["unloaded", "ready"])


class CutterProbe(unittest.TestCase):
    """probe.py's commands and connection choice; the driver itself is not imported."""

    def test_mark_search_command_matches_what_a_job_sends(self):
        # A job built with the default search start sends TB123,5540,3800,400,0.
        self.assertEqual(
            probe.mark_search_command(labels.DEFAULT_REG, probe.DEFAULT_TOP_MM, 0),
            "TB123,5540,3800,400,0",
        )
        self.assertEqual(
            probe.mark_search_command(labels.DEFAULT_REG, 0, 2.5),
            "TB123,5540,3800,0,50",
        )

    def test_depth_selects_the_tool_first(self):
        self.assertEqual(probe.depth_commands(1), ["J1", "TF1,1"])
        with self.assertRaisesRegex(ValueError, "0-10"):
            probe.depth_commands(11)

    def test_connection_follows_the_cut_environment(self):
        self.assertEqual(probe.connection({}), {})
        self.assertEqual(
            probe.connection({"LABEL_CUTTER": "ble"}),
            {"bluetooth_le": True, "bluetooth_name": "PORTRAIT2"},
        )
        self.assertEqual(
            probe.connection({"LABEL_CUTTER": "ble", "LABEL_CUTTER_ID": "ABCD"}),
            {"bluetooth_le": True, "bluetooth_identifier": "ABCD"},
        )
        with self.assertRaisesRegex(ValueError, "LABEL_CUTTER_ADDR"):
            probe.connection({"LABEL_CUTTER": "bluetooth"})
        with self.assertRaisesRegex(ValueError, "usb, ble or bluetooth"):
            probe.connection({"LABEL_CUTTER": "wifi"})


class DepthConfirm(unittest.TestCase):
    """#1135: probe.py depth repeats the command until the window shows the depth."""

    def run_confirm(self, answers, depth=1, tries=3):
        sent, asked = [], iter(answers)
        ok = probe.confirm_depth(
            lambda: sent.append(depth), lambda: next(asked), depth, tries=tries
        )
        return ok, len(sent)

    def test_confirmed_first_time(self):
        self.assertEqual(self.run_confirm([""]), (True, 1))
        self.assertEqual(self.run_confirm(["1"]), (True, 1))

    def test_repeats_until_the_window_matches(self):
        # 10, then 0, then 1: what the window showed on 2026-11-12.
        self.assertEqual(self.run_confirm(["10", "0", "1"]), (True, 3))

    def test_gives_up_after_the_tries(self):
        self.assertEqual(self.run_confirm(["10", "0", "9"]), (False, 3))

    def test_no_answer_means_not_read(self):
        self.assertEqual(self.run_confirm(["x", "1"]), (True, 2))


class CutConnection(unittest.TestCase):
    """cut.sh's connection flags, read from a stub driver that prints its arguments."""

    SENTINEL = "STUB-DRIVER"

    def setUp(self):
        self.home = Path(tempfile.mkdtemp())
        (self.home / "venv" / "bin").mkdir(parents=True)
        (self.home / "src").mkdir()
        (self.home / "src" / "sendto_silhouette.py").write_text("")
        stub = self.home / "venv" / "bin" / "python"
        stub.write_text(
            f"#!/usr/bin/env bash\necho {self.SENTINEL}\nprintf '%s\\n' \"$@\"\n"
        )
        stub.chmod(0o755)
        self.plan = self.home / "plan.json"
        self.plan.write_text(json.dumps({"regmarks": dict(labels.DEFAULT_REG)}))
        self.svg = self.home / "cut-p1.svg"
        self.svg.write_text("<svg xmlns='http://www.w3.org/2000/svg'/>")

    def cut(self, **env: str) -> subprocess.CompletedProcess:
        return subprocess.run(
            [str(HERE / "cut.sh"), str(self.svg), str(self.plan)],
            capture_output=True,
            text=True,
            env={"PATH": "/usr/bin:/bin:/usr/local/bin:/opt/homebrew/bin"}
            | {"SILHOUETTE_HOME": str(self.home)}
            | env,
        )

    def args(self, **env: str) -> list[str]:
        r = self.cut(**env)
        self.assertEqual(r.returncode, 0, r.stderr)
        lines = r.stdout.splitlines()
        self.assertIn(self.SENTINEL, lines)  # the stub ran, not a real driver
        return lines

    def test_usb_is_the_default_and_passes_no_connection_flags(self):
        args = self.args()
        self.assertFalse(
            [a for a in args if a.startswith(("--connection_type", "--bluetooth"))]
        )
        self.assertFalse([a for a in args if a.startswith("--force_hardware")])

    def test_ble_selects_the_portrait_2_by_name(self):
        args = self.args(LABEL_CUTTER="ble")
        self.assertIn("--connection_type=ble", args)
        self.assertIn("--bluetooth_name=PORTRAIT2", args)
        self.assertIn("--force_hardware=Silhouette_Portrait2", args)

    def test_ble_name_and_identifier_overrides(self):
        self.assertIn(
            "--bluetooth_name=PORTRAIT2-0A1B",
            self.args(LABEL_CUTTER="ble", LABEL_CUTTER_NAME="PORTRAIT2-0A1B"),
        )
        args = self.args(LABEL_CUTTER="ble", LABEL_CUTTER_ID="ABCD-1234")
        self.assertIn("--bluetooth_identifier=ABCD-1234", args)
        self.assertFalse([a for a in args if a.startswith("--bluetooth_name")])

    def test_classic_needs_an_address(self):
        r = self.cut(LABEL_CUTTER="bluetooth")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("LABEL_CUTTER_ADDR", r.stderr)
        self.assertNotIn(self.SENTINEL, r.stdout)
        args = self.args(
            LABEL_CUTTER="bluetooth", LABEL_CUTTER_ADDR="00:1B:41:33:44:55"
        )
        self.assertIn("--connection_type=bluetooth", args)
        self.assertIn("--bluetooth_addr=00:1B:41:33:44:55", args)

    def test_unknown_connection_is_rejected(self):
        r = self.cut(LABEL_CUTTER="wifi")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("usb, ble or bluetooth", r.stderr)
        self.assertNotIn(self.SENTINEL, r.stdout)

    def test_dry_run_never_connects(self):
        args = self.args(LABEL_CUTTER="ble", DRY_RUN="true")
        self.assertIn("--dry_run=True", args)
        self.assertFalse(
            [a for a in args if a.startswith(("--connection_type", "--bluetooth"))]
        )

    def test_mark_search_starts_past_the_mat_border_by_default(self):
        args = self.args()
        reg = labels.DEFAULT_REG
        self.assertIn(f"--regoriginx={reg['x']}", args)
        self.assertIn(f"--regoriginy={reg['y'] + 20}", args)
        self.assertIn("--x_off=0.0", args)
        self.assertIn("--y_off=20.0", args)

    def test_mark_search_start_moves_without_moving_the_cut(self):
        # The driver starts the search at regorigin - 10 mm and places the cut
        # at offset - regorigin, so both flags move together.
        args = self.args(LABEL_MARK_TOP="15", LABEL_MARK_LEFT="2.5")
        reg = labels.DEFAULT_REG
        self.assertIn(f"--regoriginx={reg['x'] + 2.5}", args)
        self.assertIn(f"--regoriginy={reg['y'] + 15}", args)
        self.assertIn("--x_off=2.5", args)
        self.assertIn("--y_off=15.0", args)

    def test_pressure_defaults_below_the_sticker_preset(self):
        # The preset's 20 cut part-way into the liner; 0 still selects the preset.
        self.assertIn("--pressure=10", self.args())
        self.assertIn("--pressure=0", self.args(PRESSURE="0"))

    def test_a_job_returns_the_mat_to_where_it_started(self):
        # With the driver's default the next job on the sheet starts further in.
        self.assertIn("--endposition=start", self.args())
        self.assertIn("--endposition=start", self.args(DRY_RUN="true"))

    def test_jobs_go_through_the_wrapper(self):
        # The stub prints its arguments: the first is the script it runs.
        for args in (self.args(), self.args(DRY_RUN="true")):
            script = args[args.index(self.SENTINEL) + 1]
            self.assertTrue(script.endswith("tools/labels/sendto.py"), script)

    def test_depth_is_sent_by_default(self):
        args = self.args()
        self.assertIn("--tool=autoblade", args)
        self.assertIn("--depth=1", args)

    def test_depth_keep_sends_no_depth(self):
        # #1135: a second job on a checked blade leaves the depth alone.
        args = self.args(DEPTH="keep")
        self.assertIn("--tool=cut", args)
        self.assertFalse([a for a in args if a.startswith("--depth")])
        self.assertNotIn("--tool=autoblade", args)

    def test_depth_must_be_a_number_or_keep(self):
        r = self.cut(DEPTH="deep")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("DEPTH", r.stderr)
        self.assertNotIn(self.SENTINEL, r.stdout)

    def test_a_matless_plan_searches_from_the_sheet_edge(self):
        self.plan.write_text(
            json.dumps({"regmarks": dict(labels.DEFAULT_REG), "mat": False})
        )
        args = self.args()
        self.assertIn("--y_off=0.0", args)
        self.assertIn("--cuttingmat=no_mat", args)
        # An explicit start still wins.
        self.assertIn("--y_off=5.0", self.args(LABEL_MARK_TOP="5"))

    def test_mark_search_start_must_be_a_number(self):
        r = self.cut(LABEL_MARK_TOP="far")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("LABEL_MARK_TOP", r.stderr)
        self.assertNotIn(self.SENTINEL, r.stdout)


if __name__ == "__main__":
    unittest.main()
