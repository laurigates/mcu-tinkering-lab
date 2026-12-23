"""plan.py against a real git repository, with Claude played by the test."""

import csv
import os
import subprocess
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from datetime import date
from io import StringIO
from pathlib import Path

import gitenv

from teuvo_plan import plan, pricing

setUpModule = gitenv.isolate

ROOT = Path(__file__).resolve().parents[2]
TESTDATA = ROOT / "tools/kicad/testdata/lcsc"
REQUEST = ("K7Q2", "motion", "Tarttuja, jolla Teuvo nostaa leluja")
README = "# K7Q2: gripper\n\n" + "".join(f"## {s}\n\nText.\n\n" for s in plan.SECTIONS)
PARTS = "ref,qty,source,description\nU1,1,C468250,Buck\nR1,300,C17414,10k\n"
COST = (
    "item,quantity,amount,currency,label,source,date\nboards,5,,,,,\n"
    "PCBA setup,1,7.33,EUR,estimate,jlcpcb-order skill,2026-10-22\n"
)


def write_plan(directory: Path) -> None:
    directory.mkdir(parents=True, exist_ok=True)
    (directory / "README.md").write_text(README)
    (directory / "parts.csv").write_text(PARTS)
    (directory / "cost.csv").write_text(COST)


class PrepareTest(unittest.TestCase):
    def test_the_directory_is_a_plain_slug_of_the_request(self):
        for summary, name in [
            ("Tarttuja, jolla Teuvo nostaa leluja", "tarttuja-jolla-teuvo-nostaa"),
            ("Äänimerkki!", "aanimerkki"),
            ("../../../etc/passwd; rm -rf /", "etc-passwd-rm-rf"),
            ("$(id) `id` ${{ secrets.X }}", "id-id-secrets-x"),
            ("机器人", "motion"),
            ("a" * 100, "a" * 32),
        ]:
            made = plan.plan_dir("K7Q2", "motion", summary)
            self.assertEqual(made, plan.UPGRADES / f"K7Q2-{name}")

    def test_a_bad_input_is_refused(self):
        for inputs in [
            ("k7q2", "motion", "x"),
            ("K7U2", "motion", "x"),
            ("K7Q2\n", "motion", "x"),
            ("../x", "motion", "x"),
            ("K7Q2", "money", "x"),
            ("K7Q2", "motion", " "),
            ("K7Q2", "motion", "two\nlines"),
            ("K7Q2", "motion", "x" * 1001),
        ]:
            with self.subTest(inputs), self.assertRaises(plan.PlanError):
                plan.plan_dir(*inputs)

    def test_the_categories_are_the_concierges(self):
        source = ROOT / "packages/robotics/robocar/concierge/src/teuvo_concierge"
        body = (source / "domain.py").read_text().split("class Category(StrEnum):")[1]
        body = body.split("\nclass ")[0]
        named = [
            line.split('"')[1]
            for line in body.splitlines()
            if " = " in line and '"' in line
        ]
        self.assertEqual(tuple(named), plan.CATEGORIES)


class CollectTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name) / "repo"
        self.out = Path(tmp.name) / "out"
        self.root.mkdir()
        self.git("init", "-q", "-b", "main")
        (self.root / "main.c").write_text("int x;\n")
        (self.root / ".gitignore").write_text("*.log\n")
        self.commit("base")
        self.base = self.git("rev-parse", "HEAD")
        self.dir = plan.prepare(*REQUEST, self.root)
        write_plan(self.root / self.dir)

    def git(self, *args):
        done = subprocess.run(
            ["git", "-C", self.root, "-c", "user.name=t", "-c", "user.email=t", *args],
            check=True,
            capture_output=True,
            text=True,
        )
        return done.stdout.strip()

    def commit(self, message):
        self.git("add", "-A")
        self.git("commit", "-q", "-m", message)

    def collect(self):
        return plan.collect(self.root, self.base, self.dir, self.out)

    def refuse(self, words):
        with self.assertRaisesRegex(plan.PlanError, words):
            self.collect()
        self.assertFalse(self.out.exists() and (self.out / "README.md").exists())

    def test_the_plan_is_copied_out_whole(self):
        self.collect()
        plan.check(self.out, plan.request_text(*REQUEST))
        names = sorted(p.name for p in self.out.iterdir())
        self.assertEqual(names, sorted(plan.REQUIRED))

    def test_an_edit_outside_fails(self):
        (self.root / "main.c").write_text("int y;\n")
        self.refuse("main.c")

    def test_a_new_file_outside_fails(self):
        (self.root / "new.txt").write_text("x")
        self.refuse("new.txt")

    def test_a_deletion_outside_fails(self):
        (self.root / "main.c").unlink()
        self.refuse("main.c")

    def test_a_staged_change_outside_fails(self):
        (self.root / "main.c").write_text("int y;\n")
        self.git("add", "main.c")
        (self.root / "main.c").write_text("int x;\n")
        # Staging everything again puts the working copy back in the index.
        self.collect()

    def test_a_committed_change_outside_fails(self):
        (self.root / "main.c").write_text("int y;\n")
        self.commit("sneaky")
        self.refuse("main.c")

    def test_a_file_moved_into_the_plan_fails(self):
        (self.root / "main.c").rename(self.root / self.dir / "notes.md")
        self.refuse("main.c")

    def test_a_neighbour_with_the_same_prefix_is_outside(self):
        other = self.root / f"{self.dir}-2"
        other.mkdir()
        (other / "x.md").write_text("x")
        self.refuse("-2/x.md")

    def test_an_odd_file_name_is_shown_escaped(self):
        (self.root / "a\n::set-output::b").write_text("x")
        with self.assertRaises(plan.PlanError) as caught:
            self.collect()
        self.assertNotIn("\n", str(caught.exception))

    def test_a_symlink_or_an_executable_fails(self):
        link = self.root / self.dir / "renders.md"
        link.symlink_to("/etc/passwd")
        self.refuse("not a plain file")
        link.unlink()
        (self.root / self.dir / "README.md").chmod(0o755)
        self.refuse("not a plain file")

    def test_an_ignored_file_does_not_come_along(self):
        (self.root / self.dir / "secret.log").write_text("x")
        self.collect()
        self.assertFalse((self.out / "secret.log").exists())

    def test_a_failing_git_is_not_an_empty_diff(self):
        self.base = "0" * 40
        with self.assertRaises(subprocess.CalledProcessError):
            self.collect()

    def test_a_second_plan_for_the_order_is_refused(self):
        with self.assertRaisesRegex(plan.PlanError, "already"):
            plan.prepare("K7Q2", "motion", "Something else", self.root)

    def test_the_command_line_fails_the_job(self):
        script = ROOT / "tools/teuvo_plan/plan.py"
        env = os.environ | dict(
            zip(("CODE", "CATEGORY", "SUMMARY"), REQUEST, strict=True)
        )
        run = [sys.executable, "-I", script]
        collect = [*run, "collect", "--base", self.base, "--dir", str(self.dir)]
        collect += ["--out", str(self.out)]
        done = subprocess.run(collect, cwd=self.root, env=env, check=False)
        self.assertEqual(done.returncode, 0)
        done = subprocess.run([*run, "check", self.out], env=env, check=False)
        self.assertEqual(done.returncode, 0)
        (self.root / "main.c").write_text("int y;\n")
        done = subprocess.run(
            collect, cwd=self.root, env=env, check=False, capture_output=True, text=True
        )
        self.assertEqual(done.returncode, 1)
        self.assertIn("::error::changed outside", done.stdout)


class CheckTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)
        write_plan(self.dir)
        self.request = plan.request_text(*REQUEST)
        (self.dir / plan.REQUEST).write_text(self.request)

    def refuse(self, name, text, words):
        with self.subTest(name=name, text=text):
            path = self.dir / name
            before = path.read_bytes() if path.exists() else None
            path.parent.mkdir(exist_ok=True)
            path.write_text(text)
            with self.assertRaisesRegex(plan.PlanError, words):
                plan.check(self.dir, self.request)
            path.unlink()
            if before is not None:
                path.write_bytes(before)

    def test_a_good_plan_with_a_drawing_passes(self):
        (self.dir / "renders").mkdir()
        (self.dir / "renders/blocks.svg").write_text("<svg/>")
        plan.check(self.dir, self.request)

    def test_a_drawing_that_runs_or_loads_something_is_refused(self):
        svg = '<svg xmlns="http://www.w3.org/2000/svg" xmlns:x="http://www.w3.org/1999/xlink">{}</svg>'
        good = '<style>text{fill:url(#a)}</style><use x:href="#a"/><text>one = 5</text>'
        (self.dir / "renders").mkdir()
        (self.dir / "renders/ok.svg").write_text(svg.format(good))
        plan.check(self.dir, self.request)
        for body, words in [
            ("<script>1</script>", "script"),
            ("<foreignObject/>", "foreignObject"),
            ('<a href="#x"/>', "'a'"),
            ('<rect onload="1"/>', "onload"),
            ('<use x:href="https://x.example/a.svg#a"/>', "href"),
            ('<rect fill="url(https://x.example/a)"/>', "elsewhere"),
            ("<style>@import 'https://x.example'</style>", "elsewhere"),
            ("<style><g/>@import 'https://x.example'</style>", "elsewhere"),
            ("<g>", "not valid"),
        ]:
            self.refuse("renders/x.svg", svg.format(body), words)
        self.refuse("renders/x.svg", "<!DOCTYPE svg><svg/>", "doctype")

    def test_a_plan_off_the_format_is_refused(self):
        self.refuse("run.sh", "x", "does not belong")
        self.refuse("renders/x.png", "x", "does not belong")
        self.refuse("REQUEST.txt", "order: K7Q2\n", "approved request")
        self.refuse("README.md", "# x\n", "sections")
        self.refuse("README.md", README + "## More\n", "sections")
        self.refuse("README.md", "x" * (plan.MAX_FILE + 1), "over")

    def test_a_bad_table_is_refused(self):
        head = "ref,qty,source,description\n"
        self.refuse("parts.csv", "ref,qty\n", "header")
        self.refuse("parts.csv", head + "R1,1,C1\n", "3 cells")
        self.refuse("parts.csv", head + "R1,0,C1,x\n", "qty")
        self.refuse("parts.csv", head + "R1,1,0805 10k,x\n", "source")
        self.refuse("parts.csv", head + "R1,1,http://x.example,x\n", "source")
        for cell in ("=HYPERLINK(1)", "+5 V supply", "-2+3+cmd|' /C calc'!A0", "@x"):
            self.refuse("parts.csv", head + f"R1,1,C1,{cell}\n", "starts with")
        head = "item,quantity,amount,currency,label,source,date\n"
        self.refuse("cost.csv", head, "boards")
        self.refuse("cost.csv", head + "boards,5,,,,,\n" * 2, "boards")
        row = head + "boards,5,,,,,\nDHL,1,{},EUR,{},{},{}\n"
        for cells, words in [
            (("free", "estimate", "s", "2026-10-22"), "amount"),
            (("1", "guess", "s", "2026-10-22"), "label"),
            (("1", "quote", "", "2026-10-22"), "source"),
            (("1", "quote", "s", "today"), "date"),
        ]:
            self.refuse("cost.csv", row.format(*cells), words)

    def test_the_examples_in_the_readme_pass(self):
        guide = (ROOT / plan.UPGRADES / "README.md").read_text()
        blocks = guide.split("```csv\n")[1:]
        for name, block in zip(("parts.csv", "cost.csv"), blocks, strict=True):
            (self.dir / name).write_text(block.split("```")[0])
        template = guide.split("```markdown\n")[1].split("```")[0]
        (self.dir / "README.md").write_text(template)
        plan.check(self.dir, self.request)


class PricingTest(unittest.TestCase):
    """Against the answers kicad.lcsc's own tests recorded from JLCPCB."""

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)
        write_plan(self.dir)

    @staticmethod
    def recorded(request):
        kind = "search" if request.data else "detail"
        text = (request.data or b"").decode() + request.full_url
        for path in TESTDATA.glob(f"{kind}-C*.json"):
            if path.stem.removeprefix(f"{kind}-") in text:
                return path.read_bytes()
        return (TESTDATA / f"{kind}-unknown.json").read_bytes()

    def price(self, opener=None):
        printed = StringIO()
        with redirect_stdout(printed):
            result = pricing.price_plan(
                self.dir,
                opener=opener or self.recorded,
                today=lambda: date(2026, 12, 22),
            )
        with (self.dir / "parts.csv").open() as f:
            return result, list(csv.DictReader(f))

    def test_each_part_is_priced_at_the_board_quantity(self):
        result, [buck, resistor] = self.price()
        self.assertEqual(buck["unit_price_usd"], "0.1299")
        self.assertEqual(buck["status"], "priced")
        self.assertEqual(buck["priced_on"], "2026-12-22")
        # 300 × 5 boards is in the 1000-4999 tier.
        self.assertEqual(resistor["unit_price_usd"], "0.0026")
        self.assertEqual(resistor["class"], "basic")
        self.assertIn("$4.55", result)

    def test_what_cannot_be_priced_says_so_and_gives_no_total(self):
        rows = "ref,qty,source,description\nR1,1,C17414,ok\n"
        rows += "M1,1,https://www.aliexpress.com/item/1.html,servo\n"
        rows += "X1,1,C99999999999,unknown\nX2,1,C9900140859,discontinued\n"
        (self.dir / "parts.csv").write_text(rows)
        result, priced = self.price()
        self.assertEqual([r["status"] for r in priced], ["priced", *["unpriced"] * 3])
        self.assertTrue(all(not r["unit_price_usd"] for r in priced[1:]))
        self.assertIn("3 of 4 parts are unpriced", result)
        self.assertNotIn("$", result)

    def test_a_failed_or_odd_answer_is_unpriced(self):
        def down(request):
            raise OSError("no route")

        for opener in (down, lambda r: b"<html>", lambda r: b'{"code": 200}'):
            write_plan(self.dir)
            _, rows = self.price(opener)
            self.assertEqual({r["status"] for r in rows}, {"unpriced"})

    def test_a_tier_without_a_usable_price_gives_none(self):
        tier = {"startNumber": 1, "endNumber": -1}
        for price in (None, 0, "1.0", True):
            detail = {"prices": [tier | {"productPrice": price}]}
            self.assertIsNone(pricing.price_at(detail, 5))
        self.assertIsNone(pricing.price_at({}, 5))


if __name__ == "__main__":
    unittest.main()
