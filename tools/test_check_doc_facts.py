"""Unit tests for check-doc-facts.py: the wrong claims come from the
frontmatter of `.claude/rules/*.md` (issue #488).

    uv run --no-project --with pyyaml==6.0.3 python -m unittest tools/test_check_doc_facts.py

Each test builds a scratch repository, except the last class, which reads the
rules in this one.
"""

from __future__ import annotations

import importlib.util
import sys
import tempfile
import textwrap
import unittest
from pathlib import Path

_SPEC = importlib.util.spec_from_file_location(
    "check_doc_facts", Path(__file__).with_name("check-doc-facts.py")
)
cdf = importlib.util.module_from_spec(_SPEC)
assert _SPEC.loader is not None
sys.modules[_SPEC.name] = cdf
_SPEC.loader.exec_module(cdf)

CAMERA_RULE = """\
---
paths:
  - '**/camera*'
wrong-claims:
  - patterns: ['OV2640']
    source: 'main/*.[ch]'
    source-matches: 'OV3660_PID'
    why: the board reports the OV3660
---
# Camera
"""


class ScratchRepo(unittest.TestCase):
    def setUp(self):
        scratch = tempfile.TemporaryDirectory()
        self.addCleanup(scratch.cleanup)
        self.root = Path(scratch.name)

    def write(self, path: str, text: str) -> None:
        target = self.root / path
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(textwrap.dedent(text))

    def codes(self) -> list[tuple[str, str]]:
        return [(f.project, f.code) for f in cdf.check(self.root)]


class LoadRulesTest(ScratchRepo):
    def load(self, frontmatter: str):
        self.write(".claude/rules/r.md", f"---\n{frontmatter}---\n# R\n")
        return cdf.load_fact_rules(self.root)

    def test_a_claim_is_read_from_the_frontmatter(self):
        self.write(".claude/rules/camera.md", CAMERA_RULE)
        rules, findings = cdf.load_fact_rules(self.root)
        self.assertEqual(findings, [])
        (rule,) = rules
        self.assertEqual(rule.name, "camera")
        self.assertEqual(rule.patterns, ("OV2640",))
        self.assertEqual(rule.source, "main/*.[ch]")
        self.assertEqual(rule.source_matches, "OV3660_PID")

    def test_an_empty_key_declares_no_doc_surface(self):
        for value in ("wrong-claims: []\n", "wrong-claims:\n"):
            with self.subTest(value=value):
                self.assertEqual(self.load(value), ([], []))

    def test_a_missing_key_is_a_finding(self):
        rules, (finding,) = self.load("paths: ['**']\n")
        self.assertEqual(rules, [])
        self.assertEqual(finding.code, "MISSING_WRONG_CLAIMS")
        self.assertEqual(finding.project, ".claude/rules/r.md")

    def test_a_rule_with_no_frontmatter_is_a_finding(self):
        self.write(".claude/rules/r.md", "# R\n\nwrong-claims: []\n")
        _, (finding,) = cdf.load_fact_rules(self.root)
        self.assertEqual(finding.code, "MISSING_WRONG_CLAIMS")

    def test_a_rule_synced_from_the_org_repo_is_exempt(self):
        # The next sync overwrites the file, so a key added here is lost.
        self.write(".github/instructions/r.instructions.md", "# R\n")
        self.assertEqual(self.load("paths: ['**']\n"), ([], []))

    def test_a_malformed_claim_is_a_finding(self):
        good = {
            "patterns": "['a']",
            "source": "'main/*.c'",
            "source-matches": "'b'",
            "why": "c",
        }
        for change in (
            {"patterns": None},
            {"patterns": "[]"},
            {"patterns": "'a'"},
            {"patterns": "['(']"},
            {"source": "''"},
            {"source-matches": "'('"},
            {"why": None},
            {"extra": "x"},
        ):
            entry = {k: v for k, v in {**good, **change}.items() if v is not None}
            body = "".join(f"    {k}: {v}\n" for k, v in entry.items())
            with self.subTest(change=change):
                rules, findings = self.load(f"wrong-claims:\n  -\n{body}")
                self.assertEqual(rules, [])
                self.assertEqual([f.code for f in findings], ["BAD_WRONG_CLAIMS"])

    def test_unreadable_yaml_and_a_non_list_are_findings(self):
        for value in ("wrong-claims: [\n", "wrong-claims: yes please\n"):
            with self.subTest(value=value):
                rules, findings = self.load(value)
                self.assertEqual(rules, [])
                self.assertEqual([f.code for f in findings], ["BAD_WRONG_CLAIMS"])


class CheckFactsTest(ScratchRepo):
    def setUp(self):
        super().setUp()
        self.write(".claude/rules/camera.md", CAMERA_RULE)
        self.write("packages/a/bot/main/camera.c", "if (pid == OV3660_PID) {}\n")

    def test_a_wrong_claim_is_reported_where_it_is_written(self):
        self.write("packages/a/bot/README.md", "# Bot\n\nThe camera is an OV2640.\n")
        (finding,) = cdf.check(self.root)
        self.assertEqual((finding.project, finding.code), ("packages/a/bot", "camera"))
        self.assertIn("README.md:3:", finding.detail)

    def test_a_right_claim_passes(self):
        self.write("packages/a/bot/README.md", "The camera is an OV3660.\n")
        self.assertEqual(self.codes(), [])

    def test_a_project_whose_source_disagrees_is_left_alone(self):
        self.write("packages/a/bot/README.md", "The camera is an OV3660.\n")
        self.write("packages/a/other/README.md", "The camera is an OV2640.\n")
        self.write("packages/a/other/main/camera.c", "// not the OV3660_PID\n")
        self.assertEqual(self.codes(), [])

    def test_a_nested_project_without_a_pin_header_is_checked(self):
        self.write("packages/a/bot/README.md", "The camera is an OV3660.\n")
        self.write("packages/a/bot/sub/README.md", "The camera is an OV2640.\n")
        self.write("packages/a/bot/sub/main/camera.h", "#define P OV3660_PID\n")
        self.assertEqual(self.codes(), [("packages/a/bot/sub", "camera")])

    def test_a_source_no_project_matches_is_a_finding(self):
        # A renamed symbol would otherwise switch the check off in silence.
        self.write("packages/a/bot/README.md", "The camera is an OV2640.\n")
        self.write("packages/a/bot/main/camera.c", "if (pid == NEW_NAME) {}\n")
        self.assertEqual(self.codes(), [(".claude/rules/camera.md", "STALE_SOURCE")])


class ThisRepoTest(unittest.TestCase):
    def test_the_two_claims_that_were_once_wrong_are_declared(self):
        rules, findings = cdf.load_fact_rules(cdf.REPO_ROOT)
        self.assertEqual(findings, [])
        by_name = {r.name: r for r in rules}
        self.assertIn("OV2640", by_name["camera-sensor-identity"].patterns)
        self.assertIn("improv-is-serial", by_name)

    def test_the_improv_patterns_catch_the_old_wording_only(self):
        rules, _ = cdf.load_fact_rules(cdf.REPO_ROOT)
        (improv,) = [r for r in rules if r.name == "improv-is-serial"]
        for line, wrong in (
            ("Provision over Improv WiFi BLE", True),
            ("WiFi provisioning over Bluetooth", True),
            ("The robot advertises an *Improv* service", True),
            ("Note this is Improv **Serial** - not the BLE variant", False),
        ):
            with self.subTest(line=line):
                self.assertEqual(cdf.claims(improv, line), wrong)


if __name__ == "__main__":
    unittest.main()
