"""Tests for the pinned host tools: ``just install-dev-tools`` and CI's
pre-commit install.

Stdlib unittest only, so the pre-commit hook runs it with nothing but python3:

    python3 -m unittest tools/test_dev_tools.py

``install-dev-tools`` ran an unpinned ``pip install pre-commit ruff ty pytest
pytest-cov uv``, and test.yml an unpinned ``pip install pre-commit`` (#1364).
A PATH ruff other than the pre-commit rev made the post-edit hook skip its
fixes (#1130). So:

- tools/dev-tools/requirements.txt pins every line with ``==``.
- Every ``pip install`` of pre-commit in a workflow installs that file.
- The recipe installs nothing with pip, and its version lookups, run here,
  print the requirements pin, the ruff-pre-commit rev and the simulation's
  ty pin.
"""

from __future__ import annotations

import re
import subprocess
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
REQUIREMENTS = REPO_ROOT / "tools" / "dev-tools" / "requirements.txt"
JUSTFILE = REPO_ROOT / "justfile"
WORKFLOWS = REPO_ROOT / ".github" / "workflows"
PRE_COMMIT = REPO_ROOT / ".pre-commit-config.yaml"
SIMULATION = (
    REPO_ROOT / "packages" / "robotics" / "robocar" / "simulation" / "pyproject.toml"
)


def requirement_lines() -> list[str]:
    lines = [
        ln.split("#", 1)[0].strip() for ln in REQUIREMENTS.read_text().splitlines()
    ]
    return [ln for ln in lines if ln]


def recipe(name: str) -> str:
    text = JUSTFILE.read_text()
    match = re.search(rf"^{re.escape(name)}:\n((?:[ \t]+.*\n|\n)*)", text, re.MULTILINE)
    if match is None:
        raise AssertionError(f"no {name} recipe in the root justfile")
    return match.group(1)


def lookup(body: str, var: str) -> str:
    """Run the recipe's ``var=$(...)`` line from the repo root and return its value."""
    (line,) = [
        ln.strip() for ln in body.splitlines() if ln.strip().startswith(f"{var}=$(")
    ]
    out = subprocess.run(
        ["bash", "-c", f'set -euo pipefail; {line}; printf %s "${var}"'],
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
        check=True,
    )
    return out.stdout


class DevToolsTest(unittest.TestCase):
    def test_requirements_are_pinned(self):
        lines = requirement_lines()
        self.assertTrue(lines)
        for line in lines:
            with self.subTest(line=line):
                self.assertRegex(line, r"^[A-Za-z0-9_.-]+==[0-9][^ ]*$")

    def test_ci_installs_pre_commit_from_the_requirements(self):
        installs = [
            (path.name, line.strip())
            for path in sorted(WORKFLOWS.glob("*.yml"))
            for line in path.read_text().splitlines()
            if re.search(r"\bpip3? install\b.*(pre-commit|tools/dev-tools/)", line)
        ]
        self.assertTrue(installs)
        for name, line in installs:
            with self.subTest(workflow=name):
                self.assertIn("-r tools/dev-tools/requirements.txt", line)

    def test_recipe_installs_nothing_with_pip(self):
        self.assertNotRegex(recipe("install-dev-tools"), r"\bpip3? install\b")

    def test_recipe_reads_the_ci_versions(self):
        body = recipe("install-dev-tools")
        (pre_commit,) = [
            ln for ln in requirement_lines() if ln.startswith("pre-commit==")
        ]
        rev = re.search(
            r"repo: https://github.com/astral-sh/ruff-pre-commit\n\s+rev: v?(\S+)",
            PRE_COMMIT.read_text(),
        )
        ty = re.search(r'"ty==([^"]+)"', SIMULATION.read_text())
        self.assertIsNotNone(rev)
        self.assertIsNotNone(ty)
        self.assertEqual(lookup(body, "pre_commit"), pre_commit.split("==", 1)[1])
        self.assertEqual(lookup(body, "ruff"), rev.group(1))
        self.assertEqual(lookup(body, "ty"), ty.group(1))


if __name__ == "__main__":
    unittest.main()
