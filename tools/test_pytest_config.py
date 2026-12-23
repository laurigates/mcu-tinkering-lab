"""Tests for the pytest settings in the repo's uv projects.

Stdlib unittest only, so the pre-commit hook runs it with nothing but python3:

    python3 -m unittest tools/test_pytest_config.py

pytest accepts a misspelt ``@pytest.mark.slwo`` with a warning and runs the
test, so a deselect such as ``-m "not slow"`` silently keeps it. Five projects
set only ``testpaths`` and docs/schematics had no pytest section (#1364). So:

- Every tracked pyproject.toml whose directory holds tests (a ``tests/``
  directory or a ``test_*.py`` beside it) has ``[tool.pytest.ini_options]``
  with ``--strict-markers`` and ``--strict-config`` in ``addopts``.
- Every marker a project declares is used by one of its tests, so a stale
  declaration does not hide a misspelling of it.
- A project that measures coverage in CI holds a floor in its own
  ``[tool.coverage.report] fail_under``, so a local ``pytest --cov`` fails
  where CI does. tools/test_python_suites.py fails for a suite in
  .github/python-suites.json that is not listed here.
"""

from __future__ import annotations

import re
import subprocess
import tomllib
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
STRICT = ("--strict-markers", "--strict-config")
# Coverage settings of what CI measures with `pytest --cov`, and the lowest
# floor allowed in each. cadstd has no uv project, so it has a file of its own.
COVERAGE_FLOORS = {
    "packages/audio/gamepad-synth/tools/tts/pyproject.toml": 48,
    "packages/audio/melody-detector/training/pyproject.toml": 85,
    "packages/robotics/robocar/concierge/pyproject.toml": 88,
    "packages/robotics/robocar/simulation/pyproject.toml": 90,
    "packages/robotics/robocar/tools/live-probe/pyproject.toml": 53,
    "packages/robotics/robocar/twin/harness/pyproject.toml": 92,
    "tools/cadstd/coverage.toml": 87,
    "tools/enclosure/pyproject.toml": 55,
    "tools/glitchtip/bridge/pyproject.toml": 72,
    "tools/mechanism/pyproject.toml": 75,
}
# Markers pytest itself defines: using them needs no declaration.
BUILTIN_MARKERS = {
    "parametrize",
    "skip",
    "skipif",
    "xfail",
    "usefixtures",
    "filterwarnings",
}
MARK_USE = re.compile(r"pytest\.mark\.(\w+)")


def tracked_files() -> list[str]:
    out = subprocess.run(
        ["git", "ls-files"], cwd=REPO_ROOT, capture_output=True, text=True, check=True
    ).stdout
    return out.splitlines()


def test_files_of(project: str, files: list[str]) -> list[str]:
    """Tracked test modules under a project: tests/** or a test_*.py at its root."""
    prefix = f"{project}/" if project else ""
    found = []
    for f in files:
        if not f.startswith(prefix) or not f.endswith(".py"):
            continue
        rest = f[len(prefix) :]
        name = rest.rsplit("/", 1)[-1]
        if rest.startswith("tests/") or ("/" not in rest and name.startswith("test_")):
            found.append(f)
    return found


class PytestConfigTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        files = tracked_files()
        cls.projects = {}
        for f in files:
            if f.rsplit("/", 1)[-1] != "pyproject.toml":
                continue
            project = f.rsplit("/", 1)[0] if "/" in f else ""
            tests = test_files_of(project, files)
            if not tests:
                continue
            with (REPO_ROOT / f).open("rb") as fh:
                cls.projects[project] = (tomllib.load(fh), tests)

    def test_finds_the_projects(self):
        # Control: an empty dict would pass every test below.
        self.assertIn("tools/mechanism", self.projects)
        self.assertIn("docs/schematics", self.projects)

    def test_every_project_with_tests_is_strict(self):
        for project, (config, _) in self.projects.items():
            with self.subTest(project=project):
                ini = config.get("tool", {}).get("pytest", {}).get("ini_options")
                self.assertIsNotNone(ini, "add [tool.pytest.ini_options]")
                addopts = ini.get("addopts", "")
                if isinstance(addopts, list):
                    addopts = " ".join(addopts)
                for flag in STRICT:
                    self.assertIn(flag, addopts.split(), f"add {flag} to addopts")

    def test_every_declared_marker_is_used(self):
        for project, (config, tests) in self.projects.items():
            ini = config.get("tool", {}).get("pytest", {}).get("ini_options") or {}
            declared = {m.split(":", 1)[0].strip() for m in ini.get("markers", [])}
            used = set()
            for t in tests:
                used |= set(MARK_USE.findall((REPO_ROOT / t).read_text()))
            # A marker may be applied in conftest.py or by name in a justfile.
            for extra in ("conftest.py", "tests/conftest.py", "justfile"):
                path = REPO_ROOT / project / extra
                if path.exists():
                    used |= set(MARK_USE.findall(path.read_text()))
                    used |= {m for m in declared if f"-m {m}" in path.read_text()}
            with self.subTest(project=project):
                self.assertEqual(sorted(declared - used - BUILTIN_MARKERS), [])

    def test_coverage_floor_lives_in_the_project(self):
        for path, floor in COVERAGE_FLOORS.items():
            with self.subTest(config=path):
                config = tomllib.loads((REPO_ROOT / path).read_text())
                report = config.get("tool", {}).get("coverage", {}).get("report", {})
                self.assertGreaterEqual(report.get("fail_under", 0), floor)


if __name__ == "__main__":
    unittest.main()
