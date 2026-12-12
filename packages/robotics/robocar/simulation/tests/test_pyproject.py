"""The test and coverage settings in pyproject.toml (#1364).

The coverage floor lives in ``[tool.coverage.report]`` so ``just test`` and CI
read the same figure, and a pytest marker is declared only while a test uses
it: ``--strict-markers`` catches a misspelt marker, not a stale declaration.
"""

import re
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PYPROJECT = tomllib.loads((ROOT / "pyproject.toml").read_text(encoding="utf-8"))
WORKFLOW = ROOT.parents[3] / ".github" / "workflows" / "test.yml"


def test_coverage_floor_is_in_pyproject():
    fail_under = PYPROJECT["tool"]["coverage"]["report"].get("fail_under")

    assert isinstance(fail_under, int | float) and fail_under > 0


def test_ci_does_not_override_the_coverage_floor():
    """A ``--cov-fail-under`` flag wins over pyproject, so CI must not pass one."""
    assert "--cov-fail-under" not in WORKFLOW.read_text(encoding="utf-8")


def test_every_declared_marker_is_used():
    declared = {
        line.split(":", 1)[0].strip()
        for line in PYPROJECT["tool"]["pytest"]["ini_options"].get("markers", [])
    }
    source = "\n".join(
        p.read_text(encoding="utf-8") for p in (ROOT / "tests").glob("*.py")
    )
    used = set(re.findall(r"pytest\.mark\.(\w+)", source))

    assert declared <= used, f"declared but unused: {sorted(declared - used)}"
