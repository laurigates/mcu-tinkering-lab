"""Runs `pcb/pcbnew_tests.py`, the pcb/ scripts' tests that need pcbnew.

They run under KiCad 10.0.6's own Python, so this starts it ($KICAD_PYTHON, else
the macOS bundle's) and skips where it is missing, as test_build_board.py does:
CI has no KiCad. Run it locally, or in a cloud session after
`tools/kicad/setup.sh --docker`, when `pcb/route_board.py` or `pcb/precheck.py`
changes.

    python3 -m unittest discover -s tools/kicad -t tools
"""

from __future__ import annotations

import re
import subprocess
import unittest
from pathlib import Path

from kicad.test_build_board import KICAD_PYTHON, SKIP

TESTS = Path(__file__).resolve().parent / "pcb/pcbnew_tests.py"


@unittest.skipIf(SKIP is not None, SKIP or "")
class PcbnewTests(unittest.TestCase):
    def test_the_suite_passes_under_kicads_python(self):
        done = subprocess.run(
            [KICAD_PYTHON, str(TESTS)], capture_output=True, text=True
        )
        self.assertEqual(done.returncode, 0, done.stdout + done.stderr)
        ran = re.search(r"^Ran (\d+) tests", done.stderr, re.M)
        self.assertTrue(ran and int(ran.group(1)) > 0, done.stderr)


if __name__ == "__main__":
    unittest.main()
