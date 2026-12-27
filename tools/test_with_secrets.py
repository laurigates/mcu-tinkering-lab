"""Tests for tools/with-secrets.sh, against a stub fnox and a throwaway HOME.

The script passes named secrets to a command from the environment, else from
fnox. fnox reads Google Secret Manager with Application Default Credentials,
and the default ones can belong to another account, so the script points fnox
at ~/.config/gcloud-personal when that file exists.

The stub and the command each record the environment they were given as JSON.
Nothing from the caller's environment is passed in.

Run: python3 -m unittest tools/test_with_secrets.py
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

SCRIPT = Path(__file__).resolve().parent / "with-secrets.sh"
ADC = "GOOGLE_APPLICATION_CREDENTIALS"

RECORD = "import json, os, sys; json.dump(dict(os.environ), open(sys.argv[1], 'w'))"

# Behaves like `fnox exec`: runs the command after `--` with the value set.
# With STUB_DENIED it cannot resolve it, which is fatal only under
# `--if-missing error`; fnox otherwise warns and runs the command anyway.
FNOX_STUB = f"""#!{sys.executable}
import json, os, sys

json.dump(dict(os.environ), open(os.environ["STUB_LOG"], "w"))
split = sys.argv.index("--")
options, command = sys.argv[1:split], sys.argv[split + 1:]
if "STUB_DENIED" not in os.environ:
    os.environ["NAME_A"] = "from-fnox"
elif "--if-missing error" in " ".join(options):
    sys.exit(1)
os.execvp(command[0], command)
"""


class WithSecretsTest(unittest.TestCase):
    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.fnox_log = self.root / "fnox.json"
        self.command_log = self.root / "command.json"
        bin_dir = self.root / "bin"
        bin_dir.mkdir()
        stub = bin_dir / "fnox"
        stub.write_text(FNOX_STUB)
        stub.chmod(0o755)
        self.env = {
            "HOME": str(self.root),
            "PATH": f"{bin_dir}{os.pathsep}/usr/bin{os.pathsep}/bin",
            "STUB_LOG": str(self.fnox_log),
        }

    def personal_adc(self) -> str:
        path = (
            self.root / ".config/gcloud-personal/application_default_credentials.json"
        )
        path.parent.mkdir(parents=True)
        path.write_text("{}")
        return str(path)

    def run_script(self, **env: str) -> int:
        command = [sys.executable, "-c", RECORD, str(self.command_log)]
        return subprocess.run(
            [str(SCRIPT), "NAME_A", "--", *command],
            env=self.env | env,
            capture_output=True,
            check=False,
        ).returncode

    def seen_by_fnox(self) -> dict[str, str]:
        return json.loads(self.fnox_log.read_text())

    def seen_by_command(self) -> dict[str, str]:
        return json.loads(self.command_log.read_text())

    def test_personal_login_reaches_fnox_but_not_the_command(self) -> None:
        adc = self.personal_adc()
        self.assertEqual(self.run_script(), 0)
        self.assertEqual(self.seen_by_fnox().get(ADC), adc)
        self.assertEqual(self.seen_by_command().get("NAME_A"), "from-fnox")
        self.assertNotIn(ADC, self.seen_by_command())

    def test_a_login_the_caller_set_wins(self) -> None:
        self.personal_adc()
        self.assertEqual(self.run_script(**{ADC: "/caller.json"}), 0)
        self.assertEqual(self.seen_by_fnox().get(ADC), "/caller.json")
        self.assertEqual(self.seen_by_command().get(ADC), "/caller.json")

    def test_without_the_personal_login_nothing_is_set(self) -> None:
        self.assertEqual(self.run_script(), 0)
        self.assertNotIn(ADC, self.seen_by_fnox())
        self.assertEqual(self.seen_by_command().get("NAME_A"), "from-fnox")

    def test_an_unresolved_secret_stops_before_the_command(self) -> None:
        self.assertNotEqual(self.run_script(STUB_DENIED="1"), 0)
        self.assertTrue(self.fnox_log.exists())
        self.assertFalse(self.command_log.exists())

    def test_a_value_in_the_environment_skips_fnox(self) -> None:
        self.assertEqual(self.run_script(NAME_A="from-env"), 0)
        self.assertEqual(self.seen_by_command().get("NAME_A"), "from-env")
        self.assertFalse(self.fnox_log.exists())


if __name__ == "__main__":
    unittest.main()
