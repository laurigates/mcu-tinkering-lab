"""teuvo-plan.yml holds the limits PRD-014 FR-028 puts on the run.

Needs PyYAML. That GitHub enforces the environment is checked by a real run.
"""

import json
import os
import re
import subprocess
import tempfile
import unittest
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
WORKFLOW = yaml.safe_load((ROOT / ".github/workflows/teuvo-plan.yml").read_text())
SECRETS = yaml.safe_load((ROOT / ".github/workflows/security-secrets.yml").read_text())
JOBS = WORKFLOW["jobs"]


def step(job, name):
    [found] = [s for s in JOBS[job]["steps"] if s.get("name") == name]
    return found


GATE = {
    "protection_rules": [
        {"type": "branch_policy"},
        {
            "type": "required_reviewers",
            "prevent_self_review": True,
            "reviewers": [{"type": "User"}],
        },
    ]
}
BRANCHES = {"branch_policies": [{"name": "main"}]}


class ClaudeJobTest(unittest.TestCase):
    def setUp(self):
        self.job = JOBS["plan"]
        self.claude = step("plan", "Write the plan")["with"]
        self.args = self.claude["claude_args"]

    def flag(self, name):
        [line] = [x for x in self.args.splitlines() if x.split(" ")[0] == f"--{name}"]
        return re.findall(r'"([^"]*)"', line) or line.split(" ")[1:]

    def test_it_runs_behind_the_gate_and_writes_nothing_to_the_repo(self):
        self.assertEqual(self.job["environment"], "teuvo-planning")
        self.assertEqual(
            self.job["permissions"], {"contents": "read", "id-token": "write"}
        )
        self.assertEqual(self.claude["github_token"], "${{ secrets.GITHUB_TOKEN }}")
        self.assertNotIn("RELEASE_PLEASE", json.dumps(self.job))

    def test_only_this_job_names_the_environment_or_runs_claude(self):
        for name, job in JOBS.items():
            uses = json.dumps([s.get("uses", "") for s in job["steps"]])
            self.assertEqual("claude-code-action" in uses, name == "plan")
            self.assertEqual("environment" in job, name == "plan")
            self.assertEqual("ANTHROPIC" in json.dumps(job), name == "plan")

    def test_the_tools_are_file_tools_held_to_paths(self):
        self.assertEqual(self.flag("tools"), ["Read,Grep,Glob,Edit,Write"])
        self.assertEqual(
            self.flag("allowedTools"),
            ["Read(./**)", "Edit(./${{ steps.prepare.outputs.dir }}/**)"],
        )
        denied = self.flag("disallowedTools")
        self.assertLessEqual({"Bash", "WebFetch", "Read(//proc/**)"}, set(denied))

    def test_the_run_is_bounded(self):
        self.assertEqual(self.job["timeout-minutes"], 30)
        self.assertEqual(self.flag("max-turns"), ["40"])
        self.assertEqual(self.flag("max-budget-usd"), ["10"])
        self.assertEqual(self.flag("permission-mode"), ["dontAsk"])
        self.assertEqual(self.flag("setting-sources"), ["user"])

    def test_no_script_or_prompt_expands_an_input(self):
        for job in JOBS.values():
            for s in job["steps"]:
                text = s.get("run", "") + json.dumps(s.get("with", {}))
                self.assertNotRegex(text, r"\$\{\{[^}]*(inputs\.|github\.event)")
                self.assertNotRegex(text, r"\$\{\{[^}]*env\.(SUMMARY|CATEGORY|CODE)")

    def test_the_guard_runs_from_the_commit(self):
        run = step("plan", "Take only the plan's own files")["run"]
        self.assertIn('git show "$GITHUB_SHA:tools/teuvo_plan/plan.py"', run)
        self.assertNotIn("python3 -I tools/", run)

    def test_no_checkout_keeps_its_credential(self):
        for job in JOBS.values():
            for s in job["steps"]:
                if s.get("uses", "").startswith("actions/checkout@"):
                    self.assertIs(s["with"]["persist-credentials"], False)


class PublishJobTest(unittest.TestCase):
    def test_the_write_token_is_made_after_every_check(self):
        names = [s.get("name") for s in JOBS["publish"]["steps"]]
        order = [
            "Check the plan",
            "Scan the plan for secrets",
            "Price the parts",
            "Generate GitHub App token",
            "Open the draft PR",
        ]
        self.assertEqual([n for n in names if n in order], order)
        self.assertEqual(names[-2:], order[-2:])
        self.assertEqual(JOBS["publish"]["permissions"], {"contents": "read"})

    def test_gitleaks_is_the_release_the_pr_scan_uses(self):
        [pr_scan] = [
            s
            for s in SECRETS["jobs"]["gitleaks"]["steps"]
            if s.get("name") == "Install gitleaks"
        ]
        self.assertEqual(step("publish", "Install gitleaks")["env"], pr_scan["env"])


class GateStepTest(unittest.TestCase):
    """The preflight step, run with a stub gh."""

    def run_step(self, gate, branches):
        with tempfile.TemporaryDirectory() as tmp:
            for name, doc in (("gate", gate), ("branches", branches)):
                if doc is not None:
                    Path(tmp, f"stub-{name}").write_text(json.dumps(doc))
            stub = Path(tmp, "gh")
            stub.write_text(
                "#!/bin/sh\ncase $2 in\n"
                f"*policies) cat {tmp}/stub-branches ;;\n*) cat {tmp}/stub-gate ;;\nesac\n"
            )
            stub.chmod(0o755)
            env = os.environ | {
                "PATH": f"{tmp}:{os.environ['PATH']}",
                "RUNNER_TEMP": tmp,
                "GITHUB_REPOSITORY": "o/r",
            }
            script = step("preflight", "Check the approval gate")["run"]
            return subprocess.run(
                ["bash", "-c", script], env=env, capture_output=True, check=False
            ).returncode

    def test_a_protected_environment_passes(self):
        self.assertEqual(self.run_step(GATE, BRANCHES), 0)

    def test_anything_less_fails(self):
        def gate(**change):
            return {
                "protection_rules": [GATE["protection_rules"][1] | change],
            }

        for name, pair in {
            "no environment": (None, BRANCHES),
            "no rules": ({"protection_rules": []}, BRANCHES),
            "self review": (gate(prevent_self_review=False), BRANCHES),
            "no reviewer": (gate(reviewers=[]), BRANCHES),
            "no branch policy": (GATE, None),
            "any branch": (GATE, {"branch_policies": [{"name": "*"}]}),
            "two branches": (
                GATE,
                {"branch_policies": [{"name": "main"}, {"name": "x"}]},
            ),
        }.items():
            with self.subTest(name):
                self.assertNotEqual(self.run_step(*pair), 0)


if __name__ == "__main__":
    unittest.main()
