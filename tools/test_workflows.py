"""Structural tests for .github/workflows/*.yml.

Needs PyYAML, so the pre-commit hook runs it through uv:

    uv run --no-project --with pyyaml==6.0.3 python -m unittest tools/test_workflows.py

What the tests hold:

- No ``run:`` script, and no ``with.command`` (espressif/esp-idf-ci-action
  pastes it into its own script), expands ``inputs``, ``github.event`` or
  ``github.head_ref`` with ``${{ }}``, whether dotted (``inputs.x``), through
  a function (``format('{0}', inputs.x)``, ``toJSON(github.event)``) or by
  bracket (``github.event['pull_request']``). Actions substitutes the text
  into the script before the shell parses it, so a value carrying ``$(...)``
  or a quote runs as code in a job that may hold ``contents: write`` (issue
  #855). Pass such a value through ``env:`` and read it as ``"$VAR"``; for
  esp-idf-ci-action, also forward it into its container with
  ``extra_docker_args: -e NAME``, which the suite checks. A ``boolean`` or
  ``number`` input is exempt, since GitHub rejects any other value. Other contexts
  (``matrix``, ``needs``, ``steps``, ``env``, ``github.repository``) are not
  covered: their values come from this repo's files or from GitHub itself.
- build-firmware.yml checks the release tag before any job uses it: every
  other job needs ``resolve-tag``, directly or through another job. The check
  itself, run here, passes every tag in the clone and a robocar tag from each
  side of its rename, and refuses shell text, a pre-release suffix and a bare
  version.
- build-firmware.yml's Pages assembly step, run here in a scratch tree, copies
  ``firmware/robocar`` to ``_site/firmware/unified`` (the one OTA hop for
  robots on robocar-unified <= 0.2.23) and leaves ``firmware/`` as it was,
  which the release gates count and walk. A tree with ``firmware/unified``, or
  with neither directory (a replayed older tag), is assembled with no copy.
- build-firmware.yml builds Pico SDK projects by calling
  ``_ci-build-pico.yml``, the reusable workflow build.yml calls, at the
  release tag, and copies none of its steps (issue #1065). Its select step,
  run here against the repo's own files, picks balancebot, skips an ESP-IDF
  component, and selects nothing for a tag older than project-matrix.json.
- build-firmware.yml ends with a ``report-failure`` job that needs every
  other job and runs when one fails or times out (a timed-out job ends
  ``cancelled``, issue #1447). Its step, run here with a stub ``gh``,
  opens an issue naming the tag, the failed jobs and the run, or comments on
  the open issue with the same title (issue #1181).
- release-please.yml calls the org's reusable workflow (issue #1364), under a
  concurrency group of its own, then rewrites ``, closes [#N](`` to
  ``, refs [#N](`` in the release PR body, so merging the release PR does not
  close issues its commits only referenced (issue #1200). The step runs here
  with a stub ``gh``.
- issue-labels.yml writes labels on pull requests as on issues, and leaves
  release-please and Renovate heads alone (issue #1066).
- Every ``gh release`` call in build-firmware.yml names
  ``--repo "$GITHUB_REPOSITORY"``: attach-pico-release has no checkout at
  the workspace root, and gh without it reads the repository from git
  (issues #1310, #1321).
- build.yml's discovery step, run here against the repo's own
  project-matrix.json, does not select the robocar firmware for a change
  inside one of the four projects nested in its directory (bringup,
  integrated, simulation, twin), still selects it and robocar-bringup for a
  firmware change, alone or in the same pull request as a nested-project
  change, and keeps ``extra_paths`` and ``exclude_paths`` out of the job
  matrix.
- build-firmware.yml's own Bluepad32 fetch step clones the tag
  ``tools/fetch-bluepad32.sh --version`` prints, from the same repository,
  and copies the same btstack directories and files as the script.
  ``_ci-build-esp32.yml`` and the xbox-switch-bridge justfile run the script
  and name neither the tag nor the repository themselves (issue #1082).
- Every job that deploys Pages (build-firmware.yml's and deploy-docs.yml's)
  waits in one concurrency group with ``queue: max``, so none deploys over
  another's files and none is cancelled while it waits; it takes the project
  pages from ``main`` and keeps its artifact, which the next docs deploy
  starts from. docs/site/ holds only page directories, none named
  ``firmware``, and docs/flasher/ only index.html, which is how
  tools/pages-release-files.py tells the two halves of the site apart.
- In auto-fix.yml, auto-resolve-conflicts.yml, claude.yml,
  build-firmware.yml and deploy-docs.yml, every job carries the concierge guard or needs a job
  that does, and each guarded ``if:``, evaluated for every event the workflow
  declares with ``teuvo-concierge[bot]`` as the actor and every other context
  value unknown, is false. A guard ANDed with one alternative of an ``||``
  contains the guard's text and still lets the App through (issue #1251).
- auto-fix.yml passes the release-please App to the reusable auto-fix, so the
  fix commits it pushes start CI (issue #866).
- security-secrets.yml runs one secret scan, the gitleaks job, and no longer
  calls the reusable Claude scan (issue #860).
- Every workflow declares workflow-level ``permissions:``, except the
  reusable callers listed in ``INHERITS_REPO_DEFAULT`` (none now). The five
  laurigates/.github reusable callers in PermissionsTest's table (auto-fix
  and the four that inherited the repo default until issue #1103) are
  read-only at workflow level, and each caller job grants exactly the scopes
  its reusable declares.
- A pre-commit hook that watches CI configuration (``.github/``,
  ``.claude/hooks/``, any root file but Markdown) runs on a PR
  that changes only that file: test.yml's ``any-code`` filter covers the file,
  or an always-on job in test.yml runs the hook (issue #1089). Every job
  reaches Test Summary's failure check, which also fails on a job that timed
  out (``cancelled``, issue #1447), the C/C++ lint included: cppcheck
  fails the job on a finding, as ``just lint-c`` does locally (#1364).
- Each action is used at one version across the workflows and composite
  actions, read from the tag or from a SHA pin's ``# vX.Y.Z`` comment
  (#1364: one actions/cache lagged a major behind).
- codeql.yml scans C/C++, Python and the workflows without a build, on pull
  requests, pushes to main and weekly, with only ``security-events: write``
  beyond read (#1364).
- No gate reads git's output where a failing git reads as clean: inside
  ``[ ]`` or ``test``, through ``< <(...)``, or with ``git diff --quiet``,
  which does not see untracked files (issue #1091). build-guide-check.yml's
  drift step, run here with stub ``typst`` and ``git``, fails when
  ``git status`` or ``git ls-files`` fails.

Whether the workflows run as intended needs GitHub; actionlint and these tests
only read them.
"""

import json
import os
import re
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

import yaml

try:
    from tools import gitenv
except ImportError:  # run as a script: python3 tools/test_workflows.py
    import gitenv
setUpModule = gitenv.isolate

ROOT = Path(__file__).resolve().parent.parent
WORKFLOWS = ROOT / ".github" / "workflows"
PRE_COMMIT = ROOT / ".pre-commit-config.yaml"

# The body of each ${{ }} expression, up to the first }} (a format string's
# '{0}' holds a single brace, so it does not end the match).
EXPRESSION = re.compile(r"\$\{\{(.*?)\}\}", re.DOTALL)
# A reference to a context whose value a user or a PR author chooses. The
# lookbehinds keep `steps.x.outputs.inputs` and `foo_github` out; `\b` after
# `event` keeps `github.event_name` out.
UNTRUSTED_REFERENCE = re.compile(
    r"(?<![\w.])(inputs\.[\w-]+|inputs\s*\["
    r"|github\s*\.\s*event\b|github\s*\[\s*['\"]event['\"]"
    r"|github\s*\.\s*head_ref\b|github\s*\[\s*['\"]head_ref['\"])"
)
PICO_REUSABLE = "./.github/workflows/_ci-build-pico.yml"
ESP_IDF_ACTION = "espressif/esp-idf-ci-action@"
PICO_SELECT_STEP = "Match the tag's component to a Pico SDK project"
RESOLVE_TAG_STEP = "Match the release-please tag pattern"
PAGES_STEP = "Assemble Pages site"
DISCOVER_STEP = "Filter buildable projects by change scope"
MATRIX = ROOT / ".github" / "project-matrix.json"
ROBOCAR = "packages/robotics/robocar"
DRIFT_STEP_SUFFIX = "check for drift"

# Reusable-workflow callers with no workflow-level permissions: their one job
# runs a laurigates/.github reusable with the repo's default token, and a
# block here would cap the scopes that reusable declares (a startup_failure
# if it is narrower). Give the caller job the reusable's scopes, as
# auto-fix.yml does, then drop the file from this list.
INHERITS_REPO_DEFAULT: set[str] = set()

# CI configuration: files whose hooks must run on a PR that changes nothing
# else (issue #1089): .github/, the Claude Code hooks, and every root file but
# Markdown. Root files rather than a list of names: a list of four missed
# release-please-config.json, which the OTA-agreement hooks read (#1148), and
# ruff.toml. Docs (*.md, docs/) stay out on purpose: a docs-only PR should not
# pay for Code Quality Checks.
CI_CONFIG = re.compile(r"^(\.github/|\.claude/hooks/|[^/]+(?<!\.md)$)")
CONFIG_HOOKS_JOB = "config-hooks"
# Advisory: its result is reported but never fails the summary. None since
# cppcheck became blocking (#1364); keep the set for a future report-only job.
ADVISORY_JOBS: set[str] = set()

# Gate shapes in which a failing git reads as clean or as unchanged. set -e
# does not fire for a command substitution inside [ ] or test, nor for a
# process substitution; `git diff --quiet` ignores untracked files.
HIDDEN_GIT_FAILURE = re.compile(
    r"\[\[?[^\]\n]*\$\(\s*git\b"
    r"|\btest\b[^\n;]*\$\(\s*git\b"
    r"|<\s*<\(\s*git\b"
    r"|\bgit\b[^\n|;]*\bdiff\b[^\n|;]*--(quiet|exit-code)\b"
)


def load(name: str) -> dict:
    return yaml.safe_load((WORKFLOWS / name).read_text())


def untrusted_references(script: str) -> list[str]:
    """Each untrusted context referenced inside a ``${{ }}`` in ``script``."""
    return [
        ref.group(1)
        for expression in EXPRESSION.finditer(script)
        for ref in UNTRUSTED_REFERENCE.finditer(expression.group(1))
    ]


def workflow_files() -> list[Path]:
    return sorted(WORKFLOWS.glob("*.yml"))


def steps_of(workflow: dict):
    for job_id, job in (workflow.get("jobs") or {}).items():
        for index, step in enumerate(job.get("steps") or []):
            yield job_id, index, step


def scripts_of(step: dict):
    """Each piece of a step that a shell parses: ``run:``, and ``with.command``,
    which espressif/esp-idf-ci-action pastes into its own script and runs
    through ``bash -c`` the same way."""
    for key, script in (
        ("run", step.get("run")),
        ("with.command", (step.get("with") or {}).get("command")),
    ):
        if isinstance(script, str):
            yield key, script


def typed_inputs(workflow: dict) -> set[str]:
    """``inputs.<name>`` for each boolean or number input: GitHub checks the
    value against the type, so it cannot carry shell text."""
    triggers = workflow.get(True) or workflow.get("on") or {}
    if not isinstance(triggers, dict):
        return set()
    names = set()
    for event in ("workflow_dispatch", "workflow_call"):
        for name, spec in ((triggers.get(event) or {}).get("inputs") or {}).items():
            if (spec or {}).get("type") in ("boolean", "number"):
                names.add(f"inputs.{name}")
    return names


def needs_of(job: dict) -> set[str]:
    needs = job.get("needs") or []
    return {needs} if isinstance(needs, str) else set(needs)


class UntrustedContextInRunTest(unittest.TestCase):
    def test_pattern_catches_the_shapes_it_targets(self):
        for text in (
            'TAG="${{ github.event.release.tag_name || inputs.release_tag }}"',
            'PR="${{ inputs.pr_number }}"',
            'B="${{ github.event.workflow_run.head_branch }}"',
            'echo "${{ github.head_ref }}"',
            "T=\"${{ format('{0}', inputs.release_tag) }}\"",
            "T=\"${{ format('{0}-{1}', matrix.x, github.event.release.name) }}\"",
            "echo '${{ toJSON(github.event) }}'",
            "T=\"${{ github.event['pull_request']['title'] }}\"",
            "P=\"${{ inputs['pr-number'] }}\"",
            "B=\"${{ github['head_ref'] }}\"",
            'B="${{ github . head_ref }}"',
        ):
            self.assertNotEqual(untrusted_references(text), [], text)
        for text in (
            'if [ "${{ github.event_name }}" = "push" ]',
            'repo="${{ github.repository }}"',
            'cd "${{ matrix.project_path }}"',
            'TAG="$RELEASE_TAG"',
            'H="${{ steps.hash.outputs.inputs_digest }}"',
            "N=\"${{ format('{0}', github.run_id) }}\"",
            # Outside ${{ }}, the text is the shell's, not an expansion.
            'echo "github.event.release.tag_name and inputs.x"',
        ):
            self.assertEqual(untrusted_references(text), [], text)

    def test_no_run_script_expands_untrusted_context(self):
        found = []
        for path in workflow_files():
            workflow = load(path.name)
            safe = typed_inputs(workflow)
            for job_id, index, step in steps_of(workflow):
                for key, script in scripts_of(step):
                    for ref in untrusted_references(script):
                        if ref in safe:
                            continue
                        label = step.get("name", f"step {index}")
                        found.append(f"{path.name}: {job_id} / {label} ({key}): {ref}")
        self.assertEqual(found, [], 'move these to env: and read them as "$VAR"')

    def test_esp_idf_command_variables_reach_the_container(self):
        # esp-idf-ci-action runs `command` inside `docker run`, which does not
        # inherit the step's env: each variable needs `-e NAME` in
        # extra_docker_args, or the command reads it as empty.
        missing = []
        for path in workflow_files():
            for job_id, index, step in steps_of(load(path.name)):
                if not str(step.get("uses", "")).startswith(ESP_IDF_ACTION):
                    continue
                with_ = step.get("with") or {}
                command = str(with_.get("command", ""))
                forwarded = set(
                    re.findall(r"-e\s+(\w+)", str(with_.get("extra_docker_args", "")))
                )
                for name in step.get("env") or {}:
                    used = re.search(rf"\$\{{?{name}\b", command)
                    if used and name not in forwarded:
                        label = step.get("name", f"step {index}")
                        missing.append(f"{path.name}: {job_id} / {label}: {name}")
        self.assertEqual(missing, [], "add -e NAME to extra_docker_args")


class BuildFirmwareTest(unittest.TestCase):
    def setUp(self):
        self.jobs = load("build-firmware.yml")["jobs"]

    def test_every_job_waits_for_the_tag_check(self):
        self.assertIn("resolve-tag", list(self.jobs))
        unchecked = []
        for job_id in self.jobs:
            if job_id == "resolve-tag":
                continue
            seen, frontier = set(), needs_of(self.jobs[job_id])
            while frontier:
                seen |= frontier
                frontier = (
                    set().union(*(needs_of(self.jobs[j]) for j in frontier)) - seen
                )
            if "resolve-tag" not in seen:
                unchecked.append(job_id)
        self.assertEqual(unchecked, [])

    def run_resolve_tag(self, tag: str) -> tuple[int, dict]:
        """Run the shipped tag check with ``tag`` as the release tag."""
        (step,) = [
            s
            for _, _, s in steps_of({"jobs": self.jobs})
            if s.get("name") == RESOLVE_TAG_STEP
        ]
        with tempfile.TemporaryDirectory() as scratch:
            output = Path(scratch) / "github-output"
            output.touch()
            env = {**os.environ, "TAG": tag, "GITHUB_OUTPUT": str(output)}
            proc = subprocess.run(
                ["bash", "-e", "-c", step["run"]], env=env, capture_output=True
            )
            values = dict(
                line.split("=", 1) for line in output.read_text().splitlines() if line
            )
        return proc.returncode, values

    def test_resolve_tag_passes_every_release_tag_in_the_clone(self):
        tags = subprocess.run(
            ["git", "-C", str(ROOT), "tag", "--list", "*-v*"],
            capture_output=True,
            text=True,
            check=True,
        ).stdout.split()
        # test.yml's CI Config Hooks job fetches the tags so this runs in CI;
        # a local clone without them skips.
        if not tags:
            self.skipTest("this clone has no release tags")
        refused = [t for t in tags if self.run_resolve_tag(t)[0] != 0]
        self.assertEqual(refused, [])

    def test_resolve_tag_passes_robocar_tags_from_both_sides_of_the_rename(self):
        # Needs no tag in the clone. Releases up to 0.2.23 are tagged
        # robocar-unified-v*, and a workflow_dispatch replay may still name one.
        for tag, component in (
            ("robocar-v0.2.24", "robocar"),
            ("robocar-unified-v0.2.23", "robocar-unified"),
            ("robocar-unified-v0.2.2", "robocar-unified"),
        ):
            with self.subTest(tag=tag):
                code, values = self.run_resolve_tag(tag)
                self.assertEqual(code, 0)
                self.assertEqual(values, {"tag": tag, "component": component})

    def test_resolve_tag_refuses_anything_else(self):
        for tag in (
            "",
            "v1.2.3",
            "robocar-unified-v1.2.3-rc1",
            "robocar-unified-v1.2",
            "Robocar-v1.2.3",
            "-v1.2.3",
            "robocar-unified-v1.2.3\nother=x",
            'x-v1.2.3"; echo pwned; "',
            "x-v1.2.3$(id)",
            "../x-v1.2.3",
        ):
            with self.subTest(tag=tag):
                code, values = self.run_resolve_tag(tag)
                self.assertNotEqual(code, 0)
                self.assertEqual(values, {}, "a refused tag must write no output")

    def assemble_pages(self, projects: list[str]) -> tuple[int, str, dict, list]:
        """Run the shipped Pages assembly step in a scratch tree holding one
        firmware/<project>/ per name. Returns the exit code, stderr, the files
        under _site/firmware by relative path, and firmware/'s entries after
        the step."""
        (step,) = [
            s
            for _, _, s in steps_of({"jobs": self.jobs})
            if s.get("name") == PAGES_STEP
        ]
        with tempfile.TemporaryDirectory() as scratch:
            tree = Path(scratch)
            files = {
                "docs/flasher/index.html": "flasher",
                "pages-source/docs/site/robocar/index.html": "page",
                "firmware/projects.json": "[]",
            }
            for project in projects:
                files[f"firmware/{project}/manifest.json"] = f"manifest of {project}"
                files[f"firmware/{project}/{project}.bin"] = f"image of {project}"
            for rel, text in files.items():
                (tree / rel).parent.mkdir(parents=True, exist_ok=True)
                (tree / rel).write_text(text)
            proc = subprocess.run(
                ["bash", "-eo", "pipefail", "-c", step["run"]],
                cwd=tree,
                capture_output=True,
                text=True,
            )
            site = tree / "_site" / "firmware"
            published = {
                str(f.relative_to(site)): f.read_text()
                for f in sorted(site.rglob("*"))
                if f.is_file()
            }
            firmware = sorted(os.listdir(tree / "firmware"))
        return proc.returncode, proc.stderr, published, firmware

    def test_pages_publishes_robocar_under_the_old_ota_directory_too(self):
        code, stderr, published, firmware = self.assemble_pages(["robocar", "other"])
        self.assertEqual(code, 0, stderr)
        self.assertEqual(published["robocar/manifest.json"], "manifest of robocar")
        for name in ("manifest.json", "robocar.bin"):
            with self.subTest(name=name):
                self.assertEqual(
                    published.get(f"unified/{name}"), published[f"robocar/{name}"]
                )
        # The copy is in _site only: the release gates count firmware/*.
        self.assertEqual(firmware, ["other", "projects.json", "robocar"])

    def test_pages_copies_nothing_for_a_tag_from_before_the_move(self):
        for projects in (["unified", "other"], ["main", "camera"]):
            with self.subTest(projects=projects):
                code, stderr, published, firmware = self.assemble_pages(projects)
                self.assertEqual(code, 0, stderr)
                self.assertEqual(
                    {Path(name).parts[0] for name in published},
                    {*projects, "projects.json"},
                )
                self.assertEqual(firmware, sorted([*projects, "projects.json"]))

    def test_pico_projects_build_with_the_ci_reusable_at_the_tag(self):
        callers = [j for j in self.jobs.values() if j.get("uses") == PICO_REUSABLE]
        self.assertEqual(len(callers), 1, f"expected one job calling {PICO_REUSABLE}")
        self.assertIn("needs.resolve-tag.outputs.tag", callers[0]["with"]["ref"])
        reusable_inputs = load("_ci-build-pico.yml")[True]["workflow_call"]["inputs"]
        self.assertIn("ref", reusable_inputs)

    def run_pico_select(self, component: str, with_files: bool) -> tuple[int, dict]:
        """Run the shipped select step in a scratch tree, as the job runs it
        after its sparse checkout of the tag."""
        (step,) = [
            s
            for _, _, s in steps_of({"jobs": self.jobs})
            if s.get("name") == PICO_SELECT_STEP
        ]
        with tempfile.TemporaryDirectory() as tree:
            tree = Path(tree)
            if with_files:
                (tree / ".github").mkdir()
                for rel in (
                    "release-please-config.json",
                    ".github/project-matrix.json",
                ):
                    shutil.copy(ROOT / rel, tree / rel)
            output = tree / "github-output"
            output.touch()
            env = {**os.environ, "COMPONENT": component, "GITHUB_OUTPUT": str(output)}
            proc = subprocess.run(
                ["bash", "-c", step["run"]], cwd=tree, env=env, capture_output=True
            )
            values = dict(
                line.split("=", 1) for line in output.read_text().splitlines() if line
            )
        return proc.returncode, values

    @unittest.skipUnless(shutil.which("jq"), "the select step needs jq")
    def test_pico_select_picks_balancebot(self):
        code, values = self.run_pico_select("balancebot", with_files=True)
        self.assertEqual(code, 0)
        self.assertEqual(values.get("count"), "1")
        self.assertIn('"project":"balancebot"', values.get("matrix", ""))

    @unittest.skipUnless(shutil.which("jq"), "the select step needs jq")
    def test_pico_select_skips_an_esp_idf_component(self):
        code, values = self.run_pico_select("robocar", with_files=True)
        self.assertEqual((code, values.get("count")), (0, "0"))

    def test_pico_select_passes_a_tag_older_than_the_matrix(self):
        # 43 tags (robocar-unified-v0.1.2, balancebot-v0.1.1, ...) predate
        # .github/project-matrix.json; a workflow_dispatch replay of one must
        # select nothing, not fail the run.
        code, values = self.run_pico_select("balancebot", with_files=False)
        self.assertEqual(code, 0)
        self.assertEqual(values, {"matrix": '{"include":[]}', "count": "0"})

    def test_no_pico_build_step_is_copied(self):
        copied = [
            f"{job_id} / {step.get('name', index)}"
            for job_id, index, step in steps_of({"jobs": self.jobs})
            if re.search(
                r"gcc-arm-none-eabi|pico-sdk|picotool", str(step.get("run", ""))
            )
        ]
        self.assertEqual(copied, [])

    def stage_pico_uf2(self, artifacts: list[str]) -> tuple[int, str, dict]:
        """Run the shipped UF2 staging step in a scratch tree whose
        pico-artifacts/ holds ``artifacts`` (relative paths), with the matrix
        the select step builds for balancebot. Returns the exit code, stdout
        and the staged release-assets/ files by name."""
        (step,) = [
            s
            for _, _, s in steps_of({"jobs": self.jobs})
            if s.get("name") == "Stage each project's UF2"
        ]
        _, selected = self.run_pico_select("balancebot", with_files=True)
        with tempfile.TemporaryDirectory() as scratch:
            tree = Path(scratch)
            for rel in artifacts:
                (tree / "pico-artifacts" / rel).parent.mkdir(
                    parents=True, exist_ok=True
                )
                (tree / "pico-artifacts" / rel).write_text(f"contents of {rel}")
            env = {**os.environ, "MATRIX": selected["matrix"]}
            proc = subprocess.run(
                ["bash", "-e", "-c", step["run"]],
                cwd=tree,
                env=env,
                capture_output=True,
                text=True,
            )
            assets = tree / "release-assets"
            staged = (
                {f.name: f.read_text() for f in assets.iterdir()}
                if assets.is_dir()
                else {}
            )
        return proc.returncode, proc.stdout, staged

    @unittest.skipUnless(shutil.which("jq"), "the staging step needs jq")
    def test_pico_staging_reads_the_downloaded_layout(self):
        # The layout download-artifact left in runs 42971182822 and
        # 43214351218 (balancebot-v0.1.13, v0.1.14): the files at the top of
        # pico-artifacts/, with no <name>/ directory (issue #1065).
        code, stdout, staged = self.stage_pico_uf2(
            ["balancebot.uf2", "balancebot.elf", "balancebot.elf.map"]
        )
        self.assertEqual(code, 0, stdout)
        self.assertEqual(staged, {"balancebot.uf2": "contents of balancebot.uf2"})

    @unittest.skipUnless(shutil.which("jq"), "the staging step needs jq")
    def test_pico_staging_fails_without_the_uf2(self):
        code, stdout, staged = self.stage_pico_uf2(
            ["balancebot.elf", "balancebot.elf.map"]
        )
        # Reported by the step's own collected error, not by a failing cp.
        self.assertNotEqual(code, 0)
        self.assertIn("::error::Pico SDK firmware missing", stdout)
        self.assertIn("balancebot: no balancebot.uf2", stdout)
        self.assertEqual(staged, {})

    def test_pico_download_is_flat_for_any_artifact_count(self):
        # Without merge-multiple, download-artifact extracts one matching
        # artifact into path/ and several into path/<name>/, so the layout
        # would change with the number of Pico SDK projects released.
        (step,) = [
            s
            for _, _, s in steps_of({"jobs": self.jobs})
            if s.get("name") == "Download the Pico SDK build artifacts"
        ]
        self.assertEqual(step["with"].get("merge-multiple"), True)

    def test_every_gh_release_call_names_the_repo(self):
        # Without --repo, gh reads the repository from the git checkout in
        # the working directory. attach-pico-release checks out only into
        # workflow-tools/, so its upload failed with "not a git repository"
        # (runs 45795629006 and 46022977999, issues #1310 and #1321).
        unnamed = [
            f"{job_id} / {step.get('name', '?')}"
            for job_id, _, step in steps_of({"jobs": self.jobs})
            if re.search(r"\bgh release\b", str(step.get("run", "")))
            and '--repo "$GITHUB_REPOSITORY"' not in step["run"]
        ]
        self.assertEqual(unnamed, [], 'add --repo "$GITHUB_REPOSITORY"')


@unittest.skipUnless(shutil.which("jq"), "the report step needs jq")
class ReleaseFailureReportTest(unittest.TestCase):
    """A failed Build and Release Firmware run opens or updates one issue
    (#1181). The report step runs here with a stub ``gh``."""

    JOB = "report-failure"

    def setUp(self):
        self.jobs = load("build-firmware.yml")["jobs"]
        self.assertIn(self.JOB, self.jobs)
        self.job = self.jobs[self.JOB]

    def test_it_runs_after_any_job_fails(self):
        # A job that hits its timeout-minutes ends "cancelled", which failure()
        # does not see (#1447).
        self.assertEqual(
            str(self.job.get("if")).strip(),
            "failure() || contains(needs.*.result, 'cancelled')",
        )
        self.assertEqual(needs_of(self.job), set(self.jobs) - {self.JOB})
        self.assertEqual(
            self.job.get("permissions"), {"actions": "read", "issues": "write"}
        )

    def run_report(self, open_issues: list[dict]) -> list[list[str]]:
        """Run the report step against a stub gh that lists ``open_issues``
        and two failed jobs. Returns each gh call's arguments, with the text
        of any --body-file in place of its path."""
        (step,) = self.job["steps"]
        with tempfile.TemporaryDirectory() as scratch:
            bin_dir = Path(scratch) / "bin"
            bin_dir.mkdir()
            log = Path(scratch) / "calls.jsonl"
            stub = bin_dir / "gh"
            stub.write_text(
                "#!/usr/bin/env python3\n"
                "import json, os, sys\n"
                "args = sys.argv[1:]\n"
                "if '--body-file' in args:\n"
                "    i = args.index('--body-file') + 1\n"
                "    args[i] = open(args[i]).read()\n"
                "open(os.environ['STUB_LOG'], 'a').write(json.dumps(args) + '\\n')\n"
                "if args[:2] == ['issue', 'list']:\n"
                "    print(os.environ['STUB_ISSUES'])\n"
                "elif args[:1] == ['api']:\n"
                "    print('Build robocar\\nAttach Pico SDK firmware to the release')\n"
            )
            stub.chmod(0o755)
            env = {
                **os.environ,
                **{k: str(v) for k, v in self.job["env"].items()},
                "PATH": f"{bin_dir}{os.pathsep}{os.environ['PATH']}",
                "TAG": "balancebot-v0.1.14",
                "GH_REPO": "o/r",
                "RUN_ID": "42",
                "RUN_ATTEMPT": "1",
                "RUN_URL": "https://example.invalid/runs/42",
                "RUNNER_TEMP": scratch,
                "STUB_LOG": str(log),
                "STUB_ISSUES": json.dumps(open_issues),
            }
            proc = subprocess.run(
                ["bash", "-c", step["run"]], env=env, capture_output=True, text=True
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            return [json.loads(line) for line in log.read_text().splitlines()]

    def test_a_first_failure_opens_an_issue_naming_the_tag_and_jobs(self):
        calls = self.run_report([])
        (create,) = [c for c in calls if c[:2] == ["issue", "create"]]
        title = create[create.index("--title") + 1]
        body = create[create.index("--body-file") + 1]
        self.assertIn("balancebot-v0.1.14", title)
        self.assertIn("Attach Pico SDK firmware to the release", body)
        self.assertIn("https://example.invalid/runs/42", body)
        self.assertFalse([c for c in calls if c[:2] == ["issue", "comment"]])

    def test_it_names_a_job_that_timed_out(self):
        (api,) = [c for c in self.run_report([]) if c[:1] == ["api"]]
        jobs = [
            {"name": "Build balancebot", "conclusion": "cancelled"},
            {"name": "Build robocar", "conclusion": "failure"},
            {"name": "Resolve tag", "conclusion": "success"},
            {"name": "Attach firmware", "conclusion": "skipped"},
        ]
        proc = subprocess.run(
            ["jq", "-r", api[api.index("--jq") + 1]],
            input=json.dumps({"jobs": jobs}),
            capture_output=True,
            text=True,
            check=True,
        )
        self.assertEqual(
            proc.stdout.splitlines(),
            ["Build balancebot (cancelled or timed out)", "Build robocar"],
        )

    def test_a_repeat_failure_comments_on_the_open_issue(self):
        calls = self.run_report([])
        (create,) = [c for c in calls if c[:2] == ["issue", "create"]]
        title = create[create.index("--title") + 1]
        calls = self.run_report(
            [{"number": 7, "title": title + " (old)"}, {"number": 9, "title": title}]
        )
        (comment,) = [c for c in calls if c[:2] == ["issue", "comment"]]
        self.assertEqual(comment[2], "9")
        self.assertIn("Build robocar", comment[comment.index("--body-file") + 1])
        self.assertFalse([c for c in calls if c[:2] == ["issue", "create"]])


class ReleasePrBodyTest(unittest.TestCase):
    """The reusable's release-please-action v4.4.1 bundles release-please
    17.3.0, which prints ``, closes [#N](url)`` for every footer reference,
    ``Refs #N`` included, so merging the release PR closed issues the commits
    only referenced (#1200). The job after the reusable rewrites those to
    ``, refs``; its step runs here with a stub ``gh``."""

    STEP = "Keep the release PR from closing issues"
    BODY = (
        "## robocar: 0.3.1\n\n"
        "* **robocar:** fix a thing ([abc1234](https://x/c/abc1234)), "
        "closes [#1079](https://x/issues/1079) [#1081](https://x/issues/1081)\n"
        "* **robocar:** fix another, closes [#1103](https://x/issues/1103)\n"
        "* fixed, closes the gap ([def5678](https://x/c/def5678))\n"
    )

    def setUp(self):
        self.workflow = load("release-please.yml")
        job = self.workflow["jobs"]["release-pr-body"]
        # It reads the body the reusable just wrote, also when a guard in the
        # reusable failed after release-please had written it.
        self.assertEqual(job["needs"], "release-please")
        self.assertIn("cancelled()", str(job.get("if")))
        (self.step,) = [s for s in job["steps"] if s.get("name") == self.STEP]

    def test_the_caller_does_not_share_the_reusables_concurrency_group(self):
        # The reusable declares release-please-<repo>. A caller holding the
        # same group waits on itself, and GitHub cancels the run as a deadlock.
        concurrency = self.workflow["concurrency"]
        self.assertNotEqual(
            concurrency["group"], "release-please-${{ github.repository }}"
        )
        self.assertFalse(concurrency["cancel-in-progress"])

    def run_step(self, pr: str, body: str) -> list[list[str]]:
        with tempfile.TemporaryDirectory() as scratch:
            bin_dir = Path(scratch) / "bin"
            bin_dir.mkdir()
            log = Path(scratch) / "calls.jsonl"
            stub = bin_dir / "gh"
            stub.write_text(
                "#!/usr/bin/env python3\n"
                "import json, os, sys\n"
                "args = sys.argv[1:]\n"
                "args = [open(a[6:]).read() if a.startswith('body=@') else a\n"
                "        for a in args]\n"
                "open(os.environ['STUB_LOG'], 'a').write(json.dumps(args) + '\\n')\n"
                "if args[:2] == ['pr', 'list']:\n"
                "    print(os.environ['STUB_PR'])\n"
                "elif args[:1] == ['api'] and '--method' not in args:\n"
                "    sys.stdout.write(os.environ['STUB_BODY'])\n"
            )
            stub.chmod(0o755)
            env = {
                **os.environ,
                "PATH": f"{bin_dir}{os.pathsep}{os.environ['PATH']}",
                "GH_REPO": "o/r",
                "RUNNER_TEMP": scratch,
                "STUB_LOG": str(log),
                "STUB_PR": pr,
                "STUB_BODY": body,
            }
            proc = subprocess.run(
                ["bash", "-c", self.step["run"]],
                env=env,
                capture_output=True,
                text=True,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            return [json.loads(line) for line in log.read_text().splitlines()]

    def test_closes_becomes_refs(self):
        calls = self.run_step("1199", self.BODY)
        (patch,) = [c for c in calls if "PATCH" in c]
        self.assertIn("repos/o/r/pulls/1199", patch)
        (body,) = [a for a in patch if a.startswith("## robocar")]
        self.assertEqual(
            body.strip(),
            self.BODY.replace(", closes [#", ", refs [#").strip(),
        )
        self.assertIn(", closes the gap", body)

    def test_a_body_without_closes_is_left_alone(self):
        calls = self.run_step("1199", self.BODY.replace(", closes [#", ", refs [#"))
        self.assertFalse([c for c in calls if "PATCH" in c])

    def test_no_open_release_pr_does_nothing(self):
        calls = self.run_step("", self.BODY)
        self.assertEqual([c[:2] for c in calls], [["pr", "list"]])


@unittest.skipUnless(shutil.which("jq"), "the discovery step needs jq")
class BuildDiscoveryTest(unittest.TestCase):
    """build.yml's shipped discovery step, run on a pull request that changes
    the given file or files, in a scratch repository holding the files the
    step reads."""

    def discover(
        self, changed: str | list[str], matrix: list | None = None
    ) -> list[dict]:
        (step,) = [
            s
            for _, _, s in steps_of(load("build.yml"))
            if s.get("name") == DISCOVER_STEP
        ]
        with tempfile.TemporaryDirectory() as scratch:
            tree = Path(scratch) / "tree"
            (tree / ".github" / "workflows").mkdir(parents=True)
            for name in (
                "build.yml",
                *(p.name for p in WORKFLOWS.glob("_ci-build-*.yml")),
            ):
                shutil.copy(WORKFLOWS / name, tree / ".github" / "workflows" / name)
            (tree / ".github" / "project-matrix.json").write_text(
                MATRIX.read_text() if matrix is None else json.dumps(matrix)
            )

            def git(*args: str) -> str:
                return subprocess.run(
                    ["git", "-C", str(tree), *args],
                    check=True,
                    capture_output=True,
                    text=True,
                ).stdout.strip()

            git("init", "-q")
            git("config", "user.email", "t@example.invalid")
            git("config", "user.name", "t")
            git("config", "commit.gpgsign", "false")
            git("add", "-A")
            git("commit", "-q", "-m", "base")
            base = git("rev-parse", "HEAD")
            for rel in [changed] if isinstance(changed, str) else changed:
                path = tree / rel
                path.parent.mkdir(parents=True, exist_ok=True)
                with path.open("a") as f:
                    f.write("changed\n")
            git("add", "-A")
            git("commit", "-q", "-m", "change")
            output = Path(scratch) / "github-output"
            output.touch()
            env = {
                **os.environ,
                "EVENT": "pull_request",
                "PR_BASE": base,
                "PUSH_BEFORE": "",
                "GITHUB_OUTPUT": str(output),
            }
            proc = subprocess.run(
                ["bash", "-c", step["run"]],
                cwd=tree,
                env=env,
                capture_output=True,
                text=True,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            values = dict(
                line.split("=", 1) for line in output.read_text().splitlines() if line
            )
        return [
            entry
            for system in ("esp32", "esphome", "pico")
            for entry in json.loads(values[system])["include"]
        ]

    def selected(
        self, changed: str | list[str], matrix: list | None = None
    ) -> list[str]:
        return sorted(entry["project"] for entry in self.discover(changed, matrix))

    def test_a_project_nested_in_robocar_does_not_rebuild_the_firmware(self):
        for nested, expected in (
            ("bringup", ["robocar-bringup"]),
            ("integrated", []),
            ("simulation", []),
            ("twin", []),
        ):
            with self.subTest(nested=nested):
                self.assertEqual(
                    self.selected(f"{ROBOCAR}/{nested}/main/x.c"), expected
                )

    def test_a_firmware_change_selects_the_firmware_and_bringup(self):
        # robocar-bringup compiles the firmware's main/ (its extra_paths).
        self.assertEqual(
            self.selected(f"{ROBOCAR}/main/x.c"), ["robocar", "robocar-bringup"]
        )
        self.assertEqual(self.selected(f"{ROBOCAR}/sdkconfig.defaults"), ["robocar"])
        self.assertEqual(
            self.selected(f"{ROBOCAR}/hardware/carrier/x.toml"), ["robocar"]
        )

    def test_a_mixed_change_still_selects_the_firmware(self):
        # exclude_paths drops a changed file, not the project: a pull request
        # that touches the twin and the firmware builds the firmware.
        self.assertEqual(
            self.selected([f"{ROBOCAR}/twin/main/x.c", f"{ROBOCAR}/main/x.c"]),
            ["robocar", "robocar-bringup"],
        )

    def test_the_nested_check_fails_without_the_exclude(self):
        # Control: with exclude_paths dropped, the same change selects the
        # firmware, so the test above reads the field and not the layout.
        matrix = json.loads(MATRIX.read_text())
        self.assertTrue(any("exclude_paths" in entry for entry in matrix))
        for entry in matrix:
            entry.pop("exclude_paths", None)
        self.assertEqual(self.selected(f"{ROBOCAR}/twin/main/x.c", matrix), ["robocar"])

    def test_discovery_inputs_stay_out_of_the_job_matrix(self):
        # Selected by path, and all at once on a change to a shared build file.
        for changed in (f"{ROBOCAR}/main/x.c", "Dockerfile"):
            with self.subTest(changed=changed):
                entries = self.discover(changed)
                leaked = [
                    entry["project"]
                    for entry in entries
                    if {"extra_paths", "exclude_paths"} & set(entry)
                ]
                self.assertEqual(leaked, [])
        self.assertEqual(len(entries), len(json.loads(MATRIX.read_text())))


class BluepadTagTest(unittest.TestCase):
    """tools/fetch-bluepad32.sh holds the Bluepad32 tag for the CI build and
    the xbox-switch-bridge justfile. build-firmware.yml keeps its own copy of
    the fetch step, so the release path does not depend on the script (#1082);
    its tag, and what it clones and copies, must stay the script's."""

    SCRIPT = ROOT / "tools" / "fetch-bluepad32.sh"

    def script_tag(self) -> str:
        proc = subprocess.run(
            ["bash", str(self.SCRIPT), "--version"],
            capture_output=True,
            text=True,
        )
        self.assertEqual(proc.returncode, 0, proc.stderr)
        tag = proc.stdout.strip()
        self.assertRegex(tag, r"^\S+$")
        return tag

    def test_the_release_build_clones_the_scripts_tag(self):
        (step,) = [
            s
            for _, _, s in steps_of(load("build-firmware.yml"))
            if "bluepad32.git" in str(s.get("run", ""))
        ]
        script = step["run"]
        branches = set(re.findall(r"--branch\s+(\S+)", script))
        self.assertTrue(branches, "no --branch in build-firmware.yml's fetch step")
        named = set(re.findall(r"\brelease_v\d+(?:\.\d+)*", script))
        self.assertEqual(branches | named, {self.script_tag()})

    @staticmethod
    def fetch_facts(text: str) -> dict[str, object]:
        """What a fetch script clones and copies, in a form that compares two
        scripts written differently: the repository, the submodule it
        initialises, the btstack paths, and the words of each `for` list."""
        code = "\n".join(
            line for line in text.splitlines() if not line.lstrip().startswith("#")
        )
        return {
            "repo": sorted(set(re.findall(r"https://\S+?\.git\b", code))),
            "submodule": sorted(
                set(re.findall(r"submodule update\s+(.*?)\s*(?:&&|$)", code, re.M))
            ),
            "paths": dict(re.findall(r'^\s*(BTSTACK_\w+)="([^"]*)"', code, re.M)),
            "loops": {
                var: sorted(words.replace("\\\n", " ").split())
                for var, words in re.findall(
                    r"\bfor\s+(\w+)\s+in\s+(.*?);\s*do\b", code, re.S
                )
            },
        }

    def test_the_release_build_prepares_btstack_as_the_script_does(self):
        (step,) = [
            s
            for _, _, s in steps_of(load("build-firmware.yml"))
            if "bluepad32.git" in str(s.get("run", ""))
        ]
        ours = self.fetch_facts(self.SCRIPT.read_text())
        # Control: a pattern that stopped matching would compare empty to empty.
        self.assertEqual(len(ours["repo"]), 1, ours)
        self.assertTrue(ours["submodule"], ours)
        self.assertEqual(set(ours["paths"]), {"BTSTACK_ROOT", "BTSTACK_COMP"})
        self.assertEqual(set(ours["loops"]), {"dir", "f"})
        self.assertTrue(all(ours["loops"].values()), ours)
        self.assertEqual(self.fetch_facts(step["run"]), ours)

    def test_the_ci_build_and_the_justfile_call_the_script(self):
        callers = (
            WORKFLOWS / "_ci-build-esp32.yml",
            ROOT / "packages/input-gaming/xbox-switch-bridge/justfile",
        )
        for path in callers:
            with self.subTest(path=path.name):
                text = path.read_text()
                self.assertTrue(self.SCRIPT.name in text, "does not run the script")
                self.assertFalse(self.script_tag() in text, "names the tag itself")
                self.assertFalse("bluepad32.git" in text, "clones Bluepad32 itself")


CONCIERGE_BOT = "teuvo-concierge[bot]"
CONCIERGE_GUARD = f"github.triggering_actor != '{CONCIERGE_BOT}'"
# Workflows that run Claude or redeploy, which the concierge App's Actions:
# write could dispatch or re-run (PRD-014 FR-026, #855).
CONCIERGE_GUARDED = (
    "auto-fix.yml",
    "auto-resolve-conflicts.yml",
    "claude.yml",
    "build-firmware.yml",
    "deploy-docs.yml",
)

CONCIERGE_RUN_GUARD = (
    f"github.event.workflow_run.triggering_actor.login != '{CONCIERGE_BOT}'"
)


def runs_past_a_skipped_need(condition: str) -> bool:
    """True for an `if:` that still runs the job when a dependency was skipped.

    `always()` does, and so do `!cancelled()` and `success() || failure()`
    (#1300): any of them runs an unguarded job after its guarded dependency
    skipped for the concierge App.
    """
    text = re.sub(r"\s+", "", condition)
    return (
        "always()" in text
        or "!cancelled()" in text
        or ("success()" in text and "failure()" in text)
    )


class _Unknown:
    """A context value the test does not set: any value GitHub could give."""

    def __repr__(self) -> str:
        return "UNKNOWN"


UNKNOWN = _Unknown()
EXPR_TOKEN = re.compile(
    r"\s*(?:(?P<str>'(?:[^']|'')*')|(?P<op>==|!=|&&|\|\||[!(),])"
    r"|(?P<name>[A-Za-z_][\w.\-]*))"
)


def _truth(value):
    """GitHub's truthiness, with UNKNOWN staying unknown."""
    return value if value is UNKNOWN else bool(value)


def _equal(a, b):
    if a is UNKNOWN or b is UNKNOWN:
        return UNKNOWN
    if isinstance(a, str) and isinstance(b, str):
        return a.lower() == b.lower()
    return a == b


def evaluate_if(expression: str, context: dict[str, object]):
    """Evaluate a job ``if:`` in the subset these workflows use: ``==``,
    ``!=``, ``&&``, ``||``, ``!``, parentheses, string literals, ``true``,
    ``false``, ``null``, ``startsWith``, ``contains`` and dotted context
    names. A name missing from ``context`` is UNKNOWN, and the result is
    three-valued (Kleene): False only when no value of the unknown names
    could make the condition pass. String comparison ignores case, as
    GitHub's does."""
    text = expression.strip()
    if text.startswith("${{") and text.endswith("}}"):
        text = text[3:-2]
    tokens, pos = [], 0
    while pos < len(text):
        if text[pos:].strip() == "":
            break
        m = EXPR_TOKEN.match(text, pos)
        if not m:
            raise ValueError(f"cannot read {text[pos:]!r}")
        tokens.append((m.lastgroup, m.group(m.lastgroup)))
        pos = m.end()
    tokens.append(("end", ""))
    index = 0

    def peek():
        return tokens[index]

    def take(expected=None):
        nonlocal index
        token = tokens[index]
        if expected is not None and token[1] != expected:
            raise ValueError(f"expected {expected!r}, got {token[1]!r}")
        index += 1
        return token

    def parse_or():
        values = [parse_and()]
        while peek()[1] == "||":
            take()
            values.append(parse_and())
        if len(values) == 1:
            return values[0]
        truths = [_truth(v) for v in values]
        if True in truths:
            return True
        return UNKNOWN if UNKNOWN in truths else False

    def parse_and():
        values = [parse_comparison()]
        while peek()[1] == "&&":
            take()
            values.append(parse_comparison())
        if len(values) == 1:
            return values[0]
        truths = [_truth(v) for v in values]
        if False in truths:
            return False
        return UNKNOWN if UNKNOWN in truths else True

    def parse_comparison():
        left = parse_unary()
        if peek()[1] in ("==", "!="):
            op = take()[1]
            result = _equal(left, parse_unary())
            if op == "!=" and result is not UNKNOWN:
                result = not result
            return result
        return left

    def parse_unary():
        if peek()[1] == "!":
            take()
            value = _truth(parse_unary())
            return value if value is UNKNOWN else not value
        return parse_primary()

    def parse_primary():
        kind, value = take()
        if value == "(":
            inner = parse_or()
            take(")")
            return inner
        if kind == "str":
            return value[1:-1].replace("''", "'")
        if kind != "name":
            raise ValueError(f"unexpected {value!r}")
        if peek()[1] == "(":
            take("(")
            args = [parse_or()]
            while peek()[1] == ",":
                take()
                args.append(parse_or())
            take(")")
            if UNKNOWN in args:
                return UNKNOWN
            haystack, needle = (str(a or "").lower() for a in args)
            if value == "startsWith":
                return haystack.startswith(needle)
            if value == "contains":
                return needle in haystack
            raise ValueError(f"function {value!r} is not in the subset")
        literals = {"true": True, "false": False, "null": None}
        if value in literals:
            return literals[value]
        return context.get(value, UNKNOWN)

    result = parse_or()
    take("")
    return _truth(result)


def declared_events(workflow: dict) -> list[str]:
    on = workflow.get("on", workflow.get(True))
    if isinstance(on, str):
        return [on]
    return list(on)


def concierge_leaks(workflow: dict, guarded_ifs: dict[str, str]) -> list[str]:
    """Each guarded job and event under which the concierge App could still
    start the job: its ``if:`` is not False with the App as the actor and
    every other context value unknown."""
    events = declared_events(workflow)
    leaks = []
    for job_id, condition in guarded_ifs.items():
        for event in events:
            bots = [{"github.triggering_actor": CONCIERGE_BOT}]
            if event == "workflow_run" and CONCIERGE_RUN_GUARD in condition:
                # auto-fix also refuses a run whose upstream run the App
                # triggered; check that guard on its own.
                bots.append(
                    {"github.event.workflow_run.triggering_actor.login": CONCIERGE_BOT}
                )
            for bot in bots:
                context = {"github.event_name": event, **bot}
                if evaluate_if(condition, context) is not False:
                    leaks.append(f"{job_id} on {event} with {bot}")
    return leaks


class ConciergeGuardTest(unittest.TestCase):
    def test_every_job_is_guarded_or_needs_a_guarded_job(self):
        for name in CONCIERGE_GUARDED:
            jobs = load(name)["jobs"]
            guarded = {
                j
                for j, job in jobs.items()
                if CONCIERGE_GUARD in str(job.get("if", ""))
            }
            self.assertTrue(guarded, f"{name}: no job carries {CONCIERGE_GUARD!r}")
            for job_id, job in jobs.items():
                if job_id in guarded:
                    continue
                self.assertFalse(
                    runs_past_a_skipped_need(str(job.get("if", ""))),
                    f"{name}:{job_id} runs after a skipped guarded job",
                )
                seen, todo = set(), set(needs_of(job))
                while todo:
                    dep = todo.pop()
                    if dep not in seen:
                        seen.add(dep)
                        todo |= needs_of(jobs[dep])
                self.assertTrue(
                    seen & guarded,
                    f"{name}:{job_id} lacks the concierge guard and needs no job with it",
                )

    def test_status_functions_that_outlive_a_skip_are_caught(self):
        for condition in (
            "always()",
            "${{ !cancelled() }}",
            "! cancelled() && needs.a.result != 'failure'",
            "success() || failure()",
            "failure() ||success()",
        ):
            with self.subTest(condition=condition):
                self.assertTrue(runs_past_a_skipped_need(condition))
        for condition in (
            "success()",
            "failure()",
            "cancelled()",
            "github.event_name == 'push'",
        ):
            with self.subTest(condition=condition):
                self.assertFalse(runs_past_a_skipped_need(condition))

    def test_auto_fix_also_skips_runs_the_app_triggered_elsewhere(self):
        condition = str(load("auto-fix.yml")["jobs"]["gather-context"]["if"])
        self.assertIn(CONCIERGE_RUN_GUARD, condition)

    @staticmethod
    def guarded_ifs(workflow: dict) -> dict[str, str]:
        return {
            j: str(job["if"])
            for j, job in workflow["jobs"].items()
            if CONCIERGE_GUARD in str(job.get("if", ""))
        }

    def test_no_guarded_if_admits_the_app(self):
        # The text match above passes a guard ANDed with one alternative of an
        # `||`; evaluating the condition does not (#1251).
        for name in CONCIERGE_GUARDED:
            with self.subTest(workflow=name):
                workflow = load(name)
                self.assertEqual(
                    concierge_leaks(workflow, self.guarded_ifs(workflow)), []
                )

    def test_a_human_actor_passes_a_guarded_if(self):
        # Control: the evaluator does not answer False to everything. Each
        # context is one the workflow is meant to run for.
        admitting = {
            "auto-fix.yml": {
                "github.event_name": "workflow_run",
                "github.event.workflow_run.actor.type": "User",
                "github.event.workflow_run.actor.login": "laurigates",
                "github.event.workflow_run.conclusion": "failure",
                "github.event.workflow_run.head_commit.message": "feat: x",
            },
            "auto-resolve-conflicts.yml": {"github.event_name": "push"},
            "claude.yml": {
                "github.event_name": "issue_comment",
                "github.event.sender.type": "User",
                "github.event.comment.body": "@Claude please look",
            },
            "build-firmware.yml": {"github.event_name": "release"},
            "deploy-docs.yml": {
                "github.event_name": "push",
                "github.ref": "refs/heads/main",
            },
        }
        self.assertEqual(set(admitting), set(CONCIERGE_GUARDED))
        for name, context in admitting.items():
            with self.subTest(workflow=name):
                human = {
                    **context,
                    "github.triggering_actor": "laurigates",
                    "github.event.workflow_run.triggering_actor.login": "laurigates",
                }
                results = [
                    evaluate_if(c, human) for c in self.guarded_ifs(load(name)).values()
                ]
                self.assertIn(True, results)

    def test_a_guard_on_one_alternative_is_caught(self):
        # Mutation check: the draft of gather-context's condition from #1241,
        # with its parentheses balanced. Precedence makes it
        # (guard && guard2 && dispatch) || workflow_run.
        main = str(load("auto-fix.yml")["jobs"]["gather-context"]["if"])
        draft = main.replace("&& ((github.event_name", "&& (github.event_name", 1)
        self.assertTrue(draft.rstrip().endswith("))"))
        draft = draft.rstrip()[:-1]
        self.assertNotEqual(draft, main)
        workflow = load("auto-fix.yml")
        self.assertEqual(concierge_leaks(workflow, {"gather-context": main}), [])
        self.assertEqual(
            concierge_leaks(workflow, {"gather-context": draft}),
            [
                f"gather-context on workflow_run with {bot}"
                for bot in (
                    {"github.triggering_actor": CONCIERGE_BOT},
                    {"github.event.workflow_run.triggering_actor.login": CONCIERGE_BOT},
                )
            ],
        )

    def test_the_evaluator_reads_the_subset(self):
        ctx = {"a": "X", "b": None, "github.event_name": "push"}
        cases = {
            "a == 'x'": True,
            "a != 'x'": False,
            "b == null": True,
            "!b": True,
            "a == 'x' && b": False,
            "a == 'y' || github.event_name == 'push'": True,
            "unknown == 'z'": UNKNOWN,
            "unknown == 'z' && a == 'y'": False,
            "unknown == 'z' || a == 'x'": True,
            "!(unknown == 'z')": UNKNOWN,
            "startsWith(a, 'x') && contains('abc', 'B')": True,
            "${{ (a == 'x') && (b != 'it''s') }}": True,
        }
        for expression, expected in cases.items():
            with self.subTest(expression=expression):
                self.assertIs(evaluate_if(expression, ctx), expected)


class PagesDeployTest(unittest.TestCase):
    """A Pages deploy replaces the whole site, and two workflows make one."""

    def setUp(self):
        self.jobs = {
            (path.name, job_id): job
            for path in workflow_files()
            for job_id, job in load(path.name)["jobs"].items()
            if any(
                str(s.get("uses", "")).startswith("actions/deploy-pages@")
                for s in job.get("steps", [])
            )
        }

    def test_the_deploying_jobs_queue_behind_each_other(self):
        self.assertEqual(
            {name for name, _ in self.jobs}, {"build-firmware.yml", "deploy-docs.yml"}
        )
        for key, job in self.jobs.items():
            with self.subTest(job=key):
                self.assertEqual(
                    job.get("concurrency"), {"group": "pages-deploy", "queue": "max"}
                )

    def test_the_deploying_jobs_take_the_pages_from_main(self):
        for key, job in self.jobs.items():
            with self.subTest(job=key):
                refs = [
                    s["with"].get("ref")
                    for s in job["steps"]
                    if "docs/site" in s.get("with", {}).get("sparse-checkout", "")
                ]
                self.assertEqual(refs, ["main"])

    def test_the_deployed_artifact_is_kept(self):
        for key, job in self.jobs.items():
            with self.subTest(job=key):
                (upload,) = [
                    s
                    for s in job["steps"]
                    if s.get("uses", "").startswith("actions/upload-pages-artifact@")
                ]
                self.assertEqual(upload.get("with", {}).get("retention-days"), 90)

    def test_the_two_halves_of_the_site_do_not_overlap(self):
        pages = list((ROOT / "docs" / "site").iterdir())
        self.assertTrue(pages)
        self.assertEqual([p.name for p in pages if not p.is_dir()], [])
        self.assertNotIn("firmware", [p.name for p in pages])
        flasher = sorted(p.name for p in (ROOT / "docs" / "flasher").iterdir())
        self.assertEqual(flasher, ["index.html"])


class ClaudeCallersTest(unittest.TestCase):
    def test_auto_fix_pushes_with_the_release_please_app(self):
        jobs = load("auto-fix.yml")["jobs"]
        callers = [
            j
            for j in jobs.values()
            if "reusable-auto-fix.yml" in str(j.get("uses", ""))
        ]
        self.assertEqual(len(callers), 1)
        self.assertEqual(
            callers[0]["with"].get("app-id"), "${{ vars.RELEASE_PLEASE_CLIENT_ID }}"
        )
        self.assertEqual(
            callers[0]["secrets"].get("APP_PRIVATE_KEY"),
            "${{ secrets.RELEASE_PLEASE_PRIVATE_KEY }}",
        )

    def test_secret_scanning_runs_gitleaks_only(self):
        jobs = load("security-secrets.yml")["jobs"]
        self.assertIn("gitleaks", jobs)
        reusable = [
            job_id
            for job_id, job in jobs.items()
            if "reusable-security-secrets.yml" in str(job.get("uses", ""))
        ]
        self.assertEqual(reusable, [])


class PermissionsTest(unittest.TestCase):
    def test_every_workflow_declares_workflow_level_permissions(self):
        missing = sorted(
            p.name
            for p in workflow_files()
            if "permissions" not in load(p.name) and p.name not in INHERITS_REPO_DEFAULT
        )
        self.assertEqual(missing, [], "add a workflow-level permissions: block")

    def test_the_exemptions_are_still_bare_reusable_callers(self):
        # Tripwire: once a listed caller gains a permissions block, or is
        # deleted, its entry is stale.
        for name in sorted(INHERITS_REPO_DEFAULT):
            with self.subTest(workflow=name):
                self.assertTrue((WORKFLOWS / name).exists())
                workflow = load(name)
                self.assertNotIn("permissions", workflow)
                jobs = workflow["jobs"].values()
                self.assertTrue(all("uses" in job for job in jobs))

    def test_reusable_callers_grant_the_reusables_scopes(self):
        # Each caller, the laurigates/.github reusable it runs, and the scopes
        # that reusable declares at its workflow level (read at @main on
        # 2026-11-13). A called workflow gets no more than its caller job
        # grants, so with a read-only workflow level the caller job grants
        # exactly these. When a reusable adds a scope, its caller fails at
        # startup until the scope is added here and in the caller.
        callers = {
            "auto-fix.yml": (
                "reusable-auto-fix.yml",
                {
                    "contents": "write",
                    "pull-requests": "write",
                    "issues": "write",
                    "actions": "read",
                    "id-token": "write",
                },
            ),
            "auto-resolve-conflicts.yml": (
                "reusable-auto-resolve-conflicts.yml",
                {"contents": "write", "pull-requests": "write", "issues": "write"},
            ),
            "dependency-audit.yml": (
                "reusable-security-deps.yml",
                {"contents": "read"},
            ),
            "claude.yml": (
                "reusable-claude.yml",
                {
                    "contents": "write",
                    "pull-requests": "write",
                    "issues": "write",
                    "id-token": "write",
                    "actions": "read",
                },
            ),
            "fix-release-conflicts.yml": (
                "reusable-fix-release-conflicts.yml",
                {"contents": "write", "pull-requests": "write", "actions": "write"},
            ),
            "release-please.yml": (
                "reusable-release-please.yml",
                {"contents": "write", "pull-requests": "write"},
            ),
            "sync-ai-rules.yml": (
                "reusable-sync-ai-rules.yml",
                {"contents": "write", "pull-requests": "write"},
            ),
        }
        for name, (reusable, scopes) in sorted(callers.items()):
            with self.subTest(workflow=name):
                workflow = load(name)
                self.assertEqual(workflow.get("permissions"), {"contents": "read"})
                (caller,) = [
                    job
                    for job in workflow["jobs"].values()
                    if str(job.get("uses", "")).startswith(
                        f"laurigates/.github/.github/workflows/{reusable}@"
                    )
                ]
                self.assertEqual(caller.get("permissions"), scopes)


class IssueLabelsTest(unittest.TestCase):
    """One call labels issues and pull requests (#1066, decided 2026-11-20)."""

    def test_pull_requests_are_labelled_except_bot_heads(self):
        workflow = load("issue-labels.yml")
        self.assertIn("pull_request", workflow[True])
        (job,) = workflow["jobs"].values()
        self.assertNotIn("if", job)
        self.assertTrue(job["with"]["pr-labels"])
        # Only a manual run has inputs, so every other event writes.
        self.assertEqual(job["with"]["dry-run"], "${{ inputs.dry-run || false }}")
        self.assertEqual(
            job["with"]["skip-heads"].split(","), ["release-please--*", "renovate/*"]
        )


def glob_regex(glob: str) -> re.Pattern:
    """A dorny/paths-filter (picomatch) glob as a regex: ``**`` spans
    directories, ``*`` stays within one."""
    out, i = "", 0
    while i < len(glob):
        if glob.startswith("**/", i):
            out, i = out + "(?:.*/)?", i + 3
        elif glob.startswith("**", i):
            out, i = out + ".*", i + 2
        elif glob[i] == "*":
            out, i = out + "[^/]*", i + 1
        else:
            out, i = out + re.escape(glob[i]), i + 1
    return re.compile(out + r"\Z")


def tracked_files() -> list[str]:
    return subprocess.run(
        ["git", "-C", str(ROOT), "ls-files"],
        capture_output=True,
        text=True,
        check=True,
    ).stdout.split()


def local_hooks() -> list[dict]:
    config = yaml.safe_load(PRE_COMMIT.read_text())
    return [
        hook
        for repo in config["repos"]
        if repo["repo"] == "local"
        for hook in repo["hooks"]
    ]


class TestSuiteTest(unittest.TestCase):
    def setUp(self):
        self.jobs = load("test.yml")["jobs"]
        (filter_step,) = [
            s for s in self.jobs["detect-changes"]["steps"] if s.get("id") == "filter"
        ]
        filters = yaml.safe_load(filter_step["with"]["filters"])
        self.any_code = [glob_regex(g) for g in filters["any-code"]]
        always_on = [
            job for job in self.jobs.values() if "needs" not in job and "if" not in job
        ]
        self.always_on_runs = [
            str(step.get("run", "")).replace(" -v ", " ")
            for job in always_on
            for step in job.get("steps") or []
        ]
        self.config_hooks = set(
            str(self.jobs[CONFIG_HOOKS_JOB].get("env", {}).get("HOOKS", "")).split()
        )
        # Other workflows that run on pull requests: their path filter (None
        # when there is none) and the scripts they run.
        self.pr_workflows = []
        for path in workflow_files():
            if path.name == "test.yml":
                continue
            workflow = load(path.name)
            triggers = workflow.get(True) or workflow.get("on") or {}
            if not isinstance(triggers, dict) or "pull_request" not in triggers:
                continue
            paths = (triggers["pull_request"] or {}).get("paths")
            self.pr_workflows.append(
                (
                    None if paths is None else [glob_regex(g) for g in paths],
                    [str(s.get("run", "")) for _, _, s in steps_of(workflow)],
                )
            )

    def run_by_its_own_workflow(self, entry: str, file: str) -> bool:
        """A workflow other than test.yml runs ``entry`` on a PR touching
        ``file``, as build-guide-check.yml runs check-typst-docs (#693)."""
        return any(
            (paths is None or any(g.match(file) for g in paths))
            and any(entry in run for run in runs)
            for paths, runs in self.pr_workflows
        )

    def uncovered(self, hook_ids: set[str], runs: list[str]) -> list[str]:
        """``hook: file`` for each CI-config file a local hook watches that
        neither any-code, an always-on job nor the file's own workflow
        covers."""
        top_exclude = re.compile(
            yaml.safe_load(PRE_COMMIT.read_text()).get("exclude") or r"(?!)"
        )
        files = [
            f
            for f in tracked_files()
            if CI_CONFIG.search(f) and not top_exclude.search(f)
        ]
        gaps = []
        for hook in local_hooks():
            if not hook.get("files"):
                continue
            if hook["id"] in hook_ids or any(hook["entry"] in r for r in runs):
                continue
            watched = re.compile(hook["files"])
            gaps += [
                f"{hook['id']}: {f}"
                for f in files
                if watched.search(f)
                and not any(g.match(f) for g in self.any_code)
                and not self.run_by_its_own_workflow(hook["entry"], f)
            ]
        return gaps

    def test_hooks_guarding_ci_config_run_on_a_config_only_pr(self):
        self.assertEqual(self.uncovered(self.config_hooks, self.always_on_runs), [])

    def test_coverage_check_has_teeth(self):
        # Control: without the always-on jobs, the hooks the issue names are
        # uncovered on exactly the files a workflow-only PR changes.
        gaps = self.uncovered(set(), [])
        for expected in (
            "workflow-structure: .github/workflows/test.yml",
            "kconfig-symbols: Dockerfile",
            "kconfig-symbols: .github/workflows/build-firmware.yml",
            "check-flash-recipes: .github/actions/setup-tools/action.yml",
            "check-flash-recipes-tests: Dockerfile",
            "python-suites: .github/python-suites.json",
            # A root config file and a Claude hook, outside .github/ (#1148,
            # #1130).
            "check-ota-consumer-agreement: release-please-config.json",
            "check-ota-consumer-agreement-tests: release-please-config.json",
            "post-edit-lint-hook: .claude/hooks/post-edit-lint.sh",
        ):
            self.assertIn(expected, gaps)
        typst_docs = "python3 tools/check-typst-docs.py"
        build_guide = ".github/workflows/build-guide-check.yml"
        self.assertTrue(self.run_by_its_own_workflow(typst_docs, build_guide))
        self.assertFalse(self.run_by_its_own_workflow(typst_docs, "Dockerfile"))

    def test_glob_regex_follows_picomatch(self):
        for glob, path, hit in (
            ("packages/**", "packages/a/b.c", True),
            ("**/docs/*.typ", "docs/x.typ", True),
            ("**/docs/*.typ", "pkg/a/docs/x.typ", True),
            ("**/docs/*.typ", "pkg/docs/auto/x.typ", False),
            ("tools/*.py", "tools/a/b.py", False),
            ("Dockerfile", "a/Dockerfile", False),
        ):
            with self.subTest(glob=glob, path=path):
                self.assertEqual(bool(glob_regex(glob).match(path)), hit)

    def test_config_hooks_job_runs_on_every_event_and_names_real_hooks(self):
        job = self.jobs[CONFIG_HOOKS_JOB]
        self.assertNotIn("needs", job)
        self.assertNotIn("if", job)
        self.assertTrue(self.config_hooks)
        unknown = self.config_hooks - {h["id"] for h in local_hooks()}
        self.assertEqual(unknown, set())

    def test_config_hooks_job_fetches_the_release_tags(self):
        # workflow-structure checks every release tag in the clone, and
        # skips when there are none; the checkout fetches no tags.
        steps = self.jobs[CONFIG_HOOKS_JOB]["steps"]
        runs = [str(s.get("run", "")) for s in steps]
        fetch = [i for i, r in enumerate(runs) if "refs/tags/*:refs/tags/*" in r]
        hooks = [i for i, r in enumerate(runs) if "pre-commit run" in r]
        self.assertEqual(len(fetch), 1)
        self.assertLess(fetch[0], hooks[0])

    def test_a_push_runs_the_jobs_any_code_selects(self):
        # On push, the workflow's own path filter decides whether
        # detect-changes runs at all, so every any-code glob must be in it.
        paths = load("test.yml")[True]["push"]["paths"]
        (filter_step,) = [
            s for s in self.jobs["detect-changes"]["steps"] if s.get("id") == "filter"
        ]
        globs = yaml.safe_load(filter_step["with"]["filters"])["any-code"]
        self.assertIn("ruff.toml", globs)
        self.assertEqual([g for g in globs if g not in paths], [])

    def test_every_gating_job_reaches_the_summary_check(self):
        summary = self.jobs["test-summary"]
        script = summary["steps"][-1]["run"]
        loop = script[script.index("for result in") :]
        for job_id in self.jobs:
            if job_id == "test-summary":
                continue
            with self.subTest(job=job_id):
                self.assertIn(job_id, summary["needs"])
                gated = f"needs.{job_id}.result" in loop
                self.assertEqual(gated, job_id not in ADVISORY_JOBS)

    def test_the_summary_fails_on_a_job_that_failed_or_timed_out(self):
        # A job that hits its timeout-minutes ends "cancelled", not "failure".
        # Test Summary is the one required check, so letting that through
        # would merge code the job never checked (#1447).
        script = self.jobs["test-summary"]["steps"][-1]["run"]
        for result, code in (
            ("success", 0),
            ("skipped", 0),
            ("failure", 1),
            ("cancelled", 1),
        ):
            with self.subTest(result=result), tempfile.TemporaryDirectory() as scratch:
                run = script.replace("${{ needs.lint-c.result }}", result)
                run = re.sub(r"\$\{\{ needs\.[\w-]+\.result \}\}", "success", run)
                self.assertNotIn("${{", run)
                proc = subprocess.run(
                    ["bash", "-e", "-c", run],
                    env={**os.environ, "GITHUB_STEP_SUMMARY": f"{scratch}/summary"},
                    capture_output=True,
                    text=True,
                )
                self.assertEqual(proc.returncode, code, proc.stdout + proc.stderr)


class CppcheckGateTest(unittest.TestCase):
    """test.yml's C/C++ Linting fails on a cppcheck finding (#1364). It ran
    ``--advisory`` and uploaded a report nobody read, while ``just lint-c``
    failed locally on the same findings."""

    def test_lint_c_runs_cppcheck_blocking(self):
        runs = [
            str(s.get("run", "")) for s in load("test.yml")["jobs"]["lint-c"]["steps"]
        ]
        (lint,) = [r for r in runs if "cquality.sh lint" in r]
        self.assertNotIn("--advisory", lint)

    def test_lint_c_runs_on_a_fixed_image(self):
        # The apt cppcheck follows the runner image, and a newer one can find
        # more: 2.19 reported 27 findings 2.13 did not. A blocking gate needs a
        # fixed version; moving it is a PR that clears the new findings.
        self.assertEqual(load("test.yml")["jobs"]["lint-c"]["runs-on"], "ubuntu-26.04")

    def test_every_job_that_uses_apt_has_a_timeout(self):
        # An apt mirror hung lint-c for over 40 minutes on #1434 and the
        # balancebot build for 50 on #1447; the default limit is 6 hours.
        jobs = {
            (path.name, job_id): job.get("timeout-minutes")
            for path in workflow_files()
            for job_id, job in load(path.name)["jobs"].items()
            if any("apt-get" in str(s.get("run", "")) for s in job.get("steps") or [])
        }
        self.assertIn(("test.yml", "lint-c"), jobs)
        slow = {k: v for k, v in jobs.items() if not isinstance(v, int) or v > 45}
        self.assertEqual(slow, {}, "set timeout-minutes on the job")

    def run_toolchain_step(self, slow_attempts: int) -> list[str]:
        """Run _ci-build-pico.yml's install step with a stub sudo whose first
        ``slow_attempts`` downloads are cut off. Returns the sudo commands."""
        steps = load("_ci-build-pico.yml")["jobs"]["build"]["steps"]
        (step,) = [s for s in steps if s.get("name") == "Install ARM toolchain"]
        with tempfile.TemporaryDirectory() as scratch:
            stub = Path(scratch) / "sudo"
            stub.write_text(
                "#!/usr/bin/env bash\n"
                'case "$1" in\n'
                '  tee) echo "tee $2 $(cat)" >> "$STUB_LOG" ;;\n'
                '  *) echo "$*" >> "$STUB_LOG" ;;\n'
                "esac\n"
                '[ "$1" != timeout ] ||\n'
                '  [ "$(grep -c ^timeout "$STUB_LOG")" -gt "$STUB_SLOW" ] || exit 124\n'
            )
            stub.chmod(0o755)
            log = Path(scratch) / "log"
            proc = subprocess.run(
                ["bash", "-e", "-c", step["run"]],
                env={
                    **os.environ,
                    "PATH": f"{scratch}{os.pathsep}{os.environ['PATH']}",
                    "STUB_LOG": str(log),
                    "STUB_SLOW": str(slow_attempts),
                },
                capture_output=True,
                text=True,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            return [line.split()[0] for line in log.read_text().splitlines()]

    def test_a_slow_toolchain_download_moves_to_another_mirror(self):
        # The runner's Azure mirror served one #1447 build at 100 kB/s through
        # three attempts and the final install, so a retry there is no cure.
        self.assertEqual(self.run_toolchain_step(0), ["apt-get", "timeout", "apt-get"])
        self.assertEqual(
            self.run_toolchain_step(1),
            ["apt-get", "timeout", "tee", "timeout", "apt-get"],
        )

    def test_the_report_uploads_on_failure_too(self):
        steps = load("test.yml")["jobs"]["lint-c"]["steps"]
        (upload,) = [s for s in steps if "upload-artifact" in str(s.get("uses", ""))]
        self.assertIn("always()", str(upload.get("if", "")))


class ClangFormatPinTest(unittest.TestCase):
    """test.yml's Format Check installs the clang-format the pre-commit hook
    pins (#1082). Its install step runs here with stub ``yq`` and ``pipx``:
    the runner's yq is mikefarah's, which this test does not assume."""

    def setUp(self):
        config = yaml.safe_load(PRE_COMMIT.read_text())
        (self.repo,) = [
            r
            for r in config["repos"]
            if any(h["id"] == "clang-format" for h in r.get("hooks", []))
        ]
        job = load("test.yml")["jobs"]["format-check"]
        (step,) = [s for s in job["steps"] if s.get("name") == "Install clang-format"]
        self.script = step["run"]

    def run_step(self, rev: str) -> tuple[int, str]:
        """Run the step with a yq that prints ``rev`` when asked for the
        hook's repo, and ``null`` otherwise. Returns its exit code and the
        arguments pipx got."""
        with tempfile.TemporaryDirectory() as scratch:
            bin_dir = Path(scratch)
            for name, body in (
                (
                    "yq",
                    'if [[ "$1" == *"\\"$STUB_URL\\""* && "$2" == .pre-commit-config.yaml ]]; '
                    'then echo "$STUB_REV"; else echo null; fi\n',
                ),
                ("pipx", 'echo "$*" >> "$PIPX_LOG"\n'),
            ):
                (bin_dir / name).write_text("#!/usr/bin/env bash\n" + body)
                (bin_dir / name).chmod(0o755)
            log = bin_dir / "pipx.log"
            log.touch()
            env = {
                **os.environ,
                "PATH": f"{bin_dir}{os.pathsep}{os.environ['PATH']}",
                "STUB_URL": self.repo["repo"],
                "STUB_REV": rev,
                "PIPX_LOG": str(log),
            }
            proc = subprocess.run(
                ["bash", "-e", "-c", self.script],
                cwd=ROOT,
                env=env,
                capture_output=True,
                text=True,
            )
            return proc.returncode, log.read_text().strip()

    def test_format_check_installs_the_hooks_rev(self):
        rev = self.repo["rev"]
        self.assertRegex(rev, r"^v\d")
        self.assertEqual(self.run_step(rev), (0, f"install clang-format=={rev[1:]}"))
        self.assertNotRegex(
            self.script, r"clang-format==\d", "read the rev, not a copy"
        )

    def test_format_check_fails_without_a_rev(self):
        for rev in ("null", "", "18.1.8"):
            with self.subTest(rev=rev):
                self.assertEqual(self.run_step(rev), (1, ""))

    def test_a_rev_bump_runs_format_check(self):
        (filter_step,) = [
            s
            for s in load("test.yml")["jobs"]["detect-changes"]["steps"]
            if s.get("id") == "filter"
        ]
        c_code = yaml.safe_load(filter_step["with"]["filters"])["c-code"]
        self.assertIn(".pre-commit-config.yaml", c_code)
        # cquality.sh hands cppcheck this library file.
        self.assertIn("tools/cppcheck-esp-idf.cfg", c_code)


class SimulationCoverageTest(unittest.TestCase):
    """The plant's tests are held by their own coverage floor, and the
    Python Suites job has a time limit (#1191). Deleting the plant's tests
    left the whole-package total (41 %) above its 25 % floor at 31 %, with
    plant.py at 36 %."""

    def setUp(self):
        self.jobs = load("test.yml")["jobs"]

    def test_plant_and_arena_have_their_own_floor(self):
        runs = [
            str(s.get("run", "")) for s in self.jobs["test-python-simulation"]["steps"]
        ]
        (report,) = [r for r in runs if "coverage report" in r]
        include = re.search(r"--include[= ]'?([^'\s]+)", report)
        self.assertIsNotNone(include, report)
        self.assertEqual(
            set(include.group(1).split(",")),
            {"src/robocar_sim/plant.py", "src/robocar_sim/arena.py"},
        )
        floor = re.search(r"--fail-under[= ](\d+)", report)
        self.assertIsNotNone(floor, report)
        self.assertGreaterEqual(int(floor.group(1)), 90)

    def test_python_suites_job_has_a_timeout(self):
        timeout = self.jobs["python-suites"].get("timeout-minutes")
        self.assertIsInstance(timeout, int)
        self.assertLessEqual(timeout, 60)


def drift_step() -> str:
    (step,) = [
        s
        for _, _, s in steps_of(load("build-guide-check.yml"))
        if str(s.get("name", "")).endswith(DRIFT_STEP_SUFFIX)
    ]
    return step["run"]


class GitGateTest(unittest.TestCase):
    def test_pattern_catches_the_shapes_it_targets(self):
        for text in (
            'if [ -z "$(git status --porcelain -- "${drift_paths[@]}")" ]; then',
            '[[ -n "$(git status --porcelain)" ]] && exit 1',
            'test -z "$(git diff --name-only)"',
            "done < <(git ls-files ':(glob)**/docs/*.typ')",
            "if ! git diff --quiet -- 'docs/schematics/images/*.png'; then",
            "git diff --exit-code -- out/",
        ):
            self.assertIsNotNone(HIDDEN_GIT_FAILURE.search(text), text)
        for text in (
            'drift=$(git status --porcelain -- "${drift_paths[@]}")',
            'if [ -z "$drift" ]; then',
            "git --no-pager diff --stat -- 'docs/schematics/images/*.svg'",
            'mapfile -t projects < <(jq -r ".include[].project" <<< "$MATRIX")',
        ):
            self.assertIsNone(HIDDEN_GIT_FAILURE.search(text), text)

    def test_no_gate_hides_a_git_failure(self):
        found = []
        for path in sorted(WORKFLOWS.glob("*.yml")):
            for job_id, index, step in steps_of(load(path.name)):
                for line in str(step.get("run", "")).splitlines():
                    if line.lstrip().startswith("#"):
                        continue
                    if HIDDEN_GIT_FAILURE.search(line):
                        label = step.get("name", f"step {index}")
                        found.append(f"{path.name}: {job_id} / {label}: {line.strip()}")
        self.assertEqual(
            found,
            [],
            "assign git's output to a variable first (set -e then catches a "
            "failure), and read drift with git status --porcelain",
        )


class BuildGuideDriftStepTest(unittest.TestCase):
    """build-guide-check.yml's drift step, run against a scratch repository
    with stub ``typst`` and ``git``, so a failing git can be staged."""

    REAL_GIT = shutil.which("git")

    def setUp(self):
        scratch = tempfile.TemporaryDirectory()
        self.addCleanup(scratch.cleanup)
        self.root = Path(scratch.name)
        self.repo = self.root / "repo"
        docs = self.repo / "pkg" / "docs"
        docs.mkdir(parents=True)
        (docs / "guide.typ").write_text("= Guide\n")
        (docs / "guide.pdf").write_text("pdf\n")
        self.env = {
            **os.environ,
            "GIT_CONFIG_GLOBAL": os.devnull,
            "GIT_CONFIG_NOSYSTEM": "1",
            "GIT_AUTHOR_NAME": "t",
            "GIT_AUTHOR_EMAIL": "t@example.invalid",
            "GIT_COMMITTER_NAME": "t",
            "GIT_COMMITTER_EMAIL": "t@example.invalid",
            "TYPST_VERSION": "0.0.0-stub",
        }
        for args in (("init", "-q"), ("add", "."), ("commit", "-q", "-m", "init")):
            subprocess.run(
                [self.REAL_GIT, "-C", str(self.repo), *args],
                check=True,
                capture_output=True,
                env=self.env,
            )
        bin_dir = self.root / "bin"
        bin_dir.mkdir()
        # typst: --version prints; compile writes $STUB_PDF to the output if
        # set, else leaves the committed PDF as it is.
        self._stub(
            bin_dir / "typst",
            '[ "$1" = --version ] && { echo "typst stub"; exit 0; }\n'
            'out="${!#}"\n'
            '[ -z "${STUB_PDF-}" ] || printf "%s\\n" "$STUB_PDF" > "$out"\n',
        )
        # git: fails (exit 128) when any argument equals $STUB_GIT_FAIL.
        self._stub(
            bin_dir / "git",
            'for a in "$@"; do\n'
            '  [ "$a" = "${STUB_GIT_FAIL-}" ] && { echo "stub: git $a fails" >&2; exit 128; }\n'
            "done\n"
            f'exec "{self.REAL_GIT}" "$@"\n',
        )
        self.env["PATH"] = f"{bin_dir}{os.pathsep}{os.environ['PATH']}"

    @staticmethod
    def _stub(path: Path, body: str) -> None:
        path.write_text("#!/usr/bin/env bash\n" + body)
        path.chmod(0o755)

    def run_step(self, **env: str) -> subprocess.CompletedProcess:
        script = self.root / "step.sh"
        script.write_text(drift_step())
        return subprocess.run(
            ["bash", str(script)],
            cwd=self.repo,
            env={**self.env, **env},
            capture_output=True,
            text=True,
        )

    def test_committed_state_is_up_to_date(self):
        result = self.run_step()
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("up to date: pkg/docs/guide.pdf", result.stdout)

    def test_a_recompiled_pdf_that_differs_fails(self):
        result = self.run_step(STUB_PDF="changed")
        self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
        self.assertIn("Committed Typst output is stale", result.stdout)

    def test_a_failing_git_status_fails_the_step(self):
        result = self.run_step(STUB_GIT_FAIL="status")
        self.assertNotEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertNotIn("up to date", result.stdout)

    def test_a_failing_document_discovery_fails_the_step(self):
        result = self.run_step(STUB_GIT_FAIL="ls-files")
        self.assertNotEqual(result.returncode, 0, result.stdout + result.stderr)


# A `uses:` line and its ref. Third-party actions are pinned to a full commit
# SHA with the tag in a trailing comment, which Renovate's github-actions
# manager keeps in step (issue #1103). GitHub's own actions/*, the
# laurigates/.github reusables (@main by design) and local ./ refs are exempt.
USES_LINE = re.compile(r"^\s*(?:-\s+)?uses:\s*(\S+)(.*)$")
PINNED_SUFFIX = re.compile(r"@[0-9a-f]{40}\Z")
VERSION_COMMENT = re.compile(r"\s+#\s+v\d+\.\d+\.\d+\Z")
UNPINNED_BY_DESIGN = ("./", "actions/", "laurigates/.github/")


def is_pinned(ref: str, rest: str) -> bool:
    """A full 40-hex commit SHA, then a ``# vX.Y.Z`` comment and nothing else."""
    return bool(PINNED_SUFFIX.search(ref) and VERSION_COMMENT.fullmatch(rest))


def third_party_refs() -> list[tuple[str, int, str, str]]:
    """(file, line, ref, rest of line) for each third-party ``uses:``."""
    files = workflow_files() + sorted(
        (ROOT / ".github" / "actions").glob("*/action.yml")
    )
    refs = []
    for path in files:
        for n, line in enumerate(path.read_text().splitlines(), 1):
            m = USES_LINE.match(line)
            if m and not m.group(1).startswith(UNPINNED_BY_DESIGN):
                refs.append((str(path.relative_to(ROOT)), n, m.group(1), m.group(2)))
    return refs


class ActionPinTest(unittest.TestCase):
    def test_third_party_actions_are_pinned_to_a_commit(self):
        refs = third_party_refs()
        self.assertTrue(refs)
        unpinned = [
            f"{f}:{n}: {ref}{rest}"
            for f, n, ref, rest in refs
            if not is_pinned(ref, rest)
        ]
        self.assertEqual(unpinned, [], "pin to the tag's commit SHA with # vX.Y.Z")

    def test_pin_check_refuses_a_tag_and_a_bare_sha(self):
        sha = "0123456789abcdef0123456789abcdef01234567"
        for ref, rest, pinned in (
            (f"dorny/paths-filter@{sha}", " # v4.0.3", True),
            ("dorny/paths-filter@v4.0.3", "", False),
            (f"dorny/paths-filter@{sha}", "", False),
            (f"dorny/paths-filter@{sha[:12]}", " # v4.0.3", False),
        ):
            with self.subTest(ref=ref, rest=rest):
                self.assertEqual(is_pinned(ref, rest), pinned)


# `owner/repo[/path]@ref`, and the version a SHA pin names in its comment.
ACTION_REF = re.compile(r"^([\w.-]+/[\w./-]+)@(\S+)$")
SHA_COMMENT = re.compile(r"#\s+(v\d+\.\d+\.\d+)")


def action_versions() -> dict[str, set[str]]:
    """Every version each action is used at: the tag, or a SHA pin's comment."""
    files = workflow_files() + sorted(
        (ROOT / ".github" / "actions").glob("*/action.yml")
    )
    versions: dict[str, set[str]] = {}
    for path in files:
        for line in path.read_text().splitlines():
            m = USES_LINE.match(line)
            if not m or m.group(1).startswith(("./", "laurigates/.github/")):
                continue
            ref = ACTION_REF.match(m.group(1))
            if ref is None:
                continue
            name, version = ref.groups()
            if PINNED_SUFFIX.search("@" + version):
                comment = SHA_COMMENT.search(m.group(2))
                version = comment.group(1) if comment else version
            versions.setdefault(name, set()).add(version)
    return versions


class ActionVersionTest(unittest.TestCase):
    def test_each_action_is_used_at_one_version(self):
        versions = action_versions()
        self.assertIn("actions/checkout", versions)
        drift = {name: sorted(v) for name, v in versions.items() if len(v) > 1}
        self.assertEqual(drift, {}, "move every use of an action to one version")

    def test_a_sha_pin_counts_as_its_comment_version(self):
        sha = "0123456789abcdef0123456789abcdef01234567"
        line = f"      - uses: actions/checkout@{sha} # v7.0.1"
        m = USES_LINE.match(line)
        self.assertEqual(SHA_COMMENT.search(m.group(2)).group(1), "v7.0.1")


class CodeqlTest(unittest.TestCase):
    """Static analysis on every PR (#1364): CodeQL without a build, since the
    firmware builds need the ESP-IDF container."""

    def setUp(self):
        self.workflow = load("codeql.yml")
        self.triggers = self.workflow.get(True) or self.workflow.get("on")

    def test_runs_on_prs_pushes_and_a_schedule(self):
        self.assertIn("pull_request", self.triggers)
        self.assertEqual(self.triggers["push"]["branches"], ["main"])
        self.assertTrue(self.triggers["schedule"])

    def test_scans_c_python_and_actions_without_a_build(self):
        (job,) = self.workflow["jobs"].values()
        matrix = job["strategy"]["matrix"]["include"]
        self.assertEqual(
            {(m["language"], m["build-mode"]) for m in matrix},
            {("c-cpp", "none"), ("python", "none"), ("actions", "none")},
        )

    def test_writes_only_security_events(self):
        self.assertEqual(self.workflow["permissions"], {"contents": "read"})
        (job,) = self.workflow["jobs"].values()
        self.assertEqual(
            job["permissions"],
            {"actions": "read", "contents": "read", "security-events": "write"},
        )


class ActionlintGateTest(unittest.TestCase):
    """The actionlint hook runs in CI Config Hooks on every event (#1103):
    a local hook, so the coverage check above sees it, with shellcheck and
    pyflakes off, which this session and a developer machine may lack. The
    job installs the pinned release and checks its sha256 first; every other
    job that runs all hooks skips it, and cloud sessions install the same
    release."""

    INSTALL_PKGS = ROOT / "scripts" / "install_pkgs.sh"
    # The arguments of one `pre-commit run`, up to the end of the line or a
    # shell operator, once backslash continuations are joined.
    PRE_COMMIT_RUN = re.compile(r"\bpre-commit run\b([^\n|;&]*)")
    # Flags of `pre-commit run` that take a value (`pre-commit run --help`,
    # pre-commit 4.7.0): the word after one is not a hook id.
    VALUE_FLAGS = frozenset(
        [
            "-c",
            "--config",
            "--color",
            "--hook-stage",
            "--remote-branch",
            "--local-branch",
            "--from-ref",
            "--source",
            "-s",
            "--to-ref",
            "--origin",
            "-o",
            "--pre-rebase-upstream",
            "--pre-rebase-branch",
            "--commit-msg-filename",
            "--prepare-commit-message-source",
            "--commit-object-name",
            "--remote-name",
            "--remote-url",
            "--checkout-type",
            "--is-squash-merge",
            "--rewrite-command",
        ]
    )

    @classmethod
    def runs_every_hook(cls, run: str) -> bool:
        """The script has a `pre-commit run` that names no hook id, so it runs
        every hook. `pre-commit run "$hook"` and `pre-commit run ruff` name one."""
        script = re.sub(r"\\\n\s*", " ", run)
        for found in cls.PRE_COMMIT_RUN.finditer(script):
            words = iter(found.group(1).split())
            hook = None
            for word in words:
                if word == "--files":
                    break  # the rest are file names
                if word in cls.VALUE_FLAGS:
                    next(words, None)
                elif not word.startswith("-"):
                    hook = word
                    break
            if hook is None:
                return True
        return False

    def test_hook_switches_off_the_external_linters(self):
        (hook,) = [h for h in local_hooks() if h["id"] == "actionlint"]
        entry = hook["entry"].split()
        self.assertEqual(entry[0], "actionlint")
        self.assertIn("-shellcheck=", entry)
        self.assertIn("-pyflakes=", entry)

    def test_config_hooks_job_installs_a_checked_pinned_release(self):
        steps = load("test.yml")["jobs"][CONFIG_HOOKS_JOB]["steps"]
        runs = [str(s.get("run", "")) for s in steps]
        (install,) = [i for i, r in enumerate(runs) if "rhysd/actionlint" in r]
        env = steps[install].get("env", {})
        self.assertRegex(str(env.get("ACTIONLINT_VERSION")), r"^\d+\.\d+\.\d+$")
        self.assertRegex(str(env.get("ACTIONLINT_SHA256")), r"^[0-9a-f]{64}$")
        self.assertIn("sha256sum -c", runs[install])
        hooks = [i for i, r in enumerate(runs) if "pre-commit run" in r]
        self.assertLess(install, hooks[0])

    def test_hook_runs_on_a_local_action_change(self):
        # actionlint checks the inputs a workflow passes to a local action, so
        # removing one from action.yml breaks the workflow that passes it.
        (hook,) = [h for h in local_hooks() if h["id"] == "actionlint"]
        files = re.compile(hook["files"])
        actions = [
            p
            for p in tracked_files()
            if re.fullmatch(r"\.github/actions/.+/action\.ya?ml", p)
        ]
        self.assertIn(".github/actions/setup-tools/action.yml", actions)
        for path in [".github/workflows/test.yml", ".github/actionlint.yaml", *actions]:
            self.assertRegex(path, files)
        for path in [".github/project-matrix.json", "tools/test_workflows.py"]:
            self.assertNotRegex(path, files)

    def test_this_suite_reruns_when_a_file_it_reads_changes(self):
        # The tests of this class read the hook config, the local actions and
        # install_pkgs.sh. The hook that runs this suite has to match them, or
        # a local commit that changes only one of them skips the suite.
        (hook,) = [h for h in local_hooks() if h["id"] == "workflow-structure"]
        files = re.compile(hook["files"])
        for path in (
            ".pre-commit-config.yaml",
            "scripts/install_pkgs.sh",
            ".github/actions/setup-tools/action.yml",
            ".github/workflows/test.yml",
            "tools/test_workflows.py",
        ):
            self.assertRegex(path, files)

    def test_every_full_pre_commit_run_installs_or_skips_actionlint(self):
        # A job that runs every hook without installing actionlint fails on
        # "Executable `actionlint` not found" unless SKIP names it.
        workflow = load("test.yml")
        full_runs = 0
        for job_id, job in workflow["jobs"].items():
            steps = job.get("steps") or []
            installed = False
            for step in steps:
                run = str(step.get("run", ""))
                if "rhysd/actionlint" in run and "sha256sum -c" in run:
                    installed = True
                if not self.runs_every_hook(run):
                    continue
                full_runs += 1
                skip = {
                    **(workflow.get("env") or {}),
                    **(job.get("env") or {}),
                    **(step.get("env") or {}),
                }.get("SKIP", "")
                skipped = {s.strip() for s in str(skip).split(",")}
                with self.subTest(job=job_id, step=step.get("name")):
                    self.assertTrue(
                        installed or "actionlint" in skipped,
                        "install actionlint before this step or add it to SKIP",
                    )
        self.assertGreater(full_runs, 0, "found no `pre-commit run` over all hooks")

    def test_which_pre_commit_runs_count_as_running_every_hook(self):
        # The forms the check above has to recognise, and the ones it must not.
        every_hook = (
            "pre-commit run --all-files --show-diff-on-failure",
            "pre-commit run --all-files \\\n  --show-diff-on-failure",
            "pre-commit run --from-ref origin/main --to-ref HEAD",
            "pre-commit run --hook-stage manual --all-files",
            "pre-commit run --files a.py b.py",
            "pre-commit run -a || failed=1",
        )
        one_hook = (
            'pre-commit run "$hook" --all-files --show-diff-on-failure',
            "pre-commit run ruff --all-files",
            "pre-commit run --all-files ruff",
            "pre-commit run --hook-stage manual actionlint",
            "pre-commit install",
        )
        for run in every_hook:
            with self.subTest(run=run):
                self.assertTrue(self.runs_every_hook(run))
        for run in one_hook:
            with self.subTest(run=run):
                self.assertFalse(self.runs_every_hook(run))

    def test_cloud_sessions_install_the_actionlint_ci_pins(self):
        # scripts/install_pkgs.sh installs the release CI Config Hooks runs,
        # checked against the same sha256, so `pre-commit run --all-files`
        # passes in a cloud session.
        steps = load("test.yml")["jobs"][CONFIG_HOOKS_JOB]["steps"]
        (ci,) = [s for s in steps if "rhysd/actionlint" in str(s.get("run", ""))]
        script = self.INSTALL_PKGS.read_text()
        for name in ("ACTIONLINT_VERSION", "ACTIONLINT_SHA256"):
            session = re.search(rf'^{name}="([^"]+)"', script, re.MULTILINE)
            self.assertIsNotNone(session, f"{name} missing from install_pkgs.sh")
            self.assertEqual(session.group(1), str(ci["env"][name]), name)
        self.assertIn("sha256sum -c", script)


if __name__ == "__main__":
    unittest.main()
