"""The dev image keeps every chip and feature a project builds with.

The Dockerfile strips /opt/esp down to what its build arguments ask for
(tools/docker/strip-idf.sh), and docker-compose.yml sets those arguments. A
project that needs a part the image leaves out would fail late, at export or
link time; these tests fail first and name the argument to set (#1397).
"""

from __future__ import annotations

import re
import subprocess
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]

IMAGE_ARGS = ("IDF_TARGETS", "WITH_ULP_RISCV", "WITH_PICOLIBC", "WITH_QEMU")

# A project's sdkconfig line that needs the matching WITH_* argument.
FEATURES = {
    "WITH_PICOLIBC": re.compile(r"^CONFIG_LIBC_PICOLIBC=y$", re.MULTILINE),
    "WITH_ULP_RISCV": re.compile(r"^CONFIG_ULP_COPROC_TYPE_RISCV=y$", re.MULTILINE),
}
SDKCONFIG_TARGET = re.compile(r'^CONFIG_IDF_TARGET="([a-z0-9]+)"$', re.MULTILINE)
JUSTFILE_TARGET = re.compile(r'^target\s*:=\s*"([a-z0-9]+)"', re.MULTILINE)


def image_args(dockerfile: str, compose: str) -> dict[str, str]:
    """The Dockerfile's ARG defaults, overridden by docker-compose.yml's args."""
    args = {}
    for name in IMAGE_ARGS:
        default = re.search(rf"^ARG {name}=(\S+)$", dockerfile, re.MULTILINE)
        if default is None:
            raise ValueError(f"Dockerfile has no default for ARG {name}")
        args[name] = default.group(1)
        override = re.search(rf'^\s+{name}:\s*"?([^"\s]+)"?\s*$', compose, re.MULTILINE)
        if override is not None:
            args[name] = override.group(1)
    return args


def project_needs(files: dict[str, str]) -> dict[str, set[str]]:
    """Map each needed target and WITH_* argument to the files that need it."""
    needs: dict[str, set[str]] = {}
    for path, text in files.items():
        if Path(path).name.startswith("sdkconfig.defaults"):
            for target in SDKCONFIG_TARGET.findall(text):
                needs.setdefault(target, set()).add(path)
            for arg, pattern in FEATURES.items():
                if pattern.search(text):
                    needs.setdefault(arg, set()).add(path)
        else:
            for target in JUSTFILE_TARGET.findall(text):
                needs.setdefault(target, set()).add(path)
    return needs


def missing(args: dict[str, str], needs: dict[str, set[str]]) -> list[str]:
    """One message per need the image arguments leave out."""
    targets = set(args["IDF_TARGETS"].split(","))
    problems = []
    for need, paths in sorted(needs.items()):
        where = ", ".join(sorted(paths))
        if need.startswith("WITH_"):
            if args[need] != "1":
                problems.append(f'{where} needs the image built with {need}: "1"')
        elif need not in targets:
            problems.append(f"{where} builds for {need}; add it to IDF_TARGETS")
    return problems


def tracked_project_files() -> dict[str, str]:
    listed = subprocess.run(
        [
            "git",
            "ls-files",
            "--",
            "packages/*sdkconfig.defaults*",
            "packages/*justfile",
        ],
        cwd=REPO,
        check=True,
        capture_output=True,
        text=True,
    ).stdout.split()
    return {path: (REPO / path).read_text(encoding="utf-8") for path in listed}


class RepoTests(unittest.TestCase):
    def test_the_image_keeps_what_every_project_needs(self):
        args = image_args(
            (REPO / "Dockerfile").read_text(encoding="utf-8"),
            (REPO / "docker-compose.yml").read_text(encoding="utf-8"),
        )
        problems = missing(args, project_needs(tracked_project_files()))
        self.assertEqual(problems, [], "set these in docker-compose.yml's esp-idf args")

    def test_the_scan_sees_the_projects(self):
        # Control: an empty file list or a broken pattern would pass the test
        # above vacuously. Both chips the repo builds today must be found.
        needs = project_needs(tracked_project_files())
        self.assertIn("esp32s3", needs)
        self.assertIn("esp32", needs)

    def test_compose_sets_every_image_argument(self):
        compose = (REPO / "docker-compose.yml").read_text(encoding="utf-8")
        for name in IMAGE_ARGS:
            with self.subTest(name=name):
                self.assertRegex(compose, rf"(?m)^\s+{name}:")


class LogicTests(unittest.TestCase):
    DOCKERFILE = "\n".join(f"ARG {name}=0" for name in IMAGE_ARGS[1:])
    DOCKERFILE += "\nARG IDF_TARGETS=esp32s3\n"

    def test_compose_overrides_the_dockerfile_default(self):
        args = image_args(self.DOCKERFILE, '      WITH_QEMU: "1"\n')
        self.assertEqual(args["WITH_QEMU"], "1")
        self.assertEqual(args["IDF_TARGETS"], "esp32s3")

    def test_a_missing_default_is_an_error(self):
        with self.assertRaises(ValueError):
            image_args("ARG IDF_TARGETS=esp32\n", "")

    def test_reports_a_target_and_a_feature_the_image_leaves_out(self):
        files = {
            "packages/a/sdkconfig.defaults": (
                'CONFIG_IDF_TARGET="esp32c3"\nCONFIG_ULP_COPROC_TYPE_RISCV=y\n'
            ),
            "packages/b/justfile": 'target := "esp32s3"\n',
        }
        problems = missing(image_args(self.DOCKERFILE, ""), project_needs(files))
        self.assertEqual(
            problems,
            [
                'packages/a/sdkconfig.defaults needs the image built with WITH_ULP_RISCV: "1"',
                "packages/a/sdkconfig.defaults builds for esp32c3; add it to IDF_TARGETS",
            ],
        )

    def test_an_enabled_feature_passes(self):
        files = {"packages/a/sdkconfig.defaults": "CONFIG_LIBC_PICOLIBC=y\n"}
        compose = '      WITH_PICOLIBC: "1"\n'
        self.assertEqual(
            missing(image_args(self.DOCKERFILE, compose), project_needs(files)), []
        )

    def test_a_disabled_feature_line_is_not_a_need(self):
        files = {"packages/a/sdkconfig.defaults": "# CONFIG_LIBC_PICOLIBC is not set\n"}
        self.assertEqual(project_needs(files), {})


if __name__ == "__main__":
    unittest.main()
