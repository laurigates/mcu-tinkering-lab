"""Where a project's carrier lives, and which projects have one.

A carrier project is a project directory with a git-tracked
`hardware/carrier/board.toml`; the KiCad project sits beside it in
`hardware/carrier/<[project] name>/`. A perfboard project has a git-tracked
`hardware/perfboard/perfboard.toml` (`kicad.perfboard`).

Every per-project CLI in tools/kicad takes project directories as arguments
and, given none, runs on every tracked carrier project. It prints how many it
found and **fails when that is zero** unless given `--allow-none`: a renamed or
not-yet-added board.toml must not turn every gate into a silent pass.
"""

from __future__ import annotations

import argparse
import re
import subprocess
import tomllib
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from .errors import KicadError

REPO_ROOT = Path(__file__).resolve().parents[2]
BOARD_TOML = "board.toml"
# The git-tracked file that makes a directory a project, relative to it.
CARRIER_MARKER = f"hardware/carrier/{BOARD_TOML}"

# board.toml's tables. Their contents are validated where they are
# read; this rejects a misspelt table name, which would otherwise be ignored.
BOARD_TABLES = frozenset(
    {
        "project",
        "schematic",
        "outline",
        "imu",
        "placement",
        "silk",
        "net_classes",
        "signal",
        "pour",
        "keepouts",
        "route_keepouts",
        "cutouts",
        "tracks",
        "vias",
        "fanout",
        "panel",
        "fab",
    }
)
PROJECT_KEYS = frozenset({"name", "paper", "stage", "side", "join"})
# How far a carrier has got. A "schematic" carrier has no board yet: the board
# gates (boardcheck, the stamp, the KiCad check's DRC) skip it and say so. The
# default, "board", is every other carrier, and a missing board fails it.
STAGE_SCHEMATIC, STAGE_BOARD = "schematic", "board"
STAGES = (STAGE_SCHEMATIC, STAGE_BOARD)
# A carrier whose [[cables]] joins two PCBs ordered separately: "main" holds
# every part but the heads, "head" the MCU copies, the head connectors and the
# cable's head_parts (kicad.netlist). With no side, one PCB holds both.
SIDE_MAIN, SIDE_HEAD = "main", "head"
SIDES = (SIDE_MAIN, SIDE_HEAD)
_NAME = re.compile(r"[A-Za-z0-9][A-Za-z0-9_.-]*")


@dataclass(frozen=True)
class BoardConfig:
    """A project's hardware/carrier/board.toml.

    `name` is the KiCad project directory and file stem; `data` is the whole
    file, for the modules that read its other tables; `stage` is one of STAGES.
    `side` is one of SIDES, or "" for a carrier on one PCB; `join` is the
    directory whose hardware.toml the netlist reads, relative to the project
    (`[project] join`), or None for the project's own.
    """

    path: Path
    name: str
    paper: str
    data: dict[str, Any]
    stage: str = STAGE_BOARD
    side: str = ""
    join: str | None = None

    @property
    def has_board(self) -> bool:
        return self.stage == STAGE_BOARD


def carrier_dir(project: Path) -> Path:
    return project / "hardware" / "carrier"


def load_board_config(project: Path) -> BoardConfig:
    path = carrier_dir(project) / BOARD_TOML
    try:
        data = tomllib.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        raise KicadError(f"{path}: no board.toml") from None
    except tomllib.TOMLDecodeError as e:
        raise KicadError(f"{path}: {e}") from None
    unknown = sorted(set(data) - BOARD_TABLES)
    if unknown:
        raise KicadError(
            f"{path}: unknown table(s) {unknown}; allowed: {sorted(BOARD_TABLES)}"
        )
    proj = data.get("project")
    if not isinstance(proj, dict):
        raise KicadError(f"{path}: [project] is required")
    unknown = sorted(set(proj) - PROJECT_KEYS)
    if unknown:
        raise KicadError(
            f"{path}: [project]: unknown key(s) {unknown}; allowed: {sorted(PROJECT_KEYS)}"
        )
    name = proj.get("name")
    if not isinstance(name, str) or not _NAME.fullmatch(name):
        raise KicadError(f"{path}: [project] name must be a file stem, got {name!r}")
    paper = proj.get("paper", "A3")
    if not isinstance(paper, str) or not paper:
        raise KicadError(f"{path}: [project] paper must be a string, got {paper!r}")
    stage = proj.get("stage", STAGE_BOARD)
    if stage not in STAGES:
        raise KicadError(
            f"{path}: [project] stage must be one of {list(STAGES)}, got {stage!r}"
        )
    side = proj.get("side", "")
    if side != "" and side not in SIDES:
        raise KicadError(
            f"{path}: [project] side must be one of {list(SIDES)}, got {side!r}"
        )
    join = proj.get("join")
    if join is not None and (not isinstance(join, str) or not join):
        raise KicadError(
            f"{path}: [project] join must be a directory relative to the project, "
            f"got {join!r}"
        )
    return BoardConfig(
        path=path,
        name=name,
        paper=paper,
        data=data,
        stage=stage,
        side=side,
        join=join,
    )


def skip_line(project: Path, repo_root: Path = REPO_ROOT) -> str:
    """What a board gate prints for a carrier with no board yet."""
    return (
        f'SKIP: {_display(project, repo_root)}: stage = "{STAGE_SCHEMATIC}", '
        "no board yet"
    )


def kicad_project_dir(project: Path) -> Path:
    return carrier_dir(project) / load_board_config(project).name


# A root-justfile module declaration: `mod name`, `mod? name 'path'`.
_JUSTFILES = frozenset({"justfile", ".justfile", "Justfile", ".Justfile"})
_MOD = re.compile(r"""mod\??\s+([A-Za-z_][A-Za-z0-9_-]*)(?:\s+(['"])(.+?)\2)?\s*""")


def just_module(project: Path, repo_root: Path = REPO_ROOT) -> str:
    """The root justfile's module name for `project`, for `just <module>::` hints.

    Read from the `mod` lines, never the directory name:
    packages/robotics/robocar/integrated is `mod robocar-integrated`. A `mod`
    path may name the module's justfile rather than its directory; with no
    path, the module is the directory `name`.
    """
    justfile = repo_root / "justfile"
    try:
        lines = justfile.read_text(encoding="utf-8").splitlines()
    except FileNotFoundError:
        raise KicadError(
            f"{justfile}: no root justfile to name the just module"
        ) from None
    want = project.resolve()
    for line in lines:
        m = _MOD.fullmatch(line.strip())
        if not m:
            continue
        name, _, rel = m.groups()
        target = repo_root / (rel or name)
        if target.name in _JUSTFILES or target.suffix == ".just":
            target = target.parent
        if target.resolve() == want:
            return name
    raise KicadError(
        f"{justfile}: no `mod` line for {_display(project, repo_root)}; "
        f"add `mod <name> '{_display(project, repo_root)}'`"
    )


def tracked_projects(
    repo_root: Path = REPO_ROOT, marker: str = CARRIER_MARKER
) -> list[Path]:
    """Projects with a git-tracked `marker` (default hardware/carrier/board.toml), sorted.

    Tracked only (`--cached`): a marker file that is not added yet is not a
    project, and a CLI run on no projects fails rather than passes.
    """
    depth = len(Path(marker).parts)
    listed = subprocess.run(
        [
            "git",
            "ls-files",
            "-z",
            "--cached",
            "--",
            f":(glob)packages/**/{marker}",
        ],
        cwd=repo_root,
        capture_output=True,
        text=True,
    )
    if listed.returncode != 0:
        raise KicadError(
            f"{repo_root}: cannot list carrier projects; not inside a git work tree? "
            f"({listed.stderr.strip()})"
        )
    found = set()
    for rel in listed.stdout.split("\0"):
        if not rel:
            continue
        path = repo_root / rel
        # --cached lists a tracked file that was deleted from the working tree.
        if path.is_file():
            found.add(path.parents[depth - 1])
    return sorted(found)


def add_project_args(parser: argparse.ArgumentParser) -> None:
    """The project arguments every per-project CLI takes."""
    parser.add_argument(
        "projects",
        nargs="*",
        type=Path,
        help="project directories (default: every git-tracked carrier project)",
    )
    parser.add_argument(
        "--allow-none",
        action="store_true",
        help="exit 0 instead of 1 when there is no project to process",
    )


def select_projects(
    projects: list[Path],
    allow_none: bool,
    repo_root: Path = REPO_ROOT,
    marker: str = CARRIER_MARKER,
) -> list[Path]:
    """The projects to process; prints `N project(s): ...`.

    With no `projects`, every project with a git-tracked `marker`. Raises
    KicadError when there are none and `allow_none` is false.
    """
    chosen = list(projects) or tracked_projects(repo_root, marker)
    shown = " ".join(_display(p, repo_root) for p in chosen)
    print(f"{len(chosen)} project(s): {shown}".rstrip())
    if not chosen and not allow_none:
        raise KicadError(
            f"0 project(s): no git-tracked packages/**/{marker} "
            f"under {repo_root}; pass a project directory, or --allow-none"
        )
    return chosen


def _display(path: Path, repo_root: Path) -> str:
    try:
        return path.resolve().relative_to(repo_root.resolve()).as_posix()
    except ValueError:
        return str(path)
