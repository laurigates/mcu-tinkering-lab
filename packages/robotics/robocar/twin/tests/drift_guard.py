#!/usr/bin/env python3
"""Drift guard for the firmware sources the behaviour twin compiles (issue #981).

Three rules, all read from the CMake files rather than a list kept here:

1. No ESP-IDF or FreeRTOS include in a main/ file the twin compiles. The files
   checked are every main/ source in twin/CMakeLists.txt's add_executable(
   robocar-twin ...) and, transitively, every main/ or twin/src/ header those
   sources (and the twin's own sources) include with quotes. A header is
   compiled into the twin as surely as a .c is, so a freertos/ include added
   to goal_state.h breaks the twin the same way as one in goal_state.c.
   Includes are resolved the way the twin's compiler resolves them: against
   the including file's directory (quoted only), then the twin's
   target_include_directories in order. One is allowed when it

   - resolves to a file in those directories (a test/include shim such as
     esp_err.h, esp_log.h or driver/gpio.h; a twin/src/shims one such as
     sdkconfig.h; main/; twin/src) and is not a FreeRTOS header, or
   - is a C library or POSIX header, or cJSON.

   FreeRTOS headers (freertos/*, FreeRTOS.h) fail even though test/include
   shims some of them for the task-bearing host tests: the twin runs on a
   virtual clock, and a task, queue, semaphore or tick count in its decision
   path is exactly the drift this guards against. Anything else that resolves
   nowhere (esp_http_client.h, an esp_* or driver/ header without a shim)
   exists only in ESP-IDF and fails.

   Only the branches the twin's compiler takes are read: a small evaluator
   handles #if/#ifdef/#ifndef/#elif/#else/#endif with the macros of the twin's
   add_compile_definitions() (REACTIVE_CONTROLLER_HOST_TEST and the rest) and
   the file's own earlier #define/#undef. That is how reactive_controller.c's
   device branch, which includes FreeRTOS, is skipped. Macros are not carried
   from one file into another; an #if expression the evaluator cannot read
   counts every branch, so it can only fail closed.

2. Every main/*_core.c is built by the twin or by a suite in
   test/CMakeLists.txt (a `${MAIN_SRC_DIR}/<name>_core.c` source). A core
   nothing compiles on the host is a core nothing tests.

3. Every CONFIG_ symbol those main/ files read, in the branches the twin's
   compiler takes, is defined in the twin's sdkconfig.h shim. In C an undefined
   one stops the build, but in an #if or #ifdef it reads as "off" and the twin
   would run a configuration the robot does not.

Run from anywhere: python3 drift_guard.py [--robocar-dir DIR]. Exit 1 on any
violation, each printed on its own line.
"""

from __future__ import annotations

import argparse
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path

ROBOCAR_DIR = Path(__file__).resolve().parents[2]

# The C library and the POSIX headers the host build may reach for. An include
# that resolves nowhere in the twin's own directories must be one of these.
SYSTEM_HEADERS = frozenset(
    [
        "assert.h",
        "complex.h",
        "ctype.h",
        "errno.h",
        "fenv.h",
        "float.h",
        "inttypes.h",
        "iso646.h",
        "limits.h",
        "locale.h",
        "math.h",
        "setjmp.h",
        "signal.h",
        "stdalign.h",
        "stdarg.h",
        "stdatomic.h",
        "stdbool.h",
        "stddef.h",
        "stdint.h",
        "stdio.h",
        "stdlib.h",
        "stdnoreturn.h",
        "string.h",
        "tgmath.h",
        "threads.h",
        "time.h",
        "uchar.h",
        "wchar.h",
        "wctype.h",
        "dirent.h",
        "fcntl.h",
        "poll.h",
        "pthread.h",
        "sched.h",
        "semaphore.h",
        "strings.h",
        "termios.h",
        "unistd.h",
        "sys/types.h",
        "sys/stat.h",
        "sys/time.h",
        "sys/select.h",
        "sys/socket.h",
        "sys/wait.h",
        "sys/param.h",
        "arpa/inet.h",
        "netinet/in.h",
        "netdb.h",
        "cJSON.h",
        "cjson/cJSON.h",
    ]
)

# Headers that fail even where a host shim provides them.
FORBIDDEN = re.compile(r"^(freertos/|FreeRTOS\.h$)")

_INCLUDE = re.compile(r'^\s*#\s*include\s*([<"])([^>"]+)[>"]')
_DIRECTIVE = re.compile(r"^\s*#\s*(\w+)\s*(.*)$")
_MAIN_SRC = re.compile(r"\$\{MAIN_SRC_DIR\}/([\w.\-/]+\.c)\b")


@dataclass
class Violation:
    path: Path
    line: int
    message: str

    def render(self, root: Path) -> str:
        try:
            shown = self.path.relative_to(root)
        except ValueError:
            shown = self.path
        where = f"{shown}:{self.line}" if self.line else str(shown)
        return f"{where}: {self.message}"


# --------------------------------------------------------------------------
# CMake reading
# --------------------------------------------------------------------------


def _strip_cmake_comments(text: str) -> str:
    out = []
    for line in text.splitlines():
        in_quote = False
        cut = len(line)
        for i, ch in enumerate(line):
            if ch == '"':
                in_quote = not in_quote
            elif ch == "#" and not in_quote:
                cut = i
                break
        out.append(line[:cut])
    return "\n".join(out)


def _command_args(
    text: str, command: str, first_arg: str | None = None
) -> list[list[str]]:
    """The argument lists of every `command(...)` call (no nested parens)."""
    calls = []
    for m in re.finditer(rf"\b{command}\s*\(([^)]*)\)", text, re.IGNORECASE):
        args = re.findall(r'"[^"]*"|[^\s"]+', m.group(1))
        args = [a[1:-1] if a.startswith('"') else a for a in args]
        if first_arg is None or (args and args[0] == first_arg):
            calls.append(args)
    return calls


@dataclass
class CMakeFile:
    path: Path
    text: str
    variables: dict[str, str] = field(default_factory=dict)

    @classmethod
    def read(cls, path: Path) -> CMakeFile:
        text = _strip_cmake_comments(path.read_text())
        cm = cls(path, text, {"CMAKE_CURRENT_SOURCE_DIR": str(path.parent)})
        for args in _command_args(text, "set"):
            if len(args) == 2:
                cm.variables[args[0]] = cm.expand(args[1])
        return cm

    def expand(self, value: str) -> str:
        return re.sub(
            r"\$\{(\w+)\}", lambda m: self.variables.get(m.group(1), m.group(0)), value
        )

    def compile_definitions(self) -> dict[str, str]:
        defs: dict[str, str] = {}
        for args in _command_args(self.text, "add_compile_definitions"):
            for a in args:
                name, _, value = a.partition("=")
                defs[name] = value or "1"
        return defs

    def main_sources(self) -> set[str]:
        """Every `${MAIN_SRC_DIR}/<file>.c` this file names, as main/-relative paths."""
        return set(_MAIN_SRC.findall(self.text))


def twin_build(twin_cmake: CMakeFile) -> tuple[list[Path], list[Path], dict[str, str]]:
    """The twin's sources, include directories (in order) and definitions."""
    sources: list[Path] = []
    for args in _command_args(twin_cmake.text, "add_executable", "robocar-twin"):
        for a in args[1:]:
            p = Path(twin_cmake.expand(a))
            if not p.is_absolute():
                p = twin_cmake.path.parent / p
            if p.suffix == ".c":
                sources.append(p)
    if not sources:
        raise SystemExit(
            f"{twin_cmake.path}: no add_executable(robocar-twin ...) sources found"
        )
    include_dirs: list[Path] = []
    for args in _command_args(
        twin_cmake.text, "target_include_directories", "robocar-twin"
    ):
        for a in args[1:]:
            if a in ("PRIVATE", "PUBLIC", "INTERFACE", "BEFORE", "AFTER", "SYSTEM"):
                continue
            expanded = twin_cmake.expand(a)
            if "${" in expanded:  # ${CJSON_INCLUDE_DIRS}: a system location
                continue
            include_dirs.append(Path(expanded))
    return sources, include_dirs, twin_cmake.compile_definitions()


# --------------------------------------------------------------------------
# A small preprocessor: which #include lines the compiler reads
# --------------------------------------------------------------------------


def _eval_condition(expr: str, macros: dict[str, str]) -> bool | None:
    """Evaluate an #if expression; None when it cannot be read."""
    expr = re.sub(r"/\*.*?\*/", " ", expr)
    expr = expr.split("//", 1)[0]
    expr = re.sub(
        r"\bdefined\s*\(\s*(\w+)\s*\)|\bdefined\s+(\w+)",
        lambda m: "1" if (m.group(1) or m.group(2)) in macros else "0",
        expr,
    )
    tokens = re.findall(r"\d+[uUlL]*|\w+|&&|\|\||==|!=|<=|>=|[!()<>]", expr)
    if "".join(tokens) != re.sub(r"\s+", "", expr):
        return None  # an operator or literal this evaluator does not read
    py = []
    for t in tokens:
        if t == "&&":
            py.append(" and ")
        elif t == "||":
            py.append(" or ")
        elif t == "!":
            py.append(" not ")
        elif re.fullmatch(r"\d+[uUlL]*", t):
            py.append(t.rstrip("uUlL"))
        elif re.fullmatch(r"\w+", t):
            value = macros.get(t, "0").strip() or "1"
            if not re.fullmatch(r"\d+", value):
                return None
            py.append(value)
        else:
            py.append(t)
    try:
        # Every token was checked above: digits, parens, comparisons and
        # and/or/not only, so this evaluates arithmetic and nothing else.
        return bool(eval("".join(py), {"__builtins__": {}}, {}))
    except Exception:
        return None


_CONFIG_SYMBOL = re.compile(r"\bCONFIG_\w+")


def _strip_c_comments(text: str) -> str:
    """Blank out comments, keeping the line numbers."""
    text = re.sub(
        r"/\*.*?\*/", lambda m: "\n" * m.group(0).count("\n"), text, flags=re.DOTALL
    )
    return re.sub(r"//[^\n]*", "", text)


@dataclass
class ActiveCode:
    """What the compiler reads of one file: its includes and CONFIG_ symbols."""

    includes: list[tuple[int, str, str]] = field(default_factory=list)
    """(line, delimiter, name) for each #include."""
    config_symbols: list[tuple[int, str]] = field(default_factory=list)
    """(line, name) for each CONFIG_ symbol, conditions included."""


def active_code(path: Path, definitions: dict[str, str]) -> ActiveCode:
    """The includes and CONFIG_ symbols in the branches the compiler takes."""
    macros = dict(definitions)
    # Each frame: (this branch active, some branch of the group already taken,
    # parent active). An unreadable condition makes its branch active and leaves
    # "taken" false, so every later branch is read too.
    stack: list[tuple[bool, bool, bool]] = []
    active = True
    code = ActiveCode()
    lines = _strip_c_comments(path.read_text(errors="replace")).splitlines()
    for lineno, line in enumerate(lines, 1):
        m = _DIRECTIVE.match(line)
        # An #elif belongs to the group's parent, not to the branch before it.
        reads = stack[-1][2] if m and m.group(1) == "elif" and stack else active
        if reads:
            code.config_symbols += [(lineno, s) for s in _CONFIG_SYMBOL.findall(line)]
        if not m:
            continue
        directive, rest = m.group(1), m.group(2)
        if directive in ("if", "ifdef", "ifndef"):
            if directive == "ifdef":
                cond = rest.split()[0] in macros if rest.split() else None
            elif directive == "ifndef":
                cond = rest.split()[0] not in macros if rest.split() else None
            else:
                cond = _eval_condition(rest, macros)
            branch = cond is not False
            stack.append((active and branch, cond is True, active))
            active = active and branch
        elif directive == "elif" and stack:
            _, taken, parent = stack.pop()
            cond = None if taken else _eval_condition(rest, macros)
            branch = not taken and cond is not False
            stack.append((parent and branch, taken or cond is True, parent))
            active = parent and branch
        elif directive == "else" and stack:
            _, taken, parent = stack.pop()
            stack.append((parent and not taken, True, parent))
            active = parent and not taken
        elif directive == "endif" and stack:
            _, _, parent = stack.pop()
            active = parent
        elif not active:
            continue
        elif directive == "define":
            parts = rest.split(None, 1)
            if parts:
                name = re.match(r"\w+", parts[0])
                if name:
                    macros[name.group(0)] = parts[1].strip() if len(parts) > 1 else ""
        elif directive == "undef":
            if rest.split():
                macros.pop(rest.split()[0], None)
        elif directive == "include":
            inc = _INCLUDE.match(line)
            if inc:
                code.includes.append((lineno, inc.group(1), inc.group(2)))
    return code


# --------------------------------------------------------------------------
# The rules
# --------------------------------------------------------------------------


def _resolve(
    name: str, delim: str, including: Path, include_dirs: list[Path]
) -> Path | None:
    dirs = ([including.parent] if delim == '"' else []) + include_dirs
    for d in dirs:
        candidate = d / name
        if candidate.is_file():
            return candidate.resolve()
    return None


def check_twin_includes(robocar_dir: Path) -> list[Violation]:
    twin_cmake = CMakeFile.read(robocar_dir / "twin" / "CMakeLists.txt")
    sources, include_dirs, definitions = twin_build(twin_cmake)
    main_dir = (robocar_dir / "main").resolve()
    followed_dirs = (main_dir, (robocar_dir / "twin" / "src").resolve())

    # sdkconfig.h as the twin resolves it; none, and every symbol is undefined.
    shim = _resolve("sdkconfig.h", "<", twin_cmake.path, include_dirs)
    config = set(definitions)
    if shim is not None:
        config |= set(re.findall(r"^#define (CONFIG_\w+)", shim.read_text(), re.M))

    violations: list[Violation] = []
    seen: set[Path] = set()
    queue = [p.resolve() for p in sources]
    while queue:
        path = queue.pop()
        if path in seen:
            continue
        seen.add(path)
        if not path.is_file():
            violations.append(
                Violation(path, 0, "listed in twin/CMakeLists.txt but missing")
            )
            continue
        checked = path.is_relative_to(main_dir)
        code = active_code(path, definitions)
        for lineno, symbol in code.config_symbols if checked else []:
            if symbol not in config:
                violations.append(
                    Violation(
                        path,
                        lineno,
                        f"reads {symbol}, which the twin's sdkconfig.h does not define; "
                        "add it to twin/src/shims/sdkconfig.h with its Kconfig default",
                    )
                )
        for lineno, delim, name in code.includes:
            resolved = _resolve(name, delim, path, include_dirs)
            if resolved is not None and any(
                resolved.is_relative_to(d) for d in followed_dirs
            ):
                queue.append(resolved)
            if not checked:
                continue
            if FORBIDDEN.match(name):
                violations.append(
                    Violation(
                        path,
                        lineno,
                        f"includes <{name}>: FreeRTOS headers stay out of the "
                        "sources the twin compiles (ADR-030); move the code behind a "
                        "*_core seam or a host-test #ifdef",
                    )
                )
            elif resolved is None and name not in SYSTEM_HEADERS:
                violations.append(
                    Violation(
                        path,
                        lineno,
                        f"includes <{name}>, which resolves only in ESP-IDF (no shim in "
                        "test/include or twin/src/shims, not in main/, not a C library "
                        "header); the twin cannot compile it",
                    )
                )
    return violations


def check_orphan_cores(robocar_dir: Path) -> list[Violation]:
    built = CMakeFile.read(robocar_dir / "twin" / "CMakeLists.txt").main_sources()
    built |= CMakeFile.read(robocar_dir / "test" / "CMakeLists.txt").main_sources()
    violations = []
    for core in sorted((robocar_dir / "main").glob("*_core.c")):
        if core.name not in built:
            violations.append(
                Violation(
                    core,
                    0,
                    "built by neither twin/CMakeLists.txt nor test/CMakeLists.txt; a *_core.c "
                    "exists to be compiled on the host, so add its suite",
                )
            )
    return violations


def check(robocar_dir: Path = ROBOCAR_DIR) -> list[Violation]:
    return check_twin_includes(robocar_dir) + check_orphan_cores(robocar_dir)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n", 1)[0])
    parser.add_argument("--robocar-dir", type=Path, default=ROBOCAR_DIR)
    args = parser.parse_args(argv)
    root = args.robocar_dir.resolve()
    violations = check(root)
    for v in violations:
        print(v.render(root))
    if violations:
        print(f"drift guard: {len(violations)} violation(s)", file=sys.stderr)
        return 1
    print(
        "drift guard: the twin's firmware sources are host-clean and every *_core.c is built"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
