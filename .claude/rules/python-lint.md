---
reviewed: 2026-10-31
wrong-claims: []
---

# Lint Python Through pre-commit, Not Bare `ruff`

The repo's ruff is the one pre-commit pins (`ruff-pre-commit` rev in
`.pre-commit-config.yaml`, with `ruff.toml`). A `ruff` on PATH can be another
version with other defaults: on the pan-tilt PR, ruff 0.16.9 passed files that
pre-commit's then-pinned v0.15.6 failed on E402 and E731, and its
`--unsafe-fixes` removed `# noqa: E402` comments the pinned version needs. CI
then failed on the formatting of a file that had passed locally. Until #761,
`ruff.toml`'s `select` sat inside `[lint.per-file-ignores]`, so every version
ran its own default rule set; `tools/test_ruff_config.py` now holds the keys
in `[lint]`. The Claude Code post-edit hook (`.claude/hooks/post-edit-lint.sh`)
uses the PATH ruff too, but applies its fixes only when `ruff --version`
matches the pinned rev; otherwise it formats and skips the fixes (#1130).

```sh
pre-commit run --files <changed files>   # what CI runs; repeat until clean
```

- **Run it twice.** The first pass fixes and fails (`--exit-non-zero-on-fix`),
  the second must pass. Stage the hook's changes in between.
- **Pass the file list so it splits, then check that hooks ran.** zsh does not
  word-split an unquoted variable, so `pre-commit run --files $FILES` hands
  pre-commit one argument holding every path. No hook matches it, every hook
  reports Skipped, and the run exits 0. On 2026-10-31 that passed twice
  before a correct run failed the `hardware-join` hook. Use
  `git diff --name-only -z --diff-filter=d HEAD | xargs -0 pre-commit run --files`
  (`--diff-filter=d` drops deleted paths, and `HEAD` includes staged changes;
  untracked files still need `git add`), and read the output: a run where every
  hook says Skipped checked nothing.
- **Run it from the repo root.** `git diff --name-only` prints root-relative
  paths, but pre-commit resolves them against the current directory. From a
  package such as `packages/robotics/robocar` every hook reports
  `(no files to check) Skipped` and the run exits 0 (2026-11-07). The pathspec
  in `git diff -- <path>` is the reverse trap: it is relative to the current
  directory, so a root-relative path there matches nothing and prints nothing.
- **A script that edits `sys.path` before importing** needs `# noqa: E402` on
  the imports after it only when another statement comes first. ruff does not
  count a bare `sys.path.insert(...)`, `.append(...)` or `.extend(...)` call,
  or an `if` block, as ending the imports, so an import after those needs no
  noqa, and `RUF100` (selected through `RUF`) reports one there as unused. An
  assignment does end them: `ROOT = Path(...)` before the insert, or a slice
  assignment such as `sys.path[:0] = [...]`, so the imports after it need the
  noqa (`docs/schematics/metrics.py`, `packages/bench/phone-microscope/design.py`).
  Lint with the pinned ruff before adding or removing one: another version's
  fixer can strip a noqa the pinned version needs.
- **Agent-written Python** (workflow designers, generated tools) gets the same
  pass before it is committed. Five design scripts failed on these two rules.
