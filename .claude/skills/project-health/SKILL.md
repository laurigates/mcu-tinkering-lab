---
name: project-health
description: Audit project completeness against the monorepo standard checklist (docs, config, registration)
argument-hint: "[project-path|all]"
user-invocable: true
allowed-tools: Read, Grep, Glob, Bash(just:*), Bash(ls:*)
---

## Task

Audit project(s) for completeness against the monorepo standard checklist.

- If `$ARGUMENTS` is a project path → audit that single project
- If `$ARGUMENTS` is `all` or empty → audit every project `just list-projects` prints (the `mod` lines in the root justfile); some are nested inside another project, e.g. `packages/robotics/robocar/bringup`

## Checklist

For each project, check these items. Report pass/warn/fail for each.

### 1. README.md
- **Pass**: File exists and is >10 lines
- **Warn**: File exists but is very short (<10 lines)
- **Fail**: Missing

### 2. CLAUDE.md
- **Pass**: File exists and is >20 lines
- **Warn**: File exists but is very short
- **Fail**: Missing

### 3. WIRING.md (hardware projects only)
- **Pass**: File exists
- **Skip**: Project has no GPIO usage (simulation, docs hub)
- **Fail**: Project uses hardware but has no WIRING.md

To determine if a project uses hardware: check for `gpio_config`, `#define.*GPIO`, `ledc_`, `i2c_`, `spi_`, `uart_` in source files.

### 4. justfile
- **Pass**: File exists and imports `tools/esp32-idf.just` (which imports
  `tools/esp32.just` itself)
- **Warn**: File exists but imports `tools/esp32.just` alone, so it misses the
  shared build and flash recipes (xbox-switch-bridge is the one such project
  today), or imports no shared config
- **Fail**: Missing (for ESP-IDF projects)
- **Skip**: ESPHome (`tools/esphome.just`), Pico SDK (`tools/pico.just`) and
  other non-ESP-IDF projects

### 5. Root justfile registration
- **Pass**: Project appears as `mod` in root `justfile`
- **Fail**: Not registered

Check by grepping root `justfile` for the project directory name.

### 6. sdkconfig.defaults (ESP-IDF only)
- **Pass**: File exists
- **Fail**: Missing for ESP-IDF project

### 7. version.txt
- **Pass**: File exists
- **Fail**: Missing, and the project has a package in `release-please-config.json`
  (every package there is `release-type: simple`, which keeps its version in
  `version.txt`)
- **Skip**: The project has no release-please package; some unreleased
  firmware projects carry a `version.txt` anyway

### 8. .gitignore coverage
- **Pass**: Project has own `.gitignore` OR root `.gitignore` covers common patterns (build/, sdkconfig)
- **Warn**: No coverage found

### 9. Credentials handling (WiFi/API projects only)
- **Pass**: `credentials.h.example` or `secrets.yaml.example` exists
- **Skip**: Project doesn't use WiFi or API credentials
- **Fail**: Source references credentials but no example file exists

Check by grepping for `#include "credentials.h"`, `#include "secrets.h"`, `wifi_config` in source.

### 10. mDNS configuration (WiFi STA projects only)
- **Pass**: both of these, per `.claude/rules/mdns-hostname.md` steps 2 and 3:
  - `espressif/mdns` under `dependencies:` in `main/idf_component.yml` (mDNS is a managed component in ESP-IDF 5.x; there is no `CONFIG_MDNS_ENABLED` Kconfig symbol, so do not look for one in sdkconfig.defaults)
  - `mdns` in the `REQUIRES` (or `PRIV_REQUIRES`) of `main/CMakeLists.txt`, when that file lists its requirements explicitly; a component that lists none gets every component implicitly
- **Skip**: Project doesn't use WiFi STA mode
- **Fail**: WiFi STA project without mDNS

Check by grepping for `esp_wifi_set_mode.*WIFI_MODE_STA` or `wifi_init_sta` in source.

### Projects that build no firmware

Checks 4, 5 and 7 are written for firmware. What the repo does today for the
projects that build none:

| Project | Kind | justfile | `mod` line | version.txt |
|---------|------|----------|------------|-------------|
| `packages/bench/phone-microscope` | CAD only: `design.py` (build123d), built and gated by `just mechanism::build <dir>` and `just mechanism::check <dir>` | none | none | none |
| `packages/robotics/robocar/twin` | Host only: the planner C on a virtual clock | own recipes, no shared import | `robocar-twin` | none |
| `packages/robotics/robocar/concierge` | Host only: a Python service | own recipes, no shared import | `robocar-concierge` | none |
| `packages/robotics/robocar/integrated` | Hardware only: a carrier PCB | imports `tools/kicad.just` | `robocar-integrated` | none |

Report check 4 as Skip for all four (none is an ESP-IDF project) and check 7
as Skip (none has a release-please package). phone-microscope has no recipes
of its own to register, so report its check 5 as Skip. `all` mode reads the
`mod` lines and never reaches a project without one: audit phone-microscope
by path.

## Output Format

### Single Project

```
## Project Health: <project-name>

| Check | Status | Notes |
|-------|--------|-------|
| README.md | PASS | 85 lines |
| CLAUDE.md | FAIL | Missing |
| ... | ... | ... |

Score: 8/10 checks passed

Suggested actions:
- Run `/project-claude-md <path>` to generate CLAUDE.md
- Run `/wiring-doc <path>` to generate WIRING.md
```

### All Projects

```
## Monorepo Health Summary

| Project | README | CLAUDE | WIRING | justfile | registered | sdkconfig | version | gitignore | creds | mDNS | Score |
|---------|--------|--------|--------|----------|------------|-----------|---------|-----------|-------|------|-------|
| robocar | PASS | FAIL | ... | ... | ... | ... | ... | ... | ... | ... | 7/10 |
| ... | ... | ... | ... | ... | ... | ... | ... | ... | ... | ... | ... |

Projects needing attention:
- <project>: missing CLAUDE.md, WIRING.md
```
