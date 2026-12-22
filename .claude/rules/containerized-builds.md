---
reviewed: 2026-11-08
paths:
  - '**/justfile'
  - 'tools/*.just'
  - 'docker-compose.yml'
  - '**/partitions.csv'
  - '.github/project-matrix.json'
  - '.github/workflows/build.yml'
  - '.github/workflows/_ci-build-*.yml'
  - '.github/workflows/test.yml'
  - 'tools/check-flash-recipes.py'
  - 'tools/check-component-extra-paths.py'
  - 'tools/scaffold/**'
  - 'tools/esp32s3-*.sh'
  - 'tools/lib/otadata-predicate.sh'
wrong-claims: []
---
# Containerized ESP-IDF Builds

## Architecture

All ESP-IDF projects build inside Docker containers. Locally that is the
`Dockerfile` image: a stripped copy of `espressif/idf:v5.5.6` that keeps only
the chips and features its build arguments ask for (`IDF_TARGETS`,
`WITH_ULP_RISCV`, `WITH_PICOLIBC`, `WITH_QEMU`, set in `docker-compose.yml`).
`tools/kconfig_symbols/test_dev_image.py` fails when a project's sdkconfig or
justfile needs a part they leave out, and names the argument to set. CI builds
in the unmodified `espressif/idf` image. No local ESP-IDF installation is
required.

### Changing the ESP-IDF version

The version is set in five places: the `Dockerfile`'s `FROM` line, the
`docker-compose.yml` image tag, and `IDF_VERSION` in `_ci-build-esp32.yml`,
`build-firmware.yml` and `refresh-idf-locks.yml`.
`tools/kconfig_symbols/test_kconfig_symbols.py` fails when any of the five
disagree. The second stage of the `Dockerfile` copies `/opt/esp` onto the
Ubuntu release the new `espressif/idf` is built on; its Python venv needs that
release's Python, so move the `FROM ubuntu:` line with it. Then regenerate what is pinned to the version, each behind its own
tripwire: `just kconfig-symbols::idf` (delete the old `idf-v*.txt`) and
`tools/lib/idf-partition-tables/regenerate.sh` after setting its `IDF_VERSION`.
Refresh the tracked locks with `just refresh-idf-locks`
(`esp-idf-dependency-locks.md`), and build every matrix project in the new
image. A green build does not prove a board boots
(`esp-idf-i2c-driver-generation-conflict.md`).

- **Build/clean/menuconfig/shell** run inside the container via `docker compose run`
- **Flash/monitor** run natively on the host (USB passthrough on macOS is unreliable)
- Container engine is configurable: `CONTAINER_CMD=podman` for rootless builds

## Shared Configuration

### `tools/esp32.just` — Base variables and port detection

All ESP-IDF project justfiles import either `tools/esp32.just` (directly) or `tools/esp32-idf.just` (which imports `esp32.just` internally). Provides:

| Symbol | Purpose |
|--------|---------|
| `container_cmd` | `docker` or `podman` via `CONTAINER_CMD` env var |
| `compose_file` | Absolute path to the shared `docker-compose.yml`, built from `tools/`'s own directory, so it is the same at any project depth |
| `_detected_serial` | Auto-detected USB-serial adapter (`/dev/cu.usbserial-*`) |
| `_detected_s3` | Auto-detected ESP32-S3 USB-Serial-JTAG by VID `0x303a` |
| `_detected_uart` | Auto-detected CP2102/FTDI UART adapter |
| `_monitor_baud` | Serial monitor baud rate (default 115200, override via `MONITOR_BAUD` env var) |
| `require-port` | Private recipe — fails if `port` is empty |
| `_serial-monitor` | Private recipe — pyserial monitor using `port` and `_monitor_baud` |
| `_serial-monitor-on mon_port mon_baud` | Private recipe — the same monitor on any port and baud, with no port check of its own; a second adapter composes it behind its own check, e.g. `uart-monitor: require-uart-port (_serial-monitor-on uart_port uart_baud)` |

### `tools/esp32-idf.just` — Shared build recipes

Standard ESP-IDF projects import `tools/esp32-idf.just` to get shared containerized recipes. This file imports `tools/esp32.just` internally, so only one import is needed.

| Symbol | Purpose |
|--------|---------|
| `_idf-build` | Private recipe — containerized `idf.py set-target + build` |
| `_idf-clean` | Private recipe — containerized `idf.py fullclean` |
| `_idf *args` | Private recipe — run any `idf.py` command in the container |
| `_idf-build-checked bin overlay=""` | Private — validated build: filters output to warnings/errors/size and fails fast if `build/{{bin}}.bin` is missing. Pass the app basename. An optional `overlay` (`"sdkconfig.debug-jtag"`) is layered on `sdkconfig.defaults` through `SDKCONFIG_DEFAULTS` for `idf.py set-target`. |
| `_esp32-flash bin` | Private — native ESP32 flash (bootloader @0x1000, flash-size detect). Pass the app basename. |
| `_s3-flash bin` | Private — native ESP32-S3 flash (bootloader @0x0, 4MB @80MHz). Pass the app basename. |
| `_s3-flash-on flash_port flash_baud bin` | Private — the `_s3-flash` write on any port and baud, with no port check of its own; a second adapter composes it behind its own check, e.g. `uart-flash: require-uart-port (_s3-flash-on uart_port baud bin_name)` |
| `_s3-argfile-flash` | Private — native ESP32-S3 flash of everything the build's `build/flash_args` lists (otadata included), at its offsets and flash size. For tables `_s3-flash` does not fit; the four ThinkPack OTA receivers use it (#1076). |
| `_s3-reset` / `_s3-monitor` | Private — ESP32-S3 USB-Serial-JTAG reset / CDC-reset monitor (wrap the `tools/esp32s3-*.sh` scripts). |
| `_idf-menuconfig` | Private — containerized `idf.py menuconfig` |
| `_idf-shell` | Private — interactive container shell |

The file defines no public recipe. A project writes the public ones it offers
(`build`, `clean`, `menuconfig`, `shell`, `flash`, `monitor`, `flash-monitor`)
in its own justfile, each composing a private recipe above (`build: _idf-build`,
`monitor: _s3-monitor`).

### `tools/esphome.just` — Shared ESPHome recipes

ESPHome projects import `tools/esphome.just` for the public recipes install, validate, compile, wireless, dashboard, clean and status. Each project writes its own `config`, `upload`, `logs` and `monitor`, usually composing the private helpers `_esphome-config`, `_esphome-upload` and `_esphome-logs` (`monitor: logs`); wireguard-ha's `config` is an inline script.

### `tools/kicad.just` — Shared KiCad carrier-PCB recipes

A project with a carrier PCB (`hardware/carrier/board.toml`) imports
`tools/kicad.just` and defines the public recipes over its private ones, as
`packages/robotics/balancebot/justfile` does. Not containerized: the KiCad-free
recipes need only `python3`, the rest the locally installed KiCad 10.0.6
(ADR-027). Each recipe takes the repo-relative project path and `cd`s to the
repo root. Variables carry a `_kicad_` prefix so they cannot collide with this
file's other imports.

| Symbol | Purpose |
|--------|---------|
| `_carrier-lib` | Private — regenerate the derived XIAO socket parts (`kicad.derive_xiao`); KiCad-free |
| `_carrier-schematic project` | Private — write the `.kicad_sch` and library tables from `hardware.toml`; KiCad-free |
| `_carrier-board project` | Private — place the board from scratch (KiCad's bundled Python) |
| `_carrier-route project` | Private — Freerouting, then the GND pour (needs java >= 25 and the 2.5.0 jar) |
| `_carrier-check project` | Private — ERC, DRC parity, netlist parity, board check, then the check stamp (`kicad-cli`) |
| `_carrier-board-checked project tries` | Private — place, route and check in a loop until every gate passes (default 5 tries) |
| `_carrier-review project` | Private — the routed board's layout metrics for a pre-fab review (`pcb/review.py`); reports, does not gate |
| `_carrier-fab project` | Private — Gerbers, drill, BOM and CPL (`kicad-cli`) |
| `_perfboard project` / `_perfboard-check project` | Private — the project's perfboard drawing and wire list from `hardware/perfboard/perfboard.toml` (`kicad.perfboard`); KiCad-free |
| `_kicad_python` | KiCad's bundled Python; override with `KICAD_PYTHON` |

### Usage Patterns

```just
# Standard ESP-IDF project (gets the private _idf-*, flash and monitor recipes to compose):
import '../../../tools/esp32-idf.just'
# A project nested inside another (packages/robotics/robocar/bringup) is one
# level deeper and imports '../../../../tools/esp32-idf.just'.

project_dir := "packages/<domain>/my-project"
port := env("PORT", _detected_serial)  # USB-serial adapter boards
# or
port := env("PORT", _detected_s3)      # ESP32-S3 native USB boards
target := "esp32"                       # or "esp32s3"

# Override build to add pre-build steps (e.g., credentials):
[group: "build"]
build: credentials _idf-build

# Use _idf helper for additional idf.py commands:
[group: "build"]
size: (_idf "size")

# Shared flash/build/monitor recipes — pass bin_name (the compiled app basename)
# as a recipe ARGUMENT, not a shared variable (see note below):
bin_name := "my-project"              # = the CMake project() name, no .bin
build: (_idf-build-checked bin_name)  # validated build
flash: (_esp32-flash bin_name)        # or (_s3-flash bin_name) for esp32s3
reset: _s3-reset                      # esp32s3 only
monitor: _s3-monitor                  # esp32s3 (esp32 uses _serial-monitor)

# Non-building projects (orchestration, port detection only):
import '../../../tools/esp32.just'

# ESPHome projects:
import '../../../tools/esphome.just'
device_name := "my-device"
```

**Why `bin_name` is a recipe parameter, not a shared variable.** `just` treats an
import that *defaults* a variable a module also assigns as a conflict (`variable
`bin_name` has multiple definitions`), and an imported recipe that references
`{{bin_name}}` forces *every* importing module to define it at load time (or it
errors `variable not defined`). Passing it as a recipe argument
(`flash: (_s3-flash bin_name)`) sidesteps both and keeps the `.bin` name explicit
at the call site. Flash baud reads `${BAUD:-460800}` at the bash level, so no baud
variable is needed.

**Verify flash/build recipe changes with `just --dry-run` — CI does not exercise
them.** CI builds firmware via `esp-idf-ci-action` (not the justfile) and flash
runs host-native, so no automated gate covers these recipes; a wrong flash offset
bricks or fails-to-boot the device. Before changing a shared flash/build recipe,
confirm each consumer still expands to its original command:
`PORT=/dev/ttyDUMMY just --dry-run <module>::flash` (the `--dry-run` flag must
precede the recipe).

**CI never PARSES a justfile either — verify after the edit, not before.** The
same gap has a second, wider mouth: nothing in CI runs `just` at all, so a
justfile that does not parse sails through a fully green matrix, and every
project importing the broken file loses *every* recipe at once — not just the
one that was edited.

> Observed 2026-08 (PR #476 → #478): a comment block was inserted directly above
> `_s3-flash bin:`, which placed it between that recipe's `[private]` attribute
> and the recipe. `just` answers `error: extraneous attribute` and refuses the
> whole file. Every ESP-IDF project lost `just build` and `just flash`
> simultaneously; the break was found on a bench trying to flash, not by CI. The
> recipes *had* been dry-run verified — before the comment was added and not
> after, which verifies the wrong artifact.

So the discipline is ordering, not just presence:

```
just --list <module>                              # does it still PARSE
PORT=/dev/ttyDUMMY just --dry-run <module>::flash  # does it still EXPAND right
```

Run both **as the last step**, on every consumer, after the final edit. A shared
file has no local blast radius: sweep the module list, not one project.
`tools/check-flash-recipes.py` (pre-commit, and therefore CI) now gates the
attribute-adjacency case mechanically along with the four flash-recipe
assumptions, and dry-runs every flash recipe to check the files it names and
the offset in front of each (see below). An offset that is not a literal number
in the dry-run (a shell variable inside a shebang recipe) is skipped without a
finding, so read your own dry-run once after the final edit as well. A target
missing from `bootloader_offset` in `tools/lib/otadata-predicate.sh` is not skipped: it fails as unverifiable. The build-guide drift guard has the same gap for the
opposite reason — it runs *only* in CI — and
`build-guide-drift-guard.md` § 2 carries the extract-and-run recipe plus the
negative control that a guard change needs.

**A shared flash recipe fits only if all four of its baked-in assumptions hold.**
`_esp32-flash`/`_s3-flash` each hardcode a chip, a flash size, an app offset and
the absence of `ota_data`. None of that is visible at the call site — a project
writes `flash: (_s3-flash bin_name)` and inherits all four silently.

| # | Assumption | Wrong when | Symptom |
|---|---|---|---|
| 1 | Bootloader at 0x1000 (`_esp32-flash`) / 0x0 (`_s3-flash`) | target and recipe disagree | Board does not boot — **loud** |
| 2 | `_s3-flash` writes `--flash-size 4MB` into the bootloader header (`_esp32-flash` uses `detect`) | `CONFIG_ESPTOOLPY_FLASHSIZE` > 4MB | Header understates the part; partitions past 4 MB unreachable — **silent** |
| 3 | Neither writes `ota_data_initial.bin` | the table has an `otadata` segment | Stale OTA state survives: a board that OTA'd to `ota_1` keeps booting `ota_1` while you flash `ota_0`. Flashes clean, runs the old image — **silent** |
| 4 | App at 0x10000 | the table puts the app elsewhere | App written to the wrong offset — **silent** |

Fail any one and, on an ESP32-S3, compose `flash: _s3-argfile-flash`, which
hands esptool the build's own `flash_args` and so follows any table; or keep the
flash recipe **inline** with explicit offsets, as
`packages/robotics/robocar/justfile` does.

**Do not judge this by eye.** The previous wording here asked whether the layout
looked "exotic" and listed offsets and argfiles as the tell — flash *size* was
never mentioned, so an ordinary app-at-0x10000 layout on an 8 MB part read as
standard and composed the recipe anyway (robocar-bringup, 2026-08, caught only
because someone happened to run `just --dry-run`). Three of the four fail
silently, so eyeballing is exactly the wrong instrument. Run the mechanical one:

```
python3 tools/check-flash-recipes.py
```

It reports every consumer with its target, declared flash size, partition source,
app offset and otadata status, and exits non-zero on a mismatch. It also runs as
a pre-commit hook, so this is enforced rather than remembered — and its first run
found a pre-existing instance in `robocar/main` (since removed), which had an `ota_0`/`ota_1`
table, no factory partition, and `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y`.

**Inline recipes are checked too, by what they expand to.** The four-assumption
audit reads only recipes that compose a shared one. For every flash recipe —
inline or shared — the same script runs `PORT=/dev/ttyDUMMY just --dry-run
<module>::<recipe>` and asserts three things that need no knowledge of how the
recipe is written:

- every `.bin` it names is one the build writes: `build/<CMake project()>.bin`,
  `build/bootloader/bootloader.bin`, `build/partition_table/partition-table.bin`
  or `build/ota_data_initial.bin`;
- a full flash (one that writes the partition table) also writes
  `ota_data_initial.bin` whenever the table has an otadata row, with the table
  found by `tools/lib/otadata-predicate.sh` — the parser the release path uses;
- each `<offset> build/<file>.bin` pair puts the file where the build expects it
  (issue #651): the bootloader at the target's ROM offset (0x1000 on
  esp32/esp32s2, 0x2000 on esp32p4/esp32c5, 0x0 on the other targets listed in
  `bootloader_offset`, from the project justfile's `target`), the partition table at `CONFIG_PARTITION_TABLE_OFFSET`
  (a Kconfig hex, default 0x8000), otadata at the table's otadata row, and the app at the
  partition `idf.py flash` uses — `factory` if there is one, else the lowest
  `ota_N`. Every one of those offsets comes from `tools/lib/otadata-predicate.sh`,
  the functions the manifest generator calls (issue #1090), read the way
  `gen_esp32part.py` reads them (`52K` is 0xd000). A part whose expected offset
  cannot be worked out (unknown target, an app or otadata row with a blank
  offset) is reported as unverifiable rather than passed. An otadata row with a
  blank offset is still a row: the predicate prints `auto` for it, a full flash
  still owes `ota_data_initial.bin`, and `generate-flasher-manifests.sh` stops
  the release rather than guess its offset (issue #689).

**The table is the one the build reads, not whatever CSV sits in the project**
(issue #684). ESP-IDF reads a project's CSV only under
`CONFIG_PARTITION_TABLE_CUSTOM=y` (`CONFIG_PARTITION_TABLE_CUSTOM_FILENAME`,
default `partitions.csv`); otherwise it builds a built-in preset
(`PARTITION_TABLE_SINGLE_APP` by default, `_coredump` variant under
`CONFIG_ESP_COREDUMP_ENABLE_TO_FLASH=y`) and ignores the CSV. The predicate
follows the same rules and reads a preset from
`tools/lib/idf-partition-tables/`, ESP-IDF's own `gen_esp32part.py` placement of
each built-in table behind a table at 0x8000. It fails closed on a table it
cannot name: a selected CSV that is missing, a preset with no table for its
options, or a preset behind a moved `CONFIG_PARTITION_TABLE_OFFSET`. The shared
recipe audit, the dry-run audit, the manifest generator and the release
assembly all read that one answer. After an ESP-IDF upgrade, set
`tools/lib/idf-partition-tables/IDF_VERSION` and run `regenerate.sh` there; a
tripwire in `tools/test_check_flash_recipes.py` fails until the tables match the
version in `Dockerfile` and the build workflows.

robocar-main and robocar-camera (both since removed) failed both for months (fixed in #598): the
recipes flashed `build/robocar-{main,camera}.bin`, which no build writes, and the
camera recipe skipped otadata on an `ota_0`/`ota_1` table with rollback enabled.
Its first run found `llm-telegram` skipping otadata too (issue #608). A recipe
handing esptool the build's own `@flash_args` passes by construction; recipes
that do not run esptool (ESPHome, picotool, pybricks) are out of scope. The check
needs `just` on PATH and fails without it, which is why `test.yml` installs it.
A wrong offset is the silent case: esptool writes the file wherever it is told,
over whatever partition sits there. `llm-telegram`'s otadata at 0xe000 (not the
usual 0xd000, because its nvs is 0x5000) was copied from `partitions.csv` by hand
in #648; moving it to 0xd000 now fails the check.

**A project that writes OTA images needs a table that can take one.** The same
script fails (`OTA_TABLE`) when a project's `main/` sources call
`thinkpack_ota_receiver_init` or `thinkpack_ota_flash_begin` and its resolved table
lacks an otadata row or two `ota_N` app slots: `esp_ota_get_next_update_partition()`
then returns NULL and every apply fails at runtime, with a green build and a
clean flash. The four ThinkPack receivers sat in that state until #1076; they
now share `packages/components/thinkpack-ota/partitions.csv`, selected by
`CONFIG_PARTITION_TABLE_CUSTOM_FILENAME`. The table lives in that component's
directory because each receiver's `extra_paths` already names it, so a table
change rebuilds all four in CI.

### Monitor Recipe

Every project writes its own `monitor` recipe. Projects on a USB-serial adapter
compose `monitor: _serial-monitor`; ESP32-S3 projects on native USB-Serial-JTAG
compose `monitor: _s3-monitor`, which wraps `tools/esp32s3-monitor.sh`.

### Building in a Claude Code cloud session

`just <project>::build` fails there before compiling anything: building the
repo's dev image runs `pip install` inside `docker build`, and pip does not
trust the session's HTTPS proxy CA (`CERTIFICATE_VERIFY_FAILED`). Run
`idf.py` in the stock image instead, with the proxy and its CA passed in. The
component manager git-fetches dependencies, so git needs the CA as well
(`GIT_SSL_CAINFO`):

```sh
docker run --rm --network host -e HTTPS_PROXY -e HTTP_PROXY -e NO_PROXY -e https_proxy -e http_proxy -e no_proxy -e SSL_CERT_FILE=/ccr-ca.crt -e REQUESTS_CA_BUNDLE=/ccr-ca.crt -e CURL_CA_BUNDLE=/ccr-ca.crt -e GIT_SSL_CAINFO=/ccr-ca.crt -v /root/.ccr/ca-bundle.crt:/ccr-ca.crt:ro -v "$PWD":/workspace -w /workspace/packages/<domain>/<project> espressif/idf:v5.5.6 bash -c 'git config --global --add safe.directory "*" && idf.py build'
```

Start `dockerd` by hand first (`docker info` fails without it); a worker
restart stops it again. A Docker Hub `429` on the pull is a rate limit that
clears within the hour. Observed 2026-11-08 building robocar-unified for
PR #999: the link step caught two sources missing from `main/CMakeLists.txt`
that the host suite, which lists its own sources, could not.

### Building from a worktree

`docker compose` names its project after the directory holding the compose
file, so a build from `.claude/worktrees/<name>/` creates a new
`<name>_default` network. Each worktree takes an address pool, and once
Docker's predefined pools run out the build fails before the container starts:
`all predefined address pools have been fully subnetted`. Reuse the main
checkout's network instead; the `/workspace` mount still resolves to the
worktree:

```sh
COMPOSE_PROJECT_NAME=mcu-tinkering-lab just <project>::build
```

Observed 2026-11-23 building balancebot for PR #1257: the plain build failed,
and the same build with the variable set compiled cleanly.

## Adding New ESP-IDF Projects

1. Create justfile with `import '../../../tools/esp32-idf.just'`
2. Set `project_dir`, `bin_name` (the compiled app basename), `port`, and `target`
3. Compose the shared build recipe: `build: (_idf-build-checked bin_name)`. For
   flash, check the four assumptions above before composing
   `flash: (_esp32-flash bin_name)` / `(_s3-flash bin_name)` — then confirm with
   `python3 tools/check-flash-recipes.py`, which the pre-commit hook runs anyway.
   If any assumption fails, compose `flash: _s3-argfile-flash` (ESP32-S3) or
   keep the recipe inline
4. Define `info` recipe (project-specific)
5. Override `build` for pre-build steps if needed (e.g., `build: credentials (_idf-build-checked bin_name)`)
6. Use `require-port` as dependency for flash recipes (the shared `_*-flash` recipes already do)
7. Register as a module in the root justfile: `mod name 'packages/<domain>/name'`
8. Add a CI entry to `.github/project-matrix.json` (`system`, `project`, `path`, `target`,
   plus `fetch_bluepad32: true` if it vendors bluepad32) — the single `build.yml` matrix
   discovers it; no per-project `build-<project>.yml` is needed. If `EXTRA_COMPONENT_DIRS`
   reaches outside the project (e.g. `../../components`, which builds every
   `packages/components/*`), list each of those component dirs in `extra_paths`, or a
   change to one alone rebuilds nothing. `tools/check-component-extra-paths.py` (pre-commit)
   derives the set from the CMakeLists and fails on a miss (issue #670). The same check
   fails on a `packages/` project the root justfile registers with no matrix entry; a
   project that cannot build in CI needs a `NOT_IN_MATRIX` exclusion with its reason in
   that script instead (issues #697, #709). A project whose directory holds other
   projects (robocar holds `bringup/`, `integrated/`, `simulation/` and `twin/`) lists
   them in `exclude_paths`, relative to `packages/`: `build.yml` drops a changed file
   under one of them from that project's triggers, and the same check fails on an entry
   that is not a directory inside the project's `path`, on a nested project the list
   leaves out, and when the project's release-please `exclude-paths` name other
   directories

## Do Not

- Add `idf_path`, `check-idf`, or `source export.sh` patterns — those are the old local-install approach
- Hardcode `../../../docker-compose.yml` — use `{{compose_file}}` from the import
- Build a path from `justfile_directory()` in a package justfile — every one is
  loaded as a `mod`, and inside a module that function returns the **root**
  justfile's directory, so `justfile_directory() + "/../main"` lands outside the
  repo and nothing errors until the recipe runs (issue #605). Use
  `source_directory()`, the directory of the file it is written in.
  `tools/check-flash-recipes.py` rejects it outside the root justfile
- Define `container_cmd`, `require-port`, `_monitor_baud`, or `_serial-monitor` locally — they come from the import
- Define `build`, `clean`, `menuconfig`, or `shell` with inline container commands — use `esp32-idf.just` shared recipes
- Copy the pyserial monitor block inline — use `_serial-monitor` instead
- Inline the native `esptool` flash block or the S3 reset/monitor scripts for a
  standard-layout project — compose the shared `_esp32-flash` / `_s3-flash` /
  `_s3-reset` / `_s3-monitor` recipes instead (exotic layouts excepted)
- Create a per-project `build-<project>.yml` CI workflow — add a
  `.github/project-matrix.json` entry instead; the single `build.yml` matrix builds it
- Use absolute symlinks for vendored dependencies (`external/<name>`) — absolute targets like `/Users/...` don't resolve inside the container's `/workspace` bind mount. Use relative symlinks that stay under the repo root, e.g. `ln -sfn ../../../input-gaming/xbox-switch-bridge/external/bluepad32 external/bluepad32`.
