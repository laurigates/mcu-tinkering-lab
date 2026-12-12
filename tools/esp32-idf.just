# Shared ESP-IDF containerized build recipes
# Import this from ESP-IDF project justfiles: import '../../../tools/esp32-idf.just'
# (a project nested one level deeper, packages/<domain>/<name>/<sub>/, adds one '../')
#
# Requires these variables defined in your project justfile:
#   project_dir  — relative path from repo root (e.g., "packages/robotics/robocar")
#   target       — ESP32 chip target (e.g., "esp32", "esp32s3")
#
# Provides (all private — compose into public recipes in your project justfile):
#   _idf-build       — containerized set-target + build
#   _idf-clean       — containerized fullclean
#   _idf-menuconfig  — containerized menuconfig
#   _idf-shell       — interactive container shell
#   _idf *args       — run any idf.py command in the container
#
# Also re-exports everything from esp32.just (container_cmd, compose_file,
# port detection, require-port, _serial-monitor).
#
# Example usage in a project justfile:
#
#   import '../../../tools/esp32-idf.just'
#
#   project_dir := "packages/<domain>/my-project"
#   target := "esp32"
#
#   [group: "build"]
#   build: _idf-build
#
#   [group: "build"]
#   clean: _idf-clean
#
#   # Or with pre-build steps:
#   [group: "build"]
#   build: credentials _idf-build

import 'esp32.just'

# _idf-build-checked, _esp32-flash and _s3-flash below take the compiled app
# basename (no .bin extension) as their `bin` parameter. Projects define their
# own bin_name variable and pass it, e.g.:
#   bin_name := "thinkpack-boombox"
#   build: (_idf-build-checked bin_name)
#   flash: (_s3-flash bin_name)
# Passing it as a recipe argument (not a shared variable) sidesteps just's
# import-default-vs-module-override conflict and keeps the .bin name explicit at
# the call site. Flash baud reads ${BAUD:-460800} at the bash level.

# Run any idf.py command in the container
[private]
_idf *args:
    {{container_cmd}} compose -f {{compose_file}} run --rm \
        -w /workspace/{{project_dir}} \
        esp-idf \
        idf.py {{args}}

# Build firmware (containerized)
[private]
_idf-build:
    #!/usr/bin/env bash
    set -euo pipefail
    name="$(basename {{project_dir}})"
    echo "Building ${name}..."
    {{container_cmd}} compose -f {{compose_file}} run --rm \
        -w /workspace/{{project_dir}} \
        esp-idf \
        bash -c "idf.py set-target {{target}} && idf.py build"

# Clean build artifacts (containerized)
[private]
_idf-clean:
    #!/usr/bin/env bash
    set -euo pipefail
    {{container_cmd}} compose -f {{compose_file}} run --rm \
        -w /workspace/{{project_dir}} \
        esp-idf \
        idf.py fullclean
    echo "Clean complete"

# Open configuration menu (containerized)
[private]
_idf-menuconfig:
    {{container_cmd}} compose -f {{compose_file}} run --rm \
        -w /workspace/{{project_dir}} \
        esp-idf \
        idf.py menuconfig

# Interactive shell in ESP-IDF container
[private]
_idf-shell:
    {{container_cmd}} compose -f {{compose_file}} run --rm \
        -w /workspace/{{project_dir}} \
        esp-idf \
        /bin/bash

# Validated containerized build: filters build output to warnings/errors/size and
# fails fast if the app binary is missing. Requires bin_name to match the CMake
# project() name. Opt-in — compose as `build: _idf-build-checked`.
#
# When the esp-idf image is missing it is built first, outside the filter, so
# the multi-GB base image download shows its progress instead of a silent wait.
#
# `overlay` (optional) names an sdkconfig file layered on sdkconfig.defaults,
# e.g. `(_idf-build-checked bin_name "sdkconfig.debug-jtag")`. It is set as
# SDKCONFIG_DEFAULTS inside the container's bash -c, because host environment
# does not reach the esp-idf service, and only for `idf.py set-target`, which
# regenerates sdkconfig from it. Empty (the default) leaves the command as it
# was before the parameter existed.
[private]
_idf-build-checked bin overlay="":
    #!/usr/bin/env bash
    set -euo pipefail
    image=$({{container_cmd}} compose -f {{compose_file}} config --images esp-idf 2>/dev/null || true)
    if [ -n "$image" ] && ! {{container_cmd}} image inspect "$image" >/dev/null 2>&1; then
        echo "Image $image not found; building it (downloads ~5 GB on first run)..."
        {{container_cmd}} compose -f {{compose_file}} build esp-idf
    fi
    echo "Building {{bin}}{{ if overlay == "" { "" } else { " [" + overlay + "]" } }}..."
    {{container_cmd}} compose -f {{compose_file}} run --rm \
        -w /workspace/{{project_dir}} \
        esp-idf \
        bash -c "{{ if overlay == "" { "" } else { 'SDKCONFIG_DEFAULTS=\"sdkconfig.defaults;' + overlay + '\" ' } }}idf.py set-target {{target}} && idf.py build" 2>&1 \
        | grep -E "warning:|error:|ninja: build stopped|binary size|Build complete" \
        || true
    if [ ! -f build/{{bin}}.bin ]; then
        echo "FAILED — rerun verbose:" >&2
        echo "  {{container_cmd}} compose -f {{compose_file}} run --rm -w /workspace/{{project_dir}} esp-idf idf.py build" >&2
        exit 1
    fi
    echo "Build OK ({{bin}}.bin)"

# BEFORE COMPOSING EITHER SHARED FLASH RECIPE, CHECK ALL FOUR:
#
#   1. CHIP        _esp32-flash writes the bootloader at 0x1000, _s3-flash at
#                  0x0. Wrong one = a board that does not boot. (Loud.)
#   2. FLASH SIZE  _s3-flash HARDCODES --flash-size 4MB into the bootloader
#                  header. Declaring CONFIG_ESPTOOLPY_FLASHSIZE above 4MB and
#                  composing it anyway understates the part, and anything past
#                  4 MB in the partition table becomes unreachable. (Silent.)
#                  _esp32-flash uses `detect`, so it is exempt.
#   3. OTA DATA    NEITHER recipe writes ota_data_initial.bin. If the partition
#                  table has an otadata segment, flashing leaves whatever OTA
#                  state was there — so a board that has OTA'd to ota_1 keeps
#                  booting ota_1 while you flash new firmware into ota_0.
#                  Flashes clean, runs the old image. (Silent, and the nastiest.)
#   4. APP OFFSET  Both hardcode 0x10000. A table that puts the app elsewhere
#                  gets its app written to the wrong place. (Silent.)
#
# Fail any one and either compose _s3-argfile-flash (ESP32-S3; it writes what
# the build's flash_args lists, so all four follow the table) or keep the
# flash recipe INLINE with explicit offsets;
# packages/robotics/robocar/justfile is the worked example. Three of the four
# fail silently, which is why "does this look like a standard layout?" is the
# wrong test — run the mechanical one:
#
#     python3 tools/check-flash-recipes.py
#
# It also runs as a pre-commit hook, so this is enforced rather than remembered.
# Nothing else covers these recipes: CI builds firmware via esp-idf-ci-action,
# never through the justfile, and flashing is host-native. After editing either
# recipe, confirm every consumer still expands as intended with
# `PORT=/dev/ttyDUMMY just --dry-run <module>::flash`.

# Flash ESP32 firmware natively (bootloader @0x1000, flash-size detect).
# Standard single-app layout. Uses bin_name + baud.
[private]
_esp32-flash bin: require-port
    #!/usr/bin/env bash
    set -euo pipefail
    esptool --chip esp32 -p {{port}} -b "${BAUD:-460800}" \
        --before default-reset --after hard-reset \
        write-flash --flash-mode dio --flash-size detect \
        0x1000 build/bootloader/bootloader.bin \
        0x8000 build/partition_table/partition-table.bin \
        0x10000 build/{{bin}}.bin
    echo "Flashed {{bin}} OK"

# Flash ESP32-S3 firmware natively (bootloader @0x0, 4MB @80MHz).
# Standard single-app layout. Uses bin_name + baud.
[private]
_s3-flash bin: require-port (_s3-flash-on port "${BAUD:-460800}" bin)

# The _s3-flash write on a given port and baud, with the same four baked-in
# assumptions. It checks no port itself: a second adapter (a USB-UART on
# GPIO43/44) composes it behind its own port check, as _serial-monitor-on is,
# e.g. `uart-flash: require-uart-port (_s3-flash-on uart_port baud bin_name)`.
# The baud is quoted in bash, so a `${BAUD:-...}` expression passes through.
[private]
_s3-flash-on flash_port flash_baud bin:
    #!/usr/bin/env bash
    set -euo pipefail
    esptool -s --chip esp32s3 -p {{flash_port}} -b "{{flash_baud}}" \
        --before default-reset --after hard-reset \
        write-flash --flash-mode dio --flash-size 4MB --flash-freq 80m \
        0x0 build/bootloader/bootloader.bin \
        0x8000 build/partition_table/partition-table.bin \
        0x10000 build/{{bin}}.bin
    echo "Flashed {{bin}} OK"

# Flash ESP32-S3 firmware from the build's own build/flash_args, the file
# `idf.py flash` reads: every part the partition table needs (otadata
# included) at the offsets, flash size and mode the build used. Fits the
# tables _s3-flash does not: an otadata row, an app off 0x10000, more than
# 4 MB. tools/check-flash-recipes.py accepts it by construction. A full flash
# of an OTA table also resets the boot slot to ota_0.
[private]
_s3-argfile-flash: require-port
    #!/usr/bin/env bash
    set -euo pipefail
    cd build
    esptool -s --chip esp32s3 -p {{port}} -b "${BAUD:-460800}" \
        --before default-reset --after hard-reset \
        write-flash @flash_args
    echo "Flashed OK (build/flash_args)"

# Reset an ESP32-S3 board via USB-Serial-JTAG CDC control signals.
[private]
_s3-reset: require-port
    "{{tools_dir}}/esp32s3-reset.sh" "{{port}}"

# Serial monitor for an ESP32-S3 via USB-Serial-JTAG (does a CDC reset first).
[private]
_s3-monitor: require-port
    "{{tools_dir}}/esp32s3-monitor.sh" "{{port}}"
