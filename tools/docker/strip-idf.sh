#!/usr/bin/env bash
# Strip /opt/esp in an espressif/idf image down to what the build arguments ask
# for. Runs in the Dockerfile's first stage; the second stage copies the result.
#
# IDF_TARGETS     comma-separated chips to keep tools for, e.g. esp32,esp32s3.
#                 A RISC-V chip in the list keeps the RISC-V libraries and gdb.
# WITH_ULP_RISCV  1 keeps the RISC-V libraries for the S2/S3 ULP coprocessor.
# WITH_PICOLIBC   1 keeps picolibc in both toolchains.
# WITH_QEMU       1 keeps the QEMU emulators.
#
# tools/kconfig_symbols/test_dev_image.py fails when a project needs a part
# that docker-compose.yml's arguments leave out.
set -euo pipefail

idf=/opt/esp/idf
tools=/opt/esp/tools

: "${IDF_TARGETS:?IDF_TARGETS must name at least one chip}"
for flag in WITH_ULP_RISCV WITH_PICOLIBC WITH_QEMU; do
    case "${!flag:-}" in
        0 | 1) ;;
        *)
            echo "strip-idf: $flag must be 0 or 1, got '${!flag:-}'" >&2
            exit 1
            ;;
    esac
done

# The build reads the ESP-IDF version from version.txt before git
# (tools/cmake/build.cmake), so .git, 3.6 GB with submodule history, can go.
git -C "$idf" describe --tags --match 'v*.*' >"$idf/version.txt"
find "$idf" -name .git -prune -exec rm -rf {} +
rm -rf "$idf/examples" "$idf/docs"

# export.sh refuses to start when a tool required by an installed target is
# missing; record only the chosen targets so it requires only their tools.
python3 - "$IDF_TARGETS" <<'EOF'
import json
import sys

path = "/opt/esp/idf-env.json"
targets = sys.argv[1].split(",")
with open(path, encoding="utf-8") as f:
    env = json.load(f)
for install in env["idfInstalled"].values():
    unknown = set(targets) - set(install["targets"])
    if unknown:
        sys.exit(f"strip-idf: not installed in the base image: {sorted(unknown)}")
    install["targets"] = targets
with open(path, "w", encoding="utf-8") as f:
    json.dump(env, f, indent=4)
EOF

riscv_chip=0
for target in ${IDF_TARGETS//,/ }; do
    case "$target" in
        esp32 | esp32s2 | esp32s3) ;;
        *) riscv_chip=1 ;;
    esac
done

if [ "$riscv_chip" = 0 ]; then
    rm -rf "$tools/riscv32-esp-elf-gdb"
    # The compiler binaries stay: export.sh checks their version for S2/S3.
    if [ "$WITH_ULP_RISCV" = 0 ]; then
        rm -rf "$tools"/riscv32-esp-elf/*/riscv32-esp-elf/riscv32-esp-elf
    fi
fi

if [ "$WITH_PICOLIBC" = 0 ]; then
    rm -rf "$tools"/*/*/*/picolibc
fi

if [ "$WITH_QEMU" = 0 ]; then
    rm -rf "$tools"/qemu-*
fi
