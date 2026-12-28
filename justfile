# MCU Tinkering Lab — Unified Build System
# Run `just --list` to see available recipes

mod robocar 'packages/robotics/robocar'
mod robocar-integrated 'packages/robotics/robocar/integrated'
mod robocar-head 'packages/robotics/robocar/head'
mod robocar-concierge 'packages/robotics/robocar/concierge'
mod robocar-bringup 'packages/robotics/robocar/bringup'
mod robocar-twin 'packages/robotics/robocar/twin'
mod sim 'packages/robotics/robocar/simulation'
mod audiobook 'packages/audio/audiobook-player'
mod wireguard 'packages/networking/wireguard-ha'
mod kids-audio 'packages/audio/kids-audio-toy'
mod melody-detector 'packages/audio/melody-detector'
mod melody-train 'packages/audio/melody-detector/training'
mod xbox 'packages/input-gaming/xbox-switch-bridge'
mod troubleshooter 'packages/networking/it-troubleshooter'
mod webserver 'packages/camera-vision/cam-webserver'
mod i2s-audio 'packages/camera-vision/cam-i2s-audio'
mod telegram 'packages/camera-vision/llm-telegram'
mod wifitest 'packages/networking/wifitest'
mod switch-proxy 'packages/input-gaming/switch-usb-proxy'
mod lego-boost-xbox 'packages/input-gaming/lego-boost-xbox'
mod boost-fw 'packages/input-gaming/lego-boost-xbox-fw'
mod switch-probe 'tools/switch-controller-usb-test'
mod synth 'packages/audio/gamepad-synth'
mod gemini-vision 'packages/camera-vision/gemini-vision'
mod thinkpack-mesh-demo 'packages/thinkpack/mesh-demo'
mod thinkpack-glowbug 'packages/thinkpack/glowbug'
mod thinkpack-boombox 'packages/thinkpack/boombox'
mod thinkpack-brainbox 'packages/thinkpack/brainbox'
mod thinkpack-chatterbox 'packages/thinkpack/chatterbox'
mod thinkpack-finderbox 'packages/thinkpack/finderbox'
mod presence-detector 'packages/sensors/presence-detector'
mod ceiling-fan 'packages/home/ceiling-fan-ir'
mod balancebot 'packages/robotics/balancebot'
mod espdancer 'packages/usb-tools/facedancer-espdancer-fw'
mod nfc-scavenger-hunt 'packages/games/nfc-scavenger-hunt'
mod schematics 'docs/schematics'
mod hardware 'tools/hardware'
mod kicad 'tools/kicad'
mod enclosure 'tools/enclosure'
mod mechanism 'tools/mechanism'
mod cadstd 'tools/cadstd'
mod labels 'tools/labels'
mod glitchtip 'tools/glitchtip'
mod kconfig-symbols 'tools/kconfig_symbols'
mod components 'packages/components'

# Auto-detect ESP32-S3 USB-Serial-JTAG by Espressif VID; override with S3_PORT env var
s3_port := env("S3_PORT", `tools/detect-esp32s3-port.sh --quiet 2>/dev/null || true`)

port := env("PORT", "/dev/cu.usbserial-0001")

robocar_sim_dir := "packages/robotics/robocar/simulation"

# List all recipes
default:
    @just --list

# List all recipes (same as `just`)
[group: "info"]
help:
    @just --list

# Run the host test suites listed in .github/python-suites.json (CI's Python Suites job)
[group: "quality"]
test:
    #!/usr/bin/env bash
    set -euo pipefail
    jq -r '.[] | "\(.name)\t\(.run)"' .github/python-suites.json | while IFS=$'\t' read -r name cmd; do
        echo "▶ ${name}: ${cmd}"
        bash -c "${cmd}" </dev/null
    done

# Verify development environment setup
[group: "environment"]
check-environment:
    #!/usr/bin/env bash
    set -euo pipefail
    echo "Container Engine:"
    if command -v docker >/dev/null 2>&1; then
        echo "  Docker: $(docker --version)"
        if docker compose version >/dev/null 2>&1; then
            echo "  Compose: $(docker compose version --short)"
        else
            echo "  Compose: NOT found — install Docker Compose"
        fi
    else
        echo "  Docker: NOT found — install Docker Desktop"
    fi
    echo ""
    echo "Serial Port:"
    if [ -e "{{port}}" ]; then
        echo "  Serial port available: {{port}}"
    else
        echo "  Serial port not found: {{port}}"
        echo "  Connect device or set PORT variable"
    fi
    echo ""
    echo "Project Structure:"
    [ -d "packages/robotics/robocar" ] \
        && echo "  Robocar project found" || echo "  Robocar project missing"
    [ -d "packages" ] \
        && echo "  packages/ directory found" || echo "  packages/ directory missing"

# Full dev environment: Docker images + dev tools
[group: "setup"]
setup-all: docker-build install-dev-tools
    @echo ""
    @echo "Full development environment setup complete!"
    @echo ""
    @echo "Next steps:"
    @echo "  1. just check-environment        # Verify setup"
    @echo "  2. just list-projects             # See available projects"
    @echo "  3. just robocar::build            # Build the robocar"

# Install development tools and pre-commit hooks
[group: "setup"]
install-dev-tools:
    #!/usr/bin/env bash
    set -euo pipefail
    # Pinned host tools, each at the version CI runs (#1364): pre-commit from
    # tools/dev-tools/requirements.txt, ruff at the ruff-pre-commit rev (the
    # post-edit hook applies fixes only from that version) and ty at the
    # simulation's pin. pytest and coverage come from each uv project's lock.
    command -v uv >/dev/null 2>&1 || { echo "uv not found — install with: brew install uv"; exit 1; }
    pre_commit=$(sed -n 's/^pre-commit==//p' tools/dev-tools/requirements.txt)
    ruff=$(sed -n '/astral-sh\/ruff-pre-commit/{n;s/.*rev: v//p;}' .pre-commit-config.yaml)
    ty=$(sed -n 's/.*"ty==\([^"]*\)".*/\1/p' packages/robotics/robocar/simulation/pyproject.toml)
    for pin in "pre-commit==$pre_commit" "ruff==$ruff" "ty==$ty"; do
        [[ "$pin" =~ ==[0-9] ]] || { echo "no version found for ${pin%%==*}"; exit 1; }
        uv tool install --force "$pin"
    done
    pre-commit install
    command -v clang-format >/dev/null 2>&1 || echo "clang-format not found — install with: brew install clang-format"
    command -v cppcheck >/dev/null 2>&1 || echo "cppcheck not found — install with: brew install cppcheck"
    command -v actionlint >/dev/null 2>&1 || echo "actionlint not found — install with: brew install actionlint"
    echo "Development tools installed"

##########
# ESP32-S3 Device (shared across S3 projects)
##########

# List all connected MCU and USB-serial devices
[group: "device"]
list-devices:
    python3 tools/list-usb-devices.py

# Auto-detect ESP32-S3 USB-Serial-JTAG port
[group: "device"]
detect-s3-port:
    tools/detect-esp32s3-port.sh

# Reset ESP32-S3 board via USB-Serial-JTAG CDC control signals
[group: "device"]
reset-s3 port=s3_port:
    tools/esp32s3-reset.sh "{{port}}"

# Serial monitor for ESP32-S3 via USB-Serial-JTAG (Ctrl-C to stop)
[group: "device"]
monitor-s3 port=s3_port:
    tools/esp32s3-monitor.sh "{{port}}"

# Scan for nearby WiFi networks (optional SSID for targeted scan)
[group: "device"]
wifi-scan ssid="":
    #!/usr/bin/env bash
    set -euo pipefail
    echo "Scanning for WiFi networks..."
    echo ""
    if [ -n "{{ssid}}" ]; then
        python3 tools/wifi-scan.py "{{ssid}}"
    else
        python3 tools/wifi-scan.py
    fi
    echo ""
    echo "Current connection:"
    /usr/sbin/networksetup -getairportnetwork en0 2>/dev/null || echo "  (unknown)"

# Connect to a WiFi network
[group: "device"]
wifi-connect ssid password:
    #!/usr/bin/env bash
    set -euo pipefail
    echo "Connecting to {{ssid}}..."
    if /usr/sbin/networksetup -setairportnetwork en0 "{{ssid}}" "{{password}}" 2>&1 | grep -q "Could not find"; then
        echo "FAILED: Network '{{ssid}}' not found"
        exit 1
    fi
    echo "Connected! IP: $(ipconfig getifaddr en0 2>/dev/null || echo 'pending...')"

# Listen for UDP log broadcast from an ESP32 device
[group: "device"]
log-listen udp_port="4444":
    #!/usr/bin/env bash
    set -euo pipefail
    echo "Listening for UDP logs on port {{udp_port}} — Ctrl-C to stop"
    echo ""
    exec socat -u UDP-RECV:{{udp_port}} -

# Check formatting and run all linters (C/C++ and Python)
[group: "quality"]
lint: format-check lint-c lint-python
    @echo "All lint checks passed"

# Lint C/C++ code with cppcheck (blocking). See tools/cquality.sh for the shared config.
[group: "quality"]
lint-c:
    tools/cquality.sh lint

# Lint Python code with ruff
[group: "quality"]
lint-python:
    #!/usr/bin/env bash
    set -euo pipefail
    "{{just_executable()}}" _ruff check .
    echo "Python lint checks passed"

# Run the ruff that pre-commit and CI run: the ruff-pre-commit rev pinned in
# .pre-commit-config.yaml, through uvx. A ruff on PATH can be another version
# with other defaults (.claude/rules/python-lint.md, #1184).
[private]
_ruff *args:
    #!/usr/bin/env bash
    set -euo pipefail
    command -v uvx >/dev/null 2>&1 || { echo "Error: uvx not found; install uv (just install-dev-tools)" >&2; exit 1; }
    pinned="$(sed -n '/astral-sh\/ruff-pre-commit/,/rev:/s/^[[:space:]]*rev:[[:space:]]*"\{0,1\}v\{0,1\}\([0-9][0-9.]*\).*/\1/p' .pre-commit-config.yaml | head -1)"
    [ -n "$pinned" ] || { echo "Error: no ruff-pre-commit rev in .pre-commit-config.yaml" >&2; exit 1; }
    uvx "ruff@${pinned}" {{args}}

# Format all code (C/C++ and Python)
[group: "quality"]
format: format-c format-python
    @echo "All code formatting complete"

# Format C/C++ code with clang-format. See tools/cquality.sh for the shared config.
[group: "quality"]
format-c:
    tools/cquality.sh format

# Format Python code with ruff
[group: "quality"]
format-python:
    #!/usr/bin/env bash
    set -euo pipefail
    "{{just_executable()}}" _ruff format .
    echo "Python code formatted"

# Check formatting without modifying files
[group: "quality"]
format-check: format-check-c format-check-python
    @echo "All format checks passed"

# Check C/C++ formatting without modifying. See tools/cquality.sh for the shared config.
[group: "quality"]
format-check-c:
    tools/cquality.sh format-check

# Check Python formatting without modifying
[group: "quality"]
format-check-python:
    #!/usr/bin/env bash
    set -euo pipefail
    "{{just_executable()}}" _ruff format --check .
    echo "Python formatting check passed"

# Build the robocar (use `just <module>::build` for other projects)
[group: "build"]
build-all:
    just robocar::build
    @echo "Robocar built. Other projects: just <module>::build"

# Alias for build-all
[group: "build"]
build: build-all

# Alias for clean-all
[group: "clean"]
clean: clean-all

# Clean all project builds
[confirm("Clean all build directories?")]
[group: "clean"]
clean-all:
    just robocar::clean
    @echo "All project builds cleaned"

# List all registered project modules (derived from the mod registry — never drifts)
[group: "info"]
list-projects:
    #!/usr/bin/env bash
    set -euo pipefail
    echo "MCU Tinkering Lab — registered project modules"
    echo "Build any with 'just <name>::build'. Full recipe tree: just --list --list-submodules"
    echo ""
    grep '^mod ' {{justfile()}} | awk '{printf "  %-22s %s\n", $2, $3}' | tr -d "'"

# Show system information
[group: "info"]
info: check-environment
    @echo ""
    @echo "MCU Tinkering Lab"
    @echo ""
    @echo "Primary Features:"
    @echo "  AI-powered robot car on a single XIAO ESP32-S3 Sense (robocar)"
    @echo "  Gemini Robotics-ER vision planning and Gemini TTS voice"
    @echo ""
    @echo "Quick Start:"
    @echo "  just list-projects            # Show all available projects"
    @echo "  just robocar::build           # Build the robocar"
    @echo "  just robocar::flash           # Flash the robocar"

# Same script the monthly refresh-idf-locks.yml workflow runs; see
# .claude/rules/esp-idf-dependency-locks.md. Discovery uses git on the host,
# regeneration runs in the ESP-IDF container.
#
# Regenerate git-tracked ESP-IDF dependencies.lock files (all, or the given project dirs)
[group: "deps"]
refresh-idf-locks *projects:
    #!/usr/bin/env bash
    set -euo pipefail
    projects="{{projects}}"
    if [ -z "$projects" ]; then
        projects=$(python3 tools/refresh-idf-locks.py --list | tr '\n' ' ')
    fi
    docker compose run --rm esp-idf python3 tools/refresh-idf-locks.py $projects

# Build Docker development images
[group: "docker"]
docker-build:
    #!/usr/bin/env bash
    set -euo pipefail
    command -v docker >/dev/null 2>&1 || { echo "Error: Docker not found"; exit 1; }
    docker compose build

# Start interactive shell in ESP-IDF Docker container
[group: "docker"]
docker-dev:
    #!/usr/bin/env bash
    set -euo pipefail
    command -v docker >/dev/null 2>&1 || { echo "Error: Docker not found"; exit 1; }
    docker compose run --rm esp-idf

# Start Docker services in background
[group: "docker"]
docker-up:
    docker compose up -d

# Stop Docker services
[group: "docker"]
docker-down:
    docker compose down

# Clean Docker containers and volumes (images preserved)
[group: "docker"]
docker-clean:
    docker compose down -v
    @echo "Containers and volumes removed. Images preserved."

# Show Docker service logs
[group: "docker"]
docker-logs:
    docker compose logs -f

##########
# NotebookLM knowledge base
##########

# Audit curated NotebookLM notebooks: source counts + recent ADR/PRD changes
[group: "notebooks"]
notebooks-status:
    tools/notebooks-status.sh

# Regenerate + download reports for all active notebooks (FORMAT=briefing-doc|study-guide|...)
[group: "notebooks"]
notebooks-refresh:
    tools/notebooks-refresh.sh

##########
# Brand images
##########

# Render the README banner and social preview from docs/assets/*.src.svg (needs KiCad)
[group: "docs"]
brand-assets:
    tools/brand/render.sh

##########
# Git
##########

# Check for credential files in the git staging area
[group: "git"]
git-check-credentials:
    #!/usr/bin/env bash
    set -euo pipefail
    if git diff --cached --name-only | grep -E "(credentials\.h|\.(key|secret|token))" > /dev/null 2>&1; then
        echo "Warning: Potential credentials files in staging area:"
        git diff --cached --name-only | grep -E "(credentials\.h|\.(key|secret|token))"
        echo "These files should be in .gitignore"
        exit 1
    else
        echo "No credential files in staging area"
    fi
