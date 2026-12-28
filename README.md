<p align="center">
  <img src="docs/assets/readme-banner.webp" alt="MCU Tinkering Lab: robots, synths and smart toys. The robot car's carrier board, with copper traces running into it." width="100%">
</p>

# MCU Tinkering Lab

[![Build](https://github.com/laurigates/mcu-tinkering-lab/actions/workflows/build.yml/badge.svg)](https://github.com/laurigates/mcu-tinkering-lab/actions/workflows/build.yml)
[![Tests](https://github.com/laurigates/mcu-tinkering-lab/actions/workflows/test.yml/badge.svg)](https://github.com/laurigates/mcu-tinkering-lab/actions/workflows/test.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)

A monorepo of microcontroller projects, mostly ESP32. The largest is a robot car
that drives on camera input and an LLM's plan. Others cover audio toys, game
controller bridges, an ESP-NOW mesh of companion boxes, and a self-balancing
robot on the RP2350.

## Project stories

| [Robocar](https://laurigates.github.io/mcu-tinkering-lab/robocar/) | [Balancebot](https://laurigates.github.io/mcu-tinkering-lab/balancebot/) | [Radio hacking](https://laurigates.github.io/mcu-tinkering-lab/radio/) |
|---|---|---|
| [![The robot car on its hand-wired perfboard](docs/site/robocar/img/teuvo-perfboard.jpg)](https://laurigates.github.io/mcu-tinkering-lab/robocar/) | [![Render of the balancebot carrier board](docs/site/balancebot/img/rev3-top.jpg)](https://laurigates.github.io/mcu-tinkering-lab/balancebot/) | [![The Hama internet radio opened on the bench](docs/site/radio/img/radio-open-bench.jpg)](https://laurigates.github.io/mcu-tinkering-lab/radio/) |
| From a 2018 kit to a generated, factory-made carrier board | From first firmware to standing in place | From an apparent decryption wall to keyless remote firmware control of a Hama internet radio ([its own repo](https://github.com/laurigates/radio-hacking)) |

## Flash from the browser

Released firmware can be flashed with the
[web flasher](https://laurigates.github.io/mcu-tinkering-lab/) in Chrome or
Edge, with no toolchain installed. Board-specific boot-mode notes are on the
page itself.

## Build from source

ESP-IDF builds run in a container, so Docker and
[just](https://github.com/casey/just) are the only requirements.

```bash
git clone https://github.com/laurigates/mcu-tinkering-lab.git
cd mcu-tinkering-lab
just setup-all                   # Docker images, dev tools, pre-commit hooks
just list-projects               # every project module
just robocar::build              # build one
```

Build, test and CI details are in [CONTRIBUTING.md](CONTRIBUTING.md).

## Projects

Everything lives under [`packages/`](packages/), grouped by domain.

| Domain | Projects |
|---|---|
| [`robotics/`](packages/robotics/) | [AI robot car](packages/robotics/robocar/README.md) (XIAO ESP32-S3 Sense), with its [integrated carrier](packages/robotics/robocar/integrated/README.md), [head panel](packages/robotics/robocar/head/README.md), [bring-up self-test](packages/robotics/robocar/bringup/README.md), [Pymunk plant model](packages/robotics/robocar/simulation/README.md), [behaviour twin](packages/robotics/robocar/twin/README.md) and [upgrade-desk service](packages/robotics/robocar/concierge/README.md). [Self-balancing robot](packages/robotics/balancebot/README.md) (XIAO RP2350, Pico SDK) |
| [`thinkpack/`](packages/thinkpack/) | ESP-NOW mesh of companion boxes: [brainbox](packages/thinkpack/brainbox/README.md) (LLM coordinator), [boombox](packages/thinkpack/boombox/README.md), [chatterbox](packages/thinkpack/chatterbox/README.md), [finderbox](packages/thinkpack/finderbox/README.md), [glowbug](packages/thinkpack/glowbug/README.md), [mesh-demo](packages/thinkpack/mesh-demo/README.md) |
| [`camera-vision/`](packages/camera-vision/) | [MJPEG webserver](packages/camera-vision/cam-webserver/README.md), [camera + I2S audio](packages/camera-vision/cam-i2s-audio/README.md), [LLM Telegram bot](packages/camera-vision/llm-telegram/README.md), [Gemini object detection](packages/camera-vision/gemini-vision/README.md) |
| [`audio/`](packages/audio/) | [BLE gamepad synth](packages/audio/gamepad-synth/README.md), [kids' audio toy](packages/audio/kids-audio-toy/README.md), [melody detector](packages/audio/melody-detector/README.md), [RFID audiobook player](packages/audio/audiobook-player/README.md) (ESPHome) |
| [`input-gaming/`](packages/input-gaming/) | [Xbox → Switch bridge](packages/input-gaming/xbox-switch-bridge/README.md), [Switch USB proxy](packages/input-gaming/switch-usb-proxy/README.md), LEGO Boost with an Xbox controller, [through a browser](packages/input-gaming/lego-boost-xbox/README.md) or [paired directly to the hub](packages/input-gaming/lego-boost-xbox-fw/README.md) (experimental) |
| [`networking/`](packages/networking/) | [IT troubleshooter](packages/networking/it-troubleshooter/README.md), [WiFi AP test](packages/networking/wifitest/README.md), [WireGuard + Home Assistant](packages/networking/wireguard-ha/README.md) (ESPHome) |
| [`home/`](packages/home/) | [IR ceiling-fan controller](packages/home/ceiling-fan-ir/README.md) (ESPHome) |
| [`sensors/`](packages/sensors/) | [24 GHz mmWave presence sensor](packages/sensors/presence-detector/README.md) (ESPHome) |
| [`usb-tools/`](packages/usb-tools/) | [ESP32-S3 raw USB relay for facedancer](packages/usb-tools/facedancer-espdancer-fw/README.md) |
| [`bench/`](packages/bench/) | [Phone microscope stand](packages/bench/phone-microscope/README.md) (3D-printed) |
| [`games/`](packages/games/) | [NFC scavenger hunt](packages/games/nfc-scavenger-hunt/README.md) |
| [`components/`](packages/components/) | Shared ESP-IDF components: Improv WiFi provisioning, GitHub Releases OTA, ThinkPack libraries |

## Documentation

- [docs/](docs/README.md): architecture decisions, requirements, board
  references, schematics
- [CONTRIBUTING.md](CONTRIBUTING.md): development setup, build commands,
  testing, CI, adding a project

## License

MIT ([LICENSE](LICENSE)), except the two vendored KiCad libraries under
`tools/kicad/lib/`, which keep their upstream licences:
[`kicad-stock/`](tools/kicad/lib/kicad-stock/) is a subset of the KiCad
libraries under CC-BY-SA 4.0 with KiCad's design exception
([LICENSE.md](tools/kicad/lib/kicad-stock/LICENSE.md)), and
[`seeed-xiao/`](tools/kicad/lib/seeed-xiao/) is Seeed Studio's, under their MIT
licence ([LICENSE](tools/kicad/lib/seeed-xiao/LICENSE)).
