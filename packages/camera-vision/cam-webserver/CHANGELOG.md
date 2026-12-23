# Changelog

## [0.1.11](https://github.com/laurigates/mcu-tinkering-lab/compare/esp32-cam-webserver-v0.1.10...esp32-cam-webserver-v0.1.11) (2026-12-22)


### Bug Fixes

* **webserver:** keep reconnecting to WiFi, on the shared wifi-sta ([b7299e6](https://github.com/laurigates/mcu-tinkering-lab/commit/b7299e6034ba354ee8458e0f6aa32a9e3e08f4f7)), closes [#1081](https://github.com/laurigates/mcu-tinkering-lab/issues/1081)

## [0.1.10](https://github.com/laurigates/mcu-tinkering-lab/compare/esp32-cam-webserver-v0.1.9...esp32-cam-webserver-v0.1.10) (2026-12-03)


### Miscellaneous

* **deps:** refresh ESP-IDF dependencies.lock files ([#1368](https://github.com/laurigates/mcu-tinkering-lab/issues/1368)) ([e49e746](https://github.com/laurigates/mcu-tinkering-lab/commit/e49e74640d830759ca883e665b77f682bd45eb78))

## [0.1.9](https://github.com/laurigates/mcu-tinkering-lab/compare/esp32-cam-webserver-v0.1.8...esp32-cam-webserver-v0.1.9) (2026-11-14)


### Documentation

* **tools:** state esp32.just's importers as a fact, not a ban ([4797d8c](https://github.com/laurigates/mcu-tinkering-lab/commit/4797d8c041688e8d7e1a9332f2d3adbfe71d96d5)), closes [#1079](https://github.com/laurigates/mcu-tinkering-lab/issues/1079)

## [0.1.8](https://github.com/laurigates/mcu-tinkering-lab/compare/esp32-cam-webserver-v0.1.7...esp32-cam-webserver-v0.1.8) (2026-11-10)


### Miscellaneous

* **sdkconfig:** drop unknown Kconfig symbols and gate them in pre-commit ([#1072](https://github.com/laurigates/mcu-tinkering-lab/issues/1072)) ([82f621f](https://github.com/laurigates/mcu-tinkering-lab/commit/82f621fe70f5623eea98f7dad84f322730185651))

## [0.1.7](https://github.com/laurigates/mcu-tinkering-lab/compare/esp32-cam-webserver-v0.1.6...esp32-cam-webserver-v0.1.7) (2026-11-01)


### Miscellaneous

* **deps:** refresh ESP-IDF dependencies.lock files ([#921](https://github.com/laurigates/mcu-tinkering-lab/issues/921)) ([e5d8d43](https://github.com/laurigates/mcu-tinkering-lab/commit/e5d8d43cf01725a19df184ec6dd222cf55286c7b))

## [0.1.6](https://github.com/laurigates/mcu-tinkering-lab/compare/esp32-cam-webserver-v0.1.5...esp32-cam-webserver-v0.1.6) (2026-09-19)


### Bug Fixes

* **it-troubleshooter,cam-webserver:** move to the 1.5 MB single-app-large partition table ([ba248f9](https://github.com/laurigates/mcu-tinkering-lab/commit/ba248f93bd4c3cd69c15be0780d0fbe46a3de782))

## [0.1.5](https://github.com/laurigates/mcu-tinkering-lab/compare/esp32-cam-webserver-v0.1.4...esp32-cam-webserver-v0.1.5) (2026-09-13)


### Bug Fixes

* **ci:** decouple OTA asset names from web-flasher names, per-project MQTT notify ([#558](https://github.com/laurigates/mcu-tinkering-lab/issues/558)) ([752df04](https://github.com/laurigates/mcu-tinkering-lab/commit/752df046e1a71e7fc3128443f0229ecf72b2380c))

## [0.1.4](https://github.com/laurigates/mcu-tinkering-lab/compare/esp32-cam-webserver-v0.1.3...esp32-cam-webserver-v0.1.4) (2026-08-22)


### Miscellaneous

* drop cargo-culted 'set positional-arguments' from justfiles ([998a9c4](https://github.com/laurigates/mcu-tinkering-lab/commit/998a9c479095bb2018e11b37af512d793dc17fa3)), closes [#410](https://github.com/laurigates/mcu-tinkering-lab/issues/410)

## [0.1.3](https://github.com/laurigates/mcu-tinkering-lab/compare/esp32-cam-webserver-v0.1.2...esp32-cam-webserver-v0.1.3) (2026-07-13)


### Bug Fixes

* **build-firmware:** resolve release firmware build failures blocking web flasher deploy ([ac3cd9b](https://github.com/laurigates/mcu-tinkering-lab/commit/ac3cd9be0e7fa5f1e71064ca06916702ddbb67d2)), closes [#362](https://github.com/laurigates/mcu-tinkering-lab/issues/362)

## [0.1.2](https://github.com/laurigates/mcu-tinkering-lab/compare/esp32-cam-webserver-v0.1.1...esp32-cam-webserver-v0.1.2) (2026-07-02)


### Bug Fixes

* **auto:** apply clang-format to remaining firmware files ([#172](https://github.com/laurigates/mcu-tinkering-lab/issues/172)) ([251cc9e](https://github.com/laurigates/mcu-tinkering-lab/commit/251cc9ecac21a1db102a43ba5985d0c04631cc79))
* **auto:** apply clang-format to system_config.h and test_i2c_protocol.c ([#165](https://github.com/laurigates/mcu-tinkering-lab/issues/165)) ([40f8d36](https://github.com/laurigates/mcu-tinkering-lab/commit/40f8d369f054a6606bbeded293cf7c8053f0bddc))
* **auto:** apply clang-format to test_i2c_protocol.c ([#163](https://github.com/laurigates/mcu-tinkering-lab/issues/163)) ([2b6a688](https://github.com/laurigates/mcu-tinkering-lab/commit/2b6a6888e563ac3f5a23cc1daf6cd9f19cb75e1a))
* **robocar-simulation:** code quality and lint fixes ([#86](https://github.com/laurigates/mcu-tinkering-lab/issues/86)) ([a7a13bf](https://github.com/laurigates/mcu-tinkering-lab/commit/a7a13bfce2cd40593f1f5b0eeff85e5f1fe330ea))
* **robocar-simulation:** code quality and ruff fixes ([#68](https://github.com/laurigates/mcu-tinkering-lab/issues/68)) ([12a5b6e](https://github.com/laurigates/mcu-tinkering-lab/commit/12a5b6eb8820c50ef8581efda4d291894dbb10fe))
* **robocar-simulation:** code quality and ruff fixes ([#69](https://github.com/laurigates/mcu-tinkering-lab/issues/69)) ([c7013de](https://github.com/laurigates/mcu-tinkering-lab/commit/c7013de7d99f36be35c2d94cff390e29d4329b26))


### Miscellaneous

* release ([#359](https://github.com/laurigates/mcu-tinkering-lab/issues/359)) ([303717a](https://github.com/laurigates/mcu-tinkering-lab/commit/303717a6c2b51b7df62b846a31161e879223db9d))

## [0.1.1](https://github.com/laurigates/mcu-tinkering-lab/compare/esp32-cam-webserver-v0.1.0...esp32-cam-webserver-v0.1.1) (2026-07-02)


### Bug Fixes

* **auto:** apply clang-format to remaining firmware files ([#172](https://github.com/laurigates/mcu-tinkering-lab/issues/172)) ([251cc9e](https://github.com/laurigates/mcu-tinkering-lab/commit/251cc9ecac21a1db102a43ba5985d0c04631cc79))
* **auto:** apply clang-format to system_config.h and test_i2c_protocol.c ([#165](https://github.com/laurigates/mcu-tinkering-lab/issues/165)) ([40f8d36](https://github.com/laurigates/mcu-tinkering-lab/commit/40f8d369f054a6606bbeded293cf7c8053f0bddc))
* **auto:** apply clang-format to test_i2c_protocol.c ([#163](https://github.com/laurigates/mcu-tinkering-lab/issues/163)) ([2b6a688](https://github.com/laurigates/mcu-tinkering-lab/commit/2b6a6888e563ac3f5a23cc1daf6cd9f19cb75e1a))
* **robocar-simulation:** code quality and lint fixes ([#86](https://github.com/laurigates/mcu-tinkering-lab/issues/86)) ([a7a13bf](https://github.com/laurigates/mcu-tinkering-lab/commit/a7a13bfce2cd40593f1f5b0eeff85e5f1fe330ea))
* **robocar-simulation:** code quality and ruff fixes ([#68](https://github.com/laurigates/mcu-tinkering-lab/issues/68)) ([12a5b6e](https://github.com/laurigates/mcu-tinkering-lab/commit/12a5b6eb8820c50ef8581efda4d291894dbb10fe))
* **robocar-simulation:** code quality and ruff fixes ([#69](https://github.com/laurigates/mcu-tinkering-lab/issues/69)) ([c7013de](https://github.com/laurigates/mcu-tinkering-lab/commit/c7013de7d99f36be35c2d94cff390e29d4329b26))
