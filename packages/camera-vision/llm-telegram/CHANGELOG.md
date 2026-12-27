# Changelog

## [0.1.9](https://github.com/laurigates/mcu-tinkering-lab/compare/esp32cam-llm-telegram-v0.1.8...esp32cam-llm-telegram-v0.1.9) (2026-12-24)


### Bug Fixes

* **telegram:** stop the simulated motors driving pins and the camera clock ([350bd50](https://github.com/laurigates/mcu-tinkering-lab/commit/350bd5000ec70f195c94c851b9c7135429aa1d20)), refs [#1193](https://github.com/laurigates/mcu-tinkering-lab/issues/1193)

## [0.1.8](https://github.com/laurigates/mcu-tinkering-lab/compare/esp32cam-llm-telegram-v0.1.7...esp32cam-llm-telegram-v0.1.8) (2026-12-22)


### Bug Fixes

* **telegram:** keep reconnecting to WiFi, on the shared wifi-sta ([83af374](https://github.com/laurigates/mcu-tinkering-lab/commit/83af37411b8334086f02679765b376dcd639e52d)), closes [#1081](https://github.com/laurigates/mcu-tinkering-lab/issues/1081)

## [0.1.7](https://github.com/laurigates/mcu-tinkering-lab/compare/esp32cam-llm-telegram-v0.1.6...esp32cam-llm-telegram-v0.1.7) (2026-11-10)


### Miscellaneous

* **sdkconfig:** drop unknown Kconfig symbols and gate them in pre-commit ([#1072](https://github.com/laurigates/mcu-tinkering-lab/issues/1072)) ([82f621f](https://github.com/laurigates/mcu-tinkering-lab/commit/82f621fe70f5623eea98f7dad84f322730185651))

## [0.1.6](https://github.com/laurigates/mcu-tinkering-lab/compare/esp32cam-llm-telegram-v0.1.5...esp32cam-llm-telegram-v0.1.6) (2026-09-13)


### Bug Fixes

* **ci:** decouple OTA asset names from web-flasher names, per-project MQTT notify ([#558](https://github.com/laurigates/mcu-tinkering-lab/issues/558)) ([752df04](https://github.com/laurigates/mcu-tinkering-lab/commit/752df046e1a71e7fc3128443f0229ecf72b2380c))

## [0.1.5](https://github.com/laurigates/mcu-tinkering-lab/compare/esp32cam-llm-telegram-v0.1.4...esp32cam-llm-telegram-v0.1.5) (2026-08-22)


### Miscellaneous

* drop cargo-culted 'set positional-arguments' from justfiles ([998a9c4](https://github.com/laurigates/mcu-tinkering-lab/commit/998a9c479095bb2018e11b37af512d793dc17fa3)), closes [#410](https://github.com/laurigates/mcu-tinkering-lab/issues/410)

## [0.1.4](https://github.com/laurigates/mcu-tinkering-lab/compare/esp32cam-llm-telegram-v0.1.3...esp32cam-llm-telegram-v0.1.4) (2026-07-18)


### Miscellaneous

* **tooling:** purge dead code and fix drift ([#404](https://github.com/laurigates/mcu-tinkering-lab/issues/404)) ([a2a401d](https://github.com/laurigates/mcu-tinkering-lab/commit/a2a401d77a180cfb333c5af3fcbdb39b7acf133c))

## [0.1.3](https://github.com/laurigates/mcu-tinkering-lab/compare/esp32cam-llm-telegram-v0.1.2...esp32cam-llm-telegram-v0.1.3) (2026-07-13)


### Bug Fixes

* **build-firmware:** resolve release firmware build failures blocking web flasher deploy ([ac3cd9b](https://github.com/laurigates/mcu-tinkering-lab/commit/ac3cd9be0e7fa5f1e71064ca06916702ddbb67d2)), closes [#362](https://github.com/laurigates/mcu-tinkering-lab/issues/362)
* **llm-telegram:** resolve ESP-IDF v5.4 build errors ([eb6512a](https://github.com/laurigates/mcu-tinkering-lab/commit/eb6512a93f8d1f39bf05fb387450dc5c0662f50a))

## [0.1.2](https://github.com/laurigates/mcu-tinkering-lab/compare/esp32cam-llm-telegram-v0.1.1...esp32cam-llm-telegram-v0.1.2) (2026-07-02)


### Bug Fixes

* **auto:** apply clang-format to remaining firmware files ([#172](https://github.com/laurigates/mcu-tinkering-lab/issues/172)) ([251cc9e](https://github.com/laurigates/mcu-tinkering-lab/commit/251cc9ecac21a1db102a43ba5985d0c04631cc79))
* **auto:** apply clang-format to system_config.h and test_i2c_protocol.c ([#165](https://github.com/laurigates/mcu-tinkering-lab/issues/165)) ([40f8d36](https://github.com/laurigates/mcu-tinkering-lab/commit/40f8d369f054a6606bbeded293cf7c8053f0bddc))
* **auto:** apply clang-format to test_i2c_protocol.c ([#163](https://github.com/laurigates/mcu-tinkering-lab/issues/163)) ([2b6a688](https://github.com/laurigates/mcu-tinkering-lab/commit/2b6a6888e563ac3f5a23cc1daf6cd9f19cb75e1a))
* **camera-vision:** code-quality fixes ([#306](https://github.com/laurigates/mcu-tinkering-lab/issues/306)) ([88c61a6](https://github.com/laurigates/mcu-tinkering-lab/commit/88c61a6d6f5cd89f9fde45e9d004b62157d90ae1))
* **llm-telegram:** plug llm_client HTTP buffer leak and stale-body re-read ([#310](https://github.com/laurigates/mcu-tinkering-lab/issues/310)) ([ef80279](https://github.com/laurigates/mcu-tinkering-lab/commit/ef802799471a2e0fb4bd9981de9455360596c782))
* **robocar-simulation:** code quality and lint fixes ([#86](https://github.com/laurigates/mcu-tinkering-lab/issues/86)) ([a7a13bf](https://github.com/laurigates/mcu-tinkering-lab/commit/a7a13bfce2cd40593f1f5b0eeff85e5f1fe330ea))
* **robocar-simulation:** code quality and ruff fixes ([#68](https://github.com/laurigates/mcu-tinkering-lab/issues/68)) ([12a5b6e](https://github.com/laurigates/mcu-tinkering-lab/commit/12a5b6eb8820c50ef8581efda4d291894dbb10fe))
* **robocar-simulation:** code quality and ruff fixes ([#69](https://github.com/laurigates/mcu-tinkering-lab/issues/69)) ([c7013de](https://github.com/laurigates/mcu-tinkering-lab/commit/c7013de7d99f36be35c2d94cff390e29d4329b26))


### Miscellaneous

* release ([#359](https://github.com/laurigates/mcu-tinkering-lab/issues/359)) ([303717a](https://github.com/laurigates/mcu-tinkering-lab/commit/303717a6c2b51b7df62b846a31161e879223db9d))

## [0.1.1](https://github.com/laurigates/mcu-tinkering-lab/compare/esp32cam-llm-telegram-v0.1.0...esp32cam-llm-telegram-v0.1.1) (2026-07-02)


### Bug Fixes

* **auto:** apply clang-format to remaining firmware files ([#172](https://github.com/laurigates/mcu-tinkering-lab/issues/172)) ([251cc9e](https://github.com/laurigates/mcu-tinkering-lab/commit/251cc9ecac21a1db102a43ba5985d0c04631cc79))
* **auto:** apply clang-format to system_config.h and test_i2c_protocol.c ([#165](https://github.com/laurigates/mcu-tinkering-lab/issues/165)) ([40f8d36](https://github.com/laurigates/mcu-tinkering-lab/commit/40f8d369f054a6606bbeded293cf7c8053f0bddc))
* **auto:** apply clang-format to test_i2c_protocol.c ([#163](https://github.com/laurigates/mcu-tinkering-lab/issues/163)) ([2b6a688](https://github.com/laurigates/mcu-tinkering-lab/commit/2b6a6888e563ac3f5a23cc1daf6cd9f19cb75e1a))
* **camera-vision:** code-quality fixes ([#306](https://github.com/laurigates/mcu-tinkering-lab/issues/306)) ([88c61a6](https://github.com/laurigates/mcu-tinkering-lab/commit/88c61a6d6f5cd89f9fde45e9d004b62157d90ae1))
* **llm-telegram:** plug llm_client HTTP buffer leak and stale-body re-read ([#310](https://github.com/laurigates/mcu-tinkering-lab/issues/310)) ([ef80279](https://github.com/laurigates/mcu-tinkering-lab/commit/ef802799471a2e0fb4bd9981de9455360596c782))
* **robocar-simulation:** code quality and lint fixes ([#86](https://github.com/laurigates/mcu-tinkering-lab/issues/86)) ([a7a13bf](https://github.com/laurigates/mcu-tinkering-lab/commit/a7a13bfce2cd40593f1f5b0eeff85e5f1fe330ea))
* **robocar-simulation:** code quality and ruff fixes ([#68](https://github.com/laurigates/mcu-tinkering-lab/issues/68)) ([12a5b6e](https://github.com/laurigates/mcu-tinkering-lab/commit/12a5b6eb8820c50ef8581efda4d291894dbb10fe))
* **robocar-simulation:** code quality and ruff fixes ([#69](https://github.com/laurigates/mcu-tinkering-lab/issues/69)) ([c7013de](https://github.com/laurigates/mcu-tinkering-lab/commit/c7013de7d99f36be35c2d94cff390e29d4329b26))
