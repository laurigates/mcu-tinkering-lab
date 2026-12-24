# Changelog

## [1.1.9](https://github.com/laurigates/mcu-tinkering-lab/compare/thinkpack-finderbox-v1.1.8...thinkpack-finderbox-v1.1.9) (2026-12-24)


### Bug Fixes

* **thinkpack-finderbox:** build with the SuperMini's RC522 pins ([8b0ddf4](https://github.com/laurigates/mcu-tinkering-lab/commit/8b0ddf4e6e112f50b2e44777bc97f37c0d5efa93)), refs [#1173](https://github.com/laurigates/mcu-tinkering-lab/issues/1173)

## [1.1.8](https://github.com/laurigates/mcu-tinkering-lab/compare/thinkpack-finderbox-v1.1.7...thinkpack-finderbox-v1.1.8) (2026-12-22)


### Bug Fixes

* **thinkpack-finderbox:** leave WiFi init to the mesh ([2b15877](https://github.com/laurigates/mcu-tinkering-lab/commit/2b158775a923db4501beb0474ab53c7211bca54f))

## [1.1.7](https://github.com/laurigates/mcu-tinkering-lab/compare/thinkpack-finderbox-v1.1.6...thinkpack-finderbox-v1.1.7) (2026-11-14)


### Documentation

* **thinkpack-rc522:** stop citing the driver copy nfc-scavenger-hunt no longer has ([32a1e1a](https://github.com/laurigates/mcu-tinkering-lab/commit/32a1e1afbab544f9394c2ec4f2da09c37466572e)), closes [#1081](https://github.com/laurigates/mcu-tinkering-lab/issues/1081)
* **thinkpack:** say what is known about the AMPDU-off settings ([bab94e3](https://github.com/laurigates/mcu-tinkering-lab/commit/bab94e30e846391913bce9ad031fdb7b4d76c961)), closes [#1081](https://github.com/laurigates/mcu-tinkering-lab/issues/1081)

## [1.1.6](https://github.com/laurigates/mcu-tinkering-lab/compare/thinkpack-finderbox-v1.1.5...thinkpack-finderbox-v1.1.6) (2026-11-11)


### Bug Fixes

* **thinkpack:** give the OTA receivers a table with otadata and two app slots ([#1099](https://github.com/laurigates/mcu-tinkering-lab/issues/1099)) ([1ae6579](https://github.com/laurigates/mcu-tinkering-lab/commit/1ae65791d70fee868b0bcad32d116c466f98d42c))

## [1.1.5](https://github.com/laurigates/mcu-tinkering-lab/compare/thinkpack-finderbox-v1.1.4...thinkpack-finderbox-v1.1.5) (2026-11-10)


### Miscellaneous

* **sdkconfig:** drop unknown Kconfig symbols and gate them in pre-commit ([#1072](https://github.com/laurigates/mcu-tinkering-lab/issues/1072)) ([82f621f](https://github.com/laurigates/mcu-tinkering-lab/commit/82f621fe70f5623eea98f7dad84f322730185651))

## [1.1.4](https://github.com/laurigates/mcu-tinkering-lab/compare/thinkpack-finderbox-v1.1.3...thinkpack-finderbox-v1.1.4) (2026-10-12)


### Bug Fixes

* **ci:** cap led_strip, fix melody-train and simulation Python versions ([#733](https://github.com/laurigates/mcu-tinkering-lab/issues/733)) ([16c99a4](https://github.com/laurigates/mcu-tinkering-lab/commit/16c99a4e78342cf6216c483623fe5b855b100163))

## [1.1.3](https://github.com/laurigates/mcu-tinkering-lab/compare/thinkpack-finderbox-v1.1.2...thinkpack-finderbox-v1.1.3) (2026-09-13)


### Bug Fixes

* **ci:** decouple OTA asset names from web-flasher names, per-project MQTT notify ([#558](https://github.com/laurigates/mcu-tinkering-lab/issues/558)) ([752df04](https://github.com/laurigates/mcu-tinkering-lab/commit/752df046e1a71e7fc3128443f0229ecf72b2380c))

## [1.1.2](https://github.com/laurigates/mcu-tinkering-lab/compare/thinkpack-finderbox-v1.1.1...thinkpack-finderbox-v1.1.2) (2026-08-22)


### Miscellaneous

* drop cargo-culted 'set positional-arguments' from justfiles ([998a9c4](https://github.com/laurigates/mcu-tinkering-lab/commit/998a9c479095bb2018e11b37af512d793dc17fa3)), closes [#410](https://github.com/laurigates/mcu-tinkering-lab/issues/410)

## [1.1.1](https://github.com/laurigates/mcu-tinkering-lab/compare/thinkpack-finderbox-v1.1.0...thinkpack-finderbox-v1.1.1) (2026-07-13)


### Bug Fixes

* **thinkpack-mesh:** resolve build failures in shared mesh component and consumers ([69f5b92](https://github.com/laurigates/mcu-tinkering-lab/commit/69f5b92ecbf48b59a97abb9fcd7bdae0b3849d89))

## [1.1.0](https://github.com/laurigates/mcu-tinkering-lab/compare/thinkpack-finderbox-v1.0.0...thinkpack-finderbox-v1.1.0) (2026-07-02)


### Features

* **thinkpack:** PR D — Finderbox standalone firmware + RC522 shared component ([#248](https://github.com/laurigates/mcu-tinkering-lab/issues/248)) ([88e6dd1](https://github.com/laurigates/mcu-tinkering-lab/commit/88e6dd1bdeab0d79dab2588941fb80b1875f5680))
* **thinkpack:** PR E — Finderbox group mode (Hot-Cold + NFC Story Sounds) ([#250](https://github.com/laurigates/mcu-tinkering-lab/issues/250)) ([bb21bb1](https://github.com/laurigates/mcu-tinkering-lab/commit/bb21bb1ce8395566aaaeed431995e1b929a1367b))
* **thinkpack:** PR F — OTA relay over ESP-NOW ([#249](https://github.com/laurigates/mcu-tinkering-lab/issues/249)) ([a034956](https://github.com/laurigates/mcu-tinkering-lab/commit/a034956db00611a040dfecf7d6ad7ae9b6841d22))
* **thinkpack:** PR G — power management + Improv WiFi + docs + CI + release-please ([#251](https://github.com/laurigates/mcu-tinkering-lab/issues/251)) ([cb2c5b4](https://github.com/laurigates/mcu-tinkering-lab/commit/cb2c5b41d957364a4d2ff1a230bb81873f7f7b8e))


### Bug Fixes

* **auto:** apply clang-format to remaining firmware files ([#172](https://github.com/laurigates/mcu-tinkering-lab/issues/172)) ([251cc9e](https://github.com/laurigates/mcu-tinkering-lab/commit/251cc9ecac21a1db102a43ba5985d0c04631cc79))
* **auto:** apply clang-format to system_config.h and test_i2c_protocol.c ([#165](https://github.com/laurigates/mcu-tinkering-lab/issues/165)) ([40f8d36](https://github.com/laurigates/mcu-tinkering-lab/commit/40f8d369f054a6606bbeded293cf7c8053f0bddc))
* **auto:** apply clang-format to test_i2c_protocol.c ([#163](https://github.com/laurigates/mcu-tinkering-lab/issues/163)) ([2b6a688](https://github.com/laurigates/mcu-tinkering-lab/commit/2b6a6888e563ac3f5a23cc1daf6cd9f19cb75e1a))
* **robocar-simulation:** code quality and lint fixes ([#86](https://github.com/laurigates/mcu-tinkering-lab/issues/86)) ([a7a13bf](https://github.com/laurigates/mcu-tinkering-lab/commit/a7a13bfce2cd40593f1f5b0eeff85e5f1fe330ea))
* **robocar-simulation:** code quality and ruff fixes ([#68](https://github.com/laurigates/mcu-tinkering-lab/issues/68)) ([12a5b6e](https://github.com/laurigates/mcu-tinkering-lab/commit/12a5b6eb8820c50ef8581efda4d291894dbb10fe))
* **robocar-simulation:** code quality and ruff fixes ([#69](https://github.com/laurigates/mcu-tinkering-lab/issues/69)) ([c7013de](https://github.com/laurigates/mcu-tinkering-lab/commit/c7013de7d99f36be35c2d94cff390e29d4329b26))


### Miscellaneous

* release ([#359](https://github.com/laurigates/mcu-tinkering-lab/issues/359)) ([303717a](https://github.com/laurigates/mcu-tinkering-lab/commit/303717a6c2b51b7df62b846a31161e879223db9d))

## 1.0.0 (2026-07-02)


### Features

* **thinkpack:** PR D — Finderbox standalone firmware + RC522 shared component ([#248](https://github.com/laurigates/mcu-tinkering-lab/issues/248)) ([88e6dd1](https://github.com/laurigates/mcu-tinkering-lab/commit/88e6dd1bdeab0d79dab2588941fb80b1875f5680))
* **thinkpack:** PR E — Finderbox group mode (Hot-Cold + NFC Story Sounds) ([#250](https://github.com/laurigates/mcu-tinkering-lab/issues/250)) ([bb21bb1](https://github.com/laurigates/mcu-tinkering-lab/commit/bb21bb1ce8395566aaaeed431995e1b929a1367b))
* **thinkpack:** PR F — OTA relay over ESP-NOW ([#249](https://github.com/laurigates/mcu-tinkering-lab/issues/249)) ([a034956](https://github.com/laurigates/mcu-tinkering-lab/commit/a034956db00611a040dfecf7d6ad7ae9b6841d22))
* **thinkpack:** PR G — power management + Improv WiFi + docs + CI + release-please ([#251](https://github.com/laurigates/mcu-tinkering-lab/issues/251)) ([cb2c5b4](https://github.com/laurigates/mcu-tinkering-lab/commit/cb2c5b41d957364a4d2ff1a230bb81873f7f7b8e))


### Bug Fixes

* **auto:** apply clang-format to remaining firmware files ([#172](https://github.com/laurigates/mcu-tinkering-lab/issues/172)) ([251cc9e](https://github.com/laurigates/mcu-tinkering-lab/commit/251cc9ecac21a1db102a43ba5985d0c04631cc79))
* **auto:** apply clang-format to system_config.h and test_i2c_protocol.c ([#165](https://github.com/laurigates/mcu-tinkering-lab/issues/165)) ([40f8d36](https://github.com/laurigates/mcu-tinkering-lab/commit/40f8d369f054a6606bbeded293cf7c8053f0bddc))
* **auto:** apply clang-format to test_i2c_protocol.c ([#163](https://github.com/laurigates/mcu-tinkering-lab/issues/163)) ([2b6a688](https://github.com/laurigates/mcu-tinkering-lab/commit/2b6a6888e563ac3f5a23cc1daf6cd9f19cb75e1a))
* **robocar-simulation:** code quality and lint fixes ([#86](https://github.com/laurigates/mcu-tinkering-lab/issues/86)) ([a7a13bf](https://github.com/laurigates/mcu-tinkering-lab/commit/a7a13bfce2cd40593f1f5b0eeff85e5f1fe330ea))
* **robocar-simulation:** code quality and ruff fixes ([#68](https://github.com/laurigates/mcu-tinkering-lab/issues/68)) ([12a5b6e](https://github.com/laurigates/mcu-tinkering-lab/commit/12a5b6eb8820c50ef8581efda4d291894dbb10fe))
* **robocar-simulation:** code quality and ruff fixes ([#69](https://github.com/laurigates/mcu-tinkering-lab/issues/69)) ([c7013de](https://github.com/laurigates/mcu-tinkering-lab/commit/c7013de7d99f36be35c2d94cff390e29d4329b26))
