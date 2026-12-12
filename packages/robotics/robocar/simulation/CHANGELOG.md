# Changelog

## [0.2.9](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-simulation-v0.2.8...robocar-simulation-v0.2.9) (2026-12-12)


### Documentation

* record [#1189](https://github.com/laurigates/mcu-tinkering-lab/issues/1189)'s deletion in ADR-036, PRD-003 and the testing rule ([7f9bbc6](https://github.com/laurigates/mcu-tinkering-lab/commit/7f9bbc6eeb08af7563ca118ed4790783aef081ec))
* **sim:** cite plant.yaml, not the legacy robot_config.yaml ([6c8b4ce](https://github.com/laurigates/mcu-tinkering-lab/commit/6c8b4ce576c8dee57b1c6ea7b1cbedfcb3749d02))

## [0.2.8](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-simulation-v0.2.7...robocar-simulation-v0.2.8) (2026-12-06)


### Bug Fixes

* **deps:** update dependency ty to v0.0.115 ([#1392](https://github.com/laurigates/mcu-tinkering-lab/issues/1392)) ([5d17e6b](https://github.com/laurigates/mcu-tinkering-lab/commit/5d17e6b28641c5e8ebd24d5a9341718d861321b7))

## [0.2.7](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-simulation-v0.2.6...robocar-simulation-v0.2.7) (2026-12-03)


### Miscellaneous

* **deps:** lock file maintenance ([#1367](https://github.com/laurigates/mcu-tinkering-lab/issues/1367)) ([bfac8e5](https://github.com/laurigates/mcu-tinkering-lab/commit/bfac8e5b268a330c04de639c8ca6b31054b14461))

## [0.2.6](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-simulation-v0.2.5...robocar-simulation-v0.2.6) (2026-11-30)


### Features

* **sim:** move between scenarios from the trace viewer's header ([#1362](https://github.com/laurigates/mcu-tinkering-lab/issues/1362)) ([7e42c33](https://github.com/laurigates/mcu-tinkering-lab/commit/7e42c331b390ad716067b6af8f682fdb791f8e4a))

## [0.2.5](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-simulation-v0.2.4...robocar-simulation-v0.2.5) (2026-11-29)


### Features

* **sim:** add an optional ceiling to the arena ([3c1842c](https://github.com/laurigates/mcu-tinkering-lab/commit/3c1842cbd443e8871ca01d8dac49bf34398f8cb0))
* **sim:** add an optional ground past the arena's floor ([4a78ea4](https://github.com/laurigates/mcu-tinkering-lab/commit/4a78ea47d6c56d847d71b15d90201c3ea7ca4af9))
* **sim:** draw the plant's surfaces in the trace viewer ([9f2bbc7](https://github.com/laurigates/mcu-tinkering-lab/commit/9f2bbc723f73e021833c150a355f04c5302ecc10))
* **sim:** give arena surfaces patterns and grain ([fb6a958](https://github.com/laurigates/mcu-tinkering-lab/commit/fb6a958ac72c782faeb51488398d8689f3658243))
* **sim:** model the robocar as four-wheel skid-steer, two motors per channel ([3881832](https://github.com/laurigates/mcu-tinkering-lab/commit/38818327c762066d50abbd5b704abf4aba9c9c89))
* **sim:** turn the skid-steer turn scrub on at its derived 0.02 N·m ([f385dbe](https://github.com/laurigates/mcu-tinkering-lab/commit/f385dbebf88c648ef8d104284ad3feb3b7978c04))


### Bug Fixes

* **deps:** update all non-major dependencies ([#1348](https://github.com/laurigates/mcu-tinkering-lab/issues/1348)) ([66939f5](https://github.com/laurigates/mcu-tinkering-lab/commit/66939f54c7f3c4a2ae3047d90e3a6d0970537d2c))
* **deps:** update dependency ty to v0.0.111 ([#1349](https://github.com/laurigates/mcu-tinkering-lab/issues/1349)) ([dc71403](https://github.com/laurigates/mcu-tinkering-lab/commit/dc71403d11e0a3f60027cdc285809fc18244d415))

## [0.2.4](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-simulation-v0.2.3...robocar-simulation-v0.2.4) (2026-11-29)


### Features

* **sim:** render the head camera's luma thumbnail from the plant ([154151d](https://github.com/laurigates/mcu-tinkering-lab/commit/154151df4b2d710eabe9b8e81986103c1c08fd2e))
* **sim:** render the planner frame in colour ([2ccbd72](https://github.com/laurigates/mcu-tinkering-lab/commit/2ccbd72f808a2a81eb7ec1e6d91ff6582690c7fc))
* **sim:** render the planner's QVGA frame as a JPEG ([89a0a95](https://github.com/laurigates/mcu-tinkering-lab/commit/89a0a9552d856a11ca0cf63d55c1b1b97c4011f0))


### Bug Fixes

* **robocar:** end a timed rotate short of its angle; extract gemini_request.c ([#1344](https://github.com/laurigates/mcu-tinkering-lab/issues/1344)) ([7b80635](https://github.com/laurigates/mcu-tinkering-lab/commit/7b80635d717826c140343252440dfaab0b03a2b0))

## [0.2.3](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-simulation-v0.2.2...robocar-simulation-v0.2.3) (2026-11-28)


### Features

* **sim:** read the plant's sensors at a given pose ([23913bf](https://github.com/laurigates/mcu-tinkering-lab/commit/23913bf65b5e07d7a81aaca4ce9caa993d0f3a46))
* **sim:** replace the Genesis viewer with a behaviour-twin trace viewer ([a3ae8cf](https://github.com/laurigates/mcu-tinkering-lab/commit/a3ae8cf6dbfbf764328e6578ad09bd0fa07179cb)), closes [#1189](https://github.com/laurigates/mcu-tinkering-lab/issues/1189)
* **sim:** show the head camera's view in the trace viewer ([492ebf8](https://github.com/laurigates/mcu-tinkering-lab/commit/492ebf843d9143841c4b6aa74b59e6a92592a002))

## [0.2.2](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-simulation-v0.2.1...robocar-simulation-v0.2.2) (2026-11-25)


### Bug Fixes

* **deps:** update all non-major dependencies ([#1228](https://github.com/laurigates/mcu-tinkering-lab/issues/1228)) ([eeabacb](https://github.com/laurigates/mcu-tinkering-lab/commit/eeabacb7685350d55a6103cc90047c245f934774))

## [0.2.1](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-simulation-v0.2.0...robocar-simulation-v0.2.1) (2026-11-20)


### Bug Fixes

* **deps:** update all non-major dependencies ([#1206](https://github.com/laurigates/mcu-tinkering-lab/issues/1206)) ([7d07269](https://github.com/laurigates/mcu-tinkering-lab/commit/7d07269a2ef55bee6df7e9708db3a4a4f02fe446))

## [0.2.0](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-simulation-v0.1.13...robocar-simulation-v0.2.0) (2026-11-14)


### ⚠ BREAKING CHANGES

* **robocar-simulation:** modules are imported as `robocar_sim.<name>`, not as top-level names from src/. The WebSocket and serial bridge, the AI command processor and the WiFi and OTA models are gone, and main.py no longer takes --serial, --no-bridge or --demo-only. The legacy demo and visualiser need `uv sync --extra viz`.

### Features

* **robocar-simulation:** cut the simulation to the robocar_sim plant library ([f84c09c](https://github.com/laurigates/mcu-tinkering-lab/commit/f84c09cc9d0768d669a47e3c31685464af4aa5fd))

## [0.1.13](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-simulation-v0.1.12...robocar-simulation-v0.1.13) (2026-11-14)


### Bug Fixes

* **docs:** repair broken links and dead Kconfig snippets, and check both ([#1154](https://github.com/laurigates/mcu-tinkering-lab/issues/1154)) ([e54965d](https://github.com/laurigates/mcu-tinkering-lab/commit/e54965dbab14754b826f297f6b5b4ab2bb772c34))

## [0.1.12](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-simulation-v0.1.11...robocar-simulation-v0.1.12) (2026-11-09)


### Bug Fixes

* **auto:** resolve CI failure in Build Python Simulation ([b2eadf9](https://github.com/laurigates/mcu-tinkering-lab/commit/b2eadf980fc7f871bfa078d9481c03d4e92a108f))
* **robocar-simulation:** sync uv.lock with the 0.1.11 release ([#1038](https://github.com/laurigates/mcu-tinkering-lab/issues/1038)) ([b2eadf9](https://github.com/laurigates/mcu-tinkering-lab/commit/b2eadf980fc7f871bfa078d9481c03d4e92a108f))

## [0.1.11](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-simulation-v0.1.10...robocar-simulation-v0.1.11) (2026-11-09)


### Features

* **kicad:** query and cache JLCPCB part data per LCSC number ([#975](https://github.com/laurigates/mcu-tinkering-lab/issues/975)) ([9cc2e5c](https://github.com/laurigates/mcu-tinkering-lab/commit/9cc2e5c5dd0325362cae51f252e46aa0c171def1))


### Bug Fixes

* **deps:** pin dependency torch to ==2.15.0 ([#983](https://github.com/laurigates/mcu-tinkering-lab/issues/983)) ([7965242](https://github.com/laurigates/mcu-tinkering-lab/commit/796524295131f10c3fbdb5154583102805583438))
* **deps:** update all non-major dependencies ([#1013](https://github.com/laurigates/mcu-tinkering-lab/issues/1013)) ([674ed04](https://github.com/laurigates/mcu-tinkering-lab/commit/674ed04bbe8fe4b103a9beec6b76a96f617e44a1))
* **deps:** update all non-major dependencies ([#984](https://github.com/laurigates/mcu-tinkering-lab/issues/984)) ([d723342](https://github.com/laurigates/mcu-tinkering-lab/commit/d7233423923ad30c6c007446c4caf5547dc2c9c3))
* **simulation:** pin Python 3.12 so CI's uv sync stops picking 3.14 ([#974](https://github.com/laurigates/mcu-tinkering-lab/issues/974)) ([3ca7af8](https://github.com/laurigates/mcu-tinkering-lab/commit/3ca7af82a46c49e4a1c66ede89f5dd9af1ff1bfd))


### Miscellaneous

* **deps:** lock file maintenance; rename ty unresolved-import rule ([#993](https://github.com/laurigates/mcu-tinkering-lab/issues/993)) ([5618c3e](https://github.com/laurigates/mcu-tinkering-lab/commit/5618c3e25f9dc12d1c7ec997c18f69a2ae96b035))

## [0.1.10](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-simulation-v0.1.9...robocar-simulation-v0.1.10) (2026-11-01)


### Bug Fixes

* **robocar-simulation:** lift moviepy's pillow&lt;12 cap with a uv override ([8fbcfd4](https://github.com/laurigates/mcu-tinkering-lab/commit/8fbcfd43a8a14d394db785002f034d44b6b3af01))

## [0.1.9](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-simulation-v0.1.8...robocar-simulation-v0.1.9) (2026-11-01)


### Bug Fixes

* **deps:** update all non-major dependencies ([#892](https://github.com/laurigates/mcu-tinkering-lab/issues/892)) ([ea3870d](https://github.com/laurigates/mcu-tinkering-lab/commit/ea3870d9141b394d3f291504687e428c9a7aa21d))
* **deps:** update dependency pillow to v13 [security] ([#894](https://github.com/laurigates/mcu-tinkering-lab/issues/894)) ([2265110](https://github.com/laurigates/mcu-tinkering-lab/commit/2265110f7bad415878a847d30d2f8b77fa72c92c))
* **deps:** update non-major dependencies, keeping melody-train torch paired with torchvision ([#915](https://github.com/laurigates/mcu-tinkering-lab/issues/915)) ([7546117](https://github.com/laurigates/mcu-tinkering-lab/commit/75461174866dcd28960fe5364a23dd5a6b4ec1ff))

## [0.1.8](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-simulation-v0.1.7...robocar-simulation-v0.1.8) (2026-10-21)


### Bug Fixes

* **robocar-sim:** hold Pillow below 12 in requirements.txt and Renovate ([d4d200b](https://github.com/laurigates/mcu-tinkering-lab/commit/d4d200bc5f2b1b04e38fd2a5118106e5098e0b4f)), closes [#732](https://github.com/laurigates/mcu-tinkering-lab/issues/732)

## [0.1.7](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-simulation-v0.1.6...robocar-simulation-v0.1.7) (2026-10-12)


### Bug Fixes

* **ci:** cap led_strip, fix melody-train and simulation Python versions ([#733](https://github.com/laurigates/mcu-tinkering-lab/issues/733)) ([16c99a4](https://github.com/laurigates/mcu-tinkering-lab/commit/16c99a4e78342cf6216c483623fe5b855b100163))
* **deps:** pin dependencies ([#610](https://github.com/laurigates/mcu-tinkering-lab/issues/610)) ([6901032](https://github.com/laurigates/mcu-tinkering-lab/commit/69010321faddf5613abe22a52681786acd1cf830))
* **deps:** update all non-major dependencies ([#611](https://github.com/laurigates/mcu-tinkering-lab/issues/611)) ([cdedb5c](https://github.com/laurigates/mcu-tinkering-lab/commit/cdedb5cfb755e382f64895d30f301f07767aed9e))

## [0.1.6](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-simulation-v0.1.5...robocar-simulation-v0.1.6) (2026-09-13)


### Bug Fixes

* **ci:** pin ty and run it via uv so a new release can't redden every PR ([#552](https://github.com/laurigates/mcu-tinkering-lab/issues/552)) ([bac2e53](https://github.com/laurigates/mcu-tinkering-lab/commit/bac2e53d0342f7434a1ff4f12a4b5bf8312aed2a)), closes [#515](https://github.com/laurigates/mcu-tinkering-lab/issues/515)

## [0.1.5](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-simulation-v0.1.4...robocar-simulation-v0.1.5) (2026-09-10)


### Features

* **tools:** read a breakout's physical pin order from its vendor board file ([#520](https://github.com/laurigates/mcu-tinkering-lab/issues/520)) ([8bb7fed](https://github.com/laurigates/mcu-tinkering-lab/commit/8bb7fedb36e3efd0a65bee8bc62f03e89e304b7a))


### Bug Fixes

* **auto:** resolve CI failure in Test Suite ([73ae274](https://github.com/laurigates/mcu-tinkering-lab/commit/73ae2742fb4e3f0baff8dca8db4aff0f24bdfeff))
* **auto:** resolve CI failure in Test Suite ([6b3af20](https://github.com/laurigates/mcu-tinkering-lab/commit/6b3af209a8c27a6a36c81ba711b65ea401f1180e))
* **robocar-simulation:** ignore the torch.jit.script FutureWarning genesis raises at import ([#522](https://github.com/laurigates/mcu-tinkering-lab/issues/522)) ([73ae274](https://github.com/laurigates/mcu-tinkering-lab/commit/73ae2742fb4e3f0baff8dca8db4aff0f24bdfeff))
* **robocar-simulation:** suppress ty false positive on the Genesis scene guard ([#516](https://github.com/laurigates/mcu-tinkering-lab/issues/516)) ([6b3af20](https://github.com/laurigates/mcu-tinkering-lab/commit/6b3af209a8c27a6a36c81ba711b65ea401f1180e))

## [0.1.4](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-simulation-v0.1.3...robocar-simulation-v0.1.4) (2026-07-17)


### Bug Fixes

* **robocar-simulation:** repair physics model, GUI threading, and update drivers ([#401](https://github.com/laurigates/mcu-tinkering-lab/issues/401)) ([256dfa0](https://github.com/laurigates/mcu-tinkering-lab/commit/256dfa06993db93f330ab299d2c27f53f74e1f19))

## [0.1.3](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-simulation-v0.1.2...robocar-simulation-v0.1.3) (2026-07-13)


### Bug Fixes

* **robocar-sim:** close ty local/CI parity gap and fix real type errors ([d72ced9](https://github.com/laurigates/mcu-tinkering-lab/commit/d72ced90a76867e99eba6519c1432e0ba30a5df6)), closes [#369](https://github.com/laurigates/mcu-tinkering-lab/issues/369)


### Performance Improvements

* **robocar-sim:** make Genesis/torch import lazy in genesis_visualizer ([#368](https://github.com/laurigates/mcu-tinkering-lab/issues/368)) ([1ae7c11](https://github.com/laurigates/mcu-tinkering-lab/commit/1ae7c11ff8ce8be2309f1cc848200806a15b475b))

## [0.1.2](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-simulation-v0.1.1...robocar-simulation-v0.1.2) (2026-07-02)


### Bug Fixes

* **auto:** apply clang-format to remaining firmware files ([#172](https://github.com/laurigates/mcu-tinkering-lab/issues/172)) ([251cc9e](https://github.com/laurigates/mcu-tinkering-lab/commit/251cc9ecac21a1db102a43ba5985d0c04631cc79))
* **auto:** apply clang-format to system_config.h and test_i2c_protocol.c ([#165](https://github.com/laurigates/mcu-tinkering-lab/issues/165)) ([40f8d36](https://github.com/laurigates/mcu-tinkering-lab/commit/40f8d369f054a6606bbeded293cf7c8053f0bddc))
* **auto:** apply clang-format to test_i2c_protocol.c ([#163](https://github.com/laurigates/mcu-tinkering-lab/issues/163)) ([2b6a688](https://github.com/laurigates/mcu-tinkering-lab/commit/2b6a6888e563ac3f5a23cc1daf6cd9f19cb75e1a))
* **ci:** use GitHub API for PR reminder file list + tighten README titles ([#238](https://github.com/laurigates/mcu-tinkering-lab/issues/238)) ([8c2e6a7](https://github.com/laurigates/mcu-tinkering-lab/commit/8c2e6a7deafeea770bd253971b64cecbdda8fa14))
* **robocar-simulation:** code quality and lint fixes ([#86](https://github.com/laurigates/mcu-tinkering-lab/issues/86)) ([a7a13bf](https://github.com/laurigates/mcu-tinkering-lab/commit/a7a13bfce2cd40593f1f5b0eeff85e5f1fe330ea))
* **robocar-simulation:** code quality and ruff fixes ([#68](https://github.com/laurigates/mcu-tinkering-lab/issues/68)) ([12a5b6e](https://github.com/laurigates/mcu-tinkering-lab/commit/12a5b6eb8820c50ef8581efda4d291894dbb10fe))
* **robocar-simulation:** code quality and ruff fixes ([#69](https://github.com/laurigates/mcu-tinkering-lab/issues/69)) ([c7013de](https://github.com/laurigates/mcu-tinkering-lab/commit/c7013de7d99f36be35c2d94cff390e29d4329b26))
* **simulation:** code-quality fixes ([#302](https://github.com/laurigates/mcu-tinkering-lab/issues/302)) ([1b4a6e1](https://github.com/laurigates/mcu-tinkering-lab/commit/1b4a6e10e0b5f37fd4c682cadc2292b0dbab252b))
* **simulation:** declare trail_line attribute to satisfy ty ([#348](https://github.com/laurigates/mcu-tinkering-lab/issues/348)) ([c033672](https://github.com/laurigates/mcu-tinkering-lab/commit/c033672d1b02ebf97547c7417229ce9ac3aa57e6))


### Miscellaneous

* release ([#359](https://github.com/laurigates/mcu-tinkering-lab/issues/359)) ([303717a](https://github.com/laurigates/mcu-tinkering-lab/commit/303717a6c2b51b7df62b846a31161e879223db9d))

## [0.1.1](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-simulation-v0.1.0...robocar-simulation-v0.1.1) (2026-07-02)


### Bug Fixes

* **auto:** apply clang-format to remaining firmware files ([#172](https://github.com/laurigates/mcu-tinkering-lab/issues/172)) ([251cc9e](https://github.com/laurigates/mcu-tinkering-lab/commit/251cc9ecac21a1db102a43ba5985d0c04631cc79))
* **auto:** apply clang-format to system_config.h and test_i2c_protocol.c ([#165](https://github.com/laurigates/mcu-tinkering-lab/issues/165)) ([40f8d36](https://github.com/laurigates/mcu-tinkering-lab/commit/40f8d369f054a6606bbeded293cf7c8053f0bddc))
* **auto:** apply clang-format to test_i2c_protocol.c ([#163](https://github.com/laurigates/mcu-tinkering-lab/issues/163)) ([2b6a688](https://github.com/laurigates/mcu-tinkering-lab/commit/2b6a6888e563ac3f5a23cc1daf6cd9f19cb75e1a))
* **ci:** use GitHub API for PR reminder file list + tighten README titles ([#238](https://github.com/laurigates/mcu-tinkering-lab/issues/238)) ([8c2e6a7](https://github.com/laurigates/mcu-tinkering-lab/commit/8c2e6a7deafeea770bd253971b64cecbdda8fa14))
* **robocar-simulation:** code quality and lint fixes ([#86](https://github.com/laurigates/mcu-tinkering-lab/issues/86)) ([a7a13bf](https://github.com/laurigates/mcu-tinkering-lab/commit/a7a13bfce2cd40593f1f5b0eeff85e5f1fe330ea))
* **robocar-simulation:** code quality and ruff fixes ([#68](https://github.com/laurigates/mcu-tinkering-lab/issues/68)) ([12a5b6e](https://github.com/laurigates/mcu-tinkering-lab/commit/12a5b6eb8820c50ef8581efda4d291894dbb10fe))
* **robocar-simulation:** code quality and ruff fixes ([#69](https://github.com/laurigates/mcu-tinkering-lab/issues/69)) ([c7013de](https://github.com/laurigates/mcu-tinkering-lab/commit/c7013de7d99f36be35c2d94cff390e29d4329b26))
* **simulation:** code-quality fixes ([#302](https://github.com/laurigates/mcu-tinkering-lab/issues/302)) ([1b4a6e1](https://github.com/laurigates/mcu-tinkering-lab/commit/1b4a6e10e0b5f37fd4c682cadc2292b0dbab252b))
* **simulation:** declare trail_line attribute to satisfy ty ([#348](https://github.com/laurigates/mcu-tinkering-lab/issues/348)) ([c033672](https://github.com/laurigates/mcu-tinkering-lab/commit/c033672d1b02ebf97547c7417229ce9ac3aa57e6))
