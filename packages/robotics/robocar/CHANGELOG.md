# Changelog

## [0.2.44](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-v0.2.43...robocar-v0.2.44) (2026-12-27)


### Features

* **robocar:** use and store told facts in conversations ([#1470](https://github.com/laurigates/mcu-tinkering-lab/issues/1470)) ([f143f0f](https://github.com/laurigates/mcu-tinkering-lab/commit/f143f0fea32c0cb976a504fe97d6b1537dc41d63))

## [0.2.43](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-v0.2.42...robocar-v0.2.43) (2026-12-24)


### Features

* **robocar:** raise the volume with the room's noise ([#1461](https://github.com/laurigates/mcu-tinkering-lab/issues/1461)) ([1d94d4f](https://github.com/laurigates/mcu-tinkering-lab/commit/1d94d4f153161c2e7e90d90ea036ff2ac53c580f)), refs [#966](https://github.com/laurigates/mcu-tinkering-lab/issues/966)


### Documentation

* **robocar-twin:** record phases 3 and 4 and the QEMU check ([d8d7196](https://github.com/laurigates/mcu-tinkering-lab/commit/d8d71968ab15408686f4efb53db76c51f80887ff)), refs [#982](https://github.com/laurigates/mcu-tinkering-lab/issues/982)

## [0.2.42](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-v0.2.41...robocar-v0.2.42) (2026-12-22)


### Features

* **robocar:** add an opt-in log of the tasks using core 1 ([c2978f9](https://github.com/laurigates/mcu-tinkering-lab/commit/c2978f997b2972934c3ac1d0365ece60eb3256ac)), closes [#1346](https://github.com/laurigates/mcu-tinkering-lab/issues/1346)
* **robocar:** dev OTA, log over MQTT, several WiFi networks and OLED views ([#1434](https://github.com/laurigates/mcu-tinkering-lab/issues/1434)) ([d8af99a](https://github.com/laurigates/mcu-tinkering-lab/commit/d8af99af9940aa44cc66f374618d1c8b18632299))
* **robocar:** store facts people tell Teuvo (ADR-047 step 1) ([#1441](https://github.com/laurigates/mcu-tinkering-lab/issues/1441)) ([385aad8](https://github.com/laurigates/mcu-tinkering-lab/commit/385aad838a27715b3964a1623a241bb678869eb0))


### Bug Fixes

* **robocar:** end a stalled TTS stream after 10 s ([07e0234](https://github.com/laurigates/mcu-tinkering-lab/commit/07e0234f654aa1438c01a88ca8ceca91d4f70bb6)), closes [#1353](https://github.com/laurigates/mcu-tinkering-lab/issues/1353)
* **robocar:** read the mic through a capture task and a PSRAM ring ([cce3dd8](https://github.com/laurigates/mcu-tinkering-lab/commit/cce3dd8eea15d9824fcc0e09adf6b892537d0f81)), closes [#1346](https://github.com/laurigates/mcu-tinkering-lab/issues/1346)
* **robocar:** revise the carrier boards before their first order ([#1442](https://github.com/laurigates/mcu-tinkering-lab/issues/1442)) ([44585ca](https://github.com/laurigates/mcu-tinkering-lab/commit/44585caf0d4533ac7f198606dd639979db842a94))
* **robocar:** silence the start cue at the mic's DC level ([1bc137f](https://github.com/laurigates/mcu-tinkering-lab/commit/1bc137f88c66a7d635f702b016a381515908ca1e)), closes [#1292](https://github.com/laurigates/mcu-tinkering-lab/issues/1292)


### Documentation

* **robocar:** describe the mic ring, capture stamps and TTS stall limit ([d3de28d](https://github.com/laurigates/mcu-tinkering-lab/commit/d3de28d104cefa6731e9aa39aaf0f97ffdfd7e0e))

## [0.2.41](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-v0.2.40...robocar-v0.2.41) (2026-12-13)


### Bug Fixes

* **robocar:** re-source the pack FETs and charger BAT caps for r2 ([#1419](https://github.com/laurigates/mcu-tinkering-lab/issues/1419)) ([6984c6b](https://github.com/laurigates/mcu-tinkering-lab/commit/6984c6b1d646a3c2f94e6096c331d70dd226a269)), closes [#1315](https://github.com/laurigates/mcu-tinkering-lab/issues/1315)

## [0.2.40](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-v0.2.39...robocar-v0.2.40) (2026-12-12)


### Features

* **robocar:** report Live mode and session counts on robocar/status ([f928a8d](https://github.com/laurigates/mcu-tinkering-lab/commit/f928a8dad1a84ebb8937c0756da30cc068e0e951))
* **tools:** per-design wall floor and schematic router fixes ([#1414](https://github.com/laurigates/mcu-tinkering-lab/issues/1414)) ([5686249](https://github.com/laurigates/mcu-tinkering-lab/commit/56862494f16524c0588ee1a4fbcd90fec56b4803))


### Bug Fixes

* **robocar:** gate the listener and run voice turns in the twin on the firmware cores ([#1416](https://github.com/laurigates/mcu-tinkering-lab/issues/1416)) ([3a7f614](https://github.com/laurigates/mcu-tinkering-lab/commit/3a7f614396c4d1e1f444f8de0b676f7c0a492c08))
* **robocar:** refuse a PSRAM-stack task until the Gemini key is loaded ([8ff3500](https://github.com/laurigates/mcu-tinkering-lab/commit/8ff3500d7046ad9b5f4f5f17e37dbe29fdf8f613))


### Documentation

* **robocar:** say an OV5640 module needs its driver turned back on ([7e6bfb5](https://github.com/laurigates/mcu-tinkering-lab/commit/7e6bfb59a88adcdac9d66b1afd4fcd078cfb633f))
* **robocar:** send the build guide's secrets to NVS, not credentials.h ([c3381da](https://github.com/laurigates/mcu-tinkering-lab/commit/c3381da943b7f3a12b504a4b924bbe8940445d8f)), closes [#1353](https://github.com/laurigates/mcu-tinkering-lab/issues/1353)

## [0.2.39](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-v0.2.38...robocar-v0.2.39) (2026-12-06)


### Documentation

* **robocar:** build bench images on a main that carries the latest release ([#1403](https://github.com/laurigates/mcu-tinkering-lab/issues/1403)) ([3d94c51](https://github.com/laurigates/mcu-tinkering-lab/commit/3d94c512e47bd1df6c6085996a3b28683884306a))

## [0.2.38](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-v0.2.37...robocar-v0.2.38) (2026-12-06)


### Features

* **robocar:** attention state, shared context and Live body tools ([#1400](https://github.com/laurigates/mcu-tinkering-lab/issues/1400)) ([f822522](https://github.com/laurigates/mcu-tinkering-lab/commit/f8225224dca0ffd4189309cebea707ecb791d585))


### Performance Improvements

* **robocar:** move large static buffers to PSRAM ([#1376](https://github.com/laurigates/mcu-tinkering-lab/issues/1376)) ([fef20f6](https://github.com/laurigates/mcu-tinkering-lab/commit/fef20f689abe12c8cc6ec9cc7a81fda2e9892f7b))
* **robocar:** put three task stacks in PSRAM ([#1377](https://github.com/laurigates/mcu-tinkering-lab/issues/1377)) ([28c9029](https://github.com/laurigates/mcu-tinkering-lab/commit/28c90294929585e091740c745aa0507e6bfe27bc))

## [0.2.37](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-v0.2.36...robocar-v0.2.37) (2026-12-05)


### Features

* **robocar:** put the spoken self-report behind a feature flag, off ([#1381](https://github.com/laurigates/mcu-tinkering-lab/issues/1381)) ([dacd5c0](https://github.com/laurigates/mcu-tinkering-lab/commit/dacd5c0b270b71ee9c7c8fae919144ef372b132e))


### Bug Fixes

* **robocar:** tell the planner the front range is not measured yet ([2a539c2](https://github.com/laurigates/mcu-tinkering-lab/commit/2a539c2fb7f551e6bf4845a79c3e51fe778c10ee))


### Performance Improvements

* **robocar:** drop the MQTT log queue and task that had no producer ([49181c5](https://github.com/laurigates/mcu-tinkering-lab/commit/49181c588ed431bc04fe49a58702bf63b8789917))


### Documentation

* **robocar:** name the TB6612FNG datasheet revision behind each rating ([875baff](https://github.com/laurigates/mcu-tinkering-lab/commit/875baff666e214856aa62ff920837a2309b2522b))

## [0.2.36](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-v0.2.35...robocar-v0.2.36) (2026-12-05)


### Documentation

* **robocar:** bench notes on OTA-boot resets and speaking to the robot with say ([#1382](https://github.com/laurigates/mcu-tinkering-lab/issues/1382)) ([fdda1d4](https://github.com/laurigates/mcu-tinkering-lab/commit/fdda1d49d0780270870533ae16a7a892591f4d6c))

## [0.2.35](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-v0.2.34...robocar-v0.2.35) (2026-12-04)


### Features

* **robocar:** banter with toys by default ([#1384](https://github.com/laurigates/mcu-tinkering-lab/issues/1384)) ([01a9dc0](https://github.com/laurigates/mcu-tinkering-lab/commit/01a9dc02edf8c0ef9a5e28763f9deb8134842894))
* **robocar:** Gemini model ids as flags with a fall back to the build's ([#1387](https://github.com/laurigates/mcu-tinkering-lab/issues/1387)) ([c5b618a](https://github.com/laurigates/mcu-tinkering-lab/commit/c5b618a31fa943d9ad0905972062a44d85ffb733))
* **robocar:** greet toys in view behind the toy-greetings flag ([5cc000b](https://github.com/laurigates/mcu-tinkering-lab/commit/5cc000ba6749c9215114caca7f64c97b40f85e56)), closes [#1380](https://github.com/laurigates/mcu-tinkering-lab/issues/1380)
* **robocar:** tunables as feature flags with Kconfig defaults ([78a785e](https://github.com/laurigates/mcu-tinkering-lab/commit/78a785e9f450ac9573fd8732564fcb5b837ebc24))

## [0.2.34](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-v0.2.33...robocar-v0.2.34) (2026-12-03)


### Bug Fixes

* **robocar:** make Gemini Live sessions open and hear whole words ([#1378](https://github.com/laurigates/mcu-tinkering-lab/issues/1378)) ([d2080cc](https://github.com/laurigates/mcu-tinkering-lab/commit/d2080ccf8cc122a12e1792eaef0e9f531fcd8d38))

## [0.2.33](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-v0.2.32...robocar-v0.2.33) (2026-12-03)


### Features

* **robocar:** remote feature flags over OFREP from flagd ([#1374](https://github.com/laurigates/mcu-tinkering-lab/issues/1374)) ([a843018](https://github.com/laurigates/mcu-tinkering-lab/commit/a843018da967de4effdc9bab78369005156c9a38))


### Miscellaneous

* **deps:** lock file maintenance ([#1367](https://github.com/laurigates/mcu-tinkering-lab/issues/1367)) ([bfac8e5](https://github.com/laurigates/mcu-tinkering-lab/commit/bfac8e5b268a330c04de639c8ca6b31054b14461))

## [0.2.32](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-v0.2.31...robocar-v0.2.32) (2026-12-02)


### Features

* **robocar:** open Gemini Live sessions by default ([862fc43](https://github.com/laurigates/mcu-tinkering-lab/commit/862fc435faddd9f4fec819bd3bca326406844a22))

## [0.2.31](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-v0.2.30...robocar-v0.2.31) (2026-11-29)


### Features

* **robocar:** log internal and DMA heap every 15 s ([b7eb291](https://github.com/laurigates/mcu-tinkering-lab/commit/b7eb2917eebeea0748d47563e92a11bae3b4a265)), closes [#1312](https://github.com/laurigates/mcu-tinkering-lab/issues/1312)
* **robocar:** send Gemini requests only within an attended window ([#1352](https://github.com/laurigates/mcu-tinkering-lab/issues/1352)) ([4f4203c](https://github.com/laurigates/mcu-tinkering-lab/commit/4f4203c24bbd271a82e4032a78ae08f2bf796f75))
* **robocar:** switch the pack monitor on per robot in NVS ([#1351](https://github.com/laurigates/mcu-tinkering-lab/issues/1351)) ([f2f605b](https://github.com/laurigates/mcu-tinkering-lab/commit/f2f605bfe5905395f38371e1ffabae6db6325f14))
* **robocar:** turn in place before a drive with a heading; time turns at 110 deg/s ([d3ca7b3](https://github.com/laurigates/mcu-tinkering-lab/commit/d3ca7b3adc48b1886317cca0f11227793ae63718))


### Performance Improvements

* **robocar:** free about 26 kB of internal RAM through sdkconfig ([119f997](https://github.com/laurigates/mcu-tinkering-lab/commit/119f99788e1838bd655b03ea3951ec4028dce0b0)), closes [#1312](https://github.com/laurigates/mcu-tinkering-lab/issues/1312)


### Documentation

* **robocar:** count four motors, two per driver channel, in the current budget ([990d779](https://github.com/laurigates/mcu-tinkering-lab/commit/990d779e35083e2b6efc645d52bd9ecba0c30cd8))
* **robocar:** describe NVS provisioning instead of credentials.h ([ae8cb23](https://github.com/laurigates/mcu-tinkering-lab/commit/ae8cb23c7a1aa82f75f0a73034d1dc5dd6c916c3))
* **robocar:** draw the VL53L4CD cliff sensors in the schematic ([53fb24d](https://github.com/laurigates/mcu-tinkering-lab/commit/53fb24d477642bec973d761acb0f5ccaf0715146))

## [0.2.30](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-v0.2.29...robocar-v0.2.30) (2026-11-29)


### Bug Fixes

* **robocar:** allocate WiFi and lwIP buffers in PSRAM ([#1337](https://github.com/laurigates/mcu-tinkering-lab/issues/1337)) ([41e24b0](https://github.com/laurigates/mcu-tinkering-lab/commit/41e24b00781a56f6df1221cbf652dc4b78c764ac)), closes [#1312](https://github.com/laurigates/mcu-tinkering-lab/issues/1312)
* **robocar:** end a timed rotate short of its angle; extract gemini_request.c ([#1344](https://github.com/laurigates/mcu-tinkering-lab/issues/1344)) ([7b80635](https://github.com/laurigates/mcu-tinkering-lab/commit/7b80635d717826c140343252440dfaab0b03a2b0))


### Documentation

* **adr:** record phase 2 of the twin's rendered frames ([0961d6a](https://github.com/laurigates/mcu-tinkering-lab/commit/0961d6a6d8f1d1c576741d08a9f8ffb06b1ac986))

## [0.2.29](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-v0.2.28...robocar-v0.2.29) (2026-11-28)


### Features

* **robocar:** pursue the active quest in the planner prompt ([00b0455](https://github.com/laurigates/mcu-tinkering-lab/commit/00b045586798992cd42a34878afb09b048062e18))


### Bug Fixes

* **robocar:** park for an OTA only on a real front reading ([32b7ca1](https://github.com/laurigates/mcu-tinkering-lab/commit/32b7ca124683e3ac6454390c0690fc9388e6f92b)), closes [#1300](https://github.com/laurigates/mcu-tinkering-lab/issues/1300)
* **robocar:** read the servo position under the servo lock ([711d6da](https://github.com/laurigates/mcu-tinkering-lab/commit/711d6da1c9e664c351cbf36eec97f24e42c8f0bc)), closes [#1300](https://github.com/laurigates/mcu-tinkering-lab/issues/1300)
* **robocar:** register the OTA check-now subscription when MQTT comes up late ([7ef13fe](https://github.com/laurigates/mcu-tinkering-lab/commit/7ef13fe8605eb7312bc99e51fed386184b3772de)), closes [#1300](https://github.com/laurigates/mcu-tinkering-lab/issues/1300)
* **robocar:** use software AES so TLS records need no internal DMA memory ([#1325](https://github.com/laurigates/mcu-tinkering-lab/issues/1325)) ([a4a19b3](https://github.com/laurigates/mcu-tinkering-lab/commit/a4a19b326c0272eb9e21edbdfcd4150ed8ddf8a0)), closes [#1312](https://github.com/laurigates/mcu-tinkering-lab/issues/1312)

## [0.2.28](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-v0.2.27...robocar-v0.2.28) (2026-11-27)


### Bug Fixes

* **robocar:** release the rangefinder holds 3 cm above the threshold ([2c779f6](https://github.com/laurigates/mcu-tinkering-lab/commit/2c779f60c0c3779b86b1dcc4a74124a4c6282fdf)), closes [#1312](https://github.com/laurigates/mcu-tinkering-lab/issues/1312)

## [0.2.27](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-v0.2.26...robocar-v0.2.27) (2026-11-27)


### Features

* **robocar:** real-time conversation over the Gemini Live API ([#1318](https://github.com/laurigates/mcu-tinkering-lab/issues/1318)) ([4b16bfd](https://github.com/laurigates/mcu-tinkering-lab/commit/4b16bfdc06c8afe30c505184eb4abf0c3c497ba5)), closes [#619](https://github.com/laurigates/mcu-tinkering-lab/issues/619)
* **robocar:** store the MQTT broker URI in NVS with `mqtt broker` ([27c1000](https://github.com/laurigates/mcu-tinkering-lab/commit/27c10000fa06e5179666d1adab0989d7ffd480d0)), closes [#1312](https://github.com/laurigates/mcu-tinkering-lab/issues/1312)


### Bug Fixes

* **robocar:** charger relayout, pre-fab review fixes, damping capacitor and charge LED for the socketed carrier ([#1301](https://github.com/laurigates/mcu-tinkering-lab/issues/1301)) ([91f91fd](https://github.com/laurigates/mcu-tinkering-lab/commit/91f91fdd1900cd3b32d95ff6b3c617f0f7fce6fe))
* **robocar:** refuse to reinstall an OTA version that rolled back ([c9fa6af](https://github.com/laurigates/mcu-tinkering-lab/commit/c9fa6af910477a1bd3e22cd802120a88078ae70f)), closes [#1312](https://github.com/laurigates/mcu-tinkering-lab/issues/1312)


### Documentation

* **robocar:** ask for filled and capped vias at quote time ([#1308](https://github.com/laurigates/mcu-tinkering-lab/issues/1308)) ([e8ef64e](https://github.com/laurigates/mcu-tinkering-lab/commit/e8ef64e2686f884ac2a484a686c38a04f7d25aab))
* **robocar:** plug the balance lead in before charging ([#1306](https://github.com/laurigates/mcu-tinkering-lab/issues/1306)) ([ce8dc43](https://github.com/laurigates/mcu-tinkering-lab/commit/ce8dc4334536c23120a88496ade87fd0a251ba8f))


### Miscellaneous

* **robocar:** re-stamp the socketed carrier with KiCad 10.0.6 ([#1287](https://github.com/laurigates/mcu-tinkering-lab/issues/1287)) ([b75e65e](https://github.com/laurigates/mcu-tinkering-lab/commit/b75e65e3a934f83175ed780b8119906fe4bbaefd))

## [0.2.26](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-v0.2.25...robocar-v0.2.26) (2026-11-25)


### Features

* **carriers:** ADR-038 power design: pack cutoff firmware, switch and latch, 2S USB charger ([#1282](https://github.com/laurigates/mcu-tinkering-lab/issues/1282)) ([1632776](https://github.com/laurigates/mcu-tinkering-lab/commit/1632776a1cdd2adc9870987cdde6ba7127183354))
* **robocar:** lay out the switch, latch and charger; heads on their own PCB ([#1288](https://github.com/laurigates/mcu-tinkering-lab/issues/1288)) ([a0ef0bb](https://github.com/laurigates/mcu-tinkering-lab/commit/a0ef0bb72c1e89f5e798de71fa53e978a077b886)), closes [#1289](https://github.com/laurigates/mcu-tinkering-lab/issues/1289)


### Bug Fixes

* **robocar:** do not send hands-free clips with too little speech ([8ca644a](https://github.com/laurigates/mcu-tinkering-lab/commit/8ca644a25e512c99daf2e90f00008ceea7a7fca3)), closes [#949](https://github.com/laurigates/mcu-tinkering-lab/issues/949)
* **robocar:** keep a rangefinder hold through a failed read, and flag the boot range invalid ([78f7c86](https://github.com/laurigates/mcu-tinkering-lab/commit/78f7c8637f12e361be7f46eee111f5962b297162)), closes [#1185](https://github.com/laurigates/mcu-tinkering-lab/issues/1185) [#1187](https://github.com/laurigates/mcu-tinkering-lab/issues/1187)
* **robocar:** keep crash event strings alive until the render reads them ([d7f9fd2](https://github.com/laurigates/mcu-tinkering-lab/commit/d7f9fd273186a81f7a85a52fc6b12d02ad89f803)), closes [#1174](https://github.com/laurigates/mcu-tinkering-lab/issues/1174)
* **robocar:** retry a failed first OTA check and start MQTT before OTA ([5aeab77](https://github.com/laurigates/mcu-tinkering-lab/commit/5aeab776997f604e67426a17fbd59723dd697019)), closes [#1126](https://github.com/laurigates/mcu-tinkering-lab/issues/1126) [#1054](https://github.com/laurigates/mcu-tinkering-lab/issues/1054)
* **robocar:** tell voice turns they cannot act, and what the body is doing ([d18fc64](https://github.com/laurigates/mcu-tinkering-lab/commit/d18fc645f6abf2ee4ce028108e7427dde118e042)), closes [#947](https://github.com/laurigates/mcu-tinkering-lab/issues/947)

## [0.2.25](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-v0.2.24...robocar-v0.2.25) (2026-11-20)


### Miscellaneous

* **robocar:** add an interactive play mode to the Gemini Live probe ([#1210](https://github.com/laurigates/mcu-tinkering-lab/issues/1210)) ([1d28faa](https://github.com/laurigates/mcu-tinkering-lab/commit/1d28faa990a5370529628d3e407c401acf38aa03))
* **robocar:** commit both carriers' .kicad_pro in KiCad 10's saved form ([#1226](https://github.com/laurigates/mcu-tinkering-lab/issues/1226)) ([fda6790](https://github.com/laurigates/mcu-tinkering-lab/commit/fda6790a420d20374a43b8501ff084705c5460be))

## [0.2.24](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-v0.2.23...robocar-v0.2.24) (2026-11-14)


### Bug Fixes

* **robocar:** treat a cut Improv packet as dead after 5 s of silence ([#1161](https://github.com/laurigates/mcu-tinkering-lab/issues/1161)) ([09c13a8](https://github.com/laurigates/mcu-tinkering-lab/commit/09c13a83b235232684862df718dfc36f1fdc418d)), closes [#1103](https://github.com/laurigates/mcu-tinkering-lab/issues/1103)

## [0.2.23](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.2.22...robocar-unified-v0.2.23) (2026-11-12)


### Features

* **robocar-unified:** add motors standby and exercise console commands ([#1112](https://github.com/laurigates/mcu-tinkering-lab/issues/1112)) ([321da7f](https://github.com/laurigates/mcu-tinkering-lab/commit/321da7ff26ab6527ccf9a8e356ff20afca6033c5)), closes [#944](https://github.com/laurigates/mcu-tinkering-lab/issues/944)


### Bug Fixes

* **robocar-unified:** create the MQTT client at boot so OTA's subscription lands ([#1115](https://github.com/laurigates/mcu-tinkering-lab/issues/1115)) ([335b798](https://github.com/laurigates/mcu-tinkering-lab/commit/335b7985caea4e94822b0bc791c2b03c672e9a6f)), closes [#1054](https://github.com/laurigates/mcu-tinkering-lab/issues/1054)
* **robocar-unified:** run the first OTA check 15 s after the task starts ([#1116](https://github.com/laurigates/mcu-tinkering-lab/issues/1116)) ([7b7220a](https://github.com/laurigates/mcu-tinkering-lab/commit/7b7220acbb2104aa36d56282449bd2b533b53b7b)), closes [#1055](https://github.com/laurigates/mcu-tinkering-lab/issues/1055)
* **robocar-unified:** serialise servo writes against servo off ([#1117](https://github.com/laurigates/mcu-tinkering-lab/issues/1117)) ([b576572](https://github.com/laurigates/mcu-tinkering-lab/commit/b57657228efbac09ed3be4be8b00f87eee6caad0)), closes [#1058](https://github.com/laurigates/mcu-tinkering-lab/issues/1058)

## [0.2.22](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.2.21...robocar-unified-v0.2.22) (2026-11-11)


### Bug Fixes

* **lint:** put ruff's select and fixable under [lint], and fix what they report ([3b40b1f](https://github.com/laurigates/mcu-tinkering-lab/commit/3b40b1f6c952143299b8a5ae077fee65ef70f5ae)), closes [#761](https://github.com/laurigates/mcu-tinkering-lab/issues/761)
* **robocar-unified:** keep Improv packets out of console lines across link edges ([#1097](https://github.com/laurigates/mcu-tinkering-lab/issues/1097)) ([7d03674](https://github.com/laurigates/mcu-tinkering-lab/commit/7d03674e04f9ad16b2914b80f9ab074abb071b52))


### Miscellaneous

* **lint:** enforce E501 at 100 columns for strings and comments ([#1106](https://github.com/laurigates/mcu-tinkering-lab/issues/1106)) ([f4ab392](https://github.com/laurigates/mcu-tinkering-lab/commit/f4ab3926f5117c38945057e4d6c69e6e272059e1))

## [0.2.21](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.2.20...robocar-unified-v0.2.21) (2026-11-10)


### Bug Fixes

* **improv-wifi:** speak the Improv Serial protocol ESP Web Tools speaks ([#1075](https://github.com/laurigates/mcu-tinkering-lab/issues/1075)) ([4f97647](https://github.com/laurigates/mcu-tinkering-lab/commit/4f97647b0ab240d253f9cd1ff541c2f59427c3f3))

## [0.2.20](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.2.19...robocar-unified-v0.2.20) (2026-11-09)


### Features

* **cadstd:** shared dimension standard for printed parts (ADR-035) ([#1052](https://github.com/laurigates/mcu-tinkering-lab/issues/1052)) ([703fd19](https://github.com/laurigates/mcu-tinkering-lab/commit/703fd19be6da6be2dae0caaca419bf60c505c46c))

## [0.2.19](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.2.18...robocar-unified-v0.2.19) (2026-11-09)


### Features

* **kicad:** gate module sockets on silkscreen orientation marks ([#1022](https://github.com/laurigates/mcu-tinkering-lab/issues/1022)) ([9c456b3](https://github.com/laurigates/mcu-tinkering-lab/commit/9c456b3d81a507c916a1a458b1107a223b2b1174))
* **kicad:** put the commit on the fab silkscreen and in the file names ([f33f01f](https://github.com/laurigates/mcu-tinkering-lab/commit/f33f01f02d63921389684cb4b035c4340dfaa30a))


### Bug Fixes

* **kicad:** keep a dirty fab's silk text as wide as a clean one ([5580784](https://github.com/laurigates/mcu-tinkering-lab/commit/5580784ef605e38239ce2aec6c476c0311012cf6))


### Documentation

* **carrier-pcb:** check each cart line's commit against the hand-off CSV ([0a829bd](https://github.com/laurigates/mcu-tinkering-lab/commit/0a829bdb528d1876969fe86e4e2d025305c33a60))

## [0.2.18](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.2.17...robocar-unified-v0.2.18) (2026-11-09)


### Features

* **glitchtip:** connect Claude Code to GlitchTip's built-in MCP server ([#1023](https://github.com/laurigates/mcu-tinkering-lab/issues/1023)) ([0513d69](https://github.com/laurigates/mcu-tinkering-lab/commit/0513d691c08c13b5a23d1a7155a2d2cb8f880794))
* **robocar-twin:** behaviour twin phase 1 — planner_cycle_core and scenario harness ([#980](https://github.com/laurigates/mcu-tinkering-lab/issues/980)) ([1f2fe2d](https://github.com/laurigates/mcu-tinkering-lab/commit/1f2fe2dcb1f7b997e7ee20aac6bba60fafc9224a))
* **robocar-unified:** announce an update, offer a postpone, park, then install ([#999](https://github.com/laurigates/mcu-tinkering-lab/issues/999)) ([a3ed82e](https://github.com/laurigates/mcu-tinkering-lab/commit/a3ed82e27037e2563cffa8fe8e20cee7db8167cf))
* **robocar-unified:** cliff reflex from front and rear floor sensors ([#1031](https://github.com/laurigates/mcu-tinkering-lab/issues/1031)) ([b5ebc1f](https://github.com/laurigates/mcu-tinkering-lab/commit/b5ebc1f168c3806fe2deb318dcb9a137d33d3e0b))
* **robocar-unified:** compile-time boot default for the cliff reflex ([#1034](https://github.com/laurigates/mcu-tinkering-lab/issues/1034)) ([0cfdd70](https://github.com/laurigates/mcu-tinkering-lab/commit/0cfdd70211410bbb78bcbf45f94540ae1640fc9e))
* **robocar-unified:** flash only a verified build, of any commit or release ([#1032](https://github.com/laurigates/mcu-tinkering-lab/issues/1032)) ([3013e59](https://github.com/laurigates/mcu-tinkering-lab/commit/3013e5966c5ea07885939cf7239bd0d8de31a5de))
* **robocar-unified:** give the planner the rangefinder readings ([#1035](https://github.com/laurigates/mcu-tinkering-lab/issues/1035)) ([bf410da](https://github.com/laurigates/mcu-tinkering-lab/commit/bf410dadb3f27f9843579a2206f7122ed63c3f5c))
* **robocar-unified:** idle gaze in the executor, with an idle command ([#954](https://github.com/laurigates/mcu-tinkering-lab/issues/954)) ([4496cbe](https://github.com/laurigates/mcu-tinkering-lab/commit/4496cbea1d008c8b7b4f0c9c6fe3db7b57a165b2))
* **robocar-unified:** key the scene gates' references by head pose ([#953](https://github.com/laurigates/mcu-tinkering-lab/issues/953)) ([ae929e2](https://github.com/laurigates/mcu-tinkering-lab/commit/ae929e2c6b98e4d7b614a977231be17d081cda46))
* **robocar-unified:** let the planner write notes to GlitchTip ([#1021](https://github.com/laurigates/mcu-tinkering-lab/issues/1021)) ([0d4cc6d](https://github.com/laurigates/mcu-tinkering-lab/commit/0d4cc6dec769aa6d5586b0b4aebd1fde6a1beaea))
* **robocar-unified:** log version, build and reset reason at boot ([#986](https://github.com/laurigates/mcu-tinkering-lab/issues/986)) ([f5db9c4](https://github.com/laurigates/mcu-tinkering-lab/commit/f5db9c45789e73fef323532d1f1fc7ec59110f37))
* **robocar-unified:** measure the Gemini Live API; move TTS tooling to gemini-3.8-flash-tts ([#994](https://github.com/laurigates/mcu-tinkering-lab/issues/994)) ([a4bb898](https://github.com/laurigates/mcu-tinkering-lab/commit/a4bb898c387a17183bca83280f03397f3882da82))
* **robocar-unified:** play prebuilt sound clips — horn, aoogah, bell, boing ([#1000](https://github.com/laurigates/mcu-tinkering-lab/issues/1000)) ([05e3e65](https://github.com/laurigates/mcu-tinkering-lab/commit/05e3e6563ce2503d231b5bbc8216bafea67c80a5))
* **robocar-unified:** ramp motor PWM up instead of stepping to it ([#987](https://github.com/laurigates/mcu-tinkering-lab/issues/987)) ([91fd820](https://github.com/laurigates/mcu-tinkering-lab/commit/91fd820e74292b5653a20b5c77536440c94e9831))
* **robocar-unified:** report unplanned resets to GlitchTip over MQTT ([9a23367](https://github.com/laurigates/mcu-tinkering-lab/commit/9a233670c711fc51c537c737c541662f62607484))
* **robocar-unified:** say BLIND on the voice line when no frame has decoded ([#703](https://github.com/laurigates/mcu-tinkering-lab/issues/703)) ([abf4726](https://github.com/laurigates/mcu-tinkering-lab/commit/abf47264068272f3d73ac474b3c7730f1770196d))
* **robocar-unified:** send panic core dumps to GlitchTip as crash events ([#1019](https://github.com/laurigates/mcu-tinkering-lab/issues/1019)) ([d9e333a](https://github.com/laurigates/mcu-tinkering-lab/commit/d9e333a2f949b07e481b90bf015ae76f59f88045))
* **robocar-unified:** show a status screen on the OLED ([#940](https://github.com/laurigates/mcu-tinkering-lab/issues/940)) ([500c428](https://github.com/laurigates/mcu-tinkering-lab/commit/500c428a06d41924d2fd5ec4021786ccdc0b891d))


### Bug Fixes

* **deps:** update all non-major dependencies ([#984](https://github.com/laurigates/mcu-tinkering-lab/issues/984)) ([d723342](https://github.com/laurigates/mcu-tinkering-lab/commit/d7233423923ad30c6c007446c4caf5547dc2c9c3))
* **robocar-unified:** boot at 30% volume ([#965](https://github.com/laurigates/mcu-tinkering-lab/issues/965)) ([9a4ea0b](https://github.com/laurigates/mcu-tinkering-lab/commit/9a4ea0ba9d6d71dc9d43c6a7905872c20c2c83da))
* **robocar-unified:** count a look-only track goal as not moving ([#958](https://github.com/laurigates/mcu-tinkering-lab/issues/958)) ([a9695aa](https://github.com/laurigates/mcu-tinkering-lab/commit/a9695aa78c4e30ac7de5084e763d00f5904ceb47))
* **robocar-unified:** don't re-announce status when the key is first accepted ([#945](https://github.com/laurigates/mcu-tinkering-lab/issues/945)) ([ad56ffe](https://github.com/laurigates/mcu-tinkering-lab/commit/ad56ffe094ff1d62dc78d5be1d40bacd2d35e49a))
* **robocar-unified:** keep the head servos' own noise out of the ambient gate ([#989](https://github.com/laurigates/mcu-tinkering-lab/issues/989)) ([691f973](https://github.com/laurigates/mcu-tinkering-lab/commit/691f97382d8e68cbfe4d433b7a47ef86a8031cbf))
* **robocar-unified:** let the robot back out of an obstacle reflex ([#1030](https://github.com/laurigates/mcu-tinkering-lab/issues/1030)) ([7c48913](https://github.com/laurigates/mcu-tinkering-lab/commit/7c489132c45dfe3c8cd70ca0f1edf8aa3d55e66e)), closes [#1026](https://github.com/laurigates/mcu-tinkering-lab/issues/1026)
* **robocar-unified:** mirror the pan servo, which is mounted reversed ([#961](https://github.com/laurigates/mcu-tinkering-lab/issues/961)) ([25f6816](https://github.com/laurigates/mcu-tinkering-lab/commit/25f6816f5db6984cb8e16af8eecc0b9a6258a785))
* **robocar-unified:** raise the FreeRTOS timer task stack to 4096 ([#939](https://github.com/laurigates/mcu-tinkering-lab/issues/939)) ([61aa6a9](https://github.com/laurigates/mcu-tinkering-lab/commit/61aa6a99d309fe29930018be1e633a709c9162cb))
* **robocar-unified:** reverse on a drive goal past ±90 degrees ([#1028](https://github.com/laurigates/mcu-tinkering-lab/issues/1028)) ([975a2d9](https://github.com/laurigates/mcu-tinkering-lab/commit/975a2d98ab4b06c5042aff1b838d8f576d0deeb5)), closes [#1025](https://github.com/laurigates/mcu-tinkering-lab/issues/1025)
* **robocar-unified:** run the I2C bus at 100 kHz so the RCWL-1601s answer ([#941](https://github.com/laurigates/mcu-tinkering-lab/issues/941)) ([f25eb9e](https://github.com/laurigates/mcu-tinkering-lab/commit/f25eb9e6d74a90f353692bc54c3f88570536fbbb))
* **robocar-unified:** speak only the last text part of a voice reply ([#950](https://github.com/laurigates/mcu-tinkering-lab/issues/950)) ([457cf99](https://github.com/laurigates/mcu-tinkering-lab/commit/457cf99d9f87d5df3d6a9271ac12d8c906777db3))
* **robocar-unified:** stop "strange noise" remarks about speech ([#946](https://github.com/laurigates/mcu-tinkering-lab/issues/946)) ([fba90df](https://github.com/laurigates/mcu-tinkering-lab/commit/fba90dfb3d49b95b4359ccc748eb8f119edf38bb))
* **robocar-unified:** TTS model migration, prompt sizing, Gemini key and WiFi resilience ([#935](https://github.com/laurigates/mcu-tinkering-lab/issues/935)) ([da627a6](https://github.com/laurigates/mcu-tinkering-lab/commit/da627a69c0d7d0ac41177881892f09d9a0c5a13f))


### Documentation

* correct claims the new sensor reference pages contradicted ([#1007](https://github.com/laurigates/mcu-tinkering-lab/issues/1007)) ([9e20faa](https://github.com/laurigates/mcu-tinkering-lab/commit/9e20faaf1bb135552ad5f8d47f15eead1bdba112))
* **robocar-unified:** add the GlitchTip error-reporting guide ([42e0796](https://github.com/laurigates/mcu-tinkering-lab/commit/42e0796844b4c86dc5ae636cfe247b2319d0de61))
* **robocar-unified:** bench control over MQTT, and a `cmd` recipe ([c00a186](https://github.com/laurigates/mcu-tinkering-lab/commit/c00a186d0c1dea2507cabf1198c524c9c7daf7f4))
* **robocar-unified:** bench control over MQTT, and a cmd recipe ([#964](https://github.com/laurigates/mcu-tinkering-lab/issues/964)) ([c00a186](https://github.com/laurigates/mcu-tinkering-lab/commit/c00a186d0c1dea2507cabf1198c524c9c7daf7f4))
* **robocar-unified:** correct the mbedTLS allocator comment in gemini_http.c ([#996](https://github.com/laurigates/mcu-tinkering-lab/issues/996)) ([68bfcd3](https://github.com/laurigates/mcu-tinkering-lab/commit/68bfcd3340489aec987c0199d490ce0c17015898))
* **robocar-unified:** drop stale ESP32-CAM references in camera and MQTT logger ([#1011](https://github.com/laurigates/mcu-tinkering-lab/issues/1011)) ([0083fc8](https://github.com/laurigates/mcu-tinkering-lab/commit/0083fc8ef5e23916701313052836d566913ecd38))
* **robocar-unified:** move subsystem notes out of CLAUDE.md into docs/firmware ([#938](https://github.com/laurigates/mcu-tinkering-lab/issues/938)) ([b98cbf6](https://github.com/laurigates/mcu-tinkering-lab/commit/b98cbf68613c34fb6608ec9aab2752cf505d760c))
* **robocar-unified:** record three bench findings from 2026-11-04/05 ([#952](https://github.com/laurigates/mcu-tinkering-lab/issues/952)) ([16e3405](https://github.com/laurigates/mcu-tinkering-lab/commit/16e3405b713a34dcba899dc1aef76c75d36e7e54))
* **robocar-unified:** reset reasons on J15, BROWNOUT with the detector off ([#998](https://github.com/laurigates/mcu-tinkering-lab/issues/998)) ([1e3dc5b](https://github.com/laurigates/mcu-tinkering-lab/commit/1e3dc5bd8e05ab5292985e19b019de1dcf53deb4))
* **robocar-unified:** say a look-only track still turns in place to re-centre ([65eed0b](https://github.com/laurigates/mcu-tinkering-lab/commit/65eed0b2844cd47d189c587b5383cb9d59e94eac)), closes [#958](https://github.com/laurigates/mcu-tinkering-lab/issues/958)


### Miscellaneous

* **deps:** lock file maintenance; rename ty unresolved-import rule ([#993](https://github.com/laurigates/mcu-tinkering-lab/issues/993)) ([5618c3e](https://github.com/laurigates/mcu-tinkering-lab/commit/5618c3e25f9dc12d1c7ec997c18f69a2ae96b035))

## [0.2.17](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.2.16...robocar-unified-v0.2.17) (2026-11-03)


### Features

* **mechanism:** animate the clash sweep and check between gate poses ([d0f9223](https://github.com/laurigates/mcu-tinkering-lab/commit/d0f92236de0424e9bde0f8c176e6e0cfb3c41992))
* **mechanism:** write the clash sweep as AV1 video instead of a GIF ([6caee65](https://github.com/laurigates/mcu-tinkering-lab/commit/6caee653a94ad43930bcf10c546c9dbcaa4b2252))
* **robocar-unified:** fit the TCA9548A clone on the carrier ([6a4dde3](https://github.com/laurigates/mcu-tinkering-lab/commit/6a4dde3f7e16eb1d0c4ed8bb7389ea1c5838fefd))


### Documentation

* **robocar-unified:** add clash-sweep animations for print/ and the other four entries ([7e26c32](https://github.com/laurigates/mcu-tinkering-lab/commit/7e26c32c3e7d2ce15266d4db11aad928d769e91d))
* **robocar-unified:** add the workhorse pan-tilt clash-sweep animation ([4fe5b11](https://github.com/laurigates/mcu-tinkering-lab/commit/4fe5b1188a8669334d606f9e7c2908f9b04754e4))
* **robocar-unified:** replace the print/ and teuvo-face sweep GIFs with AV1 video ([ece3486](https://github.com/laurigates/mcu-tinkering-lab/commit/ece34867e0117c354e40930b2905fc441b87582c))
* **robocar-unified:** replace the snapfit and wildcard sweep GIFs with AV1 video ([423795b](https://github.com/laurigates/mcu-tinkering-lab/commit/423795ba76632b42ef118904e07782840cb1b570))
* **robocar-unified:** replace the workhorse and gimbal sweep GIFs with AV1 video ([bbc6d7a](https://github.com/laurigates/mcu-tinkering-lab/commit/bbc6d7ad96838b1bea9570f213eeaaf0e93e92d7))

## [0.2.16](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.2.15...robocar-unified-v0.2.16) (2026-11-01)


### Bug Fixes

* **deps:** update all non-major dependencies ([#892](https://github.com/laurigates/mcu-tinkering-lab/issues/892)) ([ea3870d](https://github.com/laurigates/mcu-tinkering-lab/commit/ea3870d9141b394d3f291504687e428c9a7aa21d))
* **kicad:** enforce JLCPCB's silkscreen rules (1.0 mm text, 0.15 mm off pads) ([#877](https://github.com/laurigates/mcu-tinkering-lab/issues/877)) ([6ae892e](https://github.com/laurigates/mcu-tinkering-lab/commit/6ae892e647795a67e26f4c171969bd885b1b6e4c))

## [0.2.15](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.2.14...robocar-unified-v0.2.15) (2026-10-25)


### Features

* **enclosure:** captioned product renders with breakout look-alikes, and Fibo 2.0 photos ([#842](https://github.com/laurigates/mcu-tinkering-lab/issues/842)) ([ee435fe](https://github.com/laurigates/mcu-tinkering-lab/commit/ee435fe55b687a2d7ab104b652da3872b19d77d1))
* **mechanism:** extract the pan-tilt gates into tools/mechanism ([b0383e9](https://github.com/laurigates/mcu-tinkering-lab/commit/b0383e9451180342a3d24ae3995d725b29718286))
* **robocar-unified:** add five MG90D pan-tilt tournament entries ([2688e31](https://github.com/laurigates/mcu-tinkering-lab/commit/2688e31355e364d03663dcc141430e815ae05d7d))
* **robocar-unified:** add shared pan-tilt harness fixtures and gates ([218b16a](https://github.com/laurigates/mcu-tinkering-lab/commit/218b16ac9ee938b4e3b442af465da06b5aa99f97))
* **robocar-unified:** add VTK showcase renders for pan-tilt entries ([f79e85e](https://github.com/laurigates/mcu-tinkering-lab/commit/f79e85e53d15d25c1682eb012bfb60fccc43a9db))
* **robocar-unified:** pick the gimbal pan-tilt harness for MG90D ([19854d2](https://github.com/laurigates/mcu-tinkering-lab/commit/19854d24cc34a4b355d9575a68d4fbba6904dbd0))

## [0.2.14](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.2.13...robocar-unified-v0.2.14) (2026-10-23)


### Features

* **enclosure:** case configs for the balancebot and robocar carriers ([31a423f](https://github.com/laurigates/mcu-tinkering-lab/commit/31a423f0495682a1d73b1e7aa171093e06ff98b6))
* **enclosure:** screw-mounted board, corner-boss lid, closed cable windows ([e33ae4e](https://github.com/laurigates/mcu-tinkering-lab/commit/e33ae4e174422db0a9565706ed58b512e39540da))

## [0.2.13](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.2.12...robocar-unified-v0.2.13) (2026-10-21)


### Features

* **kicad:** add carrier-measure, layer-aware copper measurements ([#821](https://github.com/laurigates/mcu-tinkering-lab/issues/821)) ([2eba373](https://github.com/laurigates/mcu-tinkering-lab/commit/2eba37357a09f2d4e06df132a2847d46c3ab4f15))


### Bug Fixes

* **robocar-unified:** pre-order fixes to the carrier PCB ([#823](https://github.com/laurigates/mcu-tinkering-lab/issues/823)) ([9735477](https://github.com/laurigates/mcu-tinkering-lab/commit/9735477d27699487567f9ae5000655530041262a))
* **robocar-unified:** probe the MCP23017 across 0x20-0x27 when MCP23017_ADDR is silent ([8c56cd4](https://github.com/laurigates/mcu-tinkering-lab/commit/8c56cd479428a56ad9478481f0402bb69c736df1)), closes [#781](https://github.com/laurigates/mcu-tinkering-lab/issues/781)

## [0.2.12](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.2.11...robocar-unified-v0.2.12) (2026-10-19)


### Features

* **kicad:** pre-fab review tooling and layout-quality gates ([#811](https://github.com/laurigates/mcu-tinkering-lab/issues/811)) ([81f5ff7](https://github.com/laurigates/mcu-tinkering-lab/commit/81f5ff7769ac8900baf8253f9430294f43cc43b2))
* **robocar-unified:** backport the integrated carrier's pre-fab review fixes ([#812](https://github.com/laurigates/mcu-tinkering-lab/issues/812)) ([56634fd](https://github.com/laurigates/mcu-tinkering-lab/commit/56634fdd06828a18ecef2ea45e96ed3493faf64b))
* **robocar-unified:** carrier pre-order changes and three-head panel ([#802](https://github.com/laurigates/mcu-tinkering-lab/issues/802)) ([d5bfad7](https://github.com/laurigates/mcu-tinkering-lab/commit/d5bfad7b4d188be0a364b74487a97de7e515c079))
* **robocar-unified:** MCP23017 socket and GPIO mirror header on the carrier ([#803](https://github.com/laurigates/mcu-tinkering-lab/issues/803)) ([8722001](https://github.com/laurigates/mcu-tinkering-lab/commit/8722001af4771ab01487086a613760b5e704ff7e))
* **robocar-unified:** mirror the application log to UART0 on J15 ([69e8deb](https://github.com/laurigates/mcu-tinkering-lab/commit/69e8deb428520470293cfdb0024fd2f3b788d037))


### Bug Fixes

* **robocar-unified:** describe telemetry distance_cm as the release mean ([e4a6904](https://github.com/laurigates/mcu-tinkering-lab/commit/e4a6904e304eb65d132a5fc645b877c92f378f87))
* **robocar-unified:** drive the 0.91-inch OLED as 128x32, not 128x64 ([8dfb4df](https://github.com/laurigates/mcu-tinkering-lab/commit/8dfb4df2800f2ac73d5eed84238dc7f04caea600))
* **robocar-unified:** fit the head board to the 30 x 30 mm cradle ([#797](https://github.com/laurigates/mcu-tinkering-lab/issues/797)) ([01dde2c](https://github.com/laurigates/mcu-tinkering-lab/commit/01dde2c67d40aa8eb11716adb203fad8840d5d05))
* **robocar-unified:** regenerate the D6 pin row and test the lone-CR truncation guard ([15ec9b4](https://github.com/laurigates/mcu-tinkering-lab/commit/15ec9b4e8bd1874c497ece6f97ee5037762289de))
* **robocar-unified:** treat MCP23017 GPA7/GPB7 as output-only ([49c5627](https://github.com/laurigates/mcu-tinkering-lab/commit/49c5627a40af41541eb25acff2771db94d27ce31))
* **robocar-unified:** trip the obstacle reflex on a single front reading ([5fa151b](https://github.com/laurigates/mcu-tinkering-lab/commit/5fa151bb43bda3f4f05baeb6c93ccc3d9f0bb9fa))


### Documentation

* **robocar-unified:** re-render the schematic for the 128x32 OLED ([da66656](https://github.com/laurigates/mcu-tinkering-lab/commit/da66656d7a5a149efcf52f5728f96fe4465027f3))
* **robocar-unified:** regenerate pin_defs.typ and build guide for 128x32 OLED ([bd8cb43](https://github.com/laurigates/mcu-tinkering-lab/commit/bd8cb43149b232484290caedce730c1ba1c4aba5))


### Miscellaneous

* **carrier:** ignore KiCad local history folders ([#806](https://github.com/laurigates/mcu-tinkering-lab/issues/806)) ([547bf40](https://github.com/laurigates/mcu-tinkering-lab/commit/547bf40eb17c7c23f850ca31a1a8121711fd0d21))

## [0.2.11](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.2.10...robocar-unified-v0.2.11) (2026-10-15)


### Features

* **hardware:** I2C mux channel buses as a join construct ([#777](https://github.com/laurigates/mcu-tinkering-lab/issues/777)) ([4f27793](https://github.com/laurigates/mcu-tinkering-lab/commit/4f277934a5ed263dd2ce85ccddd4b52aa58a83da)), closes [#768](https://github.com/laurigates/mcu-tinkering-lab/issues/768)
* **hardware:** per-load pin mapping for [[outputs]] ([#778](https://github.com/laurigates/mcu-tinkering-lab/issues/778)) ([0f2c177](https://github.com/laurigates/mcu-tinkering-lab/commit/0f2c17747cf3f1f128874d00d77b8b0cd9123c92))
* **robocar-unified:** carrier view and schematic ([#793](https://github.com/laurigates/mcu-tinkering-lab/issues/793)) ([0964d36](https://github.com/laurigates/mcu-tinkering-lab/commit/0964d3654684ef5c0714bcb9f7ff3138594a427a))
* **robocar-unified:** combined head and main outline and placement ([#794](https://github.com/laurigates/mcu-tinkering-lab/issues/794)) ([de101d9](https://github.com/laurigates/mcu-tinkering-lab/commit/de101d93d854c342dde47ebc4962e84d388c47ca))
* **robocar-unified:** front and rear I2C rangefinders ([#790](https://github.com/laurigates/mcu-tinkering-lab/issues/790)) ([57c3c99](https://github.com/laurigates/mcu-tinkering-lab/commit/57c3c99ae241957fcf3b24a58fe060ae5dafce27))


### Bug Fixes

* **robocar-unified:** fit the head board to the 30 mm pan-tilt cradle ([#795](https://github.com/laurigates/mcu-tinkering-lab/issues/795)) ([7a7042f](https://github.com/laurigates/mcu-tinkering-lab/commit/7a7042fd95a551f5ab46cb2d439cfa64ab831426))

## [0.2.10](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.2.9...robocar-unified-v0.2.10) (2026-10-12)


### Features

* **hardware:** add the board × header × parts join, re-point generate-pin-defs ([#636](https://github.com/laurigates/mcu-tinkering-lab/issues/636)) ([a68dd55](https://github.com/laurigates/mcu-tinkering-lab/commit/a68dd5551a630ce5e3ac1c2932d91755d045591a))
* **hardware:** generate the WIRING.md pin tables from the join ([#647](https://github.com/laurigates/mcu-tinkering-lab/issues/647)) ([f540f93](https://github.com/laurigates/mcu-tinkering-lab/commit/f540f938e65d57b41ca73296eba0011478925179))
* **hardware:** generate WIRING.md's PCA9685 channel map from [[channel_nets]] ([fe517e7](https://github.com/laurigates/mcu-tinkering-lab/commit/fe517e7f86ba419bd1d9d8ff2b8c5315e4d3e1f9)), closes [#694](https://github.com/laurigates/mcu-tinkering-lab/issues/694)
* **hardware:** generate WIRING.md's PCA9685 channel map from channel_nets ([#717](https://github.com/laurigates/mcu-tinkering-lab/issues/717)) ([fe517e7](https://github.com/laurigates/mcu-tinkering-lab/commit/fe517e7f86ba419bd1d9d8ff2b8c5315e4d3e1f9))
* **hardware:** model PCA9685 channel nets in the join for pinout labels ([#695](https://github.com/laurigates/mcu-tinkering-lab/issues/695)) ([9aa9135](https://github.com/laurigates/mcu-tinkering-lab/commit/9aa91356ba634546f21fad443e6203c3173b0661))
* **hardware:** model power rails in the join and generate the WIRING power diagram ([#680](https://github.com/laurigates/mcu-tinkering-lab/issues/680)) ([214bfc7](https://github.com/laurigates/mcu-tinkering-lab/commit/214bfc7ca7d70d18ca3e7e82be4323fe1a8717c1))
* **robocar-unified:** add a workstation probe for the Gemini Live API ([#635](https://github.com/laurigates/mcu-tinkering-lab/issues/635)) ([9e588ca](https://github.com/laurigates/mcu-tinkering-lab/commit/9e588caeb5994d3db971b941b184daa9a2a0dd29))
* **robocar-unified:** boot with the voice effect disabled ([#615](https://github.com/laurigates/mcu-tinkering-lab/issues/615)) ([bd41850](https://github.com/laurigates/mcu-tinkering-lab/commit/bd4185021232f7f77c422e4c65af571447f38da5))
* **robocar-unified:** lock MQTT commands to read-only without broker credentials ([#638](https://github.com/laurigates/mcu-tinkering-lab/issues/638)) ([4f9fdcf](https://github.com/laurigates/mcu-tinkering-lab/commit/4f9fdcffb4f0de3f79f2f6898b88b37eb4dbc653))
* **robocar-unified:** ration hands-free voice turns and cap their spend ([#659](https://github.com/laurigates/mcu-tinkering-lab/issues/659)) ([00b60d0](https://github.com/laurigates/mcu-tinkering-lab/commit/00b60d0e0ba68a221a4c21e2aa7c433b0218403f))
* **robocar-unified:** trigger hands-free listening on speech, not loudness ([#622](https://github.com/laurigates/mcu-tinkering-lab/issues/622)) ([20c7217](https://github.com/laurigates/mcu-tinkering-lab/commit/20c721757bb107d017126ff14b4f2e52ee891028))
* **schematics:** draw robocar-unified's boards with their physical pin layout ([#661](https://github.com/laurigates/mcu-tinkering-lab/issues/661)) ([73cf1df](https://github.com/laurigates/mcu-tinkering-lab/commit/73cf1df1fb9b9db91ac3d4f21dbf503a5b4311ec))
* **schematics:** draw suggested bulk and decoupling capacitors for robocar-unified ([#665](https://github.com/laurigates/mcu-tinkering-lab/issues/665)) ([5acc005](https://github.com/laurigates/mcu-tinkering-lab/commit/5acc005fac6933b33319df8a02e504da881432cc))
* **schematics:** step crowded wire segments apart after routing ([#730](https://github.com/laurigates/mcu-tinkering-lab/issues/730)) ([0079f82](https://github.com/laurigates/mcu-tinkering-lab/commit/0079f820d635b242e3823460d1b11adb6ef5dd20))
* **schematics:** take robocar-unified's MCU wiring and labels from the hardware join ([#663](https://github.com/laurigates/mcu-tinkering-lab/issues/663)) ([68f4728](https://github.com/laurigates/mcu-tinkering-lab/commit/68f47282880353f994633d0748204962381f4c42))


### Bug Fixes

* **deps:** pin dependencies ([#610](https://github.com/laurigates/mcu-tinkering-lab/issues/610)) ([6901032](https://github.com/laurigates/mcu-tinkering-lab/commit/69010321faddf5613abe22a52681786acd1cf830))
* **hardware:** reject a rail on an MCU signal pad and a Mermaid-keyword part id ([#687](https://github.com/laurigates/mcu-tinkering-lab/issues/687)) ([a49f907](https://github.com/laurigates/mcu-tinkering-lab/commit/a49f90749b85a50c878ee1b4d8e7b45c70a01a74))
* **robocar-unified:** build the voice-turn request body with one copy of the clip ([#660](https://github.com/laurigates/mcu-tinkering-lab/issues/660)) ([ca56cba](https://github.com/laurigates/mcu-tinkering-lab/commit/ca56cba544067a13476cb6bc2f8691490b59ae93))
* **robocar-unified:** carry the build commit SHA in the OTA manifest ([#656](https://github.com/laurigates/mcu-tinkering-lab/issues/656)) ([9027323](https://github.com/laurigates/mcu-tinkering-lab/commit/90273231bf3b9a7647d863a919c75f4e85aac755)), closes [#627](https://github.com/laurigates/mcu-tinkering-lab/issues/627)
* **robocar-unified:** fail the scene gate closed until a frame decodes ([#700](https://github.com/laurigates/mcu-tinkering-lab/issues/700)) ([9a43e29](https://github.com/laurigates/mcu-tinkering-lab/commit/9a43e295d0bb7ec641cbe6beb6419a652ad83aec))
* **robocar-unified:** keep the triggering speech in a VAD voice turn ([#621](https://github.com/laurigates/mcu-tinkering-lab/issues/621)) ([ed22bdc](https://github.com/laurigates/mcu-tinkering-lab/commit/ed22bdcc5848778b883a86e1a5568087c0e4eddd))
* **robocar-unified:** keep the voice-turn start beep out of the ambient gate ([#652](https://github.com/laurigates/mcu-tinkering-lab/issues/652)) ([80132d8](https://github.com/laurigates/mcu-tinkering-lab/commit/80132d870ca949a98827ab8c55d8c6559cffcae0))
* **robocar-unified:** say "since you last spoke" only for a sense that compared ([#691](https://github.com/laurigates/mcu-tinkering-lab/issues/691)) ([77a1917](https://github.com/laurigates/mcu-tinkering-lab/commit/77a19174ae1f92126dd6556c51f108a24e9d823c))
* **robocar-unified:** send Improv replies over the USB console, not UART0 ([#672](https://github.com/laurigates/mcu-tinkering-lab/issues/672)) ([7712a59](https://github.com/laurigates/mcu-tinkering-lab/commit/7712a5995e85a3f4358e238631d4fd59816943c5))
* **robocar-unified:** stop the planner inventing sounds on audio-only openings ([#620](https://github.com/laurigates/mcu-tinkering-lab/issues/620)) ([911fc56](https://github.com/laurigates/mcu-tinkering-lab/commit/911fc5691eee27b1f832dc21073a7c26450eb15e))
* **schematics:** keep routed wires off power and ground tags ([#642](https://github.com/laurigates/mcu-tinkering-lab/issues/642)) ([a9c39bd](https://github.com/laurigates/mcu-tinkering-lab/commit/a9c39bde444db4d7db7a81cfec18cfc5186e2f22))
* **schematics:** keep routed wires out of text labels ([#676](https://github.com/laurigates/mcu-tinkering-lab/issues/676)) ([e7558fa](https://github.com/laurigates/mcu-tinkering-lab/commit/e7558fa8c0b50c59d0e7068312b79c5963b1bc5b)), closes [#641](https://github.com/laurigates/mcu-tinkering-lab/issues/641)


### Documentation

* **robocar-unified:** count D6/D7 as spare in the GPIO budget callouts ([#668](https://github.com/laurigates/mcu-tinkering-lab/issues/668)) ([d7a0328](https://github.com/laurigates/mcu-tinkering-lab/commit/d7a03280630efe118c900b1c283814786ccd4ff5)), closes [#645](https://github.com/laurigates/mcu-tinkering-lab/issues/645)
* **robocar-unified:** generate board pinout images for the build guide ([#667](https://github.com/laurigates/mcu-tinkering-lab/issues/667)) ([2902f3a](https://github.com/laurigates/mcu-tinkering-lab/commit/2902f3acfe9fbf495b20c21a30ddc2dab722cb18)), closes [#629](https://github.com/laurigates/mcu-tinkering-lab/issues/629)
* **robocar-unified:** put TB6612FNG and PCA9685 VCC on 3.3 V in the build guide ([#673](https://github.com/laurigates/mcu-tinkering-lab/issues/673)) ([7e388af](https://github.com/laurigates/mcu-tinkering-lab/commit/7e388afc21aaf1db0489479dd7263fe81f0bbfc6)), closes [#664](https://github.com/laurigates/mcu-tinkering-lab/issues/664)
* **schematics:** draw the onboard PDM microphone on robocar-unified ([#658](https://github.com/laurigates/mcu-tinkering-lab/issues/658)) ([0b3bf40](https://github.com/laurigates/mcu-tinkering-lab/commit/0b3bf408c814086dc322974ebbf9bea0ed8d2758))

## [0.2.9](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.2.8...robocar-unified-v0.2.9) (2026-09-26)


### Bug Fixes

* **robocar-unified:** expire the ambient latch in the score getters ([#599](https://github.com/laurigates/mcu-tinkering-lab/issues/599)) ([55dac27](https://github.com/laurigates/mcu-tinkering-lab/commit/55dac2738f8e01a15c052c7cf3020a28d60b9d46))


### Documentation

* **claude:** stop hard-coding the robocar-unified suite count ([#602](https://github.com/laurigates/mcu-tinkering-lab/issues/602)) ([b458905](https://github.com/laurigates/mcu-tinkering-lab/commit/b458905ed9f0a7e0df367f54fbbce84da0110e39))

## [0.2.8](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.2.7...robocar-unified-v0.2.8) (2026-09-24)


### Documentation

* **robocar-unified:** recompile build guide for the re-rendered schematic ([7bf5ec4](https://github.com/laurigates/mcu-tinkering-lab/commit/7bf5ec4b76ca4d0f81e50317b8ad313277370281))

## [0.2.7](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.2.6...robocar-unified-v0.2.7) (2026-09-22)


### Features

* **robocar-unified:** add host-side voice auditioning tools ([e4959c4](https://github.com/laurigates/mcu-tinkering-lab/commit/e4959c4f6db84aeaf3fda796eeb1e2eb01451622))
* **robocar-unified:** give Teuvo a metal body and the Schedar voice ([306b335](https://github.com/laurigates/mcu-tinkering-lab/commit/306b335b61c654fadd14aa881488bb1d3b15d036))

## [0.2.6](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.2.5...robocar-unified-v0.2.6) (2026-09-18)


### Bug Fixes

* **robocar:** the servo buzz is the PCA9685 frame rate — 200 Hz → 100 Hz, measured with a repaired bringup sweep ([#580](https://github.com/laurigates/mcu-tinkering-lab/issues/580)) ([6492e04](https://github.com/laurigates/mcu-tinkering-lab/commit/6492e0429c758b7b5763ed5a7a3b161b70941459))

## [0.2.5](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.2.4...robocar-unified-v0.2.5) (2026-09-15)


### Features

* **robocar-unified:** aim the pan/tilt head from the reactive executor ([#578](https://github.com/laurigates/mcu-tinkering-lab/issues/578)) ([5e38916](https://github.com/laurigates/mcu-tinkering-lab/commit/5e38916adfcc8eb1d0829b6527885b8212a9aaee))
* **robocar-unified:** let credentials.h override the MQTT broker URI ([#572](https://github.com/laurigates/mcu-tinkering-lab/issues/572)) ([ac338f3](https://github.com/laurigates/mcu-tinkering-lab/commit/ac338f3169068c8d646d8a746891c6db183af97f))


### Bug Fixes

* **robocar-unified:** allocate mbedTLS buffers in PSRAM ([#569](https://github.com/laurigates/mcu-tinkering-lab/issues/569)) ([cc31e4f](https://github.com/laurigates/mcu-tinkering-lab/commit/cc31e4f1f11302b8d32e105381aa1c08c988591c))
* **robocar-unified:** keep servos off their end stops ([#574](https://github.com/laurigates/mcu-tinkering-lab/issues/574)) ([d1520c2](https://github.com/laurigates/mcu-tinkering-lab/commit/d1520c26d087d7574ac4a623023671d89db176f5))


### Documentation

* **robocar-unified:** interpolate planner cadence into the build guide ([#577](https://github.com/laurigates/mcu-tinkering-lab/issues/577)) ([2f413d1](https://github.com/laurigates/mcu-tinkering-lab/commit/2f413d13ebea33252b67bb0b0b95fc205f58aa8f)), closes [#485](https://github.com/laurigates/mcu-tinkering-lab/issues/485)

## [0.2.4](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.2.3...robocar-unified-v0.2.4) (2026-09-14)


### Features

* **robocar-unified:** conversational entity Teuvo with multi-turn multimodal voice and VAD ([#567](https://github.com/laurigates/mcu-tinkering-lab/issues/567)) ([dff0f66](https://github.com/laurigates/mcu-tinkering-lab/commit/dff0f66348b8138a391b86fad7176b9c9e10d655))
* **robocar-unified:** digital gain and peak normalisation for mic audio ([#566](https://github.com/laurigates/mcu-tinkering-lab/issues/566)) ([a63aad3](https://github.com/laurigates/mcu-tinkering-lab/commit/a63aad330fe522515b26018c06cee0d04f691f59)), closes [#561](https://github.com/laurigates/mcu-tinkering-lab/issues/561)

## [0.2.3](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.2.2...robocar-unified-v0.2.3) (2026-09-13)


### Bug Fixes

* **ci:** decouple OTA asset names from web-flasher names, per-project MQTT notify ([#558](https://github.com/laurigates/mcu-tinkering-lab/issues/558)) ([752df04](https://github.com/laurigates/mcu-tinkering-lab/commit/752df046e1a71e7fc3128443f0229ecf72b2380c))
* **robocar-unified:** implement MQTT remote-command handler ([#554](https://github.com/laurigates/mcu-tinkering-lab/issues/554)) ([1571d62](https://github.com/laurigates/mcu-tinkering-lab/commit/1571d621f6db9259d7547f10374e1a9184b6786b)), closes [#524](https://github.com/laurigates/mcu-tinkering-lab/issues/524)
* **robocar-unified:** poll the web-flasher manifest for OTA instead of esp_ghota ([#559](https://github.com/laurigates/mcu-tinkering-lab/issues/559)) ([915d5f1](https://github.com/laurigates/mcu-tinkering-lab/commit/915d5f1cecd07c9273f2f733e6c872f574bbb210))
* **robocar-unified:** use the new I2C driver for camera SCCB ([#548](https://github.com/laurigates/mcu-tinkering-lab/issues/548)) ([9c1f57a](https://github.com/laurigates/mcu-tinkering-lab/commit/9c1f57a00c0e237dfe67fc2c16cb8029fac27476))


### Miscellaneous

* **robocar-unified:** stop clangd faulting on the containerized compile db ([#553](https://github.com/laurigates/mcu-tinkering-lab/issues/553)) ([947246f](https://github.com/laurigates/mcu-tinkering-lab/commit/947246f9ef75a4c8f45db5650f10630c8e1a86a2)), closes [#536](https://github.com/laurigates/mcu-tinkering-lab/issues/536)

## [0.2.2](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.2.1...robocar-unified-v0.2.2) (2026-09-11)


### Bug Fixes

* **robocar-unified:** brake on the reflex, pin the bus clock, stagger PWM phase ([20a2838](https://github.com/laurigates/mcu-tinkering-lab/commit/20a28385a4b1a7df89cb9bc57d4c571834c3000e))


### Documentation

* **robocar-unified:** the TB6612FNG and PCA9685 logic rails are 3.3 V, not 5 V ([6029765](https://github.com/laurigates/mcu-tinkering-lab/commit/6029765116e38d37c336652cac105083152ac159))


### Miscellaneous

* **robocar:** migrate esp-idf-lib from a vendored snapshot to managed components ([#529](https://github.com/laurigates/mcu-tinkering-lab/issues/529)) ([8b3b9dd](https://github.com/laurigates/mcu-tinkering-lab/commit/8b3b9dd0d958bba82c134d76bbb5f8f13a0798aa))

## [0.2.1](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.2.0...robocar-unified-v0.2.1) (2026-09-10)


### Features

* **robocar-unified:** halve the speaker volume, and make it a console knob ([#519](https://github.com/laurigates/mcu-tinkering-lab/issues/519)) ([c4a5ea3](https://github.com/laurigates/mcu-tinkering-lab/commit/c4a5ea3c3a3b4b5738a3c01cd8237309e2a22ef7))


### Bug Fixes

* **robocar-unified:** index batched channel writes by name, and gate the doc equivalent ([#517](https://github.com/laurigates/mcu-tinkering-lab/issues/517)) ([f0dbcec](https://github.com/laurigates/mcu-tinkering-lab/commit/f0dbcec6bac9f4694e4939892266edfc8cd70e9d))

## [0.2.0](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.1.21...robocar-unified-v0.2.0) (2026-09-09)


### ⚠ BREAKING CHANGES

* **robocar-unified:** number the motor channels in the driver's pin order, and add a printable wiring card ([#514](https://github.com/laurigates/mcu-tinkering-lab/issues/514))

### refactor

* **robocar-unified:** number the motor channels in the driver's pin order, and add a printable wiring card ([#514](https://github.com/laurigates/mcu-tinkering-lab/issues/514)) ([74eba69](https://github.com/laurigates/mcu-tinkering-lab/commit/74eba69ac8c21bb2c2c6c236ef5affdcf46f9b10))


### Features

* **robocar-unified:** servo bring-up gesture, live PWM frequency, frequency-aware pulse maths ([#509](https://github.com/laurigates/mcu-tinkering-lab/issues/509)) ([700bfce](https://github.com/laurigates/mcu-tinkering-lab/commit/700bfcecd2e8bd1ecf2f103ada943c979f76f231))


### Bug Fixes

* **robocar-unified:** correct the camera mounting orientation ([#508](https://github.com/laurigates/mcu-tinkering-lab/issues/508)) ([475df58](https://github.com/laurigates/mcu-tinkering-lab/commit/475df58181bccafa686fd7ba2305c3664f0bac9b))
* **robocar-unified:** LED indicator refresh and I2C bus activity counters ([#505](https://github.com/laurigates/mcu-tinkering-lab/issues/505), [#506](https://github.com/laurigates/mcu-tinkering-lab/issues/506)) ([77fe57b](https://github.com/laurigates/mcu-tinkering-lab/commit/77fe57b9d878d5e403564229e56a5b633dc4491d))
* **robocar-unified:** stop re-writing an unchanged motor state 30 times a second ([#504](https://github.com/laurigates/mcu-tinkering-lab/issues/504)) ([674a03d](https://github.com/laurigates/mcu-tinkering-lab/commit/674a03d6353d3d3b4d0409aa813cb3916f51806e))


### Documentation

* **robocar-unified:** correct the power supply to an LM2596 buck, 2S pack ([#510](https://github.com/laurigates/mcu-tinkering-lab/issues/510)) ([8b4cd0f](https://github.com/laurigates/mcu-tinkering-lab/commit/8b4cd0f240cd906cc9fef301ca962eaf5e439ead))

## [0.1.21](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.1.20...robocar-unified-v0.1.21) (2026-09-05)


### Bug Fixes

* **robocar-unified:** make the hardware phase report failures instead of rebooting ([#503](https://github.com/laurigates/mcu-tinkering-lab/issues/503)) ([96614f3](https://github.com/laurigates/mcu-tinkering-lab/commit/96614f334ccdaf61b4375e157130e5925666bef6)), closes [#500](https://github.com/laurigates/mcu-tinkering-lab/issues/500)
* **robocar-unified:** migrate the planner to gemini-robotics-er-2-preview ([#499](https://github.com/laurigates/mcu-tinkering-lab/issues/499)) ([880841f](https://github.com/laurigates/mcu-tinkering-lab/commit/880841f0133d736f84d11ac8ff4fbab164d50690))
* **robocar-unified:** two hardware-phase init bugs exposed by the first boot with the PCA9685 fitted ([#498](https://github.com/laurigates/mcu-tinkering-lab/issues/498)) ([6a6f94e](https://github.com/laurigates/mcu-tinkering-lab/commit/6a6f94e3c71eb785ba2c330e2f4482f62a5e2baa))

## [0.1.20](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.1.19...robocar-unified-v0.1.20) (2026-08-29)


### Features

* **robocar-unified:** gate the planner request on evidence and a spend ceiling ([#480](https://github.com/laurigates/mcu-tinkering-lab/issues/480)) ([bff01cd](https://github.com/laurigates/mcu-tinkering-lab/commit/bff01cd17a35479d41378b389ff7a1f8283e93f1))


### Documentation

* **robocar-unified:** correct four stale facts and retire the duplicated diagrams ([#483](https://github.com/laurigates/mcu-tinkering-lab/issues/483)) ([18099f1](https://github.com/laurigates/mcu-tinkering-lab/commit/18099f19f70a852581a926cd0bd427088c197b82))

## [0.1.19](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.1.18...robocar-unified-v0.1.19) (2026-08-26)


### Bug Fixes

* **robocar-unified:** stop the playback ring tally drifting and muting the mic ([#474](https://github.com/laurigates/mcu-tinkering-lab/issues/474)) ([480fc2b](https://github.com/laurigates/mcu-tinkering-lab/commit/480fc2b3dacac5c22ad04e807c320d8147b63355))

## [0.1.18](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.1.17...robocar-unified-v0.1.18) (2026-08-22)


### Features

* **robocar-unified:** indicate camera captures and endpoint calls ([fc234ef](https://github.com/laurigates/mcu-tinkering-lab/commit/fc234ef964a554069a374306d832b58a7e8c661f))


### Bug Fixes

* **build-guide:** drop the firmware version from the generated guide ([#470](https://github.com/laurigates/mcu-tinkering-lab/issues/470)) ([723c32d](https://github.com/laurigates/mcu-tinkering-lab/commit/723c32d3e23f2c30241e13f085d716ea5987a001)), closes [#439](https://github.com/laurigates/mcu-tinkering-lab/issues/439)
* **robocar-unified:** fail the ambient gate closed when the mic never speaks ([fc63990](https://github.com/laurigates/mcu-tinkering-lab/commit/fc639909ed9820bd34ce2fcd889a4cb487a50a2b))


### Documentation

* **robocar-unified:** resync build guide to 0.1.17 ([#465](https://github.com/laurigates/mcu-tinkering-lab/issues/465)) ([a339111](https://github.com/laurigates/mcu-tinkering-lab/commit/a339111390b3410e46969787d2d938e67586eef7))


### Miscellaneous

* drop cargo-culted 'set positional-arguments' from justfiles ([998a9c4](https://github.com/laurigates/mcu-tinkering-lab/commit/998a9c479095bb2018e11b37af512d793dc17fa3)), closes [#410](https://github.com/laurigates/mcu-tinkering-lab/issues/410)

## [0.1.17](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.1.16...robocar-unified-v0.1.17) (2026-07-31)


### Features

* **robocar-unified:** let someone talk to the robot and get an answer ([#454](https://github.com/laurigates/mcu-tinkering-lab/issues/454)) ([39c1571](https://github.com/laurigates/mcu-tinkering-lab/commit/39c1571ee67fc83195eacb7700f10e6708c38bdb))
* **robocar-unified:** let the robot hear the room, and speak when it changes ([#453](https://github.com/laurigates/mcu-tinkering-lab/issues/453)) ([c017c2a](https://github.com/laurigates/mcu-tinkering-lab/commit/c017c2a9c52ed7eef58f97879dac05b91cd2f170))

## [0.1.16](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.1.15...robocar-unified-v0.1.16) (2026-07-30)


### Features

* **robocar-unified:** give the robot a memory of what it said, and ration how often it speaks ([#449](https://github.com/laurigates/mcu-tinkering-lab/issues/449)) ([731fd6f](https://github.com/laurigates/mcu-tinkering-lab/commit/731fd6f3aca9ecf8050844e3d1e1653f4c175303))
* **robocar-unified:** only offer the speak tool when the view has actually changed ([#452](https://github.com/laurigates/mcu-tinkering-lab/issues/452)) ([b510061](https://github.com/laurigates/mcu-tinkering-lab/commit/b5100616435090985f2ea471d90672dd23d531ad))

## [0.1.15](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.1.14...robocar-unified-v0.1.15) (2026-07-28)


### Features

* **robocar-unified:** stream TTS audio and add inline delivery tags ([#442](https://github.com/laurigates/mcu-tinkering-lab/issues/442)) ([706271a](https://github.com/laurigates/mcu-tinkering-lab/commit/706271aa34db46c838cb4e3ea66755b0573b493f))


### Bug Fixes

* **robocar-unified:** stop TTS audio tearing and make camera frames measurable ([#446](https://github.com/laurigates/mcu-tinkering-lab/issues/446)) ([d1ad55d](https://github.com/laurigates/mcu-tinkering-lab/commit/d1ad55d1389e50b03dbee954357df8471b38f84d))


### Miscellaneous

* **robocar-unified:** add a just recipe for the host unit tests ([#445](https://github.com/laurigates/mcu-tinkering-lab/issues/445)) ([85f5ed5](https://github.com/laurigates/mcu-tinkering-lab/commit/85f5ed547f5fc9b860678500dc1d2ab04bb89c84))

## [0.1.14](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.1.13...robocar-unified-v0.1.14) (2026-07-26)


### Documentation

* **robocar-unified:** refresh build guide for 0.1.13 ([#440](https://github.com/laurigates/mcu-tinkering-lab/issues/440)) ([ff47d2a](https://github.com/laurigates/mcu-tinkering-lab/commit/ff47d2a26b54e4eff2472c8de056dcd9a21f3ffb))

## [0.1.13](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.1.12...robocar-unified-v0.1.13) (2026-07-26)


### Features

* **robocar-unified:** generate build-guide pin data from pin_config.h ([#434](https://github.com/laurigates/mcu-tinkering-lab/issues/434)) ([310edda](https://github.com/laurigates/mcu-tinkering-lab/commit/310edda534bef512a21a21631d7897b2896fcbbc))
* **robocar-unified:** vary spoken dialogue per utterance ([#432](https://github.com/laurigates/mcu-tinkering-lab/issues/432)) ([e25d53a](https://github.com/laurigates/mcu-tinkering-lab/commit/e25d53a3e09a295e047c23d16f1b6d6b8a6c65f8))

## [0.1.12](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.1.11...robocar-unified-v0.1.12) (2026-07-25)


### Features

* **robocar-unified:** working Finnish voice — audio-static, Gemini-API, rate-limit fixes + voice personas ([#428](https://github.com/laurigates/mcu-tinkering-lab/issues/428)) ([35c07dc](https://github.com/laurigates/mcu-tinkering-lab/commit/35c07dc7f8ca0cc6d321772416f01fd0494ccddb))


### Bug Fixes

* **robocar-unified:** give the self_report task an 8 KB stack for its TLS call ([#425](https://github.com/laurigates/mcu-tinkering-lab/issues/425)) ([daaa0f3](https://github.com/laurigates/mcu-tinkering-lab/commit/daaa0f319d0c7de80f765a690734d4995ed29fe8))
* **robocar-unified:** make the ultrasonic RMT receive path functional (signal ranges + no-echo recovery) ([#424](https://github.com/laurigates/mcu-tinkering-lab/issues/424)) ([021679f](https://github.com/laurigates/mcu-tinkering-lab/commit/021679f99b4f24accba45c2daa1b10a8f5371816))

## [0.1.11](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.1.10...robocar-unified-v0.1.11) (2026-07-24)


### Features

* **robocar-unified:** speak a self-introduction + status self-diagnostic ([#421](https://github.com/laurigates/mcu-tinkering-lab/issues/421)) ([cd5273f](https://github.com/laurigates/mcu-tinkering-lab/commit/cd5273f021b9bac74359e88b630a521e756e2324))


### Bug Fixes

* **robocar-unified:** size ultrasonic RMT RX block to the SoC minimum (48) ([#422](https://github.com/laurigates/mcu-tinkering-lab/issues/422)) ([c011ac7](https://github.com/laurigates/mcu-tinkering-lab/commit/c011ac785edaf67059373650ecf5454d7ea7a6fa))

## [0.1.10](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.1.9...robocar-unified-v0.1.10) (2026-07-23)


### Bug Fixes

* **robocar-unified:** unbrick the boot — flash offset + I2C driver conflict + graceful degradation ([#418](https://github.com/laurigates/mcu-tinkering-lab/issues/418)) ([2203d66](https://github.com/laurigates/mcu-tinkering-lab/commit/2203d66a0eda4eb37edc1b742981dba88366d0d3))

## [0.1.9](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.1.8...robocar-unified-v0.1.9) (2026-07-20)


### Features

* **robocar-unified:** give the robot a voice via MAX98357A + Gemini TTS ([#412](https://github.com/laurigates/mcu-tinkering-lab/issues/412)) ([5379d83](https://github.com/laurigates/mcu-tinkering-lab/commit/5379d8319a97e81b29541342747668a1b7933990))

## [0.1.8](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.1.7...robocar-unified-v0.1.8) (2026-07-17)


### Features

* **robocar-unified:** MCP23017 GPIO expander + latent IDF 5.4 build repairs ([#399](https://github.com/laurigates/mcu-tinkering-lab/issues/399)) ([4bbf98e](https://github.com/laurigates/mcu-tinkering-lab/commit/4bbf98ea5dcd92d90953d94fc96784be40d678e9))

## [0.1.7](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.1.6...robocar-unified-v0.1.7) (2026-07-16)


### Bug Fixes

* **robocar-unified:** repair esp-idf-lib symlink broken by monorepo re-org ([1eee6e5](https://github.com/laurigates/mcu-tinkering-lab/commit/1eee6e52dbfa6c262491e1de1f3921f6094f9e5f))

## [0.1.6](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.1.5...robocar-unified-v0.1.6) (2026-07-16)


### Bug Fixes

* **flasher:** show per-project versions and add missing project cards ([#393](https://github.com/laurigates/mcu-tinkering-lab/issues/393)) ([df12129](https://github.com/laurigates/mcu-tinkering-lab/commit/df1212974b9bae4a391f94a0d0de67ec1d2de87e))

## [0.1.5](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.1.4...robocar-unified-v0.1.5) (2026-07-14)


### Features

* **schematics:** add obstacle-aware Manhattan auto-router ([#391](https://github.com/laurigates/mcu-tinkering-lab/issues/391)) ([5ec1723](https://github.com/laurigates/mcu-tinkering-lab/commit/5ec1723e7de7be27f2848c85ad6bc4945395fd6c))

## [0.1.4](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.1.3...robocar-unified-v0.1.4) (2026-07-13)


### Bug Fixes

* **build-firmware:** resolve release firmware build failures blocking web flasher deploy ([ac3cd9b](https://github.com/laurigates/mcu-tinkering-lab/commit/ac3cd9be0e7fa5f1e71064ca06916702ddbb67d2)), closes [#362](https://github.com/laurigates/mcu-tinkering-lab/issues/362)

## [0.1.3](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.1.2...robocar-unified-v0.1.3) (2026-07-13)


### Documentation

* codify build-guide generation as a reusable skill + Typst template ([8aa3a82](https://github.com/laurigates/mcu-tinkering-lab/commit/8aa3a8223f2d14ed1f54977035e0449034c0c4a9))
* **robocar-unified:** add printable Typst build guide ([618f4a7](https://github.com/laurigates/mcu-tinkering-lab/commit/618f4a774de8efc920881a60bce9cd0f795ad601))

## [0.1.2](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.1.1...robocar-unified-v0.1.2) (2026-07-02)


### Features

* **mqtt-logger:** implement publish() and subscribe() referenced by ota_manager ([#312](https://github.com/laurigates/mcu-tinkering-lab/issues/312)) ([4d26d9f](https://github.com/laurigates/mcu-tinkering-lab/commit/4d26d9f040e744f510ce9634ffcab2b29b96e270))


### Bug Fixes

* **auto:** apply clang-format to remaining firmware files ([#172](https://github.com/laurigates/mcu-tinkering-lab/issues/172)) ([251cc9e](https://github.com/laurigates/mcu-tinkering-lab/commit/251cc9ecac21a1db102a43ba5985d0c04631cc79))
* **auto:** apply clang-format to system_config.h and test_i2c_protocol.c ([#165](https://github.com/laurigates/mcu-tinkering-lab/issues/165)) ([40f8d36](https://github.com/laurigates/mcu-tinkering-lab/commit/40f8d369f054a6606bbeded293cf7c8053f0bddc))
* **auto:** apply clang-format to test_i2c_protocol.c ([#163](https://github.com/laurigates/mcu-tinkering-lab/issues/163)) ([2b6a688](https://github.com/laurigates/mcu-tinkering-lab/commit/2b6a6888e563ac3f5a23cc1daf6cd9f19cb75e1a))
* **robocar-simulation:** code quality and lint fixes ([#86](https://github.com/laurigates/mcu-tinkering-lab/issues/86)) ([a7a13bf](https://github.com/laurigates/mcu-tinkering-lab/commit/a7a13bfce2cd40593f1f5b0eeff85e5f1fe330ea))
* **robocar-simulation:** code quality and ruff fixes ([#68](https://github.com/laurigates/mcu-tinkering-lab/issues/68)) ([12a5b6e](https://github.com/laurigates/mcu-tinkering-lab/commit/12a5b6eb8820c50ef8581efda4d291894dbb10fe))
* **robocar-simulation:** code quality and ruff fixes ([#69](https://github.com/laurigates/mcu-tinkering-lab/issues/69)) ([c7013de](https://github.com/laurigates/mcu-tinkering-lab/commit/c7013de7d99f36be35c2d94cff390e29d4329b26))
* **robocar-unified:** code-quality fixes in mqtt_logger, servo, OTA orchestration ([#304](https://github.com/laurigates/mcu-tinkering-lab/issues/304)) ([18a0af9](https://github.com/laurigates/mcu-tinkering-lab/commit/18a0af9bfb8fb1bc19f2341b588ec0855ac19654))


### Documentation

* **robocar-unified:** add schemdraw schematic ([#263](https://github.com/laurigates/mcu-tinkering-lab/issues/263)) ([2a5a5bf](https://github.com/laurigates/mcu-tinkering-lab/commit/2a5a5bf359514e521f48e20fcf0112ad55677b6c))


### Miscellaneous

* release ([#359](https://github.com/laurigates/mcu-tinkering-lab/issues/359)) ([303717a](https://github.com/laurigates/mcu-tinkering-lab/commit/303717a6c2b51b7df62b846a31161e879223db9d))

## [0.1.1](https://github.com/laurigates/mcu-tinkering-lab/compare/robocar-unified-v0.1.0...robocar-unified-v0.1.1) (2026-07-02)


### Features

* **mqtt-logger:** implement publish() and subscribe() referenced by ota_manager ([#312](https://github.com/laurigates/mcu-tinkering-lab/issues/312)) ([4d26d9f](https://github.com/laurigates/mcu-tinkering-lab/commit/4d26d9f040e744f510ce9634ffcab2b29b96e270))


### Bug Fixes

* **auto:** apply clang-format to remaining firmware files ([#172](https://github.com/laurigates/mcu-tinkering-lab/issues/172)) ([251cc9e](https://github.com/laurigates/mcu-tinkering-lab/commit/251cc9ecac21a1db102a43ba5985d0c04631cc79))
* **auto:** apply clang-format to system_config.h and test_i2c_protocol.c ([#165](https://github.com/laurigates/mcu-tinkering-lab/issues/165)) ([40f8d36](https://github.com/laurigates/mcu-tinkering-lab/commit/40f8d369f054a6606bbeded293cf7c8053f0bddc))
* **auto:** apply clang-format to test_i2c_protocol.c ([#163](https://github.com/laurigates/mcu-tinkering-lab/issues/163)) ([2b6a688](https://github.com/laurigates/mcu-tinkering-lab/commit/2b6a6888e563ac3f5a23cc1daf6cd9f19cb75e1a))
* **robocar-simulation:** code quality and lint fixes ([#86](https://github.com/laurigates/mcu-tinkering-lab/issues/86)) ([a7a13bf](https://github.com/laurigates/mcu-tinkering-lab/commit/a7a13bfce2cd40593f1f5b0eeff85e5f1fe330ea))
* **robocar-simulation:** code quality and ruff fixes ([#68](https://github.com/laurigates/mcu-tinkering-lab/issues/68)) ([12a5b6e](https://github.com/laurigates/mcu-tinkering-lab/commit/12a5b6eb8820c50ef8581efda4d291894dbb10fe))
* **robocar-simulation:** code quality and ruff fixes ([#69](https://github.com/laurigates/mcu-tinkering-lab/issues/69)) ([c7013de](https://github.com/laurigates/mcu-tinkering-lab/commit/c7013de7d99f36be35c2d94cff390e29d4329b26))
* **robocar-unified:** code-quality fixes in mqtt_logger, servo, OTA orchestration ([#304](https://github.com/laurigates/mcu-tinkering-lab/issues/304)) ([18a0af9](https://github.com/laurigates/mcu-tinkering-lab/commit/18a0af9bfb8fb1bc19f2341b588ec0855ac19654))


### Documentation

* **robocar-unified:** add schemdraw schematic ([#263](https://github.com/laurigates/mcu-tinkering-lab/issues/263)) ([2a5a5bf](https://github.com/laurigates/mcu-tinkering-lab/commit/2a5a5bf359514e521f48e20fcf0112ad55677b6c))
