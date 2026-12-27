# ADR-044: Sound-Event Classification Runs on the Robot, as a Distilled Model

**Status**: proposed
**Date**: 2026-12-11
**Confidence**: 6/10 (flash and memory figures are from the v0.2.39 release
image; CPU figures are estimates from a published ESP32-S3 benchmark, and core
load on the robot has never been measured)
**Related**: [ADR-045](ADR-045-robocar-sound-event-behaviour.md) (what the
events do), [ADR-020](ADR-020-ambient-audio-speech-gate.md) (the ambient
listener this taps), [ADR-043](ADR-043-robocar-attention-state.md)

---

## Context

Teuvo hears the room only as a level and a spectral shape (`ambient_audio`):
enough to say "the sound changed", never what it was. The proposal is to
classify a handful of AudioSet-style events (alarm, crash, scream, crying,
laughter, clapping, dog, bang) and act on them. The question this ADR answers
is where the classifier runs: on the XIAO ESP32-S3 Sense beside everything it
already does, or on a host that receives the audio.

### What the robot has today (release robocar-v0.2.39, main at 1b814ae)

| Resource | Total | Used | Free | Source |
|---|---|---|---|---|
| App slot (`ota_0`/`ota_1`) | 3 670 016 B (0x380000) | 1 630 128 B (`robocar.bin`, 44 %) | 2 039 888 B | `partitions.csv`, release asset |
| Other flash | `spiffs` 832 kB (unused), `coredump` 128 kB | | | `partitions.csv` |
| Internal DRAM, static | | `.data` 26.3 kB, `.bss` 29.5 kB | | `readelf -S robocar.elf` |
| IRAM, static | | 92.6 kB | | same |
| Internal heap at run time | | | idle 30–35 kB, lowest seen 8–9.5 kB | robocar `CLAUDE.md` (2026-11-29 `self_report`) |
| PSRAM | 8 MB octal | `.ext_ram.bss` 39 kB; peaks: voice body ~873 kB, TTS ring 512 kB, pre-roll 48 kB, camera frames | several MB | `voice.md`, `readelf` |
| CPU | 2 × 240 MHz | core 0: executor at 30 Hz, motor, peripherals, console; core 1: planner, camera, listener, TLS (software AES), Live WebSocket, TTS decode, OTA | not measured | robocar `CLAUDE.md` |

The audio path exists and is the right tap: the PDM mic runs at 16 kHz on
I2S0 RX, and `ambient_listener` (core 1, priority 3) reads every 1024-sample
(64 ms) frame and already decides which frames are the robot's own noise
(playback and its hangover, the start cue, head movement). Internal RAM is the
scarce pool; flash and PSRAM are not.

### Candidate costs

Throughput reference: TFLite Micro with ESP-NN runs the person-detection model
(MobileNetV1 0.25, 7.49 M MACs) in 54 ms on an ESP32-S3 at 240 MHz, against
2300 ms without ESP-NN. That is about 139 M MAC/s with the arena in internal
RAM. With the arena in PSRAM this ADR assumes up to 2× slower until measured.

| | Flash | Internal RAM | PSRAM | Core time | Fits |
|---|---|---|---|---|---|
| Full YAMNet, int8 | ~3.7 MB of weights | arena far beyond 30 kB | arena in PSRAM possible | 69.2 M MACs per 0.96 s patch ≈ 500 ms; at YAMNet's 0.48 s hop more than one whole core | **No**: larger than the free slot and larger than the whole slot |
| Small head on frozen YAMNet embeddings | the head is small, but the embeddings need the YAMNet backbone on the robot | as above | as above | as above | **No**: same cost as full YAMNet |
| Distilled student CNN on log-mel, int8 (this ADR) | model ≤ 100 kB, TFLM + ESP-NN runtime ~100–200 kB (estimate) | 0 beyond the task's TCB | arena ≤ 64 kB, feature ring ~6 kB, stack 6 kB | budget ≤ 8 M MACs: ≤ 58 ms internal, ≤ 115 ms in PSRAM; one inference per 0.96 s ≈ **6–12 % of core 1** | **Yes** |
| T3 alarm detector (Goertzel bands + timing) | < 2 kB | < 1 kB stack | none | a few kFLOP per frame, < 1 % | **Yes** |

For scale, the student budget sits between the MLPerf Tiny keyword-spotting
reference (DS-CNN, 2.66 M MACs, 53.7 kB) and the person-detection model above.
Espressif's own always-on audio networks on the S3 are in the same band:
WakeNet9 uses 16 kB internal RAM, 324 kB PSRAM and 3.0 ms per 32 ms frame.
The log-mel front end (25 ms window, 10 ms hop, 64 bands, as YAMNet) is 100
512-point FFTs a second, well under 1 % of a core.

### The host alternative

The audio does not leave the robot today except during a Live session, after
VAD, inside the attended window (ADR-032, ADR-043). Host-side classification
would need:

- a new continuous upstream of 16 kHz PCM (256 kbit/s raw), whenever the robot
  listens, including unattended nights;
- a service on the LAN that is always up; with WiFi or the host down the robot
  hears nothing, and an alarm reaction waits on the network;
- WiFi TX, lwIP and a socket on core 1 around the clock, which is not clearly
  cheaper than 6–12 % of a core for the student;
- room audio streamed off the robot continuously, the opposite of the
  direction the attended window took.

What the host buys is full YAMNet (521 classes) and retraining without a
reflash. Both matter for training, not at run time.

## Decision

1. **The classifier runs on the robot**, on core 1, in its own task at
   priority 1 (below the listener, so the DMA cadence never suffers; when
   starved it falls behind and the gap reads as blind, ADR-045 §4).
2. **The model is a student, not YAMNet.** A small int8 CNN on 0.96 s of
   64-band log-mel (96 × 64), trained by distillation with YAMNet as the
   teacher on AudioSet, FSD50K and recordings of Teuvo's own noise. Budget:
   ≤ 100 kB of weights, ≤ 8 M MACs per inference, one inference per 0.96 s.
   A head on YAMNet embeddings is not an on-device option, because the
   embeddings need the backbone.
3. **No internal RAM.** The task stack, the tensor arena and the feature ring
   are PSRAM (`xTaskCreatePinnedToCoreWithCaps`, `MALLOC_CAP_SPIRAM`); the
   weights stay in flash rodata. The stack rule for PSRAM tasks applies: the
   task never touches flash or NVS.
4. **Frames come from the listener.** `ambient_listener` copies each frame it
   accepts into a PSRAM ring with its gating verdict; the classifier task reads
   the ring. No second mic reader, no change to the mic lock.
5. **The smoke and CO alarm is not a learned class.** A deterministic detector
   (Goertzel at ~3.1 kHz and 520 Hz, plus the T3/T4 temporal pattern) runs on
   the same frames. It is host-testable on synthesised PCM, needs no training
   data, and its false negatives are not a model's.
6. **Runtime framework**: `espressif/esp-tflite-micro` with ESP-NN. ESP-DL is
   the fallback if the measured time misses the budget.
7. **The host keeps the teacher.** Full YAMNet runs on a computer to label
   recordings, distil the student and evaluate it (`simulation/` or a new
   `tools/` uv project). Nothing on the host is in the robot's run-time path.

## Consequences

- Flash: the image grows by ~0.2–0.3 MB, to ~57 % of the slot. OTA keeps
  working with no partition change.
- Internal heap: unchanged except one TCB. This is the constraint that would
  have ruled out anything heavier.
- Core 1: 6–12 % while listening. The classifier is idle while a Live
  session or voice turn holds the mic, which is when core 1 is busiest
  (WebSocket, software AES, playback), so the peaks do not stack.
- The model is a build artefact: a new class or a retrain is a firmware
  release. Thresholds are not; they are flags (ADR-045).
- Training data and a teacher pipeline become part of the repo's tooling.
- Reopen this if the measured core 1 load leaves less than 20 % headroom with
  the classifier running, or if the student misses the MAC budget at
  acceptable accuracy.

## Implementation

- [ ] Measure first: a bench build with `CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS`
      and a console line printing per-task core time, read in idle, planning,
      TTS playback and a Live session (robocar bench queue).
- [ ] Front end and task: `log_mel_core.c` (host-tested against a NumPy
      reference), the listener's frame ring, the classifier task with a stub
      model that always returns "other"; read core time and PSRAM on the bench.
- [x] Alarm detector: `alarm_detect_core.c`, host-tested on synthesised T3 at
      3.1 kHz, a 520 Hz square-wave T3, T4, a steady 3 kHz tone and music
      (ADR-045).
      Built with 31 filters rather than two, so that a sounder a little off
      3.1 kHz is heard: about 0.5 M filter steps a second while the room is
      loud, an estimated 2 % of a core, and an energy sum when it is quiet.
- [ ] Teacher pipeline on the host: YAMNet labels, distillation, int8
      export, the 96 × 64 input pinned against the firmware front end.
- [ ] Student in firmware; measured MACs, time per inference, arena size.

## Sources

- YAMNet: 3.7 M weights, 69.2 M multiply-adds per 0.96 s frame, 16 kHz, 96 × 64
  log-mel patches, 0.48 s hop:
  [tensorflow/models research/audioset/yamnet](https://github.com/tensorflow/models/blob/master/research/audioset/yamnet/README.md)
- ESP32-S3 TFLM benchmark, person detection 2300 ms → 54 ms with ESP-NN at
  240 MHz: [espressif/esp-tflite-micro](https://components.espressif.com/components/espressif/esp-tflite-micro/versions/1.4.0/readme)
- Person-detection model, 7.49 M MACs, 334 kB:
  [MLTK visual wake words](https://siliconlabs.github.io/mltk/docs/python_api/models/tinyml/visual_wake_words.html)
- DS-CNN keyword spotting, 2.66 M MACs, 53.7 kB:
  [MLTK keyword spotting](https://siliconlabs.github.io/mltk/docs/python_api/models/tinyml/keyword_spotting.html);
  [MLPerf Tiny](https://arxiv.org/abs/2106.07597) (38.6 k parameters, 52.5 kB)
- WakeNet and AFE resource use on the S3:
  [ESP-SR benchmark](https://docs.espressif.com/projects/esp-sr/en/latest/esp32s3/benchmark/README.html)
- T3 pattern (three 0.5 s pulses, 1.5 s pause) and the 520 Hz square-wave
  requirement for sleeping areas (NFPA 72-2010 §18.4.5.3):
  [Fire alarm notification appliance](https://en.wikipedia.org/wiki/Fire_alarm_notification_appliance)
