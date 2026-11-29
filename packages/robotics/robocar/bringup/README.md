# robocar-bringup

Hardware self-test for the XIAO ESP32-S3 Sense robocar build. Power it up, it
exercises every peripheral once and tells you what answered — by ear, by voice,
by LED, on the OLED, and over serial.

No WiFi, no API key, no credentials, no cost — on the device. 1.09 MB against
`robocar`'s 1.29 MB, of which 799 kB is the embedded spoken vocabulary;
the code itself is 314 kB.

## Why it exists

`robocar` is the robot. It wants credentials and a Gemini key, and when
something is miswired the symptom arrives filtered through a planner, a TLS stack
and a 15-second loop. That is the wrong instrument for the half hour where wires
are being soldered one at a time.

This one answers a narrower question — *is the thing I just soldered working?* —
and answers it in about thirty seconds — twelve of checks and seventeen of
spoken names, which is the trade the voice announcements buy.

## Quick start

```
just robocar-bringup::build
```
```
PORT=/dev/cu.usbmodem101 just robocar-bringup::flash
```
```
just robocar-bringup::monitor
```

Attaching the monitor resets the board, which re-runs the sweep — so the normal
loop is: solder a wire, tap RESET (or re-attach the monitor), listen.

`just robocar-bringup::reset` re-runs it without a monitor attached.

## Reading the result

**SKIP is the normal result on a part-built board.** Hardware that is not fitted
is not a failure. A sweep on a bare board should sound calm and report eleven
SKIPs — if unfitted hardware sounded like a fault, you would learn to ignore the
sweep and it would stop being worth running.

### By ear — the piezo (works with nothing but power and a piezo)

| Sound | Meaning |
|---|---|
| Two rising notes | Sweep starting |
| One short high blip | PASS |
| Two mid blips | WARN — present, but the reading looks off |
| One short mid-low blip | SKIP — not fitted |
| Two long low notes | FAIL |
| **Three quick high notes** | **The motor check is about to drive the wheels** |
| Rising triad | Finished, nothing failed |
| Falling triad | Finished, something failed |

Pitch carries the verdict and length carries severity, so a fault is
distinguishable without counting beeps across thirteen checks.

### By voice (needs PSRAM + the MAX98357A)

The speaker says the NAME of each check *before* it runs — "servos", "motors,
wheels will move", "microphone". The piezo still carries the verdict, and that
split is the design: pitch tells you the result, speech tells you which check
produced it. Beeps alone cannot say *which*, and on a sweep that stops, the last
name you heard is the only clue to where it stopped.

The names reach the amplifier nine checks before `amp` does, so an audio fault
shows up early as silence. `amp` still owns the verdict — it plays a known
synthesised tone, and silence cannot be mistaken for that.

Degrades silently: no PSRAM for the ring, no amplifier, or a check with no clip
all mean the sweep beeps exactly as it did before. A bench tool whose
announcements failed must not look like a board fault. `speech: 13/13 checks
have a spoken name` on the serial log at boot is how you know the vocabulary
still matches the sweep.

#### Regenerating the vocabulary

Clips are raw 24 kHz mono s16 PCM — `audio_player`'s native format, so they are
written to the ring unresampled — rendered offline by the Gemini TTS API and
committed under `data/`. The device never talks to the network.

Edit `tools/voices.json`, then run the generator with `GEMINI_API_KEY` set;
`tools/with-secrets.sh` takes it from the environment, else from fnox:

```
cd ../../../audio/gamepad-synth/tools/tts && ../../../../../tools/with-secrets.sh GEMINI_API_KEY -- uv run python generate.py ../../../../robotics/robocar/bringup/data ../../../../robotics/robocar/bringup/tools/voices.json --trim
```

One generator, two vocabularies, no copy to drift — gamepad-synth owns the
script and passes its own voices file by default. `--trim` strips the ~0.3 s of
silence Gemini puts at each end of every clip; for one-word announcements that
is more silence than speech, and the sweep would pay it thirteen times.

Adding a check means adding an entry to `tools/voices.json`, an `EMBED_FILES`
line, and a `SPEECH_ENTRY` in `speech.c`. Forget any of them and the check runs
unannounced rather than mis-announced — the table is matched to `g_checks` by
name, not by index, and `speech_audit()` names the gap at boot.

### By LED (needs the mux + PCA9685)

Both RGB LEDs show the last result: green PASS, orange WARN, dim blue SKIP, red
FAIL. When the sweep finishes they blink the overall verdict slowly — a blink
rather than a solid colour, because a solid LED and a hung board look identical.

### On the OLED (needs the mux + an SSD1306 on channel 1)

The best untethered indicator on the board: it names *which* check failed rather
than just that one did. Shows a rolling list while the sweep runs, then a summary
with the failing check names. The fitted panel is the 0.91-inch 128x32 module, so
that is four text rows: a header, the tally, and two rows for the latest results
(or the failures, with `+N MORE FAILED` when they do not fit). The row count and
the panel's init values follow `OLED_HEIGHT` in the robot firmware's `pin_config.h` (`../main/pin_config.h`).

### Over serial

The full table, with the number behind every verdict — the distance, the dB, the
addresses found, the sample count. `ULTRASONIC PASS` is not actionable;
`ULTRASONIC PASS 5/5 med 34cm` is.

## What it checks

In order. The order is load-bearing — see the header comment in `main/checks.c`.

| Check | What it does |
|---|---|
| `psram` | Octal PSRAM present and sized. Zero here means `CONFIG_SPIRAM_MODE_OCT` is wrong |
| `flash` | Flash size and free internal heap |
| `buzzer` | Two tones. Runs early: it is the channel everything below reports on |
| `i2c-mux` | The PCA9548A/TCA9548A at 0x70, and the PCA9685 behind it |
| `i2c-scan` | **Every mux channel scanned, every address that answers listed.** The most useful line in the sweep while an iron is hot |
| `oled` | SSD1306 on channel 1, initialised and cleared |
| `leds` | Both RGB LEDs through red/green/blue/white |
| `servos` | Pan ±30°, tilt ±20°, one axis at a time at the board's 100 Hz frame rate, then centre and release |
| `motors` | **Drives the wheels.** Four pulses: left fwd, left rev, right fwd, right rev |
| `mcp23017` | Expander on channel 2, pin 0 written and read back |
| `sonar` | Both RCWL-1601s in I2C mode: whether 0x57 answers on mux channel 3 (front) and 4 (rear), then five readings each; reports the count and the median per sensor |
| `amp` | A locally generated tone through the MAX98357A — see below |
| `mic` | PDM microphone peak and RMS, and whether any frames arrive at all |

### ⚠ The motor check drives the wheels

Three quick high beeps sound first, then four short pulses at ~27% speed. A robot
with wheels on, sitting near the edge of a bench, will drive off it. Put it on
its back or clear the bench before running the sweep with a motor driver fitted.

The check PASSes when the PCA9685 accepts the writes. It does not know whether a
wheel turned.

### Motor hold: BOOT holds one motor on for a multimeter

A 220 ms pulse is too short for a DMM (the ZT-703S samples ~3×/s), and ~27% may
not start a geared motor at all. Once the sweep is done, each press of the
XIAO's **BOOT** button steps through:

`off → left fwd → left rev → right fwd → right rev → off`

Each drive state runs one motor at 100%, with the other braked. It sounds the
three-beep armed cue first and prints what each node should read: STBY, IN1,
IN2 and PWM, with PCA9685 channel numbers taken from `pin_config.h`, and the
sign of `O1 − O2` across the motor. Measure along the chain. The first node that
disagrees with the table is where the fault is. A held state stops by itself
after 60 s.

Hold mode is unavailable, and says so in the log, when the I2C bus is down.
Without the PCA9685, STBY is never driven and nothing can be held.

### The servo check runs at 100 Hz only

The excursion runs at the rate the PCA9685 is brought up at, `PCA9685_FREQ_HZ`
(100 Hz), the same rate `robocar` ships. The prescaler is chip-wide, so
the check leaves it alone, and the motors and LEDs never run off-rate. Each
off-centre pose is held ~0.8 s, long enough for a stall to be audible.

100 Hz was chosen on the 2026-09-18 bench, where these SG90s tracked at 50, 100
and 125 Hz and buzzed at 200. The rate ladder that measured this was removed
after it had answered the question. It is in git history if a different servo
needs the measurement again.

Read the serial lines, which carry the count written and the bus result per
pose:

```
  100 Hz  pan (ch6)  LEFT   -30 deg -> count  ...   ESP_OK
  100 Hz  tilt(ch7)  UP     +20 deg -> count  ...   ESP_OK
```

Each axis is written and reported separately, naming its channel. `servo_set_position()`
is deliberately not used: it writes pan first and returns early on failure, so a
pan-side fault would suppress tilt's result entirely — the one thing the log must
not do when a channel is under suspicion.

- **Doesn't move, every write `ESP_OK`** → downstream of the chip's registers:
  V+ (servo power), VCC (3.3 V logic), the leads, the servo — or the head binding
  mechanically, which is what one "dead" servo turned out to be.
- **Buzzes or jitters at a pose** → the servo is not tracking 100 Hz. Check it
  against the bench result above before changing `PCA9685_FREQ_HZ`.
- **Writes fail** → bus or power, and the check names the move it died at.

### The amplifier tone is a diagnostic, not a jingle

`amp` synthesises 440 Hz, 880 Hz, and a 200 Hz → 2 kHz sweep on-device. That is
the control the TTS path in `robocar` has never had.

A synthesised sine exercises exactly the same I2S channel, DMA descriptors, ring
buffer and amplifier as a spoken sentence — but the samples are generated far
faster than real time, so the ring cannot run dry and the DMA cannot tear. So:

- **Clean here, garbled on speech** → the fault is upstream of I2S, in the fetch
  or the decode.
- **Garbled here too** → the fault is the amplifier, its supply, or the wiring.

The frequency sweep is the informative part: a resonance, a loose ground or a
sagging rail shows up as a band that buzzes while its neighbours stay clean,
which no single fixed tone can reveal.

## Relationship to the robocar firmware

The drivers are **shared, not copied**. `main/CMakeLists.txt` compiles the ten
hardware files straight out of `../../main/` and puts that directory on
the include path, so there is exactly one copy of every pin assignment and every
peripheral driver. A wiring fix lands in both firmwares at once.

That works because all ten depend only on `pin_config.h` plus ESP-IDF and
i2cdev — none of them reaches for WiFi, HTTP, cJSON or credentials. Worth
preserving: if a driver over there ever needs a network header, it belongs on the
robot side of the line, not in that list.

New code here is only what the robot firmware does not have: the sweep itself
(`main/checks.c`) and the cue vocabulary and tone generator (`main/cues.c`). The
SSD1306 driver started here and now lives in `../main/oled.c`, shared like
the other drivers, since the robot firmware drives the same panel as its status screen.

## Not included (yet)

Considered and deliberately left out of the first version. Each is a small,
self-contained addition to `g_checks[]` if it turns out to be wanted:

- **Camera probe** — log the sensor PID (this board is an **OV3660**, not the
  OV2640 the pin header claimed for years), take one capture, report JPEG size
  and luma mean/p5/p95. Would catch a dark or unseated camera at solder time.
  Costs the `esp32-camera` managed component in the build.
- **WiFi + mDNS** — associate with Improv-provisioned credentials, report RSSI
  and IP, advertise `robocar-bringup.local`. Verifies the antenna and the
  provisioning path, at the cost of dragging the WiFi and TLS stacks into an
  otherwise tiny binary.

## Notes

- The board is wired with a **PCA9548A** where the code says TCA9548A. They are
  register-identical — one control byte, one bit per channel, base address 0x70 —
  and the `tca9548` driver drives either unchanged. The one board-level
  difference worth knowing is that RESET is active-low on both and must be pulled
  high; not every breakout populates that pull-up, and a floating RESET shows up
  as intermittent channel-select failures rather than a clean absence.
- `i2c-scan` skips 0x70 per channel on purpose. The mux sits on the primary bus
  so it ACKs on every channel, and the PCA9685's ALLCALL address is 0x70 by
  default too — reporting it would be eight lines of ambiguous noise hiding the
  one device that matters.
- The flash recipe is inline rather than composed from the shared `_s3-flash`,
  which hardcodes `--flash-size 4MB`. This board has 8 MB. Verify any change to
  it with `just --dry-run robocar-bringup::flash` — CI builds firmware but never
  flashes it, so nothing else exercises that recipe.
