# Balancebot

Two-wheel self-balancing robot on a **Seeed XIAO RP2350**: an MPU6050 IMU
feeds a 500 Hz complementary filter and either a PID cascade or an LQR
(switchable live) on core 1, and RP2350
PIO state machines generate jitter-free step pulses for two DRV8825-driven
NEMA17 steppers. Tuning happens live over a USB CDC serial CLI; tuned
gains persist to flash.

The repo's first non-ESP32 project — built with the Raspberry Pi Pico SDK
(pinned 2.2.0) inside a container.

Design docs: [PRD-012](../../../docs/requirements/PRD-012-balancebot.md) ·
[ADR-018](../../../docs/decisions/ADR-018-pico-sdk-balancebot.md) ·
[ADR-026](../../../docs/decisions/ADR-026-balancebot-lqr-live-switch.md) ·
[WIRING.md](WIRING.md) ·
[BRINGUP.md](BRINGUP.md) (buck, straps and Vref before the first `arm`)

The project's story, at five levels of technical depth, is on
[GitHub Pages](https://laurigates.github.io/mcu-tinkering-lab/balancebot/)
([source](../../../docs/site/balancebot/index.html)).

A carrier PCB replaces the hand-wired harness: see
[`hardware/carrier/README.md`](hardware/carrier/README.md) for what is on it,
how it is generated from `hardware.toml`, and how to order it.

## Printable build guide

[`docs/build-guide.typ`](docs/build-guide.typ) → [PDF](docs/build-guide.pdf):
the whole build at the bench — bill of materials, wiring reference, power,
assembly, Vref, flashing, first boot and calibration, functional checkout,
tuning, troubleshooting.

Regenerate it after editing — GPIO numbers come from `src/pin_config.h` via
`docs/auto/pin_defs.typ`, so a pin moved in the header changes what it prints:

```bash
just balancebot::build-guide
```

The recipe pins the Typst version and the two determinism flags that
`.github/workflows/build-guide-check.yml` recompiles with, so a hand-run
`typst compile` with different flags will read as drift in CI.

## Build

```bash
# From the repo root (containerized; no local toolchain needed)
just balancebot::build          # → build/balancebot.uf2

# Host-side unit tests (PID, filter, CRC, LQR, param record; no hardware)
just balancebot::test
```

## Flash

```bash
just balancebot::flash          # picotool (reboots the board itself)
just balancebot::flash-uf2      # or: BOOTSEL drag-and-drop instructions
```

A running firmware reboots into BOOTSEL over USB, so the board's buttons are
needed only when it has crashed or its USB never enumerates. Disarm first:

```bash
picotool reboot -u -f                    # BOOTSEL; the RP2350 drive mounts
stty -f /dev/cu.usbmodem<N> 1200         # same, by the 1200-baud request
picotool reboot                          # back to the firmware
```

Both were checked on the robot on 2026-11-24 (fw 0.1.16).

## Tune

```bash
just balancebot::cli "mount down" save   # send commands, print the replies
just balancebot::stat           # also: arm, disarm
just balancebot::monitor        # watch output only; it sends nothing you type
```

```
help                 # command list
stat                 # firmware, state, gains, maxrate, model, calibration, angle, battery, pack, loop time
stream on 50         # CSV telemetry at 50 Hz (plot with any serial plotter)
log                  # run log: on/off, rate, last save, the run stored in flash (see "Untethered run log")
log list             # the runs kept in flash (newest six), newest first
link                 # companion link (ADR-048): who is there, commands and frame counts, wheel steps
link off             # ignore the companion's commands until `link on` or a reset
log dump             # print the newest run as CSV (disarmed only); `log dump <n>` prints run n
set kp 30            # live PID gain changes
set l_eff_m 0.14     # LQR model/weight change: re-solves K, prints K, rho, residual
ctrl lqr             # switch to LQR live (bumpless); `ctrl pid` switches back
mount down           # GY-521 fitted component side down (disarmed only); `mount up` is the default
trim capture         # hold still at the balance point 2 s: sets the pitch trim (see "Pitch trim")
arm | disarm         # start/stop balancing (or hold upright 3 s to auto-arm)
drive 0.2            # while balancing: 0.2 m/s forward for 2 s, then ramps to a stop
drive 0.2 0.05 5     # ... plus 0.05 m/s turn (left wheel +, right -; > 0 = clockwise), 5 s
drive 0 0.1          # spin in place; `drive stop` ramps speed and turn to 0
rate l 800           # open-loop motor bench test (disarmed only)
cal                  # gyro bias calibration (keep the robot still); reports ok or moved
save                 # persist gains to flash (survives power cycle)
load                 # reload the saved params, gains and mount from flash (disarmed only)
set pack_r_kohm 22   # carrier divider R3: 27 (delivered boards, the default) or 22 (rev3); then `save`
set pack_cells 4     # cell count the pack warning and cutoff scale with (default 3)
```

`arm`, `mount`, `load`, `rate`, `cal` and `ctrl` judge the state after the commands
typed before them have reached core 1 (a pasted `disarm` first is waited for, a
few control ticks at most), and refuse rather than print `OK` when core 1 would ignore them:

- `arm` in FAULT: `ERR: state FAULT — 'disarm' to clear it, or hold upright …`.
  If the IMU is not responding, holding upright cannot clear the FAULT, so the
  refusal offers only `disarm`.
- `arm` in IDLE with the IMU not responding: `ERR: IMU not responding — arm
  not sent; …`. Core 1 would arm and fault in the same tick.
- `arm` that core 1 takes but faults on in the same tick, because the robot
  lies past the 30° tilt cutoff, the IMU read fails or the pack cutoff is
  latched: `ERR: armed, then FAULT (pitch … deg, tilt cutoff … deg) — …`,
  `ERR: armed, then FAULT — IMU not responding; …` or
  `ERR: armed, then FAULT — pack low; …` instead of `OK`. The cause is the one
  core 1 recorded in the tick it faulted, and `stat` shows it on a `fault:`
  line while the state is FAULT.
- `ctrl lqr` without valid gains or without a wheel scale (`wheel_diam_m` or
  `steps_per_rev` not positive): `ERR: lqr refused — …`. Otherwise `ctrl`
  waits for core 1 and prints `OK` only when core 1 runs the law, and
  `ERR: core 1 refused …` when it kept the other one.
- `mount` and `load` while armed: `ERR: disarm first …`. Core 1 keeps the
  mount while armed. If the hold-upright gesture arms it before a `mount` (or
  the mount in `load`) arrives, the CLI says the mount stays where it was and
  `get` shows the mount core 1 applies. `load` says whether a stored record
  was found either way; when the mount was not confirmed, the parameters,
  gains and controller were still applied.
- `rate` and `cal` outside IDLE: `ERR: state RUN — 'disarm' first; …`. Core 1
  runs them only disarmed.
- Any of them while core 1 is still busy with earlier commands (a `save`
  stalls it ~45 ms): `ERR: core 1 busy …`; nothing is sent, so repeat it.

CSV columns: `t_ms,state,angle_deg,gyro_dps,setpoint_deg,rate_sps,loop_us,ctrl,pos_m,pack_v`
(`ctrl` 0 = PID, 1 = LQR; `pos_m` = commanded wheel travel since arming;
`pack_v` = pack voltage in volts, `nan` with no pack on D0).
Columns are only ever appended, so plots that index by position keep working.

### Fitting `l_eff_m` from a capture

```bash
just balancebot::capture 20                         # 20 s at 100 Hz -> tmp/balancebot/capture-<time>.csv
just balancebot::fit-leff tmp/balancebot/capture-<time>.csv 0.065   # path from the repo root; wheel diameter in m
```

Arm the robot, let it balance on its own for the capture, and do not push it:
a push is a force the LQR model lacks and drags the fit. `fit-leff` fits the
model in `src/lqr.h` to the RUN rows and prints `l_eff_m` with a 1-sigma
range, R², and the angle the balance point reads (what to add to `trim`).
Stretches where a motor stalled or skipped steps break the fit too, since the
wheel speed in the CSV is the commanded one; with R² under 0.3 it says not to
trust the result. On simulated captures it is within about 11 % (1 sigma);
`tools/fit_leff.py --self-test` runs in the host test suite.

**On the rev1 robot it has not worked.** Three balancing captures on
2026-11-23 gave R² 0.13, 0.06 and below 0.3, with `l_eff_m` estimates of
0.41 and 0.97 m that the robot's geometry rules out. A well-tuned robot moves
too little to fit, and a badly tuned one spends its time at the acceleration
clamp. Its offset estimate did agree with the mean angle, which `analyze`
reports directly. Estimate `l_eff_m` from the geometry instead ("Tuning
loop"); the LQR tolerated a rough value there.

### IMU mounting

The filter expects the GY-521 component side up, X arrow forward. On the
8d18cd8d carrier (the boards from the 2026-10-23 order) the module only wires
correctly fitted component side down, hanging rearward: that turns it 180°
about the axle, so accel X and Z both read inverted while gyro Y does not.
`IMU_PITCH_SIGN` cannot correct that (a level board reads about 180°), so the
mounting is a setting:

```
mount down           # negate accel X and Z before the filter
save                 # stored in the flash record (PARAM_VERSION 3 and later)
```

Change it only while disarmed; `stat` shows the mounting core 1 applies. With
the right setting a level board reads about 0° and tilting forward reads
positive. Records saved by older firmware load as `mount up`.

### Status LEDs

The yellow user LED blinks slowly in IDLE, stays on in RUN and blinks fast
in FAULT. The XIAO's RGB LED helps you find the auto-arm window by eye. It
uses the trimmed angle, the same one the gesture uses:

| RGB | Meaning |
|---|---|
| dim blue | IDLE, more than 5° from upright |
| yellow | within 5°: getting close |
| green, brightening | inside the ±3° window; full brightness when the 3 s hold arms it |
| solid green | RUN |
| purple | auto-arm held off (after `disarm` or `trim capture`) |
| red, blinking | FAULT |
| red, solid | IMU not responding |
| cyan, pulsing | core 1 starting (IMU init, gyro calibration) |

Brightness is capped at about 16 % of full scale.

### Pitch trim

A module that sits a degree or two off parallel to the carrier, or a robot
whose centre of mass is not over the axle when the carrier is level, balances
at a pitch other than 0. The controllers, the 3 s auto-arm window (±3°) and
the tilt cutoff all work from 0, so the robot then drives to correct a lean
that is not there, and may never auto-arm. `trim` moves 0 to the balance point:

1. Disarmed, hold the robot still where it balances and run `trim capture`
   (`just balancebot::cli "trim capture" save`).
2. For 2 s it averages the pitch; the trim becomes the current trim plus that
   average, so running it again only corrects what is left.

It refuses, leaving the trim unchanged, when the robot moved during the 2 s,
when the result would pass ±10° (usually a wrong `mount`), or when the
hold-upright gesture arms the robot first (the pose already read within ±3°
for 3 s). `set trim <deg>` sets it by hand. `trim` is subtracted from every
pitch sample, so telemetry shows the trimmed angle. It is limited to ±10° and
can be changed while armed. Records saved before PARAM_VERSION 4 load with
`trim 0`.

### Gyro calibration

The gyro bias is measured at boot, over 1 s with the robot at rest. If the
gyro or accel spreads more than a still robot would in that second (3 °/s
or 0.1 g peak to peak), the window is discarded and repeated, up to five
times; after that the robot runs with the last good bias, or none. `stat`
shows the result on its `gyro cal:` line, and `cal` repeats it on demand,
reporting `OK` or that the robot moved.

### A held I2C bus

A reset in the middle of an IMU read can leave the MPU6050 holding SDA low,
and USB power keeps it in that state across a reboot. Older firmware then
hung core 1 before its loop, and `stat` showed `imu: NOT RESPONDING` with
tick 0. Now every I2C transfer is bounded to 1 ms, and a held line is
freed (up to nine SCL clocks, then a STOP) at init and after any timed-out
transfer. `stat` counts these on an `imu bus:` line. During the first few
seconds after boot (IMU init and the gyro calibration) `stat` opens with
`core 1: starting`, and its readings are not live yet. If core 1 is still in
startup 10 s after boot, it says `core 1: STUCK in startup`; power-cycle the
robot with USB and battery both disconnected.

`arm` is refused while the robot rests with the mounted Z axis reading below
-0.5 g (more than 120° from upright), because at rest that means the setting
does not match the board:
`ERR: IMU reads upside down (body Z = -0.98 g); check 'mount' (now up)`. Stand
the robot upright; if it still refuses, switch `mount` and `save`. "At rest"
means the accelerometer reads 1 g ± 0.15 g and the gyro under 10 °/s
(`IMU_STILL_*` in `src/imu_filter.h`); a moving sample is not refused by this
check, and the tilt cutoff still applies. `arm` checks the mount core 1
applies: a `mount` typed just before it (a paste, a script) is waited for, a
few control ticks at most. Core 1 checks again when it handles the arm; if it
refuses, `arm` prints `ERR: core 1 refused arm: …` instead of `OK`, and `stat`
counts the refusals.

### Tuning procedure (PID)

The default gains are the rev1 robot's LQR gains in the PID's units (#742):

| `kp` | `ki` | `kd` | `vkp` | `vki` |
|---|---|---|---|---|
| 3700 | 1000 | 530 | 0.00065 | 0.00042 |

They balance the robot's model on the host (`tests/host/test_pid_balance.c`)
but have not been tried on the robot, which was tuned on the LQR ("Tuning loop"
below). Gravity alone needs `kp` above about 1340 (steps/s²)/° with 65 mm wheels
and 970 with 90 mm ones. For other wheels scale `kp` and `kd` by
0.065 / diameter, and `vkp` and `vki` by the inverse.

**A robot with saved gains keeps them**, and firmware up to 0.1.21 saved a `kp` of
28, which cannot catch a fall. Set the new ones once:

```bash
just balancebot::cli "set kp 3700" "set ki 1000" "set kd 530" "set vkp 0.00065" "set vki 0.00042"
```

1. Bench-check: `rate l 800` / `rate r 800` — both wheels spin smoothly,
   `rate l 0` stops. `stream on`, tilt the frame — angle tracks.
2. Arm on the floor. If the wheels jitter, lower `kp` and `kd` together. If it
   rocks slowly and wider each time, raise `kd`.
3. If it wanders, raise `vkp` and `vki` together.
4. Keep `ki` above 0: `ctrl pid` from the LQR is bumpless only then.
5. `save`.

### LQR

The LQR ([ADR-026](../../../docs/decisions/ADR-026-balancebot-lqr-live-switch.md))
uses a wheeled-inverted-pendulum model whose input is the same wheel
acceleration the PID commands. Core 0 solves the gains in double precision at
boot and whenever one of its parameters changes. Core 1 only applies them.

| Param | Meaning | Default |
|-------|---------|---------|
| `l_eff_m` | Equivalent pendulum length (m) | 0.12 (placeholder) |
| `wheel_diam_m` | Wheel diameter (m) | 0.09 (placeholder) |
| `steps_per_rev` | Microsteps per wheel revolution | 1600 |
| `q_theta` `q_dtheta` `q_x` `q_dx` | State weights | 400, 1, 25, 4 |
| `r` | Input weight | 0.04 |

Every model or weight change re-solves K and prints K, the closed-loop
spectral radius `rho` (it must be below 1) and the residual. A change whose
solve fails is rejected and leaves both the parameter and K unchanged. The
LQR settings, `alpha` and `trim` can all change while armed: core 1 takes the
new gains on the next tick, as a step (unlike the bumpless `ctrl` switch).
Only `save` needs the robot disarmed. `ctrl pid` switches back to the PID;
that switch is bumpless only with `ki` ≠ 0 (the default is 1000). `save` stores the mode and the
model; K is re-solved at boot, and if that solve fails the robot runs the
PID and says so.

### Tuning loop

How the rev1 robot went from falling over in 15 s to holding its spot within
about 1 cm on 2026-11-23:

1. **Signs** ([`BRINGUP.md`](BRINGUP.md) §4), then the model:
   `set wheel_diam_m` to the measured wheel and `set l_eff_m` to an
   estimate. For a body of even mass pivoting on the axle that is ⅔ of its
   height; with the battery on top it is close to the axle-to-battery
   distance (0.21 m for the rev1 robot's 24 cm with three 18650s on top).
   The swing test (hang it by the axle and time small swings,
   `L_eff = 9.81 · (T / 2π)²`) needs hands for both the robot and a stopwatch,
   and the robot's swing damps out after one or two cycles.
2. `ctrl lqr`, `save`, and arm it upright **on the floor**.
3. Loop: `just balancebot::capture 20` while it balances on its own, then
   `just balancebot::analyze <csv>`, then change one setting live, then
   capture again. `analyze` names the next change:

   | `analyze` shows | Cause | Change |
   |---|---|---|
   | a large share at the acceleration clamp, jitter | gains ask more than the motors may give | raise `r` ("Choosing r") |
   | a rock near the pendulum frequency √(g/L) | the accelerometer reads the robot's own acceleration as tilt | raise `alpha` (0.996 at 500 Hz) |
   | position held, mean angle away from 0 | trim | add the mean to `trim` |
   | position wandering | position hold too weak | raise `q_x` / `q_dx`, or lower `r` |

4. `just balancebot::cli disarm save` once it holds.

The rev1 run, each line one 20 s capture:

| Settings | angle RMS | at clamp | peak speed | position range |
|---|---|---|---|---|
| r 0.04, alpha 0.98 | 3.69° | 48 % | 4000 (limit) | 39 cm |
| r 10, alpha 0.98 | 1.40° | 0 % | 1164 steps/s | 4.5 cm |
| r 10, alpha 0.996 | 0.23° | 0 % | 470 steps/s | 2.0 cm |
| + trim −5.47° | 0.25° | 0 % | — | 1.2 cm (10 s) |

### Untethered run log

The robot records every run without the cable (ADR-037,
[`docs/decisions/ADR-037-balancebot-untethered-run-log.md`](../../../docs/decisions/ADR-037-balancebot-untethered-run-log.md)).
From the moment it arms until 1 s after it falls or is disarmed, core 0 samples
the same columns as `stream` into RAM, at 100 Hz by default (`log on 200` for
200 Hz, `log off` to stop). When the run ends it copies it to flash, which takes
about 0.06 s per 1.3 s of run. The CLI and LED pause meanwhile, and the auto-arm
gesture is held off until it is done. RAM holds the last 82 s at 100 Hz (41 s at
200 Hz). A longer run keeps its end, including the fall. Flash keeps the newest six
runs; `log list` shows them with their run numbers.

1. With USB and the pack connected (USB first, #1230), check `log` says `on`,
   then unplug USB.
2. Arm it on the floor and push, drive or let it fall.
3. Leave it lying for a second, then disconnect the pack.
4. Plug in USB (the XIAO runs from USB alone) and read the run:

   ```bash
   just balancebot::log-dump                     # newest run -> tmp/balancebot/log-<time>.csv
   just balancebot::log-dump n=12                # run 12 from `log list`
   just balancebot::analyze tmp/balancebot/log-<time>.csv
   ```

`log` shows whether the last save worked. A run is not saved if the robot is
re-armed within the 1 s tail, or if power drops before a FAULT or disarm is
seen (a brownout or the pack's BMS cutting out).

To look inside a run beyond `analyze` (`tools/log_inspect.py`, #1279):

```bash
just balancebot::timeline <csv> [maxrate]           # 1 s summary, rows around the fall, stretches at maxrate
just balancebot::terms <csv> K0 K1 K2 K3 <t0> <t1>  # the LQR's acceleration term by term (K from `stat`)
just balancebot::accel <csv> <t0> <t1> <s0> <s1>    # IMU-implied vs commanded acceleration; gyro wobble RMS
just balancebot::push-sim [--q-x ...] [--maxrate ...] # largest steady push survived on the model
```

`accel` shows whether the wheels kept up: an IMU-implied acceleration above
the commanded one means they turned slower than told. `push-sim` (numpy and
scipy through uv) sweeps q_x and maxrate on the point-mass model with the
acceleration and speed clamps, and prints K for q_x 400 to compare with `stat`.

### Companion link

An ESP32-S3 on J6 (D1 and D2) can drive the robot and read its state over a
serial link ([ADR-048](../../../docs/decisions/ADR-048-balancebot-esp32-s3-companion.md);
cable in [WIRING.md](WIRING.md)). Its own firmware does not exist yet. The robot
runs the same with nothing connected.

- The companion can send a speed and turn, a stop, and a disarm. It cannot arm
  the robot, change a gain or write flash.
- A drive command lasts at most 300 ms unless it is renewed. If the cable comes
  out or the companion crashes, the robot ramps to a stop and keeps balancing.
- The console's `drive` and the companion share one drive, and the latest
  command wins. `link off` ignores the companion for a tuning session.
- `stat` shows one `link:` line. If the two boards speak different protocol
  versions it says so, and only stop and disarm work until both are updated.
- `link` adds counters. `corrupt` frames or `line errors` that keep growing mean
  a bad cable or ground. A few when the companion starts are its boot text.

### Choosing r

`just balancebot::lqr-sweep <l_eff_m> <wheel_diam_m> [r...]` prints K, the
closed-loop poles and the lean at which K's angle gain alone reaches the
acceleration clamp, for each r. For the rev1 model (0.21 m, 65 mm wheels):

| r | K | clamp at | |
|---|---|---|---|
| 0.04 (default) | −134, −14.5, −23.9, −26.4 | 2.2° | jitters against the clamp |
| 10 | −27.0, −3.9, −1.56, −2.42 | 10.8° | the rev1 setting |
| 50 | −23.6, −3.4, −0.70, −1.43 | 12.4° | |

Raising r makes the robot gentler until about 10–50. Past that the angle
poles stop at the mirror of the robot's own falling pole −√(g/L), and only the
position hold keeps weakening, so the robot drifts more after a push for no
extra smoothness. The 0.04 default suits the placeholder model, not 65 mm
wheels and the 40 000 steps/s² clamp.

## Safety model

- DRV8825 nENABLE has an external 10 kΩ pull-up: drivers are **disabled**
  while the MCU boots, resets, or sits in BOOTSEL.
- Tilt cutoff: |pitch| > 30° disables the drivers (FAULT, fast LED blink);
  clears after 2 s upright.
- Low-pack cutoff (carrier PCB only): core 0 reads the pack through the divider
  on D0 (`stat` line `pack:`) ten times a second. Below 3.5 V per cell (10.5 V
  for 3S) it warns; below 3.0 V per cell (9.0 V for 3S) for 1 s it latches, and
  core 1 stops the motors with a FAULT, the same as the tilt cutoff, and
  refuses `arm` and the auto-arm gesture. The latch releases once the pack
  reads 0.3 V per cell above the cutoff (9.9 V for 3S). The FAULT also saves
  the run log (ADR-037). Set `pack_r_kohm` to the board's R3 (27 for the
  delivered boards, 22 for rev3) and `pack_cells` to the pack; a wrong
  `pack_r_kohm` reads about 18 % off. With nothing on D0 (the hand-wired
  harness) `stat` says `pack: absent`, the CSV column `pack_v` is `nan`, and
  nothing is stopped. The BMS cutoff stays the backup (ADR-038).
- Hardware watchdog (100 ms) fed only by the control loop, enabled at
  first arm — a wedged loop reboots into motors-off.
- Motors arm only via `arm` or the deliberate hold-upright-3 s gesture.

## Architecture

| Where | What |
|-------|------|
| Core 1 | 500 Hz loop: IMU burst read → complementary filter → angle PID or LQR (output = wheel **acceleration**) → integrate to step rate → PIO periods. Tilt cutoff, watchdog, flash saves. |
| Core 0 | USB CDC CLI, CSV telemetry, status LED, battery ADC, LQR gain solve, companion link. |
| PIO0 SM0/SM1 | STEP pulse trains, 30–20 000 steps/s, cycle-accurate, hold-last-rate between updates. |

Core 0 → core 1: lock-free command queue. Core 1 → core 0: seqlock
snapshot. The control loop never blocks and never prints.

`src/pin_config.h` is the pin-map source of truth; see
[WIRING.md](WIRING.md) for the full harness.
