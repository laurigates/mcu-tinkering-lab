# CLAUDE.md - balancebot

Project-specific guidance for Claude Code. See repo-root `CLAUDE.md` for
monorepo-wide conventions, and the canonical design documents:

- [PRD-012: Balancebot](../../../docs/requirements/PRD-012-balancebot.md)
- [ADR-018: Pico SDK Toolchain and Balancebot Architecture](../../../docs/decisions/ADR-018-pico-sdk-balancebot.md)
- [ADR-026: LQR With a Live, Bumpless PID/LQR Switch](../../../docs/decisions/ADR-026-balancebot-lqr-live-switch.md)

## What this project is

A two-wheel self-balancing robot on a Seeed XIAO RP2350 with an MPU6050
IMU and two DRV8825/NEMA17 steppers. **This is a Pico SDK project, not
ESP-IDF** — no sdkconfig, no idf.py; plain CMake with
`PICO_BOARD=seeed_xiao_rp2350`, built in the `pico-sdk` compose service
(recipes from `tools/pico.just`).

## Architecture

```
core 1 (hard real-time, 500 Hz):  MPU6050 → complementary filter → angle PID
                                  or LQR (output = wheel ACCELERATION) →
                                  integrate → step rate → PIO0 SM0/SM1 pulses
core 0 (soft):                    USB CDC CLI + CSV telemetry + LED + battery
                                  + LQR gain solve (double, ~2.1 KB stack)
                                  + companion link (UART0 TX, UART1 RX)
```

- core0 → core1: `pico_util` queue of `balance_cmd_t` (see `src/ipc.h`)
- core1 → core0: seqlock'd `balance_snapshot_t`
- `src/pin_config.h` is the pin-map source of truth (mirror: `WIRING.md`)
- **Carrier PCB** (`hardware/carrier/`): its schematic is generated from
  `hardware.toml` and the parts registry by `tools/kicad` (ADR-027); the board
  is placed and routed from the same netlist and `board.toml`. Recipes:
  `just balancebot::carrier-schematic`, `carrier-check` (KiCad 10.0.6; writes
  the check stamp CI verifies), `carrier-board`, `carrier-fab`. See the
  `carrier-pcb` skill and `hardware/carrier/README.md`.

## Bring-up and tuning on the robot

Use the `balancebot-tuning` skill (`.claude/skills/balancebot-tuning/`): sign
checks, the capture, `analyze`, one-live-change loop, and the bench traps
(wheels in the air run away by design, a held I2C bus shows as tick 0, USB
before the battery). The procedure itself is in README "Tuning loop".

## Build / test

```bash
just balancebot::build   # containerized, → build/balancebot.uf2
just balancebot::test    # host unit tests: pid, imu_filter, crc32, lqr, param_record, arm_gate, cli_gate, imu_cal, drive, log_record, pack_sense, ctrl_switch, step_count, link_codec, link_session, pid_balance
```

`pid.c`, `imu_filter.c`, `crc32.c`, `lqr.c`, `param_record.c`, `arm_gate.c`,
`cli_gate.c`, `imu_cal.c`, `drive.c`, `log_record.c`, `pack_sense.c`, `ctrl_switch.c`,
`step_count.c` and `link_session.c` are **pure C with no SDK includes** so the host tests can compile
them — keep them that way. The gyro calibration's stillness judgement and
`trim capture`'s average live in `imu_cal.c`; keep `mpu6050_calibrate_gyro()`
and `cmd_trim()` calling it. Core 1's CMD_ARM and CMD_SET_IMU_MOUNT decisions live
in `arm_gate.c` for that reason; keep `handle_command()` calling it. The CLI's
`arm`, `mount` and `load` refusals, and what `arm` and a sent mount report
once core 1 drained them, live in `cli_gate.c` (with the `rate`, `cal` and `ctrl` refusals and
what `ctrl` reports); keep `cmd_arm()`, `cmd_mount()`, `cmd_ctrl()`,
`adopt_mount()` and the `load` branch calling it. Why core 1 left RUN for FAULT
(`run_fault_cause()`, in `arm_gate.c`) is recorded in the snapshot's `fault_cause`
in the tick it faulted; report from that, not from a later tick's `imu_ok`. The live PID/LQR switch
(CMD_SET_CONTROLLER and the LQR->PID back-calculation tick) lives in
`ctrl_switch.c`; keep `handle_command()` and the RUN branch calling it. `param_store.c` only moves `param_record.c`'s bytes to and from flash.
The carrier's pack-voltage sense (#747) follows the same split: `pack_sense.c`
holds the divider scale, the absent judgement and the warning and cutoff
monitor, `pack.c` reads D0 on core 0 and sends core 1 `CMD_SET_PACK_LOW`, and
core 1 FAULTs in RUN and refuses to arm while it is set. The untethered run log (ADR-037) follows the same split: `log_record.c` holds
the row format, ring, session and header, `log_store.c` only moves its bytes,
and `log.c` samples on core 0. `stream` formats its rows with
`log_row_format_csv()`, so `log dump` and a USB capture stay identical.

`link/link_codec.c` is the frame codec and message set for the ESP32-S3
companion (ADR-048). Both firmwares compile that one copy, so it includes no SDK,
no ESP-IDF and nothing from `src/`. The wire format is in its header. Changing
a message other than `HELLO`, `STOP` or `DISARM`, or adding one, bumps
`LINK_PROTOCOL_VERSION`; those three may only grow at the end. It has no message
that arms, sets a gain or writes flash; keep it so. The controller's
side is `src/link_session.c` (pure: which messages become commands, what is due
to be sent) and `src/link_uart.c` (UARTs, interrupt and rings, core 0 only).
Its commands go through the existing queue; core 1 knows nothing of the link,
and only counts steps (`step_count.c`).

## Don't

- Don't `printf` (or block on anything) in `balance_control.c`'s loop or
  anything it calls on core 1 — telemetry goes through the snapshot;
  printing belongs to core 0.
- Don't touch flash while state is RUN — a sector erase stalls XIP on
  both cores mid-balance. `CMD_SAVE` is already gated to IDLE/FAULT.
  The run log saves only after a run ends, with the auto-arm gesture held
  off and a RUN check before every sector (`log_store_save()`); keep both.
- Don't drive the DRV8825s from CPU-timed GPIO — step pulses come from
  the PIO program (`src/stepper.pio`); rate changes go through
  `stepper_set_rate()`, which owns the accel slew and direction-reversal
  rules.
- Don't reorder the boot sequence in `main.c` — nENABLE must be driven
  high before anything else initializes.
- Don't talk to the MPU6050 outside `mpu6050.c`, and don't call its
  functions from core 0 after `multicore_launch_core1()` — core 1 owns
  the I2C bus.
- Don't add `sdkconfig` / ESP-IDF patterns here; shared Pico recipes live
  in `tools/pico.just`, and the SDK pin lives in `Dockerfile.pico` +
  `.github/workflows/_ci-build-pico.yml` (bump both together).
- Don't rely on internal GPIO pull-downs — broken on the A2 stepping
  (RP2350-E9); use external pulls or actively driven lines.
- Don't call `lqr_solve()` from core 1 or from anything the loop reaches —
  it is double math (the M33 FPU is single precision; double goes through
  SDK routines) with ~2.1 KB of stack. Core 0
  solves; core 1 receives K as one `CMD_SET_LQR_GAINS` item. Keep core-1 code
  float-only (`-Wdouble-promotion` is on for the loop's sources).
- Don't reorder `balance_params_t`'s first seven floats — they are the v1
  flash record, and `param_record.c` migrates from that prefix. Add new
  fields at the end and bump `PARAM_VERSION` with a migration and a test.
- Don't move the param store to the last flash sector — UF2 downloads
  erase it (picotool RP2350-E10 workaround block).
- Don't edit `balancebot-carrier.kicad_sch` in KiCad; change `hardware.toml`
  or the parts registry (`docs/reference/parts/`) and run
  `just balancebot::carrier-schematic`. Don't hand-edit the `.kicad_pcb` or
  `balancebot-carrier.check.json` either: re-place with `carrier-board`, then
  `carrier-check` rewrites the stamp.
