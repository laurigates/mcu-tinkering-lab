// Balancebot compile-time configuration: loop rates, default gains, limits.
// Runtime-tunable parameters (PID gains, filter alpha, clamps) start from
// these defaults and can be overridden via the CLI and persisted to flash.
#ifndef BALANCEBOT_CONFIG_H
#define BALANCEBOT_CONFIG_H

#include "lqr.h"

// Control loop
#define CONTROL_LOOP_HZ 500
#define CONTROL_DT_S (1.0f / CONTROL_LOOP_HZ)
#define CONTROL_TICK_TIMEOUT_US 3000  // IMU INT fallback deadline (nominal tick is 2000 us)
#define VELOCITY_LOOP_DIV 5           // outer velocity loop at CONTROL_LOOP_HZ / 5 = 100 Hz

// IMU
#define IMU_I2C_BAUD 400000
#define IMU_CAL_SAMPLES 500     // gyro bias calibration, ~1 s at 500 Hz
#define IMU_CAL_BOOT_TRIES 5    // boot retries the calibration while the robot moves
#define TRIM_CAPTURE_MS 2000    // `trim capture` averages the pitch this long
#define IMU_PITCH_SIGN (+1.0f)  // flip if the robot drives into the fall

// Default filter / PID parameters (runtime-tunable)
// The complementary filter's time constant is tau = dt * alpha / (1 - alpha),
// so alpha depends on CONTROL_LOOP_HZ: 0.996 at 500 Hz is tau ~0.5 s. The
// earlier 0.98 (a 100 Hz figure) gave 0.1 s, which let the accelerometer,
// reading the robot's own back-and-forth acceleration as tilt, drive a ~1 Hz
// rock on the rev1 robot (2026-11-23 captures: angle RMS 1.40 -> 0.23 deg).
#define DEFAULT_FILTER_ALPHA 0.996f
// The PID cascade written out is the LQR's state feedback plus an integral on
// the angle, so four of its gains are the rev1 robot's LQR gains in other units
// (K = [-27.0 -3.86 -1.56 -2.42]: l_eff_m 0.21, wheel_diam_m 0.065, r 10, tuned
// 2026-11-23), rounded:
//   kp = -K0 * spm * pi/180    kd = -K1 * spm * pi/180    (spm = steps per metre)
//   vkp = K3/K0 * 180/pi / spm    vki = K2/K0 * 180/pi / spm
// Gravity alone needs kp above 1341 with 65 mm wheels; the 28 used until
// 2026-12 could not catch any lean (#742). Other wheels: scale kp and kd by
// 0.065 / diameter, vkp and vki by the inverse.
// ki is not needed to balance. It is there so that LQR -> PID is bumpless
// (ctrl_switch.h), and slow enough (kp / ki = 3.7 s) not to matter otherwise.
// tests/host/test_pid_balance.c closes the loop with these.
#define DEFAULT_ANGLE_KP 3700.0f  // (steps/s^2) per degree
#define DEFAULT_ANGLE_KI 1000.0f
#define DEFAULT_ANGLE_KD 530.0f
#define DEFAULT_VEL_KP 0.00065f  // degrees of lean per (steps/s) of wheel velocity error
#define DEFAULT_VEL_KI 0.00042f
#define DEFAULT_MAX_RATE_SPS 4000.0f  // step-rate clamp (steps/s), 2.5 rev/s at 1/8 ustep
#define DEFAULT_PITCH_TRIM_DEG 0.0f   // PARAM_VERSION 4; subtracted from the filtered pitch
#define PITCH_TRIM_MAX_DEG 10.0f      // |trim| above this is refused (CLI) or defaulted (flash)

// Default LQR model and weights (runtime-tunable, PARAM_VERSION 2). The
// values and their rationale live once, in lqr.h. ctrl_mode defaults to PID.
#define DEFAULT_L_EFF_M LQR_DEFAULT_L_EFF_M
#define DEFAULT_WHEEL_DIAM_M LQR_DEFAULT_WHEEL_DIAM_M
#define DEFAULT_STEPS_PER_REV LQR_DEFAULT_STEPS_PER_REV
#define DEFAULT_Q_THETA LQR_DEFAULT_Q_THETA
#define DEFAULT_Q_DTHETA LQR_DEFAULT_Q_DTHETA
#define DEFAULT_Q_X LQR_DEFAULT_Q_X
#define DEFAULT_Q_DX LQR_DEFAULT_Q_DX
#define DEFAULT_R LQR_DEFAULT_R

// Pack sense (#747, pack_sense.h): the carrier's D0 divider. The delivered boards
// (8d18cd8d layout) have R3 = 27 kOhm and are 3S only; rev3 has 22 kOhm.
#define DEFAULT_PACK_R_LOW_KOHM 27.0f
#define DEFAULT_PACK_CELLS 3.0f
#define PACK_POLL_MS 100  // one pack reading per poll; the cutoff clock counts these

// Fixed limits (not runtime-tunable)
#define MAX_ACCEL_SPS2 40000.0f     // acceleration clamp (steps/s^2)
#define MIN_RATE_SPS 30.0f          // below this the PIO SM is parked
#define MAX_LEAN_OFFSET_DEG 3.0f    // velocity loop authority over the angle setpoint
#define ANGLE_PID_OUT_MAX 40000.0f  // angle PID (and LQR) output clamp (steps/s^2)
// The angle PID's I term, ki * integral. About 2 deg of lean at the default kp,
// inside the 3 deg the velocity loop can answer it with, so a robot held off
// balance while armed does not charge it past what the loop can work off.
#define ANGLE_I_TERM_MAX_SPS2 8000.0f

// Driving (drive.c). At the default 0.09 m wheel and 1600 steps/rev there are
// ~5660 steps per metre, so the 4000 steps/s rate clamp is ~0.71 m/s.
// Speed and turn are fractions of max_rate_sps: cruising near the clamp would
// leave the balance law no rate to speed up with and catch a forward fall.
#define DRIVE_SPEED_MAX_FRAC 0.5f  // |speed| <= this x max_rate (~0.35 m/s)
#define DRIVE_TURN_MAX_FRAC 0.25f  // |turn| per wheel <= this x max_rate (~0.18 m/s)
// The speed ramp is what the balance law has to lean for: 1000 steps/s^2 is
// ~0.18 m/s^2, about 1 deg of lean, well inside the velocity loop's
// MAX_LEAN_OFFSET_DEG. The turn ramp adds to one wheel's acceleration and
// takes from the other's, against the stepper slew limit MAX_ACCEL_SPS2.
#define DRIVE_SPEED_ACCEL_SPS2 1000.0f
#define DRIVE_TURN_ACCEL_SPS2 2000.0f
#define DRIVE_DEFAULT_S 2.0f      // `drive` without a duration stops after this
#define DRIVE_MAX_S 30.0f         // longest duration accepted
#define DRIVE_X_LEAD_MAX_M 0.05f  // LQR position reference kept this close to the wheels

// Safety. A low pack (pack_sense.h) stops the motors with a FAULT as well, and
// arming is refused while its cutoff is latched.
// Beyond this: motors off, FAULT. 30 deg (45 until 2026-11-25, #1278): no lean
// past ~27 deg can be held under the 40000 steps/s^2 clamp with 65 mm wheels
// (g * tan(theta) <= 5.1 m/s^2), so a robot past it is lost and the wheels
// only skid at full speed until the cutoff. Re-derive if the clamp or the
// wheel diameter changes.
#define TILT_CUTOFF_DEG 30.0f
// ±3 deg (was ±1 until 2026-11-23, too narrow to hold by hand). With the trim
// set, the LQR at r = 10 catches far more than this: its angle gain alone
// reaches the acceleration clamp only at ~11 deg (README "Choosing r").
#define ARM_GESTURE_DEG 3.0f  // hold within +/- this ...
#define ARM_GESTURE_S 3.0f    // ... for this long to auto-arm from IDLE
// After `disarm`, and after `trim capture`, the gesture is held off this long
// (arm_holdoff_extend): a robot disarmed, or trimmed, while held upright
// would otherwise re-arm itself 3 s later.
#define ARM_HOLDOFF_AFTER_DISARM_S 5.0f
#define ARM_HOLDOFF_AFTER_TRIM_S 5.0f
#define FAULT_CLEAR_DEG 5.0f  // upright within this ...
#define FAULT_CLEAR_S 2.0f    // ... for this long clears FAULT to IDLE
#define WATCHDOG_TIMEOUT_MS 100

// core0 -> core1 command queue depth. `load` sends every parameter, the IMU
// mounting, the LQR gains and the controller in one burst (PARAM_COUNT + 3
// items).
#define BAL_CMD_QUEUE_DEPTH 32

// Telemetry
#define TELEMETRY_DEFAULT_HZ 25
#define BATTERY_POLL_MS 1000

// Parameter store: the SECOND-to-last 4 KB sector of a 2 MB flash.
// Not the last sector: on RP2350 A2, UF2s carry a picotool workaround
// block for erratum RP2350-E10 that erases the last flash block on every
// download — the last sector would lose saved gains on each reflash.
// Hard-pinned to the 2 MB Seeed spec (the pico-sdk board header wrongly
// claims 4 MB).
#define PARAM_FLASH_OFFSET ((2u * 1024u * 1024u) - 2u * 4096u)

// Untethered run log (ADR-037). Core 0 samples the snapshot into a RAM ring
// while the robot balances and copies the run to flash once it has ended.
#define LOG_DEFAULT_HZ 100
#define LOG_MAX_HZ 200           // the core-0 loop sleeps 1 ms; telemetry's cap too
#define LOG_CAPACITY_ROWS 8192u  // 32 B each = 256 KB of RAM: 82 s at 100 Hz, 41 s at 200 Hz
#define LOG_TAIL_S 1.0f          // recorded after RUN ends, so the fall is in the log
// Seconds of auto-arm hold-off asked for per flash sector written, over a
// 1 s floor: a 4 KB erase is ~45 ms typical, the program a few ms more.
#define LOG_SAVE_HOLDOFF_S_PER_SECTOR 0.1f
// The log's flash region, ending where the param sector begins: LOG_SLOTS
// slots, each one header sector then the rows of one run, 65 sectors (260 KB).
// The newest LOG_SLOTS runs are kept; a save overwrites the oldest (#1277).
// Six slots are 1560 KB, from 0x78000; the image ends near 0x21000. The top
// slot sits where the single-run log was, so a log saved before #1277 reads
// as one of the six.
#define LOG_SLOT_SIZE (4096u + LOG_CAPACITY_ROWS * 32u)
#define LOG_SLOTS 6u
#define LOG_FLASH_SIZE (LOG_SLOTS * LOG_SLOT_SIZE)
#define LOG_FLASH_OFFSET (PARAM_FLASH_OFFSET - LOG_FLASH_SIZE)

#endif  // BALANCEBOT_CONFIG_H
