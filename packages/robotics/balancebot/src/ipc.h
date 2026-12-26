// Core0 <-> core1 exchange types. Commands and parameter updates travel
// core0 -> core1 through a pico_util queue; state travels core1 -> core0
// through a seqlock'd snapshot (see balance_control.c). Neither direction
// blocks the control loop.
#ifndef BALANCEBOT_IPC_H
#define BALANCEBOT_IPC_H

#include <stdbool.h>
#include <stdint.h>

#include "imu_filter.h"
#include "lqr.h"

// Which law drives the wheels in RUN. Stored in balance_params_t (uint32_t
// so the struct stays all 4-byte fields with no padding in the flash record).
typedef enum {
    CTRL_PID = 0,
    CTRL_LQR = 1,
} ctrl_mode_t;

// Runtime-tunable parameter set. Lives in the param store (flash) and in a
// live copy on each core; this struct is also the flash record payload.
typedef struct {
    float angle_kp;  // (steps/s^2) per degree
    float angle_ki;
    float angle_kd;
    float vel_kp;  // degrees of lean per (steps/s) of velocity error
    float vel_ki;
    float filter_alpha;
    float max_rate_sps;
    // ---- v2 (PARAM_VERSION 2): LQR. The fields above are the v1 record and
    // must stay a prefix (param_record.c asserts it). K is not stored: core 0
    // re-solves it from these at boot and on every change.
    uint32_t ctrl_mode;   // ctrl_mode_t
    float l_eff_m;        // equivalent pendulum length (m)
    float wheel_diam_m;   // wheel diameter (m)
    float steps_per_rev;  // microsteps per wheel revolution
    float q_theta;        // LQR state weights (diagonal Q) ...
    float q_dtheta;
    float q_x;
    float q_dx;
    float r;  // ... and input weight
    // ---- v3 (PARAM_VERSION 3): IMU mounting. The v2 fields above stay a
    // prefix; a v2 record migrates with imu_mount = IMU_MOUNT_UP.
    uint32_t imu_mount;  // imu_mount_t
    // ---- v4 (PARAM_VERSION 4): pitch trim. The v3 fields above stay a
    // prefix; a v3 record migrates with pitch_trim_deg = 0.
    float pitch_trim_deg;  // pitch read at the balance point; subtracted from every sample
    // ---- v5 (PARAM_VERSION 5): pack sense (#747). The v4 fields above stay a
    // prefix; a v4 record migrates with the delivered boards' divider and 3S.
    float pack_r_low_kohm;  // R3 of the D0 pack divider (R2 is 100 kOhm): 27 delivered, 22 rev3
    float pack_cells;       // cell count the low-pack warning and cutoff scale with
} balance_params_t;

typedef enum {
    BAL_STATE_IDLE = 0,   // disarmed, waiting for arm gesture or CLI
    BAL_STATE_RUN = 1,    // balancing
    BAL_STATE_FAULT = 2,  // tilt or low-pack cutoff tripped; clears after upright hold
} balance_state_t;

// Why core 1 last left RUN for FAULT (run_fault_cause(), arm_gate.h). Set in
// the tick it faulted and cleared on the next arm, so a later tick's imu_ok
// cannot turn an IMU fault into a tilt one (#1128).
typedef enum {
    FAULT_CAUSE_NONE = 0,
    FAULT_CAUSE_TILT = 1,      // pitch past TILT_CUTOFF_DEG
    FAULT_CAUSE_IMU = 2,       // the IMU read failed
    FAULT_CAUSE_PACK_LOW = 3,  // core 0's pack cutoff latch (CMD_SET_PACK_LOW)
} fault_cause_t;

typedef enum {
    CMD_SET_PARAM = 0,  // param_id + value
    CMD_ARM = 1,        // refused while a still IMU reads upside down
    CMD_DISARM = 2,
    CMD_CALIBRATE = 3,       // gyro bias cal (IDLE only)
    CMD_SAVE = 4,            // persist params to flash (IDLE/FAULT only)
    CMD_OPEN_LOOP_RATE = 5,  // param_id = motor (0/1), value = steps/s (IDLE only)
    CMD_SET_LQR_GAINS = 6,   // lqr_K = all four gains in one item (atomic handoff)
    CMD_SET_CONTROLLER = 7,  // ctrl_mode; LQR is refused while no valid K is held
    CMD_SET_IMU_MOUNT = 8,   // imu_mount (imu_mount_t); refused in RUN
    CMD_HOLD_OFF_ARM = 9,    // value = seconds the auto-arm gesture is ignored
    CMD_DRIVE = 10,          // drive (drive.h); RUN only, cleared on any state change
    CMD_SET_PACK_LOW = 11,   // value != 0: pack cutoff latched (FAULT in RUN, no arming)
} command_id_t;

typedef enum {
    PARAM_ANGLE_KP = 0,
    PARAM_ANGLE_KI,
    PARAM_ANGLE_KD,
    PARAM_VEL_KP,
    PARAM_VEL_KI,
    PARAM_FILTER_ALPHA,
    PARAM_MAX_RATE,
    PARAM_L_EFF,
    PARAM_WHEEL_DIAM,
    PARAM_STEPS_PER_REV,
    PARAM_Q_THETA,
    PARAM_Q_DTHETA,
    PARAM_Q_X,
    PARAM_Q_DX,
    PARAM_R,
    PARAM_PITCH_TRIM,
    PARAM_PACK_R_LOW,
    PARAM_PACK_CELLS,
    PARAM_COUNT,
} param_id_t;

typedef struct {
    uint8_t cmd;       // command_id_t
    uint8_t param_id;  // param_id_t or motor index
    union {
        float value;         // CMD_SET_PARAM, CMD_OPEN_LOOP_RATE, CMD_SET_PACK_LOW
        float lqr_K[LQR_N];  // CMD_SET_LQR_GAINS, u = -(K . s) in m/s^2
        uint8_t ctrl_mode;   // CMD_SET_CONTROLLER (ctrl_mode_t)
        uint8_t imu_mount;   // CMD_SET_IMU_MOUNT (imu_mount_t)
        struct {             // CMD_DRIVE; core 1 clamps all three
            float speed_sps;
            float turn_sps;
            float seconds;
        } drive;
    };
} balance_cmd_t;

// Telemetry snapshot, written by core1 each tick under a sequence counter
// (odd = write in progress). Core0 re-reads until it sees a stable even seq.
typedef struct {
    uint32_t seq;
    uint32_t tick;           // control-loop tick counter
    uint8_t state;           // balance_state_t
    uint32_t gesture_ticks;  // consecutive ticks inside the auto-arm (or FAULT-clear) window
    bool imu_ok;             // last IMU read succeeded
    bool save_ok;            // result of the last CMD_SAVE
    uint32_t save_count;     // increments on every completed CMD_SAVE
    float pitch_deg;
    float gyro_dps;        // pitch rate
    float rate_cmd_sps;    // commanded wheel rate (signed)
    float angle_setpoint;  // including velocity-loop lean offset
    float loop_us;         // measured loop body duration
    uint8_t ctrl_mode;     // ctrl_mode_t actually driving the loop
    bool lqr_k_valid;      // core 1 holds a K (so LQR may be selected)
    float lqr_K[LQR_N];    // the K core 1 is using / would use
    float pos_m;           // wheel travel since arming (commanded), m
    // Drive (drive.h): the ramped references the balance law is following,
    // and the seconds left before the targets drop to 0.
    float drive_speed_sps;
    float drive_turn_sps;
    float drive_remaining_s;
    uint8_t imu_mount;  // imu_mount_t core 1 is applying
    // Steps commanded to each wheel since boot, forward positive (step_count.h);
    // the companion works out its heading from their difference (ADR-048).
    int32_t steps_left;
    int32_t steps_right;

    // Last sample's gravity check under that tick's imu_mount (zeroed if the
    // read failed).
    imu_gravity_check_t gravity;
    // CMD_ARMs core 1 refused because a still IMU read upside down under the
    // mount it applied, and the body Z of the last one. Core 0 compares the
    // count across an `arm` to report a refusal its own check did not catch.
    uint32_t arm_refusals;
    float arm_refused_up_g;
    // Last gyro calibration's result (imu_cal_status_t) and how many have
    // run, boot retries included; core 0 compares the count across a `cal`.
    uint8_t gyro_cal;
    uint32_t gyro_cal_count;
    // Held-I2C-line recoveries since boot (mpu6050_bus_recoveries()).
    uint32_t imu_bus_recoveries;
    // Ticks left of the auto-arm hold-off (0 when the gesture can arm).
    uint32_t arm_holdoff_ticks;
    // The pack cutoff core 0 handed over (CMD_SET_PACK_LOW) is in force.
    bool pack_low;
    // True while core 1 is still in its startup (IMU init and the boot gyro
    // calibration, up to IMU_CAL_BOOT_TRIES s), before its loop's first tick.
    bool core1_starting;
    // Why the last FAULT was entered (fault_cause_t) and the pitch in that
    // tick (stale when the cause is the IMU). NONE until the first fault, and
    // again from each arm.
    uint8_t fault_cause;
    float fault_pitch_deg;
} balance_snapshot_t;

#endif  // BALANCEBOT_IPC_H
