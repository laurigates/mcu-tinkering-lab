#include "balance_control.h"

#include <math.h>
#include <string.h>

#include "arm_gate.h"
#include "config.h"
#include "ctrl_switch.h"
#include "drive.h"
#include "hardware/watchdog.h"
#include "imu_filter.h"
#include "lqr.h"
#include "mpu6050.h"
#include "pack_sense.h"
#include "param_record.h"
#include "param_store.h"
#include "pico/flash.h"
#include "pico/stdlib.h"
#include "pico/util/queue.h"
#include "pid.h"
#include "step_count.h"
#include "stepper.h"

// ---- shared state ----------------------------------------------------------

static queue_t cmd_queue;
static volatile balance_snapshot_t snapshot;

static balance_params_t params;  // live copy, core1-owned after launch

// ---- core-1 private state --------------------------------------------------

static imu_filter_t filter;
static pid_t angle_pid;
static pid_t vel_pid;
static balance_state_t state = BAL_STATE_IDLE;
static float wheel_rate_sps;   // integrated controller output (signed, steps/s)
static float angle_setpoint;   // deg, 0 + velocity-loop lean offset (PID only)
static float wheel_pos_steps;  // integrated wheel_rate_sps since entering RUN
static float last_accel_sps2;  // last applied controller output (steps/s^2)

// LQR. Float only on this core: the double solve happens on core 0 and the
// result arrives as one CMD_SET_LQR_GAINS item, so K never changes mid-tick
// and is never half-updated.
static ctrl_switch_t ctrl_sw;  // law in use, LQR reference, LQR->PID pending
static float lqr_K[LQR_N];
static bool lqr_k_valid;
static float steps_per_m;  // from steps_per_rev and wheel_diam_m
static drive_t drive;      // speed/turn references; zeroed on every state change
static float open_loop_sps[STEPPER_COUNT];
static step_count_t step_count[STEPPER_COUNT];  // since boot
static uint32_t gesture_ticks;                  // consecutive ticks satisfying arm/clear condition
static arm_gate_t arm_gate;                     // last raw sample and CMD_ARM's gravity gate
static bool pack_low;                           // core 0's pack cutoff latch (CMD_SET_PACK_LOW)
static fault_cause_t fault_cause;               // why the last FAULT was entered; cleared on arming
static float fault_pitch_deg;                   // the pitch in that tick
static bool save_ok;
static uint32_t save_count;
static bool watchdog_started;
static imu_cal_status_t gyro_cal = IMU_CAL_PENDING;
static uint32_t gyro_cal_count;
static bool core1_starting = true;  // until the loop's first tick
static uint32_t now_tick;           // the loop's tick, for commands drained in it
static uint32_t arm_holdoff_until;  // auto-arm gesture ignored before this tick

static void hold_off_arm(float seconds)
{
    arm_holdoff_until =
        arm_holdoff_extend(now_tick, arm_holdoff_until, seconds, (uint32_t)CONTROL_LOOP_HZ);
}

static void calibrate_gyro(void)
{
    gyro_cal = mpu6050_calibrate_gyro(IMU_CAL_SAMPLES);
    gyro_cal_count++;
}

static void apply_gains(void)
{
    angle_pid.kp = params.angle_kp;
    angle_pid.ki = params.angle_ki;
    angle_pid.kd = params.angle_kd;
    pid_limit_i_term(&angle_pid, ANGLE_I_TERM_MAX_SPS2);  // integral_max follows ki
    vel_pid.kp = params.vel_kp;
    vel_pid.ki = params.vel_ki;
    pid_limit_i_term(&vel_pid, MAX_LEAN_OFFSET_DEG);  // integral_max follows vki
    filter.alpha = params.filter_alpha;
    steps_per_m = lqr_steps_per_metre(params.steps_per_rev, params.wheel_diam_m);
}

// A model value the unit conversion divides by must stay positive and finite;
// core 0 validates before sending, this is the last line.
static bool positive(float v)
{
    return isfinite(v) && v > 0.0f;
}

void balance_control_init(const balance_params_t *initial)
{
    params = *initial;
    // Fail closed: core 1 starts on the PID and switches to LQR only when a
    // CMD_SET_CONTROLLER arrives after a valid CMD_SET_LQR_GAINS.
    params.ctrl_mode = CTRL_PID;
    ctrl_switch_init(&ctrl_sw);
    lqr_k_valid = false;
    steps_per_m = lqr_steps_per_metre(params.steps_per_rev, params.wheel_diam_m);
    queue_init(&cmd_queue, sizeof(balance_cmd_t), BAL_CMD_QUEUE_DEPTH);
    memset((void *)&snapshot, 0, sizeof snapshot);
}

bool balance_control_send_cmd(const balance_cmd_t *cmd)
{
    return queue_try_add(&cmd_queue, cmd);
}

bool balance_control_send_cmds(const balance_cmd_t *cmds, unsigned n)
{
    // Core 0 is the only producer, so free space can only grow between this
    // check and the adds: all n land, or none do.
    if (BAL_CMD_QUEUE_DEPTH - queue_get_level(&cmd_queue) < n) {
        return false;
    }
    for (unsigned i = 0; i < n; i++) {
        if (!queue_try_add(&cmd_queue, &cmds[i])) {
            return false;
        }
    }
    return true;
}

void balance_control_get_snapshot(balance_snapshot_t *out)
{
    uint32_t seq1;
    uint32_t seq2;
    do {
        seq1 = snapshot.seq;
        __compiler_memory_barrier();
        memcpy(out, (const void *)&snapshot, sizeof *out);
        __compiler_memory_barrier();
        seq2 = snapshot.seq;
    } while (seq1 != seq2 || (seq1 & 1u));
}

// ---- core-1 implementation -------------------------------------------------

static void publish(uint32_t tick, bool imu_ok, float pitch, float gyro, float loop_us)
{
    snapshot.seq++;  // odd: write in progress
    __compiler_memory_barrier();
    snapshot.tick = tick;
    snapshot.state = (uint8_t)state;
    snapshot.gesture_ticks = gesture_ticks;
    snapshot.imu_ok = imu_ok;
    snapshot.save_ok = save_ok;
    snapshot.save_count = save_count;
    snapshot.pitch_deg = pitch;
    snapshot.gyro_dps = gyro;
    snapshot.rate_cmd_sps = wheel_rate_sps;
    snapshot.angle_setpoint = angle_setpoint;
    snapshot.loop_us = loop_us;
    snapshot.ctrl_mode = (uint8_t)ctrl_sw.mode;
    snapshot.lqr_k_valid = lqr_k_valid;
    for (int i = 0; i < LQR_N; i++) {
        snapshot.lqr_K[i] = lqr_K[i];
    }
    snapshot.pos_m = wheel_pos_steps / steps_per_m;
    snapshot.drive_speed_sps = drive.speed_ref_sps;
    snapshot.drive_turn_sps = drive.turn_ref_sps;
    snapshot.drive_remaining_s = drive.remaining_s;
    snapshot.imu_mount = (uint8_t)params.imu_mount;
    snapshot.steps_left = step_count[STEPPER_LEFT].steps;
    snapshot.steps_right = step_count[STEPPER_RIGHT].steps;
    snapshot.gravity = arm_gate.check;
    snapshot.arm_refusals = arm_gate.refusals;
    snapshot.arm_refused_up_g = arm_gate.refused_up_g;
    snapshot.gyro_cal = (uint8_t)gyro_cal;
    snapshot.gyro_cal_count = gyro_cal_count;
    snapshot.imu_bus_recoveries = mpu6050_bus_recoveries();
    snapshot.arm_holdoff_ticks =
        arm_gesture_held_off(tick, arm_holdoff_until) ? arm_holdoff_until - tick : 0u;
    snapshot.pack_low = pack_low;
    snapshot.fault_cause = (uint8_t)fault_cause;
    snapshot.fault_pitch_deg = fault_pitch_deg;
    snapshot.core1_starting = core1_starting;
    __compiler_memory_barrier();
    snapshot.seq++;  // even: stable
}

static void enter_state(balance_state_t next)
{
    if (next == state) {
        return;
    }
    drive_reset(&drive);  // a drive never outlives the RUN it was sent in
    if (next == BAL_STATE_RUN) {
        pid_reset(&angle_pid);
        pid_reset(&vel_pid);
        wheel_rate_sps = 0.0f;
        angle_setpoint = 0.0f;
        wheel_pos_steps = 0.0f;
        last_accel_sps2 = 0.0f;
        fault_cause = FAULT_CAUSE_NONE;
        fault_pitch_deg = 0.0f;
        ctrl_switch_on_run(&ctrl_sw);
        stepper_enable(true);
        if (!watchdog_started) {
            // Enabled on first arm so bench work (flash saves, gyro cal)
            // isn't racing a 100 ms deadline. A stalled loop reboots the
            // chip; the external nENABLE pull-up keeps motors off through
            // the reboot.
            watchdog_enable(WATCHDOG_TIMEOUT_MS, true);
            watchdog_started = true;
        }
    } else {
        stepper_enable(false);
        open_loop_sps[STEPPER_LEFT] = 0.0f;
        open_loop_sps[STEPPER_RIGHT] = 0.0f;
    }
    gesture_ticks = 0;
    state = next;
}

static void handle_command(const balance_cmd_t *cmd)
{
    switch ((command_id_t)cmd->cmd) {
        case CMD_SET_PARAM:
            switch ((param_id_t)cmd->param_id) {
                case PARAM_ANGLE_KP:
                    params.angle_kp = cmd->value;
                    break;
                case PARAM_ANGLE_KI:
                    params.angle_ki = cmd->value;
                    break;
                case PARAM_ANGLE_KD:
                    params.angle_kd = cmd->value;
                    break;
                case PARAM_VEL_KP:
                    params.vel_kp = cmd->value;
                    break;
                case PARAM_VEL_KI:
                    params.vel_ki = cmd->value;
                    break;
                case PARAM_FILTER_ALPHA:
                    params.filter_alpha = cmd->value;
                    break;
                case PARAM_MAX_RATE:
                    params.max_rate_sps = cmd->value;
                    break;
                // Model and weights: the gains arrive separately (core 0
                // solves); these are kept for CMD_SAVE and the steps<->metres
                // scale.
                case PARAM_L_EFF:
                    params.l_eff_m = cmd->value;
                    break;
                case PARAM_WHEEL_DIAM:
                    if (positive(cmd->value)) {
                        params.wheel_diam_m = cmd->value;
                    }
                    break;
                case PARAM_STEPS_PER_REV:
                    if (positive(cmd->value)) {
                        params.steps_per_rev = cmd->value;
                    }
                    break;
                case PARAM_Q_THETA:
                    params.q_theta = cmd->value;
                    break;
                case PARAM_Q_DTHETA:
                    params.q_dtheta = cmd->value;
                    break;
                case PARAM_Q_X:
                    params.q_x = cmd->value;
                    break;
                case PARAM_Q_DX:
                    params.q_dx = cmd->value;
                    break;
                case PARAM_R:
                    params.r = cmd->value;
                    break;
                case PARAM_PITCH_TRIM:
                    if (pitch_trim_valid(cmd->value)) {
                        params.pitch_trim_deg = cmd->value;
                    }
                    break;
                // Core 0 reads and judges the pack; core 1 keeps these only so
                // CMD_SAVE writes the whole record.
                case PARAM_PACK_R_LOW:
                    if (pack_r_low_valid(cmd->value)) {
                        params.pack_r_low_kohm = cmd->value;
                    }
                    break;
                case PARAM_PACK_CELLS:
                    if (pack_cells_valid(cmd->value)) {
                        params.pack_cells = cmd->value;
                    }
                    break;
                default:
                    break;
            }
            apply_gains();
            break;
        case CMD_ARM:
            // A still IMU reading upside down is a wrong `mount`; core 0
            // checks first, this is the last line, and a refusal is counted
            // in the snapshot for core 0 to report. arm_gate_allows() takes
            // the mount as it stands now, so a CMD_SET_IMU_MOUNT drained just
            // ahead in this tick counts.
            if (state == BAL_STATE_IDLE && !pack_low &&
                arm_gate_allows(&arm_gate, params.imu_mount)) {
                enter_state(BAL_STATE_RUN);
            }
            break;
        case CMD_DISARM:
            enter_state(BAL_STATE_IDLE);
            // Disarmed while held upright, the gesture would re-arm it 3 s on.
            hold_off_arm(ARM_HOLDOFF_AFTER_DISARM_S);
            break;
        case CMD_SET_PACK_LOW:
            // The cutoff itself is checked in the RUN branch each tick.
            pack_low = cmd->value != 0.0f;
            break;
        case CMD_HOLD_OFF_ARM:
            hold_off_arm(cmd->value);
            break;
        case CMD_DRIVE:
            // Core 0 checks the state first and reports; this is the last line.
            if (state == BAL_STATE_RUN) {
                drive_command(&drive, cmd->drive.speed_sps, cmd->drive.turn_sps, cmd->drive.seconds,
                              DRIVE_SPEED_MAX_FRAC * params.max_rate_sps,
                              DRIVE_TURN_MAX_FRAC * params.max_rate_sps);
            }
            break;
        case CMD_CALIBRATE:
            if (state == BAL_STATE_IDLE) {
                calibrate_gyro();
                imu_filter_reset(&filter);
            }
            break;
        case CMD_SAVE:
            if (state != BAL_STATE_RUN) {
                // Sector erase stalls this core ~45 ms; start with a full
                // watchdog budget (no-op if the watchdog isn't running yet).
                watchdog_update();
                save_ok = param_store_save(&params);
                save_count++;
            }
            break;
        case CMD_SET_LQR_GAINS: {
            bool ok = true;
            for (int i = 0; i < LQR_N; i++) {
                ok = ok && isfinite(cmd->lqr_K[i]);
            }
            if (ok) {
                for (int i = 0; i < LQR_N; i++) {
                    lqr_K[i] = cmd->lqr_K[i];
                }
                lqr_k_valid = true;
            }
            break;
        }
        case CMD_SET_CONTROLLER:
            // A refusal (no valid K, or no steps<->metres scale) leaves the
            // law as it was; core 0 checks first and reports why. LQR -> PID's
            // back-calculation needs this tick's pitch, so it runs in the RUN
            // branch below.
            if (ctrl_switch_request(&ctrl_sw, (ctrl_mode_t)cmd->ctrl_mode, lqr_k_valid, steps_per_m,
                                    state == BAL_STATE_RUN, wheel_pos_steps, &angle_setpoint)) {
                params.ctrl_mode = (uint32_t)ctrl_sw.mode;
            }
            break;
        case CMD_SET_IMU_MOUNT:
            // Changing the axes mid-balance would swing the pitch 180 degrees;
            // core 0 checks first and reports, this is the last line.
            if (arm_gate_mount_accepted(params.imu_mount, cmd->imu_mount, state == BAL_STATE_RUN)) {
                params.imu_mount = cmd->imu_mount;
                imu_filter_reset(&filter);  // snap to the new axes, don't converge
            }
            break;
        case CMD_OPEN_LOOP_RATE:
            if (state == BAL_STATE_IDLE && cmd->param_id < STEPPER_COUNT) {
                open_loop_sps[cmd->param_id] = cmd->value;
                stepper_enable(open_loop_sps[STEPPER_LEFT] != 0.0f ||
                               open_loop_sps[STEPPER_RIGHT] != 0.0f);
            }
            break;
        default:
            break;
    }
}

// Wait for the IMU data-ready rising edge, with a deadline fallback. Edge
// detection (rather than level) keeps the loop paced even if the INT line
// is stuck high — e.g. a disconnected sensor floating at ~2.2 V via the
// RP2350-E9 leakage — in which case ticks degrade to the timeout rate.
static void wait_for_sample(void)
{
    static bool armed;  // saw INT low since the last serviced sample
    absolute_time_t deadline = make_timeout_time_us(CONTROL_TICK_TIMEOUT_US);
    while (absolute_time_diff_us(get_absolute_time(), deadline) > 0) {
        if (!mpu6050_data_ready()) {
            armed = true;  // INT is latched until read; low means "serviced"
        } else if (armed) {
            armed = false;
            return;
        }
        tight_loop_contents();
    }
}

void balance_control_core1_main(void)
{
    // The other core writes flash (via CMD_SAVE handled *here* — but core 0
    // may also be interrupted); register this core as flash-safe cooperative.
    flash_safe_execute_core_init();

    stepper_init();

    imu_filter_init(&filter, params.filter_alpha);
    pid_init(&angle_pid, params.angle_kp, params.angle_ki, params.angle_kd, 0.0f,
             ANGLE_PID_OUT_MAX);
    pid_limit_i_term(&angle_pid, ANGLE_I_TERM_MAX_SPS2);
    // Both limits bound the I term, not the raw integral, which
    // pid_limit_i_term() scales by ki.
    pid_init(&vel_pid, params.vel_kp, params.vel_ki, 0.0f, 0.0f, MAX_LEAN_OFFSET_DEG);
    pid_limit_i_term(&vel_pid, MAX_LEAN_OFFSET_DEG);

    // Publish before the slow startup, so `stat` shows core 1 starting rather
    // than an untouched snapshot that reads like a hang.
    publish(0, false, 0.0f, 0.0f, 0.0f);
    bool imu_present = mpu6050_init();
    if (imu_present) {
        // Powered on while handled, one window would average the motion into
        // the bias; retry a few seconds, then go on with what we have
        // (`stat` shows it, `cal` repeats it).
        for (int i = 0; i < IMU_CAL_BOOT_TRIES; i++) {
            calibrate_gyro();
            publish(0, false, 0.0f, 0.0f, 0.0f);  // each try's result
            if (gyro_cal == IMU_CAL_OK) {
                break;
            }
        }
    }
    core1_starting = false;

    uint32_t tick = 0;
    const float dt = CONTROL_DT_S;

    while (true) {
        wait_for_sample();
        absolute_time_t t0 = get_absolute_time();

        now_tick = tick;
        balance_cmd_t cmd;
        while (queue_try_remove(&cmd_queue, &cmd)) {
            handle_command(&cmd);
        }

        mpu6050_sample_t s;
        bool imu_ok = imu_present && mpu6050_read(&s);

        float pitch = snapshot.pitch_deg;
        float gyro_rate = 0.0f;
        if (imu_ok) {
            // Pitch rotates about Y. imu_mount_accel() maps the sensor's X/Z
            // to body forward/up (component side down = turned 180 degrees
            // about Y, so X and Z negate; gyro Y keeps its sign). The filter
            // runs in that body convention; IMU_PITCH_SIGN maps it to
            // "positive = falling forward" once, here. The trim moves 0 to the
            // balance point, for the controllers, the cutoff, the gestures and
            // telemetry alike; the arm gate's gravity check reads raw accel.
            imu_body_accel_t a = imu_mount_accel(params.imu_mount, s.accel_g[0], s.accel_g[2]);
            float raw = imu_filter_update(&filter, a.forward_g, a.up_g, s.gyro_dps[1], dt);
            pitch = IMU_PITCH_SIGN * raw - params.pitch_trim_deg;
            gyro_rate = IMU_PITCH_SIGN * s.gyro_dps[1];
        }
        arm_gate_observe(&arm_gate, params.imu_mount, imu_ok, s.accel_g, s.gyro_dps);

        switch (state) {
            case BAL_STATE_RUN: {
                const fault_cause_t cause =
                    run_fault_cause(imu_ok, pitch, TILT_CUTOFF_DEG, pack_low);
                if (cause != FAULT_CAUSE_NONE) {
                    fault_cause = cause;
                    fault_pitch_deg = pitch;
                    enter_state(BAL_STATE_FAULT);
                    break;
                }
            }
                {
                    // The drive is a moving reference for both laws: they
                    // regulate the error against it, so the lean that
                    // accelerates the robot comes from the law itself.
                    drive_step(&drive, dt, DRIVE_SPEED_ACCEL_SPS2, DRIVE_TURN_ACCEL_SPS2);
                    float accel;
                    if (ctrl_sw.mode == CTRL_LQR) {
                        // u = -K [theta, theta_dot, x - x_ref, x_dot - v_ref]
                        // in m/s^2, scaled to steps/s^2. theta's sign follows
                        // the PID (see lqr.h), so IMU_PITCH_SIGN carries over.
                        // x_ref advances only while driving, so station
                        // keeping at rest is unchanged; after a drive it holds
                        // where the reference stopped.
                        if (drive.speed_ref_sps != 0.0f) {
                            ctrl_sw.x_ref_steps = drive_advance_ref(
                                ctrl_sw.x_ref_steps, wheel_pos_steps, drive.speed_ref_sps, dt,
                                DRIVE_X_LEAD_MAX_M * steps_per_m);
                        }
                        float x_err_m = (wheel_pos_steps - ctrl_sw.x_ref_steps) / steps_per_m;
                        float x_dot = (wheel_rate_sps - drive.speed_ref_sps) / steps_per_m;
                        float u = lqr_accel(lqr_K, lqr_theta_from_pitch(pitch),
                                            lqr_theta_dot_from_gyro(gyro_rate), x_err_m, x_dot);
                        accel = u * steps_per_m;
                        if (accel > ANGLE_PID_OUT_MAX) {
                            accel = ANGLE_PID_OUT_MAX;
                        }
                        if (accel < -ANGLE_PID_OUT_MAX) {
                            accel = -ANGLE_PID_OUT_MAX;
                        }
                    } else {
                        // Outer loop (100 Hz): lean against wheel velocity to
                        // hold the drive speed (0 at rest = hold station).
                        // Wheel rate above it = drifting forward -> lean back,
                        // which is a positive pitch (ctrl_switch.h).
                        if (ctrl_sw.pid_bumpless_pending) {
                            // LQR -> PID: the velocity PI restarts from a zero
                            // integral, then the angle integral is loaded so
                            // this tick's PID output equals the last LQR one.
                            angle_setpoint = ctrl_switch_resume_pid(
                                &ctrl_sw, &angle_pid, &vel_pid, drive.speed_ref_sps, wheel_rate_sps,
                                pitch, gyro_rate, dt, dt * VELOCITY_LOOP_DIV, last_accel_sps2);
                        } else if (tick % VELOCITY_LOOP_DIV == 0) {
                            angle_setpoint =
                                ctrl_pid_lean_setpoint(&vel_pid, drive.speed_ref_sps,
                                                       wheel_rate_sps, dt * VELOCITY_LOOP_DIV);
                        }
                        // Inner loop: PID output is wheel acceleration
                        // (steps/s^2), integrated into a step rate.
                        accel = pid_update(&angle_pid, angle_setpoint, pitch, gyro_rate, dt);
                    }
                    last_accel_sps2 = accel;
                    wheel_rate_sps += accel * dt;
                    if (wheel_rate_sps > params.max_rate_sps) {
                        wheel_rate_sps = params.max_rate_sps;
                    }
                    if (wheel_rate_sps < -params.max_rate_sps) {
                        wheel_rate_sps = -params.max_rate_sps;
                    }
                    wheel_pos_steps += wheel_rate_sps * dt;
                    // The turn goes on after the balance law, split evenly
                    // between the wheels so their mean (all the law sees)
                    // stays wheel_rate_sps; drive_mix() cuts the turn, never
                    // the mean, at the rate clamp.
                    drive_wheels_t w =
                        drive_mix(wheel_rate_sps, drive.turn_ref_sps, params.max_rate_sps);
                    stepper_set_rate(STEPPER_LEFT, w.left_sps, params.max_rate_sps, dt);
                    stepper_set_rate(STEPPER_RIGHT, w.right_sps, params.max_rate_sps, dt);
                }
                break;

            case BAL_STATE_IDLE:
                // Bench mode: open-loop rates if any, else motors stay off.
                if (stepper_is_enabled()) {
                    stepper_set_rate(STEPPER_LEFT, open_loop_sps[STEPPER_LEFT], params.max_rate_sps,
                                     dt);
                    stepper_set_rate(STEPPER_RIGHT, open_loop_sps[STEPPER_RIGHT],
                                     params.max_rate_sps, dt);
                }
                // Arm gesture: held upright for ARM_GESTURE_S, unless held
                // off (after `disarm` or `trim capture`).
                if (imu_ok && fabsf(pitch) < ARM_GESTURE_DEG && !stepper_is_enabled() &&
                    !pack_low && !arm_gesture_held_off(tick, arm_holdoff_until)) {
                    gesture_ticks++;
                    if (gesture_ticks >= (uint32_t)(ARM_GESTURE_S * CONTROL_LOOP_HZ)) {
                        enter_state(BAL_STATE_RUN);
                    }
                } else {
                    gesture_ticks = 0;
                }
                break;

            case BAL_STATE_FAULT:
                if (imu_ok && fabsf(pitch) < FAULT_CLEAR_DEG) {
                    gesture_ticks++;
                    if (gesture_ticks >= (uint32_t)(FAULT_CLEAR_S * CONTROL_LOOP_HZ)) {
                        enter_state(BAL_STATE_IDLE);
                    }
                } else {
                    gesture_ticks = 0;
                }
                break;
        }

        for (int i = 0; i < STEPPER_COUNT; i++) {
            step_count_add(&step_count[i], stepper_get_rate((stepper_id_t)i), dt);
        }

        if (watchdog_started) {
            watchdog_update();
        }

        tick++;
        float loop_us = (float)absolute_time_diff_us(t0, get_absolute_time());
        publish(tick, imu_ok, pitch, gyro_rate, loop_us);
    }
}
