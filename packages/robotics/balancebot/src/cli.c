#include "cli.h"

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "balance_control.h"
#include "cli_gate.h"
#include "config.h"
#include "hardware/adc.h"
#include "hardware/gpio.h"
#include "imu_cal.h"
#include "link_uart.h"
#include "log.h"
#include "log_record.h"
#include "log_store.h"
#include "lqr.h"
#include "pack.h"
#include "pack_sense.h"
#include "param_record.h"
#include "param_store.h"
#include "pico/stdlib.h"
#include "pin_config.h"
#include "telemetry.h"

#define CLI_LINE_MAX 96
// Longest core 0 waits for core 1 to drain what it was sent: a few ticks at the
// 2 ms nominal period, or the 3 ms fallback with no IMU interrupt.
#define CLI_CORE1_SYNC_TIMEOUT_US 20000

static balance_params_t *mirror;
static char line[CLI_LINE_MAX];
static size_t line_len;

// LQR solve state. Core 0 only: lqr_solve() is double math with ~2 KB of
// stack and runs here (boot, `set` of a model/weight param, `load`), never on
// core 1. Core 1 only ever receives the finished K.
static lqr_result_t lqr_res;
static int lqr_status = LQR_ERR_INVALID;  // status of the last solve attempt
static bool lqr_have_k;                   // a K matching *mirror was handed to core 1
static char boot_note[112];               // printed after the banner and in `stat`

// The first snapshot tick that reflects every command sent through note_sent().
static uint32_t core1_sync_tick;
static bool core1_sync_pending;

static const char *state_name(uint8_t s)
{
    switch ((balance_state_t)s) {
        case BAL_STATE_RUN:
            return "RUN";
        case BAL_STATE_FAULT:
            return "FAULT";
        case BAL_STATE_IDLE:
        default:
            return "IDLE";
    }
}

static const char *ctrl_name(uint32_t m)
{
    return m == CTRL_LQR ? "lqr" : "pid";
}

static const char *mount_name(uint32_t m)
{
    return m == IMU_MOUNT_DOWN ? "down" : "up";
}

static const char *lqr_status_name(int st)
{
    switch ((lqr_status_t)st) {
        case LQR_OK:
            return "ok";
        case LQR_ERR_INVALID:
            return "invalid model or weights";
        case LQR_ERR_SINGULAR:
            return "singular matrix";
        case LQR_ERR_NO_CONVERGE:
            return "did not converge";
        case LQR_ERR_NON_FINITE:
            return "non-finite result";
        case LQR_ERR_UNSTABLE:
            return "closed loop not stable (rho >= 1; is q_x 0?)";
        default:
            return "unknown error";
    }
}

typedef enum {
    RANGE_ANY,         // PID-side: forwarded as typed (existing behaviour)
    RANGE_POSITIVE,    // > 0, finite
    RANGE_NONNEG,      // >= 0, finite
    RANGE_TRIM,        // finite, within +/- PITCH_TRIM_MAX_DEG (pitch_trim_valid)
    RANGE_PACK_R,      // pack_r_low_valid
    RANGE_PACK_CELLS,  // pack_cells_valid
} range_t;

typedef struct {
    const char *name;
    param_id_t id;
    size_t offset;  // of the float field within balance_params_t
    range_t range;
    bool lqr;  // a change re-solves K before it is applied
} param_entry_t;

#define PENTRY(n, id, field, range, lqr) {n, id, offsetof(balance_params_t, field), range, lqr}

static const param_entry_t param_table[PARAM_COUNT] = {
    PENTRY("kp", PARAM_ANGLE_KP, angle_kp, RANGE_ANY, false),
    PENTRY("ki", PARAM_ANGLE_KI, angle_ki, RANGE_ANY, false),
    PENTRY("kd", PARAM_ANGLE_KD, angle_kd, RANGE_ANY, false),
    PENTRY("vkp", PARAM_VEL_KP, vel_kp, RANGE_ANY, false),
    PENTRY("vki", PARAM_VEL_KI, vel_ki, RANGE_ANY, false),
    PENTRY("alpha", PARAM_FILTER_ALPHA, filter_alpha, RANGE_ANY, false),
    PENTRY("maxrate", PARAM_MAX_RATE, max_rate_sps, RANGE_ANY, false),
    PENTRY("l_eff_m", PARAM_L_EFF, l_eff_m, RANGE_POSITIVE, true),
    PENTRY("wheel_diam_m", PARAM_WHEEL_DIAM, wheel_diam_m, RANGE_POSITIVE, true),
    PENTRY("steps_per_rev", PARAM_STEPS_PER_REV, steps_per_rev, RANGE_POSITIVE, true),
    PENTRY("q_theta", PARAM_Q_THETA, q_theta, RANGE_NONNEG, true),
    PENTRY("q_dtheta", PARAM_Q_DTHETA, q_dtheta, RANGE_NONNEG, true),
    PENTRY("q_x", PARAM_Q_X, q_x, RANGE_NONNEG, true),
    PENTRY("q_dx", PARAM_Q_DX, q_dx, RANGE_NONNEG, true),
    PENTRY("r", PARAM_R, r, RANGE_POSITIVE, true),
    PENTRY("trim", PARAM_PITCH_TRIM, pitch_trim_deg, RANGE_TRIM, false),
    PENTRY("pack_r_kohm", PARAM_PACK_R_LOW, pack_r_low_kohm, RANGE_PACK_R, false),
    PENTRY("pack_cells", PARAM_PACK_CELLS, pack_cells, RANGE_PACK_CELLS, false),
};

static float *field_of(balance_params_t *p, const param_entry_t *e)
{
    // e->offset is offsetof() a float field of balance_params_t (PENTRY above).
    // cppcheck-suppress invalidPointerCast
    return (float *)((unsigned char *)p + e->offset);
}

static bool in_range(const param_entry_t *e, float v)
{
    switch (e->range) {
        case RANGE_POSITIVE:
            return isfinite(v) && v > 0.0f;
        case RANGE_NONNEG:
            return isfinite(v) && v >= 0.0f;
        case RANGE_TRIM:
            return pitch_trim_valid(v);
        case RANGE_PACK_R:
            return pack_r_low_valid(v);
        case RANGE_PACK_CELLS:
            return pack_cells_valid(v);
        case RANGE_ANY:
        default:
            return true;
    }
}

static int solve_for(const balance_params_t *p, lqr_result_t *out)
{
    const lqr_model_t model = {.l_eff_m = p->l_eff_m, .g = LQR_G_MPS2};
    const lqr_weights_t weights = {
        .q = {p->q_theta, p->q_dtheta, p->q_x, p->q_dx},
        .r = p->r,
    };
    return lqr_solve(&model, &weights, 1.0 / CONTROL_LOOP_HZ, out);
}

static balance_cmd_t gains_cmd(const lqr_result_t *r)
{
    balance_cmd_t c = {.cmd = CMD_SET_LQR_GAINS};
    for (int i = 0; i < LQR_N; i++) {
        c.lqr_K[i] = r->K[i];
    }
    return c;
}

static balance_cmd_t param_cmd(const param_entry_t *e, float value)
{
    return (balance_cmd_t){.cmd = CMD_SET_PARAM, .param_id = (uint8_t)e->id, .value = value};
}

static balance_cmd_t ctrl_cmd(uint32_t mode)
{
    return (balance_cmd_t){.cmd = CMD_SET_CONTROLLER, .ctrl_mode = (uint8_t)mode};
}

static balance_cmd_t mount_cmd(uint32_t mount)
{
    return (balance_cmd_t){.cmd = CMD_SET_IMU_MOUNT, .imu_mount = (uint8_t)mount};
}

// Call right after queueing a command whose effect a later check reads from
// the snapshot. Core 1 drains its queue at the start of a tick and publishes
// at the end, so with tick T published after the add, the command is drained
// no later than the tick that publishes T + 2.
static void note_sent(void)
{
    balance_snapshot_t s;
    balance_control_get_snapshot(&s);
    core1_sync_tick = s.tick + 2u;
    core1_sync_pending = true;
}

// Fill *s with a snapshot that reflects every command note_sent() covered,
// waiting a few ticks at most. Returns false, with the latest snapshot in *s,
// if core 1 did not get there within CLI_CORE1_SYNC_TIMEOUT_US.
static bool wait_core1(balance_snapshot_t *s)
{
    const absolute_time_t deadline = make_timeout_time_us(CLI_CORE1_SYNC_TIMEOUT_US);
    for (;;) {
        balance_control_get_snapshot(s);
        if (!core1_sync_pending || (int32_t)(s->tick - core1_sync_tick) >= 0) {
            core1_sync_pending = false;
            return true;
        }
        if (absolute_time_diff_us(get_absolute_time(), deadline) <= 0) {
            return false;
        }
        sleep_us(100);
    }
}

static void print_lqr(void)
{
    if (!lqr_have_k) {
        printf("lqr:      no valid K (last solve: %s)\n", lqr_status_name(lqr_status));
        return;
    }
    printf("lqr:      K = [%.5g %.5g %.5g %.5g]  rho %.6f  residual %.2e  (%d iter)\n",
           (double)lqr_res.K[0], (double)lqr_res.K[1], (double)lqr_res.K[2], (double)lqr_res.K[3],
           lqr_res.rho, lqr_res.residual, lqr_res.iterations);
}

// Solve for *mirror and push every parameter, the gains and the controller to
// core 1 in one all-or-nothing burst. A saved LQR mode whose solve fails
// falls back to PID, and the reason is kept in boot_note.
static bool sync_all(bool include_params)
{
    lqr_result_t r;
    lqr_status = solve_for(mirror, &r);
    lqr_have_k = false;
    if (lqr_status == LQR_OK) {
        lqr_res = r;
    } else if (mirror->ctrl_mode == CTRL_LQR) {
        mirror->ctrl_mode = CTRL_PID;
        snprintf(boot_note, sizeof boot_note,
                 "saved ctrl lqr, but the LQR solve failed (%s): running PID",
                 lqr_status_name(lqr_status));
    }

    balance_cmd_t cmds[PARAM_COUNT + 3];
    unsigned n = 0;
    if (include_params) {
        for (int i = 0; i < PARAM_COUNT; i++) {
            cmds[n++] = param_cmd(&param_table[i], *field_of(mirror, &param_table[i]));
        }
        // Core 1 ignores it while armed; `stat` shows the mounting it applies.
        cmds[n++] = mount_cmd(mirror->imu_mount);
    }
    if (lqr_status == LQR_OK) {
        cmds[n++] = gains_cmd(&lqr_res);
    }
    cmds[n++] = ctrl_cmd(mirror->ctrl_mode);
    if (!balance_control_send_cmds(cmds, n)) {
        printf("ERR: command queue full — nothing sent, retry\n");
        return false;
    }
    note_sent();  // may carry a mount change
    lqr_have_k = (lqr_status == LQR_OK);
    return true;
}

static void cmd_get(void)
{
    for (int i = 0; i < PARAM_COUNT; i++) {
        printf("%-14s %g\n", param_table[i].name, (double)*field_of(mirror, &param_table[i]));
    }
    printf("%-14s %s\n", "ctrl", ctrl_name(mirror->ctrl_mode));
    printf("%-14s %s\n", "mount", mount_name(mirror->imu_mount));
}

static void cmd_set(const char *name, const char *value_str)
{
    char *end = NULL;
    float value = strtof(value_str, &end);
    if (end == value_str || isnan(value)) {
        printf("ERR: bad value '%s'\n", value_str);
        return;
    }
    const param_entry_t *e = NULL;
    for (int i = 0; i < PARAM_COUNT; i++) {
        if (strcmp(name, param_table[i].name) == 0) {
            e = &param_table[i];
        }
    }
    if (e == NULL) {
        printf("ERR: unknown param '%s' (see 'get')\n", name);
        return;
    }
    if (!in_range(e, value)) {
        if (e->range == RANGE_TRIM) {
            printf("ERR: %s must be within +/-%g deg\n", name, (double)PITCH_TRIM_MAX_DEG);
        } else if (e->range == RANGE_PACK_R) {
            printf("ERR: %s is R3 of the pack divider in kOhm, 1 to 1000 (27 delivered boards, "
                   "22 rev3)\n",
                   name);
        } else if (e->range == RANGE_PACK_CELLS) {
            printf("ERR: %s must be a whole number of cells, 2 to 6\n", name);
        } else {
            printf("ERR: %s must be %s\n", name, e->range == RANGE_NONNEG ? ">= 0" : "> 0");
        }
        return;
    }
    if (!e->lqr) {
        balance_cmd_t c = param_cmd(e, value);
        if (!balance_control_send_cmd(&c)) {
            printf("ERR: command queue full — %s unchanged\n", name);
            return;
        }
        *field_of(mirror, e) = value;
        printf("OK %s = %g\n", name, (double)value);
        return;
    }

    // Model / weight change: solve first, apply only if the solve succeeds,
    // and hand core 1 the new K and the parameter in one burst.
    balance_params_t cand = *mirror;
    *field_of(&cand, e) = value;
    lqr_result_t r;
    int st = solve_for(&cand, &r);
    if (st != LQR_OK) {
        printf("ERR: LQR solve failed (%s) — %s unchanged\n", lqr_status_name(st), name);
        return;
    }
    const balance_cmd_t cmds[2] = {gains_cmd(&r), param_cmd(e, value)};
    if (!balance_control_send_cmds(cmds, 2)) {
        printf("ERR: command queue full — %s unchanged\n", name);
        return;
    }
    *mirror = cand;
    lqr_res = r;
    lqr_status = LQR_OK;
    lqr_have_k = true;
    printf("OK %s = %g\n", name, (double)value);
    print_lqr();
}

// `cal`: core 1 runs the gyro calibration (~1 s, its loop paused) and counts
// it in the snapshot; wait for the count to move and report the result.
static void cmd_cal(void)
{
    balance_snapshot_t s;
    const bool synced = wait_core1(&s);
    const cli_gate_t gate = cli_gate_bench(synced, s.state);
    if (gate == CLI_GATE_BUSY) {
        printf("ERR: core 1 busy — earlier commands not applied yet; cal again\n");
        return;
    }
    if (gate != CLI_GATE_SEND) {
        printf("ERR: state %s — 'disarm' first; gyro not calibrated\n", state_name(s.state));
        return;
    }
    const uint32_t before = s.gyro_cal_count;
    balance_cmd_t cmd = {.cmd = CMD_CALIBRATE};
    if (!balance_control_send_cmd(&cmd)) {
        printf("ERR: command queue full — gyro not calibrated\n");
        return;
    }
    printf("calibrating gyro — keep the robot still for ~1 s\n");
    const absolute_time_t deadline = make_timeout_time_ms(IMU_CAL_SAMPLES * 2 + 1000);
    do {
        sleep_ms(20);
        balance_control_get_snapshot(&s);
    } while (s.gyro_cal_count == before &&
             absolute_time_diff_us(get_absolute_time(), deadline) > 0);
    if (s.gyro_cal_count == before) {
        printf("ERR: core 1 did not run the calibration (armed meanwhile?) — check 'stat'\n");
    } else if (s.gyro_cal == IMU_CAL_OK) {
        printf("OK gyro calibrated\n");
    } else {
        printf("ERR: gyro cal %s — previous bias kept; hold the robot still and 'cal' again\n",
               imu_cal_status_name(s.gyro_cal));
    }
}

// `save`: core 1 writes the flash only outside RUN and counts each save in the
// snapshot; refuse in RUN, then wait for the count and report the result.
static void cmd_save(void)
{
    balance_snapshot_t s;
    const bool synced = wait_core1(&s);
    const cli_gate_t gate = cli_gate_save(synced, s.state);
    if (gate == CLI_GATE_BUSY) {
        printf("ERR: core 1 busy — earlier commands not applied yet; nothing saved, save again\n");
        return;
    }
    if (gate != CLI_GATE_SEND) {
        printf("ERR: armed — 'disarm' first; nothing saved\n");
        return;
    }
    const uint32_t before = s.save_count;
    balance_cmd_t cmd = {.cmd = CMD_SAVE};
    if (!balance_control_send_cmd(&cmd)) {
        printf("ERR: command queue full — nothing saved\n");
        return;
    }
    // A sector erase and program take ~45 ms on core 1.
    const absolute_time_t deadline = make_timeout_time_ms(1000);
    do {
        sleep_ms(10);
        balance_control_get_snapshot(&s);
    } while (s.save_count == before && absolute_time_diff_us(get_absolute_time(), deadline) > 0);
    switch (cli_save_outcome(before, s.save_count, s.save_ok)) {
        case CLI_SAVE_OK:
            printf("OK saved\n");
            break;
        case CLI_SAVE_FAILED:
            printf("ERR: flash write failed — check 'stat'\n");
            break;
        default:
            printf("ERR: core 1 did not save (armed meanwhile?) — check 'stat'\n");
            break;
    }
}

// `trim capture`: average the published pitch while the robot is held still
// at its balance point, and set the trim that makes that pose read 0.
static void cmd_trim(const char *arg)
{
    if (arg == NULL) {
        printf("trim: %g deg\n", (double)mirror->pitch_trim_deg);
        return;
    }
    if (strcmp(arg, "capture") != 0) {
        printf("usage: trim [capture]   (or: set trim <deg>)\n");
        return;
    }
    balance_snapshot_t s;
    if (!wait_core1(&s)) {
        printf("ERR: core 1 busy — earlier commands not applied yet; trim capture again\n");
        return;
    }
    if (s.state == BAL_STATE_RUN) {
        printf("ERR: armed — 'disarm' first; trim unchanged\n");
        return;
    }
    // Holding the robot still at its balance point is the auto-arm gesture:
    // hold it off for the capture and a few seconds after, for the `save`
    // and for putting the robot down.
    balance_cmd_t hold = {.cmd = CMD_HOLD_OFF_ARM,
                          .value = (float)TRIM_CAPTURE_MS / 1000.0f + ARM_HOLDOFF_AFTER_TRIM_S};
    if (!balance_control_send_cmd(&hold)) {
        printf("ERR: command queue full — trim unchanged\n");
        return;
    }
    note_sent();
    if (!wait_core1(&s) || s.state == BAL_STATE_RUN) {
        printf("ERR: armed before the hold-off arrived — 'disarm' and trim capture again\n");
        return;
    }
    printf("hold the robot still at its balance point for %d s\n", TRIM_CAPTURE_MS / 1000);
    trim_capture_t t;
    trim_capture_init(&t);
    uint32_t last_tick = s.tick;
    const absolute_time_t deadline = make_timeout_time_ms(TRIM_CAPTURE_MS);
    while (absolute_time_diff_us(get_absolute_time(), deadline) > 0) {
        sleep_ms(10);
        balance_control_get_snapshot(&s);
        if (s.state == BAL_STATE_RUN) {
            // The hold-upright gesture armed it: the pose was already level.
            printf("ERR: armed during the capture (auto-arm) — trim unchanged\n");
            return;
        }
        if (s.tick != last_tick) {
            last_tick = s.tick;
            trim_capture_add(&t, s.pitch_deg, s.imu_ok, s.gravity.still);
        }
    }
    float trim = 0.0f;
    switch (trim_capture_finish(&t, mirror->pitch_trim_deg, &trim)) {
        case IMU_CAL_OK: {
            char value[24];
            snprintf(value, sizeof value, "%.2f", (double)trim);
            cmd_set("trim", value);
            printf("('save' to keep it; auto-arm held off %g s)\n",
                   (double)ARM_HOLDOFF_AFTER_TRIM_S);
            break;
        }
        case IMU_CAL_MOVED:
            printf("ERR: the robot moved during the capture — trim unchanged\n");
            break;
        case IMU_CAL_RANGE:
            printf("ERR: the balance point reads beyond +/-%g deg — check 'mount'; trim "
                   "unchanged\n",
                   (double)PITCH_TRIM_MAX_DEG);
            break;
        default:
            printf("ERR: no IMU data during the capture — trim unchanged\n");
            break;
    }
}

// `ctrl lqr` is refused up front when core 1 would refuse it (no K, or no
// steps<->metres scale), and confirmed from core 1's snapshot once sent, so
// OK means core 1 runs the law (#1128).
static void cmd_ctrl(const char *arg)
{
    if (arg == NULL) {
        balance_snapshot_t s;
        balance_control_get_snapshot(&s);
        printf("ctrl: %s\n", ctrl_name(s.ctrl_mode));
        return;
    }
    uint32_t mode;
    if (strcmp(arg, "pid") == 0) {
        mode = CTRL_PID;
    } else if (strcmp(arg, "lqr") == 0) {
        mode = CTRL_LQR;
    } else {
        printf("usage: ctrl [pid|lqr]\n");
        return;
    }
    const float spm = lqr_steps_per_metre(mirror->steps_per_rev, mirror->wheel_diam_m);
    switch (cli_gate_ctrl(mode, lqr_have_k, spm)) {
        case CLI_GATE_SEND:
            break;
        case CLI_GATE_NO_K:
            printf("ERR: lqr refused — no valid K (last solve: %s); still on %s\n",
                   lqr_status_name(lqr_status), ctrl_name(mirror->ctrl_mode));
            return;
        case CLI_GATE_NO_SCALE:
        default:
            printf("ERR: lqr refused — no wheel scale (wheel_diam %g m, steps_per_rev %g give "
                   "%g steps/m); still on %s\n",
                   (double)mirror->wheel_diam_m, (double)mirror->steps_per_rev, (double)spm,
                   ctrl_name(mirror->ctrl_mode));
            return;
    }
    balance_cmd_t c = ctrl_cmd(mode);
    if (!balance_control_send_cmd(&c)) {
        printf("ERR: command queue full — still on %s\n", ctrl_name(mirror->ctrl_mode));
        return;
    }
    note_sent();
    balance_snapshot_t s;
    const bool synced = wait_core1(&s);
    switch (cli_ctrl_outcome(synced, s.ctrl_mode, mode)) {
        case CLI_CTRL_APPLIED:
            mirror->ctrl_mode = s.ctrl_mode;
            printf("OK ctrl = %s ('save' to keep)\n", ctrl_name(mode));
            if (mode == CTRL_PID && mirror->angle_ki == 0.0f) {
                printf("note: ki is 0, so a switch from the LQR while balancing is not bumpless\n");
            }
            return;
        case CLI_CTRL_REFUSED:
            mirror->ctrl_mode = s.ctrl_mode;
            printf("ERR: core 1 refused %s (K core1: %s) — still on %s\n", ctrl_name(mode),
                   s.lqr_k_valid ? "held" : "none", ctrl_name(s.ctrl_mode));
            return;
        case CLI_CTRL_NO_ANSWER:
        default:
            // Still queued: core 1 applies it unless it refuses.
            mirror->ctrl_mode = mode;
            printf("sent ctrl %s, but core 1 has not answered — check 'stat'\n", ctrl_name(mode));
            return;
    }
}

// After a CMD_SET_IMU_MOUNT was sent (`mount`, or `load`'s burst): wait for
// core 1 to drain it and give the mirror the mount core 1 applies, so `get`
// and a later `save` never disagree with `stat`. Core 1 drops the mount if the
// hold-upright gesture armed it first. Returns true when the mount applied.
static bool adopt_mount(uint32_t requested)
{
    balance_snapshot_t s;
    const bool synced = wait_core1(&s);
    switch (cli_mount_outcome(synced, s.imu_mount, requested)) {
        case CLI_MOUNT_APPLIED:
            mirror->imu_mount = s.imu_mount;
            return true;
        case CLI_MOUNT_DROPPED:
            mirror->imu_mount = s.imu_mount;
            printf("ERR: core 1 armed (state %s) before the mount arrived — mount stays %s; "
                   "'disarm' and try again\n",
                   state_name(s.state), mount_name(s.imu_mount));
            return false;
        case CLI_MOUNT_NO_ANSWER:
        default:
            // Still queued: core 1 applies it unless it arms first.
            mirror->imu_mount = requested;
            printf("sent mount %s, but core 1 has not answered — check 'stat'\n",
                   mount_name(requested));
            return false;
    }
}

// GY-521 orientation: `up` = component side up (X forward, Z up), `down` =
// component side down, turned 180 degrees about the axle (the delivered
// 8d18cd8d carrier). Disarmed only: the pitch would jump 180 degrees. The
// state is judged after earlier commands (a pasted `disarm`) have reached
// core 1, as `arm` does.
static void cmd_mount(const char *arg)
{
    balance_snapshot_t s;
    const bool synced = wait_core1(&s);
    if (arg == NULL) {
        printf("mount: %s\n", mount_name(s.imu_mount));
        return;
    }
    uint32_t mount;
    if (strcmp(arg, "up") == 0) {
        mount = IMU_MOUNT_UP;
    } else if (strcmp(arg, "down") == 0) {
        mount = IMU_MOUNT_DOWN;
    } else {
        printf("usage: mount [up|down]\n");
        return;
    }
    switch (cli_gate_mount(synced, s.state)) {
        case CLI_GATE_SEND:
            break;
        case CLI_GATE_BUSY:
            printf("ERR: core 1 busy — earlier commands not applied yet, mount still %s; "
                   "mount again\n",
                   mount_name(s.imu_mount));
            return;
        default:
            printf("ERR: disarm first — mount still %s\n", mount_name(s.imu_mount));
            return;
    }
    balance_cmd_t c = mount_cmd(mount);
    if (!balance_control_send_cmd(&c)) {
        printf("ERR: command queue full — mount still %s\n", mount_name(mirror->imu_mount));
        return;
    }
    note_sent();
    if (adopt_mount(mount)) {
        printf("OK mount = %s ('save' to keep)\n", mount_name(mount));
    }
}

static void print_upside_down(const char *prefix, float up_g, uint32_t mount)
{
    printf("ERR: %sIMU reads upside down (body Z = %.2f g); check 'mount' (now %s)\n", prefix,
           (double)up_g, mount_name(mount));
}

// At rest, body Z below -0.5 g is a wrong `mount`, not a lean: the controller
// would push the wrong way. The check runs on a snapshot taken after any
// `mount` just sent (a paste, a script) has reached core 1, so it uses the
// mount core 1 applies. Core 1 checks again under its mount when CMD_ARM
// runs; a refusal there shows in arm_refusals and is reported here. If core 1
// has not caught up (a `save` before it stalls core 1 past the wait), nothing
// is judged on the stale snapshot and nothing is sent. Core 1 arms only from
// IDLE, so any other state is refused here rather than reported as OK. Core 1
// arms in its command drain and runs the RUN branch in the same tick, so a
// robot lying past the tilt cutoff (or a silent IMU) shows FAULT in the first
// snapshot after the arm; that is reported instead of OK.
static void cmd_arm(void)
{
    if (pack_get_level() == PACK_LOW) {
        printf("ERR: pack low (%.2f V, cutoff %.1f V for %g cells) — charge or swap the pack; "
               "'stat' shows it\n",
               (double)pack_get_reading().volts, (double)pack_fault_volts(mirror->pack_cells),
               (double)mirror->pack_cells);
        return;
    }
    balance_snapshot_t s;
    const bool synced = wait_core1(&s);
    switch (cli_gate_arm(synced, s.state, s.imu_ok, &s.gravity)) {
        case CLI_GATE_SEND:
            break;
        case CLI_GATE_BUSY:
            printf("ERR: core 1 busy — earlier commands (a mount?) not applied yet, arm not sent; "
                   "arm again\n");
            return;
        case CLI_GATE_UPSIDE_DOWN:
            print_upside_down("", s.gravity.up_g, s.imu_mount);
            return;
        case CLI_GATE_NO_IMU:
            // Core 1 would arm and fault in the same tick.
            printf("ERR: IMU not responding — arm not sent; 'stat' shows when it reads again\n");
            return;
        case CLI_GATE_FAULT_NO_IMU:
            // Core 1 clears FAULT by a hold only while the IMU reads.
            printf("ERR: state FAULT, IMU not responding — only 'disarm' clears it; "
                   "'stat' shows when the IMU reads again\n");
            return;
        default:
            if (s.state == BAL_STATE_FAULT) {
                // Tilt cutoff, or an IMU read that failed and has recovered:
                // either way the hold clears it now the IMU reads.
                printf("ERR: state FAULT — 'disarm' to clear it, or hold upright within %.0f deg "
                       "for %.0f s; then arm\n",
                       (double)FAULT_CLEAR_DEG, (double)FAULT_CLEAR_S);
            } else {
                printf("ERR: state %s — already armed; 'disarm' to stop\n", state_name(s.state));
            }
            return;
    }
    const uint32_t refusals = s.arm_refusals;
    balance_cmd_t cmd = {.cmd = CMD_ARM};
    if (!balance_control_send_cmd(&cmd)) {
        printf("ERR: command queue full — arm not sent\n");
        return;
    }
    note_sent();
    const bool answered = wait_core1(&s);
    switch (cli_arm_outcome(answered, refusals, s.arm_refusals, s.state, s.fault_cause)) {
        case CLI_ARM_OK:
            printf("OK\n");
            return;
        case CLI_ARM_NO_ANSWER:
            printf("OK sent, but core 1 has not answered — check 'stat'\n");
            return;
        case CLI_ARM_REFUSED:
            print_upside_down("core 1 refused arm: ", s.arm_refused_up_g, s.imu_mount);
            return;
        case CLI_ARM_FAULTED_TILT:
            printf("ERR: armed, then FAULT (pitch %.1f deg, tilt cutoff %.0f deg) — stand it "
                   "upright, 'disarm', then arm\n",
                   (double)s.fault_pitch_deg, (double)TILT_CUTOFF_DEG);
            return;
        case CLI_ARM_FAULTED_NO_IMU:
            printf("ERR: armed, then FAULT — IMU not responding; only 'disarm' clears it\n");
            return;
        case CLI_ARM_FAULTED_PACK_LOW:
            printf("ERR: armed, then FAULT — pack low; charge or swap the pack, then 'disarm'\n");
            return;
        case CLI_ARM_FAULTED:
            printf("ERR: armed, then FAULT — 'stat' shows the state\n");
            return;
        case CLI_ARM_NOT_ARMED:
        default:
            printf("ERR: core 1 did not arm (state %s) — check 'stat'\n", state_name(s.state));
            return;
    }
}

// A whole token as a finite float, or false.
static bool parse_float(const char *s, float *out)
{
    char *end;
    float v = strtof(s, &end);
    if (end == s || *end != '\0' || !isfinite(v)) {
        return false;
    }
    *out = v;
    return true;
}

// `drive <speed m/s> [turn m/s] [seconds]` | `drive stop`. Core 1 ramps,
// clamps and times out (drive.h); this converts to steps/s, refuses while not
// balancing, and says when a value will be clamped.
static void cmd_drive(const char *speed_str, const char *turn_str, const char *sec_str)
{
    float speed = 0.0f;
    float turn = 0.0f;
    float seconds = DRIVE_DEFAULT_S;
    const bool stop = speed_str != NULL && strcmp(speed_str, "stop") == 0;
    if (!stop && (speed_str == NULL || !parse_float(speed_str, &speed) ||
                  (turn_str != NULL && !parse_float(turn_str, &turn)) ||
                  (sec_str != NULL && !parse_float(sec_str, &seconds)))) {
        printf("usage: drive <speed m/s> [turn m/s] [seconds] | drive stop\n");
        return;
    }
    if (stop) {
        seconds = 0.0f;
    }
    balance_snapshot_t s;
    balance_control_get_snapshot(&s);
    if (!stop && s.state != BAL_STATE_RUN) {
        printf("ERR: state %s — drive needs the robot balancing; arm first\n", state_name(s.state));
        return;
    }
    const float spm = lqr_steps_per_metre(mirror->steps_per_rev, mirror->wheel_diam_m);
    const float speed_max = DRIVE_SPEED_MAX_FRAC * mirror->max_rate_sps / spm;
    const float turn_max = DRIVE_TURN_MAX_FRAC * mirror->max_rate_sps / spm;
    balance_cmd_t cmd = {
        .cmd = CMD_DRIVE,
        .drive = {.speed_sps = speed * spm, .turn_sps = turn * spm, .seconds = seconds}};
    if (!balance_control_send_cmd(&cmd)) {
        printf("ERR: command queue full — drive not sent\n");
        return;
    }
    if (stop) {
        printf("OK stopping (ramps down)\n");
        return;
    }
    if (fabsf(speed) > speed_max || fabsf(turn) > turn_max || seconds > DRIVE_MAX_S ||
        seconds < 0.0f) {
        printf("note: clamped to speed <= %.2f m/s, turn <= %.2f m/s, 0..%.0f s\n",
               (double)speed_max, (double)turn_max, (double)DRIVE_MAX_S);
    }
    printf("OK\n");
}

static float battery_volts(void)
{
    gpio_put(PIN_BATT_ADC_ENABLE, 1);
    sleep_us(50);
    adc_select_input(PIN_BATT_ADC - 26);  // GPIO29 = ADC3
    uint16_t raw = adc_read();
    gpio_put(PIN_BATT_ADC_ENABLE, 0);
    return (float)raw * 3.3f / 4096.0f * 2.0f;  // /2 divider on board
}

static const char *log_result_name(log_save_result_t r)
{
    switch (r) {
        case LOG_SAVE_OK:
            return "ok";
        case LOG_SAVE_ABORTED:
            return "ABORTED (armed before it finished)";
        case LOG_SAVE_FLASH_ERROR:
            return "FAILED (flash error)";
        case LOG_SAVE_VERIFY_FAILED:
            return "FAILED (read-back mismatch)";
        case LOG_SAVE_NO_ROOM:
            return "FAILED (firmware reaches the log region)";
        default:
            return "?";
    }
}

static const char *log_phase_name(uint8_t p)
{
    switch ((log_phase_t)p) {
        case LOG_PHASE_RECORDING:
            return "recording";
        case LOG_PHASE_TAIL:
            return "recording the tail";
        case LOG_PHASE_IDLE:
        default:
            return "waiting for a run";
    }
}

// Seconds from the first to the last row of a log in flash.
static float log_span_s(unsigned slot, const log_header_t *h)
{
    const log_row_t *rows = log_store_rows(slot);
    return (float)(rows[h->row_count - 1u].t_ms - rows[0].t_ms) / 1000.0f;
}

// One line on the run in `slot`, after `prefix`. check_rows reads every row
// for the CRC.
static void print_log_slot(const char *prefix, unsigned slot, bool check_rows)
{
    log_header_t h;
    if (!log_store_header(slot, &h)) {
        printf("%snone\n", prefix);
        return;
    }
    if (check_rows && !log_store_rows_ok(slot, &h)) {
        printf("%slog %lu fails its rows CRC\n", prefix, (unsigned long)h.save_seq);
        return;
    }
    printf("%slog %lu, %lu rows (%.1f s at %lu Hz), ended %s", prefix, (unsigned long)h.save_seq,
           (unsigned long)h.row_count, (double)log_span_s(slot, &h), (unsigned long)h.rate_hz,
           state_name(h.end_state));
    if (h.overwritten != 0) {
        printf(", first %lu rows overwritten", (unsigned long)h.overwritten);
    }
    printf("\n");
}

// The newest run in flash, and how many are kept.
static void print_log_flash(bool check_rows)
{
    log_slot_info_t slots[LOG_SLOTS];
    log_store_scan(slots);
    unsigned order[LOG_SLOTS];
    const unsigned n = log_slots_order(slots, LOG_SLOTS, order);
    if (n == 0) {
        printf("log flash: none\n");
        return;
    }
    print_log_slot("log flash: newest ", order[0], check_rows);
    printf("log flash: %u of %u slots hold a run (`log list`)\n", n, (unsigned)LOG_SLOTS);
}

// Every run in flash, newest first, with its rows checked.
static void cmd_log_list(void)
{
    log_slot_info_t slots[LOG_SLOTS];
    log_store_scan(slots);
    unsigned order[LOG_SLOTS];
    const unsigned n = log_slots_order(slots, LOG_SLOTS, order);
    if (n == 0) {
        printf("log flash: none\n");
        return;
    }
    for (unsigned i = 0; i < n; i++) {
        print_log_slot("  ", order[i], true);
    }
}

static void print_log_status(bool check_rows)
{
    const log_status_t st = log_get_status();
    if (st.enabled) {
        printf("log:      on, %lu Hz (RAM holds %.0f s), %s", (unsigned long)st.rate_hz,
               (double)LOG_CAPACITY_ROWS / (double)st.rate_hz, log_phase_name(st.phase));
        if (st.phase != LOG_PHASE_IDLE) {
            printf(", %.1f s", (double)st.rows / (double)st.rate_hz);
        }
        printf("\n");
    } else {
        printf("log:      off\n");
    }
    if (st.saves != 0) {
        printf("log save: %lu since boot, last %s\n", (unsigned long)st.saves,
               log_result_name(st.last));
    }
    if (st.lost_runs != 0) {
        printf("log lost: %lu run%s re-armed before the save\n", (unsigned long)st.lost_runs,
               st.lost_runs == 1 ? "" : "s");
    }
    if (!st.fits) {
        printf("log:      WARNING firmware image reaches the log region; saves are refused\n");
    }
    print_log_flash(check_rows);
}

// `log dump` prints the newest run, `log dump <n>` run n (as `log list`
// numbers them).
static void cmd_log_dump(const char *seq_str)
{
    balance_snapshot_t s;
    balance_control_get_snapshot(&s);
    if (s.state == BAL_STATE_RUN) {
        // A dump holds this core for seconds; `disarm` could not get through.
        printf("ERR: disarm first\n");
        return;
    }
    log_slot_info_t slots[LOG_SLOTS];
    log_store_scan(slots);
    int slot;
    if (seq_str == NULL) {
        slot = log_slots_newest(slots, LOG_SLOTS);
        if (slot < 0) {
            printf("ERR: no log in flash\n");
            return;
        }
    } else {
        char *end = NULL;
        const unsigned long seq = strtoul(seq_str, &end, 10);
        slot =
            (end != seq_str && *end == '\0') ? log_slots_find(slots, LOG_SLOTS, (uint32_t)seq) : -1;
        if (slot < 0) {
            printf("ERR: no log %s in flash (`log list`)\n", seq_str);
            return;
        }
    }
    log_header_t h;
    if (!log_store_header((unsigned)slot, &h)) {
        printf("ERR: no log in flash\n");
        return;
    }
    if (!log_store_rows_ok((unsigned)slot, &h)) {
        printf("ERR: log %lu fails its rows CRC; nothing dumped\n", (unsigned long)h.save_seq);
        return;
    }
    printf("# log %lu: %lu rows at %lu Hz, %.1f s, ended %s, %lu earlier rows overwritten\n",
           (unsigned long)h.save_seq, (unsigned long)h.row_count, (unsigned long)h.rate_hz,
           (double)log_span_s((unsigned)slot, &h), state_name(h.end_state),
           (unsigned long)h.overwritten);
    printf("%s\n", LOG_CSV_HEADER);
    const log_row_t *rows = log_store_rows((unsigned)slot);
    char buf[LOG_CSV_LINE_MAX];
    for (uint32_t i = 0; i < h.row_count; i++) {
        if (log_row_format_csv(&rows[i], buf, sizeof buf) != 0) {
            fputs(buf, stdout);
        }
    }
    printf("log end\n");
}

static void cmd_log(const char *arg, const char *arg2)
{
    if (arg == NULL) {
        print_log_status(true);
    } else if (strcmp(arg, "on") == 0) {
        log_set_enabled(true, arg2 != NULL ? atoi(arg2) : 0);
        print_log_status(false);
    } else if (strcmp(arg, "off") == 0) {
        log_set_enabled(false, 0);
        printf("OK log off\n");
    } else if (strcmp(arg, "dump") == 0) {
        cmd_log_dump(arg2);
    } else if (strcmp(arg, "list") == 0) {
        cmd_log_list();
    } else {
        printf("usage: log [on [hz] | off | list | dump [n]]\n");
    }
}

// The carrier's pack divider on D0. Absent is not 0 V: the hand-wired harness
// leaves D0 floating, and a flat pack would read as a low number, not nothing.
static void print_pack(void)
{
    const pack_reading_t r = pack_get_reading();
    if (!r.present) {
        printf("pack:     absent (D0 reads no pack: hand-wired harness, or no pack on the "
               "carrier)\n");
        return;
    }
    const char *state;
    switch (pack_get_level()) {
        case PACK_LOW:
            state = "LOW, cutoff latched: motors stopped, arming refused";
            break;
        case PACK_WARN:
            state = "WARN, low";
            break;
        case PACK_ABSENT:
        case PACK_OK:
        default:
            state = "ok";
            break;
    }
    printf("pack:     %s%.2f V (%g cells, R3 %g kOhm) %s; warn < %.1f V, cutoff < %.1f V\n",
           r.clipped ? ">" : "", (double)r.volts, (double)mirror->pack_cells,
           (double)mirror->pack_r_low_kohm, state, (double)pack_warn_volts(mirror->pack_cells),
           (double)pack_fault_volts(mirror->pack_cells));
    if (r.clipped) {
        printf("          ADC clipped: wrong pack_r_kohm for this board, or a pack above 3S on a "
               "27 kOhm board\n");
    }
}

// Why core 1 is in FAULT, from the cause it recorded in the tick it faulted.
static void print_fault(const balance_snapshot_t *s)
{
    if (s->state != BAL_STATE_FAULT) {
        return;
    }
    switch (s->fault_cause) {
        case FAULT_CAUSE_TILT:
            printf("fault:    tilt cutoff (pitch %.1f deg, cutoff %.0f deg)\n",
                   (double)s->fault_pitch_deg, (double)TILT_CUTOFF_DEG);
            break;
        case FAULT_CAUSE_IMU:
            printf("fault:    IMU read failed\n");
            break;
        case FAULT_CAUSE_PACK_LOW:
            printf("fault:    pack cutoff\n");
            break;
        default:
            printf("fault:    cause not recorded\n");
            break;
    }
}

// One line on the companion (ADR-048), for `stat` and `link`.
static void print_link(const link_status_t *st)
{
    printf("link:     %s, ", st->enabled ? "on" : "OFF (companion's commands ignored)");
    switch (st->peer) {
        case LINK_PEER_OK:
            printf("companion fw %u.%u.%u, last frame %lu ms ago\n", st->hello.fw_major,
                   st->hello.fw_minor, st->hello.fw_patch, (unsigned long)st->heard_ms);
            break;
        case LINK_PEER_SILENT:
            printf("companion silent for %lu s\n", (unsigned long)(st->heard_ms / 1000u));
            break;
        case LINK_PEER_INCOMPATIBLE:
            printf("companion fw %u.%u.%u speaks protocol %u, this firmware %u: only STOP and "
                   "DISARM count; update the older one\n",
                   st->hello.fw_major, st->hello.fw_minor, st->hello.fw_patch, st->hello.protocol,
                   LINK_PROTOCOL_VERSION);
            break;
        case LINK_PEER_NONE:
        default:
            printf("no companion heard\n");
            break;
    }
}

static void cmd_link(const char *arg)
{
    if (arg != NULL && strcmp(arg, "on") == 0) {
        link_uart_set_enabled(true);
    } else if (arg != NULL && strcmp(arg, "off") == 0) {
        link_uart_set_enabled(false);
    } else if (arg != NULL) {
        printf("usage: link [on|off]\n");
        return;
    }
    const link_status_t st = link_uart_get_status();
    print_link(&st);
    printf("commands: %lu to core 1; dropped: %lu link off, %lu not balancing, %lu stale, "
           "%lu queue full\n",
           (unsigned long)(st.session.commands - st.queue_full), (unsigned long)st.session.ignored,
           (unsigned long)st.session.idle, (unsigned long)st.session.stale,
           (unsigned long)st.queue_full);
    printf("frames:   %lu ok, %lu corrupt, %lu oversize, %lu invalid, %lu refused, %lu lost\n",
           (unsigned long)st.rx.accepted, (unsigned long)st.rx.corrupt,
           (unsigned long)st.rx.oversize, (unsigned long)st.rx.invalid,
           (unsigned long)st.rx.refused, (unsigned long)st.rx.lost);
    printf("bytes:    %lu line errors, %lu overflowed\n", (unsigned long)st.line_errors,
           (unsigned long)st.overflow);
    balance_snapshot_t s;
    balance_control_get_snapshot(&s);
    printf("steps:    left %ld, right %ld since boot\n", (long)s.steps_left, (long)s.steps_right);
}

static void cmd_stat(void)
{
    balance_snapshot_t s;
    balance_control_get_snapshot(&s);
    // Core 1 publishes once before its startup, after each boot calibration
    // try, then every tick. Startup takes IMU init plus up to
    // IMU_CAL_BOOT_TRIES calibration windows of ~1 s each.
    const uint32_t uptime_ms = to_ms_since_boot(get_absolute_time());
    const bool startup_overdue = uptime_ms > 1000u * (IMU_CAL_BOOT_TRIES + 5u);
    if (s.seq == 0 || s.core1_starting) {
        if (startup_overdue) {
            printf("core 1:   STUCK in startup after %lu s — power-cycle the robot\n",
                   (unsigned long)(uptime_ms / 1000u));
        } else {
            printf("core 1:   starting (IMU init, gyro calibration; up to %d s) — "
                   "readings below are not live yet\n",
                   IMU_CAL_BOOT_TRIES + 1);
        }
    }
    printf("fw:       %s\n", BALANCEBOT_VERSION);
    printf("state:    %s\n", state_name(s.state));
    print_fault(&s);
    printf("ctrl:     %s\n", ctrl_name(s.ctrl_mode));
    if (s.ctrl_mode == CTRL_PID) {
        printf("pid:      kp %g ki %g kd %g  vkp %g vki %g\n", (double)mirror->angle_kp,
               (double)mirror->angle_ki, (double)mirror->angle_kd, (double)mirror->vel_kp,
               (double)mirror->vel_ki);
    }
    const float spm = lqr_steps_per_metre(mirror->steps_per_rev, mirror->wheel_diam_m);
    printf("maxrate:  %g steps/s (%.2f m/s)\n", (double)mirror->max_rate_sps,
           (double)(mirror->max_rate_sps / spm));
    printf("model:    wheel %g m, %g steps/rev, l_eff %g m\n", (double)mirror->wheel_diam_m,
           (double)mirror->steps_per_rev, (double)mirror->l_eff_m);
    printf("imu:      %s (mount %s)\n", s.imu_ok ? "ok" : "NOT RESPONDING",
           mount_name(s.imu_mount));
    if (s.imu_bus_recoveries != 0) {
        printf("imu bus:  %lu held-line recover%s since boot\n",
               (unsigned long)s.imu_bus_recoveries, s.imu_bus_recoveries == 1 ? "y" : "ies");
    }
    printf("gyro cal: %s (%lu run%s)\n", imu_cal_status_name(s.gyro_cal),
           (unsigned long)s.gyro_cal_count, s.gyro_cal_count == 1 ? "" : "s");
    printf("trim:     %g deg\n", (double)mirror->pitch_trim_deg);
    if (s.arm_holdoff_ticks != 0) {
        printf("auto-arm: held off %.1f s more\n",
               (double)s.arm_holdoff_ticks / (double)CONTROL_LOOP_HZ);
    }
    printf("angle:    %.2f deg (setpoint %.2f)\n", (double)s.pitch_deg, (double)s.angle_setpoint);
    printf("rate:     %.0f steps/s\n", (double)s.rate_cmd_sps);
    printf("pos:      %.3f m since arm\n", (double)s.pos_m);
    printf("drive:    speed %.2f m/s, turn %.2f m/s, %.1f s left\n",
           (double)(s.drive_speed_sps / spm), (double)(s.drive_turn_sps / spm),
           (double)s.drive_remaining_s);
    if (s.lqr_k_valid) {
        printf("K core1:  [%.5g %.5g %.5g %.5g]\n", (double)s.lqr_K[0], (double)s.lqr_K[1],
               (double)s.lqr_K[2], (double)s.lqr_K[3]);
    } else {
        printf("K core1:  none\n");
    }
    print_lqr();
    printf("loop:     %.0f us (tick %lu)\n", (double)s.loop_us, (unsigned long)s.tick);
    printf("battery:  %.2f V\n", (double)battery_volts());
    print_pack();
    printf("saves:    %lu (last %s)\n", (unsigned long)s.save_count,
           s.save_count == 0 ? "n/a" : (s.save_ok ? "ok" : "FAILED"));
    if (s.arm_refusals != 0) {
        printf("arm:      %lu refused by core 1, IMU upside down (last body Z = %.2f g)\n",
               (unsigned long)s.arm_refusals, (double)s.arm_refused_up_g);
    }
    printf("stream:   %s\n", telemetry_is_enabled() ? "on" : "off");
    const link_status_t link = link_uart_get_status();
    print_link(&link);
    print_log_status(false);
    if (boot_note[0] != '\0') {
        printf("note:     %s\n", boot_note);
    }
}

static void cmd_help(void)
{
    printf("balancebot commands:\n");
    printf("  stat                 system status\n");
    printf("  get                  list tunable params\n");
    printf("  set <name> <value>   set param: kp ki kd vkp vki alpha maxrate\n");
    printf("                       trim: angle read at the balance point (deg)\n");
    printf(
        "                       pack_r_kohm: R3 of the D0 pack divider (27 delivered, 22 rev3)\n");
    printf("                       pack_cells: 3 or 4; scales the warning and the motor cutoff\n");
    printf("                       LQR (re-solves K): l_eff_m wheel_diam_m steps_per_rev\n");
    printf("                       q_theta q_dtheta q_x q_dx r\n");
    printf("  ctrl [pid|lqr]       show / switch the balance law (live, bumpless)\n");
    printf("  mount [up|down]      show / set GY-521 side: up, or down = flipped about\n");
    printf("                       the axle (8d18cd8d carrier); disarmed only\n");
    printf("  stream on|off [hz]   CSV telemetry (default %d Hz)\n", TELEMETRY_DEFAULT_HZ);
    printf("  log [on [hz]|off]    show / set the run log (default on, %d Hz): each run\n",
           LOG_DEFAULT_HZ);
    printf("                       and %.0f s after it are saved to flash when it ends\n",
           (double)LOG_TAIL_S);
    printf("                       (the newest %u runs are kept)\n", (unsigned)LOG_SLOTS);
    printf("  log list             the runs in flash, newest first\n");
    printf("  log dump [n]         print the newest run, or run n, as CSV (disarmed)\n");
    printf("  arm | disarm         start/stop balancing\n");
    printf("  drive <m/s> [turn m/s] [s]  drive while balancing; turn > 0 = clockwise,\n");
    printf("                       left wheel +turn, right -turn (drive 0 0.1 spins);\n");
    printf("                       stops after %.0f s by default\n", (double)DRIVE_DEFAULT_S);
    printf("  drive stop           ramp speed and turn to 0\n");
    printf("  link [on|off]        companion link status and counters; off ignores its\n");
    printf("                       commands until `link on` or a reset\n");
    printf("  rate <l|r> <sps>     open-loop motor test (disarmed only)\n");
    printf("  cal                  gyro bias calibration (robot still!)\n");
    printf("  trim [capture]       show the pitch trim, or set it from 2 s held still\n");
    printf("                       at the balance point (disarmed)\n");
    printf("  save | load          persist / reload params (flash; disarmed only)\n");
}

static void handle_line(char *l)
{
    const char *tok = strtok(l, " \t");
    if (tok == NULL) {
        return;
    }

    if (strcmp(tok, "help") == 0) {
        cmd_help();
    } else if (strcmp(tok, "stat") == 0) {
        cmd_stat();
    } else if (strcmp(tok, "get") == 0) {
        cmd_get();
    } else if (strcmp(tok, "set") == 0) {
        const char *name = strtok(NULL, " \t");
        const char *value = strtok(NULL, " \t");
        if (name != NULL && value != NULL) {
            cmd_set(name, value);
        } else {
            printf("usage: set <name> <value>\n");
        }
    } else if (strcmp(tok, "ctrl") == 0) {
        cmd_ctrl(strtok(NULL, " \t"));
    } else if (strcmp(tok, "mount") == 0) {
        cmd_mount(strtok(NULL, " \t"));
    } else if (strcmp(tok, "trim") == 0) {
        cmd_trim(strtok(NULL, " \t"));
    } else if (strcmp(tok, "stream") == 0) {
        const char *arg = strtok(NULL, " \t");
        const char *hz_str = strtok(NULL, " \t");
        int hz = hz_str != NULL ? atoi(hz_str) : 0;
        if (arg != NULL && strcmp(arg, "on") == 0) {
            telemetry_set_enabled(true, hz);
        } else if (arg != NULL && strcmp(arg, "off") == 0) {
            telemetry_set_enabled(false, 0);
        } else {
            printf("usage: stream on|off [hz]\n");
        }
    } else if (strcmp(tok, "log") == 0) {
        const char *arg = strtok(NULL, " \t");
        cmd_log(arg, strtok(NULL, " \t"));
    } else if (strcmp(tok, "link") == 0) {
        cmd_link(strtok(NULL, " \t"));
    } else if (strcmp(tok, "arm") == 0) {
        cmd_arm();
    } else if (strcmp(tok, "drive") == 0) {
        const char *speed = strtok(NULL, " \t");
        const char *turn = strtok(NULL, " \t");
        cmd_drive(speed, turn, strtok(NULL, " \t"));
    } else if (strcmp(tok, "disarm") == 0) {
        balance_cmd_t cmd = {.cmd = CMD_DISARM};
        balance_control_send_cmd(&cmd);
        note_sent();  // a pasted 'arm' or 'load' after it checks the state it leaves
        printf("OK (auto-arm held off %g s)\n", (double)ARM_HOLDOFF_AFTER_DISARM_S);
    } else if (strcmp(tok, "rate") == 0) {
        const char *motor = strtok(NULL, " \t");
        const char *sps_str = strtok(NULL, " \t");
        if (motor == NULL || sps_str == NULL || (motor[0] != 'l' && motor[0] != 'r')) {
            printf("usage: rate <l|r> <steps_per_s>\n");
            return;
        }
        // Core 1 runs the bench rates only in IDLE and drops them otherwise.
        balance_snapshot_t s;
        const bool synced = wait_core1(&s);
        const cli_gate_t gate = cli_gate_bench(synced, s.state);
        if (gate == CLI_GATE_BUSY) {
            printf("ERR: core 1 busy — earlier commands not applied yet, rate not sent; "
                   "rate again\n");
            return;
        }
        if (gate != CLI_GATE_SEND) {
            printf("ERR: state %s — 'disarm' first; rate not sent\n", state_name(s.state));
            return;
        }
        balance_cmd_t cmd = {.cmd = CMD_OPEN_LOOP_RATE,
                             .param_id = motor[0] == 'l' ? 0 : 1,
                             .value = strtof(sps_str, NULL)};
        if (!balance_control_send_cmd(&cmd)) {
            printf("ERR: command queue full — rate not sent\n");
            return;
        }
        note_sent();
        printf("OK (disarmed bench mode only)\n");
    } else if (strcmp(tok, "cal") == 0) {
        cmd_cal();
    } else if (strcmp(tok, "save") == 0) {
        cmd_save();
    } else if (strcmp(tok, "load") == 0) {
        // Core 1 applies parameters, gains and controller in RUN but ignores
        // the mount there, so a load while armed would leave the mirror (and
        // `get`) on a mount core 1 is not applying. Disarmed only, like save.
        balance_snapshot_t s;
        const bool synced = wait_core1(&s);
        const cli_gate_t gate = cli_gate_load(synced, s.state);
        if (gate == CLI_GATE_BUSY) {
            printf("ERR: core 1 busy — earlier commands not applied yet, nothing loaded; "
                   "load again\n");
            return;
        }
        if (gate != CLI_GATE_SEND) {
            printf("ERR: disarm first — load could change the mount, which core 1 keeps while "
                   "armed; nothing loaded\n");
            return;
        }
        bool found = param_store_load(mirror);
        boot_note[0] = '\0';
        // The solve in sync_all() takes a few ms; if the hold-upright gesture
        // arms core 1 before the burst drains, core 1 drops the mount.
        // adopt_mount() reports that and keeps the mirror on what core 1
        // applies.
        // Say whether a record was found in every case: when the mount is
        // dropped or unconfirmed, the rest of the burst was still applied.
        if (!sync_all(true)) {
            printf("%s, but nothing was sent to core 1; load again\n",
                   found ? "stored params found" : "no stored params");
        } else if (adopt_mount(mirror->imu_mount)) {
            printf("%s\n", found ? "OK loaded from flash" : "no stored params — defaults loaded");
        } else {
            printf("%s: params, gains and controller applied; the mount was not confirmed "
                   "(above)\n",
                   found ? "loaded from flash" : "no stored params — defaults loaded");
        }
        if (boot_note[0] != '\0') {
            printf("%s\n", boot_note);
        }
        print_lqr();
    } else {
        printf("ERR: unknown command '%s' — try 'help'\n", tok);
    }
}

void cli_init(balance_params_t *params)
{
    mirror = params;
    line_len = 0;
    boot_note[0] = '\0';

    // Boot solve. balance_control_init() already holds the parameters and
    // starts core 1 on the PID; this hands over K and, if the saved mode is
    // LQR and the solve succeeded, the switch. Runs before core 1 launches.
    sync_all(false);

    adc_init();
    adc_gpio_init(PIN_BATT_ADC);
    pack_init(mirror);
    gpio_init(PIN_BATT_ADC_ENABLE);
    gpio_put(PIN_BATT_ADC_ENABLE, 0);
    gpio_set_dir(PIN_BATT_ADC_ENABLE, GPIO_OUT);
}

void cli_print_boot_notes(void)
{
    printf("ctrl: %s\n", ctrl_name(mirror->ctrl_mode));
    if (boot_note[0] != '\0') {
        printf("%s\n", boot_note);
    }
    print_lqr();
}

void cli_poll(void)
{
    for (;;) {
        int c = getchar_timeout_us(0);
        if (c == PICO_ERROR_TIMEOUT) {
            return;
        }
        if (c == '\r' || c == '\n') {
            if (line_len > 0) {
                line[line_len] = '\0';
                handle_line(line);
                line_len = 0;
            }
        } else if (c == 0x7F || c == '\b') {
            if (line_len > 0) {
                line_len--;
            }
        } else if (line_len < CLI_LINE_MAX - 1 && c >= 0x20 && c < 0x7F) {
            line[line_len++] = (char)c;
        }
    }
}
