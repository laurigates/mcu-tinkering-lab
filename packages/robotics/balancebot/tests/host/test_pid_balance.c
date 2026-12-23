// The PID cascade with the default gains, closed around the model the LQR uses
// (lqr.h) with the rev1 robot's numbers: does it balance, drive, and take over
// from the LQR? The loop below is core 1's RUN branch (balance_control.c) with
// its units and clamps, plus one tick of delay (#742).
#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "config.h"
#include "ctrl_switch.h"
#include "drive.h"
#include "lqr.h"
#include "pid.h"

// assert() aborts without flushing a redirected stdout, so print and flush
// the failing case's name first (.claude/rules/testing.md).
static void check(int cond, const char *what)
{
    if (!cond) {
        printf("FAIL: %s\n", what);
        fflush(stdout);
    }
    assert(cond);
}

// Tuned on the robot on 2026-11-23 (README "Tuning loop").
#define ROBOT_L_EFF_M 0.21
#define ROBOT_WHEEL_DIAM_M 0.065f
#define ROBOT_LQR_R 10.0

#define DEG (3.14159265358979 / 180.0)
static const float DT = CONTROL_DT_S;

typedef struct {
    // Plant, SI units. theta > 0 leans towards +x.
    double l_eff, theta, theta_dot, v, x;
    double u_next;  // acceleration commanded in the last tick
    // Controller, as in balance_control.c.
    pid_t angle_pid, vel_pid;
    ctrl_switch_t sw;
    drive_t drive;
    float K[LQR_N];
    float spm, setpoint, wheel_rate, wheel_pos, last_accel;
    unsigned tick;
} sim_t;

static void sim_init(sim_t *s, double l_eff, double lean_deg)
{
    memset(s, 0, sizeof *s);
    s->l_eff = l_eff;
    s->theta = lean_deg * DEG;
    s->spm = lqr_steps_per_metre(DEFAULT_STEPS_PER_REV, ROBOT_WHEEL_DIAM_M);
    pid_init(&s->angle_pid, DEFAULT_ANGLE_KP, DEFAULT_ANGLE_KI, DEFAULT_ANGLE_KD, 0.0f,
             ANGLE_PID_OUT_MAX);
    pid_limit_i_term(&s->angle_pid, ANGLE_I_TERM_MAX_SPS2);
    pid_init(&s->vel_pid, DEFAULT_VEL_KP, DEFAULT_VEL_KI, 0.0f, 0.0f, MAX_LEAN_OFFSET_DEG);
    pid_limit_i_term(&s->vel_pid, MAX_LEAN_OFFSET_DEG);
    ctrl_switch_init(&s->sw);
    drive_reset(&s->drive);
    const lqr_model_t model = {ROBOT_L_EFF_M, LQR_G_MPS2};
    const lqr_weights_t weights = {
        {LQR_DEFAULT_Q_THETA, LQR_DEFAULT_Q_DTHETA, LQR_DEFAULT_Q_X, LQR_DEFAULT_Q_DX},
        ROBOT_LQR_R,
    };
    lqr_result_t r;
    check(lqr_solve(&model, &weights, DT, &r) == LQR_OK, "the robot's LQR solves");
    memcpy(s->K, r.K, sizeof s->K);
}

static float clampf(float v, float max)
{
    return v > max ? max : (v < -max ? -max : v);
}

// One tick; false once the robot is past the tilt cutoff.
static bool sim_step(sim_t *s)
{
    const float pitch = (float)(-s->theta / DEG);
    const float gyro = (float)(-s->theta_dot / DEG);
    drive_step(&s->drive, DT, DRIVE_SPEED_ACCEL_SPS2, DRIVE_TURN_ACCEL_SPS2);
    const float vref = s->drive.speed_ref_sps;
    float accel;
    if (s->sw.mode == CTRL_LQR) {
        const float x_err = (s->wheel_pos - s->sw.x_ref_steps) / s->spm;
        accel = lqr_accel(s->K, lqr_theta_from_pitch(pitch), lqr_theta_dot_from_gyro(gyro), x_err,
                          (s->wheel_rate - vref) / s->spm) *
                s->spm;
        accel = clampf(accel, ANGLE_PID_OUT_MAX);
    } else {
        if (s->sw.pid_bumpless_pending) {
            s->setpoint =
                ctrl_switch_resume_pid(&s->sw, &s->angle_pid, &s->vel_pid, vref, s->wheel_rate,
                                       pitch, gyro, DT, DT * VELOCITY_LOOP_DIV, s->last_accel);
        } else if (s->tick % VELOCITY_LOOP_DIV == 0) {
            s->setpoint =
                ctrl_pid_lean_setpoint(&s->vel_pid, vref, s->wheel_rate, DT * VELOCITY_LOOP_DIV);
        }
        accel = pid_update(&s->angle_pid, s->setpoint, pitch, gyro, DT);
    }
    s->last_accel = accel;
    const float rate = clampf(s->wheel_rate + accel * DT, DEFAULT_MAX_RATE_SPS);
    const double u = s->u_next;
    s->u_next = (double)((rate - s->wheel_rate) / DT / s->spm);
    s->wheel_rate = rate;
    s->wheel_pos += rate * DT;
    s->tick++;

    s->theta_dot += (LQR_G_MPS2 * sin(s->theta) - u * cos(s->theta)) / s->l_eff * (double)DT;
    s->theta += s->theta_dot * (double)DT;
    s->v += u * (double)DT;
    s->x += s->v * (double)DT;
    return fabs(s->theta) < (double)TILT_CUTOFF_DEG * DEG;
}

// Run for `seconds`; false if it fell. The furthest it got from x = 0 goes to
// *x_max when given.
static bool sim_run(sim_t *s, double seconds, double *x_max)
{
    double far = 0.0;
    const int ticks = (int)(seconds * CONTROL_LOOP_HZ);
    for (int i = 0; i < ticks; i++) {
        if (!sim_step(s)) {
            printf("fell after %.2f s\n", (double)s->tick * (double)DT);
            return false;
        }
        far = fmax(far, fabs(s->x));
    }
    if (x_max != NULL) {
        *x_max = far;
    }
    return true;
}

static void test_kp_beats_gravity(void)
{
    // Below g the wheels cannot out-accelerate the fall at any lean.
    const float spm = lqr_steps_per_metre(DEFAULT_STEPS_PER_REV, ROBOT_WHEEL_DIAM_M);
    const float needed = (float)(LQR_G_MPS2 * DEG) * spm;
    check(DEFAULT_ANGLE_KP > 2.0f * needed, "kp is well above what gravity needs");
}

static void test_catches_a_lean_and_holds(void)
{
    // The length is an estimate, so the gains must not depend on it closely.
    static const double lengths[] = {0.15, ROBOT_L_EFF_M, 0.30};
    for (unsigned i = 0; i < sizeof lengths / sizeof lengths[0]; i++) {
        for (int sign = -1; sign <= 1; sign += 2) {
            sim_t s;
            double x_max;
            sim_init(&s, lengths[i], sign * (double)ARM_GESTURE_DEG);
            check(sim_run(&s, 15.0, &x_max), "stays up from the edge of the arm window");
            check(x_max < 0.12, "without running off");
            check(fabs(s.theta) < 0.1 * DEG && fabs(s.v) < 0.005, "and comes to rest");
            check(fabs(s.x) < 0.02, "close to where it started");
        }
    }
}

static void test_drives(void)
{
    for (int sign = -1; sign <= 1; sign += 2) {
        sim_t s;
        sim_init(&s, ROBOT_L_EFF_M, 0.0);
        check(sim_run(&s, 1.0, NULL), "stands");
        const float speed = 1000.0f * (float)sign;
        const float max = DRIVE_SPEED_MAX_FRAC * DEFAULT_MAX_RATE_SPS;
        drive_command(&s.drive, speed, 0.0f, 8.0f, max, 0.0f);
        check(sim_run(&s, 8.0, NULL), "stays up while driving");
        check(fabsf(s.wheel_rate - speed) < 150.0f, "at the speed asked for, that way");
        check(sim_run(&s, 10.0, NULL), "stays up after it");
        check(fabsf(s.wheel_rate) < 50.0f, "and stops");
        // 1000 steps/s for 8 s, less the ramp up, plus the ramp down.
        check(fabs(s.x * sign - 8000.0 / (double)s.spm) < 0.1, "at about the distance driven");
    }
}

// From the LQR in the middle of catching a push, to the PID.
static void test_takes_over_from_lqr(void)
{
    for (int ms = 0; ms <= 2000; ms += 100) {
        sim_t s;
        sim_init(&s, ROBOT_L_EFF_M, 3.0);
        check(ctrl_switch_request(&s.sw, CTRL_LQR, true, s.spm, true, s.wheel_pos, &s.setpoint),
              "on the LQR");
        check(sim_run(&s, 0.2 + ms / 1000.0, NULL), "the LQR holds it");
        const float before = s.last_accel;
        // What the LQR itself would do next, for scale.
        sim_t lqr = s;
        check(sim_step(&lqr), "one more LQR tick");
        const float own_step = fabsf(lqr.last_accel - before);
        check(ctrl_switch_request(&s.sw, CTRL_PID, true, s.spm, true, s.wheel_pos, &s.setpoint),
              "to the PID");
        check(sim_step(&s), "the switch tick");
        check(fabsf(s.last_accel - before) <= own_step + 1.0f, "no step in the output");
        check(sim_run(&s, 15.0, NULL), "the PID keeps it up");
        check(fabs(s.theta) < 0.1 * DEG && fabs(s.v) < 0.005, "and comes to rest");
    }
}

// Armed and held off balance by hand, the integral must not charge up so far
// that letting go throws the robot over.
static void test_held_by_hand(void)
{
    sim_t s;
    sim_init(&s, ROBOT_L_EFF_M, 2.0);
    for (int i = 0; i < 10 * CONTROL_LOOP_HZ; i++) {
        pid_update(&s.angle_pid, 0.0f, -2.0f, 0.0f, DT);
    }
    check(fabsf(s.angle_pid.ki * s.angle_pid.integral) <= ANGLE_I_TERM_MAX_SPS2 * 1.001f,
          "the I term stops at its limit");
    check(sim_run(&s, 15.0, NULL), "let go at 2 degrees, it stays up");
}

int main(void)
{
    test_kp_beats_gravity();
    test_catches_a_lean_and_holds();
    test_drives();
    test_takes_over_from_lqr();
    test_held_by_hand();
    printf("test_pid_balance: all tests passed\n");
    return 0;
}
