/**
 * @file test_reactive_controller.c
 * @brief Host-based unit tests for reactive_controller decision logic.
 *
 * Exercises the one-tick executor via reactive_controller_tick_for_test(),
 * which reactive_controller.c exposes under REACTIVE_CONTROLLER_HOST_TEST=1.
 * Motor commands are captured by motor_controller_stub.c; distance readings
 * are injected per sensor via ultrasonic_test_set_distance(); goals are written
 * via goal_state_write(). Each test primes the front sensor's smoothing filter
 * with three readings before probing behaviour so the running mean stabilises.
 * The host stub returns a reading on every poll, so one tick is one reading;
 * the target's read takes several ticks (test_ultrasonic_core.c pins that).
 */

#include "cliff_sensor.h"
#include "goal_state.h"
#include "head_aim.h"
#include "motion_bound_core.h"
#include "motor_controller.h"
#include "reactive_controller.h"
#include "scene_change.h"
#include "sound_clips.h"
#include "ultrasonic.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

/* From motor_controller_stub.c */
void motor_stub_reset(void);
int motor_stub_get_last_call(void);

/* g_last_call values recorded by motor_controller_stub.c. */
#define MOTOR_CALL_NONE 0
#define MOTOR_CALL_COAST 1
#define MOTOR_CALL_BRAKE 2
#define MOTOR_CALL_DRIVE 3
void motor_stub_get_last_state(uint8_t *left_speed, uint8_t *right_speed, uint8_t *left_direction,
                               uint8_t *right_direction);

/* From reactive_controller.c (host-test build) */
void reactive_controller_tick_for_test(void);
void reactive_controller_set_face_forward_for_test(bool face_forward);

/* From servo_controller_stub.c */
#include "servo_controller.h"
void servo_stub_reset(bool initialized);
int servo_stub_writes(void);
int servo_stub_out_of_limit_attempts(void);
void servo_stub_set_enabled(bool pan, bool tilt);
void servo_stub_set_limits(int16_t pan_min, int16_t pan_max, int16_t tilt_min, int16_t tilt_max);

/* sound_clips.c: one request slot, counted here. */
static int s_horn_requests;
void sound_clips_request(sound_clip_t clip)
{
    if (clip == SOUND_CLIP_HORN) {
        s_horn_requests++;
    }
}

/* =========================================================================
 * Test harness
 * ========================================================================= */

static int test_count = 0;
static int test_pass = 0;

static void test_assert(int cond, const char *file, int line, const char *expr)
{
    if (!cond) {
        printf("FAIL: %s:%d assertion failed: %s\n", file, line, expr);
        assert(cond);
    }
}

#define ASSERT(cond) test_assert((cond), __FILE__, __LINE__, #cond)

static void test_run(const char *name, void (*fn)(void))
{
    test_count++;
    printf("[%d] Running: %s...\n", test_count, name);
    fflush(stdout);
    fn();
    test_pass++;
    printf("     PASS\n");
}

/* =========================================================================
 * Fixtures
 * ========================================================================= */

/**
 * Reset all module state so each test starts from a known baseline.
 *
 * Note: the smoothing buffer and the manual-override lease inside
 * reactive_controller.c are *process-local* static state, cleared only by
 * reactive_controller_init(). init() is idempotent and returns early when the
 * controller is already running, so stop() first — otherwise every setup() after
 * the first is a no-op and state leaks between tests. (That was previously
 * masked: prime_distance() happens to refill the whole 3-sample filter, so the
 * stale buffer never showed up.)
 */
static void setup(void)
{
    reactive_controller_stop(); /* no-op on the first call */
    goal_state_init();
    goal_state_force_stop(); /* clear any prior goal */
    motor_stub_reset();
    s_horn_requests = 0;
    /* No servos by default: the tests above the head section pin the
     * wheel-only behaviour, which is exactly what a board without a working
     * pan/tilt head must keep doing. Head tests re-reset with servos present. */
    servo_stub_reset(false);
    ultrasonic_test_set_distance(ULTRASONIC_FRONT, 100); /* "clear" default */
    ultrasonic_test_set_distance(ULTRASONIC_REAR, 100);
    /* No floor sensors by default: the cliff reflex stays disarmed, which is
     * what a board without an MCP23017 runs. Cliff tests fit them. */
    cliff_sensor_test_set(false, false, false, false);
    reactive_controller_init(); /* clears smoothing buffer + manual lease */
}

/** Prime the front sensor's 3-sample running-mean filter at @p cm. */
static void prime_distance(uint16_t cm)
{
    ultrasonic_test_set_distance(ULTRASONIC_FRONT, cm);
    for (int i = 0; i < 3; i++) {
        reactive_controller_tick_for_test();
    }
}

static void get_motor_state(uint8_t *l_speed, uint8_t *r_speed, uint8_t *l_dir, uint8_t *r_dir)
{
    motor_stub_get_last_state(l_speed, r_speed, l_dir, r_dir);
}

/* =========================================================================
 * Tests
 * ========================================================================= */

/* Reflex latch: smoothed distance < 15 cm → brake, regardless of goal.
 *
 * Asserting the recorded speeds are zero is NOT enough — motor_stop() (coast)
 * and motor_brake() (short brake) both leave every recorded field at zero, so
 * a speeds-only assertion passes against either and pins neither. The
 * last-call check is the part with teeth. */
static void test_reflex_latch_overrides_drive(void)
{
    setup();

    goal_t drive = {
        .kind = GOAL_KIND_DRIVE,
        .params.drive = {.heading_deg = 0, .distance_cm = 200, .speed_pct = 80},
    };
    ASSERT(goal_state_write(&drive, 1500) == ESP_OK);

    prime_distance(10); /* 10 cm — well below the 15 cm threshold */

    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ls == 0);
    ASSERT(rs == 0);
    /* Brake, not coast: this is the one path where stopping distance matters. */
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_BRAKE);
}

/* Reflex release: distance back above threshold → goal takes effect. */
static void test_reflex_release(void)
{
    setup();

    goal_t drive = {
        .kind = GOAL_KIND_DRIVE,
        .params.drive = {.heading_deg = 0, .distance_cm = 200, .speed_pct = 80},
    };
    ASSERT(goal_state_write(&drive, 1500) == ESP_OK);

    /* Block, then clear. 3 ticks at 30 cm fully flushes the 3-sample buffer. */
    prime_distance(10);
    prime_distance(30);

    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ls > 0);
    ASSERT(rs > 0);
    ASSERT(ld == 1);
    ASSERT(rd == 1);
}

/* reflex_trips counts each latch once, on the rising edge, so the planner can
 * see a brake that tripped and released between two of its samples. */
static void test_reflex_trips_counts_each_latch_once(void)
{
    setup();
    prime_distance(100);
    reactive_telemetry_t t = {0};
    reactive_controller_get_telemetry(&t);
    ASSERT(!t.reflex_active);
    /* The host build keeps telemetry across tests, so count from here. */
    const uint32_t base = t.reflex_trips;

    prime_distance(10); /* three ticks latched: still one trip */
    reactive_controller_get_telemetry(&t);
    ASSERT(t.reflex_active);
    ASSERT(t.reflex_trips == base + 1);

    prime_distance(30); /* released */
    reactive_controller_get_telemetry(&t);
    ASSERT(!t.reflex_active);
    ASSERT(t.reflex_trips == base + 1);

    prime_distance(10); /* second latch */
    reactive_controller_get_telemetry(&t);
    ASSERT(t.reflex_trips == base + 2);
}

/* GOAL_KIND_TRACK centered box → both wheels within 5%. */
static void test_track_centered(void)
{
    setup();

    goal_t track = {
        .kind = GOAL_KIND_TRACK,
        .params.track = {.ymin = 400, .xmin = 400, .ymax = 600, .xmax = 600, .max_speed_pct = 60},
    };
    ASSERT(goal_state_write(&track, 1500) == ESP_OK);

    prime_distance(100);

    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);

    /* Centre of (400..600) = 500 → error 0 → left == right. */
    ASSERT(ls == rs);
    ASSERT(ld == 1);
    ASSERT(rd == 1);

    /* Within 5 % of expected 60 % of 255 = 153 */
    int32_t diff = (int32_t)ls - 153;
    if (diff < 0)
        diff = -diff;
    ASSERT(diff < 10);
}

/* GOAL_KIND_TRACK right-biased box → right wheel slower. */
static void test_track_right_biased(void)
{
    setup();

    goal_t track = {
        .kind = GOAL_KIND_TRACK,
        .params.track = {.ymin = 400, .xmin = 700, .ymax = 600, .xmax = 900, .max_speed_pct = 60},
    };
    ASSERT(goal_state_write(&track, 1500) == ESP_OK);

    prime_distance(100);

    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);

    /* Centre = 800 → error +300 → left faster, right slower. */
    ASSERT(ls > rs);
    ASSERT(ld == 1);
    ASSERT(rd == 1);
}

/* GOAL_KIND_DRIVE heading=0 → both wheels forward at commanded speed. */
static void test_drive_straight(void)
{
    setup();

    goal_t drive = {
        .kind = GOAL_KIND_DRIVE,
        .params.drive = {.heading_deg = 0, .distance_cm = 100, .speed_pct = 50},
    };
    ASSERT(goal_state_write(&drive, 1500) == ESP_OK);

    prime_distance(100);

    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);

    /* 50 % of 255 = 127 */
    ASSERT(ls == rs);
    ASSERT(ls >= 126 && ls <= 128);
    ASSERT(ld == 1);
    ASSERT(rd == 1);
}

/** Tick on past a drive's opening turn; prime_distance() ran three ticks. */
static void finish_turn(int16_t body_heading, uint16_t distance_cm, uint8_t speed_pct)
{
    const uint32_t turn_ms = motion_bound_drive_turn_ms(body_heading, distance_cm, speed_pct);
    for (uint32_t i = 0; i < turn_ms / REACTIVE_LOOP_PERIOD_MS; ++i) {
        reactive_controller_tick_for_test();
    }
}

/* GOAL_KIND_DRIVE heading=+45 on a skid-steer chassis: turn right in place
 * for the heading's rotate time, then drive straight. */
static void test_drive_turn_right(void)
{
    setup();

    goal_t drive = {
        .kind = GOAL_KIND_DRIVE,
        .params.drive = {.heading_deg = 45, .distance_cm = 100, .speed_pct = 80},
    };
    ASSERT(goal_state_write(&drive, 1500) == ESP_OK);

    prime_distance(100);

    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    /* Turning clockwise in place (left forward, right back) at rotate speed. */
    ASSERT(ld == 1 && rd == 0);
    ASSERT(ls == 153 && rs == 153);

    finish_turn(45, 100, 80);
    get_motor_state(&ls, &rs, &ld, &rd);
    /* Then straight ahead at 80 % of 255 = 204. */
    ASSERT(ld == 1 && rd == 1);
    ASSERT(ls == rs && ls == 204);
}

/* A drive turns no longer than the heading takes: the tick before the turn
 * ends still turns, and the bound grows by the turn. */
static void test_drive_turn_lasts_its_heading(void)
{
    setup();
    goal_t drive = {
        .kind = GOAL_KIND_DRIVE,
        .params.drive = {.heading_deg = -30, .distance_cm = 100, .speed_pct = 50},
    };
    ASSERT(goal_state_write(&drive, 60000) == ESP_OK);

    /* Tick k runs at k * 33 ms; the turn holds while k * 33 < turn_ms. */
    const uint32_t turn_ms = motion_bound_drive_turn_ms(-30, 100, 50);
    const uint32_t last_turning = (turn_ms - 1u) / REACTIVE_LOOP_PERIOD_MS;
    uint8_t ls, rs, ld, rd;
    for (uint32_t k = 0; k <= last_turning; ++k) {
        reactive_controller_tick_for_test();
        get_motor_state(&ls, &rs, &ld, &rd);
        ASSERT(ld == 0 && rd == 1); /* counter-clockwise: left back, right forward */
    }
    reactive_controller_tick_for_test();
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ld == 1 && rd == 1 && ls == rs);
}

/* The planner's drive tool says 180 = backward (gemini_backend.c). A heading
 * past ±90 reverses both wheels; until #1025 it pivoted forward instead, into
 * whatever the robot was trying to back away from. */
static void drive_goal(int16_t heading, uint8_t speed_pct)
{
    goal_t drive = {
        .kind = GOAL_KIND_DRIVE,
        .params.drive = {.heading_deg = heading, .distance_cm = 25, .speed_pct = speed_pct},
    };
    ASSERT(goal_state_write(&drive, 1500) == ESP_OK);
    prime_distance(100);
}

static void test_drive_backward_reverses(void)
{
    setup();
    drive_goal(180, 50);

    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ld == 0);
    ASSERT(rd == 0);
    ASSERT(ls == rs); /* straight back: no bias */
    ASSERT(ls >= 126 && ls <= 128);

    setup();
    drive_goal(-180, 50);
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ld == 0 && rd == 0 && ls == rs);
}

/* Backing up and to the right: the rear swings right, so the robot turns
 * counter-clockwise by the mirrored heading (180 - 135 = 45), then backs
 * straight up. */
static void test_drive_back_right_turns_then_reverses(void)
{
    setup();
    drive_goal(135, 80);
    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ld == 0 && rd == 1); /* counter-clockwise */

    finish_turn(135, 25, 80);
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ld == 0 && rd == 0);
    ASSERT(ls == rs && ls == 204);

    setup();
    drive_goal(-135, 80);
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ld == 1 && rd == 0); /* back and to the left: clockwise */
}

/* ±90 still drives forward after its turn: the boundary belongs to the
 * forward half. */
static void test_drive_heading_90_stays_forward(void)
{
    setup();
    drive_goal(90, 80);
    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ld == 1 && rd == 0); /* turning clockwise first */
    finish_turn(90, 25, 80);
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ld == 1 && rd == 1 && ls == rs);
}

/* GOAL_KIND_ROTATE angle=+30 → CW (right back, left forward). */
static void test_rotate_cw(void)
{
    setup();

    goal_t rot = {
        .kind = GOAL_KIND_ROTATE,
        .params.rotate = {.angle_deg = 30},
    };
    ASSERT(goal_state_write(&rot, 1500) == ESP_OK);

    prime_distance(100);

    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);

    /* motor_rotate_cw stub: left=1 (fwd), right=0 (back) */
    ASSERT(ld == 1);
    ASSERT(rd == 0);
    ASSERT(ls > 0);
    ASSERT(rs > 0);
}

/* GOAL_KIND_ROTATE angle=-30 → CCW (left back, right forward). */
static void test_rotate_ccw(void)
{
    setup();

    goal_t rot = {
        .kind = GOAL_KIND_ROTATE,
        .params.rotate = {.angle_deg = -30},
    };
    ASSERT(goal_state_write(&rot, 1500) == ESP_OK);

    prime_distance(100);

    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);

    /* motor_rotate_ccw stub: left=0 (back), right=1 (fwd) */
    ASSERT(ld == 0);
    ASSERT(rd == 1);
}

/* #1057: a rotate goal runs for the time its angle takes at the estimated yaw
 * rate (90 deg at 110 deg/s = 819 ms), then coasts under the same goal. */
static void test_rotate_stops_after_its_angle(void)
{
    setup();
    goal_t rot = {.kind = GOAL_KIND_ROTATE, .params.rotate = {.angle_deg = 90}};
    ASSERT(goal_state_write(&rot, 60000) == ESP_OK);

    /* Tick k runs at k * 33 ms: ticks 0..24 end at 792 ms, tick 25 at 825 ms. */
    const uint32_t n_ticks = motion_bound_rotate_ms(90) / REACTIVE_LOOP_PERIOD_MS + 1u; /* 25 */
    for (uint32_t i = 0; i < n_ticks; i++) {
        reactive_controller_tick_for_test();
    }
    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ls > 0 && rs > 0 && ld == 1 && rd == 0); /* 792 ms: still turning CW */
    reactive_controller_tick_for_test();            /* 825 ms: past the bound */
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ls == 0 && rs == 0);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_COAST);
    for (int i = 0; i < 100; i++) {
        reactive_controller_tick_for_test();
    }
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_COAST);
}

/* #1057: no drive runs past MOTION_BOUND_CAP_MS, and a new goal_state write
 * starts its own bound. */
static void test_drive_capped_and_new_goal_restarts(void)
{
    setup();
    goal_t drv = {.kind = GOAL_KIND_DRIVE,
                  .params.drive = {.heading_deg = 0, .distance_cm = 1000, .speed_pct = 50}};
    ASSERT(goal_state_write(&drv, 60000) == ESP_OK);
    const uint32_t cap_ticks = MOTION_BOUND_CAP_MS / REACTIVE_LOOP_PERIOD_MS + 1u; /* to 2970 ms */
    for (uint32_t i = 0; i < cap_ticks; i++) {
        reactive_controller_tick_for_test();
    }
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_DRIVE);
    reactive_controller_tick_for_test();
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_COAST);

    ASSERT(goal_state_write(&drv, 60000) == ESP_OK);
    reactive_controller_tick_for_test();
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_DRIVE);
}

/* Stale goal (TTL expired) → motor_stop. */
static int64_t g_test_time_us;
static int64_t test_clock(void)
{
    return g_test_time_us;
}

static void test_stale_goal_stops(void)
{
    setup();

    g_test_time_us = 0;
    goal_state_set_clock_override(test_clock);

    goal_t drive = {
        .kind = GOAL_KIND_DRIVE,
        .params.drive = {.heading_deg = 0, .distance_cm = 100, .speed_pct = 80},
    };
    ASSERT(goal_state_write(&drive, 1000) == ESP_OK);

    /* Advance past TTL */
    g_test_time_us = 2000 * 1000LL;

    prime_distance(100);

    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ls == 0);
    ASSERT(rs == 0);

    goal_state_set_clock_override(NULL);
    /* Coast, not brake. reactive_controller stops on every 30 Hz tick it is
     * not driving, so braking here would hold the windings shorted for as
     * long as the robot is parked. */
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_COAST);
}

/* =========================================================================
 * Manual override (console / bench driving)
 * =========================================================================
 *
 * The three properties that make routing console commands through the executor
 * safe, rather than letting a second task write the motors directly:
 * a manual command beats a live goal, the obstacle reflex still beats a manual
 * command, and the lease expires on its own so the planner resumes.
 */

/* A manual command takes precedence over a fresh planner goal. */
static void test_manual_overrides_goal(void)
{
    setup();
    prime_distance(100); /* clear path */

    goal_t drive = {
        .kind = GOAL_KIND_DRIVE,
        .params.drive = {.heading_deg = 0, .distance_cm = 200, .speed_pct = 100},
    };
    ASSERT(goal_state_write(&drive, 5000) == ESP_OK);

    /* Reverse is deliberately something no goal kind can express — if the goal
     * were winning, both directions would read forward. */
    ASSERT(reactive_controller_manual(REACTIVE_MANUAL_BACKWARD, 120, 1000) == ESP_OK);
    reactive_controller_tick_for_test();

    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ls == 120);
    ASSERT(rs == 120);
    ASSERT(ld == 0); /* backward */
    ASSERT(rd == 0);
}

/* The obstacle reflex still wins — a manual command cannot drive into a wall. */
static void test_reflex_overrides_manual(void)
{
    setup();

    ASSERT(reactive_controller_manual(REACTIVE_MANUAL_FORWARD, 200, 5000) == ESP_OK);
    prime_distance(10); /* below the 15 cm threshold */

    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ls == 0);
    ASSERT(rs == 0);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_BRAKE);
}

/* -------------------------------------------------------------------------
 * The reflex holds only motion toward the obstacle (#1026). Until then it
 * braked every wheel command, so a robot with something in front of it could
 * neither back out nor turn away, and stayed stuck until the obstacle left.
 * ------------------------------------------------------------------------- */

/* Front blocked: a reverse goal backs out. */
static void test_reflex_lets_a_reverse_goal_back_out(void)
{
    setup();
    drive_goal(180, 50);
    prime_distance(10);

    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(motor_stub_get_last_call() != MOTOR_CALL_BRAKE);
    ASSERT(ld == 0 && rd == 0);
    ASSERT(ls > 0 && rs > 0);
    reactive_telemetry_t t = {0};
    ASSERT(reactive_controller_get_telemetry(&t) == ESP_OK);
    ASSERT(t.reflex_active); /* the reflex still reports what the sensor sees */
}

/* Front blocked: a rotate goal turns in place, away from it. */
static void test_reflex_lets_a_rotate_goal_turn(void)
{
    setup();
    goal_t rot = {.kind = GOAL_KIND_ROTATE, .params.rotate = {.angle_deg = 90}};
    ASSERT(goal_state_write(&rot, 1500) == ESP_OK);
    prime_distance(10);

    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(motor_stub_get_last_call() != MOTOR_CALL_BRAKE);
    ASSERT(ld != rd); /* opposite directions: in place */
    ASSERT(ls > 0 && rs > 0);
}

/* Front blocked: the operator can back the robot out by hand. */
static void test_reflex_lets_manual_backward_out(void)
{
    setup();
    ASSERT(reactive_controller_manual(REACTIVE_MANUAL_BACKWARD, 120, 5000) == ESP_OK);
    prime_distance(10);

    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ls == 120 && rs == 120);
    ASSERT(ld == 0 && rd == 0);
}

/* Anything with a forward component is still braked: the forward part of a
 * drive with a heading and a manual turn both move the front toward the
 * obstacle. The drive's opening turn in place runs, as a rotate goal does. */
static void test_reflex_still_brakes_forward_arcs(void)
{
    setup();
    drive_goal(90, 80);
    prime_distance(10);
    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ld == 1 && rd == 0 && ls == 153 && rs == 153); /* still turning */
    finish_turn(90, 25, 80);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_BRAKE);

    setup();
    ASSERT(reactive_controller_manual(REACTIVE_MANUAL_LEFT, 200, 5000) == ESP_OK);
    prime_distance(10);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_BRAKE);
}

/* The rear rangefinder gates reversing the same way the front one gates
 * driving: blocked behind, a reverse is braked, front clear or not. */
static void test_rear_obstacle_brakes_a_reverse(void)
{
    setup();
    ultrasonic_test_set_distance(ULTRASONIC_REAR, 10);
    drive_goal(180, 50); /* front clear (prime_distance(100)) */
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_BRAKE);

    setup();
    ultrasonic_test_set_distance(ULTRASONIC_REAR, 10);
    ASSERT(reactive_controller_manual(REACTIVE_MANUAL_BACKWARD, 120, 5000) == ESP_OK);
    prime_distance(10); /* boxed in front and back */
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_BRAKE);

    /* ...while driving forward with only the rear blocked is fine. */
    setup();
    ultrasonic_test_set_distance(ULTRASONIC_REAR, 10);
    drive_goal(0, 50);
    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ld == 1 && rd == 1 && ls > 0);
}

/* Boxed in front and behind, a turn in place is held too: the rear corners
 * sweep backward as the body turns. */
static void test_boxed_in_holds_a_turn_in_place(void)
{
    setup();
    ultrasonic_test_set_distance(ULTRASONIC_REAR, 10);
    goal_t rot = {.kind = GOAL_KIND_ROTATE, .params.rotate = {.angle_deg = 90}};
    ASSERT(goal_state_write(&rot, 1500) == ESP_OK);
    prime_distance(10);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_BRAKE);

    /* Rear blocked alone: turning in place still runs. */
    setup();
    ultrasonic_test_set_distance(ULTRASONIC_REAR, 10);
    ASSERT(goal_state_write(&rot, 1500) == ESP_OK);
    prime_distance(100);
    ASSERT(motor_stub_get_last_call() != MOTOR_CALL_BRAKE);
}

/* A stop goal under the reflex still brakes rather than coasting into it. */
static void test_reflex_brakes_a_stopped_robot(void)
{
    setup();
    prime_distance(10);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_BRAKE);
}

/* The lease expires by itself and the planner's goal resumes — no hand-back. */
static void test_manual_lease_expires_back_to_goal(void)
{
    setup();
    prime_distance(100);

    goal_t drive = {
        .kind = GOAL_KIND_DRIVE,
        .params.drive = {.heading_deg = 0, .distance_cm = 200, .speed_pct = 40},
    };
    ASSERT(goal_state_write(&drive, 60000) == ESP_OK);

    /* One loop period of lease → exactly one manual tick. */
    ASSERT(reactive_controller_manual(REACTIVE_MANUAL_BACKWARD, 120, REACTIVE_LOOP_PERIOD_MS) ==
           ESP_OK);

    reactive_controller_tick_for_test();
    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ld == 0); /* still manual: reverse */

    reactive_controller_tick_for_test();
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ld == 1); /* lease gone: goal drives forward again */
    ASSERT(rd == 1);
    ASSERT(ls == (uint8_t)(40 * 255 / 100));
}

/* An explicit STOP ends the lease immediately rather than holding for a TTL. */
static void test_manual_stop_clears_lease(void)
{
    setup();
    prime_distance(100);

    goal_t drive = {
        .kind = GOAL_KIND_DRIVE,
        .params.drive = {.heading_deg = 0, .distance_cm = 200, .speed_pct = 40},
    };
    ASSERT(goal_state_write(&drive, 60000) == ESP_OK);

    ASSERT(reactive_controller_manual(REACTIVE_MANUAL_FORWARD, 200, 60000) == ESP_OK);
    reactive_controller_tick_for_test();
    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ls == 200);

    ASSERT(reactive_controller_manual(REACTIVE_MANUAL_STOP, 0, 60000) == ESP_OK);
    reactive_controller_tick_for_test();
    get_motor_state(&ls, &rs, &ld, &rd);
    /* Back under planner control on the very next tick, not 60 s later. */
    ASSERT(ls == (uint8_t)(40 * 255 / 100));
}

/* =========================================================================
 * Pan/tilt head (issue #511): the head leads, the wheels follow
 * ========================================================================= */

/** setup(), with the servos initialised and enabled at the boot limits. */
static void setup_with_head(void)
{
    setup();
    servo_stub_reset(true);
    /* The tests in this section pin ADR-025's head: re-centre when nothing
     * directs it. The idle gaze (ADR-029, on at boot) has its own section. */
    reactive_controller_set_gaze(false);
}

static goal_t track_goal(uint16_t cx, int16_t capture_pan, uint8_t speed_pct)
{
    goal_t g = {
        .kind = GOAL_KIND_TRACK,
        .params.track = {.ymin = 450,
                         .xmin = cx - 50,
                         .ymax = 550,
                         .xmax = cx + 50,
                         .max_speed_pct = speed_pct},
        .head_pan_deg = capture_pan,
    };
    return g;
}

static void ticks(int n)
{
    for (int i = 0; i < n; ++i) {
        reactive_controller_tick_for_test();
    }
}

static int16_t head_pan(void)
{
    servo_position_t pos = {0};
    servo_get_position(&pos);
    return pos.pan_angle;
}

/* A target inside the head's travel is covered by the head: it turns toward
 * the target and the wheels creep straight instead of steering. */
static void test_head_leads_before_wheels(void)
{
    setup_with_head();
    prime_distance(100);

    goal_t g = track_goal(800, 0, 60); /* +18 deg */
    ASSERT(goal_state_write(&g, 60000) == ESP_OK);
    ticks(10);

    ASSERT(head_pan() == 18);
    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ls == rs); /* no differential: the head is doing the aiming */
    ASSERT(ld == 1 && rd == 1);
    ASSERT(ls == (uint8_t)(60 * 255 / 100));

    reactive_telemetry_t t;
    reactive_controller_get_telemetry(&t);
    ASSERT(t.head_mode == REACTIVE_HEAD_AIM);
}

/* A bearing past the pan engage edge turns the body in place toward it, and
 * the head comes back toward centre as the heading catches up. */
static void test_wheels_engage_near_pan_limit(void)
{
    setup_with_head();
    prime_distance(100);

    /* Frame taken with the head at +40; target at its right edge: +70. */
    goal_t g = track_goal(950, 40, 60);
    ASSERT(goal_state_write(&g, 60000) == ESP_OK);
    reactive_controller_tick_for_test();

    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ld == 1 && rd == 0); /* rotate CW */
    reactive_telemetry_t t;
    reactive_controller_get_telemetry(&t);
    ASSERT(t.head_mode == REACTIVE_HEAD_TURN);

    ticks(60);
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ld == 1 && rd == 1); /* the turn ended; creeping forward again */
    ASSERT(ls == rs);
    ASSERT(head_pan() <= 5 && head_pan() >= -5);
    ASSERT(servo_stub_out_of_limit_attempts() == 0);
}

/* A stale goal re-centres the head, as it stops the motors. */
static void test_stale_goal_recentres_head(void)
{
    setup_with_head();
    prime_distance(100);

    g_test_time_us = 0;
    goal_state_set_clock_override(test_clock);
    /* +41 deg: inside the 48 deg engage edge, so the head alone holds it. */
    goal_t g = track_goal(850, 20, 0);
    ASSERT(goal_state_write(&g, 1000) == ESP_OK);
    ticks(15);
    ASSERT(head_pan() == 41);

    g_test_time_us = 2000 * 1000LL; /* past the TTL */
    ticks(15);
    goal_state_set_clock_override(NULL);

    ASSERT(head_pan() == 0);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_COAST);
    reactive_telemetry_t t;
    reactive_controller_get_telemetry(&t);
    ASSERT(t.head_mode == REACTIVE_HEAD_CENTRE);
}

/* A non-track goal re-centres the head too. */
static void test_drive_goal_recentres_head(void)
{
    setup_with_head();
    prime_distance(100);

    goal_t g = track_goal(800, 0, 0);
    ASSERT(goal_state_write(&g, 60000) == ESP_OK);
    ticks(10);
    ASSERT(head_pan() == 18);

    goal_t drive = {.kind = GOAL_KIND_DRIVE,
                    .params.drive = {.heading_deg = 0, .distance_cm = 100, .speed_pct = 50}};
    ASSERT(goal_state_write(&drive, 60000) == ESP_OK);
    ticks(10);
    ASSERT(head_pan() == 0);
}

/* No servo write ever falls outside the live limits: a far target, and the
 * limits narrowed mid-track. The stub counts any attempt outside them. */
static void test_head_never_commanded_outside_limits(void)
{
    setup_with_head();
    prime_distance(10); /* reflex on: head aims, body held, bearing stays far */

    goal_t g = track_goal(950, 60, 0); /* +87 deg */
    g.params.track.ymin = 0;
    g.params.track.ymax = 100; /* tilt target past +30 */
    ASSERT(goal_state_write(&g, 60000) == ESP_OK);
    ticks(30);
    ASSERT(head_pan() == 60);

    servo_stub_set_limits(-20, 20, -10, 10);
    ticks(30);
    ASSERT(head_pan() == 20);
    ASSERT(servo_stub_out_of_limit_attempts() == 0);
}

/* Without servos a track goal steers with the wheels exactly as before, and
 * nothing touches the servo driver. Same after `servo off`. */
static void test_track_falls_back_to_wheels_without_servos(void)
{
    setup(); /* servos not initialised */
    prime_distance(100);

    goal_t g = track_goal(800, 0, 60);
    ASSERT(goal_state_write(&g, 60000) == ESP_OK);
    ticks(5);

    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ls > rs); /* wheel-only P controller steers right */
    ASSERT(servo_stub_writes() == 0);
    reactive_telemetry_t t;
    reactive_controller_get_telemetry(&t);
    ASSERT(t.head_mode == REACTIVE_HEAD_UNAVAILABLE);

    setup_with_head();
    servo_stub_set_enabled(false, false); /* `servo off`, before any tick */
    prime_distance(100);
    ASSERT(goal_state_write(&g, 60000) == ESP_OK);
    ticks(5);
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ls > rs);
    ASSERT(servo_stub_writes() == 0);
}

/* A parked head is not rewritten every tick; the refresh re-asserts it about
 * once a second. */
static void test_idle_head_writes_are_suppressed(void)
{
    setup_with_head();
    ticks(3);
    const int after_first = servo_stub_writes();
    ASSERT(after_first == 2); /* pan and tilt, once */

    ticks(20); /* 660 ms */
    ASSERT(servo_stub_writes() == after_first);

    ticks(15); /* past 1000 ms since the first write */
    ASSERT(servo_stub_writes() == after_first + 2);
}

/* A console hold beats an active track goal; the track goal is steered with
 * the wheels meanwhile, and aiming resumes when the lease expires. */
static void test_console_head_hold_is_a_lease(void)
{
    setup_with_head();
    prime_distance(100);

    goal_t g = track_goal(800, 0, 60);
    ASSERT(goal_state_write(&g, 60000) == ESP_OK);
    ASSERT(reactive_controller_head_hold(REACTIVE_HEAD_PAN, -25, REACTIVE_LOOP_PERIOD_MS * 5) ==
           ESP_OK);
    ticks(3);
    ASSERT(head_pan() == -25);
    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ls > rs); /* wheels-only while the head is leased */

    ticks(20); /* lease gone */
    ASSERT(head_pan() == 18);
}

/* An external lease (servo exercise) keeps the executor from writing at all. */
static void test_external_head_lease_writes_nothing(void)
{
    setup_with_head();
    prime_distance(100);
    ASSERT(reactive_controller_head_external(60000) == ESP_OK);
    const int before = servo_stub_writes();
    ticks(60);
    ASSERT(servo_stub_writes() == before);

    ASSERT(reactive_controller_head_release() == ESP_OK);
    ticks(1);
    ASSERT(servo_stub_writes() > before);
}

/* drive(heading) from a frame taken with the head turned steers by the sum. */
static void test_drive_heading_folds_head_pan(void)
{
    setup();
    prime_distance(100);

    goal_t drive = {.kind = GOAL_KIND_DRIVE,
                    .params.drive = {.heading_deg = 0, .distance_cm = 100, .speed_pct = 80},
                    .head_pan_deg = 40};
    ASSERT(goal_state_write(&drive, 60000) == ESP_OK);
    reactive_controller_tick_for_test();

    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    /* "Straight ahead in the picture" was 40 deg right of the body: it turns
     * clockwise first. */
    ASSERT(ld == 1 && rd == 0);
}

/* =========================================================================
 * Front and rear rangefinders (issue #782)
 * ========================================================================= */

static const goal_t k_drive_ahead = {
    .kind = GOAL_KIND_DRIVE,
    .params.drive = {.heading_deg = 0, .distance_cm = 200, .speed_pct = 80},
};

/* The rear reading reaches telemetry, unsmoothed, beside the front one. */
static void test_rear_reading_reaches_telemetry(void)
{
    setup();
    ultrasonic_test_set_distance(ULTRASONIC_REAR, 55);
    prime_distance(120);

    reactive_telemetry_t t = {0};
    reactive_controller_get_telemetry(&t);
    ASSERT(t.distance_cm == 120);
    ASSERT(t.distance_rear_cm == 55);
    ASSERT(!t.rear_failed);
    ASSERT(!t.sensor_failed);
}

/* Only the front sensor drives the reflex: something close behind the robot
 * must not stop it driving forward. */
static void test_rear_obstacle_does_not_trip_the_reflex(void)
{
    setup();
    ASSERT(goal_state_write(&k_drive_ahead, 1500) == ESP_OK);
    ultrasonic_test_set_distance(ULTRASONIC_REAR, 5);
    prime_distance(100);

    reactive_telemetry_t t = {0};
    reactive_controller_get_telemetry(&t);
    ASSERT(!t.reflex_active);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_DRIVE);
}

/* And the front sensor still does, whatever the rear reads. */
static void test_front_obstacle_trips_the_reflex(void)
{
    setup();
    ASSERT(goal_state_write(&k_drive_ahead, 1500) == ESP_OK);
    ultrasonic_test_set_distance(ULTRASONIC_REAR, 300);
    prime_distance(8);

    reactive_telemetry_t t = {0};
    reactive_controller_get_telemetry(&t);
    ASSERT(t.reflex_active);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_BRAKE);
}

/* One reading below the threshold is enough to brake (issue #791): the mean of
 * the last ULTRASONIC_SMOOTH_N readings is still far above it, and waiting for
 * it cost ~500 ms at the I2C read's pace. test_reflex_latency.c pins the
 * resulting worst case over the real read cycle. */
static void test_single_short_reading_trips_the_reflex(void)
{
    setup();
    ASSERT(goal_state_write(&k_drive_ahead, 1500) == ESP_OK);
    prime_distance(100);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_DRIVE);

    ultrasonic_test_set_distance(ULTRASONIC_FRONT, 8);
    reactive_controller_tick_for_test();

    reactive_telemetry_t t = {0};
    reactive_controller_get_telemetry(&t);
    ASSERT(t.distance_cm >= STOP_THRESHOLD_CM); /* the mean has not followed */
    ASSERT(t.reflex_active);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_BRAKE);
}

/* The threshold itself: a reading one below STOP_THRESHOLD_CM trips the reflex
 * and a reading at it does not (#1192). Written against the define, so a
 * deliberate change to the threshold moves the test with it. */
static void test_reflex_trips_below_the_threshold_not_at_it(void)
{
    setup();
    ASSERT(goal_state_write(&k_drive_ahead, 1500) == ESP_OK);
    prime_distance(STOP_THRESHOLD_CM);

    reactive_telemetry_t t = {0};
    reactive_controller_get_telemetry(&t);
    ASSERT(!t.reflex_active);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_DRIVE);

    ultrasonic_test_set_distance(ULTRASONIC_FRONT, STOP_THRESHOLD_CM - 1);
    reactive_controller_tick_for_test();
    reactive_controller_get_telemetry(&t);
    ASSERT(t.reflex_active);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_BRAKE);
}

/* A run of failed front reads is reported, without dragging the rear with it,
 * and clears on the next good reading. */
static void test_front_failure_streak_is_reported_per_sensor(void)
{
    setup();
    prime_distance(100);
    ultrasonic_test_set_distance(ULTRASONIC_FRONT, ULTRASONIC_DIST_ERROR);

    reactive_telemetry_t t = {0};
    for (unsigned i = 0; i + 1 < ULTRASONIC_FAIL_STREAK; i++) {
        reactive_controller_tick_for_test();
    }
    reactive_controller_get_telemetry(&t);
    ASSERT(!t.sensor_failed); /* one short of the streak */

    reactive_controller_tick_for_test();
    reactive_controller_get_telemetry(&t);
    ASSERT(t.sensor_failed);
    ASSERT(!t.rear_failed);
    ASSERT(t.distance_rear_cm == 100);

    ultrasonic_test_set_distance(ULTRASONIC_FRONT, 90);
    reactive_controller_tick_for_test();
    reactive_controller_get_telemetry(&t);
    ASSERT(!t.sensor_failed);
}

/* A failed read is no reading: it neither releases a latched reflex nor holds
 * one (#1185). It used to enter the filter as max range, so after 8, 8, 8 and
 * one failure the latest reading read 400 and the mean 138, the reflex let go,
 * and a fresh drive goal accelerated toward an obstacle still 8 cm away. */
static void test_a_failed_read_does_not_release_the_reflex(void)
{
    setup();
    ASSERT(goal_state_write(&k_drive_ahead, 1500) == ESP_OK);
    prime_distance(8);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_BRAKE);

    ultrasonic_test_set_distance(ULTRASONIC_FRONT, ULTRASONIC_DIST_ERROR);
    reactive_controller_tick_for_test();
    reactive_telemetry_t t = {0};
    reactive_controller_get_telemetry(&t);
    ASSERT(t.reflex_active);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_BRAKE);

    /* Released by the next good reading, with the mean of good readings
     * (120, 8, 8 = 45) agreeing. */
    ultrasonic_test_set_distance(ULTRASONIC_FRONT, 120);
    reactive_controller_tick_for_test();
    reactive_controller_get_telemetry(&t);
    ASSERT(!t.reflex_active);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_DRIVE);
}

/* An object at the threshold reads 14 and 15 cm in turn. The reflex trips on
 * the 14 and must stay latched through the 15s: releasing at the threshold
 * braked and released the wheels every ~0.5 s on the robot (#1312). */
static void test_reflex_does_not_flap_at_the_threshold(void)
{
    setup();
    ASSERT(goal_state_write(&k_drive_ahead, 1500) == ESP_OK);
    prime_distance(100);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_DRIVE);

    reactive_telemetry_t t = {0};
    for (int i = 0; i < 12; i++) {
        ultrasonic_test_set_distance(ULTRASONIC_FRONT,
                                     (i % 2 == 0) ? STOP_THRESHOLD_CM - 1 : STOP_THRESHOLD_CM);
        reactive_controller_tick_for_test();
        reactive_controller_get_telemetry(&t);
        ASSERT(t.reflex_active);
        ASSERT(motor_stub_get_last_call() == MOTOR_CALL_BRAKE);
    }
}

/* A latched reflex releases only once both the latest reading and the mean
 * reach STOP_RELEASE_CM; readings between the threshold and it hold. */
static void test_reflex_releases_only_at_the_release_distance(void)
{
    setup();
    ASSERT(goal_state_write(&k_drive_ahead, 1500) == ESP_OK);
    prime_distance(8);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_BRAKE);

    reactive_telemetry_t t = {0};
    /* A filter full of readings one short of the release distance holds. */
    for (unsigned i = 0; i < ULTRASONIC_SMOOTH_N + 1u; i++) {
        ultrasonic_test_set_distance(ULTRASONIC_FRONT, STOP_RELEASE_CM - 1);
        reactive_controller_tick_for_test();
        reactive_controller_get_telemetry(&t);
        ASSERT(t.reflex_active);
    }
    /* At the release distance: held until the mean follows, then released. */
    ultrasonic_test_set_distance(ULTRASONIC_FRONT, STOP_RELEASE_CM);
    reactive_controller_tick_for_test();
    reactive_controller_get_telemetry(&t);
    ASSERT(t.reflex_active); /* mean (17 + 17 + 18) / 3 = 17 */
    for (unsigned i = 1; i < ULTRASONIC_SMOOTH_N; i++) {
        reactive_controller_tick_for_test();
    }
    reactive_controller_get_telemetry(&t);
    ASSERT(!t.reflex_active);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_DRIVE);
}

/* Before the reflex trips, a reading between the threshold and the release
 * distance is clear: the margin applies only to a latched reflex. */
static void test_release_margin_does_not_widen_the_trip(void)
{
    setup();
    ASSERT(goal_state_write(&k_drive_ahead, 1500) == ESP_OK);
    prime_distance(STOP_THRESHOLD_CM);
    reactive_telemetry_t t = {0};
    reactive_controller_get_telemetry(&t);
    ASSERT(!t.reflex_active);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_DRIVE);
}

/* The rear hold has the same margin: a held reverse stays braked while the
 * rear reads between the threshold and the release distance (#1312). */
static void test_rear_hold_releases_only_at_the_release_distance(void)
{
    setup();
    ultrasonic_test_set_distance(ULTRASONIC_REAR, 8);
    drive_goal(180, 50);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_BRAKE);

    ultrasonic_test_set_distance(ULTRASONIC_REAR, STOP_RELEASE_CM - 1);
    reactive_controller_tick_for_test();
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_BRAKE);

    ultrasonic_test_set_distance(ULTRASONIC_REAR, STOP_RELEASE_CM);
    reactive_controller_tick_for_test();
    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_DRIVE);
    ASSERT(ld == 0 && rd == 0 && ls > 0);
}

/* Before a reverse is held, a rear reading inside the margin does not hold it. */
static void test_rear_margin_does_not_widen_the_hold(void)
{
    setup();
    ultrasonic_test_set_distance(ULTRASONIC_REAR, STOP_THRESHOLD_CM);
    drive_goal(180, 50);
    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_DRIVE);
    ASSERT(ld == 0 && rd == 0 && ls > 0);
}

/* Declaring the front sensor failed does not release the reflex either: the
 * last good reading stands, and the reflex errs toward stopping, as the cliff
 * reflex does with a failed floor read. Reversing and turning still run. */
static void test_a_failed_sensor_keeps_a_latched_reflex(void)
{
    setup();
    ASSERT(goal_state_write(&k_drive_ahead, 1500) == ESP_OK);
    prime_distance(8);
    ultrasonic_test_set_distance(ULTRASONIC_FRONT, ULTRASONIC_DIST_ERROR);
    for (unsigned i = 0; i < ULTRASONIC_FAIL_STREAK + 2u; i++) {
        reactive_controller_tick_for_test();
    }
    reactive_telemetry_t t = {0};
    reactive_controller_get_telemetry(&t);
    ASSERT(t.sensor_failed);
    ASSERT(t.reflex_active);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_BRAKE);
}

/* The rear holds a reverse through a failed read the same way, while its
 * telemetry still reports the failed read as no reading (#1185). */
static void test_a_failed_rear_read_keeps_a_reverse_held(void)
{
    setup();
    ultrasonic_test_set_distance(ULTRASONIC_REAR, 8);
    drive_goal(180, 50);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_BRAKE);

    ultrasonic_test_set_distance(ULTRASONIC_REAR, ULTRASONIC_DIST_ERROR);
    reactive_controller_tick_for_test();
    reactive_telemetry_t t = {0};
    reactive_controller_get_telemetry(&t);
    ASSERT(t.distance_rear_cm == ULTRASONIC_DIST_ERROR);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_BRAKE);

    ultrasonic_test_set_distance(ULTRASONIC_REAR, 60);
    reactive_controller_tick_for_test();
    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_DRIVE);
    ASSERT(ld == 0 && rd == 0 && ls > 0);
}

/* Until the first good front reading, distance_cm is a placeholder and
 * telemetry says so (#1187): the planner took the boot 400 cm as a real range,
 * adopted it as its reference, and the first real reading then woke it. */
static void test_distance_is_not_valid_before_the_first_reading(void)
{
    setup();
    ultrasonic_test_set_distance(ULTRASONIC_FRONT, ULTRASONIC_DIST_ERROR);
    reactive_controller_tick_for_test();
    reactive_telemetry_t t = {0};
    reactive_controller_get_telemetry(&t);
    ASSERT(!t.distance_valid);
    ASSERT(!t.sensor_failed); /* one failure is not a failed sensor */

    ultrasonic_test_set_distance(ULTRASONIC_FRONT, 120);
    reactive_controller_tick_for_test();
    reactive_controller_get_telemetry(&t);
    ASSERT(t.distance_valid);
    ASSERT(t.distance_cm == 120);

    /* A later failed read does not take it back; sensor_failed covers that. */
    ultrasonic_test_set_distance(ULTRASONIC_FRONT, ULTRASONIC_DIST_ERROR);
    reactive_controller_tick_for_test();
    reactive_controller_get_telemetry(&t);
    ASSERT(t.distance_valid);
}

/* The rear's failures are its own: the front, and the reflex, are unaffected. */
static void test_rear_failure_streak_is_reported_per_sensor(void)
{
    setup();
    ASSERT(goal_state_write(&k_drive_ahead, 1500) == ESP_OK);
    ultrasonic_test_set_distance(ULTRASONIC_REAR, ULTRASONIC_DIST_ERROR);
    prime_distance(100);
    for (unsigned i = 0; i < ULTRASONIC_FAIL_STREAK; i++) {
        reactive_controller_tick_for_test();
    }

    reactive_telemetry_t t = {0};
    reactive_controller_get_telemetry(&t);
    ASSERT(t.rear_failed);
    ASSERT(!t.sensor_failed);
    /* A failed read is no reading, never a stale or clamped one. */
    ASSERT(t.distance_rear_cm == ULTRASONIC_DIST_ERROR);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_DRIVE);
}

/* =========================================================================
 * Main
 * ========================================================================= */

/* =========================================================================
 * Idle gaze (ADR-029 §1): the head looks around when nothing directs it
 * ========================================================================= */

static void setup_with_gaze(void)
{
    setup();
    servo_stub_reset(true);
    reactive_controller_set_face_forward_for_test(false);
    ASSERT(reactive_controller_gaze_enabled()); /* on at boot */
}

static int16_t head_tilt(void)
{
    servo_position_t pos = {0};
    servo_get_position(&pos);
    return pos.tilt_angle;
}

static reactive_telemetry_t telemetry(void)
{
    reactive_telemetry_t t;
    reactive_controller_get_telemetry(&t);
    return t;
}

/* Tick until the head is away from centre, at most @p max ticks. */
static bool tick_until_off_centre(int max)
{
    for (int i = 0; i < max; ++i) {
        reactive_controller_tick_for_test();
        if (head_pan() != 0 || head_tilt() != 0) {
            return true;
        }
    }
    return false;
}

/* With no goal holding the head, the gaze visits the side and floor poses
 * within the limits, and never moves the wheels. */
static void test_gaze_looks_around_when_nothing_directs_the_head(void)
{
    setup_with_gaze();
    prime_distance(100);

    bool left = false, right = false, floor_seen = false;
    for (int i = 0; i < 3000; ++i) { /* 99 s */
        reactive_controller_tick_for_test();
        ASSERT(telemetry().head_mode == REACTIVE_HEAD_GAZE);
        ASSERT(motor_stub_get_last_call() == MOTOR_CALL_COAST);
        left = left || (head_pan() == -SCENE_POSE_SIDE_PAN_DEG && head_tilt() == 0);
        right = right || (head_pan() == SCENE_POSE_SIDE_PAN_DEG && head_tilt() == 0);
        floor_seen = floor_seen || (head_pan() == 0 && head_tilt() == SCENE_POSE_FLOOR_TILT_DEG);
    }
    ASSERT(left && right && floor_seen);
    ASSERT(servo_stub_out_of_limit_attempts() == 0);
}

/* 99 s of ticks, as the test above runs. */
#define GAZE_PATH_TICKS 3000

/** The head's pan and tilt after each of GAZE_PATH_TICKS ticks, with the
 *  gaze's random source seeded after init and before the first tick, which is
 *  where the behaviour twin seeds it (twin_exec.c). */
static void gaze_path(uint32_t seed, int16_t pan[GAZE_PATH_TICKS], int16_t tilt[GAZE_PATH_TICKS])
{
    setup_with_gaze();
    reactive_controller_seed_gaze_for_test(seed);
    for (int i = 0; i < GAZE_PATH_TICKS; ++i) {
        reactive_controller_tick_for_test();
        pan[i] = head_pan();
        tilt[i] = head_tilt();
    }
}

/* reactive_controller_seed_gaze_for_test() decides the gaze's draws: two seeds
 * give two paths and one seed gives the same path twice. Seed 0 is not stored
 * as the xorshift state, which would stay 0 and make every draw 0 (the same
 * away pose after every dwell): its path rests on more than one away pose. */
static void test_gaze_seed_selects_the_draws(void)
{
    static int16_t pan_a[GAZE_PATH_TICKS], tilt_a[GAZE_PATH_TICKS];
    static int16_t pan_b[GAZE_PATH_TICKS], tilt_b[GAZE_PATH_TICKS];

    gaze_path(1, pan_a, tilt_a);
    gaze_path(2, pan_b, tilt_b);
    ASSERT(memcmp(pan_a, pan_b, sizeof(pan_a)) != 0 || memcmp(tilt_a, tilt_b, sizeof(tilt_a)) != 0);

    gaze_path(1, pan_b, tilt_b);
    ASSERT(memcmp(pan_a, pan_b, sizeof(pan_a)) == 0 && memcmp(tilt_a, tilt_b, sizeof(tilt_a)) == 0);

    gaze_path(0, pan_a, tilt_a);
    bool left = false, right = false, floor_seen = false;
    for (int i = 0; i < GAZE_PATH_TICKS; ++i) {
        left = left || (pan_a[i] == -SCENE_POSE_SIDE_PAN_DEG && tilt_a[i] == 0);
        right = right || (pan_a[i] == SCENE_POSE_SIDE_PAN_DEG && tilt_a[i] == 0);
        floor_seen = floor_seen || (pan_a[i] == 0 && tilt_a[i] == SCENE_POSE_FLOOR_TILT_DEG);
    }
    ASSERT((int)left + (int)right + (int)floor_seen >= 2);
}

/* A fresh track goal takes the head on the very next tick. */
static void test_track_goal_preempts_gaze(void)
{
    setup_with_gaze();
    prime_distance(100);
    ASSERT(tick_until_off_centre(1000));

    goal_t g = track_goal(800, 0, 0);
    ASSERT(goal_state_write(&g, 60000) == ESP_OK);
    reactive_controller_tick_for_test();
    ASSERT(telemetry().head_mode == REACTIVE_HEAD_AIM);
    ticks(30);
    ASSERT(head_pan() == 18);
}

/* A console lease takes the head from the gaze too. */
static void test_lease_preempts_gaze(void)
{
    setup_with_gaze();
    prime_distance(100);
    ASSERT(reactive_controller_head_hold(REACTIVE_HEAD_PAN, -25, 60000) == ESP_OK);
    ticks(30);
    ASSERT(telemetry().head_mode == REACTIVE_HEAD_LEASE);
    ASSERT(head_pan() == -25);
}

/* During a voice turn the head faces forward, and holds it for the whole turn. */
static void test_voice_turn_faces_forward(void)
{
    setup_with_gaze();
    prime_distance(100);
    ASSERT(tick_until_off_centre(1000));
    ticks(10); /* well on the way to a side or floor pose */

    reactive_controller_set_face_forward_for_test(true);
    ticks(60);
    ASSERT(head_pan() == 0 && head_tilt() == 0);
    for (int i = 0; i < 600; ++i) {
        reactive_controller_tick_for_test();
        ASSERT(head_pan() == 0 && head_tilt() == 0);
    }
    reactive_controller_set_face_forward_for_test(false);
}

/* `idle gaze off` returns the head to centre, as ADR-025 had it. */
static void test_gaze_off_recentres(void)
{
    setup_with_gaze();
    prime_distance(100);
    ASSERT(tick_until_off_centre(1000));

    reactive_controller_set_gaze(false);
    ticks(60);
    ASSERT(head_pan() == 0 && head_tilt() == 0);
    ASSERT(telemetry().head_mode == REACTIVE_HEAD_CENTRE);
}

/* head_settled is what planner_task reads to decide whether a frame was taken
 * at rest: false while the head moves, true once it has held still for
 * HEAD_SETTLE_MS, false under an external lease. */
static void test_head_settled_follows_the_head(void)
{
    setup_with_gaze();
    prime_distance(100);
    ASSERT(!telemetry().head_settled || head_pan() == 0);

    ASSERT(tick_until_off_centre(1000));
    ASSERT(!telemetry().head_settled); /* moving */

    /* Ride the slew to the dwell pose, then past the settle time. */
    int16_t last_pan = head_pan(), last_tilt = head_tilt();
    int still = 0;
    for (int i = 0; i < 200 && still < 2; ++i) {
        reactive_controller_tick_for_test();
        still = (head_pan() == last_pan && head_tilt() == last_tilt) ? still + 1 : 0;
        last_pan = head_pan();
        last_tilt = head_tilt();
    }
    ASSERT(!telemetry().head_settled);
    ticks((int)(HEAD_SETTLE_MS / REACTIVE_LOOP_PERIOD_MS) + 1);
    ASSERT(telemetry().head_settled);
    ASSERT(scene_pose_from_head(head_pan(), head_tilt()) != SCENE_POSE_NONE);

    ASSERT(reactive_controller_head_external(60000) == ESP_OK);
    reactive_controller_tick_for_test();
    ASSERT(!telemetry().head_settled);
}

/* A centred head with the gaze off settles once and stays settled: the
 * behaviour the pose-keyed gates had before the gaze existed. */
static void test_centred_head_stays_settled(void)
{
    setup_with_head(); /* gaze off */
    ticks((int)(HEAD_SETTLE_MS / REACTIVE_LOOP_PERIOD_MS) + 2);
    for (int i = 0; i < 300; ++i) {
        reactive_controller_tick_for_test();
        ASSERT(telemetry().head_settled);
    }
}

/* =========================================================================
 * Hold (pre-OTA park): the wheels coast and nothing moves them until released
 * ========================================================================= */

static void test_hold_overrides_goal_and_manual_lease(void)
{
    setup();
    prime_distance(100);
    goal_t drive = {
        .kind = GOAL_KIND_DRIVE,
        .params.drive = {.heading_deg = 0, .distance_cm = 200, .speed_pct = 100},
    };
    ASSERT(goal_state_write(&drive, 60000) == ESP_OK);
    ASSERT(reactive_controller_manual(REACTIVE_MANUAL_FORWARD, 200, 60000) == ESP_OK);

    reactive_controller_set_hold(true);
    reactive_controller_tick_for_test();

    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ls == 0 && rs == 0);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_COAST);
    ASSERT(reactive_controller_hold_active());
    reactive_telemetry_t t;
    ASSERT(reactive_controller_get_telemetry(&t) == ESP_OK);
    ASSERT(t.held);
    reactive_controller_set_hold(false);
}

static void test_hold_does_not_expire(void)
{
    /* A download takes tens of seconds; a lease-style TTL would let the goal
     * resume mid-install. */
    setup();
    prime_distance(100);
    goal_t drive = {
        .kind = GOAL_KIND_DRIVE,
        .params.drive = {.heading_deg = 0, .distance_cm = 200, .speed_pct = 100},
    };
    ASSERT(goal_state_write(&drive, 600000) == ESP_OK);
    reactive_controller_set_hold(true);
    for (int i = 0; i < 3000; i++) { /* ~100 s at 33 ms */
        reactive_controller_tick_for_test();
    }
    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ls == 0 && rs == 0);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_COAST);
    reactive_controller_set_hold(false);
}

static void test_release_resumes_the_goal(void)
{
    setup();
    prime_distance(100);
    goal_t drive = {
        .kind = GOAL_KIND_DRIVE,
        .params.drive = {.heading_deg = 0, .distance_cm = 200, .speed_pct = 100},
    };
    ASSERT(goal_state_write(&drive, 60000) == ESP_OK);
    reactive_controller_set_hold(true);
    reactive_controller_tick_for_test();
    reactive_controller_set_hold(false);
    reactive_controller_tick_for_test();

    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ls > 0 && rs > 0);
    ASSERT(!reactive_controller_hold_active());
}

static void test_init_clears_a_hold(void)
{
    setup();
    reactive_controller_set_hold(true);
    setup(); /* stop + init */
    ASSERT(!reactive_controller_hold_active());
}

/* =========================================================================
 * Cliff reflex — front and rear floor sensors (cliff_core.h)
 * ========================================================================= */

static const goal_t CLIFF_DRIVE = {
    .kind = GOAL_KIND_DRIVE,
    .params.drive = {.heading_deg = 0, .distance_cm = 200, .speed_pct = 80},
};

/** Fit both floor sensors on floor and let the reflex confirm it. */
static void cliff_on_floor(void)
{
    cliff_sensor_test_set(true, true, true, true);
    for (unsigned i = 0; i < CLIFF_CLEAR_SAMPLES; i++) {
        reactive_controller_tick_for_test();
    }
}

static void tick_n(unsigned n)
{
    for (unsigned i = 0; i < n; i++) {
        reactive_controller_tick_for_test();
    }
}

static unsigned ms_ticks(uint32_t ms)
{
    return (unsigned)((ms + REACTIVE_LOOP_PERIOD_MS - 1) / REACTIVE_LOOP_PERIOD_MS);
}

static void test_cliff_absent_filters_nothing(void)
{
    setup();
    prime_distance(100);
    ASSERT(goal_state_write(&CLIFF_DRIVE, 60000) == ESP_OK);
    reactive_controller_tick_for_test();
    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ls > 0 && rs > 0 && ld == 1 && rd == 1);
    reactive_telemetry_t t;
    ASSERT(reactive_controller_get_telemetry(&t) == ESP_OK);
    ASSERT(!t.cliff_armed && !t.cliff_front && !t.cliff_rear && !t.cliff_active);
}

/* Arming starts from "no floor": a drive goal is braked until the floor is
 * confirmed, then runs. */
static void test_cliff_holds_until_floor_confirmed(void)
{
    setup();
    prime_distance(100);
    ASSERT(goal_state_write(&CLIFF_DRIVE, 60000) == ESP_OK);
    cliff_sensor_test_set(true, true, true, true);
    reactive_controller_tick_for_test();
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_BRAKE);
    tick_n(CLIFF_CLEAR_SAMPLES);
    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ls > 0 && rs > 0 && ld == 1 && rd == 1);
    reactive_telemetry_t t;
    ASSERT(reactive_controller_get_telemetry(&t) == ESP_OK);
    ASSERT(t.cliff_armed && !t.cliff_front && !t.cliff_rear);
    ASSERT(t.cliff_trips == 0); /* arming is not an edge */
}

/* A front edge under a drive goal: brake, reverse at CLIFF_BACKOFF_SPEED, then
 * brake every tick the goal still asks to go forward. */
static void test_cliff_front_edge_brakes_reverses_then_refuses(void)
{
    setup();
    prime_distance(100);
    ASSERT(goal_state_write(&CLIFF_DRIVE, 60000) == ESP_OK);
    cliff_on_floor();

    cliff_sensor_test_set(true, true, false, true);
    tick_n(CLIFF_TRIP_SAMPLES);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_BRAKE);
    reactive_telemetry_t t;
    ASSERT(reactive_controller_get_telemetry(&t) == ESP_OK);
    ASSERT(t.cliff_front && !t.cliff_rear && t.cliff_active);
    ASSERT(t.cliff_trips == 1);

    tick_n(ms_ticks(CLIFF_BRAKE_MS));
    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ld == 0 && rd == 0);
    ASSERT(ls == CLIFF_BACKOFF_SPEED && rs == CLIFF_BACKOFF_SPEED);

    tick_n(ms_ticks(CLIFF_BACKOFF_MS) + 1);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_BRAKE);
    ASSERT(reactive_controller_get_telemetry(&t) == ESP_OK);
    ASSERT(t.cliff_active); /* refusing the forward goal */
    ASSERT(t.cliff_trips == 1);
}

/* At a front edge, backing away is allowed and forward or rotating is not. */
static void test_cliff_front_edge_allows_only_backward(void)
{
    setup();
    prime_distance(100);
    cliff_on_floor();
    cliff_sensor_test_set(true, true, false, true);
    tick_n(CLIFF_TRIP_SAMPLES + ms_ticks(CLIFF_BRAKE_MS + CLIFF_BACKOFF_MS) + 2);

    ASSERT(reactive_controller_manual(REACTIVE_MANUAL_FORWARD, 200, 60000) == ESP_OK);
    reactive_controller_tick_for_test();
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_BRAKE);

    ASSERT(reactive_controller_manual(REACTIVE_MANUAL_ROTATE_CW, 200, 60000) == ESP_OK);
    reactive_controller_tick_for_test();
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_BRAKE);

    ASSERT(reactive_controller_manual(REACTIVE_MANUAL_BACKWARD, 200, 60000) == ESP_OK);
    reactive_controller_tick_for_test();
    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ls == 200 && rs == 200 && ld == 0 && rd == 0);
}

/* A rear edge refuses backward and rotation, allows forward. */
static void test_cliff_rear_edge_refuses_backward(void)
{
    setup();
    prime_distance(100);
    cliff_on_floor();
    cliff_sensor_test_set(true, true, true, false);
    tick_n(CLIFF_TRIP_SAMPLES + ms_ticks(CLIFF_BRAKE_MS + CLIFF_BACKOFF_MS) + 2);

    goal_t rotate = {.kind = GOAL_KIND_ROTATE, .params.rotate = {.angle_deg = 90}};
    ASSERT(goal_state_write(&rotate, 60000) == ESP_OK);
    reactive_controller_tick_for_test();
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_BRAKE);

    ASSERT(reactive_controller_manual(REACTIVE_MANUAL_BACKWARD, 200, 60000) == ESP_OK);
    reactive_controller_tick_for_test();
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_BRAKE);

    ASSERT(reactive_controller_manual(REACTIVE_MANUAL_FORWARD, 200, 60000) == ESP_OK);
    reactive_controller_tick_for_test();
    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ls == 200 && rs == 200 && ld == 1 && rd == 1);
}

/* A drive goal past +-90 degrees reverses (#1028), so a rear edge refuses it
 * while a front edge does not. */
static void test_cliff_rear_edge_refuses_reversing_drive(void)
{
    setup();
    prime_distance(100);
    cliff_on_floor();
    cliff_sensor_test_set(true, true, true, false);
    tick_n(CLIFF_TRIP_SAMPLES + ms_ticks(CLIFF_BRAKE_MS + CLIFF_BACKOFF_MS) + 2);

    goal_t back = {
        .kind = GOAL_KIND_DRIVE,
        .params.drive = {.heading_deg = 180, .distance_cm = 100, .speed_pct = 80},
    };
    ASSERT(goal_state_write(&back, 60000) == ESP_OK);
    reactive_controller_tick_for_test();
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_BRAKE);
    reactive_telemetry_t t;
    ASSERT(reactive_controller_get_telemetry(&t) == ESP_OK);
    ASSERT(t.cliff_active);
}

/* The cliff reflex ranks above the obstacle reflex: a front edge reverses even
 * while an obstacle ahead holds the wheels. */
static void test_cliff_reverses_through_obstacle_reflex(void)
{
    setup();
    prime_distance(100);
    cliff_on_floor();
    prime_distance(10); /* obstacle reflex latched */
    cliff_sensor_test_set(true, true, false, true);
    tick_n(CLIFF_TRIP_SAMPLES + ms_ticks(CLIFF_BRAKE_MS));
    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ld == 0 && rd == 0 && ls == CLIFF_BACKOFF_SPEED);
}

/* `cliff off` disarms: no floor anywhere and the goal still drives. */
static void test_cliff_off_disarms(void)
{
    setup();
    prime_distance(100);
    ASSERT(goal_state_write(&CLIFF_DRIVE, 60000) == ESP_OK);
    cliff_sensor_test_set(true, true, false, false);
    reactive_controller_set_cliff(false);
    tick_n(5);
    uint8_t ls, rs, ld, rd;
    get_motor_state(&ls, &rs, &ld, &rd);
    ASSERT(ls > 0 && rs > 0 && ld == 1 && rd == 1);
    reactive_telemetry_t t;
    ASSERT(reactive_controller_get_telemetry(&t) == ESP_OK);
    ASSERT(!t.cliff_armed);

    /* Back on: holds again until floor is confirmed. */
    reactive_controller_set_cliff(true);
    reactive_controller_tick_for_test();
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_BRAKE);
}

/* A failed expander read is no floor: the wheels hold (fail closed). */
static void test_cliff_read_failure_holds(void)
{
    setup();
    prime_distance(100);
    ASSERT(goal_state_write(&CLIFF_DRIVE, 60000) == ESP_OK);
    cliff_on_floor();
    cliff_sensor_test_set(true, false, true, true);
    tick_n(CLIFF_TRIP_SAMPLES + ms_ticks(CLIFF_BRAKE_MS) + 1);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_BRAKE);
}

/* =========================================================================
 * The reflex horn (step 6b)
 * ========================================================================= */

/** Clear the way until the reflex has released, then block it again. */
static void trip_again(void)
{
    prime_distance(100);
    prime_distance(10);
}

/* Once per trip, not once per braked tick. */
static void test_horn_when_the_reflex_stops_a_drive(void)
{
    setup();
    prime_distance(100);
    ASSERT(goal_state_write(&CLIFF_DRIVE, 60000) == ESP_OK);
    tick_n(2);
    ASSERT(s_horn_requests == 0);
    prime_distance(10);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_BRAKE);
    ASSERT(s_horn_requests == 1);
}

/* A robot standing still does not honk at whoever walks up. */
static void test_no_horn_when_nothing_asked_for_motion(void)
{
    setup();
    prime_distance(100);
    prime_distance(10);
    ASSERT(motor_stub_get_last_call() == MOTOR_CALL_BRAKE);
    ASSERT(s_horn_requests == 0);
}

/* The front reflex lets a turn in place run, so it stops nothing. */
static void test_no_horn_when_the_motion_is_allowed(void)
{
    setup();
    prime_distance(100);
    const goal_t rotate = {.kind = GOAL_KIND_ROTATE, .params.rotate = {.angle_deg = 90}};
    ASSERT(goal_state_write(&rotate, 60000) == ESP_OK);
    tick_n(1);
    prime_distance(10);
    ASSERT(motor_stub_get_last_call() != MOTOR_CALL_BRAKE);
    ASSERT(s_horn_requests == 0);
}

/* A manual lease is somebody asking, too. */
static void test_horn_when_the_reflex_stops_a_manual_lease(void)
{
    setup();
    prime_distance(100);
    ASSERT(reactive_controller_manual(REACTIVE_MANUAL_FORWARD, 120, 5000) == ESP_OK);
    prime_distance(10);
    ASSERT(s_horn_requests == 1);
}

static void test_horn_keeps_its_cooldown(void)
{
    setup();
    prime_distance(100);
    ASSERT(reactive_controller_manual(REACTIVE_MANUAL_FORWARD, 120, 60000) == ESP_OK);
    prime_distance(10);
    ASSERT(s_horn_requests == 1);
    trip_again();
    ASSERT(s_horn_requests == 1);
    tick_n(ms_ticks(SOUND_REFLEX_COOLDOWN_MS));
    ASSERT(s_horn_requests == 1); /* still latched: no new trip */
    trip_again();
    ASSERT(s_horn_requests == 2);
}

/* A cliff trip backs him off rather than leaving him braked; it honks when it
 * interrupts a drive and stays silent when he was standing still. */
static void test_horn_when_a_cliff_stops_a_drive(void)
{
    setup();
    prime_distance(100);
    ASSERT(goal_state_write(&CLIFF_DRIVE, 60000) == ESP_OK);
    cliff_on_floor();
    ASSERT(s_horn_requests == 0);
    cliff_sensor_test_set(true, true, false, true);
    tick_n(CLIFF_TRIP_SAMPLES + 5);
    ASSERT(s_horn_requests == 1);

    setup();
    prime_distance(100);
    cliff_on_floor();
    cliff_sensor_test_set(true, true, false, true);
    tick_n(CLIFF_TRIP_SAMPLES + 5);
    ASSERT(s_horn_requests == 0);
}

int main(void)
{
    printf("=== reactive_controller host tests ===\n\n");

    test_run("reflex_latch_overrides_drive", test_reflex_latch_overrides_drive);
    test_run("reflex_release", test_reflex_release);
    test_run("reflex_trips_counts_each_latch_once", test_reflex_trips_counts_each_latch_once);
    test_run("track_centered", test_track_centered);
    test_run("track_right_biased", test_track_right_biased);
    test_run("drive_straight", test_drive_straight);
    test_run("drive_turn_right", test_drive_turn_right);
    test_run("drive_turn_lasts_its_heading", test_drive_turn_lasts_its_heading);
    test_run("drive_backward_reverses", test_drive_backward_reverses);
    test_run("drive_back_right_turns_then_reverses", test_drive_back_right_turns_then_reverses);
    test_run("drive_heading_90_stays_forward", test_drive_heading_90_stays_forward);
    test_run("rotate_cw", test_rotate_cw);
    test_run("rotate_ccw", test_rotate_ccw);
    test_run("rotate_stops_after_its_angle", test_rotate_stops_after_its_angle);
    test_run("drive_capped_and_new_goal_restarts", test_drive_capped_and_new_goal_restarts);
    test_run("stale_goal_stops", test_stale_goal_stops);
    test_run("manual_overrides_goal", test_manual_overrides_goal);
    test_run("reflex_overrides_manual", test_reflex_overrides_manual);
    test_run("reflex_lets_a_reverse_goal_back_out", test_reflex_lets_a_reverse_goal_back_out);
    test_run("reflex_lets_a_rotate_goal_turn", test_reflex_lets_a_rotate_goal_turn);
    test_run("reflex_lets_manual_backward_out", test_reflex_lets_manual_backward_out);
    test_run("reflex_still_brakes_forward_arcs", test_reflex_still_brakes_forward_arcs);
    test_run("rear_obstacle_brakes_a_reverse", test_rear_obstacle_brakes_a_reverse);
    test_run("boxed_in_holds_a_turn_in_place", test_boxed_in_holds_a_turn_in_place);
    test_run("reflex_brakes_a_stopped_robot", test_reflex_brakes_a_stopped_robot);
    test_run("manual_lease_expires_back_to_goal", test_manual_lease_expires_back_to_goal);
    test_run("manual_stop_clears_lease", test_manual_stop_clears_lease);
    test_run("head_leads_before_wheels", test_head_leads_before_wheels);
    test_run("wheels_engage_near_pan_limit", test_wheels_engage_near_pan_limit);
    test_run("stale_goal_recentres_head", test_stale_goal_recentres_head);
    test_run("drive_goal_recentres_head", test_drive_goal_recentres_head);
    test_run("head_never_commanded_outside_limits", test_head_never_commanded_outside_limits);
    test_run("track_falls_back_to_wheels_without_servos",
             test_track_falls_back_to_wheels_without_servos);
    test_run("idle_head_writes_are_suppressed", test_idle_head_writes_are_suppressed);
    test_run("console_head_hold_is_a_lease", test_console_head_hold_is_a_lease);
    test_run("external_head_lease_writes_nothing", test_external_head_lease_writes_nothing);
    test_run("drive_heading_folds_head_pan", test_drive_heading_folds_head_pan);
    test_run("gaze_looks_around_when_nothing_directs_the_head",
             test_gaze_looks_around_when_nothing_directs_the_head);
    test_run("gaze_seed_selects_the_draws", test_gaze_seed_selects_the_draws);
    test_run("track_goal_preempts_gaze", test_track_goal_preempts_gaze);
    test_run("lease_preempts_gaze", test_lease_preempts_gaze);
    test_run("voice_turn_faces_forward", test_voice_turn_faces_forward);
    test_run("gaze_off_recentres", test_gaze_off_recentres);
    test_run("head_settled_follows_the_head", test_head_settled_follows_the_head);
    test_run("centred_head_stays_settled", test_centred_head_stays_settled);
    test_run("rear_reading_reaches_telemetry", test_rear_reading_reaches_telemetry);
    test_run("rear_obstacle_does_not_trip_the_reflex", test_rear_obstacle_does_not_trip_the_reflex);
    test_run("front_obstacle_trips_the_reflex", test_front_obstacle_trips_the_reflex);
    test_run("single_short_reading_trips_the_reflex", test_single_short_reading_trips_the_reflex);
    test_run("reflex_trips_below_the_threshold_not_at_it",
             test_reflex_trips_below_the_threshold_not_at_it);
    test_run("front_failure_streak_is_reported_per_sensor",
             test_front_failure_streak_is_reported_per_sensor);
    test_run("a_failed_read_does_not_release_the_reflex",
             test_a_failed_read_does_not_release_the_reflex);
    test_run("a_failed_sensor_keeps_a_latched_reflex", test_a_failed_sensor_keeps_a_latched_reflex);
    test_run("reflex_does_not_flap_at_the_threshold", test_reflex_does_not_flap_at_the_threshold);
    test_run("reflex_releases_only_at_the_release_distance",
             test_reflex_releases_only_at_the_release_distance);
    test_run("release_margin_does_not_widen_the_trip", test_release_margin_does_not_widen_the_trip);
    test_run("rear_hold_releases_only_at_the_release_distance",
             test_rear_hold_releases_only_at_the_release_distance);
    test_run("rear_margin_does_not_widen_the_hold", test_rear_margin_does_not_widen_the_hold);
    test_run("a_failed_rear_read_keeps_a_reverse_held",
             test_a_failed_rear_read_keeps_a_reverse_held);
    test_run("distance_is_not_valid_before_the_first_reading",
             test_distance_is_not_valid_before_the_first_reading);
    test_run("rear_failure_streak_is_reported_per_sensor",
             test_rear_failure_streak_is_reported_per_sensor);

    test_run("hold_overrides_goal_and_manual_lease", test_hold_overrides_goal_and_manual_lease);
    test_run("hold_does_not_expire", test_hold_does_not_expire);
    test_run("release_resumes_the_goal", test_release_resumes_the_goal);
    test_run("init_clears_a_hold", test_init_clears_a_hold);

    test_run("cliff_absent_filters_nothing", test_cliff_absent_filters_nothing);
    test_run("cliff_holds_until_floor_confirmed", test_cliff_holds_until_floor_confirmed);
    test_run("cliff_front_edge_brakes_reverses_then_refuses",
             test_cliff_front_edge_brakes_reverses_then_refuses);
    test_run("cliff_front_edge_allows_only_backward", test_cliff_front_edge_allows_only_backward);
    test_run("cliff_rear_edge_refuses_backward", test_cliff_rear_edge_refuses_backward);
    test_run("cliff_rear_edge_refuses_reversing_drive",
             test_cliff_rear_edge_refuses_reversing_drive);
    test_run("cliff_reverses_through_obstacle_reflex", test_cliff_reverses_through_obstacle_reflex);
    test_run("cliff_off_disarms", test_cliff_off_disarms);
    test_run("cliff_read_failure_holds", test_cliff_read_failure_holds);

    test_run("horn_when_the_reflex_stops_a_drive", test_horn_when_the_reflex_stops_a_drive);
    test_run("no_horn_when_nothing_asked_for_motion", test_no_horn_when_nothing_asked_for_motion);
    test_run("no_horn_when_the_motion_is_allowed", test_no_horn_when_the_motion_is_allowed);
    test_run("horn_when_the_reflex_stops_a_manual_lease",
             test_horn_when_the_reflex_stops_a_manual_lease);
    test_run("horn_keeps_its_cooldown", test_horn_keeps_its_cooldown);
    test_run("horn_when_a_cliff_stops_a_drive", test_horn_when_a_cliff_stops_a_drive);

    printf("\n=== Results ===\n");
    printf("Passed: %d / %d\n", test_pass, test_count);
    return (test_pass == test_count) ? 0 : 1;
}
