/**
 * @file test_planner_capture_core.c
 * @brief Host tests for the planner's capture-time head sample.
 *
 * What the planner reads about the head when a frame is captured decides which
 * dwell pose the scene gates compare the frame against (ADR-029 §2) and the
 * coordinates the goal's box and heading are read in. The readers here are
 * fakes, so each case states exactly what the servos and the executor reported.
 */

#include <stdio.h>
#include <string.h>

#include "goal_state.h"
#include "planner_capture_core.h"
#include "reactive_controller.h"
#include "scene_change.h"
#include "servo_controller.h"

static int g_failures;

#define ASSERT(cond)                                                 \
    do {                                                             \
        if (!(cond)) {                                               \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            g_failures++;                                            \
        }                                                            \
    } while (0)

/* ---- Fake readers ------------------------------------------------------ */

static struct {
    bool present;
    servo_position_t pos;
    esp_err_t pos_ret;
    esp_err_t tele_ret;
    bool settled;
    int pos_calls;
    int tele_calls;
} f;

static void fake_reset(void)
{
    memset(&f, 0, sizeof(f));
    f.pos_ret = ESP_OK;
    f.tele_ret = ESP_OK;
}

static bool fake_present(void)
{
    return f.present;
}

static esp_err_t fake_position(servo_position_t *out)
{
    f.pos_calls++;
    if (f.pos_ret == ESP_OK) {
        *out = f.pos;
    }
    return f.pos_ret;
}

static esp_err_t fake_telemetry(reactive_telemetry_t *out)
{
    f.tele_calls++;
    if (f.tele_ret == ESP_OK) {
        out->head_settled = f.settled;
    }
    return f.tele_ret;
}

static const planner_capture_readers_t k_readers = {
    .servos_present = fake_present,
    .get_position = fake_position,
    .get_telemetry = fake_telemetry,
};

/* ---- Cases ------------------------------------------------------------- */

static void test_no_servos_reads_centred_and_settled_without_asking(void)
{
    fake_reset();
    f.pos = (servo_position_t){.pan_angle = 40, .tilt_angle = -20};
    f.settled = false;
    const planner_capture_head_t h = planner_capture_sample(&k_readers);
    ASSERT(h.head.pan_angle == 0);
    ASSERT(h.head.tilt_angle == 0);
    ASSERT(h.settled);
    /* Nothing is read from a head that is not there. */
    ASSERT(f.pos_calls == 0);
    ASSERT(f.tele_calls == 0);
    ASSERT(planner_capture_pose(&h) == SCENE_POSE_CENTRE);
}

static void test_servos_report_position_and_settled(void)
{
    fake_reset();
    f.present = true;
    f.pos = (servo_position_t){.pan_angle = -40, .tilt_angle = 0};
    f.settled = true;
    const planner_capture_head_t h = planner_capture_sample(&k_readers);
    ASSERT(h.head.pan_angle == -40);
    ASSERT(h.head.tilt_angle == 0);
    ASSERT(h.settled);
    ASSERT(f.pos_calls == 1);
    ASSERT(f.tele_calls == 1);
    ASSERT(planner_capture_pose(&h) == SCENE_POSE_LEFT);
}

static void test_unsettled_head_has_no_pose(void)
{
    fake_reset();
    f.present = true;
    f.pos = (servo_position_t){.pan_angle = 40, .tilt_angle = 0};
    f.settled = false;
    const planner_capture_head_t h = planner_capture_sample(&k_readers);
    ASSERT(h.head.pan_angle == 40);
    ASSERT(!h.settled);
    ASSERT(planner_capture_pose(&h) == SCENE_POSE_NONE);
}

static void test_failed_telemetry_reads_unsettled(void)
{
    fake_reset();
    f.present = true;
    f.pos = (servo_position_t){.pan_angle = 0, .tilt_angle = -20};
    f.settled = true;
    f.tele_ret = ESP_FAIL;
    const planner_capture_head_t h = planner_capture_sample(&k_readers);
    ASSERT(!h.settled);
    ASSERT(planner_capture_pose(&h) == SCENE_POSE_NONE);
}

static void test_failed_position_read_keeps_the_zero_head(void)
{
    /* planner_task.c ignores servo_get_position's result: a failed read leaves
     * the zeroed sample, the head-forward assumption. */
    fake_reset();
    f.present = true;
    f.pos = (servo_position_t){.pan_angle = 40, .tilt_angle = 0};
    f.pos_ret = ESP_ERR_INVALID_STATE;
    f.settled = true;
    const planner_capture_head_t h = planner_capture_sample(&k_readers);
    ASSERT(h.head.pan_angle == 0);
    ASSERT(h.head.tilt_angle == 0);
    ASSERT(h.settled);
    ASSERT(planner_capture_pose(&h) == SCENE_POSE_CENTRE);
}

static void test_settled_between_poses_has_no_pose(void)
{
    fake_reset();
    f.present = true;
    f.pos = (servo_position_t){.pan_angle = 20, .tilt_angle = 0};
    f.settled = true;
    const planner_capture_head_t h = planner_capture_sample(&k_readers);
    ASSERT(h.settled);
    ASSERT(planner_capture_pose(&h) == SCENE_POSE_NONE);
}

static void test_floor_pose_within_tolerance(void)
{
    fake_reset();
    f.present = true;
    f.pos = (servo_position_t){.pan_angle = 1, .tilt_angle = SCENE_POSE_FLOOR_TILT_DEG - 2};
    f.settled = true;
    const planner_capture_head_t h = planner_capture_sample(&k_readers);
    ASSERT(planner_capture_pose(&h) == SCENE_POSE_FLOOR);
}

static void test_goal_carries_the_head_at_capture(void)
{
    fake_reset();
    f.present = true;
    f.pos = (servo_position_t){.pan_angle = 37, .tilt_angle = -12};
    f.settled = false; /* the goal takes the angles whether or not it settled */
    const planner_capture_head_t h = planner_capture_sample(&k_readers);
    goal_t goal;
    memset(&goal, 0, sizeof(goal));
    goal.kind = GOAL_KIND_TRACK;
    planner_capture_stamp_goal(&h, &goal);
    ASSERT(goal.head_pan_deg == 37);
    ASSERT(goal.head_tilt_deg == -12);
    ASSERT(goal.kind == GOAL_KIND_TRACK);
}

int main(void)
{
    printf("planner_capture_core tests\n");
    test_no_servos_reads_centred_and_settled_without_asking();
    test_servos_report_position_and_settled();
    test_unsettled_head_has_no_pose();
    test_failed_telemetry_reads_unsettled();
    test_failed_position_read_keeps_the_zero_head();
    test_settled_between_poses_has_no_pose();
    test_floor_pose_within_tolerance();
    test_goal_carries_the_head_at_capture();

    if (g_failures) {
        printf("%d failure(s)\n", g_failures);
        return 1;
    }
    printf("All planner_capture_core tests passed\n");
    return 0;
}
