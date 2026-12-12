/**
 * @file planner_capture_core.c
 * @brief The planner's capture-time head sample (see planner_capture_core.h).
 */

#include "planner_capture_core.h"

#include "scene_change.h"

planner_capture_head_t planner_capture_sample(const planner_capture_readers_t *readers)
{
    planner_capture_head_t capture = {.head = {0}, .settled = true};
    if (readers->servos_present()) {
        /* A failed read leaves the zeroed position, as planner_task.c always
         * did. */
        (void)readers->get_position(&capture.head);
        /* The idle gaze moves the head between dwell poses (ADR-029), and the
         * frame began exposing before this sample, so a head that only just
         * arrived may be moving in the picture. */
        reactive_telemetry_t tele = {0};
        capture.settled = (readers->get_telemetry(&tele) == ESP_OK) && tele.head_settled;
    }
    return capture;
}

uint8_t planner_capture_pose(const planner_capture_head_t *capture)
{
    return capture->settled
               ? (uint8_t)scene_pose_from_head(capture->head.pan_angle, capture->head.tilt_angle)
               : (uint8_t)SCENE_POSE_NONE;
}

void planner_capture_stamp_goal(const planner_capture_head_t *capture, goal_t *goal)
{
    goal->head_pan_deg = capture->head.pan_angle;
    goal->head_tilt_deg = capture->head.tilt_angle;
}
