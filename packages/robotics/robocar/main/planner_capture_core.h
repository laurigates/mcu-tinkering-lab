/**
 * @file planner_capture_core.h
 * @brief What the planner samples about the head when a frame is captured.
 *
 * The reactive executor aims the head between plans (issue #511), so by the
 * time a goal comes back, seconds after the frame was taken, the head has
 * usually moved. The planner therefore samples the head right after
 * camera_capture() returns and uses that sample twice:
 *
 *   - planner_capture_pose(): the dwell pose the frame was taken at, which both
 *     scene gates keep one reference per (ADR-029 §2). A head the executor does
 *     not report settled was moving while the frame exposed, so the frame gets
 *     no pose.
 *   - planner_capture_stamp_goal(): the head angles a written goal carries, so
 *     its box and heading are read in the frame's coordinates.
 *
 * The servo and executor reads reach this module as function pointers, so
 * planner_task.c passes the real ones, the behaviour twin (ADR-030) passes the
 * same functions over its host executor, and the host test passes fakes.
 */

#ifndef PLANNER_CAPTURE_CORE_H
#define PLANNER_CAPTURE_CORE_H

#include <stdbool.h>
#include <stdint.h>

#include "goal_state.h"
#include "reactive_controller.h"
#include "servo_controller.h"

/** The reads the sample takes; on the robot servo_is_initialized(),
 *  servo_get_position() and reactive_controller_get_telemetry(). */
typedef struct {
    bool (*servos_present)(void);
    esp_err_t (*get_position)(servo_position_t *out);
    esp_err_t (*get_telemetry)(reactive_telemetry_t *out);
} planner_capture_readers_t;

/** The head at capture. */
typedef struct {
    /** Pan and tilt in degrees about centre. Zero with no servos, or when the
     *  position read fails: the head-forward assumption the robot always made. */
    servo_position_t head;
    /** The executor reported the head at rest. True with no servos (nothing
     *  moves the head); false when the telemetry read fails. */
    bool settled;
} planner_capture_head_t;

/**
 * @brief Sample the head. With no servos, neither the position nor the
 *        telemetry is read.
 */
planner_capture_head_t planner_capture_sample(const planner_capture_readers_t *readers);

/**
 * @brief The frame's dwell pose (scene_pose_t): the pose the head is at when it
 *        has settled, SCENE_POSE_NONE otherwise or between poses.
 */
uint8_t planner_capture_pose(const planner_capture_head_t *capture);

/** @brief Set @p goal's head_pan_deg/head_tilt_deg to the head at capture. */
void planner_capture_stamp_goal(const planner_capture_head_t *capture, goal_t *goal);

#endif /* PLANNER_CAPTURE_CORE_H */
