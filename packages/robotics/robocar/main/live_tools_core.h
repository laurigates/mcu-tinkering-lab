/**
 * @file live_tools_core.h
 * @brief What the Live session's body tools turn into (ADR-043 step 3).
 *
 * `look` points the head; `stop` halts; `describe_view` asks the planner's
 * model about one camera frame. This file holds the pure part: parsing the
 * direction the model named and turning it into a look-only goal. A Live goal
 * never moves the wheels (max_speed 0), the same shape a toy greeting uses,
 * so the reactive executor and its reflexes treat it like any planner goal.
 *
 * Host-tested in test/test_live_tools_core.c.
 */

#ifndef LIVE_TOOLS_CORE_H
#define LIVE_TOOLS_CORE_H

#include <stdbool.h>
#include <stdint.h>

#include "goal_state.h"

/** Tool names, as declared in the Live setup (live_proto.c). */
#define LIVE_TOOL_LOOK "look"
#define LIVE_TOOL_STOP "stop"
#define LIVE_TOOL_DESCRIBE "describe_view"
/** The memory tools (ADR-047 §4); what they do is in memory_voice_core.c. */
#define LIVE_TOOL_REMEMBER "remember"
#define LIVE_TOOL_FORGET "forget"

typedef enum {
    LIVE_LOOK_INVALID = 0,
    LIVE_LOOK_AHEAD,
    LIVE_LOOK_LEFT,
    LIVE_LOOK_RIGHT,
    LIVE_LOOK_UP,
    LIVE_LOOK_DOWN,
} live_look_dir_t;

/** How far one sideways or vertical look turns the head, degrees: a third
 *  of the OV3660's 60 x 45 deg field (head_aim.h), so the new view overlaps
 *  the old one. */
#define LIVE_LOOK_STEP_PAN_DEG 21
#define LIVE_LOOK_STEP_TILT_DEG 16
/** Half the side of the look box, frame units; small, so the head aims at a
 *  point. */
#define LIVE_LOOK_HALF_BOX 50u

/** "ahead", "left", "right", "up", "down" (case-insensitive), else INVALID. */
live_look_dir_t live_look_parse(const char *direction);

/**
 * @brief Fill @p g with a look-only TRACK goal for @p dir.
 *
 * Left, right, up and down step from where the head points now (@p pan_deg,
 * @p tilt_deg; +pan right, +tilt up). Ahead aims back at the body axis.
 *
 * Head only, never the wheels: max_speed 0, and the pan target is kept inside
 * the point where the executor would turn the body to follow
 * (HEAD_PAN_ENGAGE_PCT of @p pan_min_deg / @p pan_max_deg, the live limits).
 * A look past that stops at the edge. The box is also kept inside the frame.
 * The head pose is recorded on the goal, as planner_task does, because the
 * executor converts the box with the pose it was stated in.
 *
 * @return false on INVALID or a NULL goal (left untouched).
 */
bool live_look_goal(live_look_dir_t dir, int16_t pan_deg, int16_t tilt_deg, int16_t pan_min_deg,
                    int16_t pan_max_deg, goal_t *g);

/** "ahead", "left", ... or "?". */
const char *live_look_name(live_look_dir_t dir);

#endif /* LIVE_TOOLS_CORE_H */
