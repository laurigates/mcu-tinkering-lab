/**
 * @file live_tools_core.c
 * @brief Live body tools: direction parsing and look goals. See live_tools_core.h.
 */

#include "live_tools_core.h"

#include <stddef.h>
#include <string.h>
#include <strings.h>

#include "head_aim.h"

static const char *const k_names[] = {"?", "ahead", "left", "right", "up", "down"};

live_look_dir_t live_look_parse(const char *direction)
{
    if (direction == NULL) {
        return LIVE_LOOK_INVALID;
    }
    for (size_t i = 1; i < sizeof(k_names) / sizeof(k_names[0]); i++) {
        if (strcasecmp(direction, k_names[i]) == 0) {
            return (live_look_dir_t)i;
        }
    }
    return LIVE_LOOK_INVALID;
}

const char *live_look_name(live_look_dir_t dir)
{
    if ((size_t)dir < sizeof(k_names) / sizeof(k_names[0])) {
        return k_names[dir];
    }
    return "?";
}

static int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

bool live_look_goal(live_look_dir_t dir, int16_t pan_deg, int16_t tilt_deg, int16_t pan_min_deg,
                    int16_t pan_max_deg, goal_t *g)
{
    if (g == NULL) {
        return false;
    }
    int32_t pan = pan_deg;
    int32_t tilt = tilt_deg;
    switch (dir) {
        case LIVE_LOOK_AHEAD:
            pan = 0;
            tilt = 0;
            break;
        case LIVE_LOOK_LEFT:
            pan -= LIVE_LOOK_STEP_PAN_DEG;
            break;
        case LIVE_LOOK_RIGHT:
            pan += LIVE_LOOK_STEP_PAN_DEG;
            break;
        case LIVE_LOOK_UP:
            tilt += LIVE_LOOK_STEP_TILT_DEG;
            break;
        case LIVE_LOOK_DOWN:
            tilt -= LIVE_LOOK_STEP_TILT_DEG;
            break;
        default:
            return false;
    }
    /* One degree inside the engage edge, where head_aim starts the wheels. */
    const int32_t reach_right = (int32_t)pan_max_deg * HEAD_PAN_ENGAGE_PCT / 100 - 1;
    const int32_t reach_left = (int32_t)pan_min_deg * HEAD_PAN_ENGAGE_PCT / 100 + 1;
    pan = reach_left <= reach_right ? clamp_i32(pan, reach_left, reach_right) : pan_deg;

    /* Frame units for the target, from the pose the goal is stated in. y grows
     * down the image while +tilt is up. */
    const int32_t lo = (int32_t)LIVE_LOOK_HALF_BOX;
    const int32_t hi = 1000 - (int32_t)LIVE_LOOK_HALF_BOX;
    const int32_t x = clamp_i32(500 + ((pan - pan_deg) * 1000) / HEAD_CAMERA_HFOV_DEG, lo, hi);
    const int32_t y = clamp_i32(500 - ((tilt - tilt_deg) * 1000) / HEAD_CAMERA_VFOV_DEG, lo, hi);

    memset(g, 0, sizeof(*g));
    g->kind = GOAL_KIND_TRACK;
    g->params.track.xmin = (uint16_t)(x - lo);
    g->params.track.xmax = (uint16_t)(x + lo);
    g->params.track.ymin = (uint16_t)(y - lo);
    g->params.track.ymax = (uint16_t)(y + lo);
    g->params.track.max_speed_pct = 0;
    g->head_pan_deg = pan_deg;
    g->head_tilt_deg = tilt_deg;
    return true;
}
