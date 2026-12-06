/**
 * @file test_live_tools_core.c
 * @brief Host tests for the Live body tools' look goals (ADR-043 step 3).
 *
 * A look goal must never ask the wheels for speed, must aim where the word
 * says relative to the head's current pose, and "ahead" must bring a turned
 * head back toward the body axis without leaving the frame.
 */

#include <stdio.h>
#include <string.h>

#include "head_aim.h"
#include "live_tools_core.h"

static int g_failures;

#define ASSERT(cond)                                                 \
    do {                                                             \
        if (!(cond)) {                                               \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            fflush(stdout);                                          \
            g_failures++;                                            \
        }                                                            \
    } while (0)

#define TEST(name)               \
    static void name(void);      \
    static void run_##name(void) \
    {                            \
        printf("- %s\n", #name); \
        name();                  \
    }                            \
    static void name(void)

/* Live limits as servo_get_limits() reports them; engage edges at +-72. */
#define PMIN (-90)
#define PMAX 90

static int cx(const goal_t *g)
{
    return (g->params.track.xmin + g->params.track.xmax) / 2;
}

static int cy(const goal_t *g)
{
    return (g->params.track.ymin + g->params.track.ymax) / 2;
}

/* The pan the executor will aim at for this goal (head_aim.h's conversion). */
static int bearing(const goal_t *g)
{
    return g->head_pan_deg + ((cx(g) - 500) * HEAD_CAMERA_HFOV_DEG) / 1000;
}

static int tilt_target(const goal_t *g)
{
    return g->head_tilt_deg + ((500 - cy(g)) * HEAD_CAMERA_VFOV_DEG) / 1000;
}

TEST(test_directions_parse_and_others_do_not)
{
    ASSERT(live_look_parse("ahead") == LIVE_LOOK_AHEAD);
    ASSERT(live_look_parse("Left") == LIVE_LOOK_LEFT);
    ASSERT(live_look_parse("RIGHT") == LIVE_LOOK_RIGHT);
    ASSERT(live_look_parse("up") == LIVE_LOOK_UP);
    ASSERT(live_look_parse("down") == LIVE_LOOK_DOWN);
    ASSERT(live_look_parse("behind") == LIVE_LOOK_INVALID);
    ASSERT(live_look_parse("") == LIVE_LOOK_INVALID);
    ASSERT(live_look_parse(NULL) == LIVE_LOOK_INVALID);
    ASSERT(strcmp(live_look_name(LIVE_LOOK_LEFT), "left") == 0);
    ASSERT(strcmp(live_look_name((live_look_dir_t)42), "?") == 0);
}

TEST(test_a_look_never_asks_the_wheels_for_speed)
{
    const live_look_dir_t dirs[] = {LIVE_LOOK_AHEAD, LIVE_LOOK_LEFT, LIVE_LOOK_RIGHT, LIVE_LOOK_UP,
                                    LIVE_LOOK_DOWN};
    for (size_t i = 0; i < sizeof(dirs) / sizeof(dirs[0]); i++) {
        goal_t g;
        memset(&g, 0xA5, sizeof(g));
        ASSERT(live_look_goal(dirs[i], 10, -5, PMIN, PMAX, &g));
        ASSERT(g.kind == GOAL_KIND_TRACK);
        ASSERT(g.params.track.max_speed_pct == 0);
        ASSERT(g.params.track.xmin < g.params.track.xmax);
        ASSERT(g.params.track.ymin < g.params.track.ymax);
        ASSERT(g.params.track.xmax <= 1000 && g.params.track.ymax <= 1000);
        ASSERT(g.head_pan_deg == 10 && g.head_tilt_deg == -5);
    }
}

TEST(test_sideways_and_vertical_looks_move_from_the_current_pose)
{
    goal_t g;
    ASSERT(live_look_goal(LIVE_LOOK_LEFT, 0, 0, PMIN, PMAX, &g));
    ASSERT(bearing(&g) == -21);
    ASSERT(cy(&g) == 500);
    ASSERT(live_look_goal(LIVE_LOOK_RIGHT, 20, 0, PMIN, PMAX, &g));
    ASSERT(bearing(&g) == 41);
    ASSERT(live_look_goal(LIVE_LOOK_UP, 0, 0, PMIN, PMAX, &g));
    ASSERT(tilt_target(&g) > 10);
    ASSERT(cx(&g) == 500);
    ASSERT(live_look_goal(LIVE_LOOK_DOWN, 0, 10, PMIN, PMAX, &g));
    ASSERT(tilt_target(&g) < 0);
}

TEST(test_ahead_aims_back_at_the_body_axis)
{
    goal_t g;
    ASSERT(live_look_goal(LIVE_LOOK_AHEAD, 0, 0, PMIN, PMAX, &g));
    ASSERT(cx(&g) == 500 && cy(&g) == 500);
    ASSERT(live_look_goal(LIVE_LOOK_AHEAD, 15, -9, PMIN, PMAX, &g));
    ASSERT(bearing(&g) == 0);
    ASSERT(tilt_target(&g) == 0);
}

TEST(test_ahead_from_far_round_stays_in_the_frame_and_turns_back)
{
    goal_t g;
    ASSERT(live_look_goal(LIVE_LOOK_AHEAD, 60, 0, PMIN, PMAX, &g));
    ASSERT(g.params.track.xmin == 0);
    ASSERT(bearing(&g) < 60 && bearing(&g) >= 30);
    ASSERT(live_look_goal(LIVE_LOOK_AHEAD, -60, 0, PMIN, PMAX, &g));
    ASSERT(g.params.track.xmax == 1000);
    ASSERT(bearing(&g) > -60 && bearing(&g) <= -30);
}

TEST(test_a_look_stops_before_the_wheels_would_follow)
{
    /* head_aim turns the body once the bearing passes HEAD_PAN_ENGAGE_PCT of
     * the limit; a look must stay inside that. */
    const int edge = PMAX * HEAD_PAN_ENGAGE_PCT / 100;
    goal_t g;
    ASSERT(live_look_goal(LIVE_LOOK_RIGHT, 65, 0, PMIN, PMAX, &g));
    ASSERT(bearing(&g) < edge && bearing(&g) > 65);
    ASSERT(live_look_goal(LIVE_LOOK_LEFT, -65, 0, PMIN, PMAX, &g));
    ASSERT(bearing(&g) > -edge && bearing(&g) < -65);
    /* Already at the edge: the look holds there. */
    ASSERT(live_look_goal(LIVE_LOOK_RIGHT, edge - 1, 0, PMIN, PMAX, &g));
    ASSERT(bearing(&g) == edge - 1);
    /* Asymmetric limits are honoured per side. */
    ASSERT(live_look_goal(LIVE_LOOK_LEFT, 0, 0, -20, 90, &g));
    ASSERT(bearing(&g) > -16);
}

TEST(test_an_invalid_direction_leaves_the_goal_alone)
{
    goal_t g;
    memset(&g, 0, sizeof(g));
    g.kind = GOAL_KIND_DRIVE;
    ASSERT(!live_look_goal(LIVE_LOOK_INVALID, 0, 0, PMIN, PMAX, &g));
    ASSERT(g.kind == GOAL_KIND_DRIVE);
    ASSERT(!live_look_goal(LIVE_LOOK_LEFT, 0, 0, PMIN, PMAX, NULL));
}

int main(void)
{
    printf("live_tools_core host tests\n");
    run_test_directions_parse_and_others_do_not();
    run_test_a_look_never_asks_the_wheels_for_speed();
    run_test_sideways_and_vertical_looks_move_from_the_current_pose();
    run_test_ahead_aims_back_at_the_body_axis();
    run_test_ahead_from_far_round_stays_in_the_frame_and_turns_back();
    run_test_a_look_stops_before_the_wheels_would_follow();
    run_test_an_invalid_direction_leaves_the_goal_alone();
    if (g_failures) {
        printf("%d failure(s)\n", g_failures);
        return 1;
    }
    printf("all passed\n");
    return 0;
}
