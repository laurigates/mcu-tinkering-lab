/**
 * @file test_attention_core.c
 * @brief Host tests for the attention state (ADR-043 step 1).
 *
 * Pins what a bench cannot stage on demand: the exact edges of the follow-up
 * and quiet windows, a session that closes across the uint32 millisecond wrap
 * at day 49, and that the wrap does not bring back a follow-up that ended
 * weeks ago.
 */

#include <stdio.h>
#include <string.h>

#include "attention_core.h"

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
        attention_init();        \
        name();                  \
    }                            \
    static void name(void)

#define FOLLOW ATTENTION_FOLLOW_UP_MS
#define QUIET ATTENTION_QUIET_AFTER_MS

TEST(test_boots_ambient_and_lets_the_planner_speak)
{
    ASSERT(attention_state(0) == ATTENTION_AMBIENT);
    ASSERT(attention_planner_may_speak(0));
    ASSERT(attention_planner_may_speak(123456u));
}

TEST(test_planner_dormancy_reads_as_dormant)
{
    attention_note_planner_dormant(true);
    ASSERT(attention_state(1000) == ATTENTION_DORMANT);
    /* Dormant makes no request, so it does not gate speech itself. */
    ASSERT(attention_planner_may_speak(1000));
    attention_note_planner_dormant(false);
    ASSERT(attention_state(2000) == ATTENTION_AMBIENT);
}

TEST(test_an_open_session_is_engaged_and_withholds_speech)
{
    attention_session_opened(5000);
    ASSERT(attention_state(5000) == ATTENTION_ENGAGED);
    ASSERT(!attention_planner_may_speak(5000));
    ASSERT(!attention_planner_may_speak(5000 + 10u * FOLLOW));
    /* A session outranks dormancy: someone is talking. */
    attention_note_planner_dormant(true);
    ASSERT(attention_state(6000) == ATTENTION_ENGAGED);
}

TEST(test_closing_starts_follow_up_with_a_quiet_gap)
{
    attention_session_opened(1000);
    attention_session_closed(2000);
    ASSERT(attention_state(2000) == ATTENTION_FOLLOW_UP);
    ASSERT(!attention_planner_may_speak(2000));
    ASSERT(!attention_planner_may_speak(2000 + QUIET - 1u));
    ASSERT(attention_planner_may_speak(2000 + QUIET));
    ASSERT(attention_state(2000 + FOLLOW - 1u) == ATTENTION_FOLLOW_UP);
    /* Half-open: exactly FOLLOW after the close is ambient again. */
    ASSERT(attention_state(2000 + FOLLOW) == ATTENTION_AMBIENT);
}

TEST(test_follow_up_outranks_dormancy)
{
    attention_session_opened(1000);
    attention_session_closed(2000);
    attention_note_planner_dormant(true);
    ASSERT(attention_state(3000) == ATTENTION_FOLLOW_UP);
    ASSERT(attention_state(2000 + FOLLOW) == ATTENTION_DORMANT);
}

TEST(test_a_new_session_during_follow_up_is_engaged)
{
    attention_session_opened(1000);
    attention_session_closed(2000);
    attention_session_opened(4000);
    ASSERT(attention_state(4000) == ATTENTION_ENGAGED);
    attention_session_closed(9000);
    /* The follow-up runs from the latest close. */
    ASSERT(attention_state(2000 + FOLLOW) == ATTENTION_FOLLOW_UP);
    ASSERT(attention_state(9000 + FOLLOW) == ATTENTION_AMBIENT);
}

TEST(test_a_close_without_an_open_is_ignored)
{
    attention_session_closed(2000);
    ASSERT(attention_state(2000) == ATTENTION_AMBIENT);
    ASSERT(attention_planner_may_speak(2000));
}

TEST(test_a_close_across_the_day_49_wrap_keeps_its_windows)
{
    const uint32_t closed = 0xFFFFFFFFu - 999u; /* 1 s before the wrap */
    attention_session_opened(closed - 5000u);
    attention_session_closed(closed);
    /* 2 s after the close, on the far side of the wrap. */
    ASSERT(attention_state(1000u) == ATTENTION_FOLLOW_UP);
    ASSERT(!attention_planner_may_speak(1000u));
    ASSERT(attention_planner_may_speak(QUIET - 1000u));
    ASSERT(attention_state(FOLLOW - 1000u) == ATTENTION_AMBIENT);
}

TEST(test_a_finished_follow_up_does_not_return_after_the_wrap)
{
    attention_session_opened(1000);
    attention_session_closed(2000);
    /* Read once after the follow-up ended, as the planner does every cycle. */
    ASSERT(attention_state(2000 + FOLLOW + 15000u) == ATTENTION_AMBIENT);
    /* 2^32 ms later the uint32 difference is small again; still ambient. */
    ASSERT(attention_state(2000u + 30000u) == ATTENTION_AMBIENT);
    ASSERT(attention_planner_may_speak(2000u + 1000u));
}

TEST(test_answered_turns_and_sessions_are_counted)
{
    attention_session_opened(1000);
    attention_session_answered(1500);
    attention_session_answered(2500);
    attention_session_closed(3000);
    attention_session_opened(9000);
    attention_session_closed(9500);
    uint32_t sessions = 0;
    uint32_t answered = 0;
    attention_stats(&sessions, &answered);
    ASSERT(sessions == 2u);
    ASSERT(answered == 2u);
    attention_stats(NULL, NULL); /* NULL outputs are allowed */
}

TEST(test_one_planner_line_spends_the_follow_up)
{
    attention_session_opened(1000);
    ASSERT(attention_session_opened_ms() == 1000u);
    attention_session_closed(2000);
    ASSERT(attention_follow_up_open(2000 + QUIET));
    attention_note_planner_spoke(2000 + QUIET);
    ASSERT(!attention_follow_up_open(2000 + QUIET + 1u));
    ASSERT(attention_state(2000 + QUIET + 1u) == ATTENTION_FOLLOW_UP);
    /* A new session gives the next follow-up back. */
    attention_session_opened(9000);
    ASSERT(!attention_follow_up_open(9000)); /* engaged, not follow-up */
    attention_session_closed(10000);
    ASSERT(attention_follow_up_open(10000));
    ASSERT(!attention_follow_up_open(10000 + FOLLOW));
}

TEST(test_state_names)
{
    ASSERT(strcmp(attention_state_name(ATTENTION_DORMANT), "dormant") == 0);
    ASSERT(strcmp(attention_state_name(ATTENTION_AMBIENT), "ambient") == 0);
    ASSERT(strcmp(attention_state_name(ATTENTION_ENGAGED), "engaged") == 0);
    ASSERT(strcmp(attention_state_name(ATTENTION_FOLLOW_UP), "follow-up") == 0);
    ASSERT(strcmp(attention_state_name((attention_state_t)99), "?") == 0);
}

TEST(test_a_live_goal_holds_the_planner_off_the_wheels_and_head)
{
    ASSERT(attention_planner_may_steer(0));
    attention_note_live_goal(10000);
    ASSERT(!attention_planner_may_steer(10000));
    ASSERT(!attention_planner_may_steer(10000 + ATTENTION_LIVE_GOAL_HOLD_MS - 1));
    ASSERT(attention_planner_may_steer(10000 + ATTENTION_LIVE_GOAL_HOLD_MS));
    /* A newer Live goal restarts the hold. */
    attention_note_live_goal(40000);
    attention_note_live_goal(50000);
    ASSERT(!attention_planner_may_steer(40000 + ATTENTION_LIVE_GOAL_HOLD_MS));
    ASSERT(attention_planner_may_steer(50000 + ATTENTION_LIVE_GOAL_HOLD_MS));
}

TEST(test_a_live_goal_hold_does_not_return_after_the_wrap)
{
    attention_note_live_goal(0xFFFFF000u);
    ASSERT(!attention_planner_may_steer(0x00000100u)); /* across the wrap, inside */
    ASSERT(attention_planner_may_steer(0xFFFFF000u + ATTENTION_LIVE_GOAL_HOLD_MS));
    /* Weeks later the counter passes the same value: no hold. */
    ASSERT(attention_planner_may_steer(0xFFFFF000u + 10u));
}

TEST(test_init_clears_a_live_goal_hold)
{
    attention_note_live_goal(1000);
    attention_init();
    ASSERT(attention_planner_may_steer(1000));
}

int main(void)
{
    printf("attention_core host tests\n");
    run_test_boots_ambient_and_lets_the_planner_speak();
    run_test_planner_dormancy_reads_as_dormant();
    run_test_an_open_session_is_engaged_and_withholds_speech();
    run_test_closing_starts_follow_up_with_a_quiet_gap();
    run_test_follow_up_outranks_dormancy();
    run_test_a_new_session_during_follow_up_is_engaged();
    run_test_a_close_without_an_open_is_ignored();
    run_test_a_close_across_the_day_49_wrap_keeps_its_windows();
    run_test_a_finished_follow_up_does_not_return_after_the_wrap();
    run_test_answered_turns_and_sessions_are_counted();
    run_test_one_planner_line_spends_the_follow_up();
    run_test_state_names();
    run_test_a_live_goal_holds_the_planner_off_the_wheels_and_head();
    run_test_a_live_goal_hold_does_not_return_after_the_wrap();
    run_test_init_clears_a_live_goal_hold();
    if (g_failures) {
        printf("%d failure(s)\n", g_failures);
        return 1;
    }
    printf("all passed\n");
    return 0;
}
