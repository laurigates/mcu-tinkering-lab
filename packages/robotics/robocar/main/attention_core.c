/**
 * @file attention_core.c
 * @brief The robot's attention state (ADR-043). See attention_core.h.
 */

#include "attention_core.h"

#include <stdatomic.h>
#include <stddef.h>

static _Atomic bool s_open;
/** A close whose follow-up has not yet been seen to end. Cleared once a read
 *  finds the window over, so the uint32 clock wrapping at day 49 cannot make
 *  an old close look recent again. */
static _Atomic bool s_follow_pending;
static _Atomic uint32_t s_closed_ms;
static _Atomic bool s_dormant;
static _Atomic uint32_t s_opened_ms;
/** The planner has spoken since the latest session opened. */
static _Atomic bool s_followed_up;
static _Atomic uint32_t s_sessions;
static _Atomic uint32_t s_answered;
/** A Live goal whose hold has not yet been seen to end; cleared like
 *  s_follow_pending so the day-49 wrap cannot revive it. */
static _Atomic bool s_live_goal_pending;
static _Atomic uint32_t s_live_goal_ms;

void attention_init(void)
{
    atomic_store(&s_open, false);
    atomic_store(&s_follow_pending, false);
    atomic_store(&s_closed_ms, 0u);
    atomic_store(&s_dormant, false);
    atomic_store(&s_opened_ms, 0u);
    atomic_store(&s_followed_up, false);
    atomic_store(&s_sessions, 0u);
    atomic_store(&s_answered, 0u);
    atomic_store(&s_live_goal_pending, false);
    atomic_store(&s_live_goal_ms, 0u);
}

void attention_session_opened(uint32_t now_ms)
{
    atomic_store(&s_opened_ms, now_ms);
    atomic_store(&s_followed_up, false);
    atomic_fetch_add(&s_sessions, 1u);
    atomic_store(&s_open, true);
}

void attention_session_answered(uint32_t now_ms)
{
    (void)now_ms;
    atomic_fetch_add(&s_answered, 1u);
}

void attention_session_closed(uint32_t now_ms)
{
    if (!atomic_load(&s_open)) {
        return;
    }
    /* Time first, then the latch, then the session: a reader that sees the
     * session closed also sees the close time it belongs to. */
    atomic_store(&s_closed_ms, now_ms);
    atomic_store(&s_follow_pending, true);
    atomic_store(&s_open, false);
}

void attention_note_planner_dormant(bool dormant)
{
    atomic_store(&s_dormant, dormant);
}

/** Milliseconds since the last close, or UINT32_MAX when none is pending. */
static uint32_t since_close(uint32_t now_ms)
{
    if (!atomic_load(&s_follow_pending)) {
        return UINT32_MAX;
    }
    const uint32_t elapsed = now_ms - atomic_load(&s_closed_ms);
    if (elapsed >= ATTENTION_FOLLOW_UP_MS) {
        atomic_store(&s_follow_pending, false);
        return UINT32_MAX;
    }
    return elapsed;
}

attention_state_t attention_state(uint32_t now_ms)
{
    if (atomic_load(&s_open)) {
        return ATTENTION_ENGAGED;
    }
    if (since_close(now_ms) < ATTENTION_FOLLOW_UP_MS) {
        return ATTENTION_FOLLOW_UP;
    }
    return atomic_load(&s_dormant) ? ATTENTION_DORMANT : ATTENTION_AMBIENT;
}

bool attention_planner_may_speak(uint32_t now_ms)
{
    if (atomic_load(&s_open)) {
        return false;
    }
    return since_close(now_ms) >= ATTENTION_QUIET_AFTER_MS;
}

uint32_t attention_session_opened_ms(void)
{
    return atomic_load(&s_opened_ms);
}

void attention_note_planner_spoke(uint32_t now_ms)
{
    (void)now_ms;
    atomic_store(&s_followed_up, true);
}

bool attention_follow_up_open(uint32_t now_ms)
{
    return attention_state(now_ms) == ATTENTION_FOLLOW_UP && !atomic_load(&s_followed_up);
}

void attention_stats(uint32_t *sessions, uint32_t *answered)
{
    if (sessions != NULL) {
        *sessions = atomic_load(&s_sessions);
    }
    if (answered != NULL) {
        *answered = atomic_load(&s_answered);
    }
}

void attention_note_live_goal(uint32_t now_ms)
{
    atomic_store(&s_live_goal_ms, now_ms);
    atomic_store(&s_live_goal_pending, true);
}

bool attention_planner_may_steer(uint32_t now_ms)
{
    if (!atomic_load(&s_live_goal_pending)) {
        return true;
    }
    if (now_ms - atomic_load(&s_live_goal_ms) >= ATTENTION_LIVE_GOAL_HOLD_MS) {
        atomic_store(&s_live_goal_pending, false);
        return true;
    }
    return false;
}

const char *attention_state_name(attention_state_t state)
{
    switch (state) {
        case ATTENTION_DORMANT:
            return "dormant";
        case ATTENTION_AMBIENT:
            return "ambient";
        case ATTENTION_ENGAGED:
            return "engaged";
        case ATTENTION_FOLLOW_UP:
            return "follow-up";
        default:
            return "?";
    }
}
