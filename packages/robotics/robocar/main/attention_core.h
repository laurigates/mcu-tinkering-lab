/**
 * @file attention_core.h
 * @brief The robot's attention state: dormant, ambient, engaged, follow-up (ADR-043).
 *
 * One owner for what used to emerge from busy flags, budgets and timers in
 * five modules. The voice-turn task reports a session's start, answers and
 * end; the planner reports dormancy; the planner's speech gate reads the
 * state at request time, so a cycle during a conversation offers no `speak`
 * and no `greet_toy` at all rather than paying for a line it then drops.
 *
 *   DORMANT    the planner's ladder reached dormancy and no session runs
 *   AMBIENT    awake, no conversation
 *   ENGAGED    a voice session (Live or the old voice turn) is running
 *   FOLLOW-UP  ATTENTION_FOLLOW_UP_MS after a session closed
 *
 * Planner speech is withheld while ENGAGED and for ATTENTION_QUIET_AFTER_MS
 * after a close; otherwise the usual gates (speech_budget, scene, sound)
 * decide. FOLLOW-UP carries no evidence of its own (ADR-043 §1): until the
 * shared context ring exists the planner has nothing true to say about the
 * conversation.
 *
 * Pure C, no ESP-IDF: compiled unmodified by the host tests and the
 * behaviour twin. Writers and readers run on different tasks; every field is
 * one atomic word, and a reader one tick stale is harmless.
 */
#ifndef ATTENTION_CORE_H
#define ATTENTION_CORE_H

#include <stdbool.h>
#include <stdint.h>

/** How long after a session closes the robot stays in FOLLOW-UP. */
#define ATTENTION_FOLLOW_UP_MS 60000u
/** Planner speech waits this long after a session closes, so a remark does
 *  not land on the tail of the conversation. */
#define ATTENTION_QUIET_AFTER_MS 5000u
/** How long a goal from a Live tool (look, stop) keeps the planner from
 *  writing its own, so the next planner cycle does not undo what the person
 *  just asked for (ADR-043 step 3). Also the TTL such a goal is written with. */
#define ATTENTION_LIVE_GOAL_HOLD_MS 20000u

typedef enum {
    ATTENTION_DORMANT = 0,
    ATTENTION_AMBIENT,
    ATTENTION_ENGAGED,
    ATTENTION_FOLLOW_UP,
} attention_state_t;

/** Back to AMBIENT with no session and zero counts. Called at boot. */
void attention_init(void);

/** A voice session started (voice_turn task). */
void attention_session_opened(uint32_t now_ms);

/** The model answered a turn in the open session (spoke, not `wait`). */
void attention_session_answered(uint32_t now_ms);

/** The session ended, however it ended. Ignored with no session open. */
void attention_session_closed(uint32_t now_ms);

/** The planner's request gate is dormant (true) or awake (false). */
void attention_note_planner_dormant(bool dormant);

/** The state now. A session outranks follow-up, which outranks dormancy. */
attention_state_t attention_state(uint32_t now_ms);

/** False while ENGAGED and within ATTENTION_QUIET_AFTER_MS of a close. */
bool attention_planner_may_speak(uint32_t now_ms);

/** Uptime when the latest session opened (0 before any). */
uint32_t attention_session_opened_ms(void);

/** The planner posted a line. Spends the follow-up: one planner line may
 *  follow a conversation, not one per speech-budget gap (ADR-043 step 2). */
void attention_note_planner_spoke(uint32_t now_ms);

/** FOLLOW-UP and no planner line since the session closed. */
bool attention_follow_up_open(uint32_t now_ms);

/** Sessions opened and turns answered since boot. Either may be NULL. */
void attention_stats(uint32_t *sessions, uint32_t *answered);

/** A Live tool wrote a goal (look or stop): holds the planner's goals off for
 *  ATTENTION_LIVE_GOAL_HOLD_MS. */
void attention_note_live_goal(uint32_t now_ms);

/** False within ATTENTION_LIVE_GOAL_HOLD_MS of a Live goal. Reflexes are not
 *  asked: they outrank both goal sources. */
bool attention_planner_may_steer(uint32_t now_ms);

/** "dormant", "ambient", "engaged", "follow-up", or "?". */
const char *attention_state_name(attention_state_t state);

#endif /* ATTENTION_CORE_H */
