/**
 * @file gemini_request.h
 * @brief The generateContent request bodies the robot sends (ADR-030 section 2).
 *
 * The planner's body (JPEG, system prompt, tool declarations), narrate's
 * spoken status line and the pre-OTA announcement. Everything a body depends
 * on is passed in: gemini_backend.c reads the gates, the clock, the
 * rangefinder telemetry and the active persona, and sends the result.
 *
 * Shared-core pattern (.claude/rules/testing.md): the firmware, the behaviour
 * twin and test/test_gemini_request.c compile this file unmodified, so a
 * recorded cassette can be keyed by the exact body the robot would send.
 *
 * State it still reads: the dialogue_style recall ring and its seeded RNG
 * (the variation directive), as the firmware's own call did.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "note_gate.h"
#include "planner_range.h"
#include "quest_prompt.h"
#include "speech_evidence.h"
#include "voice_persona.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Planner system prompt buffer.
 *
 *  Lives on the calling task's stack (the planner's), so it is sized
 *  deliberately rather than generously: ~800 bytes of fixed instruction, the
 *  rangefinder clause (up to PLANNER_RANGE_CLAUSE_MAX), plus the persona's
 *  text_brief (~450) and tag_brief (~420 with the sound-effect tags), plus a
 *  variation directive (up to DIALOGUE_STYLE_MAX), the recalled-lines clause
 *  (768) and the active quest's clause (QUEST_CLAUSE_MAX, ADR-039 §3).
 *  PLANNER_TASK_STACK_SIZE is set with this frame in mind — grow them together.
 */
#define GEMINI_SYSTEM_PROMPT_MAX (3072 + PLANNER_RANGE_CLAUSE_MAX + QUEST_CLAUSE_MAX)

/** The planner body's thinkingConfig.thinkingBudget (Robotics-ER honours 0). */
#define GEMINI_THINKING_BUDGET 0

/** What one planner request says, decided before it is built. */
typedef struct {
    const char *b64_image;          /**< the frame, base64; required             */
    const voice_persona_t *persona; /**< required when may_speak                 */
    const planner_range_t *range;   /**< NULL leaves the rangefinder clause out  */
    note_trigger_t note_offer;      /**< NOTE_TRIGGER_NONE: no `note` tool       */
    const quest_offer_t *quest;     /**< NULL or quest_id 0: no quest clause     */
    bool may_speak;                 /**< budget && (scene || audio novel)        */
    speech_sense_t view;            /**< speech_sense_from_gate(scene gate)      */
    speech_sense_t sound;           /**< speech_sense_from_gate(ambient gate)    */
    uint32_t period_s;              /**< the cadence the prompt states           */
} gemini_plan_request_t;

/** The planner's body, unformatted JSON. NULL on a missing image, a missing
 *  persona with may_speak, or an allocation failure. Caller frees. */
char *gemini_request_plan_json(const gemini_plan_request_t *req);

/** Narrate's body: one spoken status line from @p facts. Caller frees. */
char *gemini_request_narrate_json(const voice_persona_t *persona, const char *facts,
                                  bool is_update);

/** The pre-OTA announcement's body; @p persona may be NULL. Caller frees. */
char *gemini_request_announce_json(const voice_persona_t *persona, const char *facts);

#ifdef __cplusplus
}
#endif
