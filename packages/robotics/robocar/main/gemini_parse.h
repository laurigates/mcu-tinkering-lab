/**
 * @file gemini_parse.h
 * @brief Parse Gemini Robotics-ER 2 function-call responses into goal_t.
 *
 * Extracted from gemini_backend.c so the parser can be unit-tested on the
 * host without dragging in esp_http_client, WiFi, etc. Fail-safe contract:
 * on any error the parser sets ``out_goal->kind = GOAL_KIND_STOP`` before
 * returning ``ESP_FAIL`` so callers never operate on an uninitialised goal.
 */

#ifndef GEMINI_PARSE_H
#define GEMINI_PARSE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "goal_state.h"
#include "note_gate.h"
#include "quest_prompt.h"
#include "toy_greet_core.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Token counts reported by a planner response's usageMetadata.
 *
 * Each field is -1 when the corresponding key was absent or not a number.
 * @c present is true only when @c total was readable, because that is the field
 * plan_budget.c charges against — a usageMetadata block missing it buys nothing
 * over having no block at all.
 */
typedef struct {
    int32_t prompt;
    int32_t output;
    int32_t total;
    bool present;
} gemini_usage_t;

/**
 * @brief Token usage from the most recent gemini_parse_response() call.
 *
 * Cleared at the start of every parse, so a caller reading this immediately
 * after one sees that response's figures or nothing — never the previous
 * response's. Only the planner path writes it; gemini_parse_text() (narrate,
 * voice turn) leaves it alone, which is what makes a single static slot safe
 * across those tasks.
 */
void gemini_parse_last_usage(gemini_usage_t *out);

/**
 * @brief Token usage of any response body (a text reply too), without touching
 *        the planner's slot above. Safe from any task.
 *
 * Each field -1 and @c present false on NULL, unparseable JSON or no block.
 */
void gemini_parse_usage(const char *json_text, gemini_usage_t *out);

/** A `note` call from the planner (note_gate.h, ADR-033). */
typedef struct {
    /** NOTE_KIND_NONE when the response carried no usable note. */
    note_kind_t kind;
    /** One line, at most NOTE_TEXT_MAX bytes (note_text_clean()). */
    char text[NOTE_TEXT_MAX + 1];
} gemini_note_t;

/**
 * @brief The `note` call from the most recent gemini_parse_response(), if any.
 *
 * Cleared at the start of every parse, like gemini_parse_last_usage(). Only a
 * note with a known kind and some printable text counts; the first such call
 * wins. A `note` call is never taken as the motion goal. The caller decides
 * whether the tool was offered: this reports what the response carried.
 */
void gemini_parse_last_note(gemini_note_t *out);

/**
 * @brief The `log_discovery` and `quest_done` calls from the most recent
 *        gemini_parse_response() (ADR-039 §3).
 *
 * Cleared at the start of every parse. The first `log_discovery` with
 * printable text wins, cut to QUEST_LOG_NOTE_MAX; a `quest_done` without
 * `achieved` reads as achieved. Neither is ever taken as the motion goal.
 * Whether the request offered them is for quest_prompt_apply() to decide.
 */
void gemini_parse_last_quest(quest_reply_t *out);

/**
 * @brief The `greet_toy` call from the most recent gemini_parse_response()
 *        (issue #1380).
 *
 * Cleared at the start of every parse; the first call wins. Texts are cut to
 * one line (note_text_clean()), and a box that is not four integers 0..1000
 * with min < max leaves has_box false. `offered` is always TOY_MODE_OFF here:
 * whether the request declared the tool is the caller's to fill in, and
 * toy_greet_screen() drops a call it did not. Never the motion goal.
 */
void gemini_parse_last_toy(toy_call_t *out);

/**
 * @brief Navigate candidates[0].content.parts[0].functionCall from the raw
 *        Gemini API response body and populate *out_goal.
 *
 * @param json_text  NUL-terminated response body. Must not be NULL.
 * @param out_goal   Destination goal. Must not be NULL. On failure its
 *                   ``kind`` is forced to ``GOAL_KIND_STOP``.
 * @return ESP_OK on success, ESP_FAIL on any parse/structure error,
 *         ESP_ERR_INVALID_ARG if either pointer is NULL.
 */
esp_err_t gemini_parse_function_call(const char *json_text, goal_t *out_goal);

/**
 * @brief As gemini_parse_function_call(), but also extracts a `speak` call.
 *
 * The model emits motion and speech as *parallel* function calls in the same
 * response, so both are recovered in one pass. Speech is returned by value
 * rather than folded into goal_t because the two have different lifetimes —
 * see speech_queue.h for why speech cannot be a goal.
 *
 * The return value reflects the **motion** goal only. A response carrying a
 * `speak` but no motion call still returns ESP_FAIL with kind=GOAL_KIND_STOP
 * (the pre-existing fail-safe contract), while `out_speech` is populated —
 * so the robot holds position and still talks.
 *
 * @param json_text   NUL-terminated response body. Must not be NULL.
 * @param out_goal    Destination goal. Must not be NULL.
 * @param out_speech  Destination for the utterance, or NULL to ignore speech.
 *                    Set to "" when the response carries no `speak` call.
 * @param speech_cap  Size of @p out_speech in bytes. Text is truncated to fit.
 * @return ESP_OK if a motion goal was parsed, ESP_FAIL otherwise,
 *         ESP_ERR_INVALID_ARG if @p json_text or @p out_goal is NULL.
 */
esp_err_t gemini_parse_response(const char *json_text, goal_t *out_goal, char *out_speech,
                                size_t speech_cap);

/**
 * @brief Extract a plain TEXT reply — candidates[0].content.parts[*].text.
 *
 * The counterpart to gemini_parse_function_call() for the calls that ask the
 * model for prose rather than a tool call: the self-report narrator and the
 * voice turn. Every `text` part is concatenated in order, then newlines, returns
 * and tabs are collapsed to spaces and the result is trimmed — a spoken line
 * must be one line, and the TTS renderer would otherwise pronounce the layout.
 *
 * Lives here rather than in gemini_backend.c (where it began, static and
 * untested) so that it can be exercised on the host, and so the two callers
 * cannot drift apart. Extracting it gave the narrate path its first test as a
 * side effect.
 *
 * @param json_text  NUL-terminated response body. Must not be NULL.
 * @param out        Destination buffer. Must not be NULL.
 * @param out_len    Capacity of @p out, including the NUL.
 * @return ESP_OK when at least one non-empty text part was found and survived
 *         sanitisation; ESP_FAIL on a parse error, a missing/!array parts list,
 *         or a reply that sanitises to nothing; ESP_ERR_INVALID_ARG on a NULL
 *         pointer or zero capacity.
 */
esp_err_t gemini_parse_text(const char *json_text, char *out, size_t out_len);

/** What a text reply was made of, for the caller's log line (issue #950). */
typedef struct {
    int parts;         /**< entries in candidates[0].content.parts */
    int thought_parts; /**< parts with "thought": true, skipped */
    int text_parts;    /**< non-thought text parts seen (joined, or the last one kept) */
    /** candidates[0].finishReason, "" if absent. Sized for the longest real value,
     *  FINISH_REASON_UNSPECIFIED (25 chars); anything longer is truncated. */
    char finish_reason[32];
} gemini_text_meta_t;

/**
 * @brief gemini_parse_text() that also reports the reply's shape.
 *
 * Parts flagged `"thought": true` are reasoning, not speech, and are skipped
 * (both functions do this). A reply with only thought parts is a failure.
 *
 * @param meta  Filled whenever the JSON parses, on failure too; may be NULL.
 * @return As gemini_parse_text().
 */
esp_err_t gemini_parse_text_meta(const char *json_text, char *out, size_t out_len,
                                 gemini_text_meta_t *meta);

/**
 * @brief gemini_parse_text_meta() for a voice turn: the LAST text part only.
 *
 * gemini-flash-latest can write its reasoning as an ordinary text part with no
 * thought flag and then the reply as a second text part (issue #950). Joining
 * the parts, as gemini_parse_text() does for the narrator, spoke the reasoning
 * aloud. Thought-flagged parts and parts without text are skipped as before,
 * and @p meta still counts every part.
 *
 * @return As gemini_parse_text_meta().
 */
esp_err_t gemini_parse_voice_reply(const char *json_text, char *out, size_t out_len,
                                   gemini_text_meta_t *meta);

#ifdef __cplusplus
}
#endif

#endif /* GEMINI_PARSE_H */
