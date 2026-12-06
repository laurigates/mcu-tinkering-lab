/**
 * @file gemini_backend.h
 * @brief Google Gemini Robotics-ER 2 planner backend.
 *
 * Provides a synchronous planner call: upload a JPEG frame, receive a
 * structured goal_t parsed from the model's function-call response.
 *
 * Thread safety: gemini_backend_plan() must not be called concurrently.
 * The caller (planner_task) is the sole consumer and runs on a single task.
 */

#ifndef GEMINI_BACKEND_H
#define GEMINI_BACKEND_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "gemini_parse.h"
#include "note_gate.h"

/* goal_t is defined by Agent B in goal_state.h.  If that header is not yet
 * in place during early compilation passes, the forward-declaration comment
 * below serves as a placeholder reminder.  Remove this comment once
 * goal_state.h exists and is stable. */
#include "goal_state.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialise the Gemini backend.
 *
 * Allocates the HTTP response buffer and validates that the Gemini API key
 * is available via credentials_loader.  Must be called once before
 * gemini_backend_plan().
 *
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the API key is absent,
 *         ESP_ERR_NO_MEM if the response buffer cannot be allocated.
 */
esp_err_t gemini_backend_init(void);

/**
 * @brief Upload a JPEG frame to Gemini ER 2 and retrieve a structured goal.
 *
 * Sends the image together with a function-declaration system prompt.  The
 * model responds with a single functionCall object which is parsed into
 * *out_goal.  On any failure (HTTP error, JSON parse error, missing
 * functionCall) the function returns ESP_FAIL and sets
 * out_goal->kind = GOAL_KIND_STOP so the executor defaults to a safe hold.
 *
 * @param jpeg          Pointer to JPEG-encoded frame data.
 * @param jpeg_len      Length of the JPEG data in bytes.
 * @param out_goal      Output: parsed goal.  Must not be NULL.
 * @param latency_ms_out  Output: round-trip latency in milliseconds.
 *                        May be NULL if the caller does not need it.
 * @param out_speech    Output: utterance from a parallel `speak` call, or ""
 *                      if the model did not ask to speak. May be NULL.
 *                      Populated even when the return value is ESP_FAIL, so a
 *                      speech-only response still reaches the speaker while
 *                      the executor safely holds.
 * @param speech_cap    Size of @p out_speech in bytes.
 * @param note_offer    The trigger note_gate offered this request
 *                      (planner_cycle_note_offer()); NOTE_TRIGGER_NONE leaves
 *                      the `note` tool and its prompt clause out.
 * @param out_note      Receives an offered note the reply carried, or
 *                      NOTE_KIND_NONE; cleared on every path. May be NULL.
 * @param quest         The quest offer for this request (quest_prompt_build());
 *                      NULL or quest_id 0 leaves the quest clause and tools out.
 * @param out_quest     Receives the reply's `log_discovery`/`quest_done` calls
 *                      as parsed, unfiltered (quest_prompt_apply() checks them
 *                      against the offer); cleared on every path. May be NULL.
 * @param toy           The toy-greetings offer (issue #1380); NULL or mode OFF
 *                      leaves greet_toy out. Offered only when `speak` is.
 * @param out_toy       Receives the reply's greet_toy call, with `offered` set
 *                      to the mode the request declared it under (OFF if not);
 *                      cleared on every path. May be NULL.
 * @return ESP_OK on success, ESP_FAIL on recoverable error.
 */
esp_err_t gemini_backend_plan(const uint8_t *jpeg, size_t jpeg_len, goal_t *out_goal,
                              uint32_t *latency_ms_out, char *out_speech, size_t speech_cap,
                              note_trigger_t note_offer, gemini_note_t *out_note,
                              const quest_offer_t *quest, quest_reply_t *out_quest,
                              const toy_offer_t *toy, toy_call_t *out_toy);

/**
 * @brief Phrase on-device status facts into one short spoken line via Gemini.
 *
 * A text-only generateContent call to a flash text model (CONFIG_ROBOCAR_MODEL_NARRATE,
 * `model-narrate`) that turns @p facts into a single friendly spoken sentence naming anything that
 * is not working. Self-contained: it allocates its own HTTP client and response buffer per call and
 * reads the API key via get_gemini_api_key(), so it does NOT depend on gemini_backend_init() and is
 * safe to call from a task other than the planner.
 *
 * @param facts    NUL-terminated compact facts string (see self_report).
 * @param is_update true when re-announcing after a health change — the prompt
 *                 then asks the model to keep to the delta.
 * @param out      Output: the spoken line, NUL-terminated and whitespace-
 *                 trimmed. Set to "" on failure. Must not be NULL.
 * @param out_len  Size of @p out (e.g. SPEECH_TEXT_MAX). The line is truncated
 *                 to fit.
 * @return ESP_OK on success, ESP_FAIL on any HTTP/parse failure (the caller
 *         should then speak its template fallback).
 */
esp_err_t gemini_backend_narrate(const char *facts, bool is_update, char *out, size_t out_len);

/**
 * @brief Phrase the pre-OTA announcement: an update is available and what it
 *        changes, in the persona's voice.
 *
 * Same request path and model as gemini_backend_narrate() (own buffers, safe
 * from any task); only the prompt differs. The prompt forbids announcing the
 * departure itself, because the caller speaks OTA_ANNOUNCE_PUN next.
 *
 * @param facts  ota_announce_facts() output.
 * @return ESP_OK, or ESP_FAIL / ESP_ERR_INVALID_STATE / ESP_ERR_NO_MEM; the
 *         caller then speaks ota_announce_fallback().
 */
esp_err_t gemini_backend_announce_update(const char *facts, char *out, size_t out_len);

/**
 * @brief Ask the planner's model about one frame: the Live session's
 *        `describe_view` tool (ADR-043 step 3).
 *
 * Posts the frame and @p question (gemini_request_describe_json()) to the
 * planner model (CONFIG_ROBOCAR_MODEL_PLANNER / `model-planner`) and returns
 * its prose answer. Charged to plan_budget like a planner request and refused
 * when the fuse is tripped, the link is down, the key is missing or the
 * attended window is closed. Own buffers, so it may run on the voice task
 * while the planner task is in its own request; the voice-turn task is its
 * only caller (a static URL buffer).
 *
 * @param out      The answer, one line; "" on failure. Must not be NULL.
 * @return ESP_OK; ESP_ERR_NOT_ALLOWED (fuse); ESP_ERR_INVALID_STATE (no link,
 *         no key, gate); ESP_ERR_NO_MEM; ESP_FAIL (HTTP or parse).
 */
esp_err_t gemini_backend_describe(const uint8_t *jpeg, size_t jpeg_len, const char *question,
                                  char *out, size_t out_len);

/**
 * @brief Release resources allocated by gemini_backend_init().
 *
 * Safe to call even if gemini_backend_init() was not called or failed.
 */
void gemini_backend_deinit(void);

#ifdef __cplusplus
}
#endif

#endif /* GEMINI_BACKEND_H */
