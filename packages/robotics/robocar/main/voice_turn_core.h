/**
 * @file voice_turn_core.h
 * @brief A voice turn's decisions and bookkeeping, free of FreeRTOS, HTTP, the
 *        microphone, esp_timer and logging.
 *
 * voice_turn.c owns the I/O of a turn: the queue and task, the beep, the
 * recording, the camera frame, PSRAM, the HTTPS post and every log line. What
 * it decides and records in between — whether a request may be queued, whether
 * a dequeued turn may start, whether a hands-free clip had enough speech, the
 * request body, the charge against the voice budget, what a reply means
 * (`__IGNORE__` or a line to speak) and what speaking it updates — lives here,
 * so the same compiled code runs on the robot, in the host tests and in the
 * behaviour twin (ADR-030, issue #981).
 *
 * The functions read and write the pure modules the turn depends on
 * (voice_budget, voice_history, ambient_audio, speech_budget, dialogue_style,
 * attention_core, plan_activity, gemini_parse, audio_clip). What is not
 * host-compilable reaches this module as an input or a callback: the attended
 * gate (gemini_gate.h) as a refusal callback the core calls at the point the
 * firmware always called it, the shared context ring (context.c, behind a
 * FreeRTOS mutex) as a note callback, the persona as a pointer, and the clock
 * as an argument to every call that reads time.
 *
 * One turn, in the order voice_turn.c calls it:
 *
 *   enqueue (requesting task)  voice_turn_core_enqueue() -> queue on OK
 *   1. voice_turn_core_task_begin()   count the turn, busy, attention opened
 *   2. voice_turn_core_start()        link, gate, voice budget at start
 *   3. (beep, record)
 *   4. voice_turn_core_drop_if_too_little()   hands-free clip with no speech
 *   5. voice_turn_core_build_body()   persona -> system prompt -> request body
 *   6. voice_turn_core_charge()       immediately before the post
 *   7. (post)
 *   8. voice_turn_core_reply()        parse; __IGNORE__ or record in history
 *   9. voice_turn_core_spoken()       only after speech_queue_post() succeeded
 *  10. voice_turn_core_task_end()     attention closed, wake the planner, idle
 *
 * Steps 2-9 may stop early; step 10 always runs once step 1 has.
 */

#ifndef VOICE_TURN_CORE_H
#define VOICE_TURN_CORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "context_core.h"
#include "esp_err.h"
#include "gemini_parse.h"
#include "reactive_controller.h"
#include "voice_history.h"
#include "voice_persona.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Timing constants voice_turn.c sequences a turn by, here so the behaviour
 * twin times its turns by the same numbers (issue #981). */

/** Settle time after the start beep (buzzer_beep(), BUZZER_BEEP_MS). The
 *  buzzer is on GPIO2, a different peripheral from the I2S amplifier, so audio_player_is_active()
 * does NOT cover it — without this the first fraction of every clip is the robot's own beep, and
 * the model politely transcribes it. */
#define VOICE_TURN_BEEP_SETTLE_MS 120

/** Ceiling on a VAD turn's whole clip, pre-roll included (issue #616).
 *
 *  Endpointing normally ends the turn well before this; it is the memory bound
 *  for someone who keeps talking. 6 s keeps the PCM buffer at 192 kB, below the
 *  8 s `listen` ceiling the PSRAM budget in audio_clip.h was sized for, so a VAD
 *  turn can never be the one that breaks it. */
#define VOICE_TURN_VAD_MAX_MS 6000u

/** Asks the attended gate (gemini_gate_refuse_early() on the robot) whether
 *  this turn is refused. Called at most once per check, and only when every
 *  earlier check has passed — the firmware's gate counts and logs a refusal,
 *  so it must not be asked about a turn that was already refused for another
 *  reason. NULL means "never refused". */
typedef bool (*voice_turn_gate_fn)(void *ctx);

/** Writes a line to the shared context ring (context_note() on the robot). */
typedef void (*voice_turn_context_fn)(context_kind_t kind, const char *text);

/** Per-boot task state. voice_turn.c reads it from other tasks, so the two
 *  fields it publishes are volatile. Zero-initialise it. */
typedef struct {
    volatile uint32_t turns_started; /**< voice_turn_count(); wraps. */
    volatile bool busy;              /**< voice_turn_is_busy(). */
    uint32_t answered_before;        /**< attention answered count at task_begin. */
} voice_turn_core_t;

/* ---- enqueue -------------------------------------------------------------- */

/** What the requesting task knows when it asks for a turn. */
typedef struct {
    uint32_t window_ms;      /**< The recording window (the ceiling for a VAD turn). */
    uint32_t sample_rate_hz; /**< MIC_SAMPLE_RATE_HZ on the robot. */
    bool vad;                /**< Hands-free: draws on the ration as well. */
    bool mic_ready;          /**< mic_pdm_is_ready() */
    bool playback_active;    /**< audio_player_is_active() */
    bool link_up;            /**< wifi_is_connected() */
    voice_turn_gate_fn gate_refused;
    void *gate_ctx;
} voice_turn_enqueue_in_t;

typedef enum {
    VOICE_TURN_ENQ_OK = 0,        /**< Queue it.                                  */
    VOICE_TURN_ENQ_BAD_WINDOW,    /**< Clip sizing rejected the window.           */
    VOICE_TURN_ENQ_MIC_NOT_READY, /**< No microphone.                             */
    VOICE_TURN_ENQ_SPEAKING,      /**< The robot is talking; do not record it.    */
    VOICE_TURN_ENQ_NO_LINK,       /**< No WiFi; not counted as rationed.          */
    VOICE_TURN_ENQ_GATED,         /**< Outside the attended window.               */
    VOICE_TURN_ENQ_RATIONED,      /**< Hands-free ration used up; counted.        */
    VOICE_TURN_ENQ_CEILING,       /**< Per-boot spend ceiling reached.            */
} voice_turn_enqueue_t;

/**
 * @brief enqueue()'s checks, in its order: clip sizing, mic, playback, link,
 *        gate, voice budget. A RATIONED verdict calls voice_budget_note_refused().
 *
 * voice_turn.c maps the verdict to voice_turn_request()'s esp_err_t (OK and the
 * queue send aside: BAD_WINDOW is ESP_ERR_INVALID_ARG, RATIONED and CEILING are
 * ESP_ERR_NOT_ALLOWED, the rest ESP_ERR_INVALID_STATE).
 */
voice_turn_enqueue_t voice_turn_core_enqueue(const voice_turn_enqueue_in_t *in, uint32_t now_ms);

/* ---- the task ------------------------------------------------------------- */

/** @brief A request was dequeued: count it, mark busy, open an attention session. */
void voice_turn_core_task_begin(voice_turn_core_t *core, uint32_t now_ms);

/**
 * @brief The turn (or Live session) has returned: close the attention session,
 *        wake the planner if the session was answered, clear busy.
 * @return true when plan_activity_wake() was called.
 */
bool voice_turn_core_task_end(voice_turn_core_t *core, uint32_t now_ms);

typedef enum {
    VOICE_TURN_START_OK = 0,
    VOICE_TURN_START_NO_LINK,  /**< Link dropped while the request waited.  */
    VOICE_TURN_START_GATED,    /**< The gate refused (and logged) it.       */
    VOICE_TURN_START_RATIONED, /**< voice_budget_check() said RATIONED.     */
    VOICE_TURN_START_CEILING,  /**< voice_budget_check() said TRIP_CEILING. */
} voice_turn_start_t;

/**
 * @brief run_turn()'s (and run_live()'s) checks on the task that charges:
 *        link, gate, voice budget. Records nothing.
 */
voice_turn_start_t voice_turn_core_start(bool link_up, voice_turn_gate_fn gate_refused,
                                         void *gate_ctx, bool vad, uint32_t now_ms);

/* ---- the clip and the request --------------------------------------------- */

/**
 * @brief Drop a hands-free clip with too little speech (issue #949).
 *
 * When @p vad and not @p enough_speech: counts the drop
 * (voice_budget_note_dropped()) and consumes the audio latch
 * (ambient_audio_mark_spoken()), as an ignored reply does. Nothing is charged.
 *
 * @return true when the clip was dropped and must not be sent.
 */
bool voice_turn_core_drop_if_too_little(bool vad, bool enough_speech);

/**
 * @brief The request body: the persona's system prompt, then the history,
 *        telemetry, body state, frame and clip (voice_history_build_*()).
 *
 * @param persona  The current persona; NULL speaks as "Robocar" with no brief.
 * @param memory   The told facts (memory_voice_clause()), appended to the
 *                 system prompt; NULL or empty for none.
 * @return Heap string the caller frees, or NULL on allocation failure. Takes
 *         ownership of nothing.
 */
char *voice_turn_core_build_body(const voice_persona_t *persona, const char *memory,
                                 const char *b64_wav, const char *b64_jpeg,
                                 const reactive_telemetry_t *tele, bool has_telemetry,
                                 const voice_body_t *body_state, uint32_t now_ms);

/**
 * @brief Charge one request against the voice budget, immediately before the
 *        post and whatever its outcome.
 * @return true when this request has reached the spend ceiling.
 */
bool voice_turn_core_charge(bool vad, uint32_t now_ms);

/* ---- the reply ------------------------------------------------------------ */

typedef enum {
    VOICE_TURN_REPLY_UNUSABLE = 0, /**< No usable text; nothing recorded.            */
    VOICE_TURN_REPLY_IGNORED,      /**< __IGNORE__: counted, audio latch consumed.  */
    VOICE_TURN_REPLY_SPEAK,        /**< Recorded in history; post it, then spoken(). */
} voice_turn_reply_t;

/**
 * @brief Parse a voice-turn response (gemini_parse_voice_reply()) and act on it
 *        as voice_turn_core_reply_text() does.
 *
 * @param reply  Receives the reply text; on UNUSABLE its contents are unspecified.
 * @param meta   Filled whenever the JSON parses; may be NULL.
 */
voice_turn_reply_t voice_turn_core_reply(const char *response, bool vad, uint32_t now_ms,
                                         char *reply, size_t reply_len, gemini_text_meta_t *meta);

/**
 * @brief Act on an already-parsed reply: `__IGNORE__` is counted
 *        (voice_budget_note_ignored()) and consumes the audio latch; anything
 *        else is recorded in the conversation history at @p now_ms.
 */
voice_turn_reply_t voice_turn_core_reply_text(const char *reply, bool vad, uint32_t now_ms);

/**
 * @brief Post-speech bookkeeping, after speech_queue_post() accepted @p reply.
 *
 * Opens the follow-up window, notes the line for dialogue_style, writes it to
 * the shared context as CONTEXT_SAID_LIVE (through @p note_context; NULL skips
 * it), notes speech_budget, consumes the audio latch and marks the attention
 * session answered.
 */
void voice_turn_core_spoken(const char *reply, uint32_t now_ms, voice_turn_context_fn note_context);

#ifdef __cplusplus
}
#endif

#endif /* VOICE_TURN_CORE_H */
