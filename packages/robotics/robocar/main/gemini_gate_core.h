/**
 * @file gemini_gate_core.h
 * @brief Whether a Gemini request may go out now: the attended-window rule.
 *
 * Every request (planner, narration, TTS, voice turn, Live session) asks this
 * before it is sent, so the rule runs on the ordinary path rather than in a
 * mode someone has to remember to switch on. In AUTO mode a request is allowed
 * only within `window_ms` of the last sign of a person: a serial console line,
 * an MQTT command from an authenticated client, or the boot itself (someone
 * powered the robot on). A robot left on the bench stops calling Gemini once
 * the window lapses. ON and OFF override the window either way.
 *
 * Pure C, no ESP-IDF: compiled unmodified by the host tests.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    GEMINI_GATE_AUTO = 0, /**< Attended window decides (default). */
    GEMINI_GATE_ON = 1,   /**< Always allow. */
    GEMINI_GATE_OFF = 2,  /**< Never allow. */
} gemini_gate_mode_t;

typedef enum {
    GEMINI_GATE_ALLOW_ATTENDED, /**< AUTO, within the window. */
    GEMINI_GATE_ALLOW_FORCED,   /**< Mode ON. */
    GEMINI_GATE_DENY_IDLE,      /**< AUTO, the window has lapsed. */
    GEMINI_GATE_DENY_OFF,       /**< Mode OFF. */
} gemini_gate_verdict_t;

/** Default attended window: 30 minutes. */
#define GEMINI_GATE_WINDOW_MS_DEFAULT (30u * 60u * 1000u)
/** Longest window the console accepts: 24 hours. */
#define GEMINI_GATE_WINDOW_MS_MAX (24u * 60u * 60u * 1000u)

/**
 * Decide one request.
 *
 * @param mode              Configured mode.
 * @param window_ms         Attended window length.
 * @param now_ms            Current uptime in ms (uint32, wraps at day 49).
 * @param last_presence_ms  Uptime of the last sign of a person (boot counts).
 */
gemini_gate_verdict_t gemini_gate_decide(gemini_gate_mode_t mode, uint32_t window_ms,
                                         uint32_t now_ms, uint32_t last_presence_ms);

/** True for the two ALLOW verdicts. */
bool gemini_gate_allows(gemini_gate_verdict_t verdict);

/** Milliseconds left in the window (0 once lapsed). Meaningful in AUTO. */
uint32_t gemini_gate_remaining_ms(uint32_t window_ms, uint32_t now_ms, uint32_t last_presence_ms);

/** Presence timestamp meaning "nobody seen since boot". */
#define GEMINI_GATE_NO_PRESENCE UINT32_MAX

/**
 * Milliseconds since the last presence, for gemini_gate_decide()'s
 * `now_ms - last_presence_ms` with last_presence_ms = 0. Presence is kept in
 * whole seconds of uptime, so the clock does not wrap for 136 years (a uint32
 * millisecond clock wraps at 49.7 days and would reopen the window). Saturates
 * at UINT32_MAX, which is also what GEMINI_GATE_NO_PRESENCE returns.
 */
uint32_t gemini_gate_elapsed_ms(uint64_t now_ms, uint32_t last_presence_s);

/** Default cap on voice presence: 4 hours after the last hard sign. */
#define GEMINI_GATE_VOICE_CAP_MS_DEFAULT (4u * 60u * 60u * 1000u)

/**
 * Whether a person's voice may count as presence (ADR-043 §1, option b).
 *
 * Hard presence is a console line, an authenticated MQTT command or a reset a
 * person caused. A Live turn the model answered extends the window only
 * within `cap_ms` of the last hard sign, so a radio cannot keep a robot
 * nobody touched spending for longer than the cap. 0 turns voice presence
 * off; no hard sign since boot never counts.
 *
 * @param since_hard_ms  gemini_gate_elapsed_ms() of the last hard presence.
 * @param cap_ms         The cap.
 */
bool gemini_gate_voice_counts(uint32_t since_hard_ms, uint32_t cap_ms);

/** "attended", "forced", "idle", "off". */
const char *gemini_gate_verdict_name(gemini_gate_verdict_t verdict);

/** "auto", "on", "off". */
const char *gemini_gate_mode_name(gemini_gate_mode_t mode);

/** Parse "auto" / "on" / "off". @return false for anything else. */
bool gemini_gate_mode_parse(const char *text, gemini_gate_mode_t *out);
