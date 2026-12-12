/**
 * @file gemini_gate.h
 * @brief The attended window on Gemini requests, on the device (rule in
 *        gemini_gate_core.h).
 *
 * gemini_http_post() and the Live session ask gemini_gate_check() before every
 * request. A console line or an authenticated MQTT command calls
 * gemini_gate_note_presence(). Mode and window are kept in NVS, set with the
 * serial-only `gemini gate auto|on|off` and `gemini window <minutes>`.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "gemini_gate_core.h"

/** Load mode and window from NVS. Call once, after nvs_flash_init(). Until it
 *  runs the gate uses the defaults (AUTO, 30 min). */
void gemini_gate_init(void);

/** A person is here: reopen the attended window. */
void gemini_gate_note_presence(void);

/**
 * A Live turn the model answered: extend the window, but only within
 * CONFIG_ROBOCAR_GEMINI_VOICE_PRESENCE_CAP_MIN of the last console line,
 * authenticated MQTT command or attended reset (ADR-043 §1). Never reopens a
 * closed window on its own: a session cannot open outside it.
 * @return true when the window was extended.
 */
bool gemini_gate_note_voice_presence(void);

/**
 * Ask before a request. Logs when the verdict changes, not on every call.
 * @param who  Short name of the caller, for that log line.
 * @return true when the request may go out.
 */
bool gemini_gate_check(const char *who);

/**
 * Ask before spending anything on a request: a capture, a recording, a budget
 * charge, a connect. Records a refusal (count, log on change) exactly as
 * gemini_gate_check() would; records nothing when the request may go, so the
 * check in gemini_http_post() still counts it once.
 * @return true when the caller must stop here, treating it like "no WiFi link":
 *         nothing sent, nothing charged, no backoff.
 */
bool gemini_gate_refuse_early(const char *who);

/**
 * Whether a request may go out now, with no side effect: nothing counted,
 * nothing logged. For a caller that polls, such as the ambient listener deciding
 * per frame whether to ask for a voice turn (#1353); a request itself still
 * asks gemini_gate_check() or gemini_gate_refuse_early().
 */
bool gemini_gate_is_open(void);

gemini_gate_mode_t gemini_gate_mode(void);
uint32_t gemini_gate_window_ms(void);
/** Milliseconds left in the attended window (0 once lapsed). */
uint32_t gemini_gate_remaining(void);
/** Requests allowed and refused since boot. */
uint32_t gemini_gate_allowed_count(void);
uint32_t gemini_gate_denied_count(void);

/** Store the mode in NVS and apply it now. */
esp_err_t gemini_gate_set_mode(gemini_gate_mode_t mode);
/** Store the window in NVS and apply it now. 1..GEMINI_GATE_WINDOW_MS_MAX. */
esp_err_t gemini_gate_set_window_ms(uint32_t window_ms);
