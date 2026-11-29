/**
 * @file gemini_gate_core.c
 * @brief The attended-window rule for Gemini requests (see gemini_gate_core.h).
 */
#include "gemini_gate_core.h"

#include <string.h>

uint32_t gemini_gate_remaining_ms(uint32_t window_ms, uint32_t now_ms, uint32_t last_presence_ms)
{
    /* Unsigned subtraction: correct across the uint32 wrap at day 49. */
    const uint32_t elapsed = now_ms - last_presence_ms;
    return elapsed < window_ms ? window_ms - elapsed : 0u;
}

gemini_gate_verdict_t gemini_gate_decide(gemini_gate_mode_t mode, uint32_t window_ms,
                                         uint32_t now_ms, uint32_t last_presence_ms)
{
    switch (mode) {
        case GEMINI_GATE_ON:
            return GEMINI_GATE_ALLOW_FORCED;
        case GEMINI_GATE_OFF:
            return GEMINI_GATE_DENY_OFF;
        case GEMINI_GATE_AUTO:
        default:
            return gemini_gate_remaining_ms(window_ms, now_ms, last_presence_ms) > 0u
                       ? GEMINI_GATE_ALLOW_ATTENDED
                       : GEMINI_GATE_DENY_IDLE;
    }
}

bool gemini_gate_allows(gemini_gate_verdict_t verdict)
{
    return verdict == GEMINI_GATE_ALLOW_ATTENDED || verdict == GEMINI_GATE_ALLOW_FORCED;
}

const char *gemini_gate_verdict_name(gemini_gate_verdict_t verdict)
{
    switch (verdict) {
        case GEMINI_GATE_ALLOW_ATTENDED:
            return "attended";
        case GEMINI_GATE_ALLOW_FORCED:
            return "forced";
        case GEMINI_GATE_DENY_IDLE:
            return "idle";
        case GEMINI_GATE_DENY_OFF:
            return "off";
    }
    return "?";
}

const char *gemini_gate_mode_name(gemini_gate_mode_t mode)
{
    switch (mode) {
        case GEMINI_GATE_AUTO:
            return "auto";
        case GEMINI_GATE_ON:
            return "on";
        case GEMINI_GATE_OFF:
            return "off";
    }
    return "?";
}

bool gemini_gate_mode_parse(const char *text, gemini_gate_mode_t *out)
{
    if (!text || !out) {
        return false;
    }
    if (strcmp(text, "auto") == 0) {
        *out = GEMINI_GATE_AUTO;
    } else if (strcmp(text, "on") == 0) {
        *out = GEMINI_GATE_ON;
    } else if (strcmp(text, "off") == 0) {
        *out = GEMINI_GATE_OFF;
    } else {
        return false;
    }
    return true;
}
