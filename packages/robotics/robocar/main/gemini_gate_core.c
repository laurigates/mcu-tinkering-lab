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

uint32_t gemini_gate_elapsed_ms(uint64_t now_ms, uint32_t last_presence_s)
{
    if (last_presence_s == GEMINI_GATE_NO_PRESENCE) {
        return UINT32_MAX;
    }
    const uint64_t last_ms = (uint64_t)last_presence_s * 1000u;
    if (now_ms <= last_ms) {
        return 0u;
    }
    const uint64_t elapsed = now_ms - last_ms;
    return elapsed > UINT32_MAX ? UINT32_MAX : (uint32_t)elapsed;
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

bool gemini_gate_voice_counts(uint32_t since_hard_ms, uint32_t cap_ms)
{
    return cap_ms > 0u && since_hard_ms < cap_ms;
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
