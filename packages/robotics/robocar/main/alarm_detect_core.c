/**
 * @file alarm_detect_core.c
 * @brief Smoke and CO alarm detector. See alarm_detect_core.h.
 */

#include "alarm_detect_core.h"

#include <math.h>
#include <string.h>

/** A band as Goertzel bins (62.5 Hz each): the bank measured, and the part of
 *  it the tone has to be in. The rest of the bank is what a tone is told from
 *  noise by. Whole bins, so the microphone's DC offset does not leak in. */
typedef struct {
    int bank_lo, bank_hi;
    int tone_lo, tone_hi;
} band_bins_t;

#define BANK_MAX 21

static const band_bins_t k_bands[ALARM_BAND_COUNT] = {
    [ALARM_BAND_HIGH] = {.bank_lo = 40, .bank_hi = 60, .tone_lo = 44, .tone_hi = 56},
    [ALARM_BAND_LOW] = {.bank_lo = 4, .bank_hi = 13, .tone_lo = 7, .tone_hi = 10},
};

#define TWO_PI_F 6.28318531f

void alarm_detect_init(alarm_detect_t *d)
{
    memset(d, 0, sizeof(*d));
}

/** Mean square of the component of @p x at bin @p k. */
static float bin_power(const float *x, int k)
{
    const float c = 2.0f * cosf(TWO_PI_F * (float)k / (float)ALARM_BLOCK_SAMPLES);
    float s1 = 0.0f, s2 = 0.0f;
    for (size_t i = 0; i < ALARM_BLOCK_SAMPLES; i++) {
        const float s0 = x[i] + c * s1 - s2;
        s2 = s1;
        s1 = s0;
    }
    const float mag2 = s1 * s1 + s2 * s2 - c * s1 * s2;
    return 2.0f * mag2 / ((float)ALARM_BLOCK_SAMPLES * (float)ALARM_BLOCK_SAMPLES);
}

static bool band_has_tone(const band_bins_t *b, const float *x, float total)
{
    float power[BANK_MAX];
    float bank = 0.0f;
    for (int k = b->bank_lo; k <= b->bank_hi; k++) {
        power[k - b->bank_lo] = bin_power(x, k);
        bank += power[k - b->bank_lo];
    }
    /* A tone between two bins splits over both, so the pair is the measure. */
    float pair = 0.0f;
    for (int k = b->tone_lo; k < b->tone_hi; k++) {
        const float p = power[k - b->bank_lo] + power[k + 1 - b->bank_lo];
        if (p > pair) {
            pair = p;
        }
    }
    return pair >= ALARM_MIN_TONE_RMS_LSB * ALARM_MIN_TONE_RMS_LSB &&
           pair >= ALARM_TONE_SHARE_MIN * bank && pair >= ALARM_TOTAL_SHARE_MIN * total;
}

static bool in_range(uint32_t v, uint32_t lo, uint32_t hi)
{
    return v >= lo && v <= hi;
}

static bool pulse_fits(alarm_pattern_t p, uint32_t ms)
{
    return p == ALARM_PATTERN_T3 ? in_range(ms, ALARM_T3_PULSE_MIN_MS, ALARM_T3_PULSE_MAX_MS)
                                 : in_range(ms, ALARM_T4_PULSE_MIN_MS, ALARM_T4_PULSE_MAX_MS);
}

/** Do the latest pulses make one group of @p p, its pause, and the first pulse
 *  of the next group? The gaps inside a group are as long as its pulses. */
static bool rhythm_is(const alarm_rhythm_t *r, alarm_pattern_t p)
{
    const int group = p == ALARM_PATTERN_T3 ? 3 : 4;
    const int first = ALARM_HISTORY - (group + 1);
    for (int i = first; i < ALARM_HISTORY; i++) {
        if (!pulse_fits(p, r->pulse_ms[i])) {
            return false;
        }
        if (i > first && i < ALARM_HISTORY - 1 && !pulse_fits(p, r->gap_ms[i])) {
            return false;
        }
    }
    const uint32_t pause = r->gap_ms[ALARM_HISTORY - 1];
    return p == ALARM_PATTERN_T3 ? in_range(pause, ALARM_T3_PAUSE_MIN_MS, ALARM_T3_PAUSE_MAX_MS)
                                 : in_range(pause, ALARM_T4_PAUSE_MIN_MS, ALARM_T4_PAUSE_MAX_MS);
}

/** Add one block. True when it completed a pulse, now last in the history. */
static bool rhythm_step(alarm_rhythm_t *r, bool tone)
{
    if (tone == r->on) {
        /* A dropout shorter than an edge belongs to the state around it. */
        r->len += r->pending + 1u;
        r->pending = 0;
        return false;
    }
    if (++r->pending < ALARM_EDGE_BLOCKS) {
        return false;
    }
    const uint32_t done = r->len;
    r->on = tone;
    r->len = r->pending;
    r->pending = 0;
    if (tone) {
        r->last_off = done;
        return false;
    }
    memmove(&r->pulse_ms[0], &r->pulse_ms[1], sizeof(r->pulse_ms) - sizeof(r->pulse_ms[0]));
    memmove(&r->gap_ms[0], &r->gap_ms[1], sizeof(r->gap_ms) - sizeof(r->gap_ms[0]));
    r->pulse_ms[ALARM_HISTORY - 1] = done * ALARM_BLOCK_MS;
    r->gap_ms[ALARM_HISTORY - 1] = r->last_off * ALARM_BLOCK_MS;
    return true;
}

static alarm_edge_t pulse_done(alarm_detect_t *d, alarm_band_t band, uint32_t now_ms)
{
    const alarm_rhythm_t *r = &d->rhythm[band];
    if (d->active) {
        if (band != d->band || !pulse_fits(d->pattern, r->pulse_ms[ALARM_HISTORY - 1])) {
            return ALARM_EDGE_NONE;
        }
        d->last_pulse_ms = now_ms;
        return ALARM_EDGE_PULSE;
    }
    alarm_pattern_t p = ALARM_PATTERN_NONE;
    if (rhythm_is(r, ALARM_PATTERN_T3)) {
        p = ALARM_PATTERN_T3;
    } else if (rhythm_is(r, ALARM_PATTERN_T4)) {
        p = ALARM_PATTERN_T4;
    } else {
        return ALARM_EDGE_NONE;
    }
    d->active = true;
    d->pattern = p;
    d->band = band;
    d->last_pulse_ms = now_ms;
    d->episodes++;
    return ALARM_EDGE_STARTED;
}

static alarm_edge_t expire(alarm_detect_t *d, uint32_t now_ms)
{
    if (d->active && now_ms - d->last_pulse_ms >= ALARM_CLEAR_MS) {
        d->active = false;
        return ALARM_EDGE_ENDED;
    }
    return ALARM_EDGE_NONE;
}

alarm_edge_t alarm_detect_gap(alarm_detect_t *d, uint32_t now_ms)
{
    memset(d->rhythm, 0, sizeof(d->rhythm));
    d->have_last = false;
    return expire(d, now_ms);
}

alarm_edge_t alarm_detect_note(alarm_detect_t *d, const int16_t *pcm, size_t n, uint32_t end_ms)
{
    if (pcm == NULL || n == 0 || n % ALARM_BLOCK_SAMPLES != 0) {
        return alarm_detect_gap(d, end_ms);
    }
    const uint32_t frame_ms = (uint32_t)(n / ALARM_BLOCK_SAMPLES) * ALARM_BLOCK_MS;
    /* Unsigned, so a stamp early or late by up to the slack, and the uint32
     * wrap, all land in 0..2*slack. */
    if (d->have_last &&
        end_ms - (d->last_end_ms + frame_ms) + ALARM_STAMP_SLACK_MS > 2u * ALARM_STAMP_SLACK_MS) {
        memset(d->rhythm, 0, sizeof(d->rhythm));
    }
    d->have_last = true;
    d->last_end_ms = end_ms;

    alarm_edge_t edge = expire(d, end_ms);
    for (size_t at = 0; at < n; at += ALARM_BLOCK_SAMPLES) {
        /* The PDM microphone sits on a DC offset of over 1000 LSB. */
        int32_t sum = 0;
        for (size_t i = 0; i < ALARM_BLOCK_SAMPLES; i++) {
            sum += pcm[at + i];
        }
        const float mean = (float)sum / (float)ALARM_BLOCK_SAMPLES;
        float *const x = d->block;
        float total = 0.0f;
        for (size_t i = 0; i < ALARM_BLOCK_SAMPLES; i++) {
            x[i] = (float)pcm[at + i] - mean;
            total += x[i] * x[i];
        }
        total /= (float)ALARM_BLOCK_SAMPLES;
        const bool loud = total >= ALARM_MIN_TONE_RMS_LSB * ALARM_MIN_TONE_RMS_LSB;

        for (int b = 0; b < ALARM_BAND_COUNT; b++) {
            const bool tone = loud && band_has_tone(&k_bands[b], x, total);
            if (rhythm_step(&d->rhythm[b], tone)) {
                const alarm_edge_t e = pulse_done(d, (alarm_band_t)b, end_ms);
                /* A frame has room for one edge; a start outranks a pulse. */
                if (e == ALARM_EDGE_STARTED || (e == ALARM_EDGE_PULSE && edge == ALARM_EDGE_NONE)) {
                    edge = e;
                }
            }
        }
    }
    return edge;
}

const char *alarm_band_name(alarm_band_t band)
{
    switch (band) {
        case ALARM_BAND_HIGH:
            return "high";
        case ALARM_BAND_LOW:
            return "low";
        case ALARM_BAND_COUNT:
        default:
            return "?";
    }
}

const char *alarm_pattern_name(alarm_pattern_t pattern)
{
    switch (pattern) {
        case ALARM_PATTERN_NONE:
            return "none";
        case ALARM_PATTERN_T3:
            return "t3";
        case ALARM_PATTERN_T4:
            return "t4";
        default:
            return "?";
    }
}
