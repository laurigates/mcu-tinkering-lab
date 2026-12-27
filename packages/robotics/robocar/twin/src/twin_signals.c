/**
 * @file twin_signals.c
 * @brief Deterministic synthetic sensor data. See twin_signals.h.
 */

#include "twin_signals.h"

#include <math.h>

static uint32_t fnv1a(const char *s)
{
    uint32_t h = 2166136261u;
    for (; s && *s; s++) {
        h ^= (uint8_t)*s;
        h *= 16777619u;
    }
    return h;
}

static uint32_t xorshift(uint32_t *state)
{
    uint32_t x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

static uint32_t nonzero(uint32_t s)
{
    return s != 0u ? s : 0x9E3779B9u; /* xorshift is absorbing at 0 */
}

void twin_scene_luma(const char *scene, uint8_t luma[TWIN_THUMB_W * TWIN_THUMB_H])
{
    enum { BX = 8, BY = 6, BW = TWIN_THUMB_W / BX, BH = TWIN_THUMB_H / BY };
    uint32_t st = nonzero(fnv1a(scene));
    uint8_t block[BX * BY];
    for (int i = 0; i < BX * BY; i++) {
        block[i] = (uint8_t)(40u + xorshift(&st) % 176u);
    }
    for (int y = 0; y < TWIN_THUMB_H; y++) {
        for (int x = 0; x < TWIN_THUMB_W; x++) {
            luma[y * TWIN_THUMB_W + x] = block[(y / BH) * BX + (x / BW)];
        }
    }
}

static int16_t saturate(double v)
{
    if (v > 32767.0) {
        v = 32767.0;
    } else if (v < -32768.0) {
        v = -32768.0;
    }
    return (int16_t)lrint(v);
}

/** Uniform noise in [-a, a]; RMS a / sqrt(3). */
static void noise(uint32_t *st, double rms, int16_t *pcm, size_t n, int add)
{
    const double a = rms * sqrt(3.0);
    for (size_t i = 0; i < n; i++) {
        const double u = (double)xorshift(st) / 4294967295.0; /* [0, 1] */
        const double v = (2.0 * u - 1.0) * a + (add ? (double)pcm[i] : 0.0);
        pcm[i] = saturate(v);
    }
}

void twin_pcm_room(uint32_t seed, int16_t *pcm, size_t n)
{
    uint32_t st = nonzero(seed ^ 0xA5A5F00Du);
    noise(&st, TWIN_ROOM_RMS_LSB, pcm, n, 0);
}

void twin_pcm_burst(uint32_t seed, uint32_t frame_index, int peak_db, int16_t *pcm, size_t n)
{
    twin_pcm_room(seed, pcm, n);
    twin_pcm_add_noise(seed, frame_index, peak_db, pcm, n);
}

void twin_pcm_add_noise(uint32_t seed, uint32_t frame_index, int peak_db, int16_t *pcm, size_t n)
{
    uint32_t st = nonzero(seed * 2654435761u ^ (frame_index + 1u) * 40503u);
    noise(&st, TWIN_ROOM_RMS_LSB * pow(10.0, (double)peak_db / 20.0), pcm, n, 1);
}

/** The partials of scripted speech, Hz: inside the voice band (speech_trigger.h
 *  SPEECH_TRIGGER_BAND_LO_HZ .. _HI_HZ), roughly where a voice's formants sit. */
static const double k_speech_hz[] = {450.0, 950.0, 1650.0, 2450.0};
#define SPEECH_PARTIALS (sizeof(k_speech_hz) / sizeof(k_speech_hz[0]))
#define TWIN_SAMPLE_RATE_HZ 16000.0 /* AMBIENT_SAMPLE_RATE_HZ */
#define TWIN_TWO_PI 6.283185307179586

void twin_pcm_speech(uint32_t seed, uint32_t frame_index, int peak_db, int16_t *pcm, size_t n)
{
    twin_pcm_room(seed, pcm, n);
    twin_pcm_add_voice(seed, frame_index, peak_db, pcm, n);
}

void twin_pcm_add_voice(uint32_t seed, uint32_t frame_index, int peak_db, int16_t *pcm, size_t n)
{
    uint32_t st = nonzero(seed * 2246822519u ^ (frame_index + 1u) * 3266489917u);
    /* Equal partials: total RMS = amplitude * sqrt(partials / 2). */
    const double rms = TWIN_ROOM_RMS_LSB * pow(10.0, (double)peak_db / 20.0);
    const double amp = rms / sqrt((double)SPEECH_PARTIALS / 2.0);
    double phase[SPEECH_PARTIALS];
    for (size_t k = 0; k < SPEECH_PARTIALS; k++) {
        phase[k] = TWIN_TWO_PI * ((double)xorshift(&st) / 4294967295.0);
    }
    for (size_t i = 0; i < n; i++) {
        double v = (double)pcm[i];
        for (size_t k = 0; k < SPEECH_PARTIALS; k++) {
            v += amp *
                 sin(TWIN_TWO_PI * k_speech_hz[k] * (double)i / TWIN_SAMPLE_RATE_HZ + phase[k]);
        }
        pcm[i] = saturate(v);
    }
}

void twin_pcm_add_tone(double hz, uint64_t first_sample, int peak_db, int16_t *pcm, size_t n)
{
    /* RMS = amplitude / sqrt(2). */
    const double amp = TWIN_ROOM_RMS_LSB * pow(10.0, (double)peak_db / 20.0) * sqrt(2.0);
    for (size_t i = 0; i < n; i++) {
        const double t = (double)(first_sample + i) / TWIN_SAMPLE_RATE_HZ;
        pcm[i] = saturate((double)pcm[i] + amp * sin(TWIN_TWO_PI * hz * t));
    }
}

void twin_pcm_add_alarm(double hz, bool t4, bool square, int64_t first_sample, int64_t length,
                        int peak_db, int16_t *pcm, size_t n)
{
    const int64_t pulse = (int64_t)(TWIN_SAMPLE_RATE_HZ * (t4 ? 0.1 : 0.5));
    const int64_t pulses = t4 ? 4 : 3;
    const int64_t pause = (int64_t)(TWIN_SAMPLE_RATE_HZ * (t4 ? 5.0 : 1.5));
    const int64_t group = pulse * (2 * pulses - 1);
    const double rms = TWIN_ROOM_RMS_LSB * pow(10.0, (double)peak_db / 20.0);
    for (size_t i = 0; i < n; i++) {
        const int64_t at = first_sample + (int64_t)i;
        if (at < 0 || at >= length) {
            continue;
        }
        const int64_t in_cycle = at % (group + pause);
        if (in_cycle >= group || (in_cycle / pulse) % 2 != 0) {
            continue;
        }
        const double w = sin(TWIN_TWO_PI * hz * (double)at / TWIN_SAMPLE_RATE_HZ);
        const double v = square ? (w >= 0.0 ? rms : -rms) : rms * sqrt(2.0) * w;
        pcm[i] = saturate((double)pcm[i] + v);
    }
}
