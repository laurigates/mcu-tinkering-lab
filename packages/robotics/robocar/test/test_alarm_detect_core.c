/**
 * @file test_alarm_detect_core.c
 * @brief Host tests for the smoke and CO alarm detector (ADR-044 §5, ADR-045).
 *
 * The PCM is synthesised: no recording of a real alarm or of the robot's
 * motors exists yet, so the noise here is white noise and rumble, and the
 * bench still has to check a real one.
 */

#include "alarm_detect_core.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define FRAME 1024
#define FRAME_MS 64u
#define PI 3.14159265358979323846

#define CHECK(cond)                                                 \
    do {                                                            \
        if (!(cond)) {                                              \
            printf("FAIL: %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            exit(1);                                                \
        }                                                           \
    } while (0)

typedef enum { SINE, SQUARE, HISS } shape_t;

typedef struct {
    double hz;
    shape_t shape;
    double rms;     /* of the tone while it sounds, LSB */
    double pulse_s; /* on, and off between the pulses of a group; 0: steady */
    int group;      /* pulses in a group */
    double pause_s; /* after a group */
    double noise;   /* RMS of white noise under it */
    double rumble;  /* RMS of a 120 Hz hum under it */
    double dc;      /* the microphone's offset */
    double lead_s;  /* silence before the first pulse */
    double stop_s;  /* no pulse starts from here on; 0: never */
} signal_t;

static const signal_t k_t3 = {.hz = 3100,
                              .rms = 1500,
                              .pulse_s = 0.5,
                              .group = 3,
                              .pause_s = 1.5,
                              .noise = 50,
                              .dc = 1266,
                              .lead_s = 1.0};

static uint32_t s_rng = 1;

static double white(double rms)
{
    s_rng ^= s_rng << 13;
    s_rng ^= s_rng >> 17;
    s_rng ^= s_rng << 5;
    return ((double)s_rng / 4294967295.0 * 2.0 - 1.0) * rms * sqrt(3.0);
}

static int sounding(const signal_t *s, double t)
{
    t -= s->lead_s;
    if (t < 0) {
        return 0;
    }
    if (s->pulse_s <= 0) {
        return 1;
    }
    const double cycle = s->pulse_s * (2 * s->group - 1) + s->pause_s;
    if (s->stop_s > 0 && t >= s->stop_s) {
        return 0;
    }
    const double at = fmod(t, cycle);
    return at < s->pulse_s * (2 * s->group - 1) && ((int)(at / s->pulse_s)) % 2 == 0;
}

static void render(const signal_t *s, uint64_t first, int16_t *pcm)
{
    for (int i = 0; i < FRAME; i++) {
        const double t = (double)(first + (uint64_t)i) / 16000.0;
        double v = s->dc + white(s->noise) + s->rumble * sqrt(2.0) * sin(2 * PI * 120 * t);
        if (sounding(s, t) && s->shape == HISS) {
            /* Noise that fills the high band: 25 partials from 2550 to 3750 Hz. */
            for (int k = 0; k < 25; k++) {
                v += s->rms * sqrt(2.0 / 25) * sin(2 * PI * (2550 + 50 * k) * t + k * k);
            }
        } else if (sounding(s, t)) {
            const double w = sin(2 * PI * s->hz * t);
            v += s->shape == SQUARE ? (w >= 0 ? s->rms : -s->rms) : s->rms * sqrt(2.0) * w;
        }
        pcm[i] = (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : lrint(v));
    }
}

typedef struct {
    int started, pulses, ended;
    uint32_t started_ms, ended_ms; /* after the run began */
} result_t;

/** Run @p seconds of @p s, from clock @p t0; frames in [gap_a, gap_b) are gaps. */
static result_t run_gap(alarm_detect_t *d, const signal_t *s, double seconds, uint32_t t0,
                        uint32_t gap_a, uint32_t gap_b)
{
    result_t r = {0};
    int16_t pcm[FRAME];
    for (uint64_t f = 0; f * FRAME_MS < (uint64_t)(seconds * 1000); f++) {
        render(s, f * FRAME, pcm);
        const uint32_t rel = (uint32_t)(f + 1) * FRAME_MS;
        const alarm_edge_t e = rel > gap_a && rel <= gap_b
                                   ? alarm_detect_gap(d, t0 + rel)
                                   : alarm_detect_note(d, pcm, FRAME, t0 + rel);
        if (e == ALARM_EDGE_STARTED) {
            r.started++;
            r.started_ms = rel;
        } else if (e == ALARM_EDGE_PULSE) {
            r.pulses++;
        } else if (e == ALARM_EDGE_ENDED) {
            r.ended++;
            r.ended_ms = rel;
        }
    }
    return r;
}

static result_t run(alarm_detect_t *d, const signal_t *s, double seconds)
{
    alarm_detect_init(d);
    s_rng = 1;
    return run_gap(d, s, seconds, 0, 0, 0);
}

static void test_t3_is_heard_within_five_seconds_of_its_first_pulse(void)
{
    alarm_detect_t d;
    /* 4.5 s for the pattern plus an edge and a frame. */
    const result_t r = run(&d, &k_t3, 30);
    CHECK(r.started == 1);
    CHECK(r.started_ms >= 1000 + 4500 && r.started_ms <= 1000 + 5000);
    CHECK(r.pulses >= 15); /* the later pulses, three every 4 s */
    CHECK(r.ended == 0);
    CHECK(d.active && d.pattern == ALARM_PATTERN_T3 && d.band == ALARM_BAND_HIGH);
}

static void test_sounders_across_the_band_are_heard(void)
{
    alarm_detect_t d;
    for (double hz = 2800; hz <= 3450; hz += 25) {
        signal_t s = k_t3;
        s.hz = hz;
        CHECK(run(&d, &s, 7).started == 1);
    }
    signal_t s = k_t3;
    s.hz = 2000; /* a tone in neither band */
    CHECK(run(&d, &s, 20).started == 0);
}

static void test_low_frequency_square_wave_is_heard(void)
{
    alarm_detect_t d;
    signal_t s = k_t3;
    s.shape = SQUARE;
    for (double hz = 470; hz <= 570; hz += 10) { /* 520 Hz +- 10 % */
        s.hz = hz;
        CHECK(run(&d, &s, 7).started == 1);
        CHECK(d.band == ALARM_BAND_LOW && d.pattern == ALARM_PATTERN_T3);
    }
}

static void test_t4_is_heard(void)
{
    alarm_detect_t d;
    signal_t s = k_t3;
    s.pulse_s = 0.1;
    s.group = 4;
    s.pause_s = 5.0;
    const result_t r = run(&d, &s, 30);
    CHECK(r.started == 1 && d.pattern == ALARM_PATTERN_T4);
    CHECK(r.started_ms <= 1000 + 5800 + 200);
    CHECK(r.pulses >= 12);
}

static void test_other_rhythms_and_steady_tones_are_not_alarms(void)
{
    alarm_detect_t d;
    signal_t s = k_t3;
    s.pulse_s = 0; /* steady */
    CHECK(run(&d, &s, 60).started == 0);
    s = k_t3;
    s.group = 1; /* 0.5 s every 2 s */
    CHECK(run(&d, &s, 60).started == 0);
    s = k_t3;
    s.group = 2;
    CHECK(run(&d, &s, 60).started == 0);
    s = k_t3;
    s.group = 4; /* four, not three: a microwave */
    s.pause_s = 3.0;
    CHECK(run(&d, &s, 60).started == 0);
    s = k_t3;
    s.pulse_s = 0.25;
    CHECK(run(&d, &s, 60).started == 0);
    s = k_t3;
    s.pause_s = 2.5;
    CHECK(run(&d, &s, 60).started == 0);
}

static void test_alarm_is_heard_over_noise_as_loud_as_itself(void)
{
    alarm_detect_t d;
    signal_t s = k_t3;
    s.noise = s.rms;
    CHECK(run(&d, &s, 7).started == 1);
    s.noise = 200;
    s.rumble = s.rms * 2;
    CHECK(run(&d, &s, 7).started == 1);
}

static void test_noise_and_quiet_tones_are_not_alarms(void)
{
    alarm_detect_t d;
    signal_t s = k_t3;
    s.rms = 0;
    s.noise = 3000;
    CHECK(run(&d, &s, 300).started == 0);
    /* The right rhythm 30 dB down: a television in another room. */
    s = k_t3;
    s.rms = 47;
    s.noise = 5;
    CHECK(run(&d, &s, 60).started == 0);
}

static void test_hiss_in_the_right_rhythm_is_not_an_alarm(void)
{
    alarm_detect_t d;
    signal_t s = k_t3;
    s.shape = HISS;
    CHECK(run(&d, &s, 60).started == 0);
}

static void test_a_faint_alarm_is_heard_over_the_dc_offset(void)
{
    alarm_detect_t d;
    signal_t s = k_t3;
    s.rms = 150;
    CHECK(run(&d, &s, 7).started == 1);
}

static void test_a_dropout_of_one_block_does_not_split_a_pulse(void)
{
    alarm_detect_t d;
    alarm_detect_init(&d);
    int16_t pcm[FRAME];
    int started = 0;
    for (uint32_t f = 0; f < 7000 / FRAME_MS; f++) {
        render(&k_t3, (uint64_t)f * FRAME, pcm);
        if (f % 4 == 0) {
            for (int i = 256; i < 512; i++) {
                pcm[i] = 1266;
            }
        }
        started += alarm_detect_note(&d, pcm, FRAME, (f + 1) * FRAME_MS) == ALARM_EDGE_STARTED;
    }
    CHECK(started == 1);
}

static void test_only_its_own_pulses_prolong_an_episode(void)
{
    /* The alarm stops, and pulses of the same length go on in the other band. */
    alarm_detect_t d;
    alarm_detect_init(&d);
    signal_t s = k_t3;
    CHECK(run_gap(&d, &s, 7, 0, 0, 0).started == 1);
    s.hz = 520;
    const result_t r = run_gap(&d, &s, 60, 7000, 0, 0);
    CHECK(r.pulses == 0 && r.ended == 1);
}

static void test_music_is_not_an_alarm(void)
{
    /* Ten minutes of random notes with four harmonics, 60-1000 ms long, many
     * of them in one band or the other. */
    alarm_detect_t d;
    alarm_detect_init(&d);
    s_rng = 7;
    double hz = 440, left = 0;
    int rest = 0;
    int16_t pcm[FRAME];
    uint64_t at = 0;
    for (uint32_t f = 0; f < 10 * 60 * 1000 / FRAME_MS; f++) {
        for (int i = 0; i < FRAME; i++, at++) {
            if (left <= 0) {
                hz = 110.0 * pow(2.0, floor((white(1 / sqrt(3.0)) + 1) * 24) / 12.0);
                left = 0.06 + (white(1 / sqrt(3.0)) + 1) * 0.47;
                rest = white(1) > 0.8;
            }
            left -= 1.0 / 16000;
            double v = white(50);
            for (int h = 1; h <= 4 && !rest; h++) {
                v += 1500.0 / h * sin(2 * PI * hz * h * (double)at / 16000.0);
            }
            pcm[i] = (int16_t)lrint(v);
        }
        CHECK(alarm_detect_note(&d, pcm, FRAME, (f + 1) * FRAME_MS) == ALARM_EDGE_NONE);
    }
}

static void test_a_gap_restarts_the_rhythm(void)
{
    /* Two frames unheard from 3.0 s, inside the second gap of the first group.
     * Closed up, that gap would still be long enough to pass. */
    alarm_detect_t d;
    alarm_detect_init(&d);
    result_t r = run_gap(&d, &k_t3, 30, 0, 3000, 3100);
    CHECK(r.started == 1);
    CHECK(r.started_ms > 1000 + 4000 + 4500 && r.started_ms < 1000 + 4000 + 5000);

    /* The same with the frames missing rather than reported. */
    alarm_detect_init(&d);
    int16_t pcm[FRAME];
    uint32_t started_ms = 0;
    for (uint32_t f = 0; f < 30000 / FRAME_MS && started_ms == 0; f++) {
        const uint32_t end = (f + 1) * FRAME_MS;
        if (end > 3000 && end <= 3100) {
            continue;
        }
        render(&k_t3, (uint64_t)f * FRAME, pcm);
        if (alarm_detect_note(&d, pcm, FRAME, end) == ALARM_EDGE_STARTED) {
            started_ms = end;
        }
    }
    CHECK(started_ms == r.started_ms);
}

static void test_stamp_jitter_is_not_a_gap(void)
{
    alarm_detect_t d;
    alarm_detect_init(&d);
    int16_t pcm[FRAME];
    int started = 0;
    for (uint32_t f = 0; f < 7000 / FRAME_MS; f++) {
        render(&k_t3, (uint64_t)f * FRAME, pcm);
        const uint32_t end = (f + 1) * FRAME_MS + (f % 2 ? 15 : 0);
        started += alarm_detect_note(&d, pcm, FRAME, end) == ALARM_EDGE_STARTED;
    }
    CHECK(started == 1);
}

static void test_episode_ends_a_minute_after_the_last_pulse(void)
{
    alarm_detect_t d;
    signal_t s = k_t3;
    s.stop_s = 12; /* three whole cycles; the last pulse ends 10.5 s in */
    result_t r = run(&d, &s, 90);
    CHECK(r.started == 1 && r.ended == 1 && !d.active);
    CHECK(r.ended_ms >= 1000 + 10500 + ALARM_CLEAR_MS);
    CHECK(r.ended_ms <= 1000 + 10500 + ALARM_CLEAR_MS + 200);
    CHECK(d.episodes == 1);

    /* Deaf from 12 s on: the episode still ends. */
    alarm_detect_init(&d);
    r = run_gap(&d, &s, 90, 0, 12000, 90000);
    CHECK(r.started == 1 && r.ended == 1);
}

static void test_it_works_across_the_millisecond_wrap(void)
{
    alarm_detect_t d;
    for (uint32_t before = 0; before <= 12000; before += 3000) {
        alarm_detect_init(&d);
        signal_t s = k_t3;
        s.stop_s = 12;
        const result_t r = run_gap(&d, &s, 90, 0u - before, 0, 0);
        CHECK(r.started == 1 && r.ended == 1);
        CHECK(r.ended_ms >= 1000 + 10500 + ALARM_CLEAR_MS);
    }
}

static void test_a_partial_frame_is_a_gap(void)
{
    alarm_detect_t d;
    alarm_detect_init(&d);
    const int16_t pcm[FRAME] = {0};
    CHECK(alarm_detect_note(&d, pcm, 1000, 64) == ALARM_EDGE_NONE);
    CHECK(!d.have_last);
    CHECK(alarm_detect_note(&d, NULL, FRAME, 128) == ALARM_EDGE_NONE);
    CHECK(alarm_detect_note(&d, pcm, 0, 192) == ALARM_EDGE_NONE);
    CHECK(!d.have_last);
}

int main(void)
{
    test_t3_is_heard_within_five_seconds_of_its_first_pulse();
    test_sounders_across_the_band_are_heard();
    test_low_frequency_square_wave_is_heard();
    test_t4_is_heard();
    test_other_rhythms_and_steady_tones_are_not_alarms();
    test_alarm_is_heard_over_noise_as_loud_as_itself();
    test_noise_and_quiet_tones_are_not_alarms();
    test_hiss_in_the_right_rhythm_is_not_an_alarm();
    test_a_faint_alarm_is_heard_over_the_dc_offset();
    test_a_dropout_of_one_block_does_not_split_a_pulse();
    test_only_its_own_pulses_prolong_an_episode();
    test_music_is_not_an_alarm();
    test_a_gap_restarts_the_rhythm();
    test_stamp_jitter_is_not_a_gap();
    test_episode_ends_a_minute_after_the_last_pulse();
    test_it_works_across_the_millisecond_wrap();
    test_a_partial_frame_is_a_gap();
    printf("alarm_detect_core: all tests passed\n");
    return 0;
}
