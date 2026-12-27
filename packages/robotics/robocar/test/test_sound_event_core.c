/**
 * @file test_sound_event_core.c
 * @brief Host tests for what a recognised sound may do (ADR-045).
 */

#include "sound_event_core.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(cond)                                                 \
    do {                                                            \
        if (!(cond)) {                                              \
            printf("FAIL: %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            exit(1);                                                \
        }                                                           \
    } while (0)

#define WINDOW_MS 960u

static sound_event_core_t s_core;
static uint32_t s_now;
static sound_event_t s_out[SOUND_EVENT_CLASSES];

static void reset(sound_mode_t mode, uint32_t now)
{
    sound_event_core_init(&s_core);
    sound_event_core_set_mode(&s_core, mode);
    s_now = now;
}

/** One LISTENING window in which @p cls scores @p score and nothing else does. */
static size_t hear(sound_class_t cls, uint16_t score)
{
    uint16_t scores[SOUND_SCORES] = {0};
    scores[cls] = score;
    s_now += WINDOW_MS;
    return sound_event_core_window(&s_core, SOUND_WINDOW_LISTENING, scores, s_now, s_out);
}

static size_t blind(void)
{
    s_now += WINDOW_MS;
    return sound_event_core_window(&s_core, SOUND_WINDOW_BLIND, NULL, s_now, s_out);
}

static void test_frame_fitness(void)
{
    const uint32_t t = 100000;
    sound_frame_fit_t f = sound_frame_fit(AMBIENT_LISTENER_TO_GATE, t, 0);
    CHECK(f.model && f.alarm);
    /* The head and the wheels blind the model, not the alarm detector. */
    f = sound_frame_fit(AMBIENT_LISTENER_HEAD_MUTED, t, 0);
    CHECK(!f.model && f.alarm);
    f = sound_frame_fit(AMBIENT_LISTENER_TO_GATE, t, t);
    CHECK(!f.model && f.alarm);
    f = sound_frame_fit(AMBIENT_LISTENER_TO_GATE, t, t - SOUND_WHEEL_HANGOVER_MS + 1);
    CHECK(!f.model);
    f = sound_frame_fit(AMBIENT_LISTENER_TO_GATE, t, t - SOUND_WHEEL_HANGOVER_MS);
    CHECK(f.model);
    f = sound_frame_fit(AMBIENT_LISTENER_TO_GATE, 100, 0u - 100u); /* across the wrap */
    CHECK(!f.model);
    f = sound_frame_fit(AMBIENT_LISTENER_MUTED, t, 0);
    CHECK(!f.model && !f.alarm);
    f = sound_frame_fit(AMBIENT_LISTENER_READ_FAILED, t, 0);
    CHECK(!f.model && !f.alarm);
}

static void test_a_window_is_fifteen_fit_frames(void)
{
    for (int bad = -1; bad < 15; bad++) {
        sound_window_t w = {0};
        uint32_t t = 0u - 300u; /* the wrap falls inside the window */
        for (int i = 0; i < 15; i++) {
            const sound_window_verdict_t v = sound_window_note(&w, i != bad, t += 64);
            if (i < 14) {
                CHECK(v == SOUND_WINDOW_OPEN);
            } else {
                CHECK(v == (bad < 0 ? SOUND_WINDOW_LISTENING : SOUND_WINDOW_BLIND));
            }
        }
        /* One bad window does not spoil the next. */
        for (int i = 0; i < 15; i++) {
            const sound_window_verdict_t v = sound_window_note(&w, true, t += 64);
            CHECK(v == (i < 14 ? SOUND_WINDOW_OPEN : SOUND_WINDOW_LISTENING));
        }
    }
}

static void test_missing_frames_are_blind(void)
{
    sound_window_t w = {0};
    uint32_t t = 1000;
    for (int i = 0; i < 5; i++) {
        CHECK(sound_window_note(&w, true, t += 64) == SOUND_WINDOW_OPEN);
    }
    CHECK(sound_window_note(&w, true, t += 128) == SOUND_WINDOW_BLIND);
    /* That frame was the first of the next window. */
    for (int i = 0; i < 13; i++) {
        CHECK(sound_window_note(&w, true, t += 64) == SOUND_WINDOW_OPEN);
    }
    CHECK(sound_window_note(&w, true, t += 64 + 20) == SOUND_WINDOW_LISTENING); /* jitter */
    /* An unfit frame after a jump spoils the window it opens. */
    CHECK(sound_window_note(&w, false, t += 640) == SOUND_WINDOW_BLIND);
    for (int i = 0; i < 13; i++) {
        CHECK(sound_window_note(&w, true, t += 64) == SOUND_WINDOW_OPEN);
    }
    CHECK(sound_window_note(&w, true, t += 64) == SOUND_WINDOW_BLIND);
}

static void test_k_of_n(void)
{
    static const struct {
        sound_class_t cls;
        uint16_t thr;
        int k;
    } c[] = {{SOUND_CRASH, 800, 1},    {SOUND_SCREAM, 850, 2},   {SOUND_CRYING, 700, 3},
             {SOUND_LAUGHTER, 700, 2}, {SOUND_CLAPPING, 750, 2}, {SOUND_DOG, 700, 2},
             {SOUND_THUMP, 800, 1}};
    for (size_t i = 0; i < sizeof(c) / sizeof(c[0]); i++) {
        reset(SOUND_MODE_ON, 0);
        for (int w = 0; w < 20; w++) {
            CHECK(hear(c[i].cls, c[i].thr - 1) == 0);
        }
        for (int w = 1; w < c[i].k; w++) {
            CHECK(hear(c[i].cls, c[i].thr) == 0);
        }
        CHECK(hear(c[i].cls, c[i].thr) == 1);
        CHECK(s_out[0].cls == c[i].cls && s_out[0].score == c[i].thr);
        CHECK(s_core.fired[c[i].cls] == 1);
    }
    /* Laughter, 2 of 3: one miss between is allowed, two are not. */
    reset(SOUND_MODE_ON, 0);
    CHECK(hear(SOUND_LAUGHTER, 900) == 0);
    CHECK(hear(SOUND_LAUGHTER, 0) == 0);
    CHECK(hear(SOUND_LAUGHTER, 0) == 0);
    CHECK(hear(SOUND_LAUGHTER, 900) == 0);
    CHECK(hear(SOUND_LAUGHTER, 0) == 0);
    CHECK(hear(SOUND_LAUGHTER, 900) == 1);
    /* The dog's four windows hold what laughter's three have dropped. */
    reset(SOUND_MODE_ON, 0);
    CHECK(hear(SOUND_DOG, 900) == 0);
    CHECK(hear(SOUND_DOG, 0) == 0);
    CHECK(hear(SOUND_DOG, 0) == 0);
    CHECK(hear(SOUND_DOG, 900) == 1);
}

static void test_blind_windows_neither_fire_nor_count(void)
{
    reset(SOUND_MODE_ON, 0);
    CHECK(hear(SOUND_LAUGHTER, 900) == 0);
    CHECK(blind() == 0 && blind() == 0 && blind() == 0);
    CHECK(hear(SOUND_LAUGHTER, 900) == 1); /* 2 of the last 3 heard windows */
    CHECK(s_core.blind_windows == 3);
    /* But not after a long deafness. */
    reset(SOUND_MODE_ON, 0);
    CHECK(hear(SOUND_LAUGHTER, 900) == 0);
    for (int i = 0; i < 11; i++) {
        CHECK(blind() == 0);
    }
    CHECK(hear(SOUND_LAUGHTER, 900) == 0);
    CHECK(hear(SOUND_LAUGHTER, 900) == 1);
}

static void test_his_own_noise_suppresses_the_window(void)
{
    reset(SOUND_MODE_ON, 0);
    uint16_t scores[SOUND_SCORES] = {[SOUND_CRASH] = 1000, [SOUND_SELF] = SOUND_SELF_THRESHOLD};
    CHECK(sound_event_core_window(&s_core, SOUND_WINDOW_LISTENING, scores, 1000, s_out) == 0);
    CHECK(s_core.self_windows == 1 && !sound_event_core_wheels_held(&s_core, 1000));
    scores[SOUND_SELF] = SOUND_SELF_THRESHOLD - 1;
    CHECK(sound_event_core_window(&s_core, SOUND_WINDOW_LISTENING, scores, 2000, s_out) == 1);
}

static void test_cooldown(void)
{
    /* A crash heard in every window fires once in 30 s, also over the wrap. */
    static const uint32_t starts[] = {0, 0u - 10000u};
    for (int i = 0; i < 2; i++) {
        reset(SOUND_MODE_ON, starts[i]);
        CHECK(hear(SOUND_CRASH, 900) == 1);
        const uint32_t first = s_now;
        while (s_now + WINDOW_MS - first < 30000) {
            CHECK(hear(SOUND_CRASH, 900) == 0);
        }
        CHECK(hear(SOUND_CRASH, 900) == 1);
    }
    /* The end of a cooldown reports nothing by itself: the sound must be there. */
    reset(SOUND_MODE_ON, 0);
    CHECK(hear(SOUND_LAUGHTER, 900) == 0 && hear(SOUND_LAUGHTER, 900) == 1);
    const uint32_t fired = s_now;
    while (s_now + WINDOW_MS - fired < 120000) {
        CHECK(hear(SOUND_LAUGHTER, 900) == 0);
    }
    CHECK(hear(SOUND_LAUGHTER, 0) == 0);
    CHECK(hear(SOUND_LAUGHTER, 900) == 1);
}

static void test_what_each_class_may_do(void)
{
    static const struct {
        sound_class_t cls;
        uint32_t acts;
        bool wheels, speech, drive;
    } c[] = {
        {SOUND_CRASH, SOUND_ACT_HOLD_WHEELS, true, false, false},
        {SOUND_SCREAM, SOUND_ACT_HOLD_WHEELS | SOUND_ACT_QUIET, true, true, false},
        {SOUND_CRYING, SOUND_ACT_QUIET | SOUND_ACT_NO_DRIVE, false, true, true},
        {SOUND_LAUGHTER, SOUND_ACT_WAKE, false, false, false},
        {SOUND_CLAPPING, SOUND_ACT_WAKE, false, false, false},
        {SOUND_DOG, 0, false, false, false},
        {SOUND_THUMP, 0, false, false, false},
    };
    for (int mode = SOUND_MODE_OFF; mode <= SOUND_MODE_ON; mode++) {
        for (size_t i = 0; i < sizeof(c) / sizeof(c[0]); i++) {
            reset((sound_mode_t)mode, 0u - 2000u);
            size_t n = 0;
            for (int w = 0; w < 3 && n == 0; w++) {
                n = hear(c[i].cls, 1000);
            }
            const bool on = mode == SOUND_MODE_ON;
            CHECK(n == (mode == SOUND_MODE_OFF ? 0u : 1u));
            CHECK(n == 0 || s_out[0].acts == (on ? c[i].acts : 0u));
            CHECK(sound_event_core_wheels_held(&s_core, s_now) == (on && c[i].wheels));
            CHECK(sound_event_core_speech_withheld(&s_core, s_now) == (on && c[i].speech));
            CHECK(sound_event_core_drive_withheld(&s_core, s_now) == (on && c[i].drive));
            /* ... and for how long. */
            const uint32_t hold = s_now + SOUND_CRASH_HOLD_MS;
            CHECK(sound_event_core_wheels_held(&s_core, hold - 1) == (on && c[i].wheels));
            CHECK(!sound_event_core_wheels_held(&s_core, hold));
            const uint32_t quiet = s_now + 300000u;
            CHECK(sound_event_core_speech_withheld(&s_core, quiet - 1) == (on && c[i].speech));
            CHECK(!sound_event_core_speech_withheld(&s_core, quiet));
            CHECK(sound_event_core_drive_withheld(&s_core, quiet - 1) == (on && c[i].drive));
            CHECK(!sound_event_core_drive_withheld(&s_core, quiet));
        }
    }
}

static void test_alarm_ignores_the_mode(void)
{
    for (int mode = SOUND_MODE_OFF; mode <= SOUND_MODE_ON; mode++) {
        reset((sound_mode_t)mode, 0);
        CHECK(!sound_event_core_wheels_held(&s_core, 1000));
        sound_event_core_alarm(&s_core, ALARM_EDGE_STARTED, 1000);
        CHECK(sound_event_core_wheels_held(&s_core, 1000 + SOUND_ALARM_HOLD_MS - 1));
        CHECK(!sound_event_core_wheels_held(&s_core, 1000 + SOUND_ALARM_HOLD_MS));
        sound_event_core_alarm(&s_core, ALARM_EDGE_PULSE, 5000);
        CHECK(sound_event_core_wheels_held(&s_core, 5000 + SOUND_ALARM_HOLD_MS - 1));
        /* Turning the flag off does not let go. */
        sound_event_core_set_mode(&s_core, SOUND_MODE_ON);
        sound_event_core_set_mode(&s_core, SOUND_MODE_OFF);
        CHECK(sound_event_core_wheels_held(&s_core, 5001));
        /* Quiet for the whole episode, long after the wheels are free. */
        CHECK(sound_event_core_speech_withheld(&s_core, 60000));
        sound_event_core_alarm(&s_core, ALARM_EDGE_NONE, 64000);
        CHECK(sound_event_core_speech_withheld(&s_core, 64000));
        sound_event_core_alarm(&s_core, ALARM_EDGE_ENDED, 65000);
        CHECK(!sound_event_core_speech_withheld(&s_core, 65000));
        CHECK(!sound_event_core_drive_withheld(&s_core, 5001));
    }
}

static void test_leaving_on_releases_the_models_holds(void)
{
    reset(SOUND_MODE_ON, 0);
    hear(SOUND_SCREAM, 1000);
    CHECK(hear(SOUND_SCREAM, 1000) == 1);
    CHECK(sound_event_core_wheels_held(&s_core, s_now));
    sound_event_core_set_mode(&s_core, SOUND_MODE_SHADOW);
    CHECK(!sound_event_core_wheels_held(&s_core, s_now));
    CHECK(!sound_event_core_speech_withheld(&s_core, s_now));
}

static void test_a_score_from_shadow_does_not_count_once_on(void)
{
    reset(SOUND_MODE_SHADOW, 0);
    CHECK(hear(SOUND_LAUGHTER, 900) == 0);
    sound_event_core_set_mode(&s_core, SOUND_MODE_ON);
    CHECK(hear(SOUND_LAUGHTER, 900) == 0);
    CHECK(hear(SOUND_LAUGHTER, 900) == 1);
}

static void test_a_flag_only_tightens_the_classes_that_stop_him(void)
{
    reset(SOUND_MODE_ON, 0);
    CHECK(sound_event_core_set_threshold(&s_core, SOUND_CRASH, 1000) == 800);
    CHECK(sound_event_core_set_threshold(&s_core, SOUND_CRASH, 600) == 600);
    CHECK(sound_event_core_set_threshold(&s_core, SOUND_SCREAM, 900) == 850);
    CHECK(sound_event_core_set_threshold(&s_core, SOUND_LAUGHTER, 900) == 900);
    CHECK(sound_event_core_set_threshold(&s_core, SOUND_LAUGHTER, 5000) == 1000);
    CHECK(sound_event_core_set_threshold(&s_core, SOUND_LAUGHTER, 0) == 1);
    CHECK(sound_event_core_set_threshold(&s_core, SOUND_SELF, 100) == 0);
    CHECK(hear(SOUND_CRASH, 600) == 1);
}

static void test_no_timer_comes_back_after_the_clock_comes_round(void)
{
    reset(SOUND_MODE_ON, 0);
    CHECK(hear(SOUND_CRASH, 900) == 1);
    const uint32_t fired = s_now;
    sound_event_core_tick(&s_core, fired + SOUND_CRASH_HOLD_MS);
    CHECK(!sound_event_core_wheels_held(&s_core, fired)); /* 49.7 days later */
}

static void test_names(void)
{
    CHECK(strcmp(sound_class_name(SOUND_CRASH), "crash") == 0);
    CHECK(strcmp(sound_class_name(SOUND_THUMP), "thump") == 0);
    CHECK(strcmp(sound_class_name(SOUND_SELF), "self") == 0);
    CHECK(strcmp(sound_class_name(SOUND_SCORES), "?") == 0);
}

int main(void)
{
    test_frame_fitness();
    test_a_window_is_fifteen_fit_frames();
    test_missing_frames_are_blind();
    test_k_of_n();
    test_blind_windows_neither_fire_nor_count();
    test_his_own_noise_suppresses_the_window();
    test_cooldown();
    test_what_each_class_may_do();
    test_alarm_ignores_the_mode();
    test_leaving_on_releases_the_models_holds();
    test_a_score_from_shadow_does_not_count_once_on();
    test_a_flag_only_tightens_the_classes_that_stop_him();
    test_no_timer_comes_back_after_the_clock_comes_round();
    test_names();
    printf("sound_event_core: all tests passed\n");
    return 0;
}
