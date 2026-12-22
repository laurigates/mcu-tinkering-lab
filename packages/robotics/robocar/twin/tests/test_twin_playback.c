/**
 * @file test_twin_playback.c
 * @brief The speaker's timing rules (src/twin_playback.h), each against the
 *        firmware line it stands in for.
 *
 * The queue-full case has no scenario: the listener is off and `listen` is
 * refused while he speaks, and the planner's lines are 20 s apart, so nothing
 * in the twin posts four lines inside one fetch.
 */

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "twin_playback.h"

static int s_failures;

#define EXPECT_EQ(want, got)                                                           \
    do {                                                                               \
        const long long w_ = (long long)(want), g_ = (long long)(got);                 \
        if (w_ != g_) {                                                                \
            printf("%s:%d: %s = %lld, want %lld\n", __func__, __LINE__, #got, g_, w_); \
            s_failures++;                                                              \
        }                                                                              \
    } while (0)

static bool s_gate_open = true;
static int s_gate_asked;

static bool gate(const char *who)
{
    s_gate_asked++;
    EXPECT_EQ(0, strcmp(who, "tts"));
    return s_gate_open;
}

static const twin_playback_env_t k_up = {.key = true, .wifi = true, .gate_allows = gate};
static const twin_playback_env_t k_offline = {.key = true, .wifi = false, .gate_allows = gate};

/** 32 characters: 2 s of speech, 1334 ms of streaming. */
#define TWO_SECONDS "abcdefghijklmnopabcdefghijklmnop"
#define TWO_SECONDS_FETCH_MS (TWIN_TTS_TTFB_MS + 1333u)

/* The module's state carries over, so each test starts well after the last. */

static void test_a_line_starts_once_a_second_has_banked(void)
{
    const uint64_t t = 100000;
    twin_playback_report_t r;
    EXPECT_EQ(1, twin_playback_post("[sighs] " TWO_SECONDS));
    EXPECT_EQ(t, twin_playback_due_ms(t));
    twin_playback_step(t, &k_up, &r);
    EXPECT_EQ(TWIN_TTS_OK, r.tts);
    EXPECT_EQ(2062, r.speech_ms);                      /* the space after the tag is a character */
    EXPECT_EQ(t + TWIN_TTS_TTFB_MS + 666, r.start_ms); /* 1000 ms at 1.5x */
    EXPECT_EQ(r.start_ms + r.speech_ms, r.end_ms);
    /* Active from the start of the fetch to 300 ms after the last sample. */
    EXPECT_EQ(1, twin_playback_active(t));
    EXPECT_EQ(1, twin_playback_active(r.end_ms + 299));
    EXPECT_EQ(0, twin_playback_active(r.end_ms + 300));
}

static void test_a_short_line_waits_for_the_whole_fetch(void)
{
    const uint64_t t = 200000;
    twin_playback_report_t r;
    twin_playback_post("ääkköset"); /* 8 characters, 11 bytes */
    twin_playback_step(t, &k_up, &r);
    EXPECT_EQ(500, r.speech_ms);
    EXPECT_EQ(t + TWIN_TTS_TTFB_MS + 333, r.start_ms);
}

static void test_the_next_line_follows_on_while_the_last_drains(void)
{
    const uint64_t t = 300000;
    twin_playback_report_t first, second;
    twin_playback_post(TWO_SECONDS);
    twin_playback_post(TWO_SECONDS);
    twin_playback_step(t, &k_up, &first);
    /* The one task fetches the second only when the first fetch has ended. */
    const uint64_t due = twin_playback_due_ms(t);
    EXPECT_EQ(t + TWO_SECONDS_FETCH_MS, due);
    twin_playback_step(due, &k_up, &second);
    EXPECT_EQ(first.end_ms, second.start_ms); /* no preroll, no gap */
}

static void test_a_full_queue_drops_the_new_line(void)
{
    const uint64_t t = 400000;
    twin_playback_report_t r;
    twin_playback_post(TWO_SECONDS);
    twin_playback_step(t, &k_up, &r); /* in the task, not in the queue */
    EXPECT_EQ(1, twin_playback_post("[horn]"));
    EXPECT_EQ(1, twin_playback_post("[bell]"));
    EXPECT_EQ(0, twin_playback_post("too many"));
    twin_playback_step(twin_playback_due_ms(t), &k_up, &r);
    EXPECT_EQ(SOUND_CLIP_HORN, r.clip);
    twin_playback_step(twin_playback_due_ms(t), &k_up, &r);
    EXPECT_EQ(SOUND_CLIP_BELL, r.clip);
    EXPECT_EQ(UINT64_MAX == twin_playback_due_ms(t), 1);
}

static void test_a_line_is_dropped_offline_but_its_clip_plays(void)
{
    const uint64_t t = 500000;
    twin_playback_report_t r;
    s_gate_asked = 0;
    twin_playback_post("[horn] Pardon me.");
    twin_playback_step(t, &k_offline, &r);
    EXPECT_EQ(TWIN_TTS_NO_LINK, r.tts);
    EXPECT_EQ(0, r.speech_ms);
    EXPECT_EQ(t, r.start_ms);
    EXPECT_EQ(t + 900, r.end_ms); /* main/sounds/horn.pcm */
    twin_playback_post("Pardon me.");
    twin_playback_step(t + 5000, &k_offline, &r);
    EXPECT_EQ(0, r.plays);
    EXPECT_EQ(0, twin_playback_active(t + 5000));
    EXPECT_EQ(0, s_gate_asked); /* speak() returns before gemini_http_post() */
}

static void test_a_closed_window_refuses_the_words(void)
{
    const uint64_t t = 600000;
    twin_playback_report_t r;
    s_gate_open = false;
    twin_playback_post(TWO_SECONDS);
    twin_playback_step(t, &k_up, &r);
    s_gate_open = true;
    EXPECT_EQ(TWIN_TTS_GATED, r.tts);
    EXPECT_EQ(0, r.plays);
    EXPECT_EQ(0, twin_playback_active(t));
}

static void test_a_reflex_clip_waits_for_the_poll_and_for_queued_lines(void)
{
    const uint64_t t = 700000;
    twin_playback_report_t r;
    twin_playback_post(TWO_SECONDS);
    twin_playback_step(t, &k_up, &r);
    const uint64_t free_ms = t + TWO_SECONDS_FETCH_MS;
    /* Requested during a fetch: one full wait after the task is idle again. */
    twin_playback_request_clip(SOUND_CLIP_HORN, t + 10);
    EXPECT_EQ(free_ms + 50, twin_playback_due_ms(t + 10));
    /* A line posted meanwhile goes first. */
    twin_playback_post(TWO_SECONDS);
    EXPECT_EQ(free_ms, twin_playback_due_ms(t + 10));
    twin_playback_step(free_ms, &k_up, &r);
    EXPECT_EQ(0, r.reflex);
    const uint64_t due = twin_playback_due_ms(free_ms);
    EXPECT_EQ(free_ms + TWO_SECONDS_FETCH_MS + 50, due);
    twin_playback_step(due, &k_up, &r);
    EXPECT_EQ(1, r.reflex);
    EXPECT_EQ(TWIN_TTS_NO_WORDS, r.tts);
    EXPECT_EQ(UINT64_MAX == twin_playback_due_ms(due), 1);
    /* Idle: taken at the end of the 50 ms wait it was requested in. */
    twin_playback_request_clip(SOUND_CLIP_HORN, due + 1010);
    EXPECT_EQ(due + 1050, twin_playback_due_ms(due + 1010));
    twin_playback_step(due + 1050, &k_up, &r);
}

int main(void)
{
    test_a_line_starts_once_a_second_has_banked();
    test_a_short_line_waits_for_the_whole_fetch();
    test_the_next_line_follows_on_while_the_last_drains();
    test_a_full_queue_drops_the_new_line();
    test_a_line_is_dropped_offline_but_its_clip_plays();
    test_a_closed_window_refuses_the_words();
    test_a_reflex_clip_waits_for_the_poll_and_for_queued_lines();
    if (s_failures == 0) {
        printf("twin_playback OK\n");
    }
    return s_failures == 0 ? 0 : 1;
}
