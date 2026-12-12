/**
 * @file test_ambient_listener_core.c
 * @brief Host tests for the listener's per-frame decisions (issue #981).
 *
 * ambient_listener_task() decides, for every 64 ms frame, whether it is the
 * robot's own noise, which counter a muted frame goes to, whether the pre-roll
 * keeps it, and whether sustained speech asks for a hands-free voice turn. On
 * the robot only one of those is ever visible at a time; here each is a few
 * calls against the real pure modules the firmware links (ambient_audio,
 * speech_trigger, voice_preroll), with the clock and the voice-turn request
 * supplied by the test.
 */

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "ambient_audio.h"
#include "ambient_listener_core.h"
#include "speech_trigger.h"
#include "voice_preroll.h"

static int g_failures;

#define ASSERT(cond)                                                 \
    do {                                                             \
        if (!(cond)) {                                               \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            fflush(stdout);                                          \
            g_failures++;                                            \
        }                                                            \
    } while (0)

#define TEST(name)               \
    static void name(void);      \
    static void run_##name(void) \
    {                            \
        printf("%s\n", #name);   \
        fflush(stdout);          \
        reset_modules();         \
        name();                  \
    }                            \
    static void name(void)

#define FRAME AMBIENT_FRAME_SAMPLES
#define FRAME_MS 64u
#define RATE 16000.0
#define PI 3.14159265358979

static ambient_listener_core_t s_core;

static void reset_modules(void)
{
    ambient_audio_init();
    speech_trigger_init();
    ambient_listener_core_init(&s_core);
}

/* ---- PCM ---- */

/** Voiced speech stand-in (as test_speech_trigger.c): harmonics of 140 Hz
 *  under a three-formant envelope, phase-continuous through @p offset. */
static void voiced(int16_t *f, size_t n, size_t offset, double amp)
{
    const double f0 = 140.0;
    const double formants[3] = {500.0, 1500.0, 2500.0};
    const int harmonics = (int)(4000.0 / f0);
    for (size_t i = 0; i < n; ++i) {
        const double t = (double)(offset + i) / RATE;
        double s = 0.0;
        for (int h = 1; h <= harmonics; ++h) {
            const double fh = f0 * h;
            double g = 0.02;
            for (int k = 0; k < 3; ++k) {
                const double d = (fh - formants[k]) / 200.0;
                g += exp(-0.5 * d * d) / (double)(k + 1);
            }
            s += g * sin(2.0 * PI * fh * t);
        }
        f[i] = (int16_t)(amp * s);
    }
}

/** Quiet broadband room tone (xorshift32). */
static uint32_t s_rng = 2463534242u;
static void room(int16_t *f, size_t n)
{
    for (size_t i = 0; i < n; ++i) {
        s_rng ^= s_rng << 13;
        s_rng ^= s_rng >> 17;
        s_rng ^= s_rng << 5;
        f[i] = (int16_t)((int)(s_rng % 41u) - 20);
    }
}

static int16_t s_pcm[FRAME];

/* ---- Frame helpers ---- */

static ambient_listener_frame_in_t quiet_frame(uint32_t t)
{
    const ambient_listener_frame_in_t in = {
        .now_ms = t,
        .read_ok = true,
        .playback_active = false,
        .cue_active = false,
        .servo_last_move_ms = 0,
    };
    return in;
}

/** One whole frame the way the firmware runs it, with no VAD. */
static ambient_listener_verdict_t run_frame(const ambient_listener_frame_in_t *in, bool *speech)
{
    const ambient_listener_verdict_t v =
        ambient_listener_core_screen(&s_core, in, s_pcm, FRAME, NULL);
    if (v == AMBIENT_LISTENER_TO_GATE) {
        const ambient_listener_heard_t h =
            ambient_listener_core_hear(&s_core, s_pcm, FRAME, NULL, in->now_ms);
        if (speech) {
            *speech = h.speech;
        }
    }
    return v;
}

/* ---- Request stand-in ---- */

static int s_requests;
static esp_err_t s_reply = ESP_OK;

static esp_err_t fake_request(void *ctx)
{
    (void)ctx;
    s_requests++;
    return s_reply;
}

static ambient_listener_vad_in_t eligible(uint32_t t)
{
    const ambient_listener_vad_in_t in = {
        .now_ms = t,
        .speech = true,
        .vad_enabled = true,
        .voice_busy = false,
        .playback_active = false,
        .in_conversation = false,
        .gate_open = true,
    };
    return in;
}

static ambient_listener_vad_t vad(const ambient_listener_vad_in_t *in)
{
    return ambient_listener_core_vad(&s_core, in, fake_request, NULL);
}

/* ========================================================================== */
/* Screening                                                                  */
/* ========================================================================== */

TEST(a_quiet_frame_reaches_the_gate)
{
    room(s_pcm, FRAME);
    const ambient_listener_frame_in_t in = quiet_frame(1000);
    ASSERT(run_frame(&in, NULL) == AMBIENT_LISTENER_TO_GATE);
    ASSERT(s_core.frames_accepted == 1);
    ASSERT(s_core.last_accept_ms == 1000);
    ASSERT(s_core.frames_muted == 0 && s_core.frames_head_muted == 0);
    ASSERT(ambient_audio_has_measurement());
}

TEST(playback_mutes_and_its_falling_edge_starts_the_hangover)
{
    room(s_pcm, FRAME);
    ambient_listener_frame_in_t in = quiet_frame(1000);
    in.playback_active = true;
    ASSERT(run_frame(&in, NULL) == AMBIENT_LISTENER_MUTED);
    ASSERT(s_core.frames_muted == 1);

    /* Playback ends: the anchor is this frame's stamp, so the hangover mutes
     * frames for AMBIENT_PLAYBACK_HANGOVER_MS_DEFAULT after it. */
    in = quiet_frame(1064);
    ASSERT(run_frame(&in, NULL) == AMBIENT_LISTENER_MUTED);
    ASSERT(s_core.last_playback_end_ms == 1064);
    in = quiet_frame(1064 + AMBIENT_PLAYBACK_HANGOVER_MS_DEFAULT - 1);
    ASSERT(run_frame(&in, NULL) == AMBIENT_LISTENER_MUTED);
    in = quiet_frame(1064 + AMBIENT_PLAYBACK_HANGOVER_MS_DEFAULT);
    ASSERT(run_frame(&in, NULL) == AMBIENT_LISTENER_TO_GATE);
    ASSERT(s_core.frames_muted == 3);
    ASSERT(s_core.frames_accepted == 1);
}

TEST(the_boot_anchors_read_as_time_zero)
{
    /* The anchors start at 0, i.e. at boot: a frame inside the first hangover
     * after boot is muted, one past it measured. The listener starts seconds
     * after boot, so on the robot its first frame is always past it. */
    room(s_pcm, FRAME);
    ambient_listener_frame_in_t in = quiet_frame(AMBIENT_PLAYBACK_HANGOVER_MS_DEFAULT - 1);
    ASSERT(run_frame(&in, NULL) == AMBIENT_LISTENER_MUTED);
    in = quiet_frame(AMBIENT_PLAYBACK_HANGOVER_MS_DEFAULT);
    ASSERT(run_frame(&in, NULL) == AMBIENT_LISTENER_TO_GATE);
}

TEST(the_cue_mutes_with_its_own_hangover)
{
    room(s_pcm, FRAME);
    ambient_listener_frame_in_t in = quiet_frame(5000);
    in.cue_active = true;
    ASSERT(run_frame(&in, NULL) == AMBIENT_LISTENER_MUTED);
    ASSERT(s_core.last_cue_ms == 5000);
    in = quiet_frame(5000 + AMBIENT_CUE_HANGOVER_MS_DEFAULT - 1);
    ASSERT(run_frame(&in, NULL) == AMBIENT_LISTENER_MUTED);
    in = quiet_frame(5000 + AMBIENT_CUE_HANGOVER_MS_DEFAULT);
    ASSERT(run_frame(&in, NULL) == AMBIENT_LISTENER_TO_GATE);
    ASSERT(s_core.frames_muted == 2 && s_core.frames_head_muted == 0);
}

TEST(a_head_move_alone_counts_as_head_muted)
{
    room(s_pcm, FRAME);
    ambient_listener_frame_in_t in = quiet_frame(9000);
    in.servo_last_move_ms = 8900;
    ASSERT(run_frame(&in, NULL) == AMBIENT_LISTENER_HEAD_MUTED);
    ASSERT(s_core.frames_head_muted == 1 && s_core.frames_muted == 0);

    in.now_ms = 8900 + AMBIENT_SERVO_HANGOVER_MS_DEFAULT;
    ASSERT(run_frame(&in, NULL) == AMBIENT_LISTENER_TO_GATE);
}

TEST(playback_and_a_head_move_count_once_as_playback)
{
    room(s_pcm, FRAME);
    ambient_listener_frame_in_t in = quiet_frame(9000);
    in.servo_last_move_ms = 8900;
    in.playback_active = true;
    ASSERT(run_frame(&in, NULL) == AMBIENT_LISTENER_MUTED);
    ASSERT(s_core.frames_muted == 1 && s_core.frames_head_muted == 0);
}

TEST(a_failed_read_reaches_neither_gate_nor_counter_but_moves_the_cue_anchor)
{
    ambient_listener_frame_in_t in = quiet_frame(7000);
    in.read_ok = false;
    in.cue_active = true;
    ASSERT(ambient_listener_core_screen(&s_core, &in, NULL, 0, NULL) ==
           AMBIENT_LISTENER_READ_FAILED);
    ASSERT(s_core.frames_accepted == 0 && s_core.frames_muted == 0 &&
           s_core.frames_head_muted == 0);
    ASSERT(!ambient_audio_has_measurement());
    ASSERT(s_core.last_cue_ms == 7000);
}

TEST(the_hangovers_hold_across_the_uint32_wrap)
{
    room(s_pcm, FRAME);
    ambient_listener_frame_in_t in = quiet_frame(UINT32_MAX - 100u);
    in.playback_active = true;
    ASSERT(run_frame(&in, NULL) == AMBIENT_LISTENER_MUTED);
    in = quiet_frame(UINT32_MAX - 36u);
    ASSERT(run_frame(&in, NULL) == AMBIENT_LISTENER_MUTED); /* edge */
    in = quiet_frame(200u);                                 /* 237 ms after the edge */
    ASSERT(run_frame(&in, NULL) == AMBIENT_LISTENER_MUTED);
    in = quiet_frame(500u);
    ASSERT(run_frame(&in, NULL) == AMBIENT_LISTENER_TO_GATE);
}

/* ========================================================================== */
/* Speech run and pre-roll                                                    */
/* ========================================================================== */

/** Settle the floor on room tone, then speak until the trigger reports speech.
 *  @return the stamp of the first speech frame, 0 if none in 20 frames. */
static uint32_t speak_until_trigger(uint32_t t)
{
    for (int i = 0; i < 40; i++, t += FRAME_MS) {
        room(s_pcm, FRAME);
        const ambient_listener_frame_in_t in = quiet_frame(t);
        run_frame(&in, NULL);
    }
    for (size_t i = 0; i < 20; i++, t += FRAME_MS) {
        voiced(s_pcm, FRAME, i * FRAME, 3000.0);
        const ambient_listener_frame_in_t in = quiet_frame(t);
        bool speech = false;
        run_frame(&in, &speech);
        if (speech) {
            return t;
        }
    }
    return 0;
}

TEST(sustained_speech_reaches_the_trigger)
{
    ASSERT(speak_until_trigger(1000) != 0);
    ASSERT(speech_trigger_run_ms() >= SPEECH_TRIGGER_SUSTAIN_MS_DEFAULT);
    ASSERT(s_core.level_db > ambient_audio_floor_db());
}

TEST(a_muted_frame_breaks_the_speech_run)
{
    const uint32_t t = speak_until_trigger(1000);
    ASSERT(t != 0);
    ASSERT(speech_trigger_run_ms() > 0);
    ambient_listener_frame_in_t in = quiet_frame(t + FRAME_MS);
    in.cue_active = true;
    run_frame(&in, NULL);
    ASSERT(speech_trigger_run_ms() == 0);
}

TEST(a_head_muted_frame_breaks_the_speech_run)
{
    const uint32_t t = speak_until_trigger(1000);
    ASSERT(t != 0);
    ambient_listener_frame_in_t in = quiet_frame(t + FRAME_MS);
    in.servo_last_move_ms = t;
    ASSERT(run_frame(&in, NULL) == AMBIENT_LISTENER_HEAD_MUTED);
    ASSERT(speech_trigger_run_ms() == 0);
}

TEST(a_failed_read_breaks_the_speech_run)
{
    const uint32_t t = speak_until_trigger(1000);
    ASSERT(t != 0);
    ambient_listener_frame_in_t in = quiet_frame(t + FRAME_MS);
    in.read_ok = false;
    ambient_listener_core_screen(&s_core, &in, NULL, 0, NULL);
    ASSERT(speech_trigger_run_ms() == 0);
}

TEST(a_precomputed_fingerprint_is_noted_as_given)
{
    room(s_pcm, FRAME);
    ambient_fingerprint_t fp;
    ambient_fingerprint_from_pcm(s_pcm, FRAME, &fp);
    fp.level_db = 77;
    const ambient_listener_frame_in_t in = quiet_frame(1000);
    ASSERT(ambient_listener_core_screen(&s_core, &in, s_pcm, FRAME, NULL) ==
           AMBIENT_LISTENER_TO_GATE);
    const ambient_listener_heard_t h = ambient_listener_core_hear(&s_core, s_pcm, FRAME, &fp, 1000);
    ASSERT(h.level_db == 77 && s_core.level_db == 77);
}

static int16_t s_ring[4 * FRAME];

TEST(the_preroll_keeps_the_playback_verdict_only)
{
    voice_preroll_t rb;
    voice_preroll_init(&rb, s_ring, 4 * FRAME);
    room(s_pcm, FRAME);

    /* A head move mutes the gate but the words under it are kept. */
    ambient_listener_frame_in_t in = quiet_frame(9000);
    in.servo_last_move_ms = 8950;
    ambient_listener_core_screen(&s_core, &in, s_pcm, FRAME, &rb);
    ASSERT(voice_preroll_count(&rb) == FRAME);

    /* The cue keeps the ring and writes silence in its place. */
    in = quiet_frame(9064);
    in.cue_active = true;
    ambient_listener_core_screen(&s_core, &in, s_pcm, FRAME, &rb);
    ASSERT(voice_preroll_count(&rb) == 2 * FRAME);

    /* Playback empties it. */
    in = quiet_frame(9128);
    in.playback_active = true;
    ambient_listener_core_screen(&s_core, &in, s_pcm, FRAME, &rb);
    ASSERT(voice_preroll_count(&rb) == 0);

    /* So does a failed read, a gap in time. (20000 is playback's falling
     * edge, so the frame after its hangover is the one kept.) */
    in = quiet_frame(20000);
    ambient_listener_core_screen(&s_core, &in, s_pcm, FRAME, &rb);
    ASSERT(voice_preroll_count(&rb) == 0);
    in = quiet_frame(20000 + AMBIENT_PLAYBACK_HANGOVER_MS_DEFAULT);
    ambient_listener_core_screen(&s_core, &in, s_pcm, FRAME, &rb);
    ASSERT(voice_preroll_count(&rb) == FRAME);
    in = quiet_frame(20064 + AMBIENT_PLAYBACK_HANGOVER_MS_DEFAULT);
    in.read_ok = false;
    ambient_listener_core_screen(&s_core, &in, s_pcm, 0, &rb);
    ASSERT(voice_preroll_count(&rb) == 0);
}

/* ========================================================================== */
/* VAD auto-trigger                                                           */
/* ========================================================================== */

static void reset_requests(esp_err_t reply)
{
    s_requests = 0;
    s_reply = reply;
}

TEST(no_request_without_speech_vad_or_quiet)
{
    reset_requests(ESP_OK);
    ambient_listener_vad_in_t in = eligible(20000);
    in.speech = false;
    ASSERT(vad(&in).verdict == AMBIENT_LISTENER_VAD_IDLE);
    in = eligible(20000);
    in.vad_enabled = false;
    ASSERT(vad(&in).verdict == AMBIENT_LISTENER_VAD_IDLE);
    in = eligible(20000);
    in.voice_busy = true;
    ASSERT(vad(&in).verdict == AMBIENT_LISTENER_VAD_IDLE);
    in = eligible(20000);
    in.playback_active = true;
    ASSERT(vad(&in).verdict == AMBIENT_LISTENER_VAD_IDLE);
    ASSERT(s_requests == 0);
}

TEST(a_trigger_restarts_the_idle_cooldown_and_resets_the_run)
{
    const uint32_t t = speak_until_trigger(1000);
    ASSERT(t != 0);
    const uint32_t run = speech_trigger_run_ms();
    reset_requests(ESP_OK);

    ambient_listener_vad_in_t in = eligible(t);
    const ambient_listener_vad_t r = vad(&in);
    ASSERT(r.verdict == AMBIENT_LISTENER_VAD_TRIGGERED);
    ASSERT(r.request_err == ESP_OK);
    ASSERT(r.run_ms == run); /* sampled before the reset, for the log line */
    ASSERT(s_requests == 1);
    ASSERT(s_core.last_vad_trigger_ms == t);
    ASSERT(speech_trigger_run_ms() == 0);

    in = eligible(t + AMBIENT_LISTENER_VAD_IDLE_COOLDOWN_MS - 1);
    ASSERT(vad(&in).verdict == AMBIENT_LISTENER_VAD_COOLDOWN);
    ASSERT(s_requests == 1);
    in = eligible(t + AMBIENT_LISTENER_VAD_IDLE_COOLDOWN_MS);
    ASSERT(vad(&in).verdict == AMBIENT_LISTENER_VAD_TRIGGERED);
    ASSERT(s_requests == 2);
}

TEST(a_conversation_uses_the_shorter_cooldown)
{
    reset_requests(ESP_OK);
    ambient_listener_vad_in_t in = eligible(30000);
    ASSERT(vad(&in).verdict == AMBIENT_LISTENER_VAD_TRIGGERED);
    in = eligible(30000 + AMBIENT_LISTENER_VAD_CONV_COOLDOWN_MS - 1);
    in.in_conversation = true;
    ASSERT(vad(&in).verdict == AMBIENT_LISTENER_VAD_COOLDOWN);
    in.now_ms = 30000 + AMBIENT_LISTENER_VAD_CONV_COOLDOWN_MS;
    ASSERT(vad(&in).verdict == AMBIENT_LISTENER_VAD_TRIGGERED);
    ASSERT(s_requests == 2);
}

TEST(the_first_trigger_needs_no_cooldown)
{
    /* last_vad_trigger_ms 0 means never: speech 2 s after boot asks at once. */
    reset_requests(ESP_OK);
    ambient_listener_vad_in_t in = eligible(2000);
    ASSERT(vad(&in).verdict == AMBIENT_LISTENER_VAD_TRIGGERED);
}

TEST(a_budget_refusal_counts_as_a_trigger_for_the_cooldown)
{
    const uint32_t t = speak_until_trigger(1000);
    ASSERT(t != 0);
    reset_requests(ESP_ERR_NOT_ALLOWED);
    ambient_listener_vad_in_t in = eligible(t);
    const ambient_listener_vad_t r = vad(&in);
    ASSERT(r.verdict == AMBIENT_LISTENER_VAD_RATIONED);
    ASSERT(r.request_err == ESP_ERR_NOT_ALLOWED);
    ASSERT(s_core.last_vad_trigger_ms == t);
    ASSERT(speech_trigger_run_ms() == 0);
    in = eligible(t + FRAME_MS);
    ASSERT(vad(&in).verdict == AMBIENT_LISTENER_VAD_COOLDOWN);
    ASSERT(s_requests == 1);
}

TEST(another_error_changes_nothing_and_asks_again)
{
    const uint32_t t = speak_until_trigger(1000);
    ASSERT(t != 0);
    const uint32_t run = speech_trigger_run_ms();
    reset_requests(ESP_ERR_NO_MEM);
    ambient_listener_vad_in_t in = eligible(t);
    const ambient_listener_vad_t r = vad(&in);
    ASSERT(r.verdict == AMBIENT_LISTENER_VAD_FAILED);
    ASSERT(r.request_err == ESP_ERR_NO_MEM);
    ASSERT(s_core.last_vad_trigger_ms == 0);
    ASSERT(speech_trigger_run_ms() == run);
    in = eligible(t + FRAME_MS);
    ASSERT(vad(&in).verdict == AMBIENT_LISTENER_VAD_FAILED);
    ASSERT(s_requests == 2);
}

TEST(the_cooldown_holds_across_the_uint32_wrap)
{
    reset_requests(ESP_OK);
    ambient_listener_vad_in_t in = eligible(UINT32_MAX - 1000u);
    ASSERT(vad(&in).verdict == AMBIENT_LISTENER_VAD_TRIGGERED);
    in = eligible(5000u); /* 6001 ms later */
    ASSERT(vad(&in).verdict == AMBIENT_LISTENER_VAD_COOLDOWN);
    in = eligible(9001u); /* 10002 ms later */
    ASSERT(vad(&in).verdict == AMBIENT_LISTENER_VAD_TRIGGERED);
}

/* ========================================================================== */
/* The attended window (#1353)                                                */
/* ========================================================================== */

TEST(a_closed_window_asks_for_no_turn)
{
    /* Outside the attended window voice_turn_request_vad() is refused with
     * ESP_ERR_INVALID_STATE, after gemini_gate_refuse_early() has counted a
     * denial. Asked on every speech frame, that is ~15 denials a second while
     * someone talks to an unattended robot. The listener must not ask. */
    const uint32_t t = speak_until_trigger(1000);
    ASSERT(t != 0);
    reset_requests(ESP_ERR_INVALID_STATE);
    ambient_listener_vad_in_t in = eligible(t);
    in.gate_open = false;
    const ambient_listener_vad_t r = vad(&in);
    ASSERT(r.verdict == AMBIENT_LISTENER_VAD_GATE_CLOSED);
    ASSERT(s_requests == 0);

    /* A second of continued speech: still nothing asked. */
    for (uint32_t i = 1; i <= 15; i++) {
        in = eligible(t + i * FRAME_MS);
        in.gate_open = false;
        vad(&in);
    }
    ASSERT(s_requests == 0);
}

TEST(a_closed_window_restarts_the_cooldown_and_resets_the_run)
{
    const uint32_t t = speak_until_trigger(1000);
    ASSERT(t != 0);
    reset_requests(ESP_OK);
    ambient_listener_vad_in_t in = eligible(t);
    in.gate_open = false;
    vad(&in);
    ASSERT(s_core.last_vad_trigger_ms == t);
    ASSERT(speech_trigger_run_ms() == 0);

    /* Inside the cooldown: not even the gate is consulted. */
    in = eligible(t + FRAME_MS);
    in.gate_open = false;
    ASSERT(vad(&in).verdict == AMBIENT_LISTENER_VAD_COOLDOWN);

    /* The window reopens (a console line): the next speech after the
     * cooldown asks. */
    in = eligible(t + AMBIENT_LISTENER_VAD_IDLE_COOLDOWN_MS);
    ASSERT(vad(&in).verdict == AMBIENT_LISTENER_VAD_TRIGGERED);
    ASSERT(s_requests == 1);
}

TEST(a_closed_window_still_feeds_the_gate_and_the_trigger)
{
    /* ambient_audio and speech_trigger keep running while the window is
     * closed: `mic` tuning and the planner's audio latch read them. The
     * window is an input to the VAD decision only. */
    ASSERT(speak_until_trigger(1000) != 0);
    ASSERT(s_core.frames_accepted > 0);
}

int main(void)
{
    run_a_quiet_frame_reaches_the_gate();
    run_playback_mutes_and_its_falling_edge_starts_the_hangover();
    run_the_boot_anchors_read_as_time_zero();
    run_the_cue_mutes_with_its_own_hangover();
    run_a_head_move_alone_counts_as_head_muted();
    run_playback_and_a_head_move_count_once_as_playback();
    run_a_failed_read_reaches_neither_gate_nor_counter_but_moves_the_cue_anchor();
    run_the_hangovers_hold_across_the_uint32_wrap();
    run_sustained_speech_reaches_the_trigger();
    run_a_muted_frame_breaks_the_speech_run();
    run_a_head_muted_frame_breaks_the_speech_run();
    run_a_failed_read_breaks_the_speech_run();
    run_a_precomputed_fingerprint_is_noted_as_given();
    run_the_preroll_keeps_the_playback_verdict_only();
    run_no_request_without_speech_vad_or_quiet();
    run_a_trigger_restarts_the_idle_cooldown_and_resets_the_run();
    run_a_conversation_uses_the_shorter_cooldown();
    run_the_first_trigger_needs_no_cooldown();
    run_a_budget_refusal_counts_as_a_trigger_for_the_cooldown();
    run_another_error_changes_nothing_and_asks_again();
    run_the_cooldown_holds_across_the_uint32_wrap();
    run_a_closed_window_asks_for_no_turn();
    run_a_closed_window_restarts_the_cooldown_and_resets_the_run();
    run_a_closed_window_still_feeds_the_gate_and_the_trigger();

    if (g_failures) {
        printf("%d failure(s)\n", g_failures);
        return 1;
    }
    printf("all passed\n");
    return 0;
}
