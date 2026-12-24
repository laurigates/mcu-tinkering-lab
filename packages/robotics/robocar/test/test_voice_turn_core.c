/**
 * @file test_voice_turn_core.c
 * @brief Host tests for a voice turn's decisions and bookkeeping (issue #981).
 *
 * voice_turn.c used to make these inline, between a microphone, a beep and an
 * HTTPS post, where a bench shows one at a time and never the counters behind
 * them: a rationed hands-free request counted as refused while an offline one
 * is not, an ignored reply consuming the audio latch, an answer opening the
 * follow-up window and waking the planner. Each case here runs against the
 * real pure modules the firmware links, so what is tested is what the robot
 * and the behaviour twin run.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ambient_audio.h"
#include "attention_core.h"
#include "dialogue_style.h"
#include "plan_activity.h"
#include "speech_budget.h"
#include "voice_budget.h"
#include "voice_history.h"
#include "voice_turn_core.h"

static int g_failures;

#define ASSERT(cond)                                                 \
    do {                                                             \
        if (!(cond)) {                                               \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            fflush(stdout);                                          \
            g_failures++;                                            \
        }                                                            \
    } while (0)

#define RATE_HZ 16000u

static void reset_modules(void)
{
    voice_budget_init();
    voice_history_reset();
    ambient_audio_init();
    speech_budget_init();
    dialogue_style_reset_recent();
    attention_init();
    plan_activity_init(15000);
}

#define TEST(name)               \
    static void name(void);      \
    static void run_##name(void) \
    {                            \
        printf("- %s\n", #name); \
        reset_modules();         \
        name();                  \
    }                            \
    static void name(void)

/* ---- helpers --------------------------------------------------------------- */

static int g_gate_calls;
/* The gate callback type takes void *ctx. */
// cppcheck-suppress constParameterCallback
static bool gate_refuses(void *ctx)
{
    g_gate_calls++;
    return *(const bool *)ctx;
}

static voice_turn_enqueue_in_t ready_request(bool vad, bool *refuse)
{
    g_gate_calls = 0;
    const voice_turn_enqueue_in_t in = {
        .window_ms = 4000,
        .sample_rate_hz = RATE_HZ,
        .vad = vad,
        .mic_ready = true,
        .playback_active = false,
        .link_up = true,
        .gate_refused = gate_refuses,
        .gate_ctx = refuse,
    };
    return in;
}

/** One measurable frame, so ambient_audio_novel() is true until mark_spoken(). */
static void arm_audio_latch(uint32_t now)
{
    static int16_t pcm[AMBIENT_FRAME_SAMPLES];
    for (size_t i = 0; i < AMBIENT_FRAME_SAMPLES; i++) {
        pcm[i] = (int16_t)(((int)((i * 7919u) % 2001u) - 1000) * 8);
    }
    ambient_fingerprint_t afp;
    ambient_fingerprint_from_pcm(pcm, AMBIENT_FRAME_SAMPLES, &afp);
    ambient_audio_note(&afp, now);
}

static void use_up_ration(uint32_t now)
{
    uint8_t max = 0;
    voice_budget_get_ration(&max, NULL);
    for (uint8_t i = 0; i < max; i++) {
        voice_budget_note_request(now, true);
    }
}

/** Whether the planner's next should_call() sees an external wake ('W'). */
static bool planner_was_woken(void)
{
    const plan_evidence_t ev = {0};
    (void)plan_activity_should_call(&ev, 1000);
    return strchr(plan_activity_verdict(), 'W') != NULL;
}

static int g_ctx_calls;
static context_kind_t g_ctx_kind;
static char g_ctx_text[256];
static void record_context(context_kind_t kind, const char *text)
{
    g_ctx_calls++;
    g_ctx_kind = kind;
    snprintf(g_ctx_text, sizeof(g_ctx_text), "%s", text);
}

/* ---- enqueue ----------------------------------------------------------------- */

TEST(test_enqueue_accepts_a_ready_request)
{
    bool refuse = false;
    const voice_turn_enqueue_in_t in = ready_request(false, &refuse);
    ASSERT(voice_turn_core_enqueue(&in, 1000) == VOICE_TURN_ENQ_OK);
    ASSERT(g_gate_calls == 1);
}

TEST(test_enqueue_checks_in_firmware_order_and_asks_the_gate_last)
{
    bool refuse = true;
    voice_turn_enqueue_in_t in = ready_request(true, &refuse);

    in.window_ms = 3600000u; /* an hour: clip sizing refuses it */
    in.mic_ready = false;
    ASSERT(voice_turn_core_enqueue(&in, 1000) == VOICE_TURN_ENQ_BAD_WINDOW);
    in.window_ms = 4000;
    ASSERT(voice_turn_core_enqueue(&in, 1000) == VOICE_TURN_ENQ_MIC_NOT_READY);
    in.mic_ready = true;
    in.playback_active = true;
    in.link_up = false;
    ASSERT(voice_turn_core_enqueue(&in, 1000) == VOICE_TURN_ENQ_SPEAKING);
    in.playback_active = false;
    ASSERT(voice_turn_core_enqueue(&in, 1000) == VOICE_TURN_ENQ_NO_LINK);
    /* The gate logs and counts a refusal: never asked about a turn already
     * refused for another reason. */
    ASSERT(g_gate_calls == 0);
    in.link_up = true;
    ASSERT(voice_turn_core_enqueue(&in, 1000) == VOICE_TURN_ENQ_GATED);
    ASSERT(g_gate_calls == 1);
}

TEST(test_a_rationed_hands_free_request_is_counted_as_refused)
{
    bool refuse = false;
    use_up_ration(1000);
    const voice_turn_enqueue_in_t in = ready_request(true, &refuse);
    ASSERT(voice_turn_core_enqueue(&in, 1000) == VOICE_TURN_ENQ_RATIONED);
    ASSERT(voice_budget_refused() == 1);
    /* `listen` is exempt from the ration. */
    const voice_turn_enqueue_in_t listen = ready_request(false, &refuse);
    ASSERT(voice_turn_core_enqueue(&listen, 1000) == VOICE_TURN_ENQ_OK);
}

TEST(test_offline_gated_and_ceiling_refusals_are_not_counted_as_rationed)
{
    bool refuse = false;
    use_up_ration(1000);
    voice_turn_enqueue_in_t in = ready_request(true, &refuse);
    in.link_up = false;
    ASSERT(voice_turn_core_enqueue(&in, 1000) == VOICE_TURN_ENQ_NO_LINK);
    in.link_up = true;
    refuse = true;
    ASSERT(voice_turn_core_enqueue(&in, 1000) == VOICE_TURN_ENQ_GATED);
    ASSERT(voice_budget_refused() == 0);

    /* `in` reads refuse through a pointer. */
    // cppcheck-suppress redundantAssignment
    refuse = false;
    voice_budget_configure_ceiling(voice_budget_requests());
    ASSERT(voice_turn_core_enqueue(&in, 1000) == VOICE_TURN_ENQ_CEILING);
    const voice_turn_enqueue_in_t listen = ready_request(false, &refuse);
    ASSERT(voice_turn_core_enqueue(&listen, 1000) == VOICE_TURN_ENQ_CEILING);
    ASSERT(voice_budget_refused() == 0);
}

TEST(test_a_null_gate_never_refuses)
{
    bool refuse = false;
    voice_turn_enqueue_in_t in = ready_request(false, &refuse);
    in.gate_refused = NULL;
    ASSERT(voice_turn_core_enqueue(&in, 1000) == VOICE_TURN_ENQ_OK);
}

/* ---- start ------------------------------------------------------------------- */

TEST(test_start_checks_link_then_gate_then_budget)
{
    bool refuse = true;
    g_gate_calls = 0;
    ASSERT(voice_turn_core_start(false, gate_refuses, &refuse, true, 1000) ==
           VOICE_TURN_START_NO_LINK);
    ASSERT(g_gate_calls == 0);
    ASSERT(voice_turn_core_start(true, gate_refuses, &refuse, true, 1000) ==
           VOICE_TURN_START_GATED);
    ASSERT(g_gate_calls == 1);
    refuse = false;
    ASSERT(voice_turn_core_start(true, gate_refuses, &refuse, true, 1000) == VOICE_TURN_START_OK);

    use_up_ration(1000);
    ASSERT(voice_turn_core_start(true, gate_refuses, &refuse, true, 1000) ==
           VOICE_TURN_START_RATIONED);
    /* A refusal at start is not counted: it was counted, if at all, at enqueue. */
    ASSERT(voice_budget_refused() == 0);
    ASSERT(voice_turn_core_start(true, NULL, NULL, false, 1000) == VOICE_TURN_START_OK);
    voice_budget_configure_ceiling(voice_budget_requests());
    ASSERT(voice_turn_core_start(true, NULL, NULL, false, 1000) == VOICE_TURN_START_CEILING);
}

/* ---- the task ---------------------------------------------------------------- */

TEST(test_task_counts_turns_and_is_busy_between_begin_and_end)
{
    voice_turn_core_t core = {0};
    voice_turn_core_task_begin(&core, 1000);
    ASSERT(core.turns_started == 1);
    ASSERT(core.busy);
    ASSERT(attention_state(1000) == ATTENTION_ENGAGED);
    ASSERT(!voice_turn_core_task_end(&core, 2000));
    ASSERT(!core.busy);
    ASSERT(!planner_was_woken()); /* unanswered: the planner is not woken */
    uint32_t sessions = 0;
    attention_stats(&sessions, NULL);
    ASSERT(sessions == 1);
}

TEST(test_an_answered_turn_wakes_the_planner)
{
    voice_turn_core_t core = {0};
    voice_turn_core_task_begin(&core, 1000);
    voice_turn_core_spoken("Hei vaan.", 1500, NULL);
    ASSERT(voice_turn_core_task_end(&core, 2000));
    ASSERT(planner_was_woken());
    ASSERT(!core.busy);
}

TEST(test_turn_count_wraps)
{
    voice_turn_core_t core = {.turns_started = UINT32_MAX};
    voice_turn_core_task_begin(&core, 1000);
    ASSERT(core.turns_started == 0);
    (void)voice_turn_core_task_end(&core, 1000);
}

/* ---- the clip ---------------------------------------------------------------- */

TEST(test_a_hands_free_clip_with_too_little_speech_is_dropped)
{
    arm_audio_latch(1000);
    ASSERT(ambient_audio_novel(1000));
    ASSERT(voice_turn_core_drop_if_too_little(true, false));
    ASSERT(voice_budget_dropped() == 1);
    ASSERT(voice_budget_requests() == 0); /* not sent, not charged */
    ASSERT(!ambient_audio_novel(1000));   /* the latch is consumed */
}

TEST(test_enough_speech_or_listen_is_never_dropped)
{
    arm_audio_latch(1000);
    ASSERT(!voice_turn_core_drop_if_too_little(true, true));
    ASSERT(!voice_turn_core_drop_if_too_little(false, false));
    ASSERT(voice_budget_dropped() == 0);
    ASSERT(ambient_audio_novel(1000));
}

/* ---- the request ------------------------------------------------------------- */

TEST(test_body_carries_the_persona_and_the_payloads)
{
    const voice_persona_t persona = {.name = "Teuvo", .text_brief = "Puhu suomea."};
    const voice_body_t body_state = {0};
    char *body = voice_turn_core_build_body(&persona, NULL, "V0FWREFUQQ==", "SlBFRw==", NULL, false,
                                            &body_state, 1000);
    ASSERT(body != NULL);
    if (body) {
        ASSERT(strstr(body, "Teuvo") != NULL);
        ASSERT(strstr(body, "Puhu suomea.") != NULL);
        ASSERT(strstr(body, "V0FWREFUQQ==") != NULL);
        ASSERT(strstr(body, "SlBFRw==") != NULL);
        ASSERT(strstr(body, "audio/wav") != NULL);
    }
    free(body);
}

TEST(test_body_without_a_persona_speaks_as_robocar)
{
    char *body = voice_turn_core_build_body(NULL, NULL, "QQ==", NULL, NULL, false, NULL, 1000);
    ASSERT(body != NULL);
    if (body) {
        ASSERT(strstr(body, "Robocar") != NULL);
    }
    free(body);
    const voice_persona_t unnamed = {.name = ""};
    body = voice_turn_core_build_body(&unnamed, NULL, "QQ==", NULL, NULL, false, NULL, 1000);
    ASSERT(body != NULL && strstr(body, "Robocar") != NULL);
    free(body);
}

/* ADR-047 §5: this path reads the facts and has no tool to store one. */
TEST(test_body_carries_the_told_facts_and_says_it_cannot_store)
{
    char *body = voice_turn_core_build_body(NULL, "- #1 about thing: Kasvin nimi on Pekka\n",
                                            "QQ==", NULL, NULL, false, NULL, 1000);
    ASSERT(body != NULL && strstr(body, "Kasvin nimi on Pekka") != NULL);
    ASSERT(body != NULL && strstr(body, "cannot store anything") != NULL);
    free(body);
    body = voice_turn_core_build_body(NULL, "", "QQ==", NULL, NULL, false, NULL, 1000);
    ASSERT(body != NULL && strstr(body, "cannot store anything") != NULL);
    free(body);
}

TEST(test_the_same_inputs_build_the_same_body)
{
    /* The twin keys its model cassette on this body's hash. */
    const voice_persona_t persona = {.name = "Teuvo", .text_brief = "Puhu."};
    char *a = voice_turn_core_build_body(&persona, NULL, "QQ==", NULL, NULL, false, NULL, 1000);
    char *b = voice_turn_core_build_body(&persona, NULL, "QQ==", NULL, NULL, false, NULL, 1000);
    ASSERT(a && b && strcmp(a, b) == 0);
    free(a);
    free(b);
}

TEST(test_history_reaches_the_next_body)
{
    ASSERT(voice_turn_core_reply_text("Olen robotti.", false, 1000) == VOICE_TURN_REPLY_SPEAK);
    char *body = voice_turn_core_build_body(NULL, NULL, "QQ==", NULL, NULL, false, NULL, 2000);
    ASSERT(body != NULL && strstr(body, "Olen robotti.") != NULL);
    free(body);
}

TEST(test_charge_counts_the_request_and_reports_the_ceiling_trip)
{
    voice_budget_configure_ceiling(2);
    ASSERT(!voice_turn_core_charge(true, 1000));
    ASSERT(voice_budget_requests() == 1 && voice_budget_vad_requests() == 1);
    ASSERT(voice_turn_core_charge(false, 1100));
    ASSERT(voice_budget_requests() == 2 && voice_budget_vad_requests() == 1);
}

/* ---- the reply --------------------------------------------------------------- */

static const char k_reply_json[] =
    "{\"candidates\":[{\"content\":{\"parts\":[{\"text\":\"Hei, olen Teuvo.\"}]},"
    "\"finishReason\":\"STOP\"}]}";
static const char k_ignore_json[] =
    "{\"candidates\":[{\"content\":{\"parts\":[{\"text\":\"__IGNORE__\"}]},"
    "\"finishReason\":\"STOP\"}]}";

TEST(test_a_reply_is_parsed_and_recorded_in_history)
{
    char reply[256];
    gemini_text_meta_t meta;
    ASSERT(voice_turn_core_reply(k_reply_json, true, 1000, reply, sizeof(reply), &meta) ==
           VOICE_TURN_REPLY_SPEAK);
    ASSERT(strcmp(reply, "Hei, olen Teuvo.") == 0);
    ASSERT(meta.text_parts == 1);
    ASSERT(voice_history_count(1000) == 1);
    /* Recording alone opens no follow-up window: that waits for the speech
     * queue to accept the line. */
    ASSERT(!voice_history_in_conversation(1000));
}

TEST(test_an_unusable_reply_records_nothing)
{
    char reply[256];
    gemini_text_meta_t meta;
    arm_audio_latch(1000);
    ASSERT(voice_turn_core_reply("{\"candidates\":[]}", true, 1000, reply, sizeof(reply), &meta) ==
           VOICE_TURN_REPLY_UNUSABLE);
    ASSERT(voice_turn_core_reply("not json", true, 1000, reply, sizeof(reply), NULL) ==
           VOICE_TURN_REPLY_UNUSABLE);
    ASSERT(voice_history_count(1000) == 0);
    ASSERT(voice_budget_ignored_vad() == 0);
    ASSERT(ambient_audio_novel(1000));
}

TEST(test_an_ignored_reply_is_counted_and_consumes_the_audio_latch)
{
    char reply[256];
    const uint32_t notes_before = speech_budget_notes(); /* monotonic per boot */
    arm_audio_latch(1000);
    ASSERT(voice_turn_core_reply(k_ignore_json, true, 1000, reply, sizeof(reply), NULL) ==
           VOICE_TURN_REPLY_IGNORED);
    ASSERT(voice_budget_ignored_vad() == 1);
    ASSERT(voice_budget_ignored_listen() == 0);
    ASSERT(!ambient_audio_novel(1000));
    ASSERT(voice_history_count(1000) == 0);
    ASSERT(speech_budget_notes() == notes_before);

    ASSERT(voice_turn_core_reply_text("__IGNORE__", false, 1000) == VOICE_TURN_REPLY_IGNORED);
    ASSERT(voice_budget_ignored_listen() == 1);
}

/* ---- speaking ---------------------------------------------------------------- */

TEST(test_speaking_does_the_post_speech_bookkeeping)
{
    const uint32_t notes_before = speech_budget_notes(); /* monotonic per boot */
    arm_audio_latch(1000);
    g_ctx_calls = 0;
    attention_session_opened(1000);
    voice_turn_core_spoken("Hei, olen Teuvo.", 2000, record_context);

    ASSERT(voice_history_in_conversation(2000 + VOICE_HISTORY_CONVERSATION_WINDOW_MS - 1));
    ASSERT(!voice_history_in_conversation(2000 + VOICE_HISTORY_CONVERSATION_WINDOW_MS + 1));
    /* In the recall ring: the planner's next line is screened against it. */
    ASSERT(dialogue_style_is_repetitive("Hei, olen Teuvo."));
    ASSERT(g_ctx_calls == 1 && g_ctx_kind == CONTEXT_SAID_LIVE);
    ASSERT(strcmp(g_ctx_text, "Hei, olen Teuvo.") == 0);
    ASSERT(speech_budget_notes() == notes_before + 1u);
    ASSERT(!ambient_audio_novel(2000));
    uint32_t answered = 0;
    attention_stats(NULL, &answered);
    ASSERT(answered == 1);
}

TEST(test_speaking_without_a_context_sink_still_does_the_rest)
{
    const uint32_t notes_before = speech_budget_notes();
    voice_turn_core_spoken("Hei.", 2000, NULL);
    ASSERT(speech_budget_notes() == notes_before + 1u);
    ASSERT(voice_history_in_conversation(2000));
}

int main(void)
{
    printf("voice_turn_core tests\n");
    run_test_enqueue_accepts_a_ready_request();
    run_test_enqueue_checks_in_firmware_order_and_asks_the_gate_last();
    run_test_a_rationed_hands_free_request_is_counted_as_refused();
    run_test_offline_gated_and_ceiling_refusals_are_not_counted_as_rationed();
    run_test_a_null_gate_never_refuses();
    run_test_start_checks_link_then_gate_then_budget();
    run_test_task_counts_turns_and_is_busy_between_begin_and_end();
    run_test_an_answered_turn_wakes_the_planner();
    run_test_turn_count_wraps();
    run_test_a_hands_free_clip_with_too_little_speech_is_dropped();
    run_test_enough_speech_or_listen_is_never_dropped();
    run_test_body_carries_the_persona_and_the_payloads();
    run_test_body_without_a_persona_speaks_as_robocar();
    run_test_body_carries_the_told_facts_and_says_it_cannot_store();
    run_test_the_same_inputs_build_the_same_body();
    run_test_history_reaches_the_next_body();
    run_test_charge_counts_the_request_and_reports_the_ceiling_trip();
    run_test_a_reply_is_parsed_and_recorded_in_history();
    run_test_an_unusable_reply_records_nothing();
    run_test_an_ignored_reply_is_counted_and_consumes_the_audio_latch();
    run_test_speaking_does_the_post_speech_bookkeeping();
    run_test_speaking_without_a_context_sink_still_does_the_rest();

    if (g_failures) {
        printf("FAILED: %d assertion(s)\n", g_failures);
        return 1;
    }
    printf("all passed\n");
    return 0;
}
