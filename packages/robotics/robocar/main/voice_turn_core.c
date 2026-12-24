/**
 * @file voice_turn_core.c
 * @brief A voice turn's decisions and bookkeeping; see voice_turn_core.h.
 *
 * Moved out of voice_turn.c unchanged in order and effect (issue #981). Every
 * log line stays there, driven by what these functions return.
 */

#include "voice_turn_core.h"

#include <stdlib.h>

#include "ambient_audio.h"
#include "attention_core.h"
#include "audio_clip.h"
#include "dialogue_style.h"
#include "memory_voice_core.h"
#include "plan_activity.h"
#include "speech_budget.h"
#include "voice_budget.h"

static bool gate_refuses(voice_turn_gate_fn gate_refused, void *gate_ctx)
{
    return gate_refused != NULL && gate_refused(gate_ctx);
}

voice_turn_enqueue_t voice_turn_core_enqueue(const voice_turn_enqueue_in_t *in, uint32_t now_ms)
{
    if (audio_clip_pcm_bytes(in->window_ms, in->sample_rate_hz) == 0) {
        return VOICE_TURN_ENQ_BAD_WINDOW;
    }
    if (!in->mic_ready) {
        return VOICE_TURN_ENQ_MIC_NOT_READY;
    }
    /* Refuse while the robot is talking rather than recording it. The check is
     * here, at request time, so the console can say so immediately instead of
     * the turn failing silently a second later. */
    if (in->playback_active) {
        return VOICE_TURN_ENQ_SPEAKING;
    }
    /* The spend ceiling (both kinds) and the hands-free ration (VAD only), at
     * request time for the same reason: no beep, no recording, and an answer
     * the console and the listener can act on. A ration refusal is counted so a
     * room that keeps asking shows up as a number in `voice`. */
    /* No link, no turn (issue #846): nothing would reach Gemini, and the
     * per-boot ceiling would still be charged. Before the budget check, so an
     * offline room is not counted as rationed either. */
    if (!in->link_up) {
        return VOICE_TURN_ENQ_NO_LINK;
    }
    /* Outside the attended window: refused like no link, and not counted as
     * rationed. */
    if (gate_refuses(in->gate_refused, in->gate_ctx)) {
        return VOICE_TURN_ENQ_GATED;
    }
    const voice_budget_verdict_t verdict = voice_budget_check(now_ms, in->vad);
    if (verdict == VOICE_BUDGET_RATIONED) {
        voice_budget_note_refused();
        return VOICE_TURN_ENQ_RATIONED;
    }
    if (verdict != VOICE_BUDGET_OK) {
        return VOICE_TURN_ENQ_CEILING;
    }
    return VOICE_TURN_ENQ_OK;
}

void voice_turn_core_task_begin(voice_turn_core_t *core, uint32_t now_ms)
{
    core->turns_started = core->turns_started + 1u;
    core->busy = true;
    /* The attention state (ADR-043) sees one session per request: the
     * planner offers no speech while it runs and just after it, and is
     * woken when it ends with an answer, so its first follow-up cycle
     * plans at once rather than waiting out the ladder. */
    core->answered_before = 0;
    attention_stats(NULL, &core->answered_before);
    attention_session_opened(now_ms);
}

bool voice_turn_core_task_end(voice_turn_core_t *core, uint32_t now_ms)
{
    attention_session_closed(now_ms);
    uint32_t answered_after = 0;
    attention_stats(NULL, &answered_after);
    const bool woke = answered_after != core->answered_before;
    if (woke) {
        plan_activity_wake();
    }
    core->busy = false;
    return woke;
}

voice_turn_start_t voice_turn_core_start(bool link_up, voice_turn_gate_fn gate_refused,
                                         void *gate_ctx, bool vad, uint32_t now_ms)
{
    /* Checked again here, on the task that charges, not only at enqueue: a
     * request can sit in the queue while the turn before it spends the last of
     * the ceiling, and that one must not go out. Before the beep, so a refused
     * turn makes no sound. */
    /* Again on this task: the link can drop while a request waits in the
     * queue (issue #846). */
    if (!link_up) {
        return VOICE_TURN_START_NO_LINK;
    }
    /* Outside the attended window (gemini_gate.h): skipped like no link, before
     * the beep, the recording and the voice-budget charge. */
    if (gate_refuses(gate_refused, gate_ctx)) {
        return VOICE_TURN_START_GATED;
    }
    switch (voice_budget_check(now_ms, vad)) {
        case VOICE_BUDGET_OK:
            return VOICE_TURN_START_OK;
        case VOICE_BUDGET_TRIP_CEILING:
            return VOICE_TURN_START_CEILING;
        case VOICE_BUDGET_RATIONED:
        default:
            return VOICE_TURN_START_RATIONED;
    }
}

bool voice_turn_core_drop_if_too_little(bool vad, bool enough_speech)
{
    /* Issue #949: a hands-free clip with almost no speech after the cue is
     * mostly pre-roll and silence, and the model answers a fragment it filled
     * in itself. Not sent, so no request is charged. The sound that armed the
     * audio latch is consumed as an ignored turn's is, so the planner does not
     * remark on it either. Only frames after the cue count: a short question
     * said wholly inside the pre-roll is dropped as well (bench check). */
    if (!vad || enough_speech) {
        return false;
    }
    voice_budget_note_dropped();
    ambient_audio_mark_spoken();
    return true;
}

char *voice_turn_core_build_body(const voice_persona_t *persona, const char *memory,
                                 const char *b64_wav, const char *b64_jpeg,
                                 const reactive_telemetry_t *tele, bool has_telemetry,
                                 const voice_body_t *body_state, uint32_t now_ms)
{
    const char *name =
        (persona && persona->name && persona->name[0] != '\0') ? persona->name : "Robocar";

    /* Sized from the persona strings (issue #847): the old 512-byte join cut
     * fi-1950's brief mid-tag list on every turn. */
    char *sys_prompt = voice_history_build_system_prompt(name, persona ? persona->text_brief : NULL,
                                                         persona ? persona->tag_brief : NULL);
    if (!sys_prompt) {
        return NULL;
    }
    /* This path has no tools, so it reads the facts and cannot change them. */
    sys_prompt = voice_history_append(sys_prompt, MEMORY_NO_STORE_LINE);
    sys_prompt = voice_history_append(sys_prompt, memory);

    char *body = voice_history_build_request_body(name, sys_prompt, tele, has_telemetry, body_state,
                                                  b64_jpeg, b64_wav, now_ms);
    free(sys_prompt);
    return body;
}

bool voice_turn_core_charge(bool vad, uint32_t now_ms)
{
    /* Charged immediately before the post and whatever its outcome, so the
     * ceiling bounds traffic even if every reply is unparseable. This is the
     * only place a voice-turn request is made. */
    voice_budget_note_request(now_ms, vad);
    return voice_budget_check(now_ms, false) == VOICE_BUDGET_TRIP_CEILING;
}

voice_turn_reply_t voice_turn_core_reply(const char *response, bool vad, uint32_t now_ms,
                                         char *reply, size_t reply_len, gemini_text_meta_t *meta)
{
    if (gemini_parse_voice_reply(response, reply, reply_len, meta) != ESP_OK) {
        return VOICE_TURN_REPLY_UNUSABLE;
    }
    return voice_turn_core_reply_text(reply, vad, now_ms);
}

voice_turn_reply_t voice_turn_core_reply_text(const char *reply, bool vad, uint32_t now_ms)
{
    if (voice_history_is_ignore(reply)) {
        /* Counted, not just logged: ignored close to the hands-free request count
         * means the trigger is waking for talk not addressed to the robot, and
         * `voice trigger` is too permissive. */
        voice_budget_note_ignored(vad);
        /* The sound that armed the audio latch has now been heard and judged:
         * people talking, not to the robot. Left armed, the next planner cycle
         * is offered `speak` with "the room's sound changed" and Teuvo remarks
         * on a strange noise that was a person's voice. Same consumption as an
         * answered turn; the listener has kept noting frames through the
         * request, so the adopted reference is the room after the speech. */
        ambient_audio_mark_spoken();
        return VOICE_TURN_REPLY_IGNORED;
    }
    /* Record reply in conversational history ring */
    voice_history_record(reply, now_ms);
    return VOICE_TURN_REPLY_SPEAK;
}

void voice_turn_core_spoken(const char *reply, uint32_t now_ms, voice_turn_context_fn note_context)
{
    voice_history_mark_conversation_active(now_ms);

    /* Post-speech bookkeeping. Each of these is a deliberate ruling:
     *
     *  - note_spoken: so the planner does not parrot the answer back at its next
     *    cycle, having no idea the robot just said it.
     *  - budget_note: the robot just talked. A spontaneous remark three seconds
     *    later is exactly the chattering the minimum gap exists to prevent.
     *  - ambient mark_spoken: the human's voice is what armed the audio latch.
     *    Having answered it, the robot must not then volunteer "I heard
     *    something" on the next planner cycle.
     *
     * Deliberately NOT done:
     *  - scene_change_mark_spoken(): answering a question is not remarking on
     *    the view, and consuming the visual evidence would silence a genuine
     *    observation the robot had not yet made.
     *  - dialogue_style_is_repetitive(): a direct answer is allowed to repeat.
     *    Same reasoning that exempts `voice say` and the self-report — screening
     *    it would turn a working command into one that silently does nothing
     *    whenever someone asks the same question twice. */
    dialogue_style_note_spoken(reply);
    /* The old path sends audio and gets no transcript of the words, so only
     * the answer reaches the shared context (ADR-043 step 2). */
    if (note_context) {
        note_context(CONTEXT_SAID_LIVE, reply);
    }
    speech_budget_note(now_ms);
    ambient_audio_mark_spoken();
    attention_session_answered(now_ms);
}
