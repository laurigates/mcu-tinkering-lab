/**
 * @file ambient_listener_core.c
 * @brief The listener's per-frame decisions (see ambient_listener_core.h).
 */

#include "ambient_listener_core.h"

#include <string.h>

#include "speech_trigger.h"

void ambient_listener_core_init(ambient_listener_core_t *s)
{
    memset(s, 0, sizeof(*s));
}

ambient_listener_verdict_t ambient_listener_core_screen(ambient_listener_core_t *s,
                                                        const ambient_listener_frame_in_t *in,
                                                        const int16_t *pcm, size_t n,
                                                        voice_preroll_t *preroll)
{
    const uint32_t t = in->now_ms;

    /* ambient_capture_allowed() needs to know WHEN playback stopped, not merely
     * that it has. Nothing else in the firmware records that instant, so the
     * falling edge is detected here, by the only code that cares. */
    if (s->was_playing && !in->playback_active) {
        s->last_playback_end_ms = t;
    }
    s->was_playing = in->playback_active;

    const bool allowed = ambient_capture_allowed(in->playback_active, t, s->last_playback_end_ms,
                                                 AMBIENT_PLAYBACK_HANGOVER_MS_DEFAULT);
    /* The start cue is the robot's own noise as much as playback is, but it
     * comes from the buzzer, not the amplifier, so the playback verdict never
     * covered it: the beep reached the gate and the next planner cycle reported
     * a room that "sounds different" (issue #624). Computed before the
     * read-failure branch so a failed read during the cue still moves the
     * anchor. The pre-roll keeps `allowed` — see below. */
    const bool own_audio_clear = ambient_gate_accepts(allowed, in->cue_active, t, &s->last_cue_ms,
                                                      AMBIENT_CUE_HANGOVER_MS_DEFAULT);
    /* The pan/tilt SG90s are the third source of the robot's own noise. The
     * pre-roll keeps `allowed`: a voice turn's words are worth keeping even
     * with a servo whine under them. */
    const bool head_quiet =
        ambient_head_quiet(t, in->servo_last_move_ms, AMBIENT_SERVO_HANGOVER_MS_DEFAULT);

    /* A failed read is a gap in time, so it empties the ring the same way the
     * playback quarantine does. */
    if (preroll != NULL) {
        voice_preroll_offer(preroll, pcm, n, in->read_ok && allowed, in->cue_active);
    }

    if (!in->read_ok) {
        /* A read failure must NOT reach the gate. An all-zero or partial frame
         * fingerprints as flat silence, which is a legitimate reading, so the
         * gate could not tell "the mic broke" from "the room went quiet" — and
         * a run of broken reads would eventually read as a brand-new soundscape
         * and license speech about nothing. */
        speech_trigger_reset_run();
        return AMBIENT_LISTENER_READ_FAILED;
    }

    if (!(own_audio_clear && head_quiet)) {
        /* Attribute to the head only when it is the sole reason, so the
         * playback count keeps meaning playback. The start cue is a 1 kHz
         * beep — in band and speech-shaped — so muting it here is also what
         * breaks the speech run under it. */
        speech_trigger_reset_run();
        if (own_audio_clear) {
            s->frames_head_muted++;
            return AMBIENT_LISTENER_HEAD_MUTED;
        }
        s->frames_muted++;
        return AMBIENT_LISTENER_MUTED;
    }
    return AMBIENT_LISTENER_TO_GATE;
}

ambient_listener_heard_t ambient_listener_core_hear(ambient_listener_core_t *s, const int16_t *pcm,
                                                    size_t n, const ambient_fingerprint_t *fp,
                                                    uint32_t now_ms)
{
    ambient_fingerprint_t own;
    if (fp == NULL) {
        ambient_fingerprint_from_pcm(pcm, n, &own);
        fp = &own;
    }
    ambient_audio_note(fp, now_ms);

    /* THIS FRAME's level, not the floor: level sitting hard on the floor with
     * no spread is a dead mic, level moving above a settled floor a live one. */
    s->level_db = fp->level_db;
    s->last_accept_ms = now_ms;
    s->frames_accepted++;

    ambient_listener_heard_t heard = {
        .level_db = fp->level_db,
        .floor_db = ambient_audio_floor_db(),
    };
    /* Runs whether or not VAD is on, so `mic` can show the scores while
     * someone tunes it. */
    heard.speech = speech_trigger_note(pcm, n, fp->level_db, heard.floor_db, now_ms);
    return heard;
}

ambient_listener_vad_t ambient_listener_core_vad(ambient_listener_core_t *s,
                                                 const ambient_listener_vad_in_t *in,
                                                 ambient_listener_request_fn request, void *ctx)
{
    ambient_listener_vad_t r = {
        .verdict = AMBIENT_LISTENER_VAD_IDLE,
        .request_err = ESP_OK,
        .run_ms = speech_trigger_run_ms(),
        .share_pct = speech_trigger_last_share_pct(),
    };
    if (!in->speech || !in->vad_enabled || in->voice_busy || in->playback_active) {
        return r;
    }

    /* Rate-limited to the idle cooldown between triggers; in an active
     * conversation (the robot replied recently) the shorter one. */
    const uint32_t elapsed = in->now_ms - s->last_vad_trigger_ms;
    const uint32_t cooldown = in->in_conversation ? AMBIENT_LISTENER_VAD_CONV_COOLDOWN_MS
                                                  : AMBIENT_LISTENER_VAD_IDLE_COOLDOWN_MS;
    if (s->last_vad_trigger_ms != 0 && elapsed < cooldown) {
        r.verdict = AMBIENT_LISTENER_VAD_COOLDOWN;
        return r;
    }

    if (!in->gate_open) {
        /* Outside the attended window the request is refused before the beep
         * and the recording (voice_turn.c), but only after
         * gemini_gate_refuse_early() has counted a denial, and with
         * ESP_ERR_INVALID_STATE, which restarts nothing: asked on every speech
         * frame, that is ~15 denials a second while someone talks to an
         * unattended robot (#1353). Not asked; treated like a budget refusal. */
        r.verdict = AMBIENT_LISTENER_VAD_GATE_CLOSED;
    } else {
        r.request_err = request(ctx);
        if (r.request_err == ESP_OK) {
            r.verdict = AMBIENT_LISTENER_VAD_TRIGGERED;
        } else if (r.request_err == ESP_ERR_NOT_ALLOWED) {
            /* Rationed or past the spend ceiling (voice_budget.h). Treated as a
             * trigger for the cooldown, so a talkative room is refused once per
             * cooldown rather than on every frame at ~15 Hz — which is also
             * what keeps the `refused` count meaningful. */
            r.verdict = AMBIENT_LISTENER_VAD_RATIONED;
        } else {
            r.verdict = AMBIENT_LISTENER_VAD_FAILED;
            return r;
        }
    }
    s->last_vad_trigger_ms = in->now_ms;
    /* The next turn must be earned by fresh speech, not by the tail of this
     * run once the listener gets the microphone back. */
    speech_trigger_reset_run();
    return r;
}
