/**
 * @file ambient_listener_core.h
 * @brief The listener's per-frame decisions, free of FreeRTOS, the clock, the
 *        microphone driver and logging.
 *
 * ambient_listener.c owns the I/O of one frame: take the mic lock, read 64 ms
 * of PCM, sample the voice turn's start cue on both sides of the read, release
 * the lock, log, dump. What it decides in between — whether the frame is the
 * robot's own noise, which counter a muted frame goes to, whether the pre-roll
 * keeps it, what a failed read does to the speech run, and whether sustained
 * speech asks for a hands-free voice turn — lives here, so the same compiled
 * decisions run on the robot, in the host tests and in the behaviour twin
 * (ADR-030 §2, issue #981).
 *
 * Inputs from other modules (audio_player, voice_turn, servo_controller) reach
 * this module as values in the input structs, and the voice-turn request as a
 * callback, so the twin supplies its own. The pure modules the decisions
 * depend on (ambient_audio, speech_trigger, voice_preroll) are called
 * directly. Every log line stays in ambient_listener.c, driven by what these
 * functions return.
 *
 * One frame, in the order ambient_listener.c calls it:
 *
 *   1. (lock the mic, sample the cue, read, sample the cue again, stamp)
 *   2. ambient_listener_core_screen()  under the lock: anchor, verdict,
 *                                      counters, pre-roll offer, run reset
 *   3. (unlock; on READ_FAILED back off, on a mute go round again)
 *   4. ambient_listener_core_hear()    TO_GATE only: fingerprint, note, speech
 *   5. ambient_listener_core_vad()     TO_GATE only: maybe request a turn
 */

#ifndef AMBIENT_LISTENER_CORE_H
#define AMBIENT_LISTENER_CORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ambient_audio.h"
#include "esp_err.h"
#include "voice_preroll.h"

/* ESP-IDF's value. The host esp_err.h shim (test/include) lacks it; the twin
 * carries the same guard. A no-op on the device. */
#ifndef ESP_ERR_NOT_ALLOWED
#define ESP_ERR_NOT_ALLOWED 0x10C
#endif

#ifdef __cplusplus
extern "C" {
#endif

/** VAD auto-trigger cooldowns: between triggers inside an active conversation,
 *  and when idle. The first used to double as the fixed VAD recording window;
 *  VAD turns now end on silence (issue #616), so it is only a cooldown. */
#define AMBIENT_LISTENER_VAD_CONV_COOLDOWN_MS 3500u
#define AMBIENT_LISTENER_VAD_IDLE_COOLDOWN_MS 10000u

/** State the listener keeps from one frame to the next. Zero-initialise it, or
 *  call ambient_listener_core_init(). */
typedef struct {
    /** Playback was active on the previous frame (falling-edge detector). */
    bool was_playing;
    /** When playback last went inactive. Starts at 0, i.e. boot: the listener
     *  starts long after the hangover, so its first frames are accepted. */
    uint32_t last_playback_end_ms;
    /** When a frame last overlapped the start cue (ambient_gate_accepts()). */
    uint32_t last_cue_ms;
    /** When the last VAD trigger (or budget refusal) restarted the cooldown;
     *  0 means never. */
    uint32_t last_vad_trigger_ms;

    /** Level of the most recent accepted frame (ambient_listener_level_db()). */
    int16_t level_db;
    uint32_t last_accept_ms;
    uint32_t frames_accepted;
    /** Muted for playback, its hangover or the start cue. */
    uint32_t frames_muted;
    /** Muted only because the head had moved within the servo hangover. */
    uint32_t frames_head_muted;
} ambient_listener_core_t;

void ambient_listener_core_init(ambient_listener_core_t *s);

/** One frame as read, sampled by the caller. */
typedef struct {
    /** Monotonic ms, stamped AFTER the read returned (the frame is the 64 ms
     *  before it). */
    uint32_t now_ms;
    /** The read succeeded and returned at least one sample. */
    bool read_ok;
    /** audio_player_is_active() after the read. */
    bool playback_active;
    /** The start cue overlapped the frame: voice_turn_cue_active() before OR
     *  after the read (the cue lasts 320 ms against a 64 ms frame). */
    bool cue_active;
    /** servo_last_move_ms(); 0 means "long ago". */
    uint32_t servo_last_move_ms;
} ambient_listener_frame_in_t;

typedef enum {
    /** The read failed: nothing reached the gate, the run was reset. The caller
     *  backs off (a dead mic returns instantly). Counted nowhere. */
    AMBIENT_LISTENER_READ_FAILED,
    /** The robot's own audio: playback, its hangover, or the start cue and
     *  its hangover. frames_muted counted, run reset. */
    AMBIENT_LISTENER_MUTED,
    /** Only the head's servo hangover: frames_head_muted counted, run reset. */
    AMBIENT_LISTENER_HEAD_MUTED,
    /** Pass the frame on to ambient_listener_core_hear(). */
    AMBIENT_LISTENER_TO_GATE,
} ambient_listener_verdict_t;

/**
 * @brief Screen one frame: move the playback and cue anchors, decide whether
 *        the frame may reach the gate, count a muted frame, offer it to the
 *        pre-roll and break the speech run for anything not passed on.
 *
 * Call while the mic lock is still held when @p preroll is non-NULL: the
 * firmware's ring is guarded by that lock (voice_preroll.h). The pre-roll keeps
 * the playback verdict only: a frame under the cue or a servo whine is worth
 * keeping as the start of a voice turn.
 *
 * @param pcm      The frame; may be NULL when !in->read_ok.
 * @param n        Samples read.
 * @param preroll  The ring to offer the frame to, or NULL for none.
 */
ambient_listener_verdict_t ambient_listener_core_screen(ambient_listener_core_t *s,
                                                        const ambient_listener_frame_in_t *in,
                                                        const int16_t *pcm, size_t n,
                                                        voice_preroll_t *preroll);

/** What ambient_listener_core_hear() measured. */
typedef struct {
    /** speech_trigger_note(): the speech-shaped run has lasted the sustain. */
    bool speech;
    /** This frame's level and the floor after noting it, both in dB over one
     *  LSB RMS (ambient_audio.h). */
    int16_t level_db;
    int16_t floor_db;
} ambient_listener_heard_t;

/**
 * @brief Feed a TO_GATE frame to the ambient gate and the speech trigger.
 *
 * Fingerprints the frame (or takes @p fp), notes it in ambient_audio, records
 * the level and acceptance, then runs speech_trigger_note() — whether or not
 * VAD is on, so `mic` shows the scores while someone tunes it.
 *
 * @param fp  A precomputed fingerprint of @p pcm, or NULL to compute it. The
 *            twin passes its room tone's once-computed fingerprint here.
 */
ambient_listener_heard_t ambient_listener_core_hear(ambient_listener_core_t *s, const int16_t *pcm,
                                                    size_t n, const ambient_fingerprint_t *fp,
                                                    uint32_t now_ms);

/** The voice-turn side of a heard frame, sampled by the caller. */
typedef struct {
    uint32_t now_ms;
    /** ambient_listener_heard_t::speech for this frame. */
    bool speech;
    /** voice_turn_get_vad(). */
    bool vad_enabled;
    /** voice_turn_is_busy(). */
    bool voice_busy;
    /** audio_player_is_active(). */
    bool playback_active;
    /** voice_turn_in_conversation(): selects the shorter cooldown. */
    bool in_conversation;
    /** gemini_gate_is_open(): the attended window (gemini_gate_core.h) would
     *  let a request out. Closed, no turn is requested: the request would be
     *  refused anyway, and each refusal counts a gate denial (#1353). */
    bool gate_open;
} ambient_listener_vad_in_t;

/** voice_turn_request_vad(), or the twin's stand-in. */
typedef esp_err_t (*ambient_listener_request_fn)(void *ctx);

typedef enum {
    /** No speech, VAD off, a turn running or playback active: nothing asked. */
    AMBIENT_LISTENER_VAD_IDLE,
    /** Eligible, but inside the cooldown: nothing asked. */
    AMBIENT_LISTENER_VAD_COOLDOWN,
    /** The request returned ESP_OK: cooldown restarted, run reset. */
    AMBIENT_LISTENER_VAD_TRIGGERED,
    /** ESP_ERR_NOT_ALLOWED (ration or spend ceiling, voice_budget.h): treated
     *  as a trigger for the cooldown and the run, so a talkative room is
     *  refused once per cooldown rather than on every frame. */
    AMBIENT_LISTENER_VAD_RATIONED,
    /** Any other error (no link, mic not ready, playback started): nothing
     *  changes, and the next speech frame asks again. */
    AMBIENT_LISTENER_VAD_FAILED,
    /** The attended window is closed: nothing asked, but treated like a
     *  budget refusal for the cooldown and the run, so a room that talks to
     *  an unattended robot is turned away once per cooldown, not at ~15 Hz. */
    AMBIENT_LISTENER_VAD_GATE_CLOSED,
} ambient_listener_vad_verdict_t;

typedef struct {
    ambient_listener_vad_verdict_t verdict;
    /** What the request returned; ESP_OK when it was not called. */
    esp_err_t request_err;
    /** speech_trigger_run_ms() and _last_share_pct() before any reset, for the
     *  trigger's log line. */
    uint32_t run_ms;
    uint8_t share_pct;
} ambient_listener_vad_t;

/**
 * @brief Decide whether a heard frame asks for a hands-free voice turn, and
 *        ask through @p request when it does.
 *
 * Fires when VAD is enabled, no turn is running, nothing is playing and
 * speech-shaped audio has been sustained, at most once per cooldown
 * (AMBIENT_LISTENER_VAD_IDLE_COOLDOWN_MS, or _CONV_ in a conversation), and
 * only inside the attended window. The ration and spend ceiling sit inside
 * @p request.
 */
ambient_listener_vad_t ambient_listener_core_vad(ambient_listener_core_t *s,
                                                 const ambient_listener_vad_in_t *in,
                                                 ambient_listener_request_fn request, void *ctx);

#ifdef __cplusplus
}
#endif

#endif /* AMBIENT_LISTENER_CORE_H */
