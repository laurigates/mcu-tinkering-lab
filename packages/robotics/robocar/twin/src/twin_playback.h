/**
 * @file twin_playback.h
 * @brief When the robot's speaker is busy: the speech queue, the TTS task and
 *        the player, as times on the virtual clock.
 *
 * On the robot speech_queue.c, gemini_tts.c and audio_player.c are FreeRTOS
 * tasks around an HTTP stream and an I2S channel, none of which the twin
 * compiles. This module keeps their order and their timing rules: a queue
 * SPEECH_QUEUE_DEPTH deep, one task that takes a line at a time and asks for a
 * reflex clip only when the queue is empty, playback that starts once a second
 * of audio has banked or the fetch has ended, and a speaker that counts as
 * active from the start of the fetch until PLAYER_IDLE_TIMEOUT_MS after the
 * last sample. Where a line's clip plays is the firmware's
 * sound_clips_split().
 *
 * What a line's audio is and how fast it arrives are estimates (the
 * TWIN_TTS_* figures below), so a scenario asserts order and wide bounds on
 * speech, never an exact end. A clip's length is its PCM file's.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "sound_clips_core.h"

/** First audio byte after the request: gemini_tts.c TTS_URL_SUFFIX, measured on
 *  one Finnish line (2026-07). */
#define TWIN_TTS_TTFB_MS 1160u
/** Milliseconds of audio received per 100 ms of streaming after that. The same
 *  measurement: about 4 s of audio in 3.78 s - 1.16 s. */
#define TWIN_TTS_RTF_PCT 150u
/** Speaking rate, characters per second. An estimate, not measured. */
#define TWIN_TTS_CHARS_PER_S 16u

/** Why a line's words made, or did not make, a TTS request. */
typedef enum {
    TWIN_TTS_OK,
    TWIN_TTS_NO_WORDS, /**< the line was only a clip */
    TWIN_TTS_NO_KEY,
    TWIN_TTS_NO_LINK,
    TWIN_TTS_GATED, /**< refused by the attended window */
} twin_tts_t;

/** One line or reflex clip as the TTS task handled it. */
typedef struct {
    bool reflex; /**< a sound_clips_request(), not a queued line */
    twin_tts_t tts;
    sound_clip_t clip;  /**< SOUND_CLIP_NONE when the line has none */
    uint32_t speech_ms; /**< length of the words' audio, 0 without a request */
    bool plays;         /**< something reaches the speaker */
    uint64_t start_ms;  /**< first sample out; valid when @c plays */
    uint64_t end_ms;    /**< last sample out; valid when @c plays */
} twin_playback_report_t;

/** What the TTS task checks before a request, sampled at the step. */
typedef struct {
    bool key;
    bool wifi;
    /** gemini_gate_check(), called only when a request would go out. */
    bool (*gate_allows)(const char *who);
} twin_playback_env_t;

/**
 * @brief speech_queue_post()'s xQueueSend(), after its tag filter.
 * @return false when the queue is full: the new line is dropped.
 */
bool twin_playback_post(const char *line);

/** @brief sound_clips_request(): one slot, taken when no line is waiting. */
void twin_playback_request_clip(sound_clip_t clip, uint64_t now_ms);

/** @brief When the TTS task next takes a line or a clip; UINT64_MAX for never. */
uint64_t twin_playback_due_ms(uint64_t now_ms);

/** @brief Take it. Call at twin_playback_due_ms(). */
void twin_playback_step(uint64_t now_ms, const twin_playback_env_t *env,
                        twin_playback_report_t *out);

/** @brief audio_player_is_active() at @p now_ms. */
bool twin_playback_active(uint64_t now_ms);
