/**
 * @file twin_playback.c
 * @brief The speaker's timing. See twin_playback.h.
 */

#include "twin_playback.h"

#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "pin_config.h"   /* AUDIO_SAMPLE_RATE_HZ, AUDIO_PREROLL_BYTES */
#include "speech_queue.h" /* SPEECH_QUEUE_DEPTH, SPEECH_TEXT_MAX */

/** audio_player.c: the ring dry this long, with no fetch, ends the utterance. */
#define PLAYER_IDLE_TIMEOUT_MS 300u
/** gemini_tts.c: how long the idle task waits for a line before it looks for a
 *  requested clip. */
#define SOUND_REQUEST_POLL_MS 50u

#define PCM_MS(bytes) \
    ((uint32_t)((uint64_t)(bytes) * 1000u / (AUDIO_SAMPLE_RATE_HZ * sizeof(int16_t))))
#define PREROLL_MS PCM_MS(AUDIO_PREROLL_BYTES)

/** The clips' lengths, from main/sounds/<tag>.pcm (CMakeLists.txt). */
static const uint32_t k_clip_ms[SOUND_CLIP_COUNT] = {
    [SOUND_CLIP_HORN] = PCM_MS(TWIN_CLIP_HORN_BYTES),
    [SOUND_CLIP_AOOGAH] = PCM_MS(TWIN_CLIP_AOOGAH_BYTES),
    [SOUND_CLIP_BELL] = PCM_MS(TWIN_CLIP_BELL_BYTES),
    [SOUND_CLIP_BOING] = PCM_MS(TWIN_CLIP_BOING_BYTES),
};

static char s_queue[SPEECH_QUEUE_DEPTH][SPEECH_TEXT_MAX];
static size_t s_queued;

static sound_clip_t s_requested = SOUND_CLIP_NONE;
static uint64_t s_requested_ms;

/** The TTS task is inside speak_line() until then; idle and polling after. */
static uint64_t s_task_free_ms;
/** The last sample already banked or playing leaves the speaker then. */
static uint64_t s_ring_dry_ms;
/** audio_player_is_active() until then. */
static uint64_t s_active_until_ms;

bool twin_playback_post(const char *line)
{
    if (s_queued == SPEECH_QUEUE_DEPTH) {
        return false;
    }
    snprintf(s_queue[s_queued++], SPEECH_TEXT_MAX, "%s", line);
    return true;
}

void twin_playback_request_clip(sound_clip_t clip, uint64_t now_ms)
{
    s_requested = clip;
    s_requested_ms = now_ms;
}

uint64_t twin_playback_due_ms(uint64_t now_ms)
{
    if (s_queued > 0) {
        return s_task_free_ms > now_ms ? s_task_free_ms : now_ms;
    }
    if (s_requested == SOUND_CLIP_NONE) {
        return UINT64_MAX;
    }
    /* The waits run back to back from the moment the task went idle; the clip
     * is taken at the end of the one it was requested in. */
    if (s_requested_ms < s_task_free_ms) {
        return s_task_free_ms + SOUND_REQUEST_POLL_MS;
    }
    const uint64_t waits = (s_requested_ms - s_task_free_ms) / SOUND_REQUEST_POLL_MS + 1u;
    return s_task_free_ms + waits * SOUND_REQUEST_POLL_MS;
}

/** The words' audio length: characters outside [delivery tags], at the assumed
 *  rate. A banter transcript's speaker labels are counted, though not spoken. */
static uint32_t speech_ms(const char *text)
{
    uint32_t chars = 0;
    bool in_tag = false;
    for (const unsigned char *p = (const unsigned char *)text; *p; p++) {
        if (*p == '[') {
            in_tag = true;
        } else if (*p == ']') {
            in_tag = false;
        } else if (!in_tag && (*p & 0xC0u) != 0x80u) { /* not a UTF-8 continuation */
            chars++;
        }
    }
    return chars * 1000u / TWIN_TTS_CHARS_PER_S;
}

static uint32_t clip_ms(sound_clip_t clip)
{
    return clip == SOUND_CLIP_NONE ? 0u : k_clip_ms[clip];
}

/** Milliseconds of streaming until @p audio_ms of the words has arrived. */
static uint64_t stream_ms(uint32_t audio_ms)
{
    return (uint64_t)audio_ms * 100u / TWIN_TTS_RTF_PCT;
}

void twin_playback_step(uint64_t now_ms, const twin_playback_env_t *env,
                        twin_playback_report_t *out)
{
    memset(out, 0, sizeof(*out));
    sound_split_t split = {.lead = SOUND_CLIP_NONE, .trail = SOUND_CLIP_NONE};
    out->tts = TWIN_TTS_NO_WORDS;
    if (s_queued > 0) {
        char line[SPEECH_TEXT_MAX];
        memcpy(line, s_queue[0], sizeof(line));
        s_queued--;
        memmove(s_queue[0], s_queue[1], s_queued * sizeof(s_queue[0]));
        split = sound_clips_split(line); /* speak_line() */
        if (line[0] != '\0') {
            /* speak(): the key, then the link, then gemini_http_post()'s gate. */
            if (!env->key) {
                out->tts = TWIN_TTS_NO_KEY;
            } else if (!env->wifi) {
                out->tts = TWIN_TTS_NO_LINK;
            } else if (!env->gate_allows("tts")) {
                out->tts = TWIN_TTS_GATED;
            } else {
                out->tts = TWIN_TTS_OK;
                out->speech_ms = speech_ms(line);
            }
        }
    } else {
        out->reflex = true;
        split.lead = s_requested;
        s_requested = SOUND_CLIP_NONE;
    }
    out->clip = split.lead != SOUND_CLIP_NONE ? split.lead : split.trail;

    const uint32_t lead = clip_ms(split.lead);
    const uint32_t total = lead + out->speech_ms + clip_ms(split.trail);
    const uint64_t first_word = now_ms + TWIN_TTS_TTFB_MS;
    const uint64_t fetch_end =
        out->tts == TWIN_TTS_OK ? first_word + stream_ms(out->speech_ms) : now_ms;
    s_task_free_ms = fetch_end;
    if (fetch_end > s_active_until_ms) {
        s_active_until_ms = fetch_end;
    }
    if (total == 0u) {
        return; /* nothing reached the ring: the player's gate stays as it was */
    }

    uint64_t start;
    if (s_ring_dry_ms > now_ms) {
        /* audio_player_begin_utterance(): the line before is still draining, so
         * the gate stays open and this one follows on as it arrives. */
        const uint64_t first_audio = (lead > 0u || out->tts != TWIN_TTS_OK) ? now_ms : first_word;
        start = first_audio > s_ring_dry_ms ? first_audio : s_ring_dry_ms;
    } else if (lead + out->speech_ms >= PREROLL_MS && lead < PREROLL_MS &&
               out->tts == TWIN_TTS_OK) {
        start = first_word + stream_ms(PREROLL_MS - lead);
    } else {
        start = fetch_end; /* shorter than the preroll: the fetch's end opens the gate */
    }
    uint64_t end = start + total;
    if (end < fetch_end) {
        end = fetch_end; /* a leading clip played out while the words were on their way */
    }
    s_ring_dry_ms = end;
    s_active_until_ms = end + PLAYER_IDLE_TIMEOUT_MS;
    out->plays = true;
    out->start_ms = start;
    out->end_ms = end;
}

bool twin_playback_active(uint64_t now_ms)
{
    return now_ms < s_active_until_ms;
}
