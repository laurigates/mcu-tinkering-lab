/**
 * @file mic_ring_core.c
 * @brief The microphone's PSRAM ring. See mic_ring_core.h.
 *
 * Positions are 64-bit sample counts, so they never wrap and the ring's
 * capacity need not be a power of two.
 */

#include "mic_ring_core.h"

#include <string.h>

#define SAMPLES_PER_MS 16u /* MIC_SAMPLE_RATE_HZ / 1000; asserted in mic_pdm.c */

static size_t capacity(const mic_ring_t *r)
{
    return r->chunks * MIC_RING_CHUNK_SAMPLES;
}

void mic_ring_init(mic_ring_t *r, int16_t *pcm, mic_stamp_t *stamps, size_t chunks)
{
    memset(r, 0, sizeof(*r));
    r->pcm = pcm;
    r->stamps = stamps;
    r->chunks = chunks;
}

void mic_ring_push(mic_ring_t *r, const int16_t *chunk, const mic_stamp_t *stamp)
{
    const size_t slot = (size_t)((r->written / MIC_RING_CHUNK_SAMPLES) % r->chunks);
    memcpy(&r->pcm[slot * MIC_RING_CHUNK_SAMPLES], chunk, MIC_RING_CHUNK_SAMPLES * sizeof(int16_t));

    mic_stamp_t *s = &r->stamps[slot];
    *s = *stamp;
    s->playing = stamp->playing || r->prev_playing;
    s->cue = stamp->cue || r->prev_cue;
    r->prev_playing = stamp->playing;
    r->prev_cue = stamp->cue;

    r->written += MIC_RING_CHUNK_SAMPLES;
    const uint64_t unread = r->written - r->read;
    if (unread > capacity(r)) {
        const uint64_t over = unread - capacity(r);
        r->lost += (uint32_t)over;
        r->read += over;
    }
}

size_t mic_ring_available(const mic_ring_t *r)
{
    return (size_t)(r->written - r->read);
}

size_t mic_ring_pop(mic_ring_t *r, int16_t *dst, size_t max, mic_stamp_t *stamp)
{
    size_t n = mic_ring_available(r);
    if (n > max) {
        n = max;
    }
    size_t done = 0;
    while (done < n) {
        const size_t slot = (size_t)((r->read / MIC_RING_CHUNK_SAMPLES) % r->chunks);
        const size_t off = (size_t)(r->read % MIC_RING_CHUNK_SAMPLES);
        size_t run = MIC_RING_CHUNK_SAMPLES - off;
        if (run > n - done) {
            run = n - done;
        }
        memcpy(&dst[done], &r->pcm[slot * MIC_RING_CHUNK_SAMPLES + off], run * sizeof(int16_t));
        done += run;
        r->read += run;

        if (stamp != NULL) {
            const mic_stamp_t *s = &r->stamps[slot];
            const size_t after = MIC_RING_CHUNK_SAMPLES - (off + run);
            stamp->playing = stamp->playing || s->playing;
            stamp->cue = stamp->cue || s->cue;
            stamp->end_ms = s->end_ms - (uint32_t)(after / SAMPLES_PER_MS);
            /* A move between these samples and the chunk's end: at most one chunk
             * ahead. Anything further is an old move, seen across the wrap. */
            const uint32_t ahead = s->servo_ms - stamp->end_ms;
            stamp->servo_ms =
                (ahead <= MIC_RING_CHUNK_SAMPLES / SAMPLES_PER_MS) ? stamp->end_ms : s->servo_ms;
        }
    }
    return n;
}

void mic_ring_flush(mic_ring_t *r)
{
    r->read = r->written;
}
