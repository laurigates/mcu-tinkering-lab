/**
 * @file mic_ring_core.h
 * @brief The microphone's PSRAM ring: PCM in fixed chunks, each stamped with
 *        when it was captured and what noise the robot was making then.
 *
 * The capture task (mic_pdm.c) pushes one chunk per DMA descriptor; whoever
 * holds the microphone lock pops any number of samples. There is one read
 * position, shared by all readers, so a voice turn or a Live session that takes
 * the lock carries on exactly where the listener stopped (issue #616).
 *
 * Why the stamps
 * --------------
 * The ring lets a reader fall seconds behind without losing audio (issue
 * #1346), and then "is the amplifier playing?" asked at read time says nothing
 * about the samples being read. Each chunk therefore carries the answers from
 * its own capture, and a pop reports them for the samples it returned.
 *
 * Pure C, no locking of its own: mic_pdm.c serialises push, pop and flush.
 */

#ifndef MIC_RING_CORE_H
#define MIC_RING_CORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Samples per chunk: 32 ms at 16 kHz, one DMA descriptor. */
#define MIC_RING_CHUNK_SAMPLES 512u

/** The state of the robot's own noise sources around some captured samples. */
typedef struct {
    uint32_t end_ms;   /**< Monotonic ms at which the last sample was captured. */
    uint32_t servo_ms; /**< servo_last_move_ms() then; never later than end_ms. */
    bool playing;      /**< The amplifier was active during any of the samples. */
    bool cue;          /**< The start cue sounded during any of the samples. */
} mic_stamp_t;

typedef struct {
    int16_t *pcm;        /**< Caller's storage, chunks * MIC_RING_CHUNK_SAMPLES. */
    mic_stamp_t *stamps; /**< Caller's storage, one per chunk. */
    size_t chunks;
    uint64_t written; /**< Samples pushed since init. */
    uint64_t read;    /**< Samples popped, flushed or lost since init. */
    uint32_t lost;    /**< Samples overwritten before anyone read them. */
    bool prev_playing;
    bool prev_cue;
} mic_ring_t;

/** @brief Attach storage and empty the ring. */
void mic_ring_init(mic_ring_t *r, int16_t *pcm, mic_stamp_t *stamps, size_t chunks);

/**
 * @brief Append MIC_RING_CHUNK_SAMPLES samples, dropping the oldest unread ones
 *        (counted in @c lost) when the ring is full.
 *
 * @p stamp is sampled once the chunk is complete. Playback or a cue that was
 * active at either end of the chunk marks it.
 */
void mic_ring_push(mic_ring_t *r, const int16_t *chunk, const mic_stamp_t *stamp);

/** @brief Samples waiting to be read. */
size_t mic_ring_available(const mic_ring_t *r);

/**
 * @brief Take up to @p max of the oldest unread samples.
 *
 * @param stamp  May be NULL. The flags are OR-ed into it and the times
 *               replaced, so a caller filling one buffer with several pops
 *               passes the same zeroed stamp to each.
 * @return Samples copied to @p dst.
 */
size_t mic_ring_pop(mic_ring_t *r, int16_t *dst, size_t max, mic_stamp_t *stamp);

/** @brief Skip everything unread. Not counted as lost. */
void mic_ring_flush(mic_ring_t *r);

#ifdef __cplusplus
}
#endif

#endif /* MIC_RING_CORE_H */
