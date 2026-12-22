/**
 * @file test_mic_ring_core.c
 * @brief Host tests for the microphone ring (issue #1346).
 *
 * Samples count up from push to push, so a gap, a repeat or a reorder shows as
 * a wrong number.
 */

#include "mic_ring_core.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define N MIC_RING_CHUNK_SAMPLES
#define CHUNKS 4u

#define ASSERT(cond)                                                \
    do {                                                            \
        if (!(cond)) {                                              \
            printf("FAIL: %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            exit(1);                                                \
        }                                                           \
    } while (0)

static int16_t s_pcm[CHUNKS * N];
static mic_stamp_t s_stamps[CHUNKS];
static int16_t s_out[2 * CHUNKS * N];
static mic_ring_t s_ring;
static int s_next;

static void setup(void)
{
    mic_ring_init(&s_ring, s_pcm, s_stamps, CHUNKS);
    s_next = 0;
}

static void push(uint32_t end_ms, bool playing, bool cue, uint32_t servo_ms)
{
    int16_t chunk[N];
    for (size_t i = 0; i < N; i++) {
        chunk[i] = (int16_t)s_next++;
    }
    const mic_stamp_t st = {.end_ms = end_ms, .servo_ms = servo_ms, .playing = playing, .cue = cue};
    mic_ring_push(&s_ring, chunk, &st);
}

static void expect_ramp(size_t n, int first)
{
    for (size_t i = 0; i < n; i++) {
        ASSERT(s_out[i] == (int16_t)(first + (int)i));
    }
}

static void test_readers_share_one_position(void)
{
    /* A listener frame, then a voice turn's odd-sized read: no gap between. */
    setup();
    push(32, false, false, 0);
    push(64, false, false, 0);
    push(96, false, false, 0);
    ASSERT(mic_ring_available(&s_ring) == 3 * N);
    ASSERT(mic_ring_pop(&s_ring, s_out, 700, NULL) == 700);
    expect_ramp(700, 0);
    ASSERT(mic_ring_pop(&s_ring, s_out, 5000, NULL) == 3 * N - 700);
    expect_ramp(3 * N - 700, 700);
    ASSERT(mic_ring_pop(&s_ring, s_out, 1, NULL) == 0);
    ASSERT(s_ring.lost == 0);
}

static void test_order_survives_the_wrap(void)
{
    setup();
    int read = 0;
    for (uint32_t i = 0; i < 20; i++) {
        push(32 * (i + 1), false, false, 0);
        push(32 * (i + 1), false, false, 0);
        ASSERT(mic_ring_pop(&s_ring, s_out, 2 * N, NULL) == 2 * N);
        expect_ramp(2 * N, read);
        read += 2 * N;
    }
    ASSERT(s_ring.lost == 0);
}

static void test_a_full_ring_drops_the_oldest_and_counts_it(void)
{
    setup();
    push(32, false, false, 0);
    ASSERT(mic_ring_pop(&s_ring, s_out, 100, NULL) == 100);
    for (uint32_t i = 0; i < CHUNKS; i++) {
        push(64 + 32 * i, false, false, 0);
    }
    /* The rest of the first chunk was overwritten. */
    ASSERT(s_ring.lost == N - 100);
    ASSERT(mic_ring_available(&s_ring) == CHUNKS * N);
    ASSERT(mic_ring_pop(&s_ring, s_out, CHUNKS * N, NULL) == CHUNKS * N);
    expect_ramp(CHUNKS * N, N);
}

static void test_flush_skips_without_counting(void)
{
    setup();
    push(32, false, false, 0);
    mic_ring_flush(&s_ring);
    ASSERT(mic_ring_available(&s_ring) == 0);
    ASSERT(s_ring.lost == 0);
    push(64, false, false, 0);
    ASSERT(mic_ring_pop(&s_ring, s_out, N, NULL) == N);
    expect_ramp(N, N);
}

static void test_the_stamp_is_the_captures_not_the_reads(void)
{
    /* Playback under the second chunk only, read long after it ended. */
    setup();
    push(1000, false, false, 0);
    push(1032, true, false, 0);
    push(1064, false, false, 0);
    push(1096, false, false, 0);
    mic_stamp_t st = {0};
    mic_ring_pop(&s_ring, s_out, N, &st);
    ASSERT(!st.playing && st.end_ms == 1000);
    st = (mic_stamp_t){0};
    mic_ring_pop(&s_ring, s_out, N, &st);
    ASSERT(st.playing && !st.cue && st.end_ms == 1032);
    /* It may have stopped just after the third chunk began. */
    st = (mic_stamp_t){0};
    mic_ring_pop(&s_ring, s_out, N, &st);
    ASSERT(st.playing);
    st = (mic_stamp_t){0};
    mic_ring_pop(&s_ring, s_out, N, &st);
    ASSERT(!st.playing && st.end_ms == 1096);
}

static void test_a_read_across_chunks_collects_every_flag(void)
{
    setup();
    push(1000, false, true, 0);
    push(1032, false, false, 0);
    push(1064, false, false, 0);
    mic_stamp_t st = {0};
    /* Ends 128 samples (8 ms) into the third chunk. */
    ASSERT(mic_ring_pop(&s_ring, s_out, 2 * N + 128, &st) == 2 * N + 128);
    ASSERT(st.cue && !st.playing);
    ASSERT(st.end_ms == 1064 - 24);
    /* Several pops into one buffer keep the flags of the first. */
    mic_ring_pop(&s_ring, s_out, N, &st);
    ASSERT(st.cue && st.end_ms == 1064);
}

static void test_a_servo_move_is_never_after_the_samples(void)
{
    /* The head moved between a frame's last sample and its chunk's end. Left in
     * the future it would wrap ambient_head_quiet()'s unsigned age to "49 days
     * ago", i.e. quiet. */
    setup();
    push(1000, false, false, 995);
    mic_stamp_t st = {0};
    mic_ring_pop(&s_ring, s_out, N / 2, &st);
    ASSERT(st.end_ms == 984 && st.servo_ms == 984);
    mic_ring_pop(&s_ring, s_out, N / 2, &st);
    ASSERT(st.end_ms == 1000 && st.servo_ms == 995);

    /* No head fitted: the last move stays 0, "long ago", past day 25 too. */
    setup();
    push(0x90000000u, false, false, 0);
    mic_ring_pop(&s_ring, s_out, N, &st);
    ASSERT(st.end_ms == 0x90000000u && st.servo_ms == 0);
}

int main(void)
{
    test_readers_share_one_position();
    test_order_survives_the_wrap();
    test_a_full_ring_drops_the_oldest_and_counts_it();
    test_flush_skips_without_counting();
    test_the_stamp_is_the_captures_not_the_reads();
    test_a_read_across_chunks_collects_every_flag();
    test_a_servo_move_is_never_after_the_samples();
    printf("mic_ring_core: all tests passed\n");
    return 0;
}
