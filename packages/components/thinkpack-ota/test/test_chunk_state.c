/**
 * @file test_chunk_state.c
 * @brief Host tests for the OTA chunk-assembly state machine.
 *
 * Chunks go through a thinkpack_ota_sink_t; these tests back it with a
 * RAM buffer that counts writes and can be told to fail.
 */

#include <stdlib.h>
#include <string.h>

#include "thinkpack_ota.h"
#include "thinkpack_protocol.h"
#include "unity_compat.h"

#define IMG_CHUNKS 4
#define IMG_TAIL 17
#define IMG_SIZE ((IMG_CHUNKS - 1) * THINKPACK_OTA_CHUNK_DATA_MAX + IMG_TAIL)
#define BITMAP_WORDS ((IMG_CHUNKS + 31) / 32)

/* An image that spans several THINKPACK_OTA_VERIFY_BLOCK read-backs, with
 * a short final block. */
#define BIG_SIZE (3 * THINKPACK_OTA_VERIFY_BLOCK + 123)
#define BIG_CHUNKS ((BIG_SIZE + THINKPACK_OTA_CHUNK_DATA_MAX - 1) / THINKPACK_OTA_CHUNK_DATA_MAX)
#define BIG_BITMAP_WORDS ((BIG_CHUNKS + 31) / 32)

/* ------------------------------------------------------------------ */
/* RAM sink                                                            */
/* ------------------------------------------------------------------ */

typedef struct {
    uint8_t buf[BIG_SIZE];
    int writes;
    int reads;
    bool fail_writes;
    bool fail_reads;
} ram_sink_t;

static ram_sink_t g_sink;
static uint32_t g_bitmap[BIG_BITMAP_WORDS];
static uint8_t g_reference[BIG_SIZE];

static esp_err_t ram_write(void *ctx, uint32_t offset, const uint8_t *data, size_t len)
{
    ram_sink_t *rs = (ram_sink_t *)ctx;
    if (rs->fail_writes || (size_t)offset + len > sizeof(rs->buf)) {
        return ESP_FAIL;
    }
    memcpy(rs->buf + offset, data, len);
    rs->writes++;
    return ESP_OK;
}

static esp_err_t ram_read(void *ctx, uint32_t offset, uint8_t *data, size_t len)
{
    ram_sink_t *rs = (ram_sink_t *)ctx;
    if (rs->fail_reads || (size_t)offset + len > sizeof(rs->buf)) {
        return ESP_FAIL;
    }
    memcpy(data, rs->buf + offset, len);
    rs->reads++;
    return ESP_OK;
}

static thinkpack_ota_sink_t ram_sink(void)
{
    thinkpack_ota_sink_t sink = {.write = ram_write, .read = ram_read, .ctx = &g_sink};
    return sink;
}

/* ------------------------------------------------------------------ */
/* Helpers                                                             */
/* ------------------------------------------------------------------ */

static void fill_reference_image(uint8_t *buf, size_t len)
{
    for (size_t i = 0; i < len; ++i) {
        buf[i] = (uint8_t)(i * 7 + 13);
    }
}

static void make_chunk(ota_chunk_payload_t *c, uint16_t idx, const uint8_t *src, size_t total)
{
    memset(c, 0, sizeof(*c));
    c->chunk_index = idx;
    size_t offset = (size_t)idx * THINKPACK_OTA_CHUNK_DATA_MAX;
    size_t remain = total - offset;
    size_t take = remain > THINKPACK_OTA_CHUNK_DATA_MAX ? THINKPACK_OTA_CHUNK_DATA_MAX : remain;
    c->data_len = (uint8_t)take;
    memcpy(c->data, src + offset, take);
}

static void make_manifest(ota_manifest_payload_t *m, const uint8_t *ref, size_t size,
                          uint16_t count)
{
    memset(m, 0, sizeof(*m));
    m->version = 7;
    m->total_size = (uint32_t)size;
    m->chunk_count = count;
    m->target_box_mask = THINKPACK_OTA_TARGET_ALL;
    thinkpack_ota_sha256(ref, size, m->sha256);
}

static void reset_state(void)
{
    memset(&g_sink, 0, sizeof(g_sink));
    memset(g_bitmap, 0xA5, sizeof(g_bitmap)); /* init must clear it */
    fill_reference_image(g_reference, sizeof(g_reference));
}

/* Reset, build the small manifest and init @p s on the RAM sink. */
static void start_small(thinkpack_ota_chunk_state_t *s, ota_manifest_payload_t *m)
{
    reset_state();
    make_manifest(m, g_reference, IMG_SIZE, IMG_CHUNKS);
    thinkpack_ota_sink_t sink = ram_sink();
    TEST_ASSERT_EQUAL(ESP_OK, thinkpack_ota_chunk_state_init(s, m, &sink, g_bitmap, BITMAP_WORDS));
}

static void feed(thinkpack_ota_chunk_state_t *s, uint16_t idx, size_t total)
{
    ota_chunk_payload_t c;
    make_chunk(&c, idx, g_reference, total);
    TEST_ASSERT_EQUAL(THINKPACK_OTA_ERR_NONE, thinkpack_ota_chunk_state_update(s, &c));
}

/* ------------------------------------------------------------------ */
/* Tests                                                               */
/* ------------------------------------------------------------------ */

static void test_init_rejects_bad_args(void)
{
    reset_state();
    ota_manifest_payload_t m;
    make_manifest(&m, g_reference, IMG_SIZE, IMG_CHUNKS);
    thinkpack_ota_chunk_state_t s;
    thinkpack_ota_sink_t sink = ram_sink();

    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG,
                      thinkpack_ota_chunk_state_init(NULL, &m, &sink, g_bitmap, BITMAP_WORDS));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG,
                      thinkpack_ota_chunk_state_init(&s, NULL, &sink, g_bitmap, BITMAP_WORDS));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG,
                      thinkpack_ota_chunk_state_init(&s, &m, NULL, g_bitmap, BITMAP_WORDS));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG,
                      thinkpack_ota_chunk_state_init(&s, &m, &sink, NULL, BITMAP_WORDS));

    thinkpack_ota_sink_t no_write = {.write = NULL, .read = ram_read, .ctx = &g_sink};
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG,
                      thinkpack_ota_chunk_state_init(&s, &m, &no_write, g_bitmap, BITMAP_WORDS));
    thinkpack_ota_sink_t no_read = {.write = ram_write, .read = NULL, .ctx = &g_sink};
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG,
                      thinkpack_ota_chunk_state_init(&s, &m, &no_read, g_bitmap, BITMAP_WORDS));

    /* 33 chunks need two bitmap words. */
    m.chunk_count = 33;
    m.total_size = 32 * THINKPACK_OTA_CHUNK_DATA_MAX + 1;
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_SIZE,
                      thinkpack_ota_chunk_state_init(&s, &m, &sink, g_bitmap, 1));
}

static void test_init_clears_bitmap(void)
{
    thinkpack_ota_chunk_state_t s;
    ota_manifest_payload_t m;
    start_small(&s, &m);
    TEST_ASSERT_EQUAL(0, g_bitmap[0]);
    TEST_ASSERT_EQUAL(0, s.chunks_received);
    TEST_ASSERT_FALSE(thinkpack_ota_chunk_state_is_complete(&s));
}

static void test_in_order_complete(void)
{
    thinkpack_ota_chunk_state_t s;
    ota_manifest_payload_t m;
    start_small(&s, &m);

    for (uint16_t i = 0; i < IMG_CHUNKS; ++i) {
        feed(&s, i, IMG_SIZE);
    }

    TEST_ASSERT_EQUAL(IMG_CHUNKS, g_sink.writes);
    TEST_ASSERT_TRUE(thinkpack_ota_chunk_state_is_complete(&s));
    TEST_ASSERT_EQUAL(THINKPACK_OTA_ERR_NONE, thinkpack_ota_chunk_state_finalize(&s));
    TEST_ASSERT_EQUAL_MEMORY(g_reference, g_sink.buf, IMG_SIZE);
}

static void test_out_of_order_and_duplicates(void)
{
    thinkpack_ota_chunk_state_t s;
    ota_manifest_payload_t m;
    start_small(&s, &m);

    const uint16_t order[IMG_CHUNKS] = {3, 1, 0, 2};
    for (int i = 0; i < IMG_CHUNKS; ++i) {
        feed(&s, order[i], IMG_SIZE);
    }
    TEST_ASSERT_EQUAL(IMG_CHUNKS, g_sink.writes);

    /* Resend chunks 2 and 3: accepted, but no second sink write. */
    feed(&s, 2, IMG_SIZE);
    feed(&s, 3, IMG_SIZE);
    TEST_ASSERT_EQUAL(IMG_CHUNKS, g_sink.writes);
    TEST_ASSERT_EQUAL(IMG_CHUNKS, s.chunks_received);

    TEST_ASSERT_TRUE(thinkpack_ota_chunk_state_is_complete(&s));
    TEST_ASSERT_EQUAL(THINKPACK_OTA_ERR_NONE, thinkpack_ota_chunk_state_finalize(&s));
    TEST_ASSERT_EQUAL_MEMORY(g_reference, g_sink.buf, IMG_SIZE);
}

static void test_chunks_land_at_their_offset(void)
{
    thinkpack_ota_chunk_state_t s;
    ota_manifest_payload_t m;
    start_small(&s, &m);

    feed(&s, 2, IMG_SIZE);
    TEST_ASSERT_EQUAL(1, g_sink.writes);
    TEST_ASSERT_EQUAL_MEMORY(g_reference + 2 * THINKPACK_OTA_CHUNK_DATA_MAX,
                             g_sink.buf + 2 * THINKPACK_OTA_CHUNK_DATA_MAX,
                             THINKPACK_OTA_CHUNK_DATA_MAX);
    /* Chunk 0's range is untouched. */
    TEST_ASSERT_EQUAL(0, g_sink.buf[0]);
}

static void test_write_failure_leaves_chunk_unmarked(void)
{
    thinkpack_ota_chunk_state_t s;
    ota_manifest_payload_t m;
    start_small(&s, &m);

    ota_chunk_payload_t c;
    make_chunk(&c, 1, g_reference, IMG_SIZE);

    g_sink.fail_writes = true;
    TEST_ASSERT_EQUAL(THINKPACK_OTA_ERR_WRITE_FAILED, thinkpack_ota_chunk_state_update(&s, &c));
    TEST_ASSERT_EQUAL(0, s.chunks_received);
    TEST_ASSERT_EQUAL(0, g_bitmap[0]);

    /* A later pass retries the same chunk and it sticks. */
    g_sink.fail_writes = false;
    TEST_ASSERT_EQUAL(THINKPACK_OTA_ERR_NONE, thinkpack_ota_chunk_state_update(&s, &c));
    TEST_ASSERT_EQUAL(1, s.chunks_received);
    TEST_ASSERT_EQUAL(1, g_sink.writes);

    feed(&s, 0, IMG_SIZE);
    feed(&s, 2, IMG_SIZE);
    feed(&s, 3, IMG_SIZE);
    TEST_ASSERT_EQUAL(THINKPACK_OTA_ERR_NONE, thinkpack_ota_chunk_state_finalize(&s));
}

static void test_missing_chunk_fails_finalize(void)
{
    thinkpack_ota_chunk_state_t s;
    ota_manifest_payload_t m;
    start_small(&s, &m);

    for (uint16_t i = 0; i < IMG_CHUNKS - 1; ++i) {
        feed(&s, i, IMG_SIZE);
    }

    TEST_ASSERT_FALSE(thinkpack_ota_chunk_state_is_complete(&s));
    TEST_ASSERT_EQUAL(THINKPACK_OTA_ERR_CHUNK_MISSING, thinkpack_ota_chunk_state_finalize(&s));
    TEST_ASSERT_EQUAL(0, g_sink.reads);
}

static void test_out_of_range_chunk_rejected(void)
{
    thinkpack_ota_chunk_state_t s;
    ota_manifest_payload_t m;
    start_small(&s, &m);

    ota_chunk_payload_t c;
    make_chunk(&c, 0, g_reference, IMG_SIZE);
    c.chunk_index = IMG_CHUNKS + 2;
    TEST_ASSERT_EQUAL(THINKPACK_OTA_ERR_CHUNK_OVERFLOW, thinkpack_ota_chunk_state_update(&s, &c));

    make_chunk(&c, 0, g_reference, IMG_SIZE);
    c.data_len = THINKPACK_OTA_CHUNK_DATA_MAX + 1;
    TEST_ASSERT_EQUAL(THINKPACK_OTA_ERR_CHUNK_OVERFLOW, thinkpack_ota_chunk_state_update(&s, &c));
    c.data_len = 0;
    TEST_ASSERT_EQUAL(THINKPACK_OTA_ERR_CHUNK_OVERFLOW, thinkpack_ota_chunk_state_update(&s, &c));
    TEST_ASSERT_EQUAL(0, g_sink.writes);
}

static void test_sha_mismatch_detected(void)
{
    thinkpack_ota_chunk_state_t s;
    ota_manifest_payload_t m;
    reset_state();
    make_manifest(&m, g_reference, IMG_SIZE, IMG_CHUNKS);
    m.sha256[0] ^= 0xff; /* Corrupt expected SHA. */
    thinkpack_ota_sink_t sink = ram_sink();
    TEST_ASSERT_EQUAL(ESP_OK,
                      thinkpack_ota_chunk_state_init(&s, &m, &sink, g_bitmap, BITMAP_WORDS));

    for (uint16_t i = 0; i < IMG_CHUNKS; ++i) {
        feed(&s, i, IMG_SIZE);
    }
    TEST_ASSERT_EQUAL(THINKPACK_OTA_ERR_SHA_MISMATCH, thinkpack_ota_chunk_state_finalize(&s));
}

static void test_flash_corruption_detected_on_read_back(void)
{
    thinkpack_ota_chunk_state_t s;
    ota_manifest_payload_t m;
    start_small(&s, &m);
    for (uint16_t i = 0; i < IMG_CHUNKS; ++i) {
        feed(&s, i, IMG_SIZE);
    }
    /* Finalize hashes what the sink holds, not what was sent. */
    g_sink.buf[IMG_SIZE - 1] ^= 0x01;
    TEST_ASSERT_EQUAL(THINKPACK_OTA_ERR_SHA_MISMATCH, thinkpack_ota_chunk_state_finalize(&s));
}

static void test_finalize_read_failure(void)
{
    thinkpack_ota_chunk_state_t s;
    ota_manifest_payload_t m;
    start_small(&s, &m);
    for (uint16_t i = 0; i < IMG_CHUNKS; ++i) {
        feed(&s, i, IMG_SIZE);
    }
    g_sink.fail_reads = true;
    TEST_ASSERT_EQUAL(THINKPACK_OTA_ERR_WRITE_FAILED, thinkpack_ota_chunk_state_finalize(&s));
}

static void test_finalize_reads_in_verify_blocks(void)
{
    reset_state();
    ota_manifest_payload_t m;
    make_manifest(&m, g_reference, BIG_SIZE, BIG_CHUNKS);
    thinkpack_ota_chunk_state_t s;
    thinkpack_ota_sink_t sink = ram_sink();
    TEST_ASSERT_EQUAL(ESP_OK,
                      thinkpack_ota_chunk_state_init(&s, &m, &sink, g_bitmap, BIG_BITMAP_WORDS));

    /* Reverse order. */
    for (int i = BIG_CHUNKS - 1; i >= 0; --i) {
        feed(&s, (uint16_t)i, BIG_SIZE);
    }
    TEST_ASSERT_EQUAL(BIG_CHUNKS, g_sink.writes);
    TEST_ASSERT_TRUE(thinkpack_ota_chunk_state_is_complete(&s));
    TEST_ASSERT_EQUAL(THINKPACK_OTA_ERR_NONE, thinkpack_ota_chunk_state_finalize(&s));
    /* ceil(BIG_SIZE / VERIFY_BLOCK) reads. */
    TEST_ASSERT_EQUAL(4, g_sink.reads);
    TEST_ASSERT_EQUAL_MEMORY(g_reference, g_sink.buf, BIG_SIZE);
}

static void test_mid_chunk_wrong_size_rejected(void)
{
    thinkpack_ota_chunk_state_t s;
    ota_manifest_payload_t m;
    start_small(&s, &m);

    /* Mid-image chunk claiming a partial length. */
    ota_chunk_payload_t c;
    make_chunk(&c, 1, g_reference, IMG_SIZE);
    c.data_len = 42;
    TEST_ASSERT_EQUAL(THINKPACK_OTA_ERR_SIZE_MISMATCH, thinkpack_ota_chunk_state_update(&s, &c));

    /* Final chunk longer than the image's tail. */
    make_chunk(&c, IMG_CHUNKS - 1, g_reference, IMG_SIZE);
    c.data_len = IMG_TAIL + 1;
    TEST_ASSERT_EQUAL(THINKPACK_OTA_ERR_SIZE_MISMATCH, thinkpack_ota_chunk_state_update(&s, &c));
    TEST_ASSERT_EQUAL(0, g_sink.writes);
}

static void test_matches(void)
{
    thinkpack_ota_chunk_state_t s;
    ota_manifest_payload_t m;
    start_small(&s, &m);
    feed(&s, 0, IMG_SIZE);

    ota_manifest_payload_t same = m;
    same.target_box_mask = (uint8_t)(1u << BOX_GLOWBUG); /* not part of the session */
    TEST_ASSERT_TRUE(thinkpack_ota_chunk_state_matches(&s, &same));

    ota_manifest_payload_t other = m;
    other.version = m.version + 1;
    TEST_ASSERT_FALSE(thinkpack_ota_chunk_state_matches(&s, &other));

    other = m;
    other.total_size = m.total_size - 1;
    TEST_ASSERT_FALSE(thinkpack_ota_chunk_state_matches(&s, &other));

    other = m;
    other.chunk_count = m.chunk_count + 1;
    TEST_ASSERT_FALSE(thinkpack_ota_chunk_state_matches(&s, &other));

    other = m;
    other.sha256[31] ^= 0x80;
    TEST_ASSERT_FALSE(thinkpack_ota_chunk_state_matches(&s, &other));

    TEST_ASSERT_FALSE(thinkpack_ota_chunk_state_matches(NULL, &m));
    TEST_ASSERT_FALSE(thinkpack_ota_chunk_state_matches(&s, NULL));

    /* Matching does not disturb progress. */
    TEST_ASSERT_EQUAL(1, s.chunks_received);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_init_rejects_bad_args);
    RUN_TEST(test_init_clears_bitmap);
    RUN_TEST(test_in_order_complete);
    RUN_TEST(test_out_of_order_and_duplicates);
    RUN_TEST(test_chunks_land_at_their_offset);
    RUN_TEST(test_write_failure_leaves_chunk_unmarked);
    RUN_TEST(test_missing_chunk_fails_finalize);
    RUN_TEST(test_out_of_range_chunk_rejected);
    RUN_TEST(test_sha_mismatch_detected);
    RUN_TEST(test_flash_corruption_detected_on_read_back);
    RUN_TEST(test_finalize_read_failure);
    RUN_TEST(test_finalize_reads_in_verify_blocks);
    RUN_TEST(test_mid_chunk_wrong_size_rejected);
    RUN_TEST(test_matches);
    return UNITY_END();
}
