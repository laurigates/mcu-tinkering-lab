/**
 * @file chunk_state.c
 * @brief Pure-logic assembly of MSG_OTA_CHUNK packets through a sink.
 *
 * Each accepted chunk is written straight to the sink at
 * chunk_index × THINKPACK_OTA_CHUNK_DATA_MAX; the state keeps only a
 * bitmap of which chunks have landed (#1102).
 */

#include <string.h>

#include "thinkpack_ota.h"

static size_t words_for_chunks(uint16_t chunk_count)
{
    return (size_t)(((uint32_t)chunk_count + 31u) / 32u);
}

static bool bitmap_test(const uint32_t *bm, uint16_t idx)
{
    return (bm[idx / 32u] & (1u << (idx % 32u))) != 0;
}

static void bitmap_set(uint32_t *bm, uint16_t idx)
{
    bm[idx / 32u] |= (1u << (idx % 32u));
}

esp_err_t thinkpack_ota_chunk_state_init(thinkpack_ota_chunk_state_t *s,
                                         const ota_manifest_payload_t *m,
                                         const thinkpack_ota_sink_t *sink, uint32_t *bitmap_buf,
                                         size_t bitmap_buf_words)
{
    if (s == NULL || m == NULL || sink == NULL || sink->write == NULL || sink->read == NULL ||
        bitmap_buf == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    size_t need_words = words_for_chunks(m->chunk_count);
    if (bitmap_buf_words < need_words) {
        return ESP_ERR_INVALID_SIZE;
    }

    memset(s, 0, sizeof(*s));
    s->version = m->version;
    s->total_size = m->total_size;
    s->chunk_count = m->chunk_count;
    s->chunks_received = 0;
    s->sink = *sink;
    s->received_bitmap = bitmap_buf;
    s->bitmap_words = need_words;
    memcpy(s->expected_sha, m->sha256, 32);
    memset(bitmap_buf, 0, need_words * sizeof(uint32_t));
    return ESP_OK;
}

bool thinkpack_ota_chunk_state_matches(const thinkpack_ota_chunk_state_t *s,
                                       const ota_manifest_payload_t *m)
{
    if (s == NULL || m == NULL) {
        return false;
    }
    return s->version == m->version && s->total_size == m->total_size &&
           s->chunk_count == m->chunk_count && memcmp(s->expected_sha, m->sha256, 32) == 0;
}

thinkpack_ota_error_t thinkpack_ota_chunk_state_update(thinkpack_ota_chunk_state_t *s,
                                                       const ota_chunk_payload_t *c)
{
    if (s == NULL || c == NULL || s->received_bitmap == NULL) {
        return THINKPACK_OTA_ERR_CHUNK_OVERFLOW;
    }
    if (c->chunk_index >= s->chunk_count) {
        return THINKPACK_OTA_ERR_CHUNK_OVERFLOW;
    }
    if (c->data_len == 0 || c->data_len > THINKPACK_OTA_CHUNK_DATA_MAX) {
        return THINKPACK_OTA_ERR_CHUNK_OVERFLOW;
    }

    size_t offset = (size_t)c->chunk_index * (size_t)THINKPACK_OTA_CHUNK_DATA_MAX;
    if (offset + c->data_len > s->total_size) {
        /* Either the final short chunk has been sized wrong, or a mid-
         * image chunk exceeded the max size. */
        return THINKPACK_OTA_ERR_SIZE_MISMATCH;
    }

    /* For non-final chunks the size must equal the max. */
    if (c->chunk_index < (uint16_t)(s->chunk_count - 1) &&
        c->data_len != THINKPACK_OTA_CHUNK_DATA_MAX) {
        return THINKPACK_OTA_ERR_SIZE_MISMATCH;
    }

    if (bitmap_test(s->received_bitmap, c->chunk_index)) {
        /* Duplicate from a later carousel pass: already on the sink. */
        return THINKPACK_OTA_ERR_NONE;
    }

    if (s->sink.write(s->sink.ctx, (uint32_t)offset, c->data, c->data_len) != ESP_OK) {
        /* Leave it unmarked so a later pass can retry it. */
        return THINKPACK_OTA_ERR_WRITE_FAILED;
    }
    bitmap_set(s->received_bitmap, c->chunk_index);
    s->chunks_received++;
    return THINKPACK_OTA_ERR_NONE;
}

bool thinkpack_ota_chunk_state_is_complete(const thinkpack_ota_chunk_state_t *s)
{
    if (s == NULL) {
        return false;
    }
    return s->chunks_received == s->chunk_count;
}

thinkpack_ota_error_t thinkpack_ota_chunk_state_finalize(const thinkpack_ota_chunk_state_t *s)
{
    if (s == NULL || s->sink.read == NULL) {
        return THINKPACK_OTA_ERR_MANIFEST_INVALID;
    }
    if (!thinkpack_ota_chunk_state_is_complete(s)) {
        return THINKPACK_OTA_ERR_CHUNK_MISSING;
    }

    /* Hash what the sink holds, not what was sent: this catches a flash
     * write that reported success but stored something else. */
    uint8_t block[THINKPACK_OTA_VERIFY_BLOCK];
    thinkpack_ota_sha256_ctx_t ctx;
    thinkpack_ota_sha256_begin(&ctx);
    uint32_t offset = 0;
    while (offset < s->total_size) {
        size_t n = s->total_size - offset;
        if (n > sizeof(block)) {
            n = sizeof(block);
        }
        if (s->sink.read(s->sink.ctx, offset, block, n) != ESP_OK) {
            uint8_t discard[32];
            thinkpack_ota_sha256_finish(&ctx, discard);
            return THINKPACK_OTA_ERR_WRITE_FAILED;
        }
        thinkpack_ota_sha256_update(&ctx, block, n);
        offset += (uint32_t)n;
    }
    uint8_t digest[32];
    thinkpack_ota_sha256_finish(&ctx, digest);
    if (memcmp(digest, s->expected_sha, 32) != 0) {
        return THINKPACK_OTA_ERR_SHA_MISMATCH;
    }
    return THINKPACK_OTA_ERR_NONE;
}
