/**
 * @file test_sha256_verify.c
 * @brief Known-answer tests for the host SHA256 wrapper.
 */

#include <string.h>

#include "thinkpack_ota.h"
#include "unity_compat.h"

/* Precomputed SHA256 digests from the FIPS 180-2 test vectors. */

static const uint8_t SHA256_EMPTY[32] = {
    0xe3, 0xb0, 0xc4, 0x42, 0x98, 0xfc, 0x1c, 0x14, 0x9a, 0xfb, 0xf4, 0xc8, 0x99, 0x6f, 0xb9, 0x24,
    0x27, 0xae, 0x41, 0xe4, 0x64, 0x9b, 0x93, 0x4c, 0xa4, 0x95, 0x99, 0x1b, 0x78, 0x52, 0xb8, 0x55};

/* SHA256("abc"). */
static const uint8_t SHA256_ABC[32] = {
    0xba, 0x78, 0x16, 0xbf, 0x8f, 0x01, 0xcf, 0xea, 0x41, 0x41, 0x40, 0xde, 0x5d, 0xae, 0x22, 0x23,
    0xb0, 0x03, 0x61, 0xa3, 0x96, 0x17, 0x7a, 0x9c, 0xb4, 0x10, 0xff, 0x61, 0xf2, 0x00, 0x15, 0xad};

/* SHA256 of the 56-byte "abcdbcde...nopq" message (two blocks). */
static const uint8_t SHA256_ABC448[32] = {
    0x24, 0x8d, 0x6a, 0x61, 0xd2, 0x06, 0x38, 0xb8, 0xe5, 0xc0, 0x26, 0x93, 0x0c, 0x3e, 0x60, 0x39,
    0xa3, 0x3c, 0xe4, 0x59, 0x64, 0xff, 0x21, 0x67, 0xf6, 0xec, 0xed, 0xd4, 0x19, 0xdb, 0x06, 0xc1};

/* SHA256 of 1,000,000 repetitions of 'a'. */
static const uint8_t SHA256_MILLION_A[32] = {
    0xcd, 0xc7, 0x6e, 0x5c, 0x99, 0x14, 0xfb, 0x92, 0x81, 0xa1, 0xc7, 0xe2, 0x84, 0xd7, 0x3e, 0x67,
    0xf1, 0x80, 0x9a, 0x48, 0xa4, 0x97, 0x20, 0x0e, 0x04, 0x6d, 0x39, 0xcc, 0xc7, 0x11, 0x2c, 0xd0};

static const char ABC448[] = "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";

static void test_sha256_empty(void)
{
    uint8_t out[32];
    thinkpack_ota_sha256(NULL, 0, out);
    TEST_ASSERT_EQUAL_MEMORY(SHA256_EMPTY, out, 32);
    TEST_ASSERT_TRUE(thinkpack_ota_sha256_verify(NULL, 0, SHA256_EMPTY));
}

static void test_sha256_abc(void)
{
    const uint8_t abc[] = {'a', 'b', 'c'};
    uint8_t out[32];
    thinkpack_ota_sha256(abc, sizeof(abc), out);
    TEST_ASSERT_EQUAL_MEMORY(SHA256_ABC, out, 32);
    TEST_ASSERT_TRUE(thinkpack_ota_sha256_verify(abc, sizeof(abc), SHA256_ABC));
}

static void test_sha256_mismatch_detected(void)
{
    const uint8_t abc[] = {'a', 'b', 'c'};
    /* Expected digest of "xyz", not "abc" — must fail. */
    uint8_t wrong[32];
    memcpy(wrong, SHA256_ABC, 32);
    wrong[0] ^= 0xff;
    TEST_ASSERT_FALSE(thinkpack_ota_sha256_verify(abc, sizeof(abc), wrong));
}

static void test_incremental_empty(void)
{
    thinkpack_ota_sha256_ctx_t ctx;
    uint8_t out[32];
    thinkpack_ota_sha256_begin(&ctx);
    thinkpack_ota_sha256_finish(&ctx, out);
    TEST_ASSERT_EQUAL_MEMORY(SHA256_EMPTY, out, 32);
}

static void test_incremental_abc_split(void)
{
    /* "abc" fed one byte at a time, with a zero-length update between. */
    thinkpack_ota_sha256_ctx_t ctx;
    uint8_t out[32];
    thinkpack_ota_sha256_begin(&ctx);
    thinkpack_ota_sha256_update(&ctx, (const uint8_t *)"a", 1);
    thinkpack_ota_sha256_update(&ctx, NULL, 0);
    thinkpack_ota_sha256_update(&ctx, (const uint8_t *)"b", 1);
    thinkpack_ota_sha256_update(&ctx, (const uint8_t *)"c", 1);
    thinkpack_ota_sha256_finish(&ctx, out);
    TEST_ASSERT_EQUAL_MEMORY(SHA256_ABC, out, 32);
}

static void test_two_block_message_every_split(void)
{
    const uint8_t *msg = (const uint8_t *)ABC448;
    const size_t len = sizeof(ABC448) - 1;
    uint8_t out[32];

    thinkpack_ota_sha256(msg, len, out);
    TEST_ASSERT_EQUAL_MEMORY(SHA256_ABC448, out, 32);

    int bad = 0;
    for (size_t cut = 0; cut <= len; ++cut) {
        thinkpack_ota_sha256_ctx_t ctx;
        thinkpack_ota_sha256_begin(&ctx);
        thinkpack_ota_sha256_update(&ctx, msg, cut);
        thinkpack_ota_sha256_update(&ctx, msg + cut, len - cut);
        thinkpack_ota_sha256_finish(&ctx, out);
        if (memcmp(out, SHA256_ABC448, 32) != 0) {
            bad++;
        }
    }
    TEST_ASSERT_EQUAL(0, bad);
}

static uint8_t g_million_a[1000000];

static void test_million_a_one_shot_and_blocks(void)
{
    memset(g_million_a, 'a', sizeof(g_million_a));
    uint8_t out[32];

    thinkpack_ota_sha256(g_million_a, sizeof(g_million_a), out);
    TEST_ASSERT_EQUAL_MEMORY(SHA256_MILLION_A, out, 32);

    /* As finalize reads it back: THINKPACK_OTA_VERIFY_BLOCK pieces and a
     * short tail. */
    thinkpack_ota_sha256_ctx_t ctx;
    thinkpack_ota_sha256_begin(&ctx);
    size_t off = 0;
    while (off < sizeof(g_million_a)) {
        size_t n = sizeof(g_million_a) - off;
        if (n > THINKPACK_OTA_VERIFY_BLOCK) {
            n = THINKPACK_OTA_VERIFY_BLOCK;
        }
        thinkpack_ota_sha256_update(&ctx, g_million_a + off, n);
        off += n;
    }
    thinkpack_ota_sha256_finish(&ctx, out);
    TEST_ASSERT_EQUAL_MEMORY(SHA256_MILLION_A, out, 32);

    /* Odd-sized pieces that straddle the 64-byte block boundary. */
    thinkpack_ota_sha256_begin(&ctx);
    off = 0;
    size_t step = 1;
    while (off < sizeof(g_million_a)) {
        size_t n = sizeof(g_million_a) - off;
        if (n > step) {
            n = step;
        }
        thinkpack_ota_sha256_update(&ctx, g_million_a + off, n);
        off += n;
        step = step * 3 % 977 + 1;
    }
    thinkpack_ota_sha256_finish(&ctx, out);
    TEST_ASSERT_EQUAL_MEMORY(SHA256_MILLION_A, out, 32);
}

static void test_contexts_are_independent(void)
{
    thinkpack_ota_sha256_ctx_t a;
    thinkpack_ota_sha256_ctx_t b;
    uint8_t out_a[32];
    uint8_t out_b[32];
    thinkpack_ota_sha256_begin(&a);
    thinkpack_ota_sha256_begin(&b);
    thinkpack_ota_sha256_update(&a, (const uint8_t *)"ab", 2);
    thinkpack_ota_sha256_update(&b, (const uint8_t *)ABC448, sizeof(ABC448) - 1);
    thinkpack_ota_sha256_update(&a, (const uint8_t *)"c", 1);
    thinkpack_ota_sha256_finish(&a, out_a);
    thinkpack_ota_sha256_finish(&b, out_b);
    TEST_ASSERT_EQUAL_MEMORY(SHA256_ABC, out_a, 32);
    TEST_ASSERT_EQUAL_MEMORY(SHA256_ABC448, out_b, 32);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_sha256_empty);
    RUN_TEST(test_sha256_abc);
    RUN_TEST(test_sha256_mismatch_detected);
    RUN_TEST(test_incremental_empty);
    RUN_TEST(test_incremental_abc_split);
    RUN_TEST(test_two_block_message_every_split);
    RUN_TEST(test_million_a_one_shot_and_blocks);
    RUN_TEST(test_contexts_are_independent);
    return UNITY_END();
}
