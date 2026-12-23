/**
 * @file test_sender.c
 * @brief Host tests for the sender helpers: chunk count, manifest and chunk
 *        builders, semver parsing, box names, the push command parser and
 *        the release URL builder.
 */

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#include "thinkpack_ota.h"
#include "thinkpack_protocol.h"
#include "unity_compat.h"

/* Deterministic, non-repeating-per-chunk test image. */
static uint8_t *make_image(size_t len)
{
    uint8_t *img = (uint8_t *)malloc(len ? len : 1);
    if (!img) {
        abort();
    }
    for (size_t i = 0; i < len; ++i) {
        img[i] = (uint8_t)((i * 31u) ^ (i >> 8));
    }
    return img;
}

/* ------------------------------------------------------------------ */
/* chunk_count                                                         */
/* ------------------------------------------------------------------ */

static void test_chunk_count_edges(void)
{
    TEST_ASSERT_EQUAL(0, thinkpack_ota_chunk_count(0));
    TEST_ASSERT_EQUAL(1, thinkpack_ota_chunk_count(1));
    TEST_ASSERT_EQUAL(1, thinkpack_ota_chunk_count(THINKPACK_OTA_CHUNK_DATA_MAX));
    TEST_ASSERT_EQUAL(2, thinkpack_ota_chunk_count(THINKPACK_OTA_CHUNK_DATA_MAX + 1));
    TEST_ASSERT_EQUAL(THINKPACK_OTA_MAX_CHUNKS,
                      thinkpack_ota_chunk_count(THINKPACK_OTA_MAX_IMAGE_SIZE));
    TEST_ASSERT_EQUAL(0, thinkpack_ota_chunk_count(THINKPACK_OTA_MAX_IMAGE_SIZE + 1));
    TEST_ASSERT_EQUAL(0, thinkpack_ota_chunk_count(0xFFFFFFFFu));
}

/* ------------------------------------------------------------------ */
/* build_manifest                                                      */
/* ------------------------------------------------------------------ */

static void check_manifest_for_len(size_t len)
{
    uint8_t *img = make_image(len);
    ota_manifest_payload_t m;
    memset(&m, 0xAA, sizeof(m));
    uint8_t mask = (uint8_t)(1u << BOX_GLOWBUG);
    TEST_ASSERT_EQUAL(THINKPACK_OTA_ERR_NONE,
                      thinkpack_ota_build_manifest(img, len, 0x010203u, mask, &m));
    TEST_ASSERT_EQUAL(THINKPACK_OTA_ERR_NONE, thinkpack_ota_manifest_validate(&m));
    TEST_ASSERT_EQUAL(0x010203u, m.version);
    TEST_ASSERT_EQUAL(len, m.total_size);
    TEST_ASSERT_EQUAL(thinkpack_ota_chunk_count((uint32_t)len), m.chunk_count);
    TEST_ASSERT_EQUAL(mask, m.target_box_mask);
    TEST_ASSERT_EQUAL(0, m.reserved);
    TEST_ASSERT_TRUE(thinkpack_ota_manifest_targets_box(m.target_box_mask, BOX_GLOWBUG));
    TEST_ASSERT_FALSE(thinkpack_ota_manifest_targets_box(m.target_box_mask, BOX_BOOMBOX));
    uint8_t sha[32];
    thinkpack_ota_sha256(img, len, sha);
    TEST_ASSERT_EQUAL_MEMORY(sha, m.sha256, 32);
    free(img);
}

static void test_build_manifest_valid_sizes(void)
{
    check_manifest_for_len(1);
    check_manifest_for_len(THINKPACK_OTA_CHUNK_DATA_MAX);
    check_manifest_for_len(THINKPACK_OTA_CHUNK_DATA_MAX + 1);
    check_manifest_for_len(830000);
}

static void test_build_manifest_rejects_bad_input(void)
{
    uint8_t img[4] = {0xE9, 1, 2, 3};
    ota_manifest_payload_t m;
    TEST_ASSERT_EQUAL(THINKPACK_OTA_ERR_MANIFEST_INVALID,
                      thinkpack_ota_build_manifest(img, sizeof(img), 0, 0x04, &m));
    TEST_ASSERT_EQUAL(THINKPACK_OTA_ERR_MANIFEST_INVALID,
                      thinkpack_ota_build_manifest(NULL, sizeof(img), 1, 0x04, &m));
    TEST_ASSERT_EQUAL(THINKPACK_OTA_ERR_MANIFEST_INVALID,
                      thinkpack_ota_build_manifest(img, 0, 1, 0x04, &m));
    TEST_ASSERT_EQUAL(THINKPACK_OTA_ERR_MANIFEST_INVALID,
                      thinkpack_ota_build_manifest(img, sizeof(img), 1, 0x04, NULL));
    /* Oversize: the length alone is checked before the image is read. */
    TEST_ASSERT_EQUAL(
        THINKPACK_OTA_ERR_MANIFEST_INVALID,
        thinkpack_ota_build_manifest(img, (size_t)THINKPACK_OTA_MAX_IMAGE_SIZE + 1, 1, 0x04, &m));
}

/* ------------------------------------------------------------------ */
/* build_chunk                                                         */
/* ------------------------------------------------------------------ */

static void test_build_chunk_first_middle_last(void)
{
    const size_t len = 2 * THINKPACK_OTA_CHUNK_DATA_MAX + 17; /* 3 chunks */
    uint8_t *img = make_image(len);
    ota_chunk_payload_t c;
    const size_t hdr = offsetof(ota_chunk_payload_t, data);

    TEST_ASSERT_EQUAL(hdr + THINKPACK_OTA_CHUNK_DATA_MAX,
                      thinkpack_ota_build_chunk(img, len, 0, &c));
    TEST_ASSERT_EQUAL(0, c.chunk_index);
    TEST_ASSERT_EQUAL(THINKPACK_OTA_CHUNK_DATA_MAX, c.data_len);
    TEST_ASSERT_EQUAL_MEMORY(img, c.data, THINKPACK_OTA_CHUNK_DATA_MAX);

    TEST_ASSERT_EQUAL(hdr + THINKPACK_OTA_CHUNK_DATA_MAX,
                      thinkpack_ota_build_chunk(img, len, 1, &c));
    TEST_ASSERT_EQUAL(1, c.chunk_index);
    TEST_ASSERT_EQUAL(THINKPACK_OTA_CHUNK_DATA_MAX, c.data_len);
    TEST_ASSERT_EQUAL_MEMORY(img + THINKPACK_OTA_CHUNK_DATA_MAX, c.data,
                             THINKPACK_OTA_CHUNK_DATA_MAX);

    TEST_ASSERT_EQUAL(hdr + 17, thinkpack_ota_build_chunk(img, len, 2, &c));
    TEST_ASSERT_EQUAL(2, c.chunk_index);
    TEST_ASSERT_EQUAL(17, c.data_len);
    TEST_ASSERT_EQUAL_MEMORY(img + 2 * THINKPACK_OTA_CHUNK_DATA_MAX, c.data, 17);

    TEST_ASSERT_EQUAL(0, thinkpack_ota_build_chunk(img, len, 3, &c));
    TEST_ASSERT_EQUAL(0, thinkpack_ota_build_chunk(img, len, 0xFFFF, &c));
    TEST_ASSERT_EQUAL(0, thinkpack_ota_build_chunk(NULL, len, 0, &c));
    TEST_ASSERT_EQUAL(0, thinkpack_ota_build_chunk(img, len, 0, NULL));
    TEST_ASSERT_EQUAL(0, thinkpack_ota_build_chunk(img, 0, 0, &c));
    free(img);
}

static void test_build_chunk_reassembles_image(void)
{
    const size_t len = 830000;
    uint8_t *img = make_image(len);
    uint8_t *out = (uint8_t *)calloc(1, len);
    if (!out) {
        abort();
    }
    uint16_t n = thinkpack_ota_chunk_count((uint32_t)len);
    size_t total = 0;
    int bad = 0;
    for (uint16_t i = 0; i < n; ++i) {
        ota_chunk_payload_t c;
        size_t sent = thinkpack_ota_build_chunk(img, len, i, &c);
        if (sent != offsetof(ota_chunk_payload_t, data) + c.data_len || c.chunk_index != i) {
            bad++;
            continue;
        }
        memcpy(out + (size_t)i * THINKPACK_OTA_CHUNK_DATA_MAX, c.data, c.data_len);
        total += c.data_len;
    }
    TEST_ASSERT_EQUAL(0, bad);
    TEST_ASSERT_EQUAL(len, total);
    TEST_ASSERT_EQUAL_MEMORY(img, out, len);
    free(img);
    free(out);
}

/* ------------------------------------------------------------------ */
/* semver                                                              */
/* ------------------------------------------------------------------ */

static void test_semver_to_u32(void)
{
    TEST_ASSERT_EQUAL(0x010203u, thinkpack_ota_semver_to_u32("1.2.3"));
    TEST_ASSERT_EQUAL(0x010203u, thinkpack_ota_semver_to_u32("v1.2.3"));
    TEST_ASSERT_EQUAL(0x000001u, thinkpack_ota_semver_to_u32("0.0.1"));
    TEST_ASSERT_EQUAL(0x010203u, thinkpack_ota_semver_to_u32("1.2.3-rc1"));
    TEST_ASSERT_EQUAL(0x00FF00u, thinkpack_ota_semver_to_u32("0.255.0"));
    TEST_ASSERT_EQUAL(0xFFFF0000u, thinkpack_ota_semver_to_u32("65535.0.0"));
    TEST_ASSERT_EQUAL(0x01000000u, thinkpack_ota_semver_to_u32("256.0.0"));
    TEST_ASSERT_EQUAL(0, thinkpack_ota_semver_to_u32("65536.0.0"));
    TEST_ASSERT_EQUAL(0, thinkpack_ota_semver_to_u32(""));
    TEST_ASSERT_EQUAL(0, thinkpack_ota_semver_to_u32(NULL));
    TEST_ASSERT_EQUAL(0, thinkpack_ota_semver_to_u32("1.2"));
    TEST_ASSERT_EQUAL(0, thinkpack_ota_semver_to_u32("1.2.3.4"));
    TEST_ASSERT_EQUAL(0, thinkpack_ota_semver_to_u32("1.256.0"));
    TEST_ASSERT_EQUAL(0, thinkpack_ota_semver_to_u32("1.2.256"));
    TEST_ASSERT_EQUAL(0, thinkpack_ota_semver_to_u32("0.0.0"));
    TEST_ASSERT_EQUAL(0, thinkpack_ota_semver_to_u32("a.b.c"));
    TEST_ASSERT_EQUAL(0, thinkpack_ota_semver_to_u32("1..3"));
    TEST_ASSERT_EQUAL(0, thinkpack_ota_semver_to_u32("1.2.3x"));
    TEST_ASSERT_EQUAL(0, thinkpack_ota_semver_to_u32("1.2.3-"));
    TEST_ASSERT_EQUAL(0, thinkpack_ota_semver_to_u32("-1.2.3"));
    TEST_ASSERT_EQUAL(0, thinkpack_ota_semver_to_u32("99999999999.0.0"));
}

/* ------------------------------------------------------------------ */
/* box names                                                           */
/* ------------------------------------------------------------------ */

static void test_box_type_from_name(void)
{
    TEST_ASSERT_EQUAL(BOX_GLOWBUG, thinkpack_ota_box_type_from_name("glowbug"));
    TEST_ASSERT_EQUAL(BOX_BOOMBOX, thinkpack_ota_box_type_from_name("boombox"));
    TEST_ASSERT_EQUAL(BOX_CHATTERBOX, thinkpack_ota_box_type_from_name("chatterbox"));
    TEST_ASSERT_EQUAL(BOX_FINDERBOX, thinkpack_ota_box_type_from_name("finderbox"));
    TEST_ASSERT_EQUAL(BOX_UNKNOWN, thinkpack_ota_box_type_from_name("brainbox"));
    TEST_ASSERT_EQUAL(BOX_UNKNOWN, thinkpack_ota_box_type_from_name("Glowbug"));
    TEST_ASSERT_EQUAL(BOX_UNKNOWN, thinkpack_ota_box_type_from_name("glowbugs"));
    TEST_ASSERT_EQUAL(BOX_UNKNOWN, thinkpack_ota_box_type_from_name(""));
    TEST_ASSERT_EQUAL(BOX_UNKNOWN, thinkpack_ota_box_type_from_name(NULL));
}

/* ------------------------------------------------------------------ */
/* parse_push_command                                                  */
/* ------------------------------------------------------------------ */

static void test_parse_push_good_line(void)
{
    thinkpack_ota_push_cmd_t cmd;
    memset(&cmd, 0x5A, sizeof(cmd));
    TEST_ASSERT_TRUE(thinkpack_ota_parse_push_command("OTA-PUSH glowbug 0.3.1\r\n", &cmd));
    TEST_ASSERT_EQUAL(BOX_GLOWBUG, cmd.box_type);
    TEST_ASSERT_EQUAL_STRING("glowbug", cmd.box_name);
    TEST_ASSERT_EQUAL_STRING("0.3.1", cmd.version);
}

static void test_parse_push_extra_spaces_and_v(void)
{
    thinkpack_ota_push_cmd_t cmd;
    TEST_ASSERT_TRUE(
        thinkpack_ota_parse_push_command("  OTA-PUSH   chatterbox \t v1.10.200  \n", &cmd));
    TEST_ASSERT_EQUAL(BOX_CHATTERBOX, cmd.box_type);
    TEST_ASSERT_EQUAL_STRING("chatterbox", cmd.box_name);
    TEST_ASSERT_EQUAL_STRING("1.10.200", cmd.version);
}

static void test_parse_push_rejects(void)
{
    thinkpack_ota_push_cmd_t cmd;
    TEST_ASSERT_FALSE(thinkpack_ota_parse_push_command("OTA-PULL glowbug 0.3.1", &cmd));
    TEST_ASSERT_FALSE(thinkpack_ota_parse_push_command("OTA-PUSH-ALL", &cmd));
    TEST_ASSERT_FALSE(thinkpack_ota_parse_push_command("OTA-PUSHglowbug 0.3.1", &cmd));
    TEST_ASSERT_FALSE(thinkpack_ota_parse_push_command("ota-push glowbug 0.3.1", &cmd));
    TEST_ASSERT_FALSE(thinkpack_ota_parse_push_command("OTA-PUSH glowbug", &cmd));
    TEST_ASSERT_FALSE(thinkpack_ota_parse_push_command("OTA-PUSH glowbug \r\n", &cmd));
    TEST_ASSERT_FALSE(thinkpack_ota_parse_push_command("OTA-PUSH", &cmd));
    TEST_ASSERT_FALSE(thinkpack_ota_parse_push_command("OTA-PUSH toaster 0.3.1", &cmd));
    TEST_ASSERT_FALSE(thinkpack_ota_parse_push_command("OTA-PUSH brainbox 0.3.1", &cmd));
    TEST_ASSERT_FALSE(
        thinkpack_ota_parse_push_command("OTA-PUSH glowbugglowbugglowbug 0.3.1", &cmd));
    TEST_ASSERT_FALSE(
        thinkpack_ota_parse_push_command("OTA-PUSH glowbug 1.2.3-averylongsuffix", &cmd));
    TEST_ASSERT_FALSE(thinkpack_ota_parse_push_command("OTA-PUSH glowbug 0.0.0", &cmd));
    TEST_ASSERT_FALSE(thinkpack_ota_parse_push_command("OTA-PUSH glowbug vv0.3.1", &cmd));
    TEST_ASSERT_FALSE(thinkpack_ota_parse_push_command("OTA-PUSH glowbug 1.2", &cmd));
    TEST_ASSERT_FALSE(thinkpack_ota_parse_push_command("OTA-PUSH glowbug 0.3.1 extra", &cmd));
    TEST_ASSERT_FALSE(thinkpack_ota_parse_push_command("", &cmd));
    TEST_ASSERT_FALSE(thinkpack_ota_parse_push_command(NULL, &cmd));
    TEST_ASSERT_FALSE(thinkpack_ota_parse_push_command("OTA-PUSH glowbug 0.3.1", NULL));
}

/* ------------------------------------------------------------------ */
/* release_url                                                         */
/* ------------------------------------------------------------------ */

static void test_release_url(void)
{
    thinkpack_ota_push_cmd_t cmd;
    TEST_ASSERT_TRUE(thinkpack_ota_parse_push_command("OTA-PUSH finderbox 0.4.0", &cmd));
    char buf[256];
    TEST_ASSERT_EQUAL(ESP_OK, thinkpack_ota_release_url("laurigates", "mcu-tinkering-lab", &cmd,
                                                        buf, sizeof(buf)));
    const char *want = "https://github.com/laurigates/mcu-tinkering-lab/releases/download/"
                       "thinkpack-finderbox-v0.4.0/thinkpack-finderbox.bin";
    TEST_ASSERT_EQUAL_STRING(want, buf);

    /* Exactly fits (strlen + NUL), then one byte short. */
    char exact[256];
    size_t need = strlen(want) + 1;
    TEST_ASSERT_EQUAL(
        ESP_OK, thinkpack_ota_release_url("laurigates", "mcu-tinkering-lab", &cmd, exact, need));
    TEST_ASSERT_EQUAL_STRING(want, exact);
    TEST_ASSERT_EQUAL(
        ESP_ERR_INVALID_SIZE,
        thinkpack_ota_release_url("laurigates", "mcu-tinkering-lab", &cmd, exact, need - 1));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_SIZE,
                      thinkpack_ota_release_url("laurigates", "mcu-tinkering-lab", &cmd, buf, 16));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG,
                      thinkpack_ota_release_url(NULL, "mcu-tinkering-lab", &cmd, buf, sizeof(buf)));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG,
                      thinkpack_ota_release_url("laurigates", NULL, &cmd, buf, sizeof(buf)));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG,
                      thinkpack_ota_release_url("laurigates", "mcu-tinkering-lab", NULL, buf, 64));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG,
                      thinkpack_ota_release_url("laurigates", "mcu-tinkering-lab", &cmd, NULL, 64));
}

/* ------------------------------------------------------------------ */
/* Carousel: sender builders into the receiver state machine           */
/* ------------------------------------------------------------------ */

#define CAROUSEL_LEN 50000u

static uint8_t g_carousel_src[CAROUSEL_LEN];
static uint8_t g_carousel_flash[CAROUSEL_LEN];

static esp_err_t ram_write(void *ctx, uint32_t off, const uint8_t *d, size_t n)
{
    (void)ctx;
    memcpy(g_carousel_flash + off, d, n);
    return ESP_OK;
}

static esp_err_t ram_read(void *ctx, uint32_t off, uint8_t *d, size_t n)
{
    (void)ctx;
    memcpy(d, g_carousel_flash + off, n);
    return ESP_OK;
}

/* A lossy first pass leaves gaps; a repeated identical manifest keeps the
 * session, and the second pass fills them in. */
static void test_carousel_second_pass_fills_gaps(void)
{
    for (size_t i = 0; i < CAROUSEL_LEN; ++i) {
        g_carousel_src[i] = (uint8_t)(i * 31u + 5u);
    }
    memset(g_carousel_flash, 0xFF, sizeof(g_carousel_flash));

    ota_manifest_payload_t m;
    TEST_ASSERT_EQUAL(THINKPACK_OTA_ERR_NONE,
                      thinkpack_ota_build_manifest(g_carousel_src, CAROUSEL_LEN, 0x010203u,
                                                   1u << BOX_GLOWBUG, &m));
    uint16_t n = m.chunk_count;
    uint32_t bitmap[(THINKPACK_OTA_MAX_CHUNKS + 31) / 32];
    thinkpack_ota_sink_t sink = {.write = ram_write, .read = ram_read, .ctx = NULL};
    thinkpack_ota_chunk_state_t st;
    TEST_ASSERT_EQUAL(ESP_OK, thinkpack_ota_chunk_state_init(&st, &m, &sink, bitmap,
                                                             sizeof(bitmap) / sizeof(bitmap[0])));

    ota_chunk_payload_t c;
    for (uint16_t i = 0; i < n; ++i) {
        if (i % 7u == 3u) {
            continue; /* lost in pass 1 */
        }
        TEST_ASSERT_TRUE(thinkpack_ota_build_chunk(g_carousel_src, CAROUSEL_LEN, i, &c) > 0);
        TEST_ASSERT_EQUAL(THINKPACK_OTA_ERR_NONE, thinkpack_ota_chunk_state_update(&st, &c));
    }
    TEST_ASSERT_FALSE(thinkpack_ota_chunk_state_is_complete(&st));
    TEST_ASSERT_EQUAL(THINKPACK_OTA_ERR_CHUNK_MISSING, thinkpack_ota_chunk_state_finalize(&st));

    ota_manifest_payload_t again;
    TEST_ASSERT_EQUAL(THINKPACK_OTA_ERR_NONE,
                      thinkpack_ota_build_manifest(g_carousel_src, CAROUSEL_LEN, 0x010203u,
                                                   1u << BOX_GLOWBUG, &again));
    TEST_ASSERT_TRUE(thinkpack_ota_chunk_state_matches(&st, &again));

    for (uint16_t i = 0; i < n; ++i) {
        TEST_ASSERT_TRUE(thinkpack_ota_build_chunk(g_carousel_src, CAROUSEL_LEN, i, &c) > 0);
        TEST_ASSERT_EQUAL(THINKPACK_OTA_ERR_NONE, thinkpack_ota_chunk_state_update(&st, &c));
    }
    TEST_ASSERT_TRUE(thinkpack_ota_chunk_state_is_complete(&st));
    TEST_ASSERT_EQUAL(THINKPACK_OTA_ERR_NONE, thinkpack_ota_chunk_state_finalize(&st));
    TEST_ASSERT_EQUAL_MEMORY(g_carousel_src, g_carousel_flash, CAROUSEL_LEN);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_chunk_count_edges);
    RUN_TEST(test_build_manifest_valid_sizes);
    RUN_TEST(test_build_manifest_rejects_bad_input);
    RUN_TEST(test_build_chunk_first_middle_last);
    RUN_TEST(test_build_chunk_reassembles_image);
    RUN_TEST(test_semver_to_u32);
    RUN_TEST(test_box_type_from_name);
    RUN_TEST(test_parse_push_good_line);
    RUN_TEST(test_parse_push_extra_spaces_and_v);
    RUN_TEST(test_parse_push_rejects);
    RUN_TEST(test_release_url);
    RUN_TEST(test_carousel_second_pass_fills_gaps);
    return UNITY_END();
}
