/**
 * @file sender.c
 * @brief Pure-logic helpers for the Brainbox OTA sender: manifest and chunk
 *        builders, semver parsing, the `OTA-PUSH` console command parser and
 *        the GitHub release URL builder. Host-testable; no ESP headers.
 */

#include <stdio.h>
#include <string.h>

#include "thinkpack_ota.h"

/* ------------------------------------------------------------------ */
/* Chunking                                                            */
/* ------------------------------------------------------------------ */

uint16_t thinkpack_ota_chunk_count(uint32_t total_size)
{
    if (total_size == 0 || total_size > THINKPACK_OTA_MAX_IMAGE_SIZE) {
        return 0;
    }
    uint32_t n = (total_size + THINKPACK_OTA_CHUNK_DATA_MAX - 1u) / THINKPACK_OTA_CHUNK_DATA_MAX;
    return n > THINKPACK_OTA_MAX_CHUNKS ? 0 : (uint16_t)n;
}

thinkpack_ota_error_t thinkpack_ota_build_manifest(const uint8_t *image, size_t len,
                                                   uint32_t version, uint8_t target_box_mask,
                                                   ota_manifest_payload_t *out)
{
    if (image == NULL || out == NULL || version == 0 || len > THINKPACK_OTA_MAX_IMAGE_SIZE) {
        return THINKPACK_OTA_ERR_MANIFEST_INVALID;
    }
    uint16_t chunks = thinkpack_ota_chunk_count((uint32_t)len);
    if (chunks == 0) {
        return THINKPACK_OTA_ERR_MANIFEST_INVALID;
    }
    memset(out, 0, sizeof(*out));
    out->version = version;
    out->total_size = (uint32_t)len;
    out->chunk_count = chunks;
    out->target_box_mask = target_box_mask;
    thinkpack_ota_sha256(image, len, out->sha256);
    return THINKPACK_OTA_ERR_NONE;
}

size_t thinkpack_ota_build_chunk(const uint8_t *image, size_t len, uint16_t idx,
                                 ota_chunk_payload_t *out)
{
    if (image == NULL || out == NULL) {
        return 0;
    }
    size_t offset = (size_t)idx * THINKPACK_OTA_CHUNK_DATA_MAX;
    if (offset >= len) {
        return 0;
    }
    size_t take = len - offset;
    if (take > THINKPACK_OTA_CHUNK_DATA_MAX) {
        take = THINKPACK_OTA_CHUNK_DATA_MAX;
    }
    memset(out, 0, sizeof(*out));
    out->chunk_index = idx;
    out->data_len = (uint8_t)take;
    memcpy(out->data, image + offset, take);
    return offsetof(ota_chunk_payload_t, data) + take;
}

/* ------------------------------------------------------------------ */
/* Versions and box names                                              */
/* ------------------------------------------------------------------ */

/* Parse a run of decimal digits at *p into *out (capped at @p max).
 * Advances *p past the digits. Returns false on no digits or overflow. */
static bool parse_field(const char **p, uint32_t max, uint32_t *out)
{
    const char *s = *p;
    uint32_t v = 0;
    if (*s < '0' || *s > '9') {
        return false;
    }
    while (*s >= '0' && *s <= '9') {
        v = v * 10u + (uint32_t)(*s - '0');
        if (v > max) {
            return false;
        }
        s++;
    }
    *p = s;
    *out = v;
    return true;
}

static bool is_suffix_char(char c)
{
    return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '.' ||
           c == '-';
}

uint32_t thinkpack_ota_semver_to_u32(const char *semver)
{
    if (semver == NULL) {
        return 0;
    }
    const char *p = semver;
    if (*p == 'v') {
        p++;
    }
    uint32_t major = 0;
    uint32_t minor = 0;
    uint32_t patch = 0;
    if (!parse_field(&p, 0xFFFFu, &major) || *p++ != '.' || !parse_field(&p, 0xFFu, &minor) ||
        *p++ != '.' || !parse_field(&p, 0xFFu, &patch)) {
        return 0;
    }
    if (*p == '-') {
        p++;
        if (*p == '\0') {
            return 0;
        }
        while (*p != '\0') {
            if (!is_suffix_char(*p++)) {
                return 0;
            }
        }
    } else if (*p != '\0') {
        return 0;
    }
    return (major << 16) | (minor << 8) | patch;
}

uint8_t thinkpack_ota_box_type_from_name(const char *name)
{
    static const struct {
        const char *name;
        uint8_t type;
    } k_boxes[] = {
        {"chatterbox", BOX_CHATTERBOX},
        {"glowbug", BOX_GLOWBUG},
        {"boombox", BOX_BOOMBOX},
        {"finderbox", BOX_FINDERBOX},
    };
    if (name == NULL) {
        return BOX_UNKNOWN;
    }
    for (size_t i = 0; i < sizeof(k_boxes) / sizeof(k_boxes[0]); ++i) {
        if (strcmp(name, k_boxes[i].name) == 0) {
            return k_boxes[i].type;
        }
    }
    return BOX_UNKNOWN;
}

/* ------------------------------------------------------------------ */
/* Console command                                                     */
/* ------------------------------------------------------------------ */

static bool is_space(char c)
{
    return c == ' ' || c == '\t' || c == '\r' || c == '\n';
}

/* Copy the next whitespace-delimited token at *p into @p dst (capacity
 * @p cap including the NUL). Returns false when there is no token or it
 * does not fit. */
static bool next_token(const char **p, char *dst, size_t cap)
{
    const char *s = *p;
    while (is_space(*s)) {
        s++;
    }
    size_t n = 0;
    while (*s != '\0' && !is_space(*s)) {
        if (n + 1 >= cap) {
            return false;
        }
        dst[n++] = *s++;
    }
    dst[n] = '\0';
    *p = s;
    return n > 0;
}

bool thinkpack_ota_parse_push_command(const char *line, thinkpack_ota_push_cmd_t *out)
{
    if (line == NULL || out == NULL) {
        return false;
    }
    const char *p = line;
    char verb[12];
    char box[THINKPACK_BOX_NAME_LEN];
    char version[sizeof(out->version) + 1]; /* room for a leading 'v' */
    char extra[2];

    if (!next_token(&p, verb, sizeof(verb)) || strcmp(verb, "OTA-PUSH") != 0) {
        return false;
    }
    if (!next_token(&p, box, sizeof(box)) || !next_token(&p, version, sizeof(version))) {
        return false;
    }
    if (next_token(&p, extra, sizeof(extra)) || *p != '\0') {
        return false; /* trailing token (a too-long one leaves *p mid-token) */
    }

    uint8_t type = thinkpack_ota_box_type_from_name(box);
    if (type == BOX_UNKNOWN) {
        return false;
    }
    const char *ver = version[0] == 'v' ? version + 1 : version;
    if (ver[0] == 'v' || strlen(ver) >= sizeof(out->version) ||
        thinkpack_ota_semver_to_u32(ver) == 0) {
        return false;
    }

    memset(out, 0, sizeof(*out));
    out->box_type = type;
    memcpy(out->box_name, box, strlen(box) + 1);
    memcpy(out->version, ver, strlen(ver) + 1);
    return true;
}

esp_err_t thinkpack_ota_release_url(const char *org, const char *repo,
                                    const thinkpack_ota_push_cmd_t *cmd, char *buf, size_t buf_len)
{
    if (org == NULL || repo == NULL || cmd == NULL || buf == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    int n = snprintf(buf, buf_len,
                     "https://github.com/%s/%s/releases/download/thinkpack-%s-v%s/thinkpack-%s.bin",
                     org, repo, cmd->box_name, cmd->version, cmd->box_name);
    if (n < 0 || (size_t)n >= buf_len) {
        if (buf_len > 0) {
            buf[0] = '\0';
        }
        return ESP_ERR_INVALID_SIZE;
    }
    return ESP_OK;
}
