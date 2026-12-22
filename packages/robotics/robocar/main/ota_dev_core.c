/**
 * @file ota_dev_core.c
 * @brief See ota_dev_core.h.
 */

#include "ota_dev_core.h"

#include <stdio.h>
#include <string.h>

static int hex_digit(char c)
{
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'a' && c <= 'f') {
        return c - 'a' + 10;
    }
    if (c >= 'A' && c <= 'F') {
        return c - 'A' + 10;
    }
    return -1;
}

static bool parse_sha(const char *hex, size_t len, uint8_t out[OTA_DEV_SHA256_LEN])
{
    if (len != 2u * OTA_DEV_SHA256_LEN) {
        return false;
    }
    for (size_t i = 0; i < OTA_DEV_SHA256_LEN; i++) {
        const int hi = hex_digit(hex[2 * i]);
        const int lo = hex_digit(hex[2 * i + 1]);
        if (hi < 0 || lo < 0) {
            return false;
        }
        out[i] = (uint8_t)((hi << 4) | lo);
    }
    return true;
}

/** http:// followed by a host. */
static bool url_ok(const char *url, size_t len)
{
    static const char k_scheme[] = "http://";
    const size_t scheme_len = sizeof(k_scheme) - 1;
    return len > scheme_len && len <= OTA_DEV_URL_MAX && strncmp(url, k_scheme, scheme_len) == 0 &&
           url[scheme_len] != '/' && url[scheme_len] != ':';
}

/** The next space-separated word at @p *p, and its length; advances @p *p. */
static const char *next_word(const char **p, size_t *len)
{
    *p += strspn(*p, " ");
    const char *word = *p;
    *len = strcspn(word, " ");
    *p += *len;
    return word;
}

ota_dev_parse_t ota_dev_parse(const char *line, ota_dev_request_t *out)
{
    if (!line || !out) {
        return OTA_DEV_PARSE_USAGE;
    }
    size_t ota_len, dev_len, url_len, sha_len, extra_len;
    const char *p = line;
    const char *ota = next_word(&p, &ota_len);
    const char *dev = next_word(&p, &dev_len);
    const char *url = next_word(&p, &url_len);
    const char *sha = next_word(&p, &sha_len);
    (void)next_word(&p, &extra_len);
    if (ota_len != 3 || strncmp(ota, "ota", 3) != 0 || dev_len != 3 ||
        strncmp(dev, "dev", 3) != 0 || url_len == 0 || sha_len == 0 || extra_len != 0) {
        return OTA_DEV_PARSE_USAGE;
    }
    if (!url_ok(url, url_len)) {
        return OTA_DEV_PARSE_BAD_URL;
    }
    ota_dev_request_t req = {0};
    if (!parse_sha(sha, sha_len, req.sha256)) {
        return OTA_DEV_PARSE_BAD_SHA;
    }
    memcpy(req.url, url, url_len);
    *out = req;
    return OTA_DEV_PARSE_OK;
}

const char *ota_dev_parse_reason(ota_dev_parse_t result)
{
    switch (result) {
        case OTA_DEV_PARSE_OK:
            return "ok";
        case OTA_DEV_PARSE_BAD_URL:
            return "bad_url";
        case OTA_DEV_PARSE_BAD_SHA:
            return "bad_sha";
        case OTA_DEV_PARSE_USAGE:
        default:
            return "usage";
    }
}

void ota_dev_sha_tag(const uint8_t sha256[OTA_DEV_SHA256_LEN], char out[OTA_DEV_SHA_TAG_LEN + 1])
{
    for (size_t i = 0; i < OTA_DEV_SHA_TAG_LEN / 2; i++) {
        snprintf(out + 2 * i, 3, "%02x", sha256[i]);
    }
}

ota_dev_trial_t ota_dev_trial_step(uint32_t elapsed_ms, bool mqtt_connected)
{
    if (mqtt_connected && elapsed_ms >= OTA_DEV_TRIAL_STABLE_MS) {
        return OTA_DEV_TRIAL_CONFIRM;
    }
    return elapsed_ms >= OTA_DEV_TRIAL_DEADLINE_MS ? OTA_DEV_TRIAL_REVERT : OTA_DEV_TRIAL_WAIT;
}
