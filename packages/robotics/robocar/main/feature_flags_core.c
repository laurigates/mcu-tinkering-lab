/**
 * @file feature_flags_core.c
 * @brief See feature_flags_core.h.
 */
#include "feature_flags_core.h"

#include <string.h>

bool feature_flags_url_valid(const char *url)
{
    if (url == NULL) {
        return false;
    }
    const size_t len = strlen(url);
    if (len >= FEATURE_FLAGS_URL_MAX) {
        return false;
    }
    const char *host = NULL;
    if (strncmp(url, "http://", 7) == 0) {
        host = url + 7;
    } else if (strncmp(url, "https://", 8) == 0) {
        host = url + 8;
    } else {
        return false;
    }
    if (*host == '\0' || *host == '/' || *host == ':') {
        return false;
    }
    for (const char *p = url; *p != '\0'; p++) {
        if (*p <= ' ' || *p > '~') {
            return false;
        }
    }
    /* Origin only: a single trailing slash is tolerated, any other path,
     * query or fragment is not. */
    const char *slash = strchr(host, '/');
    if (slash != NULL && slash[1] != '\0') {
        return false;
    }
    return strpbrk(host, "?#@") == NULL;
}

bool feature_flag_latch_update(feature_flag_latch_t *latch, bool value)
{
    if (latch->applied && latch->value == value) {
        return false;
    }
    latch->applied = true;
    latch->value = value;
    return true;
}

bool feature_flag_int_latch_update(feature_flag_int_latch_t *latch, int value)
{
    if (latch->applied && latch->value == value) {
        return false;
    }
    latch->applied = true;
    latch->value = value;
    return true;
}
