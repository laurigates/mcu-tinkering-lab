/**
 * @file ofrep_core.c
 * @brief OFREP bulk-evaluation logic with no ESP-IDF dependency (see ofrep_core.h).
 */
#include "ofrep_core.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "cJSON.h"

/* ------------------------------------------------------------------ parse */

/* Largest integer a double holds exactly. */
#define OFREP_EXACT_INT_MAX 9007199254740992.0

static bool copy_bounded(char *dst, size_t cap, const char *src)
{
    const size_t n = strlen(src);
    if (n >= cap) {
        return false;
    }
    memcpy(dst, src, n + 1);
    return true;
}

/* Fill @p f from one `flags` entry. false: the entry is left out. */
static bool parse_entry(const cJSON *item, ofrep_flag_t *f)
{
    if (!cJSON_IsObject(item)) {
        return false;
    }
    const cJSON *key = cJSON_GetObjectItemCaseSensitive(item, "key");
    if (!cJSON_IsString(key) || key->valuestring[0] == '\0') {
        return false;
    }
    /* evaluationFailure / flagNotFound: the caller's default applies. */
    if (cJSON_GetObjectItemCaseSensitive(item, "errorCode") != NULL) {
        return false;
    }
    /* codeDefaultFlag has no value; objectFlag is not supported here. */
    const cJSON *value = cJSON_GetObjectItemCaseSensitive(item, "value");
    if (value == NULL) {
        return false;
    }

    memset(f, 0, sizeof(*f));
    if (!copy_bounded(f->key, sizeof(f->key), key->valuestring)) {
        return false;
    }
    if (cJSON_IsBool(value)) {
        f->type = OFREP_TYPE_BOOL;
        f->b = cJSON_IsTrue(value);
    } else if (cJSON_IsNumber(value)) {
        const double d = value->valuedouble;
        f->f = d;
        if (isfinite(d) && fabs(d) <= OFREP_EXACT_INT_MAX && d == floor(d)) {
            f->type = OFREP_TYPE_INT;
            f->i = (int64_t)d;
        } else {
            f->type = OFREP_TYPE_FLOAT;
        }
    } else if (cJSON_IsString(value)) {
        if (!copy_bounded(f->s, sizeof(f->s), value->valuestring)) {
            return false;
        }
        f->type = OFREP_TYPE_STRING;
    } else {
        return false; /* object, array, null */
    }

    const cJSON *variant = cJSON_GetObjectItemCaseSensitive(item, "variant");
    if (cJSON_IsString(variant)) {
        snprintf(f->variant, sizeof(f->variant), "%s", variant->valuestring);
    }
    return true;
}

ofrep_parse_t ofrep_parse_bulk(const char *body, size_t len, ofrep_set_t *out)
{
    if (out == NULL) {
        return OFREP_PARSE_ERR_SCHEMA;
    }
    memset(out, 0, sizeof(*out));
    if (body == NULL || len == 0) {
        return OFREP_PARSE_ERR_JSON;
    }
    cJSON *root = cJSON_ParseWithLength(body, len);
    if (root == NULL) {
        return OFREP_PARSE_ERR_JSON;
    }
    const cJSON *flags =
        cJSON_IsObject(root) ? cJSON_GetObjectItemCaseSensitive(root, "flags") : NULL;
    if (!cJSON_IsArray(flags)) {
        cJSON_Delete(root);
        return OFREP_PARSE_ERR_SCHEMA;
    }

    const cJSON *item = NULL;
    cJSON_ArrayForEach(item, flags)
    {
        if (out->count >= OFREP_MAX_FLAGS) {
            out->skipped++;
            continue;
        }
        ofrep_flag_t *slot = &out->flags[out->count];
        if (!parse_entry(item, slot)) {
            out->skipped++;
            continue;
        }
        bool dup = false;
        for (size_t i = 0; i < out->count; i++) {
            if (strcmp(out->flags[i].key, slot->key) == 0) {
                dup = true;
                break;
            }
        }
        if (dup) {
            out->skipped++;
            continue;
        }
        out->count++;
    }
    cJSON_Delete(root);
    return OFREP_PARSE_OK;
}

/* ---------------------------------------------------------------- lookups */

const ofrep_flag_t *ofrep_set_find(const ofrep_set_t *set, const char *key)
{
    if (set == NULL || key == NULL) {
        return NULL;
    }
    for (size_t i = 0; i < set->count; i++) {
        if (strcmp(set->flags[i].key, key) == 0) {
            return &set->flags[i];
        }
    }
    return NULL;
}

bool ofrep_set_get_bool(const ofrep_set_t *set, const char *key, bool def)
{
    const ofrep_flag_t *f = ofrep_set_find(set, key);
    return (f != NULL && f->type == OFREP_TYPE_BOOL) ? f->b : def;
}

int64_t ofrep_set_get_int(const ofrep_set_t *set, const char *key, int64_t def)
{
    const ofrep_flag_t *f = ofrep_set_find(set, key);
    return (f != NULL && f->type == OFREP_TYPE_INT) ? f->i : def;
}

double ofrep_set_get_float(const ofrep_set_t *set, const char *key, double def)
{
    const ofrep_flag_t *f = ofrep_set_find(set, key);
    return (f != NULL && (f->type == OFREP_TYPE_FLOAT || f->type == OFREP_TYPE_INT)) ? f->f : def;
}

const char *ofrep_set_get_string(const ofrep_set_t *set, const char *key, const char *def)
{
    const ofrep_flag_t *f = ofrep_set_find(set, key);
    return (f != NULL && f->type == OFREP_TYPE_STRING) ? f->s : def;
}

/* ---------------------------------------------------------------- request */

typedef struct {
    char *out;
    size_t cap;
    size_t len;
    bool overflow;
} sbuf_t;

static void sb_putc(sbuf_t *b, char c)
{
    if (b->len + 1 >= b->cap) {
        b->overflow = true;
        return;
    }
    b->out[b->len++] = c;
}

static void sb_puts(sbuf_t *b, const char *s)
{
    while (*s != '\0') {
        sb_putc(b, *s++);
    }
}

static void sb_json_string(sbuf_t *b, const char *s)
{
    static const char hex[] = "0123456789abcdef";
    sb_putc(b, '"');
    for (const unsigned char *p = (const unsigned char *)s; *p != '\0'; p++) {
        switch (*p) {
            case '"':
                sb_puts(b, "\\\"");
                break;
            case '\\':
                sb_puts(b, "\\\\");
                break;
            case '\n':
                sb_puts(b, "\\n");
                break;
            case '\r':
                sb_puts(b, "\\r");
                break;
            case '\t':
                sb_puts(b, "\\t");
                break;
            default:
                if (*p < 0x20) {
                    sb_puts(b, "\\u00");
                    sb_putc(b, hex[*p >> 4]);
                    sb_putc(b, hex[*p & 0xF]);
                } else {
                    sb_putc(b, (char)*p);
                }
        }
    }
    sb_putc(b, '"');
}

size_t ofrep_build_request(char *out, size_t cap, const char *targeting_key,
                           const ofrep_attr_t *attrs, size_t attr_count)
{
    if (out == NULL || cap == 0) {
        return 0;
    }
    sbuf_t b = {.out = out, .cap = cap};
    bool first = true;
    sb_puts(&b, "{\"context\":{");
    if (targeting_key != NULL) {
        sb_puts(&b, "\"targetingKey\":");
        sb_json_string(&b, targeting_key);
        first = false;
    }
    for (size_t i = 0; i < attr_count && attrs != NULL; i++) {
        if (attrs[i].key == NULL || attrs[i].value == NULL) {
            b.overflow = true; /* invalid: report like an overflow */
            break;
        }
        if (!first) {
            sb_putc(&b, ',');
        }
        sb_json_string(&b, attrs[i].key);
        sb_putc(&b, ':');
        sb_json_string(&b, attrs[i].value);
        first = false;
    }
    sb_puts(&b, "}}");
    if (b.overflow) {
        out[0] = '\0';
        return 0;
    }
    out[b.len] = '\0';
    return b.len;
}

/* ------------------------------------------------------------ Retry-After */

/* Days since 1970-01-01 for a proleptic Gregorian date (Howard Hinnant's
 * days_from_civil), so no libc timegm() is needed. */
static int64_t days_from_civil(int y, int m, int d)
{
    y -= m <= 2;
    const int era = (y >= 0 ? y : y - 399) / 400;
    const int yoe = y - era * 400;
    const int doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    const int doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return (int64_t)era * 146097 + doe - 719468;
}

static bool valid_ymdhms(int y, int mo, int d, int h, int mi, int s)
{
    static const int mdays[12] = {31, 29, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    if (y < 1970 || mo < 1 || mo > 12 || d < 1 || d > mdays[mo - 1]) {
        return false;
    }
    const bool leap = (y % 4 == 0 && y % 100 != 0) || y % 400 == 0;
    if (mo == 2 && d == 29 && !leap) {
        return false;
    }
    return h >= 0 && h <= 23 && mi >= 0 && mi <= 59 && s >= 0 && s <= 60;
}

static int64_t to_epoch(int y, int mo, int d, int h, int mi, int s)
{
    return days_from_civil(y, mo, d) * 86400 + h * 3600 + mi * 60 + s;
}

/* Fixed-width decimal field; false on a non-digit. */
static bool digits(const char *p, int n, int *out)
{
    int v = 0;
    for (int i = 0; i < n; i++) {
        if (!isdigit((unsigned char)p[i])) {
            return false;
        }
        v = v * 10 + (p[i] - '0');
    }
    *out = v;
    return true;
}

/* YYYY-MM-DDTHH:MM:SS[.frac](Z|+00:00|-00:00) */
static bool parse_iso(const char *p, int64_t *epoch)
{
    int y, mo, d, h, mi, s;
    if (!digits(p, 4, &y) || p[4] != '-' || !digits(p + 5, 2, &mo) || p[7] != '-' ||
        !digits(p + 8, 2, &d) || (p[10] != 'T' && p[10] != 't' && p[10] != ' ') ||
        !digits(p + 11, 2, &h) || p[13] != ':' || !digits(p + 14, 2, &mi) || p[16] != ':' ||
        !digits(p + 17, 2, &s)) {
        return false;
    }
    const char *z = p + 19;
    if (*z == '.') {
        z++;
        while (isdigit((unsigned char)*z)) {
            z++;
        }
    }
    int off_min = 0;
    if (*z == 'Z' || *z == 'z') {
        z++;
    } else if (*z == '+' || *z == '-') {
        int oh, om;
        if (!digits(z + 1, 2, &oh) || z[3] != ':' || !digits(z + 4, 2, &om)) {
            return false;
        }
        off_min = (oh * 60 + om) * (*z == '+' ? 1 : -1);
        z += 6;
    } else {
        return false;
    }
    while (*z == ' ') {
        z++;
    }
    if (*z != '\0' || !valid_ymdhms(y, mo, d, h, mi, s)) {
        return false;
    }
    *epoch = to_epoch(y, mo, d, h, mi, s) - (int64_t)off_min * 60;
    return true;
}

/* Wed, 07 Feb 2024 12:00:00 GMT */
static bool parse_imf(const char *p, int64_t *epoch)
{
    static const char months[] = "JanFebMarAprMayJunJulAugSepOctNovDec";
    if (strlen(p) < 29 || p[3] != ',' || p[4] != ' ' || p[7] != ' ' || p[11] != ' ' ||
        p[16] != ' ' || p[19] != ':' || p[22] != ':' || strncmp(p + 25, " GMT", 4) != 0) {
        return false;
    }
    int d, y, h, mi, s;
    if (!digits(p + 5, 2, &d) || !digits(p + 12, 4, &y) || !digits(p + 17, 2, &h) ||
        !digits(p + 20, 2, &mi) || !digits(p + 23, 2, &s)) {
        return false;
    }
    int mo = 0;
    for (int i = 0; i < 12; i++) {
        if (strncmp(p + 8, months + i * 3, 3) == 0) {
            mo = i + 1;
            break;
        }
    }
    const char *rest = p + 29;
    while (*rest == ' ') {
        rest++;
    }
    if (mo == 0 || *rest != '\0' || !valid_ymdhms(y, mo, d, h, mi, s)) {
        return false;
    }
    *epoch = to_epoch(y, mo, d, h, mi, s);
    return true;
}

bool ofrep_parse_retry_after(const char *value, int64_t now_epoch_s, uint32_t *out_s)
{
    if (value == NULL || out_s == NULL) {
        return false;
    }
    while (*value == ' ' || *value == '\t') {
        value++;
    }
    if (*value == '\0') {
        return false;
    }

    if (isdigit((unsigned char)*value)) {
        uint64_t v = 0;
        const char *p = value;
        while (isdigit((unsigned char)*p)) {
            if (v < UINT32_MAX) {
                v = v * 10 + (uint64_t)(*p - '0');
            }
            p++;
        }
        while (*p == ' ' || *p == '\t') {
            p++;
        }
        if (*p == '\0') {
            *out_s = v > UINT32_MAX ? UINT32_MAX : (uint32_t)v;
            return true;
        }
        /* Digits followed by more: only a date may start that way. */
    }

    if (now_epoch_s < OFREP_CLOCK_VALID_EPOCH) {
        return false;
    }
    int64_t at = 0;
    if (!parse_iso(value, &at) && !parse_imf(value, &at)) {
        return false;
    }
    const int64_t delta = at - now_epoch_s;
    *out_s = delta <= 0 ? 0 : (delta > UINT32_MAX ? UINT32_MAX : (uint32_t)delta);
    return true;
}

/* --------------------------------------------------------------- schedule */

ofrep_outcome_t ofrep_outcome_from_status(int status, bool body_ok)
{
    switch (status) {
        case 200:
            return body_ok ? OFREP_OUTCOME_UPDATED : OFREP_OUTCOME_FAILED;
        case 304:
            return OFREP_OUTCOME_NOT_MODIFIED;
        case 429:
            return OFREP_OUTCOME_RATE_LIMITED;
        case 400:
        case 401:
        case 403:
        case 404:
            return OFREP_OUTCOME_REJECTED;
        default:
            return OFREP_OUTCOME_FAILED;
    }
}

static uint32_t backoff_ms(const ofrep_sched_t *s)
{
    uint64_t d = s->min_backoff_ms;
    for (uint32_t i = 1; i < s->failures && d < s->max_backoff_ms; i++) {
        d *= 2;
    }
    return d > s->max_backoff_ms ? s->max_backoff_ms : (uint32_t)d;
}

uint32_t ofrep_sched_next(ofrep_sched_t *s, ofrep_outcome_t outcome, uint32_t retry_after_ms)
{
    switch (outcome) {
        case OFREP_OUTCOME_UPDATED:
        case OFREP_OUTCOME_NOT_MODIFIED:
            s->failures = 0;
            return s->poll_ms;
        case OFREP_OUTCOME_REJECTED:
            if (s->failures < UINT32_MAX) {
                s->failures++;
            }
            return s->max_backoff_ms;
        case OFREP_OUTCOME_RATE_LIMITED: {
            if (s->failures < UINT32_MAX) {
                s->failures++;
            }
            const uint32_t b = backoff_ms(s);
            if (retry_after_ms == 0) {
                return b;
            }
            const uint32_t ra = retry_after_ms > OFREP_RETRY_AFTER_MAX_MS ? OFREP_RETRY_AFTER_MAX_MS
                                                                          : retry_after_ms;
            return ra > b ? ra : b;
        }
        case OFREP_OUTCOME_FAILED:
        default:
            if (s->failures < UINT32_MAX) {
                s->failures++;
            }
            return backoff_ms(s);
    }
}

void ofrep_sched_reset(ofrep_sched_t *s)
{
    s->failures = 0;
}

uint32_t ofrep_fnv1a(uint32_t seed, const char *s)
{
    uint32_t h = seed;
    for (const unsigned char *p = (const unsigned char *)s; p != NULL && *p != '\0'; p++) {
        h ^= *p;
        h *= 0x01000193u;
    }
    return h;
}
