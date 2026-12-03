/**
 * @file ofrep_client.c
 * @brief OFREP poll task, HTTP and NVS cache around ofrep_core.c (see ofrep_client.h).
 */
#include "ofrep_client.h"

#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/time.h>
#include <time.h>

#include "esp_crt_bundle.h"
#include "esp_heap_caps.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"
#include "sdkconfig.h"

static const char *TAG = "ofrep";

#define OFREP_PATH "/ofrep/v1/evaluate/flags"
#define OFREP_NVS_NAMESPACE "ofrep"
#define OFREP_NVS_KEY_CTX "ctx"
#define OFREP_NVS_KEY_BODY "body"
#define OFREP_NVS_KEY_ETAG "etag"
#define OFREP_MIN_BACKOFF_MS 5000u
/* esp_http_client's default header buffer is 512 bytes; the ETag and a long
 * Authorization header both fit in 1 kB. */
#define OFREP_HTTP_BUFFER 1024

/* ----------------------------------------------------------------- state */

static SemaphoreHandle_t s_mutex;
static StaticSemaphore_t s_mutex_buf;
static TaskHandle_t s_task;

/* Two sets, swapped under the mutex: the task parses into s_next while the
 * getters read s_cur. Heap (PSRAM when there is some), not .bss. */
static ofrep_set_t *s_cur;
static ofrep_set_t *s_next;

static char *s_url;
static char *s_request;
static size_t s_request_len;
static char *s_api_key;
static char *s_bearer;
static uint32_t s_timeout_ms;
static uint32_t s_ctx_hash;
static ofrep_change_cb_t s_on_change;
static void *s_cb_ctx;

static ofrep_sched_t s_sched;
static ofrep_source_t s_source;
static char s_etag[OFREP_ETAG_MAX];
static uint32_t s_cached_body_hash; /* body last written to NVS */
static int s_last_status;
static int64_t s_last_attempt_ms;
static int64_t s_last_success_ms;
static int64_t s_next_due_ms;
static int64_t s_not_before_ms; /* Retry-After end; a refresh waits it out */

/* Filled by the HTTP event handler during one fetch. */
typedef struct {
    char etag[OFREP_ETAG_MAX];
    char retry_after[64];
} fetch_headers_t;

static int64_t now_ms(void)
{
    return esp_timer_get_time() / 1000;
}

static void *alloc_prefer_psram(size_t n)
{
    void *p = heap_caps_calloc(1, n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    return p != NULL ? p : calloc(1, n);
}

static char *dup_or_null(const char *s)
{
    return (s != NULL && s[0] != '\0') ? strdup(s) : NULL;
}

/* --------------------------------------------------------------- NVS cache */

static uint32_t body_hash(const char *body, size_t len)
{
    uint32_t h = OFREP_FNV_SEED;
    for (size_t i = 0; i < len; i++) {
        h ^= (unsigned char)body[i];
        h *= 0x01000193u;
    }
    return h;
}

static void cache_load(size_t max_body)
{
    nvs_handle_t h;
    if (nvs_open(OFREP_NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) {
        return; /* first boot: no namespace yet */
    }
    uint32_t ctx = 0;
    size_t len = 0;
    if (nvs_get_u32(h, OFREP_NVS_KEY_CTX, &ctx) != ESP_OK || ctx != s_ctx_hash) {
        ESP_LOGI(TAG, "cache is for another server or context — not used");
        nvs_close(h);
        return;
    }
    if (nvs_get_blob(h, OFREP_NVS_KEY_BODY, NULL, &len) != ESP_OK || len == 0 || len > max_body) {
        nvs_close(h);
        return;
    }
    char *body = alloc_prefer_psram(len);
    if (body == NULL) {
        nvs_close(h);
        return;
    }
    if (nvs_get_blob(h, OFREP_NVS_KEY_BODY, body, &len) == ESP_OK &&
        ofrep_parse_bulk(body, len, s_cur) == OFREP_PARSE_OK) {
        s_source = OFREP_SOURCE_CACHE;
        size_t etag_len = sizeof(s_etag);
        if (nvs_get_str(h, OFREP_NVS_KEY_ETAG, s_etag, &etag_len) != ESP_OK) {
            s_etag[0] = '\0';
        }
        s_cached_body_hash = body_hash(body, len);
        ESP_LOGI(TAG, "cache: %u flags from NVS", (unsigned)s_cur->count);
    } else {
        memset(s_cur, 0, sizeof(*s_cur));
        ESP_LOGW(TAG, "cache unreadable — using defaults until the server answers");
    }
    free(body);
    nvs_close(h);
}

static void cache_save(const char *body, size_t len, const char *etag)
{
    const uint32_t hash = body_hash(body, len);
    if (hash == s_cached_body_hash) {
        return; /* same bytes already stored; spare the flash */
    }
    nvs_handle_t h;
    esp_err_t err = nvs_open(OFREP_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err == ESP_OK) {
        err = nvs_set_u32(h, OFREP_NVS_KEY_CTX, s_ctx_hash);
        if (err == ESP_OK) {
            err = nvs_set_blob(h, OFREP_NVS_KEY_BODY, body, len);
        }
        if (err == ESP_OK) {
            err = nvs_set_str(h, OFREP_NVS_KEY_ETAG, etag);
        }
        if (err == ESP_OK) {
            err = nvs_commit(h);
        }
        nvs_close(h);
    }
    if (err == ESP_OK) {
        s_cached_body_hash = hash;
    } else {
        ESP_LOGW(TAG, "cache not saved (%s)", esp_err_to_name(err));
    }
}

/* ------------------------------------------------------------------ fetch */

static esp_err_t http_event(esp_http_client_event_t *evt)
{
    fetch_headers_t *hdr = evt->user_data;
    if (evt->event_id == HTTP_EVENT_ON_HEADER && hdr != NULL && evt->header_key != NULL &&
        evt->header_value != NULL) {
        if (strcasecmp(evt->header_key, "ETag") == 0) {
            if (strlen(evt->header_value) < sizeof(hdr->etag)) {
                strcpy(hdr->etag, evt->header_value);
            }
        } else if (strcasecmp(evt->header_key, "Retry-After") == 0) {
            snprintf(hdr->retry_after, sizeof(hdr->retry_after), "%s", evt->header_value);
        }
    }
    return ESP_OK;
}

/* Same flags and values (variant included) in the same order. */
static bool sets_equal(const ofrep_set_t *a, const ofrep_set_t *b)
{
    return a->count == b->count && memcmp(a->flags, b->flags, a->count * sizeof(a->flags[0])) == 0;
}

static ofrep_outcome_t fetch_once(uint32_t *retry_after_ms, bool *changed)
{
    *retry_after_ms = 0;
    *changed = false;

    fetch_headers_t hdr = {0};
    const esp_http_client_config_t cfg = {
        .url = s_url,
        .method = HTTP_METHOD_POST,
        .timeout_ms = (int)s_timeout_ms,
        .event_handler = http_event,
        .user_data = &hdr,
        .buffer_size = OFREP_HTTP_BUFFER,
        .buffer_size_tx = OFREP_HTTP_BUFFER,
        .crt_bundle_attach = strncmp(s_url, "https", 5) == 0 ? esp_crt_bundle_attach : NULL,
        .keep_alive_enable = false,
    };
    esp_http_client_handle_t client = esp_http_client_init(&cfg);
    if (client == NULL) {
        s_last_status = -1;
        return OFREP_OUTCOME_FAILED;
    }
    esp_http_client_set_header(client, "Content-Type", "application/json");
    esp_http_client_set_header(client, "Accept", "application/json");
    if (s_etag[0] != '\0') {
        esp_http_client_set_header(client, "If-None-Match", s_etag);
    }
    if (s_api_key != NULL) {
        esp_http_client_set_header(client, "X-API-Key", s_api_key);
    }
    char *auth = NULL;
    if (s_bearer != NULL && asprintf(&auth, "Bearer %s", s_bearer) > 0) {
        esp_http_client_set_header(client, "Authorization", auth);
    }

    ofrep_outcome_t outcome = OFREP_OUTCOME_FAILED;
    char *body = NULL;
    esp_err_t err = esp_http_client_open(client, (int)s_request_len);
    if (err == ESP_OK &&
        esp_http_client_write(client, s_request, (int)s_request_len) == (int)s_request_len &&
        esp_http_client_fetch_headers(client) >= 0) {
        const int status = esp_http_client_get_status_code(client);
        s_last_status = status;
        bool body_ok = false;
        size_t len = 0;
        if (status == 200) {
            const size_t cap = CONFIG_OFREP_MAX_BODY_BYTES;
            body = alloc_prefer_psram(cap);
            bool too_big = false;
            while (body != NULL) {
                const int n = esp_http_client_read(client, body + len, (int)(cap - len));
                if (n <= 0) {
                    break; /* 0: end of body; <0: cut off, and the parse fails */
                }
                len += (size_t)n;
                if (len == cap) {
                    /* One more read tells a full buffer from a cut-off body. */
                    char probe;
                    too_big = esp_http_client_read(client, &probe, 1) > 0;
                    break;
                }
            }
            if (too_big) {
                ESP_LOGW(TAG, "response over %u bytes — raise CONFIG_OFREP_MAX_BODY_BYTES",
                         (unsigned)cap);
            } else if (body != NULL) {
                const ofrep_parse_t pr = ofrep_parse_bulk(body, len, s_next);
                body_ok = pr == OFREP_PARSE_OK;
                if (!body_ok) {
                    ESP_LOGW(TAG, "bad response body (%s)",
                             pr == OFREP_PARSE_ERR_JSON ? "not JSON" : "no flags array");
                }
            }
        }
        outcome = ofrep_outcome_from_status(status, body_ok);

        if (outcome == OFREP_OUTCOME_UPDATED) {
            xSemaphoreTake(s_mutex, portMAX_DELAY);
            *changed = !sets_equal(s_cur, s_next) || s_source == OFREP_SOURCE_DEFAULTS;
            ofrep_set_t *tmp = s_cur;
            s_cur = s_next;
            s_next = tmp;
            s_source = OFREP_SOURCE_SERVER;
            snprintf(s_etag, sizeof(s_etag), "%s", hdr.etag);
            xSemaphoreGive(s_mutex);
            cache_save(body, len, hdr.etag);
        } else if (outcome == OFREP_OUTCOME_NOT_MODIFIED) {
            xSemaphoreTake(s_mutex, portMAX_DELAY);
            s_source = OFREP_SOURCE_SERVER; /* the cache is confirmed current */
            xSemaphoreGive(s_mutex);
        } else if (outcome == OFREP_OUTCOME_RATE_LIMITED) {
            uint32_t s = 0;
            struct timeval tv;
            gettimeofday(&tv, NULL);
            if (ofrep_parse_retry_after(hdr.retry_after, (int64_t)tv.tv_sec, &s)) {
                *retry_after_ms = s > UINT32_MAX / 1000u ? UINT32_MAX : s * 1000u;
                if (*retry_after_ms == 0) {
                    *retry_after_ms = 1; /* "now" still counts as a header */
                }
            }
        }
    } else {
        s_last_status = -1;
        ESP_LOGD(TAG, "fetch failed (%s)", esp_err_to_name(err));
    }

    free(body);
    free(auth);
    esp_http_client_close(client);
    esp_http_client_cleanup(client);
    return outcome;
}

/* ------------------------------------------------------------------- task */

static void log_outcome(ofrep_outcome_t outcome, uint32_t delay_ms, bool changed)
{
    switch (outcome) {
        case OFREP_OUTCOME_UPDATED:
            ESP_LOGI(TAG, "%u flags%s (skipped %u), next in %u s", (unsigned)s_cur->count,
                     changed ? ", changed" : "", (unsigned)s_cur->skipped,
                     (unsigned)(delay_ms / 1000));
            break;
        case OFREP_OUTCOME_NOT_MODIFIED:
            ESP_LOGD(TAG, "not modified");
            break;
        case OFREP_OUTCOME_RATE_LIMITED:
            ESP_LOGW(TAG, "429 rate limited, next in %u s", (unsigned)(delay_ms / 1000));
            break;
        case OFREP_OUTCOME_REJECTED:
            ESP_LOGW(TAG, "HTTP %d — check the URL and credentials; next in %u s", s_last_status,
                     (unsigned)(delay_ms / 1000));
            break;
        case OFREP_OUTCOME_FAILED:
        default:
            /* Expected while offline: quiet until a few in a row. */
            if (s_sched.failures == 3) {
                ESP_LOGW(TAG, "server unreachable (last status %d) — using %s values",
                         s_last_status, ofrep_client_source_name(s_source));
            }
            break;
    }
}

static void ofrep_task(void *arg)
{
    (void)arg;
    for (;;) {
        uint32_t retry_after_ms = 0;
        bool changed = false;
        s_last_attempt_ms = now_ms();
        const ofrep_outcome_t outcome = fetch_once(&retry_after_ms, &changed);
        const uint32_t delay_ms = ofrep_sched_next(&s_sched, outcome, retry_after_ms);
        const int64_t t = now_ms();
        if (outcome == OFREP_OUTCOME_UPDATED || outcome == OFREP_OUTCOME_NOT_MODIFIED) {
            s_last_success_ms = t;
        }
        s_not_before_ms = (outcome == OFREP_OUTCOME_RATE_LIMITED) ? t + delay_ms : 0;
        s_next_due_ms = t + delay_ms;
        log_outcome(outcome, delay_ms, changed);
        if (changed && s_on_change != NULL) {
            s_on_change(s_cb_ctx);
        }

        /* Sleep until due; a refresh cuts it short, except inside a
         * server-imposed Retry-After window. */
        for (;;) {
            const int64_t remaining = s_next_due_ms - now_ms();
            if (remaining <= 0) {
                break;
            }
            if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(remaining)) > 0) {
                ofrep_sched_reset(&s_sched);
                if (s_not_before_ms > now_ms()) {
                    s_next_due_ms = s_not_before_ms;
                    continue;
                }
                break;
            }
        }
    }
}

/* ------------------------------------------------------------- public API */

static void free_start_buffers(void)
{
    free(s_request);
    free(s_cur);
    free(s_next);
    free(s_url);
    s_request = NULL;
    s_cur = NULL;
    s_next = NULL;
    s_url = NULL;
}

esp_err_t ofrep_client_start(const ofrep_client_config_t *cfg)
{
    if (cfg == NULL || cfg->base_url == NULL || cfg->base_url[0] == '\0') {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_task != NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    /* URL: origin without a trailing slash, plus the bulk path. */
    size_t base_len = strlen(cfg->base_url);
    while (base_len > 0 && cfg->base_url[base_len - 1] == '/') {
        base_len--;
    }
    if (asprintf(&s_url, "%.*s%s", (int)base_len, cfg->base_url, OFREP_PATH) < 0) {
        s_url = NULL;
        return ESP_ERR_NO_MEM;
    }

    /* Request body: sized by a dry run against a generous buffer. */
    /* Worst case every byte escapes to \\u00XX (6 bytes). */
    size_t need = 48 + (cfg->targeting_key ? 6 * strlen(cfg->targeting_key) : 0);
    for (size_t i = 0; i < cfg->attr_count && cfg->attrs != NULL; i++) {
        need += 8 + 6 * (strlen(cfg->attrs[i].key ? cfg->attrs[i].key : "") +
                         strlen(cfg->attrs[i].value ? cfg->attrs[i].value : ""));
    }
    s_request = malloc(need);
    s_cur = alloc_prefer_psram(sizeof(ofrep_set_t));
    s_next = alloc_prefer_psram(sizeof(ofrep_set_t));
    if (s_request == NULL || s_cur == NULL || s_next == NULL) {
        goto no_mem;
    }
    s_request_len =
        ofrep_build_request(s_request, need, cfg->targeting_key, cfg->attrs, cfg->attr_count);
    if (s_request_len == 0) {
        ESP_LOGE(TAG, "evaluation context invalid");
        free_start_buffers();
        return ESP_ERR_INVALID_ARG;
    }

    s_api_key = dup_or_null(cfg->api_key);
    s_bearer = dup_or_null(cfg->bearer_token);
    s_timeout_ms = cfg->timeout_ms ? cfg->timeout_ms : CONFIG_OFREP_TIMEOUT_MS;
    s_on_change = cfg->on_change;
    s_cb_ctx = cfg->cb_ctx;
    const uint32_t poll_ms =
        cfg->poll_interval_ms ? cfg->poll_interval_ms : CONFIG_OFREP_POLL_INTERVAL_S * 1000u;
    s_sched = (ofrep_sched_t){
        .poll_ms = poll_ms,
        .min_backoff_ms = OFREP_MIN_BACKOFF_MS < poll_ms ? OFREP_MIN_BACKOFF_MS : poll_ms,
        .max_backoff_ms = poll_ms,
    };
    /* The cache is only trusted for the same server and the same context. */
    s_ctx_hash = ofrep_fnv1a(ofrep_fnv1a(OFREP_FNV_SEED, s_url), s_request);

    s_mutex = xSemaphoreCreateMutexStatic(&s_mutex_buf);
    cache_load(CONFIG_OFREP_MAX_BODY_BYTES);

    if (strncmp(s_url, "https", 5) == 0 && CONFIG_OFREP_TASK_STACK_SIZE < 8192) {
        ESP_LOGW(TAG, "https with a %d-byte task stack — TLS needs 8192",
                 CONFIG_OFREP_TASK_STACK_SIZE);
    }
    ESP_LOGI(TAG, "%s, poll %u s, start from %s", s_url, (unsigned)(poll_ms / 1000),
             ofrep_client_source_name(s_source));

    if (s_on_change != NULL) {
        s_on_change(s_cb_ctx);
    }

    const BaseType_t core =
        CONFIG_OFREP_TASK_CORE < 0 ? tskNO_AFFINITY : (BaseType_t)CONFIG_OFREP_TASK_CORE;
    if (xTaskCreatePinnedToCore(ofrep_task, "ofrep", CONFIG_OFREP_TASK_STACK_SIZE, NULL,
                                CONFIG_OFREP_TASK_PRIORITY, &s_task, core) != pdPASS) {
        s_task = NULL;
        ESP_LOGE(TAG, "task not created — flags stay at %s values",
                 ofrep_client_source_name(s_source));
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;

no_mem:
    free_start_buffers();
    return ESP_ERR_NO_MEM;
}

void ofrep_client_refresh(void)
{
    if (s_task != NULL) {
        xTaskNotifyGive(s_task);
    }
}

/* Lock, or report that there is nothing to read. */
static bool lock(void)
{
    if (s_mutex == NULL || s_cur == NULL) {
        return false;
    }
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    return true;
}

bool ofrep_client_get_bool(const char *key, bool def)
{
    if (!lock()) {
        return def;
    }
    const bool v = ofrep_set_get_bool(s_cur, key, def);
    xSemaphoreGive(s_mutex);
    return v;
}

int64_t ofrep_client_get_int(const char *key, int64_t def)
{
    if (!lock()) {
        return def;
    }
    const int64_t v = ofrep_set_get_int(s_cur, key, def);
    xSemaphoreGive(s_mutex);
    return v;
}

double ofrep_client_get_float(const char *key, double def)
{
    if (!lock()) {
        return def;
    }
    const double v = ofrep_set_get_float(s_cur, key, def);
    xSemaphoreGive(s_mutex);
    return v;
}

bool ofrep_client_get_string(const char *key, const char *def, char *out, size_t out_len)
{
    if (out == NULL || out_len == 0) {
        return false;
    }
    if (!lock()) {
        snprintf(out, out_len, "%s", def ? def : "");
        return false;
    }
    const char *v = ofrep_set_get_string(s_cur, key, NULL);
    snprintf(out, out_len, "%s", v ? v : (def ? def : ""));
    xSemaphoreGive(s_mutex);
    return v != NULL;
}

bool ofrep_client_flag_at(size_t i, ofrep_flag_t *out)
{
    if (out == NULL || !lock()) {
        return false;
    }
    const bool ok = i < s_cur->count;
    if (ok) {
        *out = s_cur->flags[i];
    }
    xSemaphoreGive(s_mutex);
    return ok;
}

void ofrep_client_get_status(ofrep_client_status_t *out)
{
    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));
    if (!lock()) {
        return;
    }
    out->running = s_task != NULL;
    out->source = s_source;
    out->last_status = s_last_status;
    out->last_attempt_ms = s_last_attempt_ms;
    out->last_success_ms = s_last_success_ms;
    const int64_t left = s_next_due_ms - now_ms();
    out->next_fetch_in_ms = left > 0 ? (uint32_t)left : 0;
    out->failures = s_sched.failures;
    out->flag_count = s_cur->count;
    out->skipped = s_cur->skipped;
    snprintf(out->etag, sizeof(out->etag), "%s", s_etag);
    xSemaphoreGive(s_mutex);
}

const char *ofrep_client_source_name(ofrep_source_t source)
{
    switch (source) {
        case OFREP_SOURCE_CACHE:
            return "cache";
        case OFREP_SOURCE_SERVER:
            return "server";
        case OFREP_SOURCE_DEFAULTS:
        default:
            return "defaults";
    }
}
