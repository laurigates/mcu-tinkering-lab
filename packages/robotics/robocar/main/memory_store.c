/**
 * @file memory_store.c
 * @brief SPIFFS persistence and the switch for Teuvo's told facts (ADR-047 §3).
 *
 * Log lines here name ids, counts and sizes, never a fact's text: the last
 * lines go to GlitchTip after a crash (ADR-047 §7).
 */

#include "memory_store.h"

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "nvs.h"
#include "quest_store.h"
#include "store_file.h"
#include "wall_clock.h"

static const char *TAG = "memory_store";

#define MEMORY_STORE_FILE QUEST_STORE_BASE "/memory.tsv"
#define MEMORY_STORE_TEMP QUEST_STORE_BASE "/memory.new"
#define MEMORY_STORE_IMAGE_BYTES (MEMORY_SERIALIZED_MAX + 1)

#define MEMORY_NVS_NAMESPACE "memory"
#define MEMORY_NVS_KEY_OFF "off"

typedef enum {
    STORE_LOADING = 0,
    STORE_READY,
    STORE_NO_MEMORY,
    STORE_NO_PARTITION,
} store_status_t;

static memory_t *s_memory;
static char *s_image; /* used by quest_store's task only */
static SemaphoreHandle_t s_lock;
static volatile store_status_t s_status = STORE_LOADING;
static volatile size_t s_file_bytes;
static volatile bool s_enabled = true;
static bool s_dirty; /* under s_lock */

const char *memory_store_state(void)
{
    switch (s_status) {
        case STORE_LOADING:
            return "loading";
        case STORE_READY:
            return "ready (" MEMORY_STORE_FILE " on the spiffs partition)";
        case STORE_NO_MEMORY:
            return "unavailable: no PSRAM for the facts";
        case STORE_NO_PARTITION:
            return "unavailable: no storage (see `quest`)";
    }
    return "?";
}

size_t memory_store_file_bytes(void)
{
    return s_file_bytes;
}

/* ---- The switch ---------------------------------------------------------- */

static bool read_enabled(void)
{
    nvs_handle_t handle;
    if (nvs_open(MEMORY_NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        return true;
    }
    uint8_t off = 0;
    const esp_err_t err = nvs_get_u8(handle, MEMORY_NVS_KEY_OFF, &off);
    nvs_close(handle);
    return err != ESP_OK || off == 0;
}

bool memory_store_enabled(void)
{
    return s_enabled;
}

esp_err_t memory_store_set_enabled(bool enabled)
{
    s_enabled = enabled;
    nvs_handle_t handle;
    esp_err_t err = nvs_open(MEMORY_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_u8(handle, MEMORY_NVS_KEY_OFF, enabled ? 0 : 1);
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}

/* ---- The lock ------------------------------------------------------------ */

/* Under s_lock. */
static void expire(void)
{
    const size_t before = s_memory->fact_count;
    if (memory_core_expire(s_memory, wall_clock_now())) {
        s_dirty = true;
    }
    if (s_memory->fact_count < before) {
        ESP_LOGI(TAG, "%u fact(s) expired", (unsigned)(before - s_memory->fact_count));
    }
}

memory_t *memory_store_lock(void)
{
    if (s_status != STORE_READY) {
        return NULL;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    expire();
    return s_memory;
}

void memory_store_unlock(bool changed)
{
    if (changed) {
        s_dirty = true;
    }
    const bool wake = s_dirty;
    xSemaphoreGive(s_lock);
    if (wake) {
        quest_store_wake();
    }
}

/* ---- Voice conversations -------------------------------------------------- */

static memory_t *lock_if_enabled(void)
{
    return s_enabled ? memory_store_lock() : NULL;
}

bool memory_store_voice_clause(memory_session_t *session, char *out, size_t cap)
{
    const memory_t *m = lock_if_enabled();
    memory_voice_clause(m, session, out, cap);
    if (m == NULL) {
        return false;
    }
    memory_store_unlock(false);
    return true;
}

void memory_store_voice_remember(memory_session_t *session, const char *about, const char *text,
                                 uint16_t replaces, bool heard, char *result, size_t cap)
{
    memory_t *m = lock_if_enabled();
    const memory_voice_did_t did = memory_voice_remember(m, session, about, text, replaces, heard,
                                                         wall_clock_now(), result, cap);
    if (m != NULL) {
        memory_store_unlock(did.changed);
    }
    if (did.id == 0) {
        ESP_LOGI(TAG, "remember: refused");
    } else if (did.evicted_id != 0) {
        ESP_LOGI(TAG, "remember: #%u, dropped #%u to make room", (unsigned)did.id,
                 (unsigned)did.evicted_id);
    } else {
        ESP_LOGI(TAG, "remember: #%u", (unsigned)did.id);
    }
}

void memory_store_voice_forget(memory_session_t *session, uint16_t id, bool heard, char *result,
                               size_t cap)
{
    memory_t *m = lock_if_enabled();
    const memory_voice_did_t did = memory_voice_forget(m, session, id, heard, result, cap);
    if (m != NULL) {
        memory_store_unlock(did.changed);
    }
    ESP_LOGI(TAG, "forget: #%u%s", (unsigned)id, did.changed ? "" : " refused");
}

/* ---- quest_store's task -------------------------------------------------- */

void memory_store_on_mount(bool mounted)
{
    if (s_status != STORE_LOADING) {
        return; /* memory_store_init() failed or never ran */
    }
    if (!mounted || s_memory == NULL) {
        s_status = STORE_NO_PARTITION;
        return;
    }
    size_t n = 0;
    const store_file_err_t err = store_file_load(MEMORY_STORE_FILE, MEMORY_STORE_TEMP, s_image,
                                                 MEMORY_STORE_IMAGE_BYTES, &n);
    memory_core_parse(s_memory, s_image, n);
    s_file_bytes = n;
    if (err == STORE_FILE_UNREADABLE) {
        ESP_LOGW(TAG, "%s: %s — starting empty", MEMORY_STORE_FILE, store_file_err_name(err));
    } else {
        ESP_LOGI(TAG, "%u fact(s), %u tombstone(s), %u bytes; memory %s",
                 (unsigned)s_memory->fact_count, (unsigned)s_memory->tombstone_count, (unsigned)n,
                 s_enabled ? "on" : "off");
    }
    s_status = STORE_READY;
}

void memory_store_service(void)
{
    if (s_status != STORE_READY) {
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    expire();
    const bool dirty = s_dirty;
    s_dirty = false;
    const size_t n = dirty ? memory_core_serialize(s_memory, s_image, MEMORY_STORE_IMAGE_BYTES) : 0;
    xSemaphoreGive(s_lock);
    if (!dirty) {
        return;
    }
    if (n >= MEMORY_STORE_IMAGE_BYTES) {
        /* Cannot happen while MEMORY_SERIALIZED_MAX bounds the caps
         * (test_memory_core.c fills every cap and checks). */
        ESP_LOGE(TAG, "image %u bytes exceeds %u — not saved", (unsigned)n,
                 (unsigned)MEMORY_STORE_IMAGE_BYTES);
        return;
    }
    const store_file_err_t err = store_file_save(MEMORY_STORE_FILE, MEMORY_STORE_TEMP, s_image, n);
    if (err != STORE_FILE_OK) {
        ESP_LOGE(TAG, "save of %s: %s", MEMORY_STORE_FILE, store_file_err_name(err));
        /* Retried on the next wake: a forgotten fact must not stay on flash
         * because one write failed. */
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_dirty = true;
        xSemaphoreGive(s_lock);
        return;
    }
    s_file_bytes = n;
    ESP_LOGI(TAG, "saved %u bytes", (unsigned)n);
}

esp_err_t memory_store_init(void)
{
    s_enabled = read_enabled();
    s_memory = heap_caps_calloc(1, sizeof(*s_memory), MALLOC_CAP_SPIRAM);
    s_image = heap_caps_malloc(MEMORY_STORE_IMAGE_BYTES, MALLOC_CAP_SPIRAM);
    s_lock = xSemaphoreCreateMutex();
    if (s_memory == NULL || s_image == NULL || s_lock == NULL) {
        s_status = STORE_NO_MEMORY;
        return ESP_ERR_NO_MEM;
    }
    memory_core_init(s_memory);
    return ESP_OK;
}
