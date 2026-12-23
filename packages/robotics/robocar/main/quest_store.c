/**
 * @file quest_store.c
 * @brief SPIFFS persistence for the quest log (ADR-039 §1).
 *
 * The file is written whole: serialise under the lock into a PSRAM image,
 * release the lock, then replace `log.tsv` through `log.new` (store_file.c,
 * which also describes the states a power loss leaves). The parser skips an
 * incomplete last line, so even a torn file loads every whole record it holds.
 *
 * The task here also does the flash work for the told facts, which share the
 * partition (memory_store.c, ADR-047).
 */

#include "quest_store.h"

#include "config.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_spiffs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "memory_store.h"
#include "store_file.h"

static const char *TAG = "quest_store";

#define QUEST_STORE_PARTITION "spiffs"
#define QUEST_STORE_FILE QUEST_STORE_BASE "/log.tsv"
#define QUEST_STORE_TEMP QUEST_STORE_BASE "/log.new"
#define QUEST_STORE_IMAGE_BYTES (QUEST_LOG_SERIALIZED_MAX + 1)

typedef enum {
    STORE_LOADING = 0,
    STORE_READY,
    STORE_NO_MEMORY,
    STORE_NO_PARTITION,
} store_status_t;

static quest_log_t *s_log;
static char *s_image;
static SemaphoreHandle_t s_lock;
static TaskHandle_t s_task;
static volatile store_status_t s_status = STORE_LOADING;
static volatile size_t s_file_bytes;
static bool s_dirty; /* under s_lock */

const char *quest_store_state(void)
{
    switch (s_status) {
        case STORE_LOADING:
            return "loading";
        case STORE_READY:
            return "ready (" QUEST_STORE_FILE " on the spiffs partition)";
        case STORE_NO_MEMORY:
            return "unavailable: no PSRAM for the log";
        case STORE_NO_PARTITION:
            return "unavailable: spiffs partition missing or unmountable (flash over USB to "
                   "update the partition table)";
    }
    return "?";
}

size_t quest_store_file_bytes(void)
{
    return s_file_bytes;
}

quest_log_t *quest_store_lock(void)
{
    if (s_status != STORE_READY || s_lock == NULL) {
        return NULL;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    return s_log;
}

void quest_store_unlock(bool changed)
{
    if (changed) {
        s_dirty = true;
    }
    xSemaphoreGive(s_lock);
    if (changed) {
        quest_store_wake();
    }
}

void quest_store_wake(void)
{
    if (s_task != NULL) {
        xTaskNotifyGive(s_task);
    }
}

static void load(void)
{
    size_t n = 0;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    const store_file_err_t err =
        store_file_load(QUEST_STORE_FILE, QUEST_STORE_TEMP, s_image, QUEST_STORE_IMAGE_BYTES, &n);
    const size_t records = quest_log_parse(s_log, s_image, n);
    s_file_bytes = n;
    if (err == STORE_FILE_OK) {
        ESP_LOGI(TAG, "loaded %u record(s), %u bytes: %u quest(s), %u open, %u note(s)",
                 (unsigned)records, (unsigned)n, (unsigned)s_log->quest_count,
                 (unsigned)quest_log_open_count(s_log), (unsigned)s_log->note_count);
    } else if (err == STORE_FILE_ABSENT) {
        ESP_LOGI(TAG, "no quest log yet — starting an empty one");
    } else {
        ESP_LOGW(TAG, "%s: %s — starting an empty log", QUEST_STORE_FILE, store_file_err_name(err));
    }
    xSemaphoreGive(s_lock);
}

static void save_if_changed(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    const bool dirty = s_dirty;
    s_dirty = false;
    const size_t n = dirty ? quest_log_serialize(s_log, s_image, QUEST_STORE_IMAGE_BYTES) : 0;
    xSemaphoreGive(s_lock);
    if (!dirty) {
        return;
    }
    if (n >= QUEST_STORE_IMAGE_BYTES) {
        /* Cannot happen while QUEST_LOG_SERIALIZED_MAX bounds the caps
         * (test_quest_log_core.c fills every cap and checks). */
        ESP_LOGE(TAG, "log image %u bytes exceeds %u — not saved", (unsigned)n,
                 (unsigned)QUEST_STORE_IMAGE_BYTES);
        return;
    }
    const store_file_err_t err = store_file_save(QUEST_STORE_FILE, QUEST_STORE_TEMP, s_image, n);
    if (err != STORE_FILE_OK) {
        ESP_LOGE(TAG, "save of %s: %s", QUEST_STORE_FILE, store_file_err_name(err));
        return;
    }
    s_file_bytes = n;
    ESP_LOGI(TAG, "saved %u bytes", (unsigned)n);
}

static esp_err_t mount(void)
{
    const esp_vfs_spiffs_conf_t conf = {
        .base_path = QUEST_STORE_BASE,
        .partition_label = QUEST_STORE_PARTITION,
        .max_files = 2,
        /* The partition has never held anything, so the first boot formats it
         * (a few seconds, on this task, not the boot path). */
        .format_if_mount_failed = true,
    };
    const esp_err_t err = esp_vfs_spiffs_register(&conf);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "SPIFFS mount failed (%s) — quests unavailable", esp_err_to_name(err));
        return err;
    }
    size_t total = 0;
    size_t used = 0;
    if (esp_spiffs_info(QUEST_STORE_PARTITION, &total, &used) == ESP_OK) {
        ESP_LOGI(TAG, "SPIFFS mounted: %u of %u bytes used", (unsigned)used, (unsigned)total);
    }
    return ESP_OK;
}

static void quest_store_task(void *arg)
{
    (void)arg;
    if (mount() != ESP_OK) {
        s_status = STORE_NO_PARTITION;
        memory_store_on_mount(false);
        vTaskDelete(NULL);
        return;
    }
    load();
    s_status = STORE_READY;
    memory_store_on_mount(true);

    for (;;) {
        /* The timeout is for the facts: it expires old ones and retries a
         * failed write when nothing else wakes this task. */
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(MEMORY_SERVICE_INTERVAL_MS));
        /* Let a burst of changes land, then write them once. */
        vTaskDelay(pdMS_TO_TICKS(QUEST_STORE_SAVE_DELAY_MS));
        ulTaskNotifyTake(pdTRUE, 0);
        save_if_changed();
        memory_store_service();
    }
}

esp_err_t quest_store_start(void)
{
    s_log = heap_caps_calloc(1, sizeof(*s_log), MALLOC_CAP_SPIRAM);
    s_image = heap_caps_malloc(QUEST_STORE_IMAGE_BYTES, MALLOC_CAP_SPIRAM);
    s_lock = xSemaphoreCreateMutex();
    if (s_log == NULL || s_image == NULL || s_lock == NULL) {
        s_status = STORE_NO_MEMORY;
        memory_store_on_mount(false);
        ESP_LOGW(TAG, "no memory for the quest log — quests unavailable");
        return ESP_ERR_NO_MEM;
    }
    if (xTaskCreatePinnedToCore(quest_store_task, "quest_store", QUEST_STORE_TASK_STACK_SIZE, NULL,
                                QUEST_STORE_TASK_PRIORITY, &s_task,
                                QUEST_STORE_TASK_CORE) != pdPASS) {
        s_status = STORE_NO_MEMORY;
        memory_store_on_mount(false);
        ESP_LOGW(TAG, "quest store task not created — quests unavailable");
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
