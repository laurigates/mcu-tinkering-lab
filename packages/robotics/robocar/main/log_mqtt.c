/**
 * @file log_mqtt.c
 * @brief The queue and the publishing task behind log_mqtt.h.
 */

#include "log_mqtt.h"

#include <stdatomic.h>

#include "config.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/ringbuf.h"
#include "freertos/task.h"
#include "log_mqtt_core.h"
#include "mqtt_logger.h"

#if MQTT_LOGGING_ENABLED && LOG_MQTT_ENABLED

static RingbufHandle_t s_queue;
static atomic_bool s_accepting;
static atomic_uint_fast32_t s_dropped;
static TaskHandle_t s_task;
static EXT_RAM_BSS_ATTR char s_message[LOG_MQTT_MESSAGE_MAX];

void log_mqtt_enqueue(const char *line, size_t len)
{
    /* esp-mqtt logs its own errors on the task that publishes. Forwarding
     * those would make each failed publish queue the next one. */
    if (!atomic_load(&s_accepting) || xTaskGetCurrentTaskHandle() == s_task) {
        return;
    }
    if (xRingbufferSend(s_queue, line, len, 0) != pdTRUE) {
        atomic_fetch_add(&s_dropped, 1);
    }
}

/** Publish the batch, waiting for the connection for as long as it takes. The
 *  queue keeps the lines that come meanwhile, and counts what overflows. */
static void flush(log_mqtt_batch_t *batch)
{
    while (mqtt_logger_publish(LOG_MQTT_TOPIC, batch->buf, 0, false) != ESP_OK) {
        vTaskDelay(pdMS_TO_TICKS(LOG_MQTT_RETRY_MS));
    }
    log_mqtt_batch_reset(batch);
}

static void publish_task(void *arg)
{
    (void)arg;
    log_mqtt_batch_t batch = {.buf = s_message, .cap = sizeof(s_message)};
    log_mqtt_batch_reset(&batch);
    for (;;) {
        size_t len = 0;
        void *line = xRingbufferReceive(
            s_queue, &len, batch.len == 0 ? portMAX_DELAY : pdMS_TO_TICKS(LOG_MQTT_FLUSH_MS));
        if (line == NULL) {
            if (batch.len > 0) {
                flush(&batch);
            }
            continue;
        }
        if (!log_mqtt_batch_add(&batch, line, len)) {
            flush(&batch);
            (void)log_mqtt_batch_add(&batch, line, len);
        }
        vRingbufferReturnItem(s_queue, line);

        const uint_fast32_t dropped = atomic_exchange(&s_dropped, 0);
        if (dropped > 0 && !log_mqtt_batch_note_dropped(&batch, (unsigned)dropped)) {
            flush(&batch);
            (void)log_mqtt_batch_note_dropped(&batch, (unsigned)dropped);
        }
    }
}

esp_err_t log_mqtt_init(void)
{
    s_queue = xRingbufferCreateWithCaps(LOG_MQTT_QUEUE_BYTES, RINGBUF_TYPE_NOSPLIT,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (s_queue == NULL) {
        return ESP_ERR_NO_MEM;
    }
    atomic_store(&s_accepting, true);
    return ESP_OK;
}

esp_err_t log_mqtt_start(bool full_access)
{
    if (s_queue == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!full_access) {
        /* The queue stays allocated: another task may be inside the hook. */
        atomic_store(&s_accepting, false);
        return ESP_OK;
    }
    /* A PSRAM stack: this task touches neither flash nor NVS. */
    if (xTaskCreatePinnedToCoreWithCaps(publish_task, "log_mqtt", LOG_MQTT_TASK_STACK_SIZE, NULL,
                                        LOG_MQTT_TASK_PRIORITY, &s_task, LOG_MQTT_TASK_CORE,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
        atomic_store(&s_accepting, false);
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

#else

esp_err_t log_mqtt_init(void)
{
    return ESP_OK;
}

esp_err_t log_mqtt_start(bool full_access)
{
    (void)full_access;
    return ESP_OK;
}

void log_mqtt_enqueue(const char *line, size_t len)
{
    (void)line;
    (void)len;
}

#endif
