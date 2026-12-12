/**
 * @file ota_receiver.c
 * @brief Mesh-side OTA receiver.
 *
 * ESP-only. Registers a mesh event callback that copies OTA frames onto a
 * queue, and a worker task that drives the chunk-state machine through the
 * flash sink and commits the image on MSG_OTA_COMPLETE. Keeps the
 * firmware-side diff tiny by consolidating the logic here rather than
 * duplicating it across the 4 follower variants.
 *
 * Design trade-offs:
 *  - Uses a single static session state; concurrent OTA sessions are
 *    not supported (nor needed — one Brainbox pushes at a time).
 *  - Chunks go straight to the next OTA partition at their offset, so the
 *    only allocation is the chunk bitmap (≈1.4 KB at the largest image),
 *    which fits boxes without PSRAM (#1102).
 *  - esp_ota_begin erases the slot for seconds, so nothing OTA-related
 *    runs on the mesh receive task: frames are queued without blocking and
 *    dropped when the queue is full. A later carousel pass refills them.
 *  - The mesh component supports a single event callback. To chain
 *    the OTA receiver alongside the existing group_mode callback, we
 *    install our own wrapper that forwards to both.
 */

#ifdef ESP_PLATFORM

#include <stddef.h>
#include <string.h>

#include "esp_app_desc.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "espnow_mesh.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "thinkpack_ota.h"
#include "thinkpack_protocol.h"

static const char *TAG = "thinkpack_ota_rx";

#define OTA_RX_QUEUE_DEPTH 16
#define OTA_RX_TASK_STACK 4096
/* Below the mesh receive task (5), so a long flash operation never
 * delays the copy onto the queue. */
#define OTA_RX_TASK_PRIORITY 4
#define OTA_RX_PROGRESS_EVERY 512

/** One OTA frame, copied off the mesh receive task. */
typedef struct {
    uint8_t msg_type;
    uint8_t len; /**< Bytes of data[] copied from the packet. */
    uint8_t data[sizeof(ota_chunk_payload_t)];
} ota_rx_item_t;

_Static_assert(sizeof(ota_manifest_payload_t) <= sizeof(ota_chunk_payload_t),
               "queue item too small for a manifest");
_Static_assert(sizeof(ota_complete_payload_t) <= sizeof(ota_chunk_payload_t),
               "queue item too small for a complete frame");

typedef struct {
    bool active;
    uint8_t my_box_type;
    thinkpack_ota_chunk_state_t state;
    uint32_t *bitmap_buf;
    QueueHandle_t queue;
    TaskHandle_t task;
} ota_rx_state_t;

static ota_rx_state_t s_rx;

/* Kept apart from s_rx: thinkpack_ota_receiver_chain_callback runs before
 * thinkpack_ota_receiver_init, so init must not clear them. */
static thinkpack_ota_chained_cb_t s_chained_cb;
static void *s_chained_ctx;

/* ------------------------------------------------------------------ */
/* Worker task                                                         */
/* ------------------------------------------------------------------ */

static void release_session(void)
{
    thinkpack_ota_flash_abort();
    if (s_rx.bitmap_buf != NULL) {
        heap_caps_free(s_rx.bitmap_buf);
        s_rx.bitmap_buf = NULL;
    }
    memset(&s_rx.state, 0, sizeof(s_rx.state));
    s_rx.active = false;
}

static void handle_manifest(const ota_manifest_payload_t *m)
{
    thinkpack_ota_error_t err = thinkpack_ota_manifest_validate(m);
    if (err != THINKPACK_OTA_ERR_NONE) {
        ESP_LOGW(TAG, "Rejecting manifest: err=%d", (int)err);
        return;
    }
    if (!thinkpack_ota_manifest_targets_box(m->target_box_mask, s_rx.my_box_type)) {
        ESP_LOGI(TAG, "Manifest not for box_type=%u — ignoring", (unsigned)s_rx.my_box_type);
        return;
    }
    const esp_app_desc_t *app = esp_app_get_description();
    if (thinkpack_ota_semver_to_u32(app->version) == m->version) {
        ESP_LOGI(TAG, "Manifest v%u is the running version (%s) — ignoring", (unsigned)m->version,
                 app->version);
        return;
    }
    if (s_rx.active && thinkpack_ota_chunk_state_matches(&s_rx.state, m)) {
        /* The carousel repeats the manifest each pass: keep progress. */
        ESP_LOGI(TAG, "Manifest repeat: %u/%u chunks so far", (unsigned)s_rx.state.chunks_received,
                 (unsigned)s_rx.state.chunk_count);
        return;
    }

    if (s_rx.active) {
        ESP_LOGW(TAG, "New manifest v%u replaces session v%u", (unsigned)m->version,
                 (unsigned)s_rx.state.version);
    }
    release_session();

    size_t bw = (size_t)(((uint32_t)m->chunk_count + 31u) / 32u);
    s_rx.bitmap_buf = heap_caps_calloc(bw, sizeof(uint32_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (s_rx.bitmap_buf == NULL) {
        ESP_LOGE(TAG, "Out of memory for %u-word chunk bitmap", (unsigned)bw);
        return;
    }

    thinkpack_ota_sink_t sink;
    esp_err_t ferr = thinkpack_ota_flash_begin(m->total_size, &sink);
    if (ferr != ESP_OK) {
        ESP_LOGE(TAG, "thinkpack_ota_flash_begin: %s", esp_err_to_name(ferr));
        release_session();
        return;
    }

    if (thinkpack_ota_chunk_state_init(&s_rx.state, m, &sink, s_rx.bitmap_buf, bw) != ESP_OK) {
        ESP_LOGE(TAG, "chunk_state_init failed");
        release_session();
        return;
    }
    s_rx.active = true;
    ESP_LOGI(TAG, "OTA session open: v%u, %u bytes, %u chunks", (unsigned)m->version,
             (unsigned)m->total_size, (unsigned)m->chunk_count);
}

static void handle_chunk(const ota_chunk_payload_t *c, size_t len)
{
    if (!s_rx.active) {
        return;
    }
    if (offsetof(ota_chunk_payload_t, data) + (size_t)c->data_len > len) {
        ESP_LOGW(TAG, "Chunk %u truncated (%u data bytes in a %u-byte frame) — ignoring",
                 (unsigned)c->chunk_index, (unsigned)c->data_len, (unsigned)len);
        return;
    }

    uint16_t before = s_rx.state.chunks_received;
    thinkpack_ota_error_t err = thinkpack_ota_chunk_state_update(&s_rx.state, c);
    switch (err) {
        case THINKPACK_OTA_ERR_NONE:
            break;
        case THINKPACK_OTA_ERR_WRITE_FAILED:
            ESP_LOGE(TAG, "Flash write of chunk %u failed — aborting session",
                     (unsigned)c->chunk_index);
            release_session();
            return;
        default:
            /* A garbled or foreign frame: drop it, keep the session. */
            ESP_LOGW(TAG, "Chunk %u rejected: err=%d — ignoring", (unsigned)c->chunk_index,
                     (int)err);
            return;
    }

    uint16_t now = s_rx.state.chunks_received;
    if (now != before && (now % OTA_RX_PROGRESS_EVERY == 0 || now == s_rx.state.chunk_count)) {
        ESP_LOGI(TAG, "OTA progress: %u/%u chunks", (unsigned)now,
                 (unsigned)s_rx.state.chunk_count);
    }
}

static void handle_complete(const ota_complete_payload_t *cp)
{
    if (!s_rx.active) {
        return;
    }
    if (cp->version != s_rx.state.version) {
        ESP_LOGW(TAG, "COMPLETE version mismatch (%u vs %u)", (unsigned)cp->version,
                 (unsigned)s_rx.state.version);
        release_session();
        return;
    }
    if (memcmp(cp->final_sha256, s_rx.state.expected_sha, 32) != 0) {
        ESP_LOGE(TAG, "COMPLETE SHA256 differs from the manifest's — aborting");
        release_session();
        return;
    }
    if (!thinkpack_ota_chunk_state_is_complete(&s_rx.state)) {
        ESP_LOGE(TAG, "COMPLETE with %u of %u chunks missing — aborting",
                 (unsigned)(s_rx.state.chunk_count - s_rx.state.chunks_received),
                 (unsigned)s_rx.state.chunk_count);
        release_session();
        return;
    }

    thinkpack_ota_error_t err = thinkpack_ota_chunk_state_finalize(&s_rx.state);
    if (err != THINKPACK_OTA_ERR_NONE) {
        ESP_LOGE(TAG, "Finalize failed: err=%d", (int)err);
        release_session();
        return;
    }
    ESP_LOGI(TAG, "OTA image verified — committing");
    esp_err_t ar = thinkpack_ota_flash_commit();
    /* On success we do not return: commit reboots. */
    ESP_LOGE(TAG, "thinkpack_ota_flash_commit: %s", esp_err_to_name(ar));
    release_session();
}

static void ota_rx_task(void *arg)
{
    (void)arg;
    ota_rx_item_t item;
    for (;;) {
        if (xQueueReceive(s_rx.queue, &item, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        switch (item.msg_type) {
            case MSG_OTA_MANIFEST:
                handle_manifest((const ota_manifest_payload_t *)item.data);
                break;
            case MSG_OTA_CHUNK:
                handle_chunk((const ota_chunk_payload_t *)item.data, item.len);
                break;
            case MSG_OTA_COMPLETE:
                handle_complete((const ota_complete_payload_t *)item.data);
                break;
            default:
                break;
        }
    }
}

/* ------------------------------------------------------------------ */
/* Mesh receive task side: copy and queue, never block                 */
/* ------------------------------------------------------------------ */

static void enqueue(const thinkpack_packet_t *p)
{
    ota_rx_item_t item;
    size_t len = p->data_length;
    if (len > sizeof(item.data)) {
        len = sizeof(item.data);
    }
    item.msg_type = p->msg_type;
    item.len = (uint8_t)len;
    memcpy(item.data, p->data, len);
    memset(item.data + len, 0, sizeof(item.data) - len);
    /* Timeout 0: drop on a full queue (e.g. while the slot is erased). */
    (void)xQueueSend(s_rx.queue, &item, 0);
}

static void on_mesh_event(const thinkpack_mesh_event_data_t *ev, void *user_ctx)
{
    /* Forward first to the chained (non-OTA) callback if any. The
     * chained callback typedef uses the opaque struct declared in
     * thinkpack_ota.h; the actual concrete type is the same. */
    if (s_chained_cb != NULL) {
        s_chained_cb((const struct thinkpack_mesh_event_data_s *)ev, s_chained_ctx);
    }
    (void)user_ctx;

    if (ev == NULL || ev->type != THINKPACK_EVENT_COMMAND_RECEIVED || ev->packet == NULL ||
        s_rx.queue == NULL) {
        return;
    }
    const thinkpack_packet_t *p = ev->packet;
    switch (p->msg_type) {
        case MSG_OTA_MANIFEST:
            if (p->data_length >= sizeof(ota_manifest_payload_t)) {
                enqueue(p);
            }
            break;
        case MSG_OTA_CHUNK:
            if (p->data_length >= offsetof(ota_chunk_payload_t, data)) {
                enqueue(p);
            }
            break;
        case MSG_OTA_COMPLETE:
            if (p->data_length >= sizeof(ota_complete_payload_t)) {
                enqueue(p);
            }
            break;
        default:
            break;
    }
}

esp_err_t thinkpack_ota_receiver_init(uint8_t my_box_type)
{
    s_rx.my_box_type = my_box_type;

    if (s_rx.queue == NULL) {
        s_rx.queue = xQueueCreate(OTA_RX_QUEUE_DEPTH, sizeof(ota_rx_item_t));
        if (s_rx.queue == NULL) {
            ESP_LOGE(TAG, "Out of memory for the OTA queue");
            return ESP_ERR_NO_MEM;
        }
    }
    if (s_rx.task == NULL) {
        if (xTaskCreate(ota_rx_task, "tp_ota_rx", OTA_RX_TASK_STACK, NULL, OTA_RX_TASK_PRIORITY,
                        &s_rx.task) != pdPASS) {
            ESP_LOGE(TAG, "Failed to create the OTA worker task");
            s_rx.task = NULL;
            return ESP_ERR_NO_MEM;
        }
    }

    /* Install our wrapper; all existing callers chain their callback
     * *before* calling this init. The mesh API does not expose a getter,
     * so the caller re-registers any prior callback via the chain hook. */
    return thinkpack_mesh_set_event_callback(on_mesh_event, NULL);
}

/**
 * @brief Chain an existing event callback under the OTA receiver.
 *
 * Must be called *before* thinkpack_ota_receiver_init so that the
 * chained pointer is installed before we overwrite the mesh callback.
 */
esp_err_t thinkpack_ota_receiver_chain_callback(thinkpack_ota_chained_cb_t cb, void *ctx)
{
    s_chained_cb = cb;
    s_chained_ctx = ctx;
    return ESP_OK;
}

#endif /* ESP_PLATFORM */
