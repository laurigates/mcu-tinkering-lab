/**
 * @file ota_handler.c
 * @brief Brainbox OTA sender: GitHub Release download into PSRAM and the
 *        ESP-NOW carousel broadcast (issue #1102).
 *
 *   1. A UART0 console task reads lines and parses
 *      `OTA-PUSH <box> <version>` (thinkpack_ota_parse_push_command).
 *   2. A push task downloads
 *      `.../releases/download/thinkpack-<box>-v<version>/thinkpack-<box>.bin`
 *      over HTTPS (cert bundle, redirects to GitHub's asset host followed
 *      by hand because esp_http_client only follows them in perform())
 *      into a PSRAM buffer, refusing a missing or oversize Content-Length
 *      and a file that does not start with the ESP image magic.
 *   3. It broadcasts the carousel described in thinkpack_ota.h: per pass a
 *      MSG_OTA_MANIFEST, THINKPACK_OTA_MANIFEST_SETTLE_MS for followers to
 *      erase their slot, then every MSG_OTA_CHUNK; after the last pass one
 *      MSG_OTA_COMPLETE.
 *
 * Only one push runs at a time; a second is refused while one is running.
 */

#include "ota_handler.h"

#include <stdatomic.h>
#include <stdlib.h>
#include <string.h>

#include "driver/uart.h"
#include "esp_crt_bundle.h"
#include "esp_heap_caps.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "espnow_mesh.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "thinkpack_ota.h"
#include "thinkpack_protocol.h"
#include "wifi_manager.h"

static const char *TAG = "brain_ota";

/* ------------------------------------------------------------------ */
/* Compile-time configuration                                           */
/* ------------------------------------------------------------------ */

#ifndef CONFIG_BRAINBOX_OTA_GITHUB_ORG
#define CONFIG_BRAINBOX_OTA_GITHUB_ORG "laurigates"
#endif
#ifndef CONFIG_BRAINBOX_OTA_GITHUB_REPO
#define CONFIG_BRAINBOX_OTA_GITHUB_REPO "mcu-tinkering-lab"
#endif

/** Inter-chunk delay in ms — see thinkpack_ota.h rate-limiter note. */
#define OTA_BROADCAST_CHUNK_DELAY_MS THINKPACK_OTA_DEFAULT_CHUNK_DELAY_MS

/** ESP app image header magic (esp_image_header_t.magic). */
#define OTA_ESP_IMAGE_MAGIC 0xE9

#define OTA_HTTP_TIMEOUT_MS 30000
#define OTA_HTTP_MAX_REDIRECTS 5
/* GitHub's redirect target is a signed URL of several hundred bytes; the
 * request line has to fit the TX buffer (default 512). */
#define OTA_HTTP_RX_BUFFER 4096
#define OTA_HTTP_TX_BUFFER 2048

#define OTA_PUSH_TASK_STACK 8192 /* TLS handshake, see freertos-task-gotchas.md */
#define OTA_PUSH_TASK_PRIO 3
#define OTA_CONSOLE_TASK_STACK 3072
#define OTA_CONSOLE_TASK_PRIO 2
#define OTA_CONSOLE_UART UART_NUM_0
#define OTA_CONSOLE_LINE_MAX 96

static uint8_t s_seq;
static atomic_bool s_busy;

/* ------------------------------------------------------------------ */
/* Broadcast                                                           */
/* ------------------------------------------------------------------ */

static void finalize_and_send(thinkpack_packet_t *p, uint8_t msg_type, const void *payload,
                              size_t payload_len, const uint8_t *src_mac)
{
    memset(p, 0, sizeof(*p));
    p->msg_type = msg_type;
    p->sequence_number = s_seq++;
    memcpy(p->src_mac, src_mac, 6);
    p->data_length = (uint8_t)payload_len;
    memcpy(p->data, payload, payload_len);
    thinkpack_finalize(p);
    /* NULL mac → broadcast. */
    esp_err_t err = thinkpack_mesh_send(NULL, p);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "mesh_send %02x: %s", msg_type, esp_err_to_name(err));
    }
}

static esp_err_t broadcast_image(const uint8_t *image, size_t len, uint32_t version,
                                 uint8_t target_box_mask)
{
    ota_manifest_payload_t m;
    if (thinkpack_ota_build_manifest(image, len, version, target_box_mask, &m) !=
        THINKPACK_OTA_ERR_NONE) {
        ESP_LOGE(TAG, "Cannot build manifest (%u bytes, v0x%06x)", (unsigned)len,
                 (unsigned)version);
        return ESP_ERR_INVALID_SIZE;
    }

    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_STA);

    thinkpack_packet_t p;
    ota_chunk_payload_t c;
    for (int pass = 1; pass <= THINKPACK_OTA_DEFAULT_PASSES; ++pass) {
        ESP_LOGI(TAG, "Pass %d/%d: manifest v0x%06x, %u bytes, %u chunks, mask=0x%02x", pass,
                 THINKPACK_OTA_DEFAULT_PASSES, (unsigned)version, (unsigned)len,
                 (unsigned)m.chunk_count, (unsigned)target_box_mask);
        finalize_and_send(&p, MSG_OTA_MANIFEST, &m, sizeof(m), mac);
        /* Followers erase their OTA slot on the first manifest. */
        vTaskDelay(pdMS_TO_TICKS(THINKPACK_OTA_MANIFEST_SETTLE_MS));

        for (uint16_t i = 0; i < m.chunk_count; ++i) {
            size_t n = thinkpack_ota_build_chunk(image, len, i, &c);
            if (n == 0) {
                break; /* unreachable: chunk_count came from len */
            }
            finalize_and_send(&p, MSG_OTA_CHUNK, &c, n, mac);
            vTaskDelay(pdMS_TO_TICKS(OTA_BROADCAST_CHUNK_DELAY_MS));
        }
        ESP_LOGI(TAG, "Pass %d/%d: sent %u chunks", pass, THINKPACK_OTA_DEFAULT_PASSES,
                 (unsigned)m.chunk_count);
    }

    ota_complete_payload_t cp;
    memset(&cp, 0, sizeof(cp));
    cp.version = version;
    cp.success = 1;
    memcpy(cp.final_sha256, m.sha256, sizeof(cp.final_sha256));
    finalize_and_send(&p, MSG_OTA_COMPLETE, &cp, sizeof(cp), mac);

    ESP_LOGI(TAG, "OTA broadcast complete (v0x%06x)", (unsigned)version);
    return ESP_OK;
}

/* ------------------------------------------------------------------ */
/* Download                                                            */
/* ------------------------------------------------------------------ */

static bool is_redirect(int status)
{
    return status == 301 || status == 302 || status == 303 || status == 307 || status == 308;
}

/**
 * Fetch @p url into a fresh PSRAM buffer. On ESP_OK the caller owns
 * *out_buf (free with heap_caps_free); on any error nothing is allocated.
 */
static esp_err_t download_image(const char *url, uint8_t **out_buf, size_t *out_len)
{
    *out_buf = NULL;
    *out_len = 0;

    esp_http_client_config_t cfg = {
        .url = url,
        .crt_bundle_attach = esp_crt_bundle_attach,
        .timeout_ms = OTA_HTTP_TIMEOUT_MS,
        .buffer_size = OTA_HTTP_RX_BUFFER,
        .buffer_size_tx = OTA_HTTP_TX_BUFFER,
    };
    esp_http_client_handle_t client = esp_http_client_init(&cfg);
    if (client == NULL) {
        ESP_LOGE(TAG, "esp_http_client_init failed");
        return ESP_ERR_NO_MEM;
    }

    esp_err_t err = ESP_OK;
    uint8_t *buf = NULL;
    int64_t content_len = -1;
    int status = 0;
    size_t len = 0;
    size_t got = 0;
    unsigned last_tenth = 0;

    for (int hop = 0;; ++hop) {
        err = esp_http_client_open(client, 0);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "HTTP open failed: %s", esp_err_to_name(err));
            goto out;
        }
        content_len = esp_http_client_fetch_headers(client);
        status = esp_http_client_get_status_code(client);
        if (!is_redirect(status)) {
            break;
        }
        if (hop >= OTA_HTTP_MAX_REDIRECTS) {
            ESP_LOGE(TAG, "Too many redirects");
            err = ESP_ERR_INVALID_RESPONSE;
            goto out;
        }
        /* Drain the redirect body, then point the client at Location;
         * esp_http_client_set_url closes the connection when the host
         * changes, so the next open reconnects. */
        (void)esp_http_client_flush_response(client, NULL);
        err = esp_http_client_set_redirection(client);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Redirect without a usable Location: %s", esp_err_to_name(err));
            goto out;
        }
    }

    if (status != 200) {
        ESP_LOGE(TAG, "HTTP status %d (release or asset missing?)", status);
        err = ESP_ERR_INVALID_RESPONSE;
        goto out;
    }
    if (content_len <= 0 || esp_http_client_is_chunked_response(client)) {
        ESP_LOGE(TAG, "No Content-Length in the reply; refusing");
        err = ESP_ERR_INVALID_SIZE;
        goto out;
    }
    if (content_len > (int64_t)THINKPACK_OTA_MAX_IMAGE_SIZE) {
        ESP_LOGE(TAG, "Image is %lld bytes, over the %u-byte slot", (long long)content_len,
                 (unsigned)THINKPACK_OTA_MAX_IMAGE_SIZE);
        err = ESP_ERR_INVALID_SIZE;
        goto out;
    }

    len = (size_t)content_len;
    buf = heap_caps_malloc(len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (buf == NULL) {
        ESP_LOGE(TAG, "No PSRAM for a %u-byte image", (unsigned)len);
        err = ESP_ERR_NO_MEM;
        goto out;
    }

    ESP_LOGI(TAG, "Downloading %u bytes", (unsigned)len);
    while (got < len) {
        int r = esp_http_client_read(client, (char *)buf + got, (int)(len - got));
        if (r <= 0) {
            break;
        }
        got += (size_t)r;
        unsigned tenth = (unsigned)((got * 10u) / len);
        if (tenth != last_tenth) {
            last_tenth = tenth;
            ESP_LOGI(TAG, "Downloaded %u%% (%u/%u)", tenth * 10u, (unsigned)got, (unsigned)len);
        }
    }
    if (got != len) {
        ESP_LOGE(TAG, "Download truncated at %u of %u bytes", (unsigned)got, (unsigned)len);
        err = ESP_ERR_INVALID_SIZE;
        goto out;
    }
    if (buf[0] != OTA_ESP_IMAGE_MAGIC) {
        ESP_LOGE(TAG, "Not an ESP app image (first byte 0x%02x)", buf[0]);
        err = ESP_ERR_INVALID_RESPONSE;
        goto out;
    }

    *out_buf = buf;
    *out_len = len;
    buf = NULL;
    err = ESP_OK;

out:
    heap_caps_free(buf); /* NULL-safe */
    esp_http_client_close(client);
    esp_http_client_cleanup(client);
    return err;
}

/* ------------------------------------------------------------------ */
/* Push                                                                */
/* ------------------------------------------------------------------ */

esp_err_t ota_handler_push(const thinkpack_ota_push_cmd_t *cmd)
{
    if (cmd == NULL || cmd->box_type == BOX_UNKNOWN || cmd->box_type >= 8) {
        return ESP_ERR_INVALID_ARG;
    }
    uint32_t version = thinkpack_ota_semver_to_u32(cmd->version);
    if (version == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (atomic_exchange(&s_busy, true)) {
        ESP_LOGW(TAG, "An OTA push is already running; ignoring %s %s", cmd->box_name,
                 cmd->version);
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err;
    uint8_t *image = NULL;
    size_t len = 0;
    char url[256];

    if (!wifi_manager_is_connected()) {
        ESP_LOGE(TAG, "WiFi is not connected; cannot download %s %s", cmd->box_name, cmd->version);
        err = ESP_ERR_INVALID_STATE;
        goto done;
    }
    err = thinkpack_ota_release_url(CONFIG_BRAINBOX_OTA_GITHUB_ORG, CONFIG_BRAINBOX_OTA_GITHUB_REPO,
                                    cmd, url, sizeof(url));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Release URL does not fit: %s", esp_err_to_name(err));
        goto done;
    }
    ESP_LOGI(TAG, "OTA push %s %s from %s", cmd->box_name, cmd->version, url);

    err = download_image(url, &image, &len);
    if (err != ESP_OK) {
        goto done;
    }
    err = broadcast_image(image, len, version, (uint8_t)(1u << cmd->box_type));

done:
    heap_caps_free(image); /* NULL-safe */
    atomic_store(&s_busy, false);
    return err;
}

static void push_task(void *arg)
{
    thinkpack_ota_push_cmd_t cmd = *(thinkpack_ota_push_cmd_t *)arg;
    free(arg);
    esp_err_t err = ota_handler_push(&cmd);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "OTA push %s %s failed: %s", cmd.box_name, cmd.version, esp_err_to_name(err));
    }
    vTaskDelete(NULL);
}

/* ------------------------------------------------------------------ */
/* Console trigger                                                     */
/* ------------------------------------------------------------------ */

static void handle_line(const char *line)
{
    thinkpack_ota_push_cmd_t cmd;
    if (!thinkpack_ota_parse_push_command(line, &cmd)) {
        if (strncmp(line, "OTA-PUSH", 8) == 0) {
            ESP_LOGW(TAG, "Usage: OTA-PUSH <glowbug|boombox|chatterbox|finderbox> <x.y.z>");
        }
        return;
    }
    if (atomic_load(&s_busy)) {
        ESP_LOGW(TAG, "An OTA push is already running; ignoring %s %s", cmd.box_name, cmd.version);
        return;
    }
    thinkpack_ota_push_cmd_t *copy = malloc(sizeof(*copy));
    if (copy == NULL) {
        ESP_LOGE(TAG, "No memory for the push task argument");
        return;
    }
    *copy = cmd;
    if (xTaskCreate(push_task, "ota_push", OTA_PUSH_TASK_STACK, copy, OTA_PUSH_TASK_PRIO, NULL) !=
        pdPASS) {
        ESP_LOGE(TAG, "Cannot start the push task");
        free(copy);
    }
}

static void console_task(void *arg)
{
    (void)arg;
    char line[OTA_CONSOLE_LINE_MAX];
    size_t n = 0;
    bool overflow = false;
    for (;;) {
        uint8_t ch;
        if (uart_read_bytes(OTA_CONSOLE_UART, &ch, 1, pdMS_TO_TICKS(200)) <= 0) {
            continue;
        }
        if (ch == '\n' || ch == '\r') {
            if (n > 0 && !overflow) {
                line[n] = '\0';
                handle_line(line);
            }
            n = 0;
            overflow = false;
        } else if (n + 1 < sizeof(line)) {
            line[n++] = (char)ch;
        } else {
            overflow = true; /* drop the rest of an overlong line */
        }
    }
}

/* ------------------------------------------------------------------ */
/* Public API                                                          */
/* ------------------------------------------------------------------ */

esp_err_t ota_handler_init(void)
{
    atomic_store(&s_busy, false);
    ESP_LOGI(TAG, "OTA sender ready (releases from %s/%s)", CONFIG_BRAINBOX_OTA_GITHUB_ORG,
             CONFIG_BRAINBOX_OTA_GITHUB_REPO);
    return ESP_OK;
}

esp_err_t ota_handler_start_console(void)
{
    /* Logging keeps writing through the console VFS; only reads go through
     * the driver. Improv may have installed it already (INVALID_STATE). */
    esp_err_t err = uart_driver_install(OTA_CONSOLE_UART, 512, 0, 0, NULL, 0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "uart_driver_install failed: %s", esp_err_to_name(err));
        return err;
    }
    if (xTaskCreate(console_task, "ota_console", OTA_CONSOLE_TASK_STACK, NULL,
                    OTA_CONSOLE_TASK_PRIO, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "Console trigger ready: OTA-PUSH <box> <version>");
    return ESP_OK;
}
