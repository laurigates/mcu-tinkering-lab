/**
 * @file wifi_manager.c
 * @brief Brainbox WiFi: stored credentials and Improv provisioning on top of
 *        the shared wifi-sta component, which owns the link and reconnecting.
 */

#include "wifi_manager.h"
#include <stdio.h>
#include <string.h>
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"
#include "improv_wifi.h"
#include "nvs_flash.h"
#include "wifi_sta.h"

// Module configuration
#define TAG "wifi_mgr"
#define NVS_NAMESPACE "wifi_config"
#define NVS_KEY_SSID "ssid"
#define NVS_KEY_PASSWORD "password"

esp_err_t wifi_manager_init(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    if (ret != ESP_OK) {
        return ret;
    }
    return wifi_link_init(WIFI_HOSTNAME);
}

esp_err_t wifi_manager_connect(const char *ssid, const char *password)
{
    wifi_credentials_t stored;
    if (ssid == NULL || ssid[0] == '\0') {
        ESP_LOGI(TAG, "No credentials provided, loading from NVS");
        if (wifi_manager_load_credentials(&stored) != ESP_OK) {
            ESP_LOGW(TAG, "No stored credentials found");
            return ESP_ERR_NOT_FOUND;
        }
        ssid = stored.ssid;
        password = stored.password;
    }
    return wifi_link_connect(ssid, password);
}

bool wifi_manager_is_connected(void)
{
    return wifi_link_is_connected();
}

esp_err_t wifi_manager_get_ip(char *buf, size_t len)
{
    esp_netif_t *netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    esp_netif_ip_info_t info;
    if (netif == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t ret = esp_netif_get_ip_info(netif, &info);
    if (ret == ESP_OK) {
        snprintf(buf, len, IPSTR, IP2STR(&info.ip));
    }
    return ret;
}

/**
 * Save credentials to NVS
 */
esp_err_t wifi_manager_save_credentials(const wifi_credentials_t *credentials)
{
    if (!credentials) {
        return ESP_ERR_INVALID_ARG;
    }

    // Validate SSID and password lengths
    if (strlen(credentials->ssid) == 0 || strlen(credentials->ssid) > WIFI_SSID_MAX_LEN) {
        ESP_LOGE(TAG, "Invalid SSID length (must be 1-%d characters)", WIFI_SSID_MAX_LEN);
        return ESP_ERR_INVALID_ARG;
    }
    if (strlen(credentials->password) > WIFI_PASSWORD_MAX_LEN) {
        ESP_LOGE(TAG, "Password too long (max %d characters)", WIFI_PASSWORD_MAX_LEN);
        return ESP_ERR_INVALID_ARG;
    }

    nvs_handle_t nvs_handle;
    esp_err_t ret = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to open NVS: %s", esp_err_to_name(ret));
        return ret;
    }

    // Save SSID
    ret = nvs_set_str(nvs_handle, NVS_KEY_SSID, credentials->ssid);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to save SSID: %s", esp_err_to_name(ret));
        nvs_close(nvs_handle);
        return ret;
    }

    // Save password
    ret = nvs_set_str(nvs_handle, NVS_KEY_PASSWORD, credentials->password);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to save password: %s", esp_err_to_name(ret));
        nvs_close(nvs_handle);
        return ret;
    }

    // Commit changes
    ret = nvs_commit(nvs_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to commit NVS: %s", esp_err_to_name(ret));
    } else {
        ESP_LOGI(TAG, "Credentials saved successfully");
    }

    nvs_close(nvs_handle);
    return ret;
}

/**
 * Load credentials from NVS
 */
esp_err_t wifi_manager_load_credentials(wifi_credentials_t *credentials)
{
    if (!credentials) {
        return ESP_ERR_INVALID_ARG;
    }

    nvs_handle_t nvs_handle;
    esp_err_t ret = nvs_open(NVS_NAMESPACE, NVS_READONLY, &nvs_handle);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Failed to open NVS: %s", esp_err_to_name(ret));
        return ret;
    }

    // Load SSID
    size_t ssid_len = sizeof(credentials->ssid);
    ret = nvs_get_str(nvs_handle, NVS_KEY_SSID, credentials->ssid, &ssid_len);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Failed to load SSID: %s", esp_err_to_name(ret));
        nvs_close(nvs_handle);
        return ret;
    }

    // Load password
    size_t pass_len = sizeof(credentials->password);
    ret = nvs_get_str(nvs_handle, NVS_KEY_PASSWORD, credentials->password, &pass_len);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Failed to load password: %s", esp_err_to_name(ret));
        nvs_close(nvs_handle);
        return ret;
    }

    ESP_LOGI(TAG, "Credentials loaded successfully for SSID: %s", credentials->ssid);

    nvs_close(nvs_handle);
    return ESP_OK;
}

/* ------------------------------------------------------------------ */
/* Improv WiFi Serial provisioning                                     */
/* ------------------------------------------------------------------ */

#define IMPROV_PROVISIONED_BIT BIT0
#define IMPROV_STOP_BIT BIT1
#define IMPROV_EXITED_BIT BIT2
static EventGroupHandle_t s_improv_event_group = NULL;

/**
 * Called from improv_wifi_process_byte() when the browser has sent SSID
 * + password. Saves credentials to NVS, responds with PROVISIONED state,
 * and wakes the waiter.
 */
static void on_improv_credentials(const char *ssid, const char *password)
{
    ESP_LOGI(TAG, "Improv: credentials received for SSID: %s", ssid ? ssid : "(null)");

    wifi_credentials_t creds;
    memset(&creds, 0, sizeof(creds));
    if (ssid) {
        strncpy(creds.ssid, ssid, WIFI_SSID_MAX_LEN);
    }
    if (password) {
        strncpy(creds.password, password, WIFI_PASSWORD_MAX_LEN);
    }

    esp_err_t ret = wifi_manager_save_credentials(&creds);
    if (ret == ESP_OK) {
        improv_wifi_send_state(IMPROV_STATE_PROVISIONED);
        improv_wifi_send_provisioned_result(NULL);
        if (s_improv_event_group) {
            xEventGroupSetBits(s_improv_event_group, IMPROV_PROVISIONED_BIT);
        }
    } else {
        ESP_LOGE(TAG, "Improv: failed to save credentials: %s", esp_err_to_name(ret));
        improv_wifi_fail_provisioning(IMPROV_ERROR_UNABLE_CONNECT);
    }
}

/**
 * Task pumps UART0 bytes into the Improv parser and announces the current
 * state once a second so ESP Web Tools can discover us.
 *
 * @p arg is the EventGroupHandle_t captured at task creation. Capturing
 * locally avoids a use-after-free against the static @ref s_improv_event_group
 * pointer when wifi_manager_start_improv_provisioning() races to delete it.
 * The task signals @ref IMPROV_EXITED_BIT before vTaskDelete so the caller
 * can wait for a clean exit before destroying the event group.
 */
static void improv_uart_task(void *arg)
{
    EventGroupHandle_t group = (EventGroupHandle_t)arg;
    TickType_t last_state_tx = 0;
    while (1) {
        uint8_t byte;
        int len = uart_read_bytes(UART_NUM_0, &byte, 1, pdMS_TO_TICKS(200));
        if (len > 0) {
            improv_wifi_process_byte(byte);
        }

        TickType_t now = xTaskGetTickCount();
        if ((now - last_state_tx) >= pdMS_TO_TICKS(1000)) {
            improv_wifi_announce();
            last_state_tx = now;
        }

        EventBits_t bits = xEventGroupGetBits(group);
        if (bits & (IMPROV_PROVISIONED_BIT | IMPROV_STOP_BIT)) {
            break;
        }
    }
    xEventGroupSetBits(group, IMPROV_EXITED_BIT);
    vTaskDelete(NULL);
}

esp_err_t wifi_manager_start_improv_provisioning(uint32_t timeout_ms)
{
    /* If credentials already exist in NVS we skip Improv entirely — this
     * prevents re-running provisioning on every boot. */
    wifi_credentials_t existing;
    if (wifi_manager_load_credentials(&existing) == ESP_OK && strlen(existing.ssid) > 0) {
        ESP_LOGI(TAG, "Improv: credentials already stored, skipping provisioning");
        return ESP_OK;
    }

    ESP_LOGI(TAG, "Improv: no stored credentials — starting UART0 provisioning listener");

    /* Install UART0 driver so uart_read_bytes works. Running twice after a
     * previous install returns ESP_ERR_INVALID_STATE, which is harmless. */
    uart_config_t uart_cfg = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t err = uart_driver_install(UART_NUM_0, 1024, 1024, 0, NULL, 0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "uart_driver_install failed: %s", esp_err_to_name(err));
        return err;
    }
    uart_param_config(UART_NUM_0, &uart_cfg);

    s_improv_event_group = xEventGroupCreate();
    if (!s_improv_event_group) {
        return ESP_ERR_NO_MEM;
    }
    /* Capture handle locally so the task does not race against the static
     * pointer when we tear down. */
    EventGroupHandle_t group = s_improv_event_group;

    improv_wifi_init(on_improv_credentials);
    if (xTaskCreate(improv_uart_task, "improv_uart", 4096, group, 5, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Improv: task creation failed");
        vEventGroupDelete(group);
        s_improv_event_group = NULL;
        return ESP_ERR_NO_MEM;
    }

    TickType_t wait_ticks = (timeout_ms == 0) ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
    EventBits_t bits =
        xEventGroupWaitBits(group, IMPROV_PROVISIONED_BIT, pdFALSE, pdFALSE, wait_ticks);

    /* Tell the task to stop and wait for it to acknowledge. The task always
     * sets IMPROV_EXITED_BIT before vTaskDelete(NULL), so once we see that
     * bit it is safe to free the event group. */
    xEventGroupSetBits(group, IMPROV_STOP_BIT);
    (void)xEventGroupWaitBits(group, IMPROV_EXITED_BIT, pdFALSE, pdFALSE, portMAX_DELAY);

    s_improv_event_group = NULL;
    vEventGroupDelete(group);

    if (bits & IMPROV_PROVISIONED_BIT) {
        ESP_LOGI(TAG, "Improv: provisioning successful");
        return ESP_OK;
    }

    ESP_LOGW(TAG, "Improv: provisioning timed out after %u ms", (unsigned)timeout_ms);
    return ESP_ERR_TIMEOUT;
}
