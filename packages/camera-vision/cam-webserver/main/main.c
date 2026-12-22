#include <stdio.h>
#include <string.h>
#include "credentials.h"
#include "esp_camera.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/err.h"
#include "lwip/sys.h"
#include "mdns.h"
#include "nvs_flash.h"
#include "wifi_sta.h"

static const char *TAG = "esp32-cam-webserver";

// Camera pins for ESP32-CAM AI-THINKER
#define CAM_PIN_PWDN 32
#define CAM_PIN_RESET -1  // software reset will be performed
#define CAM_PIN_XCLK 0
#define CAM_PIN_SIOD 26
#define CAM_PIN_SIOC 27

#define CAM_PIN_D7 35
#define CAM_PIN_D6 34
#define CAM_PIN_D5 39
#define CAM_PIN_D4 36
#define CAM_PIN_D3 21
#define CAM_PIN_D2 19
#define CAM_PIN_D1 18
#define CAM_PIN_D0 5
#define CAM_PIN_VSYNC 25
#define CAM_PIN_HREF 23
#define CAM_PIN_PCLK 22

static camera_config_t camera_config = {
    .pin_pwdn = CAM_PIN_PWDN,
    .pin_reset = CAM_PIN_RESET,
    .pin_xclk = CAM_PIN_XCLK,
    .pin_sccb_sda = CAM_PIN_SIOD,
    .pin_sccb_scl = CAM_PIN_SIOC,

    .pin_d7 = CAM_PIN_D7,
    .pin_d6 = CAM_PIN_D6,
    .pin_d5 = CAM_PIN_D5,
    .pin_d4 = CAM_PIN_D4,
    .pin_d3 = CAM_PIN_D3,
    .pin_d2 = CAM_PIN_D2,
    .pin_d1 = CAM_PIN_D1,
    .pin_d0 = CAM_PIN_D0,
    .pin_vsync = CAM_PIN_VSYNC,
    .pin_href = CAM_PIN_HREF,
    .pin_pclk = CAM_PIN_PCLK,

    .xclk_freq_hz = 20000000,
    .ledc_timer = LEDC_TIMER_0,
    .ledc_channel = LEDC_CHANNEL_0,

    .pixel_format = PIXFORMAT_JPEG,
    .frame_size = FRAMESIZE_SVGA,  // 800x600 - lower power than VGA initially
    .jpeg_quality = 15,  // 0-63, lower means higher quality (15 balances quality and power)
    .fb_count = 2,
    .grab_mode = CAMERA_GRAB_WHEN_EMPTY};

static esp_err_t init_camera(void)
{
    // Initialize the camera
    esp_err_t err = esp_camera_init(&camera_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Camera init failed with error 0x%x", err);
        return err;
    }

    return ESP_OK;
}

// HTTP server for streaming camera frames
static const char *STREAM_CONTENT_TYPE =
    "multipart/x-mixed-replace;boundary=123456789000000000000987654321";

// HTML page for browser viewing
static const char *HTML_PAGE = "<!DOCTYPE html>\
<html>\
  <head>\
    <meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">\
    <style>\
      body { font-family: Arial; text-align: center; margin:0px auto; padding-top: 30px;}\
      img { width: auto ; max-width: 100% ; height: auto ; }\
    </style>\
  </head>\
  <body>\
    <h2>ESP32-CAM Live Stream</h2>\
    <img src=\"/stream\" />\
  </body>\
</html>";

// Handler for root path (/) returns an HTML page
static esp_err_t root_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, HTML_PAGE, strlen(HTML_PAGE));
}

// Handler for streaming video frames
static esp_err_t stream_handler(httpd_req_t *req)
{
    esp_err_t res = ESP_OK;
    char part_buf[128];

    // Set content type for multipart/x-mixed-replace
    httpd_resp_set_type(req, STREAM_CONTENT_TYPE);

    while (true) {
        // Get camera frame
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) {
            ESP_LOGE(TAG, "Camera capture failed");
            res = ESP_FAIL;
            break;
        }

        // Format HTTP response with frame data
        size_t hlen = snprintf((char *)part_buf, sizeof(part_buf),
                               "\r\n--123456789000000000000987654321\r\nContent-Type: "
                               "image/jpeg\r\nContent-Length: %u\r\n\r\n",
                               fb->len);

        // Send header
        if (httpd_resp_send_chunk(req, (const char *)part_buf, hlen) != ESP_OK) {
            esp_camera_fb_return(fb);
            res = ESP_FAIL;
            break;
        }

        // Send frame data
        if (httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len) != ESP_OK) {
            esp_camera_fb_return(fb);
            res = ESP_FAIL;
            break;
        }

        // Return the frame buffer to be reused
        esp_camera_fb_return(fb);

        // Small delay for stability
        vTaskDelay(pdMS_TO_TICKS(42));  // ~24 fps
    }

    // If we broke out of the loop with an error, return the error
    return res;
}

// HTTP server handle
httpd_handle_t start_webserver(void)
{
    httpd_handle_t server = NULL;
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.stack_size = 10240;  // Increase stack size for handling images

    // Start the HTTP server
    ESP_LOGI(TAG, "Starting server on port: '%d'", config.server_port);
    if (httpd_start(&server, &config) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start server!");
        return NULL;
    }

    // URI handlers
    httpd_uri_t index_uri = {
        .uri = "/", .method = HTTP_GET, .handler = root_handler, .user_ctx = NULL};

    httpd_uri_t stream_uri = {
        .uri = "/stream", .method = HTTP_GET, .handler = stream_handler, .user_ctx = NULL};

    // Register URI handlers
    httpd_register_uri_handler(server, &index_uri);
    httpd_register_uri_handler(server, &stream_uri);

    return server;
}

void app_main(void)
{
    // Initialize NVS
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_LOGI(TAG, "ESP32-CAM Web Server");

    // Initialize the camera
    ESP_ERROR_CHECK(init_camera());
    ESP_LOGI(TAG, "Camera initialized successfully");

    // Allow power supply to stabilize before WiFi initialization
    // This prevents brownout by avoiding simultaneous high-current draw
    ESP_LOGI(TAG, "Waiting for power stabilization...");
    vTaskDelay(pdMS_TO_TICKS(1000));  // 1 second delay

    // Join WiFi. On failure the server still starts: wifi-sta keeps retrying in
    // the background, and the page is reachable once the link is up.
    ESP_ERROR_CHECK(wifi_link_init("esp32-cam"));
    wifi_link_connect(WIFI_SSID, WIFI_PASS);
    if (wifi_link_wait_connected(WIFI_LINK_WAIT_FOREVER) != ESP_OK) {
        ESP_LOGW(TAG, "WiFi not connected yet, starting the server anyway");
    }

    // Initialize mDNS for esp32-cam.local hostname
    ESP_ERROR_CHECK(mdns_init());
    ESP_ERROR_CHECK(mdns_hostname_set("esp32-cam"));
    ESP_ERROR_CHECK(mdns_instance_name_set("ESP32-CAM Web Server"));
    mdns_service_add(NULL, "_http", "_tcp", 80, NULL, 0);
    ESP_LOGI(TAG, "mDNS initialized: esp32-cam.local");

    // Start the web server
    start_webserver();
    ESP_LOGI(TAG, "Web server started");
}
