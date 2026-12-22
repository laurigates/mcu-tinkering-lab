idf_component_register(SRCS "main.c"
                    INCLUDE_DIRS "."
                    REQUIRES "esp32-camera" "nvs_flash" "wifi-sta"
                             "esp_http_server" "esp_timer")
