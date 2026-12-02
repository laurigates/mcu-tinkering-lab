idf_component_register(
    SRCS "ofrep_core.c" "ofrep_client.c"
    INCLUDE_DIRS "include"
    REQUIRES "esp_http_client" "json" "nvs_flash" "esp_timer" "freertos"
    PRIV_REQUIRES "mbedtls" "heap"
)

# ofrep_set_t is sized by OFREP_MAX_FLAGS. Define it for every user of the
# header, so ofrep_core.c (no sdkconfig.h) and its callers agree on the layout.
target_compile_definitions(${COMPONENT_LIB} PUBLIC "OFREP_MAX_FLAGS=${CONFIG_OFREP_MAX_FLAGS}")
