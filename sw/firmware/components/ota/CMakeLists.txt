# Reusable OTA component: firmware update over HTTP, optional two-slot web bundle. Depends only on ESP-IDF; the app injects
# authorization, the safe-to-start check and the sleep hold through ota::Config (docs/ota.md).
idf_component_register(
    SRCS "ota.cpp"
    INCLUDE_DIRS "include"
    REQUIRES esp_http_server
    PRIV_REQUIRES app_update esp_partition esp_app_format esp_timer esp_system freertos log heap
)

target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Werror)
