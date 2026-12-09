
idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES
        esp_driver_ledc
        esp_driver_gpio
        esp_driver_i2c
        esp_event
        nvs_flash
        esp_rainmaker
        rmaker_system_ctrl
        rmaker_app_network
        rmaker_app_insights
        dht
        esp_https_ota
        esp_http_client
        app_update
        mbedtls
)
