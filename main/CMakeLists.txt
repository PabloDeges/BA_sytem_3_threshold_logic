idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES
        driver
        esp_adc
        esp_http_client
        esp_driver_gpio
        esp_driver_i2c
        esp_pm
        esp_wifi
        esp_event
        esp_netif
        nvs_flash
        esp_timer
        freertos
        log
        esp_timer
        lwip
)
