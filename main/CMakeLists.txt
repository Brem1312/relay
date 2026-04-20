idf_component_register(
    SRCS
        "main.cpp"
        "app_driver.cpp"
        "app_logic.cpp"
        "button.c"
        "relay.c"
        "led.c"

    INCLUDE_DIRS
        "."
        "${ESP_MATTER_PATH}/examples/common/utils"
    PRIV_REQUIRES
        esp_matter             # Window Covering endpoint, attribute reporting
        nvs_flash              # already used by relay.c
        driver                 # GPIO, LEDC
        esp_timer
        freertos
        esp_wifi
        esp_event
        esp_netif
)