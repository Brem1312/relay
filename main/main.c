#include <stdio.h>

/**
 * @file main.c
 * @brief Example usage of relay_button_driver for ESP32-C6
 */

#include "relay_button_driver.h"
#include "freertos/FreeRTOS.h"


void app_main(void)
{
    relay_button_driver_start();
    // Driver runs autonomously in its FreeRTOS task.
    // Add your own application logic here if needed.
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}