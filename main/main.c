#include <stdio.h>

/**
 * @file main.c
 * @brief Volet Roulant — ESP32-C6
 */

#include "relay.h"
#include "button.h"
#include "led.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

void app_main(void)
{
    relay_init();
    led_init();
    button_driver_init();

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}