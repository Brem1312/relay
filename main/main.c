/**
 * @file main.c
 * @brief Volet Roulant — ESP32-C6 entry point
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

    /* All work is done in FreeRTOS tasks. app_main's task is no longer
     * needed — delete it to free the stack (typically ~3KB). */
    vTaskDelete(NULL);
}   