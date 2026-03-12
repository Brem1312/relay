/**
 * @file relay.c
 * @brief Relay / motor GPIO control — ESP32-C6
 */

#include "relay.h"

#include <stdatomic.h>
#include "esp_log.h"
#include "driver/gpio.h"
#include "nvs_flash.h"
#include "nvs.h"


#define NVS_NAMESPACE   "volet"
#define NVS_KEY_TRAVEL  "full_travel_ms"

static const char *TAG = "RELAY";

atomic_int g_motor_state    = MOTOR_IDLE;
atomic_int g_full_travel_ms = FULL_TRAVEL_MS_DEFAULT;

/* ══════════════════════════════════════════════════════════════
 *  MOTOR CONTROL
 * ══════════════════════════════════════════════════════════════ */

void motor_set(motor_state_t s)
{
    switch (s) {
        case MOTOR_IDLE:
            gpio_set_level(PIN_RELAY_UP,   RELAY_OFF);
            gpio_set_level(PIN_RELAY_DOWN, RELAY_OFF);
            ESP_LOGI(TAG, "STOP");
            break;
        case MOTOR_UP:
            gpio_set_level(PIN_RELAY_DOWN, RELAY_OFF);
            gpio_set_level(PIN_RELAY_UP,   RELAY_ON);
            ESP_LOGI(TAG, "UP");
            break;
        case MOTOR_DOWN:
            gpio_set_level(PIN_RELAY_UP,   RELAY_OFF);
            gpio_set_level(PIN_RELAY_DOWN, RELAY_ON);
            ESP_LOGI(TAG, "DOWN");
            break;
    }
    atomic_store(&g_motor_state, s);
}

/* ══════════════════════════════════════════════════════════════
 *  INIT
 * ══════════════════════════════════════════════════════════════ */

void relay_init(void)
{
    gpio_config_t cfg = {
        .pin_bit_mask = (1ULL << PIN_RELAY_UP) | (1ULL << PIN_RELAY_DOWN),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&cfg);
    motor_set(MOTOR_IDLE);
    ESP_LOGI(TAG, "Relays init (UP=GPIO%d, DOWN=GPIO%d)",
             PIN_RELAY_UP, PIN_RELAY_DOWN);
    nvs_flash_init();
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        int32_t val = 0;
        if (nvs_get_i32(h, NVS_KEY_TRAVEL, &val) == ESP_OK)
            atomic_store(&g_full_travel_ms, (int)val);
        nvs_close(h);
    }
    ESP_LOGI(TAG, "Full travel: %dms", atomic_load(&g_full_travel_ms));

}

/* ══════════════════════════════════════════════════════════════
 *  PUBLIC API
 * ══════════════════════════════════════════════════════════════ */

void relay_stop(void)
{
    if (atomic_load(&g_motor_state) != MOTOR_IDLE)
        motor_set(MOTOR_IDLE);
}

motor_state_t relay_get_state(void)
{
    return (motor_state_t)atomic_load(&g_motor_state);
}

int relay_get_full_travel_ms(void)
{
    return atomic_load(&g_full_travel_ms);
}

void relay_save_full_travel_ms(int ms)
{
    atomic_store(&g_full_travel_ms, ms);
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, NVS_KEY_TRAVEL, (int32_t)ms);
        nvs_commit(h);
        nvs_close(h);
    }
}