/**
 * @file relay.c
 * @brief Relay / motor GPIO control + position estimation — ESP32-C6
 *
 * motor_set() is static — the only function that writes relay GPIOs.
 * It includes a hardware interlock backstop: if called to change
 * direction while already running, it cuts both relays and waits
 * RELAY_INTERLOCK_MS before energising the new direction.
 *
 * Position estimation (dead-reckoning):
 *   g_position_ms tracks elapsed motor run time, accumulated in the
 *   UP (+) or DOWN (-) direction, clamped to [0, full_travel_ms].
 *   On every motor stop the position is saved to NVS.
 *   At boot, the last saved position is restored. If no position has
 *   ever been saved (first boot), g_position_known stays false and
 *   relay_get_position_pct() returns -1 until the first stop.
 *
 * NOTE: motor_set() calls vTaskDelay() — task context only, never ISR.
 */

#include "relay.h"

#include <stdatomic.h>
#include <stdbool.h>
#include <inttypes.h>
#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define NVS_NAMESPACE       "volet"
#define NVS_KEY_TRAVEL      "full_travel_ms"
#define NVS_KEY_POSITION    "position_ms"
#define NVS_KEY_POS_KNOWN   "pos_known"

static const char *TAG = "RELAY";

static inline int64_t ms_to_us(int64_t ms) { return ms * 1000LL; }

/* ── Motor state ─────────────────────────────────────────────── */
static atomic_int      g_motor_state    = MOTOR_IDLE;
static atomic_int      g_full_travel_ms = FULL_TRAVEL_MS_DEFAULT;

/* ── Position state ──────────────────────────────────────────── */
static atomic_int      g_position_ms    = 0;    /* [0, full_travel_ms]        */
static atomic_int      g_position_known = 0;    /* 0 = unknown, 1 = known     */
static _Atomic int64_t g_motor_start_us = 0;    /* timestamp of last motor on */
static atomic_int      g_last_direction = MOTOR_IDLE; /* direction of current/last run */

/* ══════════════════════════════════════════════════════════════
 *  POSITION HELPERS
 * ══════════════════════════════════════════════════════════════ */

/* Save position to NVS — called from task context only. */
static void position_save(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGE(TAG, "position_save: nvs_open failed");
        return;
    }
    esp_err_t err;
    err = nvs_set_i32(h, NVS_KEY_POSITION, (int32_t)atomic_load(&g_position_ms));
    if (err != ESP_OK)
        ESP_LOGE(TAG, "position_save: nvs_set_i32 position failed: %s",
                 esp_err_to_name(err));
    err = nvs_set_u8(h, NVS_KEY_POS_KNOWN, 1);
    if (err != ESP_OK)
        ESP_LOGE(TAG, "position_save: nvs_set_u8 pos_known failed: %s",
                 esp_err_to_name(err));
    err = nvs_commit(h);
    if (err != ESP_OK)
        ESP_LOGE(TAG, "position_save: nvs_commit failed: %s",
                 esp_err_to_name(err));
    nvs_close(h);
}

/* Update position when the motor stops.
 * last_dir: direction the motor was running before this stop. */
static void position_update_on_stop(motor_state_t last_dir)
{
    int64_t start_us = atomic_load(&g_motor_start_us);
    if (start_us == 0 || last_dir == MOTOR_IDLE)
        return;

    int64_t elapsed_ms = (esp_timer_get_time() - start_us) / 1000;
    int full  = atomic_load(&g_full_travel_ms);
    int pos   = atomic_load(&g_position_ms);

    if (last_dir == MOTOR_UP) {
        pos += (int)elapsed_ms;
        if (pos > full) pos = full;
    } else {
        pos -= (int)elapsed_ms;
        if (pos < 0) pos = 0;
    }

    atomic_store(&g_position_ms, pos);
    atomic_store(&g_position_known, 1);
    atomic_store(&g_motor_start_us, 0);

    ESP_LOGI(TAG, "Position: %dms / %dms (%d%%)",
             pos, full, (pos * 100) / (full > 0 ? full : 1));

    position_save();
}

/* ══════════════════════════════════════════════════════════════
 *  STATIC MOTOR CONTROL  (not accessible outside this file)
 * ══════════════════════════════════════════════════════════════ */

static void motor_set(motor_state_t s)
{
    motor_state_t current = (motor_state_t)atomic_load(&g_motor_state);

    if (s == current) return;   /* no-op */

    /* Direction change: cut both relays, update position for the run
     * that just ended, then wait interlock dead-time. */
    if (s != MOTOR_IDLE && current != MOTOR_IDLE) {
        gpio_set_level(PIN_RELAY_UP,   RELAY_OFF);
        gpio_set_level(PIN_RELAY_DOWN, RELAY_OFF);
        position_update_on_stop(current);
        atomic_store(&g_motor_state, MOTOR_IDLE);
        ESP_LOGI(TAG, "STOP (direction change — interlock wait)");
        vTaskDelay(pdMS_TO_TICKS(RELAY_INTERLOCK_MS));
    }

    switch (s) {
        case MOTOR_IDLE:
            gpio_set_level(PIN_RELAY_UP,   RELAY_OFF);
            gpio_set_level(PIN_RELAY_DOWN, RELAY_OFF);
            position_update_on_stop(current);
            ESP_LOGI(TAG, "STOP");
            break;
        case MOTOR_UP:
            gpio_set_level(PIN_RELAY_DOWN, RELAY_OFF);
            gpio_set_level(PIN_RELAY_UP,   RELAY_ON);
            atomic_store(&g_motor_start_us, esp_timer_get_time());
            atomic_store(&g_last_direction, MOTOR_UP);
            ESP_LOGI(TAG, "UP  (position: %d%%)",
                     atomic_load(&g_position_known)
                         ? (atomic_load(&g_position_ms) * 100) /
                           (atomic_load(&g_full_travel_ms) > 0
                                ? atomic_load(&g_full_travel_ms) : 1)
                         : -1);
            break;
        case MOTOR_DOWN:
            gpio_set_level(PIN_RELAY_UP,   RELAY_OFF);
            gpio_set_level(PIN_RELAY_DOWN, RELAY_ON);
            atomic_store(&g_motor_start_us, esp_timer_get_time());
            atomic_store(&g_last_direction, MOTOR_DOWN);
            ESP_LOGI(TAG, "DOWN  (position: %d%%)",
                     atomic_load(&g_position_known)
                         ? (atomic_load(&g_position_ms) * 100) /
                           (atomic_load(&g_full_travel_ms) > 0
                                ? atomic_load(&g_full_travel_ms) : 1)
                         : -1);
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
    ESP_ERROR_CHECK(gpio_config(&cfg));
    motor_set(MOTOR_IDLE);
    ESP_LOGI(TAG, "Relays init (UP=GPIO%d, DOWN=GPIO%d)",
             PIN_RELAY_UP, PIN_RELAY_DOWN);

    /* NVS init */
    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES ||
        nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS needs erase (%s) — reinitialising",
                 esp_err_to_name(nvs_err));
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_err);

    /* Load persisted values */
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {

        /* Full travel time */
        int32_t val = 0;
        if (nvs_get_i32(h, NVS_KEY_TRAVEL, &val) == ESP_OK) {
            if (val >= FULL_TRAVEL_MS_MIN && val <= FULL_TRAVEL_MS_MAX) {
                atomic_store(&g_full_travel_ms, (int)val);
            } else {
                ESP_LOGW(TAG,
                    "NVS full_travel_ms %d out of range — using default %d",
                    (int)val, FULL_TRAVEL_MS_DEFAULT);
            }
        }

        /* Position */
        uint8_t known = 0;
        if (nvs_get_u8(h, NVS_KEY_POS_KNOWN, &known) == ESP_OK && known) {
            int32_t pos = 0;
            if (nvs_get_i32(h, NVS_KEY_POSITION, &pos) == ESP_OK) {
                int full = atomic_load(&g_full_travel_ms);
                if (pos < 0)    pos = 0;
                if (pos > full) pos = full;
                atomic_store(&g_position_ms, (int)pos);
                atomic_store(&g_position_known, 1);
            }
        }

        nvs_close(h);
    }

    ESP_LOGI(TAG, "Full travel: %dms", atomic_load(&g_full_travel_ms));
    if (atomic_load(&g_position_known)) {
        int pos  = atomic_load(&g_position_ms);
        int full = atomic_load(&g_full_travel_ms);
        ESP_LOGI(TAG, "Position restored: %dms (%d%%)",
                 pos, (pos * 100) / (full > 0 ? full : 1));
    } else {
        ESP_LOGI(TAG, "Position: unknown (will be estimated after first run)");
    }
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
    if (ms < FULL_TRAVEL_MS_MIN) ms = FULL_TRAVEL_MS_MIN;
    if (ms > FULL_TRAVEL_MS_MAX) ms = FULL_TRAVEL_MS_MAX;

    atomic_store(&g_full_travel_ms, ms);

    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) == ESP_OK) {
        esp_err_t err = nvs_set_i32(h, NVS_KEY_TRAVEL, (int32_t)ms);
        if (err != ESP_OK)
            ESP_LOGE(TAG, "NVS write failed: %s", esp_err_to_name(err));
        else
            nvs_commit(h);
        nvs_close(h);
    } else {
        ESP_LOGE(TAG, "NVS open failed — full_travel_ms not persisted");
    }
}

int relay_get_position_pct(void)
{
    if (!atomic_load(&g_position_known))
        return -1;

    int pos  = atomic_load(&g_position_ms);
    int full = atomic_load(&g_full_travel_ms);

    /* If motor is currently running, factor in the live elapsed time */
    int64_t start_us = atomic_load(&g_motor_start_us);
    if (start_us != 0) {
        int64_t elapsed_ms = (esp_timer_get_time() - start_us) / 1000;
        int dir = atomic_load(&g_last_direction);
        if (dir == MOTOR_UP) {
            pos += (int)elapsed_ms;
            if (pos > full) pos = full;
        } else if (dir == MOTOR_DOWN) {
            pos -= (int)elapsed_ms;
            if (pos < 0) pos = 0;
        }
    }

    if (full <= 0) return 0;
    return (pos * 100) / full;
}

bool relay_is_position_known(void)
{
    return (bool)atomic_load(&g_position_known);
}

/* ── Interlock helpers for button.c ─────────────────────────── */

void relay_cut_opposite(bool going_up)
{
    gpio_set_level(going_up ? PIN_RELAY_DOWN : PIN_RELAY_UP, RELAY_OFF);
}

void relay_apply_move(bool going_up)
{
    motor_set(going_up ? MOTOR_UP : MOTOR_DOWN);
}