/**
 * @file button.c
 * @brief Button input driver — ISR, debounce, FSM, config mode — ESP32-C6
 *
 * Depends on relay.h / relay.c for motor control.
 *
 * FSM (normal mode):
 *   IDLE    + short press → start motor in pressed direction → RUNNING (toggle)
 *   IDLE    + long press  → start motor while held → RUNNING, stop on release
 *   RUNNING + any press   → stop motor             → IDLE
 *
 * Config mode (hold both buttons 6s):
 *   Short press UP   → full travel time +1s
 *   Short press DOWN → full travel time -1s
 *   Hold both 6s     → save and exit
 */

#include "button.h"
#include "relay.h"
#include "led.h"

#include <stdatomic.h>
#include <inttypes.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

static const char *TAG = "BUTTON";

static inline int64_t ms_to_us(int64_t ms) { return ms * 1000LL; }

/* ══════════════════════════════════════════════════════════════
 *  TYPES
 * ══════════════════════════════════════════════════════════════ */

typedef struct {
    gpio_num_t pin;
    int        level;       /* 0 = press, 1 = release */
    int64_t    timestamp;   /* esp_timer_get_time() µs */
} btn_event_t;

typedef struct {
    bool    is_pressed;
    int64_t last_fall_ts;
    int64_t last_rise_ts;
    int64_t ignore_until_ts;
} btn_state_t;

typedef enum { ILOCK_NONE=0, ILOCK_TO_UP, ILOCK_TO_DOWN } ilock_dir_t;

/* ══════════════════════════════════════════════════════════════
 *  PRIVATE STATE
 * ══════════════════════════════════════════════════════════════ */

static QueueHandle_t g_btn_queue          = NULL;
static atomic_int    g_btn_overflow_count = 0;

/* ══════════════════════════════════════════════════════════════
 *  ISR
 * ══════════════════════════════════════════════════════════════ */

static void IRAM_ATTR gpio_isr_handler(void *arg)
{
    gpio_num_t pin = (gpio_num_t)(uintptr_t)arg;
    btn_event_t evt = {
        .pin       = pin,
        .level     = gpio_get_level(pin),
        .timestamp = esp_timer_get_time(),
    };
    BaseType_t woke = pdFALSE;
    if (xQueueSendFromISR(g_btn_queue, &evt, &woke) != pdPASS)
        atomic_fetch_add_explicit(&g_btn_overflow_count, 1, memory_order_relaxed);
    portYIELD_FROM_ISR(woke);
}

/* ══════════════════════════════════════════════════════════════
 *  DEBOUNCE FILTERS
 * ══════════════════════════════════════════════════════════════ */

static bool handle_fall(btn_state_t *btn, int64_t ts, int64_t now_us)
{
    if (btn->is_pressed)                                           return false;
    if (ts  < btn->ignore_until_ts)                                return false;
    if (ts  - btn->last_fall_ts < ms_to_us(DEBOUNCE_MS))          return false;
    if (ts  - btn->last_rise_ts < ms_to_us(DEBOUNCE_MS))          return false;

    btn->last_fall_ts = ts;
    btn->is_pressed   = true;
    return true;
}

static bool handle_rise(btn_state_t *btn, int64_t ts, int64_t now_us)
{
    if (!btn->is_pressed)                                          return false;
    if (ts - btn->last_fall_ts < ms_to_us(BOUNCE_WINDOW_MS))      return false;

    btn->last_rise_ts    = ts;
    btn->is_pressed      = false;
    btn->ignore_until_ts = now_us + ms_to_us(BOUNCE_WINDOW_MS);
    return true;
}

/* ══════════════════════════════════════════════════════════════
 *  CONFIG MODE
 * ══════════════════════════════════════════════════════════════ */

static void run_config_mode(void)
{
    led_set_mode(LED_BREATHING);

    ESP_LOGI(TAG, "╔══════════════════════════════════╗");
    ESP_LOGI(TAG, "║       CONFIG MODE ENTERED        ║");
    ESP_LOGI(TAG, "╚══════════════════════════════════╝");
    ESP_LOGI(TAG, "  UP   = +1s | DOWN = -1s");
    ESP_LOGI(TAG, "  Hold both 6s = save & exit");
    ESP_LOGI(TAG, "  Full travel : %ds",
             relay_get_full_travel_ms() / 1000);

    int working_ms = relay_get_full_travel_ms();

    btn_event_t evt;
    btn_state_t up   = {0};
    btn_state_t down = {0};
    bool    both_held       = false;
    int64_t both_held_since = 0;

    xQueueReset(g_btn_queue);

    while (1) {
        bool got = xQueueReceive(g_btn_queue, &evt, pdMS_TO_TICKS(CONFIG_POLL_MS));
        int64_t now_us = esp_timer_get_time();

        if (both_held && (now_us - both_held_since) / 1000 >= CONFIG_HOLD_MS) {
            relay_save_full_travel_ms(working_ms);
            led_set_mode(LED_OFF);
            ESP_LOGI(TAG, "╔══════════════════════════════════╗");
            ESP_LOGI(TAG, "║       CONFIG SAVED & EXIT        ║");
            ESP_LOGI(TAG, "╚══════════════════════════════════╝");
            ESP_LOGI(TAG, "  Full travel : %ds", working_ms / 1000);
            xQueueReset(g_btn_queue);
            return;
        }

        if (!got) continue;

        bool is_up   = (evt.pin == PIN_BTN_UP);
        bool is_fall = (evt.level == 0);
        btn_state_t *btn = is_up ? &up : &down;

        if (is_fall) {
            if (!handle_fall(btn, evt.timestamp, now_us)) continue;

            if (up.is_pressed && down.is_pressed && !both_held) {
                both_held       = true;
                both_held_since = now_us;
                ESP_LOGI(TAG, "  Hold 6s to save & exit...");
            }
        } else {
            if (!handle_rise(btn, evt.timestamp, now_us)) continue;

            if (both_held) {
                int64_t held_ms = (now_us - both_held_since) / 1000;
                if (held_ms < CONFIG_HOLD_MS) {
                    both_held = false;
                    ESP_LOGI(TAG, "  Released too early (%lldms) — still in config",
                             held_ms);
                }
                continue;
            }

            int64_t held_ms = (now_us - btn->last_fall_ts) / 1000;
            if (held_ms < CONFIG_HOLD_MS) {
                working_ms += is_up ? FULL_TRAVEL_MS_STEP : -FULL_TRAVEL_MS_STEP;
                if (working_ms > FULL_TRAVEL_MS_MAX) working_ms = FULL_TRAVEL_MS_MAX;
                if (working_ms < FULL_TRAVEL_MS_MIN) working_ms = FULL_TRAVEL_MS_MIN;
                led_pulse(LED_PULSE_MS);
                ESP_LOGI(TAG, "  Full travel : %ds", working_ms / 1000);
            }
        }
    }
}

/* ══════════════════════════════════════════════════════════════
 *  HANDLER TASK
 * ══════════════════════════════════════════════════════════════ */

static void button_handler_task(void *pvParameters)
{
    btn_event_t evt;
    btn_state_t up   = {0};
    btn_state_t down = {0};

    bool    both_held       = false;
    int64_t both_held_since = 0;

    ilock_dir_t ilock_dir      = ILOCK_NONE;
    int64_t     ilock_deadline = 0;

    bool    long_press_active    = false;
    bool    motor_started_by_up  = false;

    /* Need direct access to g_motor_state for the RUNNING check */
    extern atomic_int g_motor_state;

    while (1) {
        bool got = xQueueReceive(g_btn_queue, &evt, pdMS_TO_TICKS(BTN_TASK_POLL_MS));
        int64_t now_us = esp_timer_get_time();

        /* ── Complete pending interlock ──────────────────────── */
        if (ilock_dir != ILOCK_NONE && now_us >= ilock_deadline) {
            motor_set(ilock_dir == ILOCK_TO_UP ? MOTOR_UP : MOTOR_DOWN);
            ilock_dir = ILOCK_NONE;
        }

        /* ── Config entry ────────────────────────────────────── */
        if (both_held && (now_us - both_held_since) / 1000 >= CONFIG_HOLD_MS) {
            ilock_dir         = ILOCK_NONE;
            long_press_active = false;
            both_held         = false;
            motor_set(MOTOR_IDLE);
            up   = (btn_state_t){0};
            down = (btn_state_t){0};
            run_config_mode();
            int64_t unblock = esp_timer_get_time() + ms_to_us(STOP_LOCKOUT_MS);
            up   = (btn_state_t){ .ignore_until_ts = unblock };
            down = (btn_state_t){ .ignore_until_ts = unblock };
            xQueueReset(g_btn_queue);
            continue;
        }

        if (!got) continue;

        bool is_up   = (evt.pin == PIN_BTN_UP);
        bool is_fall = (evt.level == 0);
        btn_state_t *btn = is_up ? &up : &down;

        /* ── Rising edge ─────────────────────────────────────── */
        if (!is_fall) {
            if (!handle_rise(btn, evt.timestamp, now_us)) continue;

            if (both_held) {
                int64_t held_ms = (now_us - both_held_since) / 1000;
                if (held_ms < CONFIG_HOLD_MS) {
                    both_held = false;
                    ESP_LOGI(TAG, "Both released early — config cancelled");
                }
            }

            if (long_press_active && (is_up == motor_started_by_up)) {
                long_press_active = false;
                int64_t held_ms = (btn->last_rise_ts - btn->last_fall_ts) / 1000;
                if (held_ms >= LONG_PRESS_MS) {
                    ilock_dir = ILOCK_NONE;
                    motor_set(MOTOR_IDLE);
                    btn->ignore_until_ts = now_us + ms_to_us(STOP_LOCKOUT_MS);
                    ESP_LOGI(TAG, "Long press release → STOP (%lldms)", held_ms);
                } else {
                    ESP_LOGI(TAG, "Short press — motor keeps running (%lldms)", held_ms);
                }
            }
            continue;
        }

        /* ── Falling edge ────────────────────────────────────── */
        if (!handle_fall(btn, evt.timestamp, now_us)) continue;

        if (up.is_pressed && down.is_pressed) {
            ilock_dir         = ILOCK_NONE;
            long_press_active = false;
            motor_set(MOTOR_IDLE);
            if (!both_held) {
                both_held       = true;
                both_held_since = now_us;
                ESP_LOGI(TAG, "Both held — hold 6s for config...");
            }
            continue;
        }
        both_held = false;

        /* ── RUNNING: any press → stop ───────────────────────── */
        if (atomic_load(&g_motor_state) != MOTOR_IDLE || ilock_dir != ILOCK_NONE) {
            ilock_dir         = ILOCK_NONE;
            long_press_active = false;
            motor_set(MOTOR_IDLE);
            btn->is_pressed      = false;
            btn->ignore_until_ts = now_us + ms_to_us(STOP_LOCKOUT_MS);
            ESP_LOGI(TAG, "Press → STOP");
            continue;
        }

        /* ── IDLE: press → start ─────────────────────────────── */
        gpio_set_level(is_up ? PIN_RELAY_DOWN : PIN_RELAY_UP, RELAY_OFF);
        ilock_dir           = is_up ? ILOCK_TO_UP : ILOCK_TO_DOWN;
        ilock_deadline      = now_us + ms_to_us(RELAY_INTERLOCK_MS);
        long_press_active   = true;
        motor_started_by_up = is_up;
        ESP_LOGI(TAG, "%s pressed → starting", is_up ? "UP" : "DOWN");
    }
}

/* ══════════════════════════════════════════════════════════════
 *  INIT
 * ══════════════════════════════════════════════════════════════ */

void button_driver_init(void)
{
    g_btn_queue = xQueueCreate(BTN_QUEUE_SIZE, sizeof(btn_event_t));
    if (g_btn_queue == NULL) {
        ESP_LOGE(TAG, "Fatal: queue alloc failed");
        return;
    }

    gpio_config_t cfg = {
        .pin_bit_mask = (1ULL << PIN_BTN_UP) | (1ULL << PIN_BTN_DOWN),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_ANYEDGE,
    };
    gpio_config(&cfg);

    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
        ESP_LOGE(TAG, "gpio_install_isr_service failed: %s", esp_err_to_name(err));

    ESP_ERROR_CHECK(gpio_isr_handler_add(PIN_BTN_UP,
        gpio_isr_handler, (void *)(uintptr_t)PIN_BTN_UP));
    ESP_ERROR_CHECK(gpio_isr_handler_add(PIN_BTN_DOWN,
        gpio_isr_handler, (void *)(uintptr_t)PIN_BTN_DOWN));

    xTaskCreate(button_handler_task, "btn_handler", 4096, NULL, 5, NULL);

    ESP_LOGI(TAG, "Buttons init (UP=GPIO%d, DOWN=GPIO%d) [ISR, anyedge]",
             PIN_BTN_UP, PIN_BTN_DOWN);
}

/* ══════════════════════════════════════════════════════════════
 *  PUBLIC API
 * ══════════════════════════════════════════════════════════════ */

int relay_get_btn_overflow_count(void)
{
    return atomic_load(&g_btn_overflow_count);
}