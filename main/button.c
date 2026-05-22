/**
 * @file button.c
 * @brief Button input driver — ISR, debounce, FSM, config mode — ESP32-C6
 *
 * FSM (normal mode):
 *   IDLE    + short press → start motor in pressed direction → RUNNING (toggle)
 *   IDLE    + long press  → motor runs while held, stops on release
 *   RUNNING + any press   → stop → IDLE
 *
 * Config mode (hold both buttons 6s):
 *   Short UP / DOWN → full travel ±1s
 *   Hold both 6s    → save to NVS and exit
 */

#include "button.h"
#include "relay.h"
#include "led.h"

#include <stdatomic.h>
#include <inttypes.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_err.h"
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
    int        level;     /* 0 = press, 1 = release */
    int64_t    timestamp; /* esp_timer_get_time() µs */
    bool       is_remote; /* true = remote GPIO, false = physical button */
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
        .is_remote = (pin == PIN_BTN_UP_REMOTE || pin == PIN_BTN_DOWN_REMOTE),
    };
    BaseType_t woke = pdFALSE;
    if (xQueueSendFromISR(g_btn_queue, &evt, &woke) != pdPASS)
        atomic_fetch_add_explicit(&g_btn_overflow_count, 1, memory_order_relaxed);
    portYIELD_FROM_ISR(woke);
}

/* ══════════════════════════════════════════════════════════════
 *  DEBOUNCE FILTERS
 * ══════════════════════════════════════════════════════════════ */

/* now_us removed from handle_fall — it was accepted but never used */
static bool handle_fall(btn_state_t *btn, int64_t ts)
{
    if (btn->is_pressed)                                          return false;
    if (ts < btn->ignore_until_ts)                                return false;
    if (ts - btn->last_fall_ts < ms_to_us(DEBOUNCE_MS))          return false;
    if (ts - btn->last_rise_ts < ms_to_us(DEBOUNCE_MS))          return false;

    btn->last_fall_ts = ts;
    btn->is_pressed   = true;
    return true;
}

static bool handle_rise(btn_state_t *btn, int64_t ts, int64_t now_us)
{
    if (!btn->is_pressed)                                         return false;
    if (ts - btn->last_fall_ts < ms_to_us(BOUNCE_WINDOW_MS))     return false;

    btn->last_rise_ts    = ts;
    btn->is_pressed      = false;
    btn->ignore_until_ts = now_us + ms_to_us(BOUNCE_WINDOW_MS);
    return true;
}

/* ══════════════════════════════════════════════════════════════
 *  QUEUE DRAIN HELPER
 *
 *  Explicit drain instead of xQueueReset() — intent documented
 *  at each call site. Used at config entry/exit boundaries.
 * ══════════════════════════════════════════════════════════════ */

static void drain_btn_queue(void)
{
    btn_event_t discard;
    while (xQueueReceive(g_btn_queue, &discard, 0) == pdTRUE) { /* drop */ }
}
/* Wait until both buttons are physically released (both GPIOs read HIGH).
 * Called at config entry and exit — fingers are still on the buttons when
 * the 6s threshold is detected. Blocks until both fingers have lifted,
 * then drains any events that accumulated during the wait.
 * Only call from task context — uses vTaskDelay. */
static void wait_for_both_released(void)
{
    ESP_LOGI(TAG, "  Waiting for buttons to be released...");
    while (gpio_get_level(PIN_BTN_UP)          == 0 ||
           gpio_get_level(PIN_BTN_DOWN)        == 0 ||
           gpio_get_level(PIN_BTN_UP_REMOTE)   == 0 ||
           gpio_get_level(PIN_BTN_DOWN_REMOTE) == 0) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    /* Settle window: absorb bounce from the release itself */
    vTaskDelay(pdMS_TO_TICKS(BOUNCE_WINDOW_MS));
    drain_btn_queue();
    ESP_LOGI(TAG, "  Buttons released — ready for input");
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

    /* Wait for fingers to physically lift before accepting config input */
    wait_for_both_released();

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
            /* Wait for fingers to physically lift before returning to normal mode */
            wait_for_both_released();
            return;
        }

        if (!got) continue;
        if (evt.pin != PIN_BTN_UP && evt.pin != PIN_BTN_DOWN) continue;


        bool is_up   = (evt.pin == PIN_BTN_UP);
        bool is_fall = (evt.level == 0);
        btn_state_t *btn = is_up ? &up : &down;

        if (is_fall) {
            if (!handle_fall(btn, evt.timestamp)) continue;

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
                    ESP_LOGI(TAG, "  Released too early (%" PRId64 "ms) — still in config",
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
    btn_state_t up        = {0};   /* physical UP   */
    btn_state_t down      = {0};   /* physical DOWN */
    btn_state_t up_rem    = {0};   /* remote UP     */
    btn_state_t down_rem  = {0};   /* remote DOWN   */

    bool    both_held         = false;
    int64_t both_held_since   = 0;
    ilock_dir_t ilock_dir     = ILOCK_NONE;
    int64_t     ilock_deadline = 0;
    bool    long_press_active  = false;
    bool    motor_started_by_up = false;

    while (1) {
        bool got = xQueueReceive(g_btn_queue, &evt, pdMS_TO_TICKS(BTN_TASK_POLL_MS));
        int64_t now_us = esp_timer_get_time();

        /* ── Complete pending interlock ──────────────────────── */
        if (ilock_dir != ILOCK_NONE && now_us >= ilock_deadline) {
            relay_apply_move(ilock_dir == ILOCK_TO_UP);
            ilock_dir = ILOCK_NONE;
        }

        /* ── Config entry ────────────────────────────────────── */
        if (both_held && (now_us - both_held_since) / 1000 >= CONFIG_HOLD_MS) {
            ilock_dir         = ILOCK_NONE;
            long_press_active = false;
            both_held         = false;
            relay_stop();
            up       = (btn_state_t){0};
            down     = (btn_state_t){0};
            up_rem   = (btn_state_t){0};
            down_rem = (btn_state_t){0};
            run_config_mode();
            /* Block both buttons post-config — fingers still lifting */
            int64_t unblock = esp_timer_get_time() + ms_to_us(STOP_LOCKOUT_MS);
            up       = (btn_state_t){ .ignore_until_ts = unblock };
            down     = (btn_state_t){ .ignore_until_ts = unblock };
            up_rem   = (btn_state_t){ .ignore_until_ts = unblock };
            down_rem = (btn_state_t){ .ignore_until_ts = unblock };
            /* Deliberate purge: discard lift-off events */
            drain_btn_queue();
            continue;
        }

        if (!got) continue;

        bool is_up     = (evt.pin == PIN_BTN_UP || evt.pin == PIN_BTN_UP_REMOTE);
        bool is_fall   = (evt.level == 0);
        bool is_remote = evt.is_remote; /* tagged at ISR time */

        /* Route event to the correct per-button debounce state */
        btn_state_t *btn;
        if      (evt.pin == PIN_BTN_UP)          btn = &up;
        else if (evt.pin == PIN_BTN_DOWN)         btn = &down;
        else if (evt.pin == PIN_BTN_UP_REMOTE)    btn = &up_rem;
        else                                      btn = &down_rem;

        /* ── Remote mutual exclusion ─────────────────────────
         * If one remote button is already pressed, ignore falls from
         * the other remote button. Physical buttons are not affected. */
        if (is_remote && is_fall &&
            (up_rem.is_pressed || down_rem.is_pressed ||
             up.is_pressed     || down.is_pressed)) continue;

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
                    relay_stop();
                    btn->ignore_until_ts = now_us + ms_to_us(STOP_LOCKOUT_MS);
                    ESP_LOGI(TAG, "Long press release → STOP (%" PRId64 "ms)", held_ms);
                } else {
                    ESP_LOGI(TAG, "Short press — motor keeps running (%" PRId64 "ms)",
                             held_ms);
                }
            }
            continue;
        }

        /* ── Falling edge ────────────────────────────────────── */
        if (!handle_fall(btn, evt.timestamp)) continue;

        /* Config entry — physical buttons only, remote buttons excluded */
        if (!is_remote && up.is_pressed && down.is_pressed) {
            ilock_dir         = ILOCK_NONE;
            long_press_active = false;
            relay_stop();
            if (!both_held) {
                both_held       = true;
                both_held_since = now_us;
                ESP_LOGI(TAG, "Both held — hold 6s for config...");
            }
            continue;
        }
        if (!is_remote) both_held = false;

        /* ── RUNNING: any press → stop ───────────────────────── */
        if (relay_get_state() != MOTOR_IDLE || ilock_dir != ILOCK_NONE) {
            ilock_dir         = ILOCK_NONE;
            long_press_active = false;
            relay_stop();
            btn->is_pressed      = false;
            btn->ignore_until_ts = now_us + ms_to_us(STOP_LOCKOUT_MS);
            ESP_LOGI(TAG, "Press → STOP");
            continue;
        }

        /* ── IDLE: press → start non-blocking interlock ─────── */
        /* Check if we're at a limit before accepting the press */
        if (!relay_can_move_direction(is_up)) {
            btn->is_pressed      = false;
            btn->ignore_until_ts = now_us + ms_to_us(STOP_LOCKOUT_MS);
            ESP_LOGI(TAG, "%s press ignored - at %s limit",
                    is_up ? "UP" : "DOWN",
                    is_up ? "top (100%%)" : "bottom (0%%)");
            continue;
        }

        relay_cut_opposite(is_up);   /* de-energise opposite relay via relay.c */
        ilock_dir           = is_up ? ILOCK_TO_UP : ILOCK_TO_DOWN;
        ilock_deadline      = now_us + ms_to_us(RELAY_INTERLOCK_MS);
        long_press_active   = true;
        motor_started_by_up = is_up;
        ESP_LOGI(TAG, "%s pressed -> starting [%s]",
                is_up ? "UP" : "DOWN",
                is_remote ? "REMOTE" : "PHYSICAL");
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
        .pin_bit_mask = (1ULL << PIN_BTN_UP)        | (1ULL << PIN_BTN_DOWN) |
                         (1ULL << PIN_BTN_UP_REMOTE) | (1ULL << PIN_BTN_DOWN_REMOTE),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_ANYEDGE,
    };
    ESP_ERROR_CHECK(gpio_config(&cfg));

    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
        ESP_LOGE(TAG, "gpio_install_isr_service failed: %s", esp_err_to_name(err));

    ESP_ERROR_CHECK(gpio_isr_handler_add(PIN_BTN_UP,
        gpio_isr_handler, (void *)(uintptr_t)PIN_BTN_UP));
    ESP_ERROR_CHECK(gpio_isr_handler_add(PIN_BTN_DOWN,
        gpio_isr_handler, (void *)(uintptr_t)PIN_BTN_DOWN));
    ESP_ERROR_CHECK(gpio_isr_handler_add(PIN_BTN_UP_REMOTE,
        gpio_isr_handler, (void *)(uintptr_t)PIN_BTN_UP_REMOTE));
    ESP_ERROR_CHECK(gpio_isr_handler_add(PIN_BTN_DOWN_REMOTE,
        gpio_isr_handler, (void *)(uintptr_t)PIN_BTN_DOWN_REMOTE));

    /* Check xTaskCreate — failure = heap exhausted */
    BaseType_t ret = xTaskCreate(button_handler_task, "btn_handler",
                                 4096, NULL, 5, NULL);
    if (ret != pdPASS) {
        ESP_LOGE(TAG, "Fatal: failed to create btn_handler task");
        return;
    }

    ESP_LOGI(TAG, "Buttons init physical(UP=%d DOWN=%d) remote(UP=%d DOWN=%d)",
             PIN_BTN_UP, PIN_BTN_DOWN, PIN_BTN_UP_REMOTE, PIN_BTN_DOWN_REMOTE);
}

/* ──────────────────────────────────────────────────────────── */

int button_get_overflow_count(void)
{
    return atomic_load(&g_btn_overflow_count);
}