/**
 * @file led.c
 * @brief LED indicator driver — LEDC PWM, FreeRTOS task — ESP32-C6
 *
 * Breathing: triangle wave (0→max→0), integer arithmetic only.
 * Pulse overlay: led_pulse(ms) blinks on top of the current mode.
 * The task parks with ulTaskNotifyTake(portMAX_DELAY) when idle.
 *
 * Thread safety:
 *   g_led_mode and g_pulse_ticks are atomic_int.
 *   led_set_mode() and led_pulse() are safe from any task context.
 *   Do NOT call from ISR — use xTaskNotifyGiveFromISR if needed.
 */

#include "led.h"

#include <stdatomic.h>
#include "esp_log.h"
#include "esp_err.h"
#include "driver/ledc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "LED";

#define DUTY_MAX  ((1u << 10) - 1u)   /* 10-bit PWM: 0–1023 */

/* Compile-time guard: BREATH_HALF_TICKS must be > 0 to avoid
 * division-by-zero in the triangle wave calculation. */
#define BREATH_HALF_TICKS  (LED_BREATH_PERIOD_MS / 2 / LED_TASK_POLL_MS)
_Static_assert(BREATH_HALF_TICKS > 0,
    "BREATH_HALF_TICKS is 0 — check LED_BREATH_PERIOD_MS and LED_TASK_POLL_MS");

static atomic_int   g_led_mode    = LED_OFF;
static atomic_int   g_pulse_ticks = 0;
static TaskHandle_t g_led_task    = NULL;

/* ──────────────────────────────────────────────────────────── */

static void set_duty(uint32_t duty)
{
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LED_LEDC_CHANNEL, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LED_LEDC_CHANNEL);
}

/* ──────────────────────────────────────────────────────────── */

static void led_task(void *pvParameters)
{
    int breath_tick = 0;

    while (1) {

        /* Park when nothing to do — zero CPU wakeups while idle */
        if (atomic_load(&g_led_mode)    == LED_OFF &&
            atomic_load(&g_pulse_ticks) == 0) {
            set_duty(0);
            breath_tick = 0;
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        }

        vTaskDelay(pdMS_TO_TICKS(LED_TASK_POLL_MS));

        /* ── Pulse overlay ───────────────────────────────────── */
        {
            /* C11 CAS retry loop — correct decrement under concurrent
             * led_pulse() calls. On failure, 'expected' is updated to
             * the actual current value and we retry immediately. */
            int expected = atomic_load(&g_pulse_ticks);
            while (expected > 0 &&
                   !atomic_compare_exchange_weak(
                       &g_pulse_ticks, &expected, expected - 1))
                ; /* expected refreshed by failed CAS — retry */

            if (expected > 0) {
                set_duty(DUTY_MAX);
                continue;
            }
        }

        /* ── Base mode ───────────────────────────────────────── */
        switch ((led_mode_t)atomic_load(&g_led_mode)) {

            case LED_OFF:
                set_duty(0);
                breath_tick = 0;
                break;

            case LED_BREATHING: {
                /* Triangle wave: ramp up BREATH_HALF_TICKS ticks, then down.
                 * Pure integer arithmetic — no floats. */
                uint32_t duty;
                if (breath_tick < BREATH_HALF_TICKS) {
                    duty = ((uint32_t)breath_tick * DUTY_MAX) / BREATH_HALF_TICKS;
                } else {
                    int down = breath_tick - BREATH_HALF_TICKS;
                    duty = DUTY_MAX - ((uint32_t)down * DUTY_MAX) / BREATH_HALF_TICKS;
                }
                set_duty(duty);
                breath_tick = (breath_tick + 1) % (2 * BREATH_HALF_TICKS);
                break;
            }

            default:
                set_duty(0);   /* safe fallback for unknown mode */
                break;
        }
    }
}

/* ──────────────────────────────────────────────────────────── */

void led_set_mode(led_mode_t mode)
{
    atomic_store(&g_led_mode, (int)mode);
    if (g_led_task != NULL)
        xTaskNotifyGive(g_led_task);
}

void led_pulse(int ms)
{
    int ticks = ms / LED_TASK_POLL_MS;
    if (ticks < 1) ticks = 1;
    atomic_store(&g_pulse_ticks, ticks);
    if (g_led_task != NULL)
        xTaskNotifyGive(g_led_task);
}

void led_init(void)
{
    ledc_timer_config_t timer = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LED_LEDC_RESOLUTION,
        .timer_num       = LED_LEDC_TIMER,
        .freq_hz         = LED_LEDC_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer));

    ledc_channel_config_t channel = {
        .gpio_num   = PIN_LED,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = LED_LEDC_CHANNEL,
        .timer_sel  = LED_LEDC_TIMER,
        .duty       = 0,
        .hpoint     = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&channel));

    /* Check xTaskCreate — failure means out of heap, must not continue */
    BaseType_t ret = xTaskCreate(led_task, "led_task", 2048, NULL, 4, &g_led_task);
    if (ret != pdPASS) {
        ESP_LOGE(TAG, "Fatal: failed to create led_task (out of memory)");
        return;
    }

    ESP_LOGI(TAG, "LED init (GPIO%d, LEDC ch%d, %uHz, 10-bit)",
             PIN_LED, LED_LEDC_CHANNEL, LED_LEDC_FREQ_HZ);
}