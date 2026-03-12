/**
 * @file led.c
 * @brief LED indicator driver — LEDC PWM, FreeRTOS task — ESP32-C6
 *
 * A single task owns the LEDC duty cycle and updates it every
 * LED_TASK_POLL_MS based on the current mode.
 *
 * Breathing uses a triangle wave (0 → max → 0) — integer arithmetic only.
 *
 * Pulsing is an overlay: led_pulse(ms) sets pulse_ticks without
 * changing the base mode. When the pulse expires the task resumes
 * breathing uninterrupted.
 *
 * The task parks itself with ulTaskNotifyTake() when LED_OFF and no
 * pulse is pending, so it does not burn periodic wakeups while idle.
 */

#include "led.h"

#include <stdatomic.h>
#include "esp_log.h"
#include "driver/ledc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "LED";

#define DUTY_MAX            ((1 << 10) - 1)     /* 1023 for 10-bit resolution */
#define BREATH_HALF_TICKS   (LED_BREATH_PERIOD_MS / 2 / LED_TASK_POLL_MS)

static atomic_int   g_led_mode    = LED_OFF;
static atomic_int   g_pulse_ticks = 0;
static TaskHandle_t g_led_task    = NULL;

/* ══════════════════════════════════════════════════════════════
 *  INTERNAL HELPERS
 * ══════════════════════════════════════════════════════════════ */

static void set_duty(uint32_t duty)
{
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LED_LEDC_CHANNEL, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LED_LEDC_CHANNEL);
}

/* ══════════════════════════════════════════════════════════════
 *  LED TASK
 * ══════════════════════════════════════════════════════════════ */

static void led_task(void *pvParameters)
{
    int breath_tick = 0;

    while (1) {

        /* Park when nothing to do */
        if (atomic_load(&g_led_mode) == LED_OFF &&
            atomic_load(&g_pulse_ticks) == 0) {
            set_duty(0);
            breath_tick = 0;
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        }

        vTaskDelay(pdMS_TO_TICKS(LED_TASK_POLL_MS));

        /* ── Pulse overlay (highest priority) ───────────────── */
        int pticks = atomic_load(&g_pulse_ticks);
        if (pticks > 0) {
            set_duty(DUTY_MAX);
            atomic_store(&g_pulse_ticks, pticks - 1);
            continue;
        }

        /* ── Base mode ───────────────────────────────────────── */
        led_mode_t mode = (led_mode_t)atomic_load(&g_led_mode);

        switch (mode) {

            case LED_OFF:
                set_duty(0);
                breath_tick = 0;
                break;

            case LED_BREATHING: {
                uint32_t duty;
                if (breath_tick < BREATH_HALF_TICKS) {
                    duty = (uint32_t)((breath_tick * DUTY_MAX) / BREATH_HALF_TICKS);
                } else {
                    int down = breath_tick - BREATH_HALF_TICKS;
                    duty = (uint32_t)(DUTY_MAX - (down * DUTY_MAX) / BREATH_HALF_TICKS);
                }
                set_duty(duty);
                breath_tick = (breath_tick + 1) % (2 * BREATH_HALF_TICKS);
                break;
            }
        }
    }
}

/* ══════════════════════════════════════════════════════════════
 *  PUBLIC API
 * ══════════════════════════════════════════════════════════════ */

void led_set_mode(led_mode_t mode)
{
    atomic_store(&g_led_mode, (int)mode);
    if (g_led_task)
        xTaskNotifyGive(g_led_task);
}

void led_pulse(int ms)
{
    int ticks = ms / LED_TASK_POLL_MS;
    if (ticks < 1) ticks = 1;
    atomic_store(&g_pulse_ticks, ticks);
    if (g_led_task)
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

    xTaskCreate(led_task, "led_task", 2048, NULL, 4, &g_led_task);

    ESP_LOGI(TAG, "LED init (GPIO%d, LEDC ch%d)", PIN_LED, LED_LEDC_CHANNEL);
}