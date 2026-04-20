/**
 * @file led.h
 * @brief LED indicator — config mode visual feedback
 *
 * Plain external LED on GPIO2 driven via LEDC PWM.
 * Wire: GPIO2 → resistor (220Ω) → anode | LED | cathode → GND
 *
 * Modes:
 *   LED_OFF       — LED off (normal operation)
 *   LED_BREATHING — triangle-wave fade in/out (config mode active)
 *
 * Overlay:
 *   led_pulse(ms) — single blink on top of current mode (value changed),
 *                   breathing resumes automatically after the pulse.
 */

#ifndef LED_H
#define LED_H
#ifdef __cplusplus
extern "C" {
#endif


#include "driver/ledc.h"

/* ─── PIN ────────────────────────────────────────────────────── */
#define PIN_LED             GPIO_NUM_2

/* ─── LEDC ───────────────────────────────────────────────────── */
#define LED_LEDC_CHANNEL    LEDC_CHANNEL_0
#define LED_LEDC_TIMER      LEDC_TIMER_0
#define LED_LEDC_FREQ_HZ    5000
#define LED_LEDC_RESOLUTION LEDC_TIMER_10_BIT   /* duty range: 0–1023 */

/* ─── TIMING ─────────────────────────────────────────────────── */
#define LED_BREATH_PERIOD_MS    2000    /* full triangle up+down cycle (ms) */
#define LED_PULSE_MS            150     /* default pulse duration (ms)      */
#define LED_TASK_POLL_MS        20      /* led_task tick interval (ms)      */

/* ─── MODES ──────────────────────────────────────────────────── */
typedef enum {
    LED_OFF = 0,
    LED_BREATHING,
} led_mode_t;

/* ─── PUBLIC API ─────────────────────────────────────────────── */

/** Initialise LEDC peripheral and start the LED task. Call once at startup. */
void led_init(void);

/**
 * Set the base LED mode.
 * LED_OFF       → LED off, task parks itself (no CPU wakeups).
 * LED_BREATHING → triangle-wave PWM, 2s period.
 * Thread-safe. Wakes the task immediately via xTaskNotifyGive.
 */
void led_set_mode(led_mode_t mode);

/**
 * Trigger a single full-brightness blink of duration `ms`.
 * Overlays the current mode — breathing resumes automatically on expiry.
 * Thread-safe. Wakes the task immediately via xTaskNotifyGive.
 */
void led_pulse(int ms);


#ifdef __cplusplus
}
#endif
#endif /* LED_H */