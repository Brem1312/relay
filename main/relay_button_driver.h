/**
 * @file relay_button_driver.h
 * @brief Volet Roulant relay driver — public API
 *
 * Behaviour:
 *   Short press UP or DOWN  → motor starts in that direction, stays running
 *   Press any button        → motor stops
 *   Long press UP or DOWN   → motor runs while held, stops on release
 *   Hold both 6s            → config mode (set full travel duration)
 */

#ifndef RELAY_BUTTON_DRIVER_H
#define RELAY_BUTTON_DRIVER_H

#include "driver/gpio.h"

/* ─── PINS ───────────────────────────────────────────────────── */
#define PIN_RELAY_UP        GPIO_NUM_3
#define PIN_RELAY_DOWN      GPIO_NUM_4
#define PIN_BTN_UP          GPIO_NUM_12
#define PIN_BTN_DOWN        GPIO_NUM_13

/* ─── TIMING ─────────────────────────────────────────────────── */
#define DEBOUNCE_MS         50      /* inter-press debounce (ms)             */
#define BOUNCE_WINDOW_MS    30      /* post-release artifact filter (ms)     */
#define RELAY_INTERLOCK_MS  50      /* dead-time between direction changes   */
#define CONFIG_HOLD_MS      6000    /* hold both buttons to enter/exit config*/
#define STOP_LOCKOUT_MS     300     /* lockout after stop press (ms)         */
#define LONG_PRESS_MS       600     /* threshold: hold-to-run vs toggle (ms) */

/* Full travel time — stored by config mode, no runtime effect on motor */
#define FULL_TRAVEL_MS_DEFAULT  10000
#define FULL_TRAVEL_MS_MIN      1000
#define FULL_TRAVEL_MS_MAX      30000
#define FULL_TRAVEL_MS_STEP     1000

/* ─── TASK POLL ──────────────────────────────────────────────── */
#define BTN_TASK_POLL_MS    20
#define CONFIG_POLL_MS      100

/* ─── QUEUE ──────────────────────────────────────────────────── */
#ifndef BTN_QUEUE_SIZE
#define BTN_QUEUE_SIZE      10
#endif

#if (BOUNCE_WINDOW_MS >= DEBOUNCE_MS)
#error "BOUNCE_WINDOW_MS must be less than DEBOUNCE_MS"
#endif

/* ─── RELAY LEVELS ───────────────────────────────────────────── */
#define RELAY_ON    1
#define RELAY_OFF   0

/* ─── MOTOR STATE ────────────────────────────────────────────── */
typedef enum {
    MOTOR_IDLE = 0,
    MOTOR_UP,
    MOTOR_DOWN
} motor_state_t;

/* ─── PUBLIC API ─────────────────────────────────────────────── */
void          relay_button_driver_start(void);
void          relay_stop(void);
motor_state_t relay_get_state(void);
int           relay_get_full_travel_ms(void);
int           relay_get_btn_overflow_count(void);

#endif /* RELAY_BUTTON_DRIVER_H */