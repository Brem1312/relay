/**
 * @file button.h
 * @brief Button input, debounce, ISR, handler task — public API
 */

#ifndef BUTTON_H
#define BUTTON_H

#include "driver/gpio.h"

/* ─── PINS ───────────────────────────────────────────────────── */
#define PIN_BTN_UP      GPIO_NUM_12
#define PIN_BTN_DOWN    GPIO_NUM_13

/* ─── TIMING ─────────────────────────────────────────────────── */
#define DEBOUNCE_MS     50      /* inter-press debounce (ms)             */
#define BOUNCE_WINDOW_MS 30     /* post-release artifact filter (ms)     */
#define CONFIG_HOLD_MS  6000    /* hold both buttons to enter/exit config*/
#define STOP_LOCKOUT_MS 300     /* lockout after stop press (ms)         */
#define LONG_PRESS_MS   600     /* threshold: hold-to-run vs toggle (ms) */

/* ─── TASK / QUEUE ───────────────────────────────────────────── */
#define BTN_TASK_POLL_MS    20
#define CONFIG_POLL_MS      100

#ifndef BTN_QUEUE_SIZE
#define BTN_QUEUE_SIZE      10
#endif

#if (BOUNCE_WINDOW_MS >= DEBOUNCE_MS)
#error "BOUNCE_WINDOW_MS must be less than DEBOUNCE_MS"
#endif

/* ─── PUBLIC API ─────────────────────────────────────────────── */
void button_driver_init(void);      /* create queue, init GPIOs, start task */
int  relay_get_btn_overflow_count(void);

#endif /* BUTTON_H */