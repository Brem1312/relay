/**
 * @file button.h
 * @brief Button input, debounce, ISR, handler task — public API
 */

#ifndef BUTTON_H
#define BUTTON_H
#ifdef __cplusplus
extern "C" {
#endif
#include "driver/gpio.h"

/* ─── PINS ───────────────────────────────────────────────────── */
#define PIN_BTN_UP          GPIO_NUM_23   /* physical button UP               */
#define PIN_BTN_DOWN        GPIO_NUM_3   /* physical button DOWN              */
#define PIN_BTN_UP_REMOTE   GPIO_NUM_20    /* remote command UP (active LOW)    */
#define PIN_BTN_DOWN_REMOTE GPIO_NUM_19    /* remote command DOWN (active LOW)  */

/* Remote buttons behave identically to physical buttons (short/long press).
 * Holding both remote buttons does NOT enter config mode —
 * config entry requires the two physical buttons only. */

/* ─── TIMING ─────────────────────────────────────────────────── */
#define DEBOUNCE_MS      50     /* inter-press debounce (ms)             */
#define BOUNCE_WINDOW_MS 30     /* post-release artifact filter (ms)     */
#define CONFIG_HOLD_MS   5000   /* hold both buttons to enter/exit config*/
#define STOP_LOCKOUT_MS  300    /* lockout after stop press (ms)         */
#define LONG_PRESS_MS    600    /* threshold: hold-to-run vs toggle (ms) */
#define FACTORY_RESET_HOLD_MS   10000   /* hold both buttons to factory reset */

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
void button_driver_init(void);

/* FIX: renamed from relay_get_btn_overflow_count — belongs to button module */
int  button_get_overflow_count(void);


#ifdef __cplusplus
}
#endif
#endif /* BUTTON_H */