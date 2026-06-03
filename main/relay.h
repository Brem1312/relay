/**
 * @file relay.h
 * @brief Relay / motor control — pins, state, position, public API
 *
 * motor_set() is static in relay.c — not accessible outside.
 * button.c must use relay_cut_opposite() before starting its
 * non-blocking interlock timer, then call relay_apply_move()
 * when the dead-time has elapsed.
 *
 * Position estimation:
 *   Dead-reckoning using full_travel_ms and motor run time.
 *   Position is unknown at first boot until the motor runs at
 *   least once. Last known position is persisted to NVS on stop.
 *   relay_get_position_pct() returns -1 when position is unknown.
 *
 * NOTE: relay_* functions are NOT safe to call from ISR context.
 */

#ifndef RELAY_H
#define RELAY_H
#ifdef __cplusplus
extern "C" {
#endif

#include "driver/gpio.h"
#include <stdbool.h>

/* ─── PINS ───────────────────────────────────────────────────── */
#define PIN_RELAY_UP    GPIO_NUM_18
#define PIN_RELAY_DOWN  GPIO_NUM_0

/* ─── RELAY LEVELS ───────────────────────────────────────────── */
#define RELAY_ON    1
#define RELAY_OFF   0

/* ─── TIMING ─────────────────────────────────────────────────── */
#define RELAY_INTERLOCK_MS  50

/* ─── FULL TRAVEL CONFIG ─────────────────────────────────────── */
#define FULL_TRAVEL_MS_DEFAULT  10000
#define FULL_TRAVEL_MS_MIN      5000
#define FULL_TRAVEL_MS_MAX      50000
#define FULL_TRAVEL_MS_STEP     5000

/* ─── MOTOR STATE ────────────────────────────────────────────── */
typedef enum {
    MOTOR_IDLE = 0,
    MOTOR_UP,
    MOTOR_DOWN
} motor_state_t;


typedef void *app_driver_handle_t;

/* ─── PUBLIC API ─────────────────────────────────────────────── */
app_driver_handle_t          relay_init(void);
void          relay_stop(void);
motor_state_t relay_get_state(void);
int           relay_get_full_travel_ms(void);
bool relay_can_move_direction(bool going_up);
void          relay_save_full_travel_ms(int ms);

/**
 * Returns estimated volet position as a percentage [0–100].
 * 0   = fully closed (DOWN end stop).
 * 100 = fully open   (UP end stop).
 * Returns -1 if position is not yet known (first boot, no run yet).
 */
int  relay_get_position_pct(void);

/** Returns true once the position estimate has been established. */
bool relay_is_position_known(void);

/**
 * De-energise the relay opposite to the intended direction.
 * Called by button.c before starting the non-blocking interlock timer.
 * Does NOT start the motor — relay_apply_move() does that.
 *
 * @param going_up  true = intending MOTOR_UP, false = MOTOR_DOWN
 */
void relay_cut_opposite(bool going_up);

/**
 * Energise the target relay after the interlock dead-time has elapsed.
 * Called by button.c once ilock_deadline has passed.
 *
 * @param going_up  true = MOTOR_UP, false = MOTOR_DOWN
 */
void relay_apply_move(bool going_up);


/* ─── MOTOR STATE CALLBACK ───────────────────────────────────── */
typedef void (*relay_motor_cb_t)(motor_state_t new_state);

/**
 * Register a callback invoked on every motor state transition.
 * Called from task context (never ISR). Safe to call from C++.
 * Pass NULL to unregister.
 */
void relay_set_motor_cb(relay_motor_cb_t cb);


#ifdef __cplusplus
}
#endif
#endif /* RELAY_H */