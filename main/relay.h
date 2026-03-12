/**
 * @file relay.h
 * @brief Relay / motor control — pins, state, public API
 */

#ifndef RELAY_H
#define RELAY_H

#include "driver/gpio.h"

/* ─── PINS ───────────────────────────────────────────────────── */
#define PIN_RELAY_UP    GPIO_NUM_3
#define PIN_RELAY_DOWN  GPIO_NUM_4

/* ─── RELAY LEVELS ───────────────────────────────────────────── */
#define RELAY_ON    1
#define RELAY_OFF   0

/* ─── TIMING ─────────────────────────────────────────────────── */
#define RELAY_INTERLOCK_MS  50      /* dead-time between direction changes   */

/* ─── FULL TRAVEL CONFIG ─────────────────────────────────────── */
#define FULL_TRAVEL_MS_DEFAULT  10000
#define FULL_TRAVEL_MS_MIN      1000
#define FULL_TRAVEL_MS_MAX      30000
#define FULL_TRAVEL_MS_STEP     1000

/* ─── MOTOR STATE ────────────────────────────────────────────── */
typedef enum {
    MOTOR_IDLE = 0,
    MOTOR_UP,
    MOTOR_DOWN
} motor_state_t;

/* ─── INTERNAL API (used by button.c) ───────────────────────── */
void relay_init(void);
void motor_set(motor_state_t s);

/* ─── PUBLIC API ─────────────────────────────────────────────── */
void          relay_stop(void);
motor_state_t relay_get_state(void);
int           relay_get_full_travel_ms(void);
void relay_save_full_travel_ms(int ms);

#endif /* RELAY_H */