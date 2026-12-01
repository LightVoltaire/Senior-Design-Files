/*
 * scroll_curve - joystick position -> scroll wheel output (pure C, no ESP-IDF deps)
 *
 * Kept hardware-free on purpose so it can be unit tested on a PC (`pio test -e native`).
 *
 * Pipeline:
 *   filtered ADC mV --scroll_normalize()--> norm in [-1, 1]
 *   norm --scroll_curve_rate()-->           notches per second (deadzone + hysteresis + power curve)
 *   rate * dt --scroll_curve_step()-->      whole notches to put in the HID report (fraction carried over)
 */
#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float deadzone;     // |norm| below this -> no scroll (0..1)
    float hysteresis;   // extra |norm| needed to START scrolling (stops chatter at the deadzone edge)
    float min_rate;     // notches/s just outside the deadzone
    float max_rate;     // notches/s at full deflection
    float gamma;        // curve shape: 1 = linear, >1 = finer control near center
} scroll_curve_config_t;

typedef struct {
    scroll_curve_config_t cfg;
    float accum;        // fractional notches carried between steps
    float last_rate;    // last computed rate (notches/s), handy for logging/plotting
    bool  engaged;      // currently outside the deadzone (hysteresis state)
} scroll_curve_t;

/** Fill cfg with the tuned defaults (deadzone 0.12, hysteresis 0.03, 0.5..40 notch/s, gamma 2.2). */
void scroll_curve_default_config(scroll_curve_config_t *cfg);

/** Initialise; pass cfg = NULL for defaults. */
void scroll_curve_init(scroll_curve_t *sc, const scroll_curve_config_t *cfg);

/** Clear carried fraction and hysteresis state (e.g. on disconnect or mode change). */
void scroll_curve_reset(scroll_curve_t *sc);

/** Signed scroll rate in notches/s for a normalized position. Updates hysteresis state. */
float scroll_curve_rate(scroll_curve_t *sc, float norm);

/**
 * Advance by dt seconds and return the whole notches to send now (clamped to [-127, 127]).
 * The leftover fraction is kept, so slow rates still produce occasional notches.
 */
int scroll_curve_step(scroll_curve_t *sc, float norm, float dt_s);

/**
 * Map a reading to [-1, 1] around a center, using separate spans for each side
 * (joysticks are rarely centred in their electrical range).
 * value >= center -> [0, 1] using (hi - center); value < center -> [-1, 0] using (center - lo).
 */
float scroll_normalize(float value, float center, float lo, float hi);

#ifdef __cplusplus
}
#endif
