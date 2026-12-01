#include "scroll_curve.h"

#include <math.h>
#include <stddef.h>

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

void scroll_curve_default_config(scroll_curve_config_t *cfg)
{
    cfg->deadzone   = 0.12f;
    cfg->hysteresis = 0.03f;
    cfg->min_rate   = 0.5f;
    cfg->max_rate   = 40.0f;
    cfg->gamma      = 2.2f;
}

void scroll_curve_init(scroll_curve_t *sc, const scroll_curve_config_t *cfg)
{
    if (cfg != NULL) {
        sc->cfg = *cfg;
    } else {
        scroll_curve_default_config(&sc->cfg);
    }
    scroll_curve_reset(sc);
}

void scroll_curve_reset(scroll_curve_t *sc)
{
    sc->accum = 0.0f;
    sc->last_rate = 0.0f;
    sc->engaged = false;
}

float scroll_curve_rate(scroll_curve_t *sc, float norm)
{
    const scroll_curve_config_t *c = &sc->cfg;
    norm = clampf(norm, -1.0f, 1.0f);
    float mag = fabsf(norm);

    // Hysteresis: need deadzone + hysteresis to start, drop below deadzone to stop
    float threshold = sc->engaged ? c->deadzone : (c->deadzone + c->hysteresis);
    if (mag < threshold) {
        sc->engaged = false;
        sc->last_rate = 0.0f;
        return 0.0f;
    }
    sc->engaged = true;

    float span = 1.0f - c->deadzone;
    float t = (span > 0.0f) ? clampf((mag - c->deadzone) / span, 0.0f, 1.0f) : 1.0f;
    float rate = c->min_rate + (c->max_rate - c->min_rate) * powf(t, c->gamma);

    sc->last_rate = (norm < 0.0f) ? -rate : rate;
    return sc->last_rate;
}

int scroll_curve_step(scroll_curve_t *sc, float norm, float dt_s)
{
    float rate = scroll_curve_rate(sc, norm);
    if (rate == 0.0f) {
        sc->accum = 0.0f;   // back in the deadzone: drop any partial notch
        return 0;
    }

    // Direction reversal: discard leftover from the other direction
    if ((rate > 0.0f && sc->accum < 0.0f) || (rate < 0.0f && sc->accum > 0.0f)) {
        sc->accum = 0.0f;
    }

    sc->accum += rate * dt_s;
    int whole = (int)sc->accum;   // truncates toward zero, keeps the sign
    sc->accum -= (float)whole;

    if (whole > 127)  whole = 127;
    if (whole < -127) whole = -127;
    return whole;
}

float scroll_normalize(float value, float center, float lo, float hi)
{
    if (value >= center) {
        float span = hi - center;
        return (span > 0.0f) ? clampf((value - center) / span, 0.0f, 1.0f) : 0.0f;
    }
    float span = center - lo;
    return (span > 0.0f) ? -clampf((center - value) / span, 0.0f, 1.0f) : 0.0f;
}
