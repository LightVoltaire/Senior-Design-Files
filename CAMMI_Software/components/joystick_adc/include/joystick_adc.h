/*
 * joystick_adc - calibrated, filtered analog joystick axis for ESP32-S3 (ESP-IDF 6)
 *
 * What it adds over a bare adc_oneshot_read():
 *   - Oversampling: N reads averaged per sample (kills single-read noise)
 *   - eFuse curve-fitting calibration -> real millivolts (consistent board to board)
 *   - IIR smoothing on the millivolt value
 *   - Center calibration + slow auto-recentering while the stick rests near center
 *   - Range learning: min/max grow as the stick is pushed, so the full travel maps to [-1, 1]
 *   - Unplugged/unpowered detection (reading below invalid_below_mv)
 *
 * The ADC unit can be shared: pass an existing adc_oneshot_unit_handle_t to init
 * (e.g. main.cpp's s_adc_handle, or a future battery-voltage driver on ADC1).
 */
#pragma once

#include <stdbool.h>
#include "esp_err.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    adc_unit_t    unit;                 // ADC_UNIT_1 (ADC2 is unreliable while BLE is active on the S3)
    adc_channel_t channel;              // ADC_CHANNEL_0 = GPIO 1
    adc_atten_t   atten;                // ADC_ATTEN_DB_12 -> ~0..3100 mV range
    int           power_gpio;           // joystick VCC gate pin driven HIGH at init, or -1 for none
    int           oversample;           // raw reads averaged per sample (1..64)
    float         smoothing;            // IIR alpha, 0 < a <= 1 (1 = no smoothing, lower = smoother/slower)
    int           invalid_below_mv;     // readings below this are treated as "unplugged"
    int           default_half_span_mv; // assumed travel each side of center until range is learned
    float         recenter_rate;        // 0 disables; fraction of the error corrected per sample
    float         recenter_band;        // only recenter while |norm| is below this
} joystick_adc_config_t;

#define JOYSTICK_ADC_DEFAULT_CONFIG() {         \
    .unit = ADC_UNIT_1,                         \
    .channel = ADC_CHANNEL_0,                   \
    .atten = ADC_ATTEN_DB_12,                   \
    .power_gpio = -1,                           \
    .oversample = 8,                            \
    .smoothing = 0.35f,                         \
    .invalid_below_mv = 150,                    \
    .default_half_span_mv = 1300,               \
    .recenter_rate = 0.002f,                    \
    .recenter_band = 0.05f,                     \
}

typedef struct {
    int   raw;          // averaged raw ADC code (0..4095)
    int   mv;           // calibrated millivolts of this sample
    float filtered_mv;  // IIR-smoothed millivolts
    float center_mv;    // current center estimate
    float min_mv;       // learned lower end of travel
    float max_mv;       // learned upper end of travel
    float norm;         // position in [-1, 1] (0 at center, + = pushed toward max)
    bool  valid;        // false if unplugged / unpowered
} joystick_adc_reading_t;

typedef struct {
    joystick_adc_config_t      cfg;
    adc_oneshot_unit_handle_t  unit;
    bool                       owns_unit;
    adc_cali_handle_t          cali;    // NULL if calibration isn't available
    bool                       filt_init;
    float                      filtered_mv;
    float                      center_mv;
    float                      min_mv;
    float                      max_mv;
} joystick_adc_t;

/** Initialise. shared_unit = NULL creates (and owns) a new ADC unit. */
esp_err_t joystick_adc_init(joystick_adc_t *js, const joystick_adc_config_t *cfg,
                            adc_oneshot_unit_handle_t shared_unit);

/**
 * Average `samples` readings (delay_ms apart) as the resting center and reset the learned range.
 * Keep the stick untouched while this runs. Returns ESP_ERR_INVALID_STATE if the reading looks unplugged.
 */
esp_err_t joystick_adc_calibrate_center(joystick_adc_t *js, int samples, int delay_ms);

/** Take one (oversampled) sample and update filter, range and center tracking. */
esp_err_t joystick_adc_read(joystick_adc_t *js, joystick_adc_reading_t *out);

/** Release calibration and (if owned) the ADC unit. */
void joystick_adc_deinit(joystick_adc_t *js);

#ifdef __cplusplus
}
#endif
