#include "joystick_adc.h"

#include <math.h>
#include <string.h>

#include "esp_log.h"
#include "esp_adc/adc_cali_scheme.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "scroll_curve.h"

static const char *TAG = "joystick_adc";

// Used only if eFuse calibration is unavailable: approximate DB_12 full scale
#define FALLBACK_FULL_SCALE_MV  3100
#define ADC_MAX_MV              3300.0f

static int raw_to_mv(const joystick_adc_t *js, int raw)
{
    int mv = 0;
    if (js->cali != NULL && adc_cali_raw_to_voltage(js->cali, raw, &mv) == ESP_OK) {
        return mv;
    }
    return raw * FALLBACK_FULL_SCALE_MV / 4095;
}

static esp_err_t read_raw_averaged(const joystick_adc_t *js, int *raw_out)
{
    int sum = 0, n = 0;
    for (int i = 0; i < js->cfg.oversample; i++) {
        int v = 0;
        if (adc_oneshot_read(js->unit, js->cfg.channel, &v) == ESP_OK) {
            sum += v;
            n++;
        }
    }
    if (n == 0) {
        return ESP_FAIL;
    }
    *raw_out = (sum + n / 2) / n;
    return ESP_OK;
}

static void reset_range(joystick_adc_t *js, float center_mv)
{
    js->center_mv = center_mv;
    js->min_mv = center_mv - (float)js->cfg.default_half_span_mv;
    js->max_mv = center_mv + (float)js->cfg.default_half_span_mv;
    if (js->min_mv < 0.0f)     js->min_mv = 0.0f;
    if (js->max_mv > ADC_MAX_MV) js->max_mv = ADC_MAX_MV;
    js->filt_init = false;
}

esp_err_t joystick_adc_init(joystick_adc_t *js, const joystick_adc_config_t *cfg,
                            adc_oneshot_unit_handle_t shared_unit)
{
    if (js == NULL || cfg == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    memset(js, 0, sizeof(*js));
    js->cfg = *cfg;
    if (js->cfg.oversample < 1)  js->cfg.oversample = 1;
    if (js->cfg.oversample > 64) js->cfg.oversample = 64;
    if (!(js->cfg.smoothing > 0.0f) || js->cfg.smoothing > 1.0f) js->cfg.smoothing = 1.0f;

    // Optional joystick power gate
    if (js->cfg.power_gpio >= 0) {
        gpio_config_t io = {};
        io.pin_bit_mask = 1ULL << js->cfg.power_gpio;
        io.mode = GPIO_MODE_OUTPUT;
        esp_err_t gerr = gpio_config(&io);
        if (gerr != ESP_OK) {
            return gerr;
        }
        gpio_set_level((gpio_num_t)js->cfg.power_gpio, 1);
        vTaskDelay(pdMS_TO_TICKS(10)); // let the pot rail settle
    }

    // ADC unit (shared or owned)
    esp_err_t err;
    if (shared_unit != NULL) {
        js->unit = shared_unit;
        js->owns_unit = false;
    } else {
        adc_oneshot_unit_init_cfg_t unit_cfg = {};
        unit_cfg.unit_id = js->cfg.unit;
        err = adc_oneshot_new_unit(&unit_cfg, &js->unit);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "adc_oneshot_new_unit failed: %s", esp_err_to_name(err));
            return err;
        }
        js->owns_unit = true;
    }

    adc_oneshot_chan_cfg_t chan_cfg = {};
    chan_cfg.atten = js->cfg.atten;
    chan_cfg.bitwidth = ADC_BITWIDTH_DEFAULT;
    err = adc_oneshot_config_channel(js->unit, js->cfg.channel, &chan_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "adc_oneshot_config_channel failed: %s", esp_err_to_name(err));
        joystick_adc_deinit(js);
        return err;
    }

    // eFuse calibration -> millivolts
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_curve_fitting_config_t cali_cfg = {};
    cali_cfg.unit_id = js->cfg.unit;
    cali_cfg.chan = js->cfg.channel;
    cali_cfg.atten = js->cfg.atten;
    cali_cfg.bitwidth = ADC_BITWIDTH_DEFAULT;
    if (adc_cali_create_scheme_curve_fitting(&cali_cfg, &js->cali) != ESP_OK) {
        ESP_LOGW(TAG, "ADC calibration unavailable, using approximate mV conversion");
        js->cali = NULL;
    }
#endif

    // Provisional center from a single sample; call joystick_adc_calibrate_center() for a proper one
    int raw = 0;
    float center = 1550.0f;
    if (read_raw_averaged(js, &raw) == ESP_OK) {
        center = (float)raw_to_mv(js, raw);
    }
    reset_range(js, center);

    ESP_LOGI(TAG, "init: unit=%d ch=%d cali=%s oversample=%d center=%.0f mV",
             (int)js->cfg.unit + 1, (int)js->cfg.channel, js->cali ? "eFuse" : "none",
             js->cfg.oversample, center);
    return ESP_OK;
}

esp_err_t joystick_adc_calibrate_center(joystick_adc_t *js, int samples, int delay_ms)
{
    if (js == NULL || samples < 1) {
        return ESP_ERR_INVALID_ARG;
    }
    long sum = 0;
    int n = 0;
    for (int i = 0; i < samples; i++) {
        int raw = 0;
        if (read_raw_averaged(js, &raw) == ESP_OK) {
            sum += raw_to_mv(js, raw);
            n++;
        }
        if (delay_ms > 0) {
            vTaskDelay(pdMS_TO_TICKS(delay_ms) > 0 ? pdMS_TO_TICKS(delay_ms) : 1);
        }
    }
    if (n == 0) {
        return ESP_FAIL;
    }
    float avg = (float)sum / (float)n;
    if (avg < (float)js->cfg.invalid_below_mv) {
        ESP_LOGW(TAG, "center reading %.0f mV looks unplugged; keeping %.0f mV", avg, js->center_mv);
        return ESP_ERR_INVALID_STATE;
    }
    reset_range(js, avg);
    ESP_LOGI(TAG, "center calibrated: %.0f mV (range %.0f..%.0f mV)", avg, js->min_mv, js->max_mv);
    return ESP_OK;
}

esp_err_t joystick_adc_read(joystick_adc_t *js, joystick_adc_reading_t *out)
{
    if (js == NULL || out == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    int raw = 0;
    esp_err_t err = read_raw_averaged(js, &raw);
    if (err != ESP_OK) {
        return err;
    }
    int mv = raw_to_mv(js, raw);
    bool valid = mv >= js->cfg.invalid_below_mv;

    // IIR smoothing
    if (!js->filt_init) {
        js->filtered_mv = (float)mv;
        js->filt_init = true;
    } else {
        js->filtered_mv += js->cfg.smoothing * ((float)mv - js->filtered_mv);
    }

    float norm = 0.0f;
    if (valid) {
        // Range learning: expand to the furthest filtered positions seen
        if (js->filtered_mv > js->max_mv) js->max_mv = js->filtered_mv;
        if (js->filtered_mv < js->min_mv) js->min_mv = js->filtered_mv;

        norm = scroll_normalize(js->filtered_mv, js->center_mv, js->min_mv, js->max_mv);

        // Slow auto-recenter while resting near center (compensates drift/temperature)
        if (js->cfg.recenter_rate > 0.0f && fabsf(norm) < js->cfg.recenter_band) {
            js->center_mv += js->cfg.recenter_rate * (js->filtered_mv - js->center_mv);
        }
    }

    out->raw = raw;
    out->mv = mv;
    out->filtered_mv = js->filtered_mv;
    out->center_mv = js->center_mv;
    out->min_mv = js->min_mv;
    out->max_mv = js->max_mv;
    out->norm = norm;
    out->valid = valid;
    return ESP_OK;
}

void joystick_adc_deinit(joystick_adc_t *js)
{
    if (js == NULL) {
        return;
    }
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    if (js->cali != NULL) {
        adc_cali_delete_scheme_curve_fitting(js->cali);
        js->cali = NULL;
    }
#endif
    if (js->owns_unit && js->unit != NULL) {
        adc_oneshot_del_unit(js->unit);
    }
    js->unit = NULL;
    js->owns_unit = false;
}
