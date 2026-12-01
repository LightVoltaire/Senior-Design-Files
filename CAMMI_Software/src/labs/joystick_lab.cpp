/*
 * Joystick / scroll LAB app - built INSTEAD of main.cpp by the `joystick_lab` PlatformIO env.
 *
 *   pio run -e joystick_lab -t upload
 *   then open Teleplot (VS Code extension) on the board's COM port @ 115200
 *
 * Streams Teleplot lines (">name:value") at 50 Hz so you can watch every stage of the
 * pipeline live: raw ADC -> calibrated mV -> filtered mV -> norm -> scroll rate -> notches.
 * Nothing else runs (no BLE, IMU, OLED), so results aren't disturbed by the rest of the app.
 */
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#include "joystick_adc.h"
#include "scroll_curve.h"

static const char *TAG = "joystick_lab";

#define LAB_POWER_GPIO      2       // joystick VCC gate (same as main.cpp PIN_JOY_VCC_GATE)
#define LAB_PERIOD_MS       10      // 100 Hz processing, like ble_hid_tx_task
#define LAB_PRINT_EVERY     2       // print every 2nd sample -> 50 Hz (keeps 115200 baud from saturating)

extern "C" void app_main(void)
{
    ESP_LOGI(TAG, "Joystick lab starting - leave the stick centred for calibration...");

    joystick_adc_config_t cfg = JOYSTICK_ADC_DEFAULT_CONFIG();
    cfg.power_gpio = LAB_POWER_GPIO;
    // --- Tweak driver settings here while analysing ---
    // cfg.oversample = 16;
    // cfg.smoothing  = 0.2f;

    joystick_adc_t js;
    ESP_ERROR_CHECK(joystick_adc_init(&js, &cfg, NULL));
    vTaskDelay(pdMS_TO_TICKS(200));
    joystick_adc_calibrate_center(&js, 32, 5);

    scroll_curve_config_t sc_cfg;
    scroll_curve_default_config(&sc_cfg);
    // --- Tweak the scroll curve here ---
    // sc_cfg.max_rate = 25.0f;
    // sc_cfg.gamma    = 1.8f;

    scroll_curve_t sc;
    scroll_curve_init(&sc, &sc_cfg);

    const float dt = LAB_PERIOD_MS / 1000.0f;
    const TickType_t period = pdMS_TO_TICKS(LAB_PERIOD_MS) > 0 ? pdMS_TO_TICKS(LAB_PERIOD_MS) : 1;
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t n = 0;
    int notch_total = 0;

    while (true) {
        joystick_adc_reading_t r;
        if (joystick_adc_read(&js, &r) == ESP_OK) {
            int notches = r.valid ? scroll_curve_step(&sc, r.norm, dt) : 0;
            if (!r.valid) {
                scroll_curve_reset(&sc);
            }
            notch_total += notches;

            if ((n++ % LAB_PRINT_EVERY) == 0) {
                // Teleplot format: one ">name:value" per line
                printf(">raw:%d\n>mv:%d\n>filtered_mv:%.1f\n>center_mv:%.1f\n"
                       ">norm:%.3f\n>rate_notch_s:%.2f\n>notch_total:%d\n>valid:%d\n",
                       r.raw, r.mv, r.filtered_mv, r.center_mv,
                       r.norm, sc.last_rate, notch_total, r.valid ? 1 : 0);
            }
        }
        vTaskDelayUntil(&last_wake, period);
    }
}
