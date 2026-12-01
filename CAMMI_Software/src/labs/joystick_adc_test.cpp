/*
 * On-device Unity tests for components/joystick_adc (board + joystick connected).
 * Built INSTEAD of main.cpp by the `joystick_test` env, using ESP-IDF's own Unity component
 * (PlatformIO's `pio test` runner currently fails to build with this ESP-IDF 6 platform):
 *
 *   pio run -e joystick_test -t upload -t monitor
 *
 * Leave the joystick centred while it runs; results end with "N Tests M Failures K Ignored".
 */
#include <unity.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "joystick_adc.h"

static joystick_adc_t s_js;
static bool s_init_ok = false;

void setUp(void) {}
void tearDown(void) {}

static void test_init(void)
{
    joystick_adc_config_t cfg = JOYSTICK_ADC_DEFAULT_CONFIG();
    cfg.power_gpio = 2;   // joystick VCC gate
    TEST_ASSERT_EQUAL(ESP_OK, joystick_adc_init(&s_js, &cfg, NULL));
    s_init_ok = true;
}

static void test_reading_in_range(void)
{
    if (!s_init_ok) TEST_IGNORE_MESSAGE("init failed");
    joystick_adc_reading_t r;
    TEST_ASSERT_EQUAL(ESP_OK, joystick_adc_read(&s_js, &r));
    TEST_ASSERT_INT_WITHIN(2048, 2048, r.raw);       // 0..4096
    TEST_ASSERT_TRUE(r.mv >= 0 && r.mv <= 3300);
}

static void test_center_calibrates(void)
{
    if (!s_init_ok) TEST_IGNORE_MESSAGE("init failed");
    esp_err_t err = joystick_adc_calibrate_center(&s_js, 32, 5);
    if (err == ESP_ERR_INVALID_STATE) TEST_IGNORE_MESSAGE("joystick looks unplugged");
    TEST_ASSERT_EQUAL(ESP_OK, err);
    TEST_ASSERT_TRUE(s_js.center_mv > 500.0f && s_js.center_mv < 2800.0f);
}

static void test_rest_is_near_zero(void)
{
    if (!s_init_ok) TEST_IGNORE_MESSAGE("init failed");
    joystick_adc_reading_t r = {};
    for (int i = 0; i < 50; i++) {                     // 0.5 s to let the filter settle
        joystick_adc_read(&s_js, &r);
        vTaskDelay(1);
    }
    if (!r.valid) TEST_IGNORE_MESSAGE("joystick looks unplugged");
    TEST_ASSERT_FLOAT_WITHIN(0.10f, 0.0f, r.norm);
}

static void test_noise_is_small(void)
{
    if (!s_init_ok) TEST_IGNORE_MESSAGE("init failed");
    float lo = 1e9f, hi = -1e9f;
    joystick_adc_reading_t r;
    for (int i = 0; i < 100; i++) {
        joystick_adc_read(&s_js, &r);
        if (r.filtered_mv < lo) lo = r.filtered_mv;
        if (r.filtered_mv > hi) hi = r.filtered_mv;
        vTaskDelay(1);
    }
    printf("filtered noise p-p at rest: %.1f mV\n", hi - lo);
    TEST_ASSERT_TRUE_MESSAGE((hi - lo) < 40.0f, "filtered noise > 40 mV p-p at rest");
}

extern "C" void app_main(void)
{
    vTaskDelay(pdMS_TO_TICKS(2000));   // give the serial monitor time to attach after reset
    UNITY_BEGIN();
    RUN_TEST(test_init);
    RUN_TEST(test_reading_in_range);
    RUN_TEST(test_center_calibrates);
    RUN_TEST(test_rest_is_near_zero);
    RUN_TEST(test_noise_is_small);
    joystick_adc_deinit(&s_js);
    UNITY_END();
}
