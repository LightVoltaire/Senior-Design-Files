/*
 * PC-side tests for components/scroll_curve (no board needed).
 *   pio test -e native
 * Requires a desktop C compiler (gcc/MinGW) on PATH.
 */
#include <unity.h>
#include "scroll_curve.h"

void setUp(void) {}
void tearDown(void) {}

/* ---------- scroll_normalize ---------- */

static void test_normalize_center_is_zero(void)
{
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, scroll_normalize(1500, 1500, 200, 2900));
}

static void test_normalize_uses_each_side_span(void)
{
    // Asymmetric stick: 1300 mV up, 1000 mV down
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.5f,  scroll_normalize(2150, 1500, 500, 2800));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -0.5f, scroll_normalize(1000, 1500, 500, 2800));
}

static void test_normalize_clamps(void)
{
    TEST_ASSERT_EQUAL_FLOAT(1.0f,  scroll_normalize(3300, 1500, 200, 2900));
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, scroll_normalize(0,    1500, 200, 2900));
}

/* ---------- scroll_curve_rate ---------- */

static void test_rate_zero_inside_deadzone(void)
{
    scroll_curve_t sc;
    scroll_curve_init(&sc, NULL);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, scroll_curve_rate(&sc, 0.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, scroll_curve_rate(&sc, 0.10f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, scroll_curve_rate(&sc, -0.10f));
}

static void test_rate_hysteresis(void)
{
    scroll_curve_t sc;
    scroll_curve_init(&sc, NULL);               // deadzone 0.12, hysteresis 0.03
    TEST_ASSERT_EQUAL_FLOAT(0.0f, scroll_curve_rate(&sc, 0.13f));   // not engaged: needs 0.15
    TEST_ASSERT_TRUE(scroll_curve_rate(&sc, 0.16f) > 0.0f);         // engages
    TEST_ASSERT_TRUE(scroll_curve_rate(&sc, 0.13f) > 0.0f);         // stays engaged above 0.12
    TEST_ASSERT_EQUAL_FLOAT(0.0f, scroll_curve_rate(&sc, 0.11f));   // drops out
    TEST_ASSERT_EQUAL_FLOAT(0.0f, scroll_curve_rate(&sc, 0.13f));   // needs 0.15 again
}

static void test_rate_full_deflection_is_max_and_signed(void)
{
    scroll_curve_t sc;
    scroll_curve_init(&sc, NULL);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 40.0f,  scroll_curve_rate(&sc, 1.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -40.0f, scroll_curve_rate(&sc, -1.0f));
}

static void test_rate_is_monotonic(void)
{
    scroll_curve_t sc;
    scroll_curve_init(&sc, NULL);
    float prev = 0.0f;
    for (float n = 0.16f; n <= 1.0f; n += 0.02f) {
        float r = scroll_curve_rate(&sc, n);
        TEST_ASSERT_TRUE(r >= prev);
        prev = r;
    }
}

/* ---------- scroll_curve_step (fraction carry) ---------- */

static void test_step_slow_rate_still_scrolls(void)
{
    // Constant 0.5 notch/s -> one notch roughly every 2 s at 100 Hz
    scroll_curve_config_t cfg = { 0.0f, 0.0f, 0.5f, 0.5f, 1.0f };
    scroll_curve_t sc;
    scroll_curve_init(&sc, &cfg);

    int total = 0;
    for (int i = 0; i < 150; i++) total += scroll_curve_step(&sc, 1.0f, 0.01f);   // 1.5 s
    TEST_ASSERT_EQUAL_INT(0, total);
    for (int i = 0; i < 60; i++)  total += scroll_curve_step(&sc, 1.0f, 0.01f);   // 2.1 s
    TEST_ASSERT_EQUAL_INT(1, total);
}

static void test_step_fast_rate_total(void)
{
    scroll_curve_t sc;
    scroll_curve_init(&sc, NULL);   // 40 notch/s at full deflection
    int total = 0;
    for (int i = 0; i < 100; i++) total += scroll_curve_step(&sc, 1.0f, 0.01f);   // 1 s
    TEST_ASSERT_INT_WITHIN(1, 40, total);
}

static void test_step_deadzone_clears_fraction(void)
{
    scroll_curve_config_t cfg = { 0.1f, 0.0f, 0.5f, 0.5f, 1.0f };
    scroll_curve_t sc;
    scroll_curve_init(&sc, &cfg);
    for (int i = 0; i < 150; i++) scroll_curve_step(&sc, 1.0f, 0.01f);           // 0.75 notch pending
    TEST_ASSERT_EQUAL_INT(0, scroll_curve_step(&sc, 0.0f, 0.01f));                 // release stick
    TEST_ASSERT_EQUAL_FLOAT(0.0f, sc.accum);
}

static void test_step_reversal_drops_opposite_fraction(void)
{
    scroll_curve_config_t cfg = { 0.0f, 0.0f, 0.5f, 0.5f, 1.0f };
    scroll_curve_t sc;
    scroll_curve_init(&sc, &cfg);
    for (int i = 0; i < 150; i++) scroll_curve_step(&sc, 1.0f, 0.01f);           // +0.75 pending
    int n = scroll_curve_step(&sc, -1.0f, 0.01f);                                  // reverse
    TEST_ASSERT_EQUAL_INT(0, n);
    TEST_ASSERT_TRUE(sc.accum < 0.0f);
}

int main(int argc, char **argv)
{
    (void)argc; (void)argv;
    UNITY_BEGIN();
    RUN_TEST(test_normalize_center_is_zero);
    RUN_TEST(test_normalize_uses_each_side_span);
    RUN_TEST(test_normalize_clamps);
    RUN_TEST(test_rate_zero_inside_deadzone);
    RUN_TEST(test_rate_hysteresis);
    RUN_TEST(test_rate_full_deflection_is_max_and_signed);
    RUN_TEST(test_rate_is_monotonic);
    RUN_TEST(test_step_slow_rate_still_scrolls);
    RUN_TEST(test_step_fast_rate_total);
    RUN_TEST(test_step_deadzone_clears_fraction);
    RUN_TEST(test_step_reversal_drops_opposite_fraction);
    return UNITY_END();
}
