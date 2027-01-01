/* main/PWR_Key/RB_LongPress.c: the PWR button of the ESP32-S3-Touch-LCD-1.46. Covers: #202 (4) */
#include "unity.h"
#include "RB_LongPress.h"

void setUp(void) {}
void tearDown(void) {}

static void test_the_press_that_turned_it_on_never_turns_it_off(void)
{
    RB_LongPress key = {0};
    for (uint32_t t = 0; t < 10000; t += 20)
        TEST_ASSERT_FALSE(RB_LongPress_Poll(&key, true, t, 2000));
    TEST_ASSERT_FALSE(RB_LongPress_Poll(&key, false, 10000, 2000));
    TEST_ASSERT_FALSE(RB_LongPress_Poll(&key, true, 10020, 2000));
    TEST_ASSERT_TRUE(RB_LongPress_Poll(&key, true, 12020, 2000));
}

static void test_short_presses_do_not_add_up(void)
{
    RB_LongPress key = {0};
    for (uint32_t t = 0; t < 20000; t += 100)
        TEST_ASSERT_FALSE(RB_LongPress_Poll(&key, t % 2000 != 0, t, 2000));
}

static void test_the_clock_may_wrap(void)
{
    RB_LongPress key = {.released = true};
    TEST_ASSERT_FALSE(RB_LongPress_Poll(&key, true, UINT32_MAX - 99, 2000));
    TEST_ASSERT_FALSE(RB_LongPress_Poll(&key, true, 1899, 2000));
    TEST_ASSERT_TRUE(RB_LongPress_Poll(&key, true, 1900, 2000));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_the_press_that_turned_it_on_never_turns_it_off);
    RUN_TEST(test_short_presses_do_not_add_up);
    RUN_TEST(test_the_clock_may_wrap);
    return UNITY_END();
}
