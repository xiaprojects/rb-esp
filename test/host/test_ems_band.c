/*
 * RBP-008: the limits of the RB-04 engine colours, main/RB/RB04_EmsBand.c.
 * Specified in rb-platform docs/remote-commands.md, EMSBAR and EMSNUM.
 */
#include <stdio.h>
#include "unity.h"
#include "RB04_EmsBand.h"

void setUp(void) {}
void tearDown(void) {}

static bool scale(RB04_EmsBarKind kind, int bottom, int top, int green, int yellow, int red)
{
    RB04_EmsScale s = {bottom, top, green, yellow, red};
    return RB04_EmsScale_Valid(kind, &s);
}

/* Covers: RBP-008-39 */
void test_scale_range_of_each_kind(void)
{
    TEST_ASSERT_TRUE(scale(RB04_EMS_CHT, 0, 400, 0, 200, 300));
    TEST_ASSERT_FALSE(scale(RB04_EMS_CHT, -1, 400, 0, 200, 300));
    TEST_ASSERT_FALSE(scale(RB04_EMS_CHT, 0, 401, 0, 200, 300));
    TEST_ASSERT_TRUE(scale(RB04_EMS_EGT, 0, 1000, 0, 200, 300));
    TEST_ASSERT_FALSE(scale(RB04_EMS_EGT, -1, 1000, 0, 200, 300));
    TEST_ASSERT_FALSE(scale(RB04_EMS_EGT, 0, 1001, 0, 200, 300));
    TEST_ASSERT_FALSE(scale(RB04_EMS_EGT, 0, 32767, 0, 200, 300));
    TEST_ASSERT_FALSE(scale(RB04_EMS_EGT, -32768, 32767, 0, 200, 300));
    TEST_ASSERT_FALSE(scale((RB04_EmsBarKind)2, 0, 400, 0, 200, 300));
    TEST_ASSERT_FALSE(RB04_EmsScale_Valid(RB04_EMS_CHT, NULL));
}

/* Covers: RBP-008-39 */
void test_scale_span_and_order(void)
{
    TEST_ASSERT_TRUE(scale(RB04_EMS_CHT, 100, 140, 100, 120, 140));
    TEST_ASSERT_FALSE(scale(RB04_EMS_CHT, 100, 139, 100, 120, 139));
    TEST_ASSERT_TRUE(scale(RB04_EMS_CHT, 40, 170, 40, 40, 40));
    TEST_ASSERT_TRUE(scale(RB04_EMS_CHT, 40, 170, 170, 170, 170)); /* no yellow and no red inside */
    TEST_ASSERT_FALSE(scale(RB04_EMS_CHT, 40, 170, 39, 135, 150));
    TEST_ASSERT_FALSE(scale(RB04_EMS_CHT, 40, 170, 136, 135, 150));
    TEST_ASSERT_FALSE(scale(RB04_EMS_CHT, 40, 170, 40, 151, 150));
    TEST_ASSERT_FALSE(scale(RB04_EMS_CHT, 40, 170, 40, 135, 171));
    /* Never set: the defaults of remote-commands.md */
    TEST_ASSERT_TRUE(scale(RB04_EMS_CHT, 38, 204, 38, 165, 183));
    TEST_ASSERT_TRUE(scale(RB04_EMS_EGT, 399, 788, 399, 732, 788));
}

static bool limits(RB04_EmsGauge gauge, int a, int b, int c, int d)
{
    RB04_EmsLimits l = {a, b, c, d};
    return RB04_EmsLimits_Valid(gauge, &l);
}

static const struct { RB04_EmsGauge gauge; int min, max; } RANGES[] = {
    {RB04_OILT, -50, 200}, {RB04_OILP, 0, 255}, {RB04_RPM, 0, 9999}, {RB04_MAP, 0, 255}, {RB04_VOLT, 0, 400}};

/* Covers: RBP-008-32 */
void test_limits_range_and_order_of_each_gauge(void)
{
    for (int k = 0; k < RB04_GAUGES; k++)
    {
        RB04_EmsGauge g = RANGES[k].gauge;
        int lo = RANGES[k].min, hi = RANGES[k].max;
        TEST_ASSERT_TRUE(limits(g, lo, lo, hi, hi));
        TEST_ASSERT_FALSE(limits(g, lo - 1, lo, hi, hi));
        TEST_ASSERT_FALSE(limits(g, lo, lo, hi, hi + 1));
        TEST_ASSERT_TRUE(limits(g, 50, 50, 50, 50));
        TEST_ASSERT_FALSE(limits(g, 51, 50, 60, 70));
        TEST_ASSERT_FALSE(limits(g, 40, 61, 60, 70));
        TEST_ASSERT_FALSE(limits(g, 40, 50, 71, 70));
    }
    TEST_ASSERT_FALSE(limits(RB04_GAUGES, 0, 0, 100, 100));
    TEST_ASSERT_FALSE(limits((RB04_EmsGauge)-1, 0, 0, 100, 100));
    TEST_ASSERT_FALSE(RB04_EmsLimits_Valid(RB04_RPM, NULL));
}

static RB04_EmsBand band(int a, int b, int c, int d, int value)
{
    RB04_EmsLimits l = {a, b, c, d};
    return RB04_EmsLimits_Band(RB04_OILT, &l, true, value);
}

/* A value at a limit is still inside it. Rotax 912 UL oil temperature. Covers: RBP-008-32 */
void test_number_colour_on_both_sides_of_each_limit(void)
{
    TEST_ASSERT_EQUAL(RB04_BAND_RED, band(50, 90, 110, 140, 49));
    TEST_ASSERT_EQUAL(RB04_BAND_YELLOW, band(50, 90, 110, 140, 50));
    TEST_ASSERT_EQUAL(RB04_BAND_YELLOW, band(50, 90, 110, 140, 89));
    TEST_ASSERT_EQUAL(RB04_BAND_GREEN, band(50, 90, 110, 140, 90));
    TEST_ASSERT_EQUAL(RB04_BAND_GREEN, band(50, 90, 110, 140, 110));
    TEST_ASSERT_EQUAL(RB04_BAND_YELLOW, band(50, 90, 110, 140, 111));
    TEST_ASSERT_EQUAL(RB04_BAND_YELLOW, band(50, 90, 110, 140, 140));
    TEST_ASSERT_EQUAL(RB04_BAND_RED, band(50, 90, 110, 140, 141));
}

/* Covers: RBP-008-32 */
void test_number_without_limits_or_reading_is_white(void)
{
    TEST_ASSERT_EQUAL(RB04_BAND_WHITE, band(-50, -50, 200, 200, 100));
    TEST_ASSERT_EQUAL(RB04_BAND_WHITE, band(-50, -50, 200, 200, 300));
    TEST_ASSERT_EQUAL(RB04_BAND_GREEN, band(-50, -50, 118, 118, -60 + 10)); /* no low limit */
    TEST_ASSERT_EQUAL(RB04_BAND_RED, band(-50, -50, 118, 118, 119));
    TEST_ASSERT_EQUAL(RB04_BAND_WHITE, band(90, 50, 110, 140, 200)); /* not valid */
    RB04_EmsLimits l = {50, 90, 110, 140};
    TEST_ASSERT_EQUAL(RB04_BAND_WHITE, RB04_EmsLimits_Band(RB04_OILT, &l, false, 200));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_scale_range_of_each_kind);
    RUN_TEST(test_scale_span_and_order);
    RUN_TEST(test_limits_range_and_order_of_each_gauge);
    RUN_TEST(test_number_colour_on_both_sides_of_each_limit);
    RUN_TEST(test_number_without_limits_or_reading_is_white);
    return UNITY_END();
}
