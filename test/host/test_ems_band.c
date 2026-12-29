/*
 * RBP-008: the limits and the colours of the RB-04 engine screen, main/RB/RB04_EmsBand.c.
 * The screen itself: test_ems_screen.c.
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

/* The colour as it was with the fixed limits: whole Fahrenheit, RB04_EMS.c until RBP-008.
 * Frozen here, do not change it. Its black below "green" was never seen. */
static RB04_EmsBand old_band(RB04_EmsBarKind kind, int celsius)
{
    int16_t f = (int16_t)(celsius * 9.0f / 5.0f + 32.0f + 0.5f);
    int yellow = kind == RB04_EMS_CHT ? 330 : 1350, red = kind == RB04_EMS_CHT ? 361 : 1451;
    return f <= yellow ? RB04_BAND_GREEN : f <= red ? RB04_BAND_YELLOW : RB04_BAND_RED;
}

/* Covers: RBP-008-39 */
void test_default_scale_has_the_colours_of_before(void)
{
    for (int kind = RB04_EMS_CHT; kind <= RB04_EMS_EGT; kind++)
    {
        RB04_EmsScale s;
        RB04_EmsScale_Default((RB04_EmsBarKind)kind, &s);
        TEST_ASSERT_TRUE(RB04_EmsScale_Valid((RB04_EmsBarKind)kind, &s));
        int seen = 0;
        for (int c = -50; c <= 1100; c++)
        {
            char at[32];
            snprintf(at, sizeof(at), "kind %d, %d C", kind, c);
            TEST_ASSERT_EQUAL_MESSAGE(old_band((RB04_EmsBarKind)kind, c), RB04_EmsScale_Band(&s, (int16_t)c), at);
            seen |= 1 << RB04_EmsScale_Band(&s, (int16_t)c);
        }
        TEST_ASSERT_EQUAL_HEX(1 << RB04_BAND_GREEN | 1 << RB04_BAND_YELLOW | 1 << RB04_BAND_RED, seen);
    }
}

/* The engines of remote-commands.md, on both sides of every limit. Covers: RBP-008-39 */
void test_colour_of_each_example_at_its_limits(void)
{
    static const struct { RB04_EmsBarKind kind; RB04_EmsScale s; } EXAMPLES[] = {
        {RB04_EMS_CHT, {40, 170, 40, 135, 150}}, {RB04_EMS_CHT, {40, 150, 40, 120, 135}},
        {RB04_EMS_CHT, {40, 140, 40, 105, 120}}, {RB04_EMS_EGT, {400, 950, 400, 850, 880}},
        {RB04_EMS_CHT, {40, 280, 65, 224, 260}}, {RB04_EMS_EGT, {400, 900, 400, 900, 900}}};
    for (size_t k = 0; k < sizeof(EXAMPLES) / sizeof(EXAMPLES[0]); k++)
    {
        const RB04_EmsScale *s = &EXAMPLES[k].s;
        TEST_ASSERT_TRUE(RB04_EmsScale_Valid(EXAMPLES[k].kind, s));
        /* White only when green is above the bottom */
        RB04_EmsBand cold = s->green > s->bottom ? RB04_BAND_WHITE : RB04_BAND_GREEN;
        TEST_ASSERT_EQUAL(cold, RB04_EmsScale_Band(s, s->green - 1));
        TEST_ASSERT_EQUAL(cold, RB04_EmsScale_Band(s, s->green));
        TEST_ASSERT_EQUAL(RB04_BAND_GREEN, RB04_EmsScale_Band(s, s->green + 1));
        TEST_ASSERT_EQUAL(RB04_BAND_GREEN, RB04_EmsScale_Band(s, s->yellow - 1));
        TEST_ASSERT_EQUAL(RB04_BAND_GREEN, RB04_EmsScale_Band(s, s->yellow));
        RB04_EmsBand hot = s->yellow < s->red ? RB04_BAND_YELLOW : RB04_BAND_RED;
        TEST_ASSERT_EQUAL(hot, RB04_EmsScale_Band(s, s->yellow + 1));
        TEST_ASSERT_EQUAL(s->yellow < s->red ? RB04_BAND_YELLOW : RB04_BAND_GREEN, RB04_EmsScale_Band(s, s->red));
        TEST_ASSERT_EQUAL(RB04_BAND_RED, RB04_EmsScale_Band(s, s->red + 1));
        TEST_ASSERT_EQUAL(RB04_BAND_RED, RB04_EmsScale_Band(s, 32767));
        TEST_ASSERT_EQUAL(cold, RB04_EmsScale_Band(s, -32768));
    }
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
    RUN_TEST(test_default_scale_has_the_colours_of_before);
    RUN_TEST(test_colour_of_each_example_at_its_limits);
    RUN_TEST(test_limits_range_and_order_of_each_gauge);
    RUN_TEST(test_number_colour_on_both_sides_of_each_limit);
    RUN_TEST(test_number_without_limits_or_reading_is_white);
    return UNITY_END();
}
