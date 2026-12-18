/*
 * MS4525DO pitot (main/MS4525DO/ms4525do_rb.c): frame validation, the zero
 * offset taken at power-on, the counts -> Pa -> km/h chain, and the singleton
 * the speed screen and $RBAIR read, on a scripted sensor behind
 * i2c_master_read_from_device().
 */
#include <math.h>
#include <string.h>
#include "unity.h"
#include "host_stubs.h"
#include "driver/i2c.h"
#include "ms4525do_rb.h"

#ifndef ESP_ERR_NOT_FINISHED
#define ESP_ERR_NOT_FINISHED 0x10C
#endif

#define PSI_PA 6894.757293168f
#define COUNTS_MAX 16383.0f

/* ---- the scripted sensor ----------------------------------------------------- */
static uint8_t fakeFrame[4];
static esp_err_t fakeResult;
static uint8_t fakeAddr;
static int fakeReads;

esp_err_t i2c_master_read_from_device(i2c_port_t i2c_num, uint8_t device_address,
                                      uint8_t *read_buffer, size_t read_size, TickType_t ticks_to_wait)
{
    (void)i2c_num;
    (void)ticks_to_wait;
    fakeReads++;
    fakeAddr = device_address;
    if (fakeResult != ESP_OK)
        return fakeResult;
    memcpy(read_buffer, fakeFrame, read_size < 4 ? read_size : 4);
    return ESP_OK;
}

/* Type A (10-90 %) counts of a +/-1 PSI sensor for dp Pa, as the datasheet transfer function */
static uint16_t counts_for(float dpPa)
{
    float c = 0.10f * COUNTS_MAX + (dpPa + PSI_PA) / (2 * PSI_PA) * (0.80f * COUNTS_MAX);
    return (uint16_t)lroundf(c);
}

static void make_frame(uint8_t out[4], uint8_t status, uint16_t pressureCounts, uint16_t tempCounts)
{
    out[0] = (uint8_t)((status << 6) | ((pressureCounts >> 8) & 0x3F));
    out[1] = (uint8_t)(pressureCounts & 0xFF);
    out[2] = (uint8_t)(tempCounts >> 3);
    out[3] = (uint8_t)((tempCounts & 0x07) << 5);
}

/* 0x400 counts: about 25 C */
static void sensor_reads(float dpPa)
{
    make_frame(fakeFrame, 0, counts_for(dpPa), 0x400);
    fakeResult = ESP_OK;
}

/* Dynamic pressure of an IAS in km/h at ISA sea level */
static float q_for_kmh(float kmh)
{
    float v = kmh / 3.6f;
    return 0.5f * 1.225f * v * v;
}

static ms4525do_rb_t dev;

static esp_err_t feed(float dpPa)
{
    uint8_t f[4];
    make_frame(f, 0, counts_for(dpPa), 0x400);
    return ms4525do_rb_update_frame(&dev, f, 1.225f);
}

/* The power-on zero, at rest with this offset */
static void zero_at(float offsetPa)
{
    for (int i = 0; i < MS4525_ZERO_SAMPLES - 1; i++)
        TEST_ASSERT_EQUAL_INT(ESP_ERR_NOT_FINISHED, feed(offsetPa));
    TEST_ASSERT_EQUAL_INT(ESP_OK, feed(offsetPa));
    TEST_ASSERT_TRUE(dev.zeroed);
}

void setUp(void)
{
    fakeResult = ESP_FAIL; /* NACK: nothing at 0x28 */
    fakeReads = 0;
    fakeAddr = 0;
    host_stub_set_time_us(1000000);
    host_stub_set_time_autoadvance_us(0);
    ms4525do_rb_init_1psi(&dev, 0x28, 1.0f, false);
}

void tearDown(void) {}

/* ---- frames ------------------------------------------------------------------ */

void test_a_sensor_frame_is_plausible(void)
{
    uint8_t f[4];
    make_frame(f, 0, counts_for(0), 0x400);
    TEST_ASSERT_TRUE(ms4525do_rb_frame_plausible(&dev, f));
    make_frame(f, 1, counts_for(0), 0x400); /* stale: the previous conversion again */
    TEST_ASSERT_TRUE(ms4525do_rb_frame_plausible(&dev, f));
}

/* What a probe sees from a floating or shorted bus, or a sensor reporting a fault */
void test_bus_garbage_and_faults_are_not_a_sensor(void)
{
    static const uint8_t ones[4] = {0xFF, 0xFF, 0xFF, 0xFF};
    static const uint8_t zeros[4] = {0, 0, 0, 0};
    TEST_ASSERT_FALSE(ms4525do_rb_frame_plausible(&dev, ones));
    TEST_ASSERT_FALSE(ms4525do_rb_frame_plausible(&dev, zeros));
    uint8_t f[4];
    make_frame(f, 2, counts_for(0), 0x400);
    TEST_ASSERT_FALSE(ms4525do_rb_frame_plausible(&dev, f));
    make_frame(f, 3, counts_for(0), 0x400);
    TEST_ASSERT_FALSE(ms4525do_rb_frame_plausible(&dev, f));
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_STATE, ms4525do_rb_update_frame(&dev, f, 1.225f));
}

/* ---- zero offset and air speed ----------------------------------------------- */

/* A real sensor reads tens of Pa at rest: 40 Pa unzeroed is 29 km/h on the ground */
void test_power_on_zero_removes_the_offset(void)
{
    zero_at(40.0f);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 40.0f, dev.zero_offset_pa);
    TEST_ASSERT_FALSE(dev.zero_rejected);
    TEST_ASSERT_EQUAL_INT(ESP_OK, feed(40.0f));
    TEST_ASSERT_FLOAT_WITHIN(6.0f, 0.0f, ms4525do_rb_airspeed_kmh(&dev));
}

void test_airspeed_matches_the_dynamic_pressure(void)
{
    static const float kmh[] = {60, 100, 185.2f, 250, 300};
    zero_at(-25.0f);
    for (unsigned i = 0; i < sizeof(kmh) / sizeof(kmh[0]); i++)
    {
        TEST_ASSERT_EQUAL_INT(ESP_OK, feed(q_for_kmh(kmh[i]) - 25.0f));
        /* 1 count is 1.05 Pa: under 1 km/h from 60 km/h up */
        TEST_ASSERT_FLOAT_WITHIN(1.0f, kmh[i], ms4525do_rb_airspeed_kmh(&dev));
        TEST_ASSERT_INT_WITHIN(10, (int)(kmh[i] * 10), ms4525do_rb_airspeed_kmh10(&dev));
    }
}

/* Pitot and static swapped on the ports: the same speed, not zero */
void test_reversed_plumbing_reads_the_same_speed(void)
{
    zero_at(0.0f);
    TEST_ASSERT_EQUAL_INT(ESP_OK, feed(-q_for_kmh(150)));
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 150.0f, ms4525do_rb_airspeed_kmh(&dev));
}

/* The display restarts in flight at 150 km/h: that is not an offset */
void test_restart_in_flight_keeps_the_factory_zero(void)
{
    zero_at(q_for_kmh(150));
    TEST_ASSERT_TRUE(dev.zero_rejected);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, dev.zero_offset_pa);
    TEST_ASSERT_EQUAL_INT(ESP_OK, feed(q_for_kmh(150)));
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 150.0f, ms4525do_rb_airspeed_kmh(&dev));
}

/* The filter starts on the first reading after the zero, not on 0 km/h: a
 * restart in flight shows the air speed at once, not a needle climbing from 0 */
void test_filter_starts_on_the_first_reading(void)
{
    ms4525do_rb_init_1psi(&dev, 0x28, 0.2f, false);
    for (int i = 0; i < MS4525_ZERO_SAMPLES - 1; i++)
        TEST_ASSERT_EQUAL_INT(ESP_ERR_NOT_FINISHED, feed(q_for_kmh(120)));
    TEST_ASSERT_EQUAL_INT(ESP_OK, feed(q_for_kmh(120)));
    TEST_ASSERT_TRUE(dev.zero_rejected);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 120.0f, ms4525do_rb_airspeed_kmh(&dev));
}

/* The sensor warms up: 6 Pa of drift after the power-on zero reads 6 kt at
 * rest, and a new zero on the ground takes it out */
void test_rezero_removes_the_warm_up_drift(void)
{
    zero_at(-17.7f);
    TEST_ASSERT_EQUAL_INT(ESP_OK, feed(-17.7f + 6.0f));
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 11.3f, ms4525do_rb_airspeed_kmh(&dev)); /* 6 kt */

    ms4525do_rb_rezero(&dev);
    TEST_ASSERT_FALSE(dev.zeroed);
    zero_at(-17.7f + 6.0f);
    TEST_ASSERT_FALSE(dev.zero_rejected);
    TEST_ASSERT_EQUAL_INT(ESP_OK, feed(-17.7f + 6.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, ms4525do_rb_airspeed_kmh(&dev));
    /* and the air speed is right afterwards */
    TEST_ASSERT_EQUAL_INT(ESP_OK, feed(q_for_kmh(150) - 17.7f + 6.0f));
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 150.0f, ms4525do_rb_airspeed_kmh(&dev));
}

/* ZERO tapped in flight or in a strong wind: refused, the good offset stays */
void test_rezero_in_moving_air_keeps_the_offset(void)
{
    zero_at(-17.7f);
    ms4525do_rb_rezero(&dev);
    zero_at(q_for_kmh(120) - 17.7f);
    TEST_ASSERT_TRUE(dev.zero_rejected);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, -17.7f, dev.zero_offset_pa);
    TEST_ASSERT_EQUAL_INT(ESP_OK, feed(q_for_kmh(120) - 17.7f));
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 120.0f, ms4525do_rb_airspeed_kmh(&dev));
}

/* The screen's ZERO: taken by the driver task on its next reading */
void test_zero_request_from_the_screen(void)
{
    sensor_reads(-17.7f);
    TEST_ASSERT_EQUAL_INT(ESP_OK, MS4525DO_Init());
    for (int i = 0; i < MS4525_ZERO_SAMPLES; i++)
        MS4525DO_Loop(1.225f);
    TEST_ASSERT_EQUAL_UINT8(1, MS4525DO_FreshAirspeedKmh10(NULL));

    sensor_reads(-17.7f + 6.0f); /* warmed up */
    MS4525DO_ZeroRequest();
    for (int i = 0; i < MS4525_ZERO_SAMPLES - 1; i++)
    {
        /* 20 Hz: the window is longer than MS4525DO_FRESH_US is short */
        host_stub_set_time_us(3000000 + i * 50000 + 2 * MS4525DO_FRESH_US);
        MS4525DO_Loop(1.225f);
        /* zeroing: the last air speed stays on the needle, never blank */
        TEST_ASSERT_EQUAL_UINT8(1, MS4525DO_FreshAirspeedKmh10(NULL));
    }
    MS4525DO_Loop(1.225f);
    int kmh10 = -1;
    TEST_ASSERT_EQUAL_UINT8(1, MS4525DO_FreshAirspeedKmh10(&kmh10));
    TEST_ASSERT_EQUAL_INT(0, kmh10);
    /* What the ZERO popup shows to check it */
    TEST_ASSERT_FLOAT_WITHIN(1.0f, -17.7f + 6.0f, MS4525DO_ZeroOffsetPa());
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 0.0f, MS4525DO_PressurePa());
    TEST_ASSERT_FALSE(MS4525DO_ZeroRefused());
}

/* ---- low cut and filtering level ---------------------------------------------- */

/* 0 around zero, the true pressure from twice the cut, no step in between */
void test_low_cut_is_continuous_and_leaves_flying_speeds(void)
{
    TEST_ASSERT_EQUAL_FLOAT(0.0f, ms4525do_rb_low_cut_pa(1.05f)); /* one count */
    TEST_ASSERT_EQUAL_FLOAT(0.0f, ms4525do_rb_low_cut_pa(-MS4525_LOW_CUT_PA));
    float prev = 0;
    for (float pa = 0; pa < 4 * MS4525_LOW_CUT_PA; pa += 0.01f)
    {
        float q = ms4525do_rb_low_cut_pa(pa);
        TEST_ASSERT_TRUE(q >= prev && q - prev < 0.03f);
        prev = q;
    }
    TEST_ASSERT_EQUAL_FLOAT(2 * MS4525_LOW_CUT_PA, ms4525do_rb_low_cut_pa(2 * MS4525_LOW_CUT_PA));
    TEST_ASSERT_EQUAL_FLOAT(q_for_kmh(60), ms4525do_rb_low_cut_pa(-q_for_kmh(60)));
}

/* Deterministic noise of about 2 counts rms, sensor at rest */
static float noise_pa(void)
{
    static uint32_t s = 12345;
    float sum = 0;
    for (int i = 0; i < 12; i++)
    {
        s = s * 1664525u + 1013904223u;
        sum += (float)(s >> 8) / 16777216.0f;
    }
    return (sum - 6.0f) * 2.1f;
}

/* At rest after ZERO with a noisy sensor: the needle stays on 0 kt. Without the
 * filter the same noise shows, so the level does something. */
void test_noise_at_rest_reads_zero_after_a_zero(void)
{
    int shownKt[2] = {0, 0};
    for (int pass = 0; pass < 2; pass++)
    {
        MS4525DO_SetFilter(pass == 0 ? 10 : 0);
        sensor_reads(-17.7f);
        TEST_ASSERT_EQUAL_INT(ESP_OK, MS4525DO_Init());
        for (int i = 0; i < 2000; i++)
        {
            sensor_reads(-17.7f + noise_pa());
            MS4525DO_Loop(1.225f);
            /* the first second after the zero settles */
            if (i > MS4525_ZERO_SAMPLES + 40 && lroundf(MS4525DO_AirspeedKmh() / 1.852f) > 0)
                shownKt[pass]++;
        }
    }
    MS4525DO_SetFilter(MS4525_FILTER_DEFAULT);
    TEST_ASSERT_EQUAL_INT(0, shownKt[0]);
    TEST_ASSERT_GREATER_THAN_INT(200, shownKt[1]);
}

void test_filter_level_is_the_accelerometer_law_and_clamped(void)
{
    TEST_ASSERT_EQUAL_FLOAT(1.0f, ms4525do_rb_filter_alpha(0));
    TEST_ASSERT_EQUAL_FLOAT(0.2f, ms4525do_rb_filter_alpha(MS4525_FILTER_DEFAULT));
    MS4525DO_SetFilter(200); /* a corrupted setting */
    TEST_ASSERT_EQUAL_UINT8(MS4525_FILTER_MAX, MS4525DO_Filter());
    MS4525DO_SetFilter(MS4525_FILTER_DEFAULT);
}

/* ---- the singleton the speed screen and $RBAIR read --------------------------- */

void test_no_sensor_on_the_bus_is_not_present(void)
{
    TEST_ASSERT_NOT_EQUAL(ESP_OK, MS4525DO_Init());
    TEST_ASSERT_EQUAL_HEX8(0x28, fakeAddr);
    TEST_ASSERT_FALSE(MS4525DO_Present());
    int reads = fakeReads;
    MS4525DO_Loop(1.225f); /* not polled: no bus traffic for a missing sensor */
    TEST_ASSERT_EQUAL_INT(reads, fakeReads);
    int kmh10 = 123;
    TEST_ASSERT_EQUAL_UINT8(0, MS4525DO_FreshAirspeedKmh10(&kmh10));
    TEST_ASSERT_EQUAL_INT(123, kmh10);
}

/* A chip at 0x28 answering 0xFF is not taken for a pitot */
void test_another_device_at_0x28_is_not_present(void)
{
    memset(fakeFrame, 0xFF, sizeof(fakeFrame));
    fakeResult = ESP_OK;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_STATE, MS4525DO_Init());
    TEST_ASSERT_FALSE(MS4525DO_Present());
}

void test_present_sensor_reads_after_its_zero_and_goes_stale(void)
{
    sensor_reads(30.0f);
    TEST_ASSERT_EQUAL_INT(ESP_OK, MS4525DO_Init());
    TEST_ASSERT_TRUE(MS4525DO_Present());

    int kmh10 = -1;
    for (int i = 0; i < MS4525_ZERO_SAMPLES - 1; i++)
    {
        MS4525DO_Loop(1.225f);
        /* zeroing: no air speed yet */
        TEST_ASSERT_EQUAL_UINT8(0, MS4525DO_FreshAirspeedKmh10(&kmh10));
    }
    MS4525DO_Loop(1.225f);
    TEST_ASSERT_EQUAL_UINT8(1, MS4525DO_FreshAirspeedKmh10(&kmh10));
    TEST_ASSERT_INT_WITHIN(60, 0, kmh10);

    /* Take-off roll: the filtered value converges at 20 Hz */
    sensor_reads(q_for_kmh(100) + 30.0f);
    for (int i = 0; i < 40; i++)
    {
        host_stub_set_time_us(2000000 + i * 50000);
        MS4525DO_Loop(1.225f);
    }
    TEST_ASSERT_EQUAL_UINT8(1, MS4525DO_FreshAirspeedKmh10(&kmh10));
    TEST_ASSERT_INT_WITHIN(10, 1000, kmh10);

    /* Wire off: the last value is shown for at most MS4525DO_FRESH_US */
    fakeResult = ESP_FAIL;
    MS4525DO_Loop(1.225f);
    host_stub_set_time_us(2000000 + 39 * 50000 + MS4525DO_FRESH_US / 2);
    TEST_ASSERT_EQUAL_UINT8(1, MS4525DO_FreshAirspeedKmh10(NULL));
    host_stub_set_time_us(2000000 + 39 * 50000 + MS4525DO_FRESH_US + 1);
    TEST_ASSERT_EQUAL_UINT8(0, MS4525DO_FreshAirspeedKmh10(&kmh10));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_a_sensor_frame_is_plausible);
    RUN_TEST(test_bus_garbage_and_faults_are_not_a_sensor);
    RUN_TEST(test_power_on_zero_removes_the_offset);
    RUN_TEST(test_airspeed_matches_the_dynamic_pressure);
    RUN_TEST(test_reversed_plumbing_reads_the_same_speed);
    RUN_TEST(test_restart_in_flight_keeps_the_factory_zero);
    RUN_TEST(test_filter_starts_on_the_first_reading);
    RUN_TEST(test_rezero_removes_the_warm_up_drift);
    RUN_TEST(test_rezero_in_moving_air_keeps_the_offset);
    RUN_TEST(test_zero_request_from_the_screen);
    RUN_TEST(test_low_cut_is_continuous_and_leaves_flying_speeds);
    RUN_TEST(test_noise_at_rest_reads_zero_after_a_zero);
    RUN_TEST(test_filter_level_is_the_accelerometer_law_and_clamped);
    RUN_TEST(test_no_sensor_on_the_bus_is_not_present);
    RUN_TEST(test_another_device_at_0x28_is_not_present);
    RUN_TEST(test_present_sensor_reads_after_its_zero_and_goes_stale);
    return UNITY_END();
}
