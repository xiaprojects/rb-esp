/*
 * main/BMP280/BMP280.c on a fake I2C bus: a barometer that stops answering must
 * give the INOP (BMP280_AltitudeValid() = 0), not an altitude. Asked by #158, where
 * the IMU driver had the same unchecked read: Get_BMP280() ignores the result of
 * I2C_Read() too, but starts from zeros and judges the pressure.
 * #187: an altitude that nobody renews is not valid either, when the driver task is
 * blocked and Get_BMP280() is not called any more.
 */
#include <string.h>
#include "unity.h"
#include "host_stubs.h"
#include "RB02_Config.h"
#include "BMP280.h"
#include "I2C_Driver.h"

IMUdata Gyro;
int32_t bmp280Pressure, bmp280Temperature, Altimeter, Variometer;
float QNH;
extern int32_t bmp280Calibration[12];

static RB02_Status status;
RB02_Status *singletonConfig(void) { return &status; }

static int answers;
static int32_t adcP;
/* The example of the BMP280 data sheet, 3.11.3: 1006.5 hPa at 25 C */
static const int32_t datasheet[12] = {27504, 26435, -1000, 36477, -10685, 3024, 2855, 140, -7, 15500, -14600, 6000};
#define ADC_T 519888
#define ADC_P 415148

esp_err_t I2C_Write(uint8_t addr, uint8_t reg, const uint8_t *data, uint32_t len)
{
    (void)addr; (void)reg; (void)data; (void)len;
    return answers ? ESP_OK : ESP_FAIL;
}

esp_err_t I2C_Read(uint8_t addr, uint8_t reg, uint8_t *data, uint32_t len)
{
    (void)addr;
    if (!answers)
        return ESP_FAIL;
    const uint8_t out[6] = {adcP >> 12, (adcP >> 4) & 0xFF, (adcP << 4) & 0xF0,
                            ADC_T >> 12, (ADC_T >> 4) & 0xFF, (ADC_T << 4) & 0xF0};
    if (reg == 0xF7)
        memcpy(data, out, len);
    else
        for (uint32_t i = 0; i < len; i++)
            data[i] = (uint8_t)(((uint32_t)datasheet[i / 2] >> (8 * (i & 1))) & 0xFF);
    return ESP_OK;
}

void setUp(void)
{
    answers = 1;
    adcP = ADC_P;
    QNH = 1013.25f;
    host_stub_set_time_us(10 * 1000000LL);
    bmp280readCalibration();
}

static void at_second(double s) { host_stub_set_time_us((int64_t)((10 + s) * 1000000)); }

void tearDown(void) {}

void test_bmp280_reads_the_datasheet_example(void)
{
    TEST_ASSERT_INT32_WITHIN(5, 100653, bmp280Pressure);
    TEST_ASSERT_EQUAL_UINT8(1, BMP280_AltitudeValid());
}

void test_bmp280_that_stops_is_inop_and_the_altitude_stays(void)
{
    int32_t before = Altimeter;
    answers = 0;
    Get_BMP280();
    TEST_ASSERT_EQUAL_UINT8(0, BMP280_AltitudeValid());
    TEST_ASSERT_EQUAL_INT32(before, Altimeter);
    answers = 1;
    Get_BMP280();
    TEST_ASSERT_EQUAL_UINT8(1, BMP280_AltitudeValid());
}

/* Each chip has its own calibration: 10 % either way on each value */
void test_bmp280_that_stops_is_inop_for_other_chips(void)
{
    answers = 0;
    for (int mask = 0; mask < 4096; mask++)
    {
        for (int i = 0; i < 12; i++)
            bmp280Calibration[i] = datasheet[i] + ((mask >> i) & 1 ? datasheet[i] / 10 : -(datasheet[i] / 10));
        Get_BMP280();
        TEST_ASSERT_EQUAL_UINT8(0, BMP280_AltitudeValid());
    }
}

void test_bmp280_absent_at_boot_is_inop(void)
{
    answers = 0;
    bmp280Pressure = 0;
    bmp280readCalibration();
    TEST_ASSERT_EQUAL_UINT8(0, BMP280_AltitudeValid());
}

/* #187: judged from outside, with nobody calling Get_BMP280() */
void test_bmp280_altitude_has_an_age(void)
{
    Get_BMP280();
    at_second(3.9);
    TEST_ASSERT_EQUAL_UINT8(1, BMP280_AltitudeValid());
    at_second(4.1);
    TEST_ASSERT_EQUAL_UINT8(0, BMP280_AltitudeValid());
    at_second(3600);
    TEST_ASSERT_EQUAL_UINT8(0, BMP280_AltitudeValid());
}

/* The driver reads once a second, at worst with one I2C timeout of 1 s in between */
void test_bmp280_read_every_two_seconds_stays_valid(void)
{
    for (int s = 0; s < 120; s++)
    {
        at_second(s);
        if (s % 2 == 0)
            Get_BMP280();
        TEST_ASSERT_EQUAL_UINT8(1, BMP280_AltitudeValid());
    }
}

/* After 49.7 days the milliseconds start again from 0 */
void test_bmp280_age_across_the_wrap_of_the_milliseconds(void)
{
    const int64_t wrap = 4294967296LL * 1000;
    host_stub_set_time_us(wrap - 1000000);
    Get_BMP280();
    host_stub_set_time_us(wrap + 2000000);
    TEST_ASSERT_EQUAL_UINT8(1, BMP280_AltitudeValid());
    host_stub_set_time_us(wrap + 4000000);
    TEST_ASSERT_EQUAL_UINT8(0, BMP280_AltitudeValid());
    /* A reading in the millisecond 0 is a reading too */
    host_stub_set_time_us(wrap);
    Get_BMP280();
    TEST_ASSERT_EQUAL_UINT8(1, BMP280_AltitudeValid());
}

static void climb_one_step(void)
{
    Get_BMP280();
    int32_t before = Altimeter;
    adcP += 4000;
    Get_BMP280();
    TEST_ASSERT_GREATER_THAN_INT32(10000, Altimeter - before); /* over 100 ft */
}

/* The aircraft climbed while there was no reading: that step is not a vertical speed */
void test_bmp280_vertical_speed_starts_from_zero_after_a_blocked_task(void)
{
    Get_BMP280();
    at_second(30);
    climb_one_step();
    TEST_ASSERT_NOT_EQUAL(0, Variometer); /* read each second it is one */
    Variometer = 500;
    adcP += 4000;
    at_second(60);
    Get_BMP280();
    TEST_ASSERT_EQUAL_INT32(0, Variometer);
    Get_BMP280();
    TEST_ASSERT_EQUAL_INT32(0, Variometer);
}

void test_bmp280_vertical_speed_starts_from_zero_after_a_failed_read(void)
{
    Get_BMP280();
    Variometer = 500;
    answers = 0;
    at_second(1);
    Get_BMP280();
    answers = 1;
    adcP += 4000;
    at_second(2);
    Get_BMP280();
    TEST_ASSERT_EQUAL_UINT8(1, BMP280_AltitudeValid());
    TEST_ASSERT_EQUAL_INT32(0, Variometer);
}

/* What a working barometer shows does not change */
void test_bmp280_vertical_speed_of_a_steady_climb(void)
{
    int32_t altitude = Altimeter, expected = 0;
    for (int s = 1; s <= 10; s++)
    {
        at_second(s);
        adcP += 40;
        Get_BMP280();
        expected = (expected + (Altimeter - altitude)) / 2;
        altitude = Altimeter;
        TEST_ASSERT_EQUAL_INT32(expected, Variometer);
    }
    TEST_ASSERT_GREATER_THAN_INT32(0, Variometer);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_bmp280_reads_the_datasheet_example);
    RUN_TEST(test_bmp280_that_stops_is_inop_and_the_altitude_stays);
    RUN_TEST(test_bmp280_that_stops_is_inop_for_other_chips);
    RUN_TEST(test_bmp280_absent_at_boot_is_inop);
    RUN_TEST(test_bmp280_altitude_has_an_age);
    RUN_TEST(test_bmp280_read_every_two_seconds_stays_valid);
    RUN_TEST(test_bmp280_age_across_the_wrap_of_the_milliseconds);
    RUN_TEST(test_bmp280_vertical_speed_starts_from_zero_after_a_blocked_task);
    RUN_TEST(test_bmp280_vertical_speed_starts_from_zero_after_a_failed_read);
    RUN_TEST(test_bmp280_vertical_speed_of_a_steady_climb);
    return UNITY_END();
}
