/*
 * main/BMP280/BMP280.c on a fake I2C bus: a barometer that stops answering must
 * give the INOP (Operative_BMP280 = 0), not an altitude. Asked by #158, where the
 * IMU driver had the same unchecked read: Get_BMP280() ignores the result of
 * I2C_Read() too, but starts from zeros and judges the pressure.
 */
#include <string.h>
#include "unity.h"
#include "RB02_Config.h"
#include "BMP280.h"
#include "I2C_Driver.h"

IMUdata Gyro;
int32_t bmp280Pressure, bmp280Temperature, Altimeter, Variometer;
uint8_t Operative_BMP280;
float QNH;
extern int32_t bmp280Calibration[12];

static RB02_Status status;
RB02_Status *singletonConfig(void) { return &status; }

static int answers;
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
    const uint8_t out[6] = {ADC_P >> 12, (ADC_P >> 4) & 0xFF, (ADC_P << 4) & 0xF0,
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
    QNH = 1013.25f;
    Operative_BMP280 = 0;
    bmp280readCalibration();
}

void tearDown(void) {}

void test_bmp280_reads_the_datasheet_example(void)
{
    TEST_ASSERT_INT32_WITHIN(5, 100653, bmp280Pressure);
    TEST_ASSERT_EQUAL_UINT8(1, Operative_BMP280);
}

void test_bmp280_that_stops_is_inop_and_the_altitude_stays(void)
{
    int32_t before = Altimeter;
    answers = 0;
    Get_BMP280();
    TEST_ASSERT_EQUAL_UINT8(0, Operative_BMP280);
    TEST_ASSERT_EQUAL_INT32(before, Altimeter);
    answers = 1;
    Get_BMP280();
    TEST_ASSERT_EQUAL_UINT8(1, Operative_BMP280);
}

/* Each chip has its own calibration: 10 % either way on each value */
void test_bmp280_that_stops_is_inop_for_other_chips(void)
{
    answers = 0;
    for (int mask = 0; mask < 4096; mask++)
    {
        for (int i = 0; i < 12; i++)
            bmp280Calibration[i] = datasheet[i] + ((mask >> i) & 1 ? datasheet[i] / 10 : -(datasheet[i] / 10));
        Operative_BMP280 = 1;
        Get_BMP280();
        TEST_ASSERT_EQUAL_UINT8(0, Operative_BMP280);
    }
}

void test_bmp280_absent_at_boot_is_inop(void)
{
    answers = 0;
    bmp280Pressure = 0;
    bmp280readCalibration();
    TEST_ASSERT_EQUAL_UINT8(0, Operative_BMP280);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_bmp280_reads_the_datasheet_example);
    RUN_TEST(test_bmp280_that_stops_is_inop_and_the_altitude_stays);
    RUN_TEST(test_bmp280_that_stops_is_inop_for_other_chips);
    RUN_TEST(test_bmp280_absent_at_boot_is_inop);
    return UNITY_END();
}
