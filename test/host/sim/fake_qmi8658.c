/* See fake_qmi8658.h */
#include "fake_qmi8658.h"
#include <string.h>
#include "I2C_Driver.h"
#include "QMI8658.h"

static uint8_t regs[256];
static int ctrl9Count[256];
static int failing;
static uint32_t waitedMs;

void fake_qmi8658_reset(void)
{
    memset(regs, 0, sizeof(regs));
    memset(ctrl9Count, 0, sizeof(ctrl9Count));
    failing = FAKE_QMI8658_FAIL_NONE;
    waitedMs = 0;
}

void fake_qmi8658_fail(int what)
{
    failing = what;
}

void fake_qmi8658_power_cycle(void)
{
    memset(regs, 0, sizeof(regs));
}

uint32_t fake_qmi8658_waited_ms(void)
{
    uint32_t ms = waitedMs;
    waitedMs = 0;
    return ms;
}

static int fails(uint8_t reg)
{
    return failing == FAKE_QMI8658_FAIL_ALL || (failing == FAKE_QMI8658_FAIL_ACCEL && reg == QMI8658_AX_L) ||
           (failing == FAKE_QMI8658_FAIL_GYRO && reg == QMI8658_GX_L);
}

static void put16(uint8_t reg, int16_t v)
{
    regs[reg] = (uint8_t)(v & 0xFF);
    regs[reg + 1] = (uint8_t)((uint16_t)v >> 8);
}

void fake_qmi8658_set_raw(int16_t ax, int16_t ay, int16_t az, int16_t gx, int16_t gy, int16_t gz)
{
#ifdef RB_IMU_ROTATED_180
    /* The board carries the chip turned by 180 degrees around Z */
    ax = (int16_t)-ax;
    ay = (int16_t)-ay;
    gx = (int16_t)-gx;
    gy = (int16_t)-gy;
#endif
    put16(QMI8658_AX_L, ax);
    put16(QMI8658_AX_L + 2, ay);
    put16(QMI8658_AX_L + 4, az);
    put16(QMI8658_GX_L, gx);
    put16(QMI8658_GX_L + 2, gy);
    put16(QMI8658_GX_L + 4, gz);
}

uint8_t fake_qmi8658_reg(uint8_t reg)
{
    return regs[reg];
}

int fake_qmi8658_ctrl9_count(uint8_t command)
{
    return ctrl9Count[command];
}

esp_err_t I2C_Write(uint8_t Driver_addr, uint8_t Reg_addr, const uint8_t *Reg_data, uint32_t Length)
{
    return I2C_WriteTimeout(Driver_addr, Reg_addr, Reg_data, Length, I2C_MASTER_TIMEOUT_MS);
}

esp_err_t I2C_WriteTimeout(uint8_t Driver_addr, uint8_t Reg_addr, const uint8_t *Reg_data, uint32_t Length, uint32_t TimeoutMs)
{
    if (Driver_addr != QMI8658_L_SLAVE_ADDRESS)
        return ESP_FAIL;
    if (fails(Reg_addr))
    {
        waitedMs += TimeoutMs;
        return ESP_ERR_TIMEOUT;
    }
    for (uint32_t i = 0; i < Length && Reg_addr + i < 256; i++)
    {
        regs[Reg_addr + i] = Reg_data[i];
        if (Reg_addr + i == QMI8658_CTRL9)
            ctrl9Count[Reg_data[i]]++;
    }
    return ESP_OK;
}

esp_err_t I2C_Read(uint8_t Driver_addr, uint8_t Reg_addr, uint8_t *Reg_data, uint32_t Length)
{
    return I2C_ReadTimeout(Driver_addr, Reg_addr, Reg_data, Length, I2C_MASTER_TIMEOUT_MS);
}

esp_err_t I2C_ReadTimeout(uint8_t Driver_addr, uint8_t Reg_addr, uint8_t *Reg_data, uint32_t Length, uint32_t TimeoutMs)
{
    if (Driver_addr != QMI8658_L_SLAVE_ADDRESS)
        return ESP_FAIL;
    if (fails(Reg_addr))
    {
        memset(Reg_data, 0x35, Length);
        waitedMs += TimeoutMs;
        return ESP_ERR_TIMEOUT;
    }
    for (uint32_t i = 0; i < Length; i++)
    {
        uint32_t r = Reg_addr + i;
        Reg_data[i] = r == QMI8658_STATUSINT ? 0x80 : (r < 256 ? regs[r] : 0);
        if (r >= QMI8658_AX_L && r < QMI8658_GX_L + 6 && (regs[QMI8658_CTRL7] & 0x03) == 0)
            Reg_data[i] = 0;
    }
    return ESP_OK;
}
