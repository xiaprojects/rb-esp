/**
 * This file is part of RB.
 *
 * Copyright (C) 2026 XIAPROJECTS SRL
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Affero General Public License as published
 * by the Free Software Foundation, version 3.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU Affero General Public License for more details.
 *
 * You should have received a copy of the GNU Affero General Public License
 * along with this program. If not, see <https://www.gnu.org/licenses/>.
 *
 * RB_MagBus_ESP.c
 * The magnetometer's rb_mag_bus_t on the shared I2C bus (the QMI8658's). Same
 * port as I2C_Read()/I2C_Write(), but with a short timeout: those wait up to
 * I2C_MASTER_TIMEOUT_MS (1 s), and a magnetometer that does not answer must
 * never hold the attitude loop that long.
 */
#include "RB02_Defines.h"
#ifdef RB_ENABLE_MAG
#include "RB_Mag.h"
#include "I2C_Driver.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define RB_MAG_I2C_TIMEOUT_MS 20
#define RB_MAG_I2C_MAX_WRITE 8

static TickType_t mag_timeout_ticks(void)
{
    TickType_t t = pdMS_TO_TICKS(RB_MAG_I2C_TIMEOUT_MS);
    return t > 0 ? t : 1;
}

static int mag_bus_read(void *ctx, uint8_t addr, uint8_t reg, uint8_t *data, uint32_t len)
{
    (void)ctx;
    esp_err_t err = i2c_master_write_read_device(I2C_MASTER_NUM, addr, &reg, 1, data, len, mag_timeout_ticks());
    return err == ESP_OK ? RB_MAG_OK : RB_MAG_ERR_BUS;
}

static int mag_bus_write(void *ctx, uint8_t addr, uint8_t reg, const uint8_t *data, uint32_t len)
{
    (void)ctx;
    if (len > RB_MAG_I2C_MAX_WRITE)
        return RB_MAG_ERR_BUS;
    uint8_t buf[RB_MAG_I2C_MAX_WRITE + 1];
    buf[0] = reg;
    for (uint32_t i = 0; i < len; i++)
        buf[i + 1] = data[i];
    esp_err_t err = i2c_master_write_to_device(I2C_MASTER_NUM, addr, buf, len + 1, mag_timeout_ticks());
    return err == ESP_OK ? RB_MAG_OK : RB_MAG_ERR_BUS;
}

static void mag_bus_delay(void *ctx, uint32_t ms)
{
    (void)ctx;
    TickType_t t = pdMS_TO_TICKS(ms);
    vTaskDelay(t > 0 ? t : 1);
}

const rb_mag_bus_t RB_MagBus_ESP = {
    .read = mag_bus_read,
    .write = mag_bus_write,
    .delay_ms = mag_bus_delay,
    .ctx = NULL,
};
#endif
