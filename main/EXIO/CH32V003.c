/**
 * This file is part of RB.
 *
 * Copyright (C) 2025 XIAPROJECTS SRL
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
 * CH32V003 helper controller, Waveshare ESP32-S3-Touch-LCD-4 (RB_02_DISPLAY_40).
 * Built as source text from TCA9554PWR.c, on the same legacy I2C driver and bus (I2C_MASTER_NUM).
 */
#include "CH32V003.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#define CH32_RETRIES 5

static const char *CH32_TAG = "CH32";

// The output register is write-only in practice: keep a shadow so a single pin can change
static uint8_t CH32_OutputShadow = 0;
static uint8_t CH32_Ready = 0;

static esp_err_t CH32_WriteReg(uint8_t reg, uint8_t value)
{
    esp_err_t ret = ESP_FAIL;
    for (int attempt = 0; attempt < CH32_RETRIES; attempt++)
    {
        i2c_cmd_handle_t cmd = i2c_cmd_link_create();
        i2c_master_start(cmd);
        i2c_master_write_byte(cmd, (CH32_I2C_ADDRESS << 1) | I2C_MASTER_WRITE, true);
        i2c_master_write_byte(cmd, reg, true);
        i2c_master_write_byte(cmd, value, true);
        i2c_master_stop(cmd);
        ret = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, I2C_MASTER_TIMEOUT_MS / portTICK_PERIOD_MS);
        i2c_cmd_link_delete(cmd);
        if (ret == ESP_OK)
        {
            return ESP_OK;
        }
        vTaskDelay(pdMS_TO_TICKS(10 + attempt * 10));
    }
    return ret;
}

static esp_err_t CH32_ReadRegs(uint8_t reg, uint8_t *data, size_t len)
{
    esp_err_t ret = ESP_FAIL;
    for (int attempt = 0; attempt < CH32_RETRIES; attempt++)
    {
        i2c_cmd_handle_t cmd = i2c_cmd_link_create();
        i2c_master_start(cmd);
        i2c_master_write_byte(cmd, (CH32_I2C_ADDRESS << 1) | I2C_MASTER_WRITE, true);
        i2c_master_write_byte(cmd, reg, true);
        i2c_master_start(cmd);
        i2c_master_write_byte(cmd, (CH32_I2C_ADDRESS << 1) | I2C_MASTER_READ, true);
        i2c_master_read(cmd, data, len, I2C_MASTER_LAST_NACK);
        i2c_master_stop(cmd);
        ret = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, I2C_MASTER_TIMEOUT_MS / portTICK_PERIOD_MS);
        i2c_cmd_link_delete(cmd);
        if (ret == ESP_OK)
        {
            return ESP_OK;
        }
        vTaskDelay(pdMS_TO_TICKS(10 + attempt * 10));
    }
    return ret;
}

esp_err_t CH32_SetDirection(uint8_t outputs)
{
    return CH32_WriteReg(CH32_REG_DIRECTION, outputs);
}

esp_err_t CH32_SetOutput(uint8_t mask, uint8_t level)
{
    uint8_t next = level ? (CH32_OutputShadow | mask) : (CH32_OutputShadow & (uint8_t)~mask);
    esp_err_t ret = CH32_WriteReg(CH32_REG_OUTPUT, next);
    if (ret == ESP_OK)
    {
        CH32_OutputShadow = next;
    }
    return ret;
}

esp_err_t CH32_SetPWM(uint8_t duty)
{
    return CH32_WriteReg(CH32_REG_PWM, duty);
}

esp_err_t CH32_ReadADC(uint16_t *raw)
{
    uint8_t data[2] = {0};
    if (raw == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }
    esp_err_t ret = CH32_ReadRegs(CH32_REG_ADC, data, sizeof(data));
    if (ret == ESP_OK)
    {
        *raw = ((uint16_t)data[1] << 8) | data[0];
    }
    return ret;
}

uint8_t CH32_IsReady(void)
{
    return CH32_Ready;
}

// Waveshare power-up order: everything low (panel and touch in reset, rail off), then rail on and resets released.
// TP_INT is driven low while TP_RST rises so that the GT911 latches address 0x5D, then it is released.
esp_err_t CH32_Init(void)
{
    esp_err_t ret = ESP_FAIL;
    for (int attempt = 0; attempt < 3 && ret != ESP_OK; attempt++)
    {
        ret = CH32_SetDirection(CH32_DIRECTION_TOUCH_RESET);
        if (ret == ESP_OK)
        {
            CH32_OutputShadow = 0xFF; // force the write below
            ret = CH32_SetOutput(0xFF, 0);
        }
        if (ret != ESP_OK)
        {
            ESP_LOGW(CH32_TAG, "CH32V003 not answering at 0x%02X, attempt %d", CH32_I2C_ADDRESS, attempt + 1);
            vTaskDelay(pdMS_TO_TICKS(20 + attempt * 20));
        }
    }
    if (ret != ESP_OK)
    {
        ESP_LOGE(CH32_TAG, "CH32V003 init failed: display, touch and backlight will not work");
        return ret;
    }
    vTaskDelay(pdMS_TO_TICKS(200));

    ret = CH32_SetOutput(CH32_PIN_SYS_EN | CH32_PIN_LCD_RST | CH32_PIN_TP_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(50));
    ret |= CH32_SetDirection(CH32_DIRECTION_RUN);
    vTaskDelay(pdMS_TO_TICKS(150));

    CH32_Ready = (ret == ESP_OK);
    return ret;
}
