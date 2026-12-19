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

 * This source is part of the project RB:
 * 01 -> Display with Synthetic vision, Autopilot and ADSB
 * 02 -> Display with SixPack
 * 03 -> Display with Autopilot, ADSB, Radio, Flight Computer
 * 04 -> Display with EMS: Engine monitoring system
 * 05 -> Display with Stratux BLE Traffic
 * 06 -> Display with Android 6.25" 7" 8" 10" 10.2"
 * 07 -> Display with Stratux BLE Traffic composed by RB-05 + RB-03 in the same box
 *
 * Community edition will be free for all builders and personal use as defined by the licensing model
 * Dual licensing for commercial agreement is available
 *
 */
#include "AXP2101.h"
#include "I2C_Driver.h"

#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_17 || RB_02_DISPLAY_SIZE == RB_02_DISPLAY_35

static const char *AXP2101_TAG = "AXP2101";

static int AXP2101_ReadReg(uint8_t reg)
{
    uint8_t value = 0;
    if (I2C_Read(AXP2101_ADDRESS, reg, &value, 1) != ESP_OK)
    {
        return -1;
    }
    return value;
}

static esp_err_t AXP2101_WriteReg(uint8_t reg, uint8_t value)
{
    return I2C_Write(AXP2101_ADDRESS, reg, &value, 1);
}

// Read-modify-write: keep the bits in keepMask, OR in setBits
static esp_err_t AXP2101_UpdateReg(uint8_t reg, uint8_t keepMask, uint8_t setBits)
{
    int value = AXP2101_ReadReg(reg);
    if (value < 0)
    {
        return ESP_FAIL;
    }
    return AXP2101_WriteReg(reg, (uint8_t)((value & keepMask) | setBits));
}

static uint16_t AXP2101_ReadH5L8(uint8_t highReg, uint8_t lowReg)
{
    int h5 = AXP2101_ReadReg(highReg);
    int l8 = AXP2101_ReadReg(lowReg);
    if (h5 < 0 || l8 < 0)
    {
        return 0;
    }
    return (uint16_t)(((h5 & 0x1F) << 8) | l8);
}

static uint16_t AXP2101_ReadH6L8(uint8_t highReg, uint8_t lowReg)
{
    int h6 = AXP2101_ReadReg(highReg);
    int l8 = AXP2101_ReadReg(lowReg);
    if (h6 < 0 || l8 < 0)
    {
        return 0;
    }
    return (uint16_t)(((h6 & 0x3F) << 8) | l8);
}

esp_err_t AXP2101_Init(void)
{
    int id = AXP2101_ReadReg(AXP2101_REG_IC_TYPE);
    if (id != AXP2101_CHIP_ID)
    {
        ESP_LOGE(AXP2101_TAG, "Not found (IC type %d)", id);
        return ESP_ERR_NOT_FOUND;
    }

    esp_err_t err = ESP_OK;
    // ADC: enable VBAT (bit0), VBUS (bit2), VSYS (bit3), die temperature (bit4); disable TS pin (bit1)
    err |= AXP2101_UpdateReg(AXP2101_REG_ADC_CHANNEL_CTRL, (uint8_t)~0x02, 0x1D);
    // Charger, same masks as XPowersLib
    err |= AXP2101_UpdateReg(AXP2101_REG_IPRECHG_SET, 0xFC, AXP2101_PRECHARGE_50MA);
    err |= AXP2101_UpdateReg(AXP2101_REG_ICC_CHG_SET, 0xE0, AXP2101_CHG_CUR);
    // XPowersLib setChargerTerminationCurr() reads 0x63 but writes 0x62 (clobbering the CC current):
    // write the termination current to its own register.
    err |= AXP2101_UpdateReg(AXP2101_REG_ITERM_CHG_SET_CTRL, 0xF0, AXP2101_CHG_ITERM_25MA);
    err |= AXP2101_UpdateReg(AXP2101_REG_CV_CHG_VOL_SET, 0xFC, AXP2101_CHG_VOL);
#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_35
    // DCDC1 (3.3 V) in forced PWM: Waveshare's fix for the flicker of the backlight at low brightness
    err |= AXP2101_UpdateReg(AXP2101_REG_DC_FORCE_PWM_CTRL, 0xFF, AXP2101_DC1_FORCE_PWM);
#endif
    if (err != ESP_OK)
    {
        ESP_LOGE(AXP2101_TAG, "Configuration failed");
        return ESP_FAIL;
    }

    ESP_LOGI(AXP2101_TAG, "Init OK, battery %s %u mV, VBUS %u mV, VSYS %u mV",
             AXP2101_IsBatteryConnected() ? "present" : "absent",
             AXP2101_GetBattVoltage_mV(), AXP2101_GetVbusVoltage_mV(), AXP2101_GetSystemVoltage_mV());
    return ESP_OK;
}

bool AXP2101_IsBatteryConnected(void)
{
    int value = AXP2101_ReadReg(AXP2101_REG_STATUS1);
    return value >= 0 && (value & 0x08) != 0;
}

bool AXP2101_IsCharging(void)
{
    int value = AXP2101_ReadReg(AXP2101_REG_STATUS2);
    return value >= 0 && (value >> 5) == 0x01;
}

bool AXP2101_IsVbusIn(void)
{
    int status1 = AXP2101_ReadReg(AXP2101_REG_STATUS1);
    int status2 = AXP2101_ReadReg(AXP2101_REG_STATUS2);
    if (status1 < 0 || status2 < 0)
    {
        return false;
    }
    return (status2 & 0x08) == 0 && (status1 & 0x20) != 0;
}

uint8_t AXP2101_GetChargerStatus(void)
{
    int value = AXP2101_ReadReg(AXP2101_REG_STATUS2);
    if (value < 0)
    {
        return AXP2101_CHG_STOP_STATE;
    }
    return (uint8_t)(value & 0x07);
}

uint16_t AXP2101_GetBattVoltage_mV(void)
{
    if (!AXP2101_IsBatteryConnected())
    {
        return 0;
    }
    return AXP2101_ReadH5L8(AXP2101_REG_ADC_VBAT_H, AXP2101_REG_ADC_VBAT_L);
}

uint16_t AXP2101_GetVbusVoltage_mV(void)
{
    if (!AXP2101_IsVbusIn())
    {
        return 0;
    }
    return AXP2101_ReadH6L8(AXP2101_REG_ADC_VBUS_H, AXP2101_REG_ADC_VBUS_L);
}

uint16_t AXP2101_GetSystemVoltage_mV(void)
{
    return AXP2101_ReadH6L8(AXP2101_REG_ADC_VSYS_H, AXP2101_REG_ADC_VSYS_L);
}

int AXP2101_GetBatteryPercent(void)
{
    if (!AXP2101_IsBatteryConnected())
    {
        return -1;
    }
    return AXP2101_ReadReg(AXP2101_REG_BAT_PERCENT_DATA);
}

#endif // RB_02_DISPLAY_SIZE == RB_02_DISPLAY_17
