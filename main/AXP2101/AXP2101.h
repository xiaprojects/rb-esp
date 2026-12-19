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
/*
 * AXP2101 PMU, Waveshare ESP32-S3-Touch-AMOLED-1.75 (RB_02_DISPLAY_17) and ESP32-S3-Touch-LCD-3.5
 * (RB_02_DISPLAY_35).
 * Minimal pure-C driver over the legacy I2C helpers in I2C_Driver.h.
 * Register addresses and bitfields ported from XPowersLib (REG/AXP2101Constants.h, XPowersAXP2101.tpp).
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "../RB/RB02_Defines.h"

#define AXP2101_ADDRESS                 0x34
#define AXP2101_CHIP_ID                 0x4A

#define AXP2101_REG_STATUS1             0x00    // bit5 VBUS good, bit3 battery present
#define AXP2101_REG_STATUS2             0x01    // bits7:5 current direction (1 = charging), bit3 VBUS insertion low, bits2:0 charger state
#define AXP2101_REG_IC_TYPE             0x03
#define AXP2101_REG_ADC_CHANNEL_CTRL    0x30    // bit0 VBAT, bit1 TS pin, bit2 VBUS, bit3 VSYS, bit4 die temperature
#define AXP2101_REG_ADC_VBAT_H          0x34    // 13 bit, mV
#define AXP2101_REG_ADC_VBAT_L          0x35
#define AXP2101_REG_ADC_VBUS_H          0x38    // 14 bit, mV
#define AXP2101_REG_ADC_VBUS_L          0x39
#define AXP2101_REG_ADC_VSYS_H          0x3A    // 14 bit, mV
#define AXP2101_REG_ADC_VSYS_L          0x3B
#define AXP2101_REG_IPRECHG_SET         0x61
#define AXP2101_REG_ICC_CHG_SET         0x62
#define AXP2101_REG_ITERM_CHG_SET_CTRL  0x63
#define AXP2101_REG_CV_CHG_VOL_SET      0x64
#define AXP2101_REG_DC_FORCE_PWM_CTRL   0x81    // bit2 DCDC1
#define AXP2101_REG_BAT_PERCENT_DATA    0xA4

// Charger settings (XPowersLib enum values)
#define AXP2101_PRECHARGE_50MA          2       // xpowers_prechg_t
#define AXP2101_CHG_CUR_200MA           8       // xpowers_axp2101_chg_curr_t
#define AXP2101_CHG_CUR_400MA           10      // xpowers_axp2101_chg_curr_t
#define AXP2101_CHG_ITERM_25MA          1       // xpowers_axp2101_chg_iterm_t
#define AXP2101_CHG_VOL_4V1             2       // xpowers_axp2101_chg_vol_t
#define AXP2101_CHG_VOL_4V2             3       // xpowers_axp2101_chg_vol_t
#define AXP2101_DC1_FORCE_PWM           0x04

// Constant current and target voltage, each as the Waveshare firmware of the board
#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_35
#define AXP2101_CHG_CUR                 AXP2101_CHG_CUR_200MA
#define AXP2101_CHG_VOL                 AXP2101_CHG_VOL_4V1
#else
#define AXP2101_CHG_CUR                 AXP2101_CHG_CUR_400MA
#define AXP2101_CHG_VOL                 AXP2101_CHG_VOL_4V2
#endif

// Charger state, STATUS2 bits 2:0 (xpowers_chg_status_t)
#define AXP2101_CHG_TRI_STATE           0
#define AXP2101_CHG_PRE_STATE           1
#define AXP2101_CHG_CC_STATE            2
#define AXP2101_CHG_CV_STATE            3
#define AXP2101_CHG_DONE_STATE          4
#define AXP2101_CHG_STOP_STATE          5

// Checks the chip ID, enables the VBAT / VBUS / VSYS / die temperature ADC channels, disables the TS pin
// measurement (no NTC on this board: leaving it on makes charging misbehave) and sets the charger:
// precharge 50 mA, termination 25 mA, AXP2101_CHG_CUR and AXP2101_CHG_VOL. Needs I2C_Init() first.
esp_err_t AXP2101_Init(void);

bool AXP2101_IsBatteryConnected(void);
bool AXP2101_IsCharging(void);
bool AXP2101_IsVbusIn(void);
uint8_t AXP2101_GetChargerStatus(void);         // AXP2101_CHG_*_STATE, STOP on read error
uint16_t AXP2101_GetBattVoltage_mV(void);       // 0 when no battery or on read error
uint16_t AXP2101_GetVbusVoltage_mV(void);       // 0 when VBUS absent or on read error
uint16_t AXP2101_GetSystemVoltage_mV(void);     // 0 on read error
int AXP2101_GetBatteryPercent(void);            // -1 when no battery or on read error
