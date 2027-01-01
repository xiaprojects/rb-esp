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
#pragma once

#include <stdint.h>
#include <string.h>  // For memcpy
#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/i2c.h"
#include "../RB/RB02_Defines.h"

/********************* I2C *********************/
#if RB_02_DISPLAY_SIZE ==  RB_02_DISPLAY_2834
#define I2C_Extern_SCL_IO                  10         /*!< GPIO number used for I2C master clock */
#define I2C_Extern_SDA_IO                  11         /*!< GPIO number used for I2C master data  */

#elif RB_02_DISPLAY_SIZE == RB_02_DISPLAY_146
// Waveshare ESP32-S3-Touch-LCD-1.46
#define I2C_Extern_SCL_IO            10        /*!< GPIO number used for I2C master clock */
#define I2C_Extern_SDA_IO            11        /*!< GPIO number used for I2C master data  */

#elif RB_02_DISPLAY_SIZE == RB_02_DISPLAY_17
// Waveshare ESP32-S3-Touch-AMOLED-1.75: shared onboard bus (TCA9554, AXP2101, PCF85063, QMI8658, CST9217, ...).
// GPIO7 is panel QSPI D3 on this board. 400 kHz suits the onboard devices; drop to 100 kHz if the -G variant
// LC76G GNSS is used over I2C.
#define I2C_Extern_SCL_IO            14        /*!< GPIO number used for I2C master clock */
#define I2C_Extern_SDA_IO            15        /*!< GPIO number used for I2C master data  */

#elif RB_02_DISPLAY_SIZE == RB_02_DISPLAY_35
// Waveshare ESP32-S3-Touch-LCD-3.5: GPIO15 is the audio word clock
#define I2C_Extern_SCL_IO            7         /*!< GPIO number used for I2C master clock */
#define I2C_Extern_SDA_IO            8         /*!< GPIO number used for I2C master data  */

#elif RB_02_DISPLAY_SIZE == RB_02_DISPLAY_40P4
// Waveshare ESP32-P4-WIFI6-Touch-LCD-4B
#define I2C_Extern_SCL_IO            8         /*!< GPIO number used for I2C master clock */
#define I2C_Extern_SDA_IO            7         /*!< GPIO number used for I2C master data  */

#else
#define I2C_Extern_SCL_IO            7         /*!< GPIO number used for I2C master clock */
#define I2C_Extern_SDA_IO            15         /*!< GPIO number used for I2C master data  */
#endif
#define I2C_MASTER_NUM              0         /*!< I2C master i2c port number, the number of i2c peripheral interfaces available will depend on the chip */
#define I2C_MASTER_FREQ_HZ          400000    /*!< I2C master clock frequency */
#define I2C_MASTER_TX_BUF_DISABLE   0         /*!< I2C master doesn't need buffer */
#define I2C_MASTER_RX_BUF_DISABLE   0         /*!< I2C master doesn't need buffer */
#define I2C_MASTER_TIMEOUT_MS       1000


void I2C_Init(void);
// Reg addr is 8 bit
esp_err_t I2C_Write(uint8_t Driver_addr, uint8_t Reg_addr, const uint8_t *Reg_data, uint32_t Length);
esp_err_t I2C_Read(uint8_t Driver_addr, uint8_t Reg_addr, uint8_t *Reg_data, uint32_t Length);
// The same, but waiting at most TimeoutMs: for a device that must not hold its task when the bus hangs (#158)
esp_err_t I2C_WriteTimeout(uint8_t Driver_addr, uint8_t Reg_addr, const uint8_t *Reg_data, uint32_t Length, uint32_t TimeoutMs);
esp_err_t I2C_ReadTimeout(uint8_t Driver_addr, uint8_t Reg_addr, uint8_t *Reg_data, uint32_t Length, uint32_t TimeoutMs);