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
 * It takes the place of the TCA9554 of the 2.8C: LCD and touch resets, power rail, buzzer, backlight PWM and
 * battery ADC. Register map from the Waveshare WS_CH32_IO library: a write is [reg, value], a read writes reg
 * and then reads. Direction register: bit = 1 is an output.
 */
#pragma once

#include <stdint.h>
#include "esp_err.h"

#define CH32_I2C_ADDRESS            0x24

#define CH32_REG_DIRECTION          0x02
#define CH32_REG_OUTPUT             0x03
#define CH32_REG_INPUT              0x04
#define CH32_REG_PWM                0x05                    // LCD backlight, 0..255, active low: 0 = full, 255 = off
#define CH32_REG_ADC                0x06                    // battery, 10 bit, 2 bytes little endian
#define CH32_REG_RTC_INT            0x07

#define CH32_PIN_TP_RST             (1 << 1)                // EXIO1, output: GT911 reset
#define CH32_PIN_TP_INT             (1 << 2)                // EXIO2: GT911 INT, low during reset selects 0x5D
#define CH32_PIN_LCD_RST            (1 << 3)                // EXIO3, output: ST7701 reset
#define CH32_PIN_SYS_EN             (1 << 5)                // EXIO5, output: system power rail, must stay high
#define CH32_PIN_BEE_EN             (1 << 6)                // EXIO6, output: buzzer
#define CH32_PIN_RTC_INT            (1 << 7)                // EXIO7, input: PCF85063 INT

// TP_INT is an output only while the touch controller is reset, then it is released to the GT911
#define CH32_DIRECTION_RUN          (CH32_PIN_TP_RST | CH32_PIN_LCD_RST | CH32_PIN_SYS_EN | CH32_PIN_BEE_EN)
#define CH32_DIRECTION_TOUCH_RESET  (CH32_DIRECTION_RUN | CH32_PIN_TP_INT)

esp_err_t CH32_Init(void);                                  // Power rail on, LCD and touch out of reset, buzzer off
esp_err_t CH32_SetOutput(uint8_t mask, uint8_t level);      // Sets the pins in mask to level (0/1), keeps the others
esp_err_t CH32_SetDirection(uint8_t outputs);               // bit = 1 is an output
esp_err_t CH32_SetPWM(uint8_t duty);                        // Backlight duty, 0..255
esp_err_t CH32_ReadADC(uint16_t *raw);                      // Battery ADC, 0..1023
uint8_t CH32_IsReady(void);
