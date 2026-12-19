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
 * 06 -> Display with Android 6.25" 7" 8" 10" 10.2"
 *
 * Community edition will be free for all builders and personal use as defined by the licensing model
 * Dual licensing for commercial agreement is available
 *
*/
#pragma once

/**
 * Waveshare ESP32-S3-Touch-LCD-3.5 (RB_02_DISPLAY_35): ST7796 320x480 IPS on 4-wire SPI (SPI2).
 *
 * The screens are drawn on a 480x480 canvas, reduced 3:2 and centred by the LVGL flush (RB_PanelScale.h).
 * CS is tied low and there is no tearing signal. The reset is on the TCA9554, shared with the touch.
 * Pins and init sequence: Waveshare example 02_lvgl_example and the V2 schematic.
 */

#include <stdint.h>
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_lcd_types.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_err.h"
#include "esp_log.h"

#include "esp_lcd_st7796/include/esp_lcd_st7796.h"

#define ST7796_LCD_HOST             SPI2_HOST
#define ST7796_PIN_NUM_LCD_MOSI     (GPIO_NUM_1)
#define ST7796_PIN_NUM_LCD_DC       (GPIO_NUM_3)
#define ST7796_PIN_NUM_LCD_SCLK     (GPIO_NUM_5)
#define ST7796_PIN_NUM_LCD_BL       (GPIO_NUM_6)

// SPI clock: 80 MHz as in the Waveshare examples, 20 ms for the whole image
#ifndef ST7796_PCLK_HZ
#define ST7796_PCLK_HZ              (80 * 1000 * 1000)
#endif
#define ST7796_TRANS_QUEUE_DEPTH    10

#define Backlight_MAX 100

extern esp_lcd_panel_handle_t panel_handle;
extern esp_lcd_panel_io_handle_t lcd_io_handle;
extern uint8_t LCD_Backlight;

void LCD_Init(void);                // Reset panel and touch, bring up the SPI bus and the panel (before Touch_Init)
void Backlight_Init(void);
void Set_Backlight(uint8_t Light);  // 0..Backlight_MAX
