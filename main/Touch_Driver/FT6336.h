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

/*
 * Touch for Waveshare ESP32-S3-Touch-LCD-3.5 (RB_02_DISPLAY_35): FT6336 @0x38 on the legacy I2C port
 * I2C_MASTER_NUM. Its reset is the LCD reset and its interrupt goes to the TCA9554 (EXIO2), so it is polled.
 * I2C_Init() and LCD_Init() must run before Touch_Init().
 */

#include "driver/gpio.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_touch/esp_lcd_touch.h"
#include "esp_lcd_touch_ft6336/esp_lcd_touch_ft6336.h"

#include "I2C_Driver.h"

extern esp_lcd_touch_handle_t tp;

void Touch_Init(void);
