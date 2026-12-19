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
 * Waveshare ESP32-P4-WIFI6-Touch-LCD-4B and ESP32-P4-86-Panel-ETH-2RO (RB_02_DISPLAY_40P4): 4", 720x720 IPS
 * on MIPI-DSI, 2 lanes.
 *
 * Two batches exist, with an ST7703 or a JD9365DA controller: LCD_Init() reads the controller ID.
 * LVGL draws the 480x480 screens, the pixel accelerator (PPA) enlarges them 1.5 times: 720x720.
 * Pins, timing and Waveshare_4B/: Waveshare component waveshare_boards 0.3.9.
 *
 * GPIO32 and GPIO46 drive the relays of the 86 panel (active high): never use them.
 */

#include <stdint.h>
#include "sdkconfig.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_lcd_types.h"
#include "esp_lcd_panel_ops.h"
#include "esp_err.h"
#include "esp_log.h"
#include "lvgl.h"

#ifndef CONFIG_IDF_TARGET_ESP32P4
#error RB_02_DISPLAY_40P4 is an ESP32-P4 board: build it with -DIDF_TARGET=esp32p4
#endif

#define DSI720_PIN_LCD_RST          (GPIO_NUM_27)
#define DSI720_PIN_LCD_BL           (GPIO_NUM_26)   // PWM, active low
#define DSI720_PHY_LDO_CHANNEL      3
#define DSI720_PHY_LDO_MV           2500
#define DSI720_LANE_MBPS            480

#define EXAMPLE_LCD_V_RES           720
#define EXAMPLE_LCD_H_RES           720

#define Backlight_MAX 100

extern esp_lcd_panel_handle_t panel_handle;
extern uint8_t LCD_Backlight;

void LCD_Init(void);
// Enlarge one LVGL stripe (even position and size) into the frame buffer. Returns at once:
// lv_disp_flush_ready() is called when it is done, unless this returns an error.
esp_err_t LCD_FlushEnlarged(const lv_area_t *area, const uint16_t *pixels);
void Backlight_Init(void);
void Set_Backlight(uint8_t Light);  // 0..Backlight_MAX
