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
 * Waveshare ESP32-S3-Touch-LCD-4 (RB_02_DISPLAY_40): 4" 480x480 square ST7701 RGB565 panel.
 * RGB data and sync pins are the same as the 2.8C; the 3-wire SPI init bus has a real CS (GPIO42), and the
 * panel reset and backlight are on the CH32V003 helper (see EXIO/CH32V003.h).
 */
#pragma once

#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "freertos/task.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_rgb.h"
#include "esp_err.h"
#include "esp_log.h"

#include "TCA9554PWR.h"
#include "LVGL_Driver.h"

/********************* LCD *********************/

// 3-wire SPI used only to send the init sequence. GPIO1/2 are shared with the microSD CMD/CLK: the bus is
// freed after init and CS is held high, so SD traffic never reaches the panel.
#define LCD_MOSI 1
#define LCD_SCLK 2
#define LCD_CS   42

#define EXAMPLE_LCD_V_RES              480
#define EXAMPLE_LCD_H_RES              480
#define EXAMPLE_LCD_BOUNCE_BUFFER_SIZE  (EXAMPLE_LCD_H_RES * 10) ///< Size of bounce buffer for RGB data
// The Waveshare Arduino example runs this panel at 12 MHz; the build machine sets 18/19/20 as for the 2.8C.
#define EXAMPLE_LCD_PIXEL_CLOCK_HZ     (EXAMPLE_LCD_PIXEL_CLOCK_MHZ * 1000 * 1000)
#define EXAMPLE_PIN_NUM_HSYNC          38
#define EXAMPLE_PIN_NUM_VSYNC          39
#define EXAMPLE_PIN_NUM_DE             40
#define EXAMPLE_PIN_NUM_PCLK           41
#define EXAMPLE_PIN_NUM_DATA0          5  // B0
#define EXAMPLE_PIN_NUM_DATA1          45 // B1
#define EXAMPLE_PIN_NUM_DATA2          48 // B2
#define EXAMPLE_PIN_NUM_DATA3          47 // B3
#define EXAMPLE_PIN_NUM_DATA4          21 // B4
#define EXAMPLE_PIN_NUM_DATA5          14 // G0
#define EXAMPLE_PIN_NUM_DATA6          13 // G1
#define EXAMPLE_PIN_NUM_DATA7          12 // G2
#define EXAMPLE_PIN_NUM_DATA8          11 // G3
#define EXAMPLE_PIN_NUM_DATA9          10 // G4
#define EXAMPLE_PIN_NUM_DATA10         9  // G5
#define EXAMPLE_PIN_NUM_DATA11         46 // R0
#define EXAMPLE_PIN_NUM_DATA12         3  // R1
#define EXAMPLE_PIN_NUM_DATA13         8  // R2
#define EXAMPLE_PIN_NUM_DATA14         18 // R3
#define EXAMPLE_PIN_NUM_DATA15         17 // R4
#define EXAMPLE_PIN_NUM_DISP_EN        -1

// RB_40_PANEL_ROTATE_180 (RB02_Defines.h) flips the panel scan direction in the init sequence

#define Backlight_MAX   100

#if CONFIG_EXAMPLE_AVOID_TEAR_EFFECT_WITH_SEM
extern SemaphoreHandle_t sem_vsync_end;
extern SemaphoreHandle_t sem_gui_ready;
#endif

extern esp_lcd_panel_handle_t panel_handle;
extern uint8_t LCD_Backlight;

void LCD_Init(void);

/********************* BackLight *********************/
void Backlight_Init(void);
void Set_Backlight(uint8_t Light);  // 0..Backlight_MAX, sent to the CH32V003 PWM as 0..255
