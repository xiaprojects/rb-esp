#pragma once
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

/**
 * Waveshare ESP32-S3-Touch-AMOLED-1.75: CO5300 466x466 AMOLED on QSPI (SPI2).
 *
 * Panel only: no touch, no LVGL setup (see LVGL_Driver). The transfer-done callback of the
 * panel IO signals lv_disp_flush_ready() on `disp_drv` (LVGL_Driver.c).
 */

#include <stdint.h>
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_lcd_types.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_err.h"
#include "esp_log.h"

#include "esp_lcd_co5300/include/esp_lcd_co5300.h"

#define CO5300_LCD_HOST             SPI2_HOST
#define CO5300_PIN_NUM_LCD_CS       (GPIO_NUM_12)
#define CO5300_PIN_NUM_LCD_PCLK     (GPIO_NUM_38)
#define CO5300_PIN_NUM_LCD_DATA0    (GPIO_NUM_4)
#define CO5300_PIN_NUM_LCD_DATA1    (GPIO_NUM_5)
#define CO5300_PIN_NUM_LCD_DATA2    (GPIO_NUM_6)
#define CO5300_PIN_NUM_LCD_DATA3    (GPIO_NUM_7)
#define CO5300_PIN_NUM_LCD_RST      (GPIO_NUM_39)

// Native panel resolution and the column offset of the visible area in the CO5300 frame memory
#define CO5300_LCD_H_RES            466
#define CO5300_LCD_V_RES            466
#define CO5300_LCD_X_GAP            6
#define CO5300_LCD_Y_GAP            0
#define CO5300_LCD_BITS_PER_PIXEL   16

// QSPI clock. 40 MHz is the CO5300 driver / Waveshare BSP default (known good); tune here
#ifndef CO5300_QSPI_PCLK_HZ
#define CO5300_QSPI_PCLK_HZ         (40 * 1000 * 1000)
#endif
#define CO5300_TRANS_QUEUE_DEPTH    10

// Brightness is a DCS command (0x51) on the QSPI write-command opcode (0x02), no backlight GPIO
#define CO5300_OPCODE_WRITE_CMD     (0x02)
#define CO5300_CMD_BRIGHTNESS       (0x51)

#define Backlight_MAX 100

extern esp_lcd_panel_handle_t panel_handle;
extern esp_lcd_panel_io_handle_t lcd_io_handle;
extern uint8_t LCD_Backlight;

void LCD_Init(void);                // Bring up the QSPI bus and the CO5300 panel (call before LVGL_Init)
void Set_Backlight(uint8_t Light);  // 0..Backlight_MAX, sent to the panel as DCS 0x51 0..255
