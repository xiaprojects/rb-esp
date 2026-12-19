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
#include "FT6336.h"
#include "esp_log.h"
#include "esp_err.h"
#include "RB02_Screen.h"
#include "RB_PanelScale.h"

/* Not "TAG": this file is built in the same translation unit as esp_lcd_touch_ft6336.c */
static const char *TAG_FT6336_INIT = "FT6336_INIT";

esp_lcd_touch_handle_t tp = NULL;

// Glass to LVGL canvas (RB_PanelScale.h). A finger on the black bands is no touch.
static void FT6336_ProcessCoordinates(esp_lcd_touch_handle_t touch, uint16_t *x, uint16_t *y, uint16_t *strength, uint8_t *point_num, uint8_t max_point_num)
{
    uint8_t kept = 0;
    for (uint8_t i = 0; i < *point_num; i++) {
        if (RB_PanelScale_PanelToCanvas(x[i], y[i], &x[kept], &y[kept])) {
            if (strength) {
                strength[kept] = strength[i];
            }
            kept++;
        }
    }
    *point_num = kept;
}

void Touch_Init(void)
{
    esp_lcd_panel_io_handle_t tp_io_handle = NULL;
    /* Legacy I2C driver: scl_speed_hz must stay 0 (bus speed comes from I2C_Init) */
    esp_lcd_panel_io_i2c_config_t tp_io_config = ESP_LCD_TOUCH_IO_I2C_FT6336_CONFIG();
    ESP_LOGI(TAG_FT6336_INIT, "Initialize touch IO (I2C)");
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c((esp_lcd_i2c_bus_handle_t)I2C_MASTER_NUM, &tp_io_config, &tp_io_handle));

    const esp_lcd_touch_config_t tp_cfg = {
        /* Mirroring is done after process_coordinates, on the canvas: max is its last valid coordinate */
        .x_max = RB_SCREEN_WIDTH - 1,
        .y_max = RB_SCREEN_HEIGHT - 1,
        .rst_gpio_num = GPIO_NUM_NC,
        .int_gpio_num = GPIO_NUM_NC,
        .flags = {
            .swap_xy = 0,
            .mirror_x = RB_35_PANEL_ROTATE_180,
            .mirror_y = RB_35_PANEL_ROTATE_180,
        },
        .process_coordinates = FT6336_ProcessCoordinates,
    };
    ESP_LOGI(TAG_FT6336_INIT, "Initialize touch controller FT6336");
    ESP_ERROR_CHECK(esp_lcd_touch_new_i2c_ft6336(tp_io_handle, &tp_cfg, &tp));
}
