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

#include "CST9217.h"
#include "esp_log.h"
#include "esp_err.h"
#include "RB02_Screen.h"

/* Not "TAG": this file is built in the same translation unit as esp_lcd_touch_cst9217.c */
static const char *TAG_CST9217_INIT = "CST9217_INIT";

esp_lcd_touch_handle_t tp = NULL;

void Touch_Init(void)
{
    esp_lcd_panel_io_handle_t tp_io_handle = NULL;
    /* Legacy I2C driver: scl_speed_hz must stay 0 (bus speed comes from I2C_Init) */
    esp_lcd_panel_io_i2c_config_t tp_io_config = ESP_LCD_TOUCH_IO_I2C_CST9217_CONFIG();
    ESP_LOGI(TAG_CST9217_INIT, "Initialize touch IO (I2C)");
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c((esp_lcd_i2c_bus_handle_t)I2C_MASTER_NUM, &tp_io_config, &tp_io_handle));

    esp_lcd_touch_config_t tp_cfg = {
        /* max is the last valid coordinate: software mirroring computes x_max - x, so 465 maps 0..465 onto 465..0 */
        .x_max = RB_SCREEN_WIDTH - 1,
        .y_max = RB_SCREEN_HEIGHT - 1,
        .rst_gpio_num = I2C_Touch_RST_IO,
        .int_gpio_num = I2C_Touch_INT_IO,
        .levels = {
            .reset = 0,
            .interrupt = 0,
        },
        .flags = {
            .swap_xy = 0,
            .mirror_x = 1,
            .mirror_y = 1,
        },
    };
    ESP_LOGI(TAG_CST9217_INIT, "Initialize touch controller CST9217");
    ESP_ERROR_CHECK(esp_lcd_touch_new_i2c_cst9217(tp_io_handle, &tp_cfg, &tp));
}
