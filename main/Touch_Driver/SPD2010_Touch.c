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
#include "SPD2010_Touch.h"
#include "esp_log.h"
#include "esp_err.h"
#include "RB02_Screen.h"
#include "RB_PanelScale76.h"
#include "TCA9554PWR.h"

/* Not "TAG": this file is built in the same translation unit as esp_lcd_touch_spd2010.c */
static const char *TAG_SPD2010_INIT = "SPD2010_TOUCH_INIT";

esp_lcd_touch_handle_t tp = NULL;

// Glass to LVGL canvas (RB_PanelScale76.h). A finger on the black border is no touch.
static void SPD2010_ProcessCoordinates(esp_lcd_touch_handle_t touch, uint16_t *x, uint16_t *y, uint16_t *strength, uint8_t *point_num, uint8_t max_point_num)
{
    uint8_t kept = 0;
    for (uint8_t i = 0; i < *point_num; i++) {
        if (RB_PanelScale76_PanelToCanvas(x[i], y[i], &x[kept], &y[kept])) {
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
    Set_EXIO(TCA9554_146_TP_RST, false);
    vTaskDelay(pdMS_TO_TICKS(50));
    Set_EXIO(TCA9554_146_TP_RST, true);
    vTaskDelay(pdMS_TO_TICKS(50));

    esp_lcd_panel_io_handle_t tp_io_handle = NULL;
    const esp_lcd_panel_io_i2c_config_t tp_io_config = ESP_LCD_TOUCH_IO_I2C_SPD2010_CONFIG();
    ESP_LOGI(TAG_SPD2010_INIT, "Initialize touch IO (I2C)");
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c((esp_lcd_i2c_bus_handle_t)I2C_MASTER_NUM, &tp_io_config, &tp_io_handle));

    const esp_lcd_touch_config_t tp_cfg = {
        .x_max = RB_SCREEN_WIDTH - 1,
        .y_max = RB_SCREEN_HEIGHT - 1,
        .rst_gpio_num = GPIO_NUM_NC,
        .int_gpio_num = GPIO_NUM_NC,
        .process_coordinates = SPD2010_ProcessCoordinates,
    };
    ESP_LOGI(TAG_SPD2010_INIT, "Initialize touch controller SPD2010");
    ESP_ERROR_CHECK(esp_lcd_touch_new_i2c_spd2010(tp_io_handle, &tp_cfg, &tp));
}
