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
// Waveshare ESP32-S3-Touch-AMOLED-1.75: CO5300 over QSPI. #included from ST7701S.c
#include "CO5300_17.h"
#include "LVGL_Driver.h"

static const char *TAG_LCD = "CO5300";

// Init sequence from the Waveshare BSP (esp32_s3_touch_amoled_1_75.c, known good on hardware)
static const co5300_lcd_init_cmd_t lcd_init_cmds[] = {
    {0xFE, (uint8_t[]){0x20}, 1, 0},
    {0x19, (uint8_t[]){0x10}, 1, 0},
    {0x1C, (uint8_t[]){0xA0}, 1, 0},

    {0xFE, (uint8_t[]){0x00}, 1, 0},
    {0xC4, (uint8_t[]){0x80}, 1, 0},
    {0x3A, (uint8_t[]){0x55}, 1, 0},
    {0x35, (uint8_t[]){0x00}, 1, 0},
    {0x53, (uint8_t[]){0x20}, 1, 0},
    {0x51, (uint8_t[]){0xFF}, 1, 0},
    {0x63, (uint8_t[]){0xFF}, 1, 0},
    {0x2A, (uint8_t[]){0x00, 0x06, 0x01, 0xD7}, 4, 0},
    {0x2B, (uint8_t[]){0x00, 0x00, 0x01, 0xD1}, 4, 600},
    {0x11, NULL, 0, 600},
    {0x29, NULL, 0, 0},
};

esp_lcd_panel_handle_t panel_handle = NULL;
esp_lcd_panel_io_handle_t lcd_io_handle = NULL;
uint8_t LCD_Backlight = 70;

// LVGL 8 display driver, defined in LVGL_Driver.c. Its draw_buf is NULL until LVGL_Init() registers it.
extern lv_disp_drv_t disp_drv;

// Runs in the SPI ISR when a color transfer (one LVGL stripe) has been sent.
// user_ctx is &disp_drv: the panel IO is created before LVGL_Init() registers the display.
static bool co5300_notify_lvgl_flush_ready(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_io_event_data_t *edata, void *user_ctx)
{
    lv_disp_drv_t *drv = (lv_disp_drv_t *)user_ctx;
    if (drv->draw_buf) {
        lv_disp_flush_ready(drv);
    }
    return false;
}

void LCD_Init(void)
{
    ESP_LOGI(TAG_LCD, "Initialize QSPI bus");
    // One color transfer is at most one LVGL stripe
    const spi_bus_config_t buscfg = CO5300_PANEL_BUS_QSPI_CONFIG(CO5300_PIN_NUM_LCD_PCLK,
                                                                 CO5300_PIN_NUM_LCD_DATA0,
                                                                 CO5300_PIN_NUM_LCD_DATA1,
                                                                 CO5300_PIN_NUM_LCD_DATA2,
                                                                 CO5300_PIN_NUM_LCD_DATA3,
                                                                 LVGL_PORT_H_RES * LVGL_PORT_BUFFER_HEIGHT * sizeof(uint16_t));
    ESP_ERROR_CHECK(spi_bus_initialize(CO5300_LCD_HOST, &buscfg, SPI_DMA_CH_AUTO));

    ESP_LOGI(TAG_LCD, "Install panel IO");
    esp_lcd_panel_io_spi_config_t io_config = CO5300_PANEL_IO_QSPI_CONFIG(CO5300_PIN_NUM_LCD_CS,
                                                                          co5300_notify_lvgl_flush_ready,
                                                                          &disp_drv);
    io_config.pclk_hz = CO5300_QSPI_PCLK_HZ;
    io_config.trans_queue_depth = CO5300_TRANS_QUEUE_DEPTH;
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)CO5300_LCD_HOST, &io_config, &lcd_io_handle));

    const co5300_vendor_config_t vendor_config = {
        .init_cmds = lcd_init_cmds,
        .init_cmds_size = sizeof(lcd_init_cmds) / sizeof(lcd_init_cmds[0]),
        .flags = {
            .use_qspi_interface = 1,
        },
    };
    const esp_lcd_panel_dev_config_t panel_config = {
        .reset_gpio_num = CO5300_PIN_NUM_LCD_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = CO5300_LCD_BITS_PER_PIXEL,
        .vendor_config = (void *)&vendor_config,
    };
    ESP_LOGI(TAG_LCD, "Install CO5300 panel driver");
    ESP_ERROR_CHECK(esp_lcd_new_panel_co5300(lcd_io_handle, &panel_config, &panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_set_gap(panel_handle, CO5300_LCD_X_GAP, CO5300_LCD_Y_GAP));
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_handle, true));

    Set_Backlight(LCD_Backlight);      //0~100
}

//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Backlight program: AMOLED brightness through DCS 0x51

void Set_Backlight(uint8_t Light)
{
    if (Light > Backlight_MAX) Light = Backlight_MAX;
    if (lcd_io_handle == NULL) return;

    uint8_t level = (uint8_t)(((uint32_t)Light * 255U) / Backlight_MAX);

    // Once LVGL runs, its task is the other user of the panel IO (flushes): serialize with it.
    // The LVGL mutex is recursive, so callers already holding it (LVGL event handlers) are fine.
    const bool lock = (disp_drv.draw_buf != NULL);
    if (lock && !LVGL_lock(-1)) return;
    esp_err_t err = esp_lcd_panel_io_tx_param(lcd_io_handle, (CO5300_OPCODE_WRITE_CMD << 24) | (CO5300_CMD_BRIGHTNESS << 8), &level, 1);
    if (lock) LVGL_unlock();

    if (err != ESP_OK) {
        ESP_LOGW(TAG_LCD, "Set brightness failed: %s", esp_err_to_name(err));
    }
}
// end Backlight program
