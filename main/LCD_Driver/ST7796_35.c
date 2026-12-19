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
// Waveshare ESP32-S3-Touch-LCD-3.5: ST7796 over SPI. #included from ST7701S.c
#include "ST7796_35.h"
#include "LVGL_Driver.h"
#include "RB_PanelScale.h"
#include "TCA9554PWR.h"
#include "esp_heap_caps.h"

static const char *TAG_LCD = "ST7796";

esp_lcd_panel_handle_t panel_handle = NULL;
esp_lcd_panel_io_handle_t lcd_io_handle = NULL;

// LVGL 8 display driver, defined in LVGL_Driver.c. Its draw_buf is NULL until LVGL_Init() registers it.
extern lv_disp_drv_t disp_drv;

// Runs in the SPI ISR when a color transfer (one LVGL stripe) has been sent.
// user_ctx is &disp_drv: the panel IO is created before LVGL_Init() registers the display.
static bool st7796_notify_lvgl_flush_ready(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_io_event_data_t *edata, void *user_ctx)
{
    lv_disp_drv_t *drv = (lv_disp_drv_t *)user_ctx;
    if (drv->draw_buf) {
        lv_disp_flush_ready(drv);
    }
    return false;
}

// The frame memory is random after power on, and LVGL never draws the bands above and below the image
static void ST7796_ClearPanel(void)
{
    const int lines = 20;
    uint16_t *black = heap_caps_calloc(RB_PANELSCALE_PANEL_WIDTH * lines, sizeof(uint16_t), MALLOC_CAP_DMA);
    if (black == NULL) {
        ESP_LOGW(TAG_LCD, "No memory to clear the panel");
        return;
    }
    for (int y = 0; y < RB_PANELSCALE_PANEL_HEIGHT; y += lines) {
        ESP_ERROR_CHECK(esp_lcd_panel_draw_bitmap(panel_handle, 0, y, RB_PANELSCALE_PANEL_WIDTH, y + lines, black));
    }
    // A command is sent after every queued transfer is done: the buffer is free once it returns
    ESP_ERROR_CHECK(esp_lcd_panel_io_tx_param(lcd_io_handle, 0x00 /* NOP */, NULL, 0));
    heap_caps_free(black);
}

void LCD_Init(void)
{
    // Dark until the first screen is drawn
    Backlight_Init();

    // LCD_RST resets the ST7796 and the FT6336 together
    Set_EXIO(TCA9554_35_LCD_RST, false);
    vTaskDelay(pdMS_TO_TICKS(100));
    Set_EXIO(TCA9554_35_LCD_RST, true);
    vTaskDelay(pdMS_TO_TICKS(100));

    ESP_LOGI(TAG_LCD, "Initialize SPI bus");
    // One color transfer is at most one LVGL stripe
    const spi_bus_config_t buscfg = ST7796_PANEL_BUS_SPI_CONFIG(ST7796_PIN_NUM_LCD_SCLK,
                                                                ST7796_PIN_NUM_LCD_MOSI,
                                                                RB_PANELSCALE_IMAGE * LVGL_PORT_BUFFER_HEIGHT * sizeof(uint16_t));
    ESP_ERROR_CHECK(spi_bus_initialize(ST7796_LCD_HOST, &buscfg, SPI_DMA_CH_AUTO));

    ESP_LOGI(TAG_LCD, "Install panel IO");
    const esp_lcd_panel_io_spi_config_t io_config = {
        .cs_gpio_num = GPIO_NUM_NC,
        .dc_gpio_num = ST7796_PIN_NUM_LCD_DC,
        .spi_mode = 0,
        .pclk_hz = ST7796_PCLK_HZ,
        .trans_queue_depth = ST7796_TRANS_QUEUE_DEPTH,
        .on_color_trans_done = st7796_notify_lvgl_flush_ready,
        .user_ctx = &disp_drv,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)ST7796_LCD_HOST, &io_config, &lcd_io_handle));

    const esp_lcd_panel_dev_config_t panel_config = {
        .reset_gpio_num = GPIO_NUM_NC, // on the TCA9554, released above: the driver adds a software reset
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_BGR,
        .bits_per_pixel = 16,
    };
    ESP_LOGI(TAG_LCD, "Install ST7796 panel driver");
    ESP_ERROR_CHECK(esp_lcd_new_panel_st7796(lcd_io_handle, &panel_config, &panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel_handle, true));
#if RB_35_PANEL_ROTATE_180
    ESP_ERROR_CHECK(esp_lcd_panel_mirror(panel_handle, false, true));
#else
    ESP_ERROR_CHECK(esp_lcd_panel_mirror(panel_handle, true, false));
#endif
    ST7796_ClearPanel();
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_handle, true));
}

//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Backlight program: PWM on GPIO6, active high

#define ST7796_BL_DUTY_RES          LEDC_TIMER_13_BIT
#define ST7796_BL_DUTY_MAX          ((1 << 13) - 1)

uint8_t LCD_Backlight = 0;

void Backlight_Init(void)
{
    const ledc_timer_config_t ledc_timer = {
        .duty_resolution = ST7796_BL_DUTY_RES,
        .freq_hz = 5000,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_num = LEDC_TIMER_0,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));

    const ledc_channel_config_t ledc_channel = {
        .channel = LEDC_CHANNEL_0,
        .duty = 0,
        .gpio_num = ST7796_PIN_NUM_LCD_BL,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_sel = LEDC_TIMER_0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ledc_channel));
    Set_Backlight(LCD_Backlight);      //0~100
}

void Set_Backlight(uint8_t Light)
{
    if (Light > Backlight_MAX) Light = Backlight_MAX;
    const uint32_t duty = (uint32_t)Light * ST7796_BL_DUTY_MAX / Backlight_MAX;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}
// end Backlight program
