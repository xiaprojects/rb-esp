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
// Waveshare ESP32-S3-Touch-LCD-1.46: SPD2010 over QSPI. #included from ST7701S.c
#include "SPD2010_146.h"
#include "LVGL_Driver.h"
#include "RB_PanelScale76.h"
#include "TCA9554PWR.h"
#include "esp_heap_caps.h"

static const char *TAG_LCD = "SPD2010_146";

esp_lcd_panel_handle_t panel_handle = NULL;
esp_lcd_panel_io_handle_t lcd_io_handle = NULL;

// LVGL 8 display driver, defined in LVGL_Driver.c. Its draw_buf is NULL until LVGL_Init() registers it.
extern lv_disp_drv_t disp_drv;

// Runs in the SPI ISR when a color transfer (one LVGL stripe) has been sent.
// user_ctx is &disp_drv: the panel IO is created before LVGL_Init() registers the display.
static bool spd2010_notify_lvgl_flush_ready(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_io_event_data_t *edata, void *user_ctx)
{
    lv_disp_drv_t *drv = (lv_disp_drv_t *)user_ctx;
    if (drv->draw_buf) {
        lv_disp_flush_ready(drv);
    }
    return false;
}

// The frame memory is random after power on, and LVGL never draws the border around the image
static void SPD2010_ClearPanel(void)
{
    const int lines = 4;
    uint16_t *black = heap_caps_calloc(RB_PANELSCALE76_PANEL * lines, sizeof(uint16_t), MALLOC_CAP_DMA);
    if (black == NULL) {
        ESP_LOGW(TAG_LCD, "No memory to clear the panel");
        return;
    }
    for (int y = 0; y < RB_PANELSCALE76_PANEL; y += lines) {
        ESP_ERROR_CHECK(esp_lcd_panel_draw_bitmap(panel_handle, 0, y, RB_PANELSCALE76_PANEL, y + lines, black));
    }
    // A command is sent after every queued transfer is done: the buffer is free once it returns
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_handle, true));
    heap_caps_free(black);
}

void LCD_Init(void)
{
    // Dark until the first screen is drawn
    Backlight_Init();

    Set_EXIO(TCA9554_146_LCD_RST, false);
    vTaskDelay(pdMS_TO_TICKS(50));
    Set_EXIO(TCA9554_146_LCD_RST, true);
    vTaskDelay(pdMS_TO_TICKS(50));

    ESP_LOGI(TAG_LCD, "Initialize QSPI bus");
    // One color transfer is at most one reduced LVGL stripe
    const spi_bus_config_t buscfg = SPD2010_PANEL_BUS_QSPI_CONFIG(SPD2010_PIN_NUM_LCD_PCLK,
                                                                  SPD2010_PIN_NUM_LCD_DATA0,
                                                                  SPD2010_PIN_NUM_LCD_DATA1,
                                                                  SPD2010_PIN_NUM_LCD_DATA2,
                                                                  SPD2010_PIN_NUM_LCD_DATA3,
                                                                  RB_PANELSCALE76_IMAGE * LVGL_PORT_BUFFER_HEIGHT * sizeof(uint16_t));
    ESP_ERROR_CHECK(spi_bus_initialize(SPD2010_LCD_HOST, &buscfg, SPI_DMA_CH_AUTO));

    ESP_LOGI(TAG_LCD, "Install panel IO");
    esp_lcd_panel_io_spi_config_t io_config = SPD2010_PANEL_IO_QSPI_CONFIG(SPD2010_PIN_NUM_LCD_CS,
                                                                           spd2010_notify_lvgl_flush_ready,
                                                                           &disp_drv);
    io_config.pclk_hz = SPD2010_QSPI_PCLK_HZ;
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)SPD2010_LCD_HOST, &io_config, &lcd_io_handle));

    const spd2010_vendor_config_t vendor_config = {
        .flags = {
            .use_qspi_interface = 1,
        },
    };
    const esp_lcd_panel_dev_config_t panel_config = {
        .reset_gpio_num = GPIO_NUM_NC, // on the TCA9554, released above: the driver adds a software reset
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
        .vendor_config = (void *)&vendor_config,
    };
    ESP_LOGI(TAG_LCD, "Install SPD2010 panel driver");
    ESP_ERROR_CHECK(esp_lcd_new_panel_spd2010(lcd_io_handle, &panel_config, &panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel_handle));
    SPD2010_ClearPanel();
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_handle, true));
}

//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Backlight program: PWM on GPIO5, active high

#define SPD2010_BL_DUTY_RES         LEDC_TIMER_10_BIT
#define SPD2010_BL_DUTY_MAX         ((1 << 10) - 1)

uint8_t LCD_Backlight = 0;

void Backlight_Init(void)
{
    const ledc_timer_config_t ledc_timer = {
        .duty_resolution = SPD2010_BL_DUTY_RES,
        .freq_hz = 20000,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_num = LEDC_TIMER_0,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));

    const ledc_channel_config_t ledc_channel = {
        .channel = LEDC_CHANNEL_0,
        .duty = 0,
        .gpio_num = SPD2010_PIN_NUM_LCD_BL,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_sel = LEDC_TIMER_0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ledc_channel));
    Set_Backlight(LCD_Backlight);      //0~100
}

void Set_Backlight(uint8_t Light)
{
    if (Light > Backlight_MAX) Light = Backlight_MAX;
    const uint32_t duty = (uint32_t)Light * SPD2010_BL_DUTY_MAX / Backlight_MAX;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}
// end Backlight program
