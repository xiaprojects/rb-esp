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
#include "DSI720_40P4.h"
#include <string.h>
#include "LVGL_Driver.h"
#include "driver/ppa.h"
#include "esp_ldo_regulator.h"
#include "esp_lcd_mipi_dsi.h"
#include "esp_lcd_st7703.h"
#include "esp_lcd_jd9365.h"
#include "Waveshare_4B/lcd_panel_probe.c"
#include "Waveshare_4B/jd9365_720_720_init.h"

static const char *TAG_LCD = "DSI720";

esp_lcd_panel_handle_t panel_handle = NULL;

static void *frame_buffer = NULL;
static ppa_client_handle_t ppa_client = NULL;

// LVGL 8 display driver, defined in LVGL_Driver.c
extern lv_disp_drv_t disp_drv;

// Runs in the DMA ISR when one LVGL stripe is in the frame buffer
IRAM_ATTR static bool dsi720_notify_lvgl_flush_ready(ppa_client_handle_t client, ppa_event_data_t *event_data, void *user_ctx)
{
    lv_disp_flush_ready((lv_disp_drv_t *)user_ctx);
    return false;
}

esp_err_t LCD_FlushEnlarged(const lv_area_t *area, const uint16_t *pixels)
{
    const uint32_t width = lv_area_get_width(area);
    const uint32_t height = lv_area_get_height(area);
    const ppa_srm_oper_config_t config = {
        .in = {
            .buffer = pixels,
            .pic_w = width,
            .pic_h = height,
            .block_w = width,
            .block_h = height,
            .srm_cm = PPA_SRM_COLOR_MODE_RGB565,
        },
        .out = {
            .buffer = frame_buffer,
            .buffer_size = EXAMPLE_LCD_H_RES * EXAMPLE_LCD_V_RES * sizeof(uint16_t),
            .pic_w = EXAMPLE_LCD_H_RES,
            .pic_h = EXAMPLE_LCD_V_RES,
            .block_offset_x = area->x1 * 3 / 2,
            .block_offset_y = area->y1 * 3 / 2,
            .srm_cm = PPA_SRM_COLOR_MODE_RGB565,
        },
        .rotation_angle = PPA_SRM_ROTATION_ANGLE_0,
        .scale_x = 1.5f,
        .scale_y = 1.5f,
        .mode = PPA_TRANS_MODE_NON_BLOCKING,
        .user_data = &disp_drv,
    };
    return ppa_do_scale_rotate_mirror(ppa_client, &config);
}

static void dsi720_new_panel(esp_lcd_dsi_bus_handle_t dsi_bus, esp_lcd_panel_io_handle_t io)
{
    // The controller only answers after a reset
    const gpio_config_t reset_gpio = {
        .pin_bit_mask = 1ULL << DSI720_PIN_LCD_RST,
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&reset_gpio));
    gpio_set_level(DSI720_PIN_LCD_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(5));
    gpio_set_level(DSI720_PIN_LCD_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(DSI720_PIN_LCD_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(120));

    waveshare_lcd_panel_kind_t kind = WAVESHARE_LCD_PANEL_UNKNOWN;
    ESP_ERROR_CHECK(waveshare_lcd_panel_probe(io, &kind));

    esp_lcd_dpi_panel_config_t dpi_config = ST7703_720_720_PANEL_60HZ_DPI_CONFIG(LCD_COLOR_PIXEL_FORMAT_RGB565);
    esp_lcd_panel_dev_config_t panel_config = {
        .reset_gpio_num = DSI720_PIN_LCD_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
    };
    if (kind == WAVESHARE_LCD_PANEL_JD9365) {
        ESP_LOGI(TAG_LCD, "Install JD9365DA panel driver");
        dpi_config.dpi_clock_freq_mhz = 240.0f / 7.0f;
        dpi_config.video_timing.hsync_back_porch = 30;
        dpi_config.video_timing.hsync_pulse_width = 24;
        dpi_config.video_timing.hsync_front_porch = 30;
        dpi_config.video_timing.vsync_back_porch = 16;
        dpi_config.video_timing.vsync_pulse_width = 2;
        dpi_config.video_timing.vsync_front_porch = 12;
        jd9365_vendor_config_t vendor_config = {
            .init_cmds = waveshare_jd9365_720_720_init_cmds,
            .init_cmds_size = sizeof(waveshare_jd9365_720_720_init_cmds) / sizeof(waveshare_jd9365_720_720_init_cmds[0]),
            .mipi_config = {
                .dsi_bus = dsi_bus,
                .dpi_config = &dpi_config,
                .lane_num = 2,
            },
        };
        panel_config.vendor_config = &vendor_config;
        ESP_ERROR_CHECK(esp_lcd_new_panel_jd9365(io, &panel_config, &panel_handle));
    } else {
        ESP_LOGI(TAG_LCD, "Install ST7703 panel driver");
        st7703_vendor_config_t vendor_config = {
            .mipi_config = {
                .dsi_bus = dsi_bus,
                .dpi_config = &dpi_config,
            },
            .flags.use_mipi_interface = 1,
        };
        panel_config.vendor_config = &vendor_config;
        ESP_ERROR_CHECK(esp_lcd_new_panel_st7703(io, &panel_config, &panel_handle));
    }
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel_handle));
}

void LCD_Init(void)
{
    // Dark until the first screen is drawn
    Backlight_Init();

    // The MIPI PHY is powered by an LDO of the ESP32-P4. Never released: the panel runs until power off
    static esp_ldo_channel_handle_t phy_power = NULL;
    const esp_ldo_channel_config_t ldo_config = {
        .chan_id = DSI720_PHY_LDO_CHANNEL,
        .voltage_mv = DSI720_PHY_LDO_MV,
    };
    ESP_ERROR_CHECK(esp_ldo_acquire_channel(&ldo_config, &phy_power));

    ESP_LOGI(TAG_LCD, "Initialize MIPI DSI bus");
    esp_lcd_dsi_bus_handle_t dsi_bus = NULL;
    const esp_lcd_dsi_bus_config_t bus_config = {
        .bus_id = 0,
        .num_data_lanes = 2,
        .phy_clk_src = 0,
        .lane_bit_rate_mbps = DSI720_LANE_MBPS,
    };
    ESP_ERROR_CHECK(esp_lcd_new_dsi_bus(&bus_config, &dsi_bus));

    esp_lcd_panel_io_handle_t io = NULL;
    const esp_lcd_dbi_io_config_t dbi_config = {
        .virtual_channel = 0,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_dbi(dsi_bus, &dbi_config, &io));
    dsi720_new_panel(dsi_bus, io);

    // Black until LVGL draws. Drawing the frame buffer onto itself only writes the cache back
    ESP_ERROR_CHECK(esp_lcd_dpi_panel_get_frame_buffer(panel_handle, 1, &frame_buffer));
    memset(frame_buffer, 0, EXAMPLE_LCD_H_RES * EXAMPLE_LCD_V_RES * sizeof(uint16_t));
    ESP_ERROR_CHECK(esp_lcd_panel_draw_bitmap(panel_handle, 0, 0, EXAMPLE_LCD_H_RES, EXAMPLE_LCD_V_RES, frame_buffer));

    const ppa_client_config_t ppa_config = {
        .oper_type = PPA_OPERATION_SRM,
    };
    ESP_ERROR_CHECK(ppa_register_client(&ppa_config, &ppa_client));
    const ppa_event_callbacks_t callbacks = {
        .on_trans_done = dsi720_notify_lvgl_flush_ready,
    };
    ESP_ERROR_CHECK(ppa_client_register_event_callbacks(ppa_client, &callbacks));
}

// Backlight: PWM on GPIO26, the output is inverted because the pin is active low
#define DSI720_BL_DUTY_RES          LEDC_TIMER_10_BIT
#define DSI720_BL_DUTY_MAX          ((1 << 10) - 1)

uint8_t LCD_Backlight = 0;

void Backlight_Init(void)
{
    const ledc_timer_config_t ledc_timer = {
        .duty_resolution = DSI720_BL_DUTY_RES,
        .freq_hz = 5000,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_num = LEDC_TIMER_0,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));

    const ledc_channel_config_t ledc_channel = {
        .channel = LEDC_CHANNEL_0,
        .duty = 0,
        .gpio_num = DSI720_PIN_LCD_BL,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_sel = LEDC_TIMER_0,
        .flags.output_invert = 1,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ledc_channel));
    Set_Backlight(LCD_Backlight);
}

void Set_Backlight(uint8_t Light)
{
    if (Light > Backlight_MAX) Light = Backlight_MAX;
    const uint32_t duty = (uint32_t)Light * DSI720_BL_DUTY_MAX / Backlight_MAX;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}
