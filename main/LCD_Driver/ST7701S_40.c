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
 * Waveshare ESP32-S3-Touch-LCD-4 (RB_02_DISPLAY_40), built as source text from ST7701S.c.
 * Init sequence and RGB timings: Waveshare ESP32-S3-Touch-LCD-4 Arduino example
 * (Arduino_GFX st7701_type1_init_operations, Arduino_ESP32RGBPanel parameters).
 */
#include "ST7701S.h"
#include "esp_check.h"

static const char *LCD_TAG = "LCD";

// The init bus only carries a few hundred bytes once: keep it slow and safe
#define ST7701S_40_SPI_CLOCK_HZ (10 * 1000 * 1000)
#define ST7701S_40_SPI_HOST     SPI2_HOST

typedef struct
{
    uint8_t cmd;
    uint8_t len;
    uint8_t data[16];
    uint16_t delay_ms;
} ST7701S_40_InitCmd;

static const ST7701S_40_InitCmd ST7701S_40_InitSequence[] = {
    // Command2 BK0
    {0xFF, 5, {0x77, 0x01, 0x00, 0x00, 0x10}, 0},
    {0xC0, 2, {0x3B, 0x00}, 0},
    {0xC1, 2, {0x0D, 0x02}, 0},
    {0xC2, 2, {0x31, 0x05}, 0},
    {0xCD, 1, {0x08}, 0},
#if RB_40_PANEL_ROTATE_180
    {0xC7, 1, {0x04}, 0}, // SDIR: reverse the source (horizontal) scan direction
#endif
    {0xB0, 16, {0x00, 0x11, 0x18, 0x0E, 0x11, 0x06, 0x07, 0x08, 0x07, 0x22, 0x04, 0x12, 0x0F, 0xAA, 0x31, 0x18}, 0}, // Positive gamma
    {0xB1, 16, {0x00, 0x11, 0x19, 0x0E, 0x12, 0x07, 0x08, 0x08, 0x08, 0x22, 0x04, 0x11, 0x11, 0xA9, 0x32, 0x18}, 0}, // Negative gamma
    // Command2 BK1
    {0xFF, 5, {0x77, 0x01, 0x00, 0x00, 0x11}, 0},
    {0xB0, 1, {0x60}, 0}, // Vop = 4.7375 V
    {0xB1, 1, {0x32}, 0}, // VCOM
    {0xB2, 1, {0x07}, 0}, // VGH = 15 V
    {0xB3, 1, {0x80}, 0},
    {0xB5, 1, {0x49}, 0}, // VGL = -10.17 V
    {0xB7, 1, {0x85}, 0},
    {0xB8, 1, {0x21}, 0}, // AVDD = 6.6 V, AVCL = -4.6 V
    {0xC1, 1, {0x78}, 0},
    {0xC2, 1, {0x78}, 0},
    {0xE0, 3, {0x00, 0x1B, 0x02}, 0},
    {0xE1, 11, {0x08, 0xA0, 0x00, 0x00, 0x07, 0xA0, 0x00, 0x00, 0x00, 0x44, 0x44}, 0},
    {0xE2, 12, {0x11, 0x11, 0x44, 0x44, 0xED, 0xA0, 0x00, 0x00, 0xEC, 0xA0, 0x00, 0x00}, 0},
    {0xE3, 4, {0x00, 0x00, 0x11, 0x11}, 0},
    {0xE4, 2, {0x44, 0x44}, 0},
    {0xE5, 16, {0x0A, 0xE9, 0xD8, 0xA0, 0x0C, 0xEB, 0xD8, 0xA0, 0x0E, 0xED, 0xD8, 0xA0, 0x10, 0xEF, 0xD8, 0xA0}, 0},
    {0xE6, 4, {0x00, 0x00, 0x11, 0x11}, 0},
    {0xE7, 2, {0x44, 0x44}, 0},
    {0xE8, 16, {0x09, 0xE8, 0xD8, 0xA0, 0x0B, 0xEA, 0xD8, 0xA0, 0x0D, 0xEC, 0xD8, 0xA0, 0x0F, 0xEE, 0xD8, 0xA0}, 0},
    {0xEB, 7, {0x02, 0x00, 0xE4, 0xE4, 0x88, 0x00, 0x40}, 0},
    {0xEC, 2, {0x3C, 0x00}, 0},
    {0xED, 16, {0xAB, 0x89, 0x76, 0x54, 0x02, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x20, 0x45, 0x67, 0x98, 0xBA}, 0},
    // Command2 BK3: VAP & VAN
    {0xFF, 5, {0x77, 0x01, 0x00, 0x00, 0x13}, 0},
    {0xE5, 1, {0xE4}, 0},
    // Back to Command1
    {0xFF, 5, {0x77, 0x01, 0x00, 0x00, 0x00}, 0},
#if RB_40_PANEL_ROTATE_180
    {0x36, 1, {0x10}, 0}, // MADCTL ML: reverse the gate (vertical) scan direction
#endif
    {0x21, 0, {0}, 0},    // Display inversion on (IPS)
    {0x3A, 1, {0x60}, 0}, // Interface pixel format as in the Waveshare example
    {0x11, 0, {0}, 120},  // Sleep out
    {0x29, 0, {0}, 0},    // Display on
};

// 3-wire SPI, 9 bit: the first bit is D/C (0 command, 1 data), sent as the 1-bit command phase
static void ST7701S_40_Write(spi_device_handle_t spi, uint8_t dc, uint8_t value)
{
    spi_transaction_t spi_tran = {
        .rxlength = 0,
        .length = 0,
        .cmd = dc,
        .addr = value,
    };
    spi_device_transmit(spi, &spi_tran);
}

static esp_err_t ST7701S_40_SendInitSequence(void)
{
    spi_bus_config_t bus_config = {
        .miso_io_num = -1,
        .mosi_io_num = LCD_MOSI,
        .sclk_io_num = LCD_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = SOC_SPI_MAXIMUM_BUFFER_SIZE,
    };
    ESP_RETURN_ON_ERROR(spi_bus_initialize(ST7701S_40_SPI_HOST, &bus_config, SPI_DMA_CH_AUTO), LCD_TAG, "SPI bus init failed");

    spi_device_interface_config_t dev_config = {
        .command_bits = 1,
        .address_bits = 8,
        .clock_speed_hz = ST7701S_40_SPI_CLOCK_HZ,
        .mode = 0,
        .spics_io_num = LCD_CS,
        .queue_size = 1,
    };
    spi_device_handle_t spi = NULL;
    esp_err_t ret = spi_bus_add_device(ST7701S_40_SPI_HOST, &dev_config, &spi);
    if (ret != ESP_OK)
    {
        spi_bus_free(ST7701S_40_SPI_HOST);
        ESP_LOGE(LCD_TAG, "SPI device add failed");
        return ret;
    }

    for (size_t i = 0; i < sizeof(ST7701S_40_InitSequence) / sizeof(ST7701S_40_InitSequence[0]); i++)
    {
        const ST7701S_40_InitCmd *c = &ST7701S_40_InitSequence[i];
        ST7701S_40_Write(spi, 0, c->cmd);
        for (uint8_t d = 0; d < c->len; d++)
        {
            ST7701S_40_Write(spi, 1, c->data[d]);
        }
        if (c->delay_ms)
        {
            vTaskDelay(pdMS_TO_TICKS(c->delay_ms));
        }
    }

    // GPIO1/2 become the microSD CMD/CLK: release the bus and keep the panel deselected for good
    spi_bus_remove_device(spi);
    spi_bus_free(ST7701S_40_SPI_HOST);
    gpio_config_t cs_config = {
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = 1ULL << LCD_CS,
    };
    gpio_config(&cs_config);
    gpio_set_level(LCD_CS, 1);
    return ESP_OK;
}

static void ST7701S_40_Reset(void)
{
    CH32_SetOutput(CH32_PIN_LCD_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    CH32_SetOutput(CH32_PIN_LCD_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(120));
}

#if CONFIG_EXAMPLE_AVOID_TEAR_EFFECT_WITH_SEM
SemaphoreHandle_t sem_vsync_end;
SemaphoreHandle_t sem_gui_ready;
#endif

// VSYNC event callback function
IRAM_ATTR static bool rgb_lcd_on_vsync_event(esp_lcd_panel_handle_t panel, const esp_lcd_rgb_panel_event_data_t *edata, void *user_ctx)
{
    return LVGL_notify_rgb_vsync();
}

esp_lcd_panel_handle_t panel_handle = NULL;
void LCD_Init(void)
{
    /********************* LCD *********************/
    if (!CH32_IsReady())
    {
        ESP_LOGE(LCD_TAG, "CH32V003 not ready: the panel has no power and no reset");
    }
    ST7701S_40_Reset();
    ESP_ERROR_CHECK(ST7701S_40_SendInitSequence());

#if CONFIG_EXAMPLE_AVOID_TEAR_EFFECT_WITH_SEM
    ESP_LOGI(LCD_TAG, "Create semaphores");
    sem_vsync_end = xSemaphoreCreateBinary();
    assert(sem_vsync_end);
    sem_gui_ready = xSemaphoreCreateBinary();
    assert(sem_gui_ready);
#endif

    /********************* RGB LCD panel driver *********************/
    ESP_LOGI(LCD_TAG, "Install RGB LCD panel driver");
    esp_lcd_rgb_panel_config_t panel_config = {
        .data_width = 16,     // RGB565 in parallel mode, thus 16bit in width
        .bits_per_pixel = 16, // Number of bits per pixel (color depth)
        .sram_trans_align = 4,
        .psram_trans_align = 64,
        .num_fbs = LVGL_PORT_LCD_RGB_BUFFER_NUMS,
        .bounce_buffer_size_px = EXAMPLE_LCD_BOUNCE_BUFFER_SIZE,

        .clk_src = LCD_CLK_SRC_DEFAULT,
        .disp_gpio_num = EXAMPLE_PIN_NUM_DISP_EN,
        .pclk_gpio_num = EXAMPLE_PIN_NUM_PCLK,
        .vsync_gpio_num = EXAMPLE_PIN_NUM_VSYNC,
        .hsync_gpio_num = EXAMPLE_PIN_NUM_HSYNC,
        .de_gpio_num = EXAMPLE_PIN_NUM_DE,
        .data_gpio_nums = {
            EXAMPLE_PIN_NUM_DATA0,
            EXAMPLE_PIN_NUM_DATA1,
            EXAMPLE_PIN_NUM_DATA2,
            EXAMPLE_PIN_NUM_DATA3,
            EXAMPLE_PIN_NUM_DATA4,
            EXAMPLE_PIN_NUM_DATA5,
            EXAMPLE_PIN_NUM_DATA6,
            EXAMPLE_PIN_NUM_DATA7,
            EXAMPLE_PIN_NUM_DATA8,
            EXAMPLE_PIN_NUM_DATA9,
            EXAMPLE_PIN_NUM_DATA10,
            EXAMPLE_PIN_NUM_DATA11,
            EXAMPLE_PIN_NUM_DATA12,
            EXAMPLE_PIN_NUM_DATA13,
            EXAMPLE_PIN_NUM_DATA14,
            EXAMPLE_PIN_NUM_DATA15,
        },
        // Waveshare: hsync and vsync polarity 1 (idle high, the esp_lcd default), pclk on the rising edge
        .timings = {
            .pclk_hz = EXAMPLE_LCD_PIXEL_CLOCK_HZ,
            .h_res = EXAMPLE_LCD_H_RES,
            .v_res = EXAMPLE_LCD_V_RES,
            .hsync_back_porch = 50,
            .hsync_front_porch = 10,
            .hsync_pulse_width = 8,
            .vsync_back_porch = 20,
            .vsync_front_porch = 10,
            .vsync_pulse_width = 8,
            .flags.pclk_active_neg = false,
        },
        .flags.fb_in_psram = true, // allocate frame buffer in PSRAM
    };
    ESP_ERROR_CHECK(esp_lcd_new_rgb_panel(&panel_config, &panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel_handle));

    ESP_LOGI(LCD_TAG, "Register event callbacks");
    esp_lcd_rgb_panel_event_callbacks_t cbs = {
#if EXAMPLE_LCD_BOUNCE_BUFFER_SIZE > 0
        .on_bounce_frame_finish = rgb_lcd_on_vsync_event, // Callback for bounce frame finish
#else
        .on_vsync = rgb_lcd_on_vsync_event, // Callback for vertical sync
#endif
    };
    ESP_ERROR_CHECK(esp_lcd_rgb_panel_register_event_callbacks(panel_handle, &cbs, NULL));

    Backlight_Init();
}

//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Backlight: CH32V003 PWM register, 0..255, active low (measured: 0 and 26 lit, 255 dark).
// GPIO6 is the CAN TX on this board: no LEDC here.

uint8_t LCD_Backlight = 0;
void Backlight_Init(void)
{
    Set_Backlight(LCD_Backlight); // 0~100
}
void Set_Backlight(uint8_t Light)
{
    if (Light > Backlight_MAX)
        Light = Backlight_MAX;
    uint8_t duty = (uint8_t)(((uint16_t)Light * 255 + Backlight_MAX / 2) / Backlight_MAX);
    CH32_SetPWM(255 - duty);
}
