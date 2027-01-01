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
#include "PWR_Key.h"
#include "RB02_Defines.h"

#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_146
#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "RB_LongPress.h"
#include "ST7701S.h"

#define PWR_PIN_KEY     GPIO_NUM_6      // low while the button is down
#define PWR_PIN_HOLD    GPIO_NUM_7
#define PWR_OFF_MS      2000

static const char *TAG_PWR = "PWR";

static bool PWR_KeyDown(void)
{
    return gpio_get_level(PWR_PIN_KEY) == 0;
}

void PWR_Init(void)
{
    // Level first, so the pin never drives low
    ESP_ERROR_CHECK(gpio_set_level(PWR_PIN_HOLD, 1));
    const gpio_config_t hold = {
        .pin_bit_mask = 1ULL << PWR_PIN_HOLD,
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&hold));
    const gpio_config_t key = {
        .pin_bit_mask = 1ULL << PWR_PIN_KEY,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&key));
    ESP_LOGI(TAG_PWR, "Battery power held, button %s", PWR_KeyDown() ? "down" : "up");
}

void PWR_Loop(void)
{
    static RB_LongPress key;
    if (!RB_LongPress_Poll(&key, PWR_KeyDown(), (uint32_t)(esp_timer_get_time() / 1000), PWR_OFF_MS))
        return;

    ESP_LOGI(TAG_PWR, "Power off");
    Set_Backlight(0);
    gpio_set_level(PWR_PIN_HOLD, 0);
    // The button itself powers the board: it goes off when released
    while (PWR_KeyDown())
        vTaskDelay(pdMS_TO_TICKS(20));
    vTaskDelay(pdMS_TO_TICKS(1000));
    // Still running: USB powers it, so there is no off. Start again rather than stay dark
    esp_restart();
}
#else
void PWR_Init(void) {}
void PWR_Loop(void) {}
#endif
