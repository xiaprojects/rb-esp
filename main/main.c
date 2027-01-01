/**
 * This file is part of RB.
 *
 * Copyright (C) 2024 XIAPROJECTS SRL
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
 * 08 -> Voice Recognition Box with LLM and Natural speaking and Voice Recorder
 * 09 -> Display with Slave device for RB-01, RB-02, RB-03, RB-04, RB-05, RB-06, RB-07 and RB-08
 * Cloud -> Cloud services for RB devices, including flight data recording, flight data analysis, flight sharing and more
 *
 * Community edition will be free for all builders and personal use as defined by the licensing model
 * Dual licensing for commercial agreement is available
 *
 * More about in https://www.rbavionics.com and Discord community
*/

#include <stdio.h>
#include <string.h>
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_system.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "RB/RB02_Defines.h"
#include "TCA9554PWR.h"
#include "RB02_DriverFactory.h"
#include "ST7701S.h"

#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_146
// ESP32-S3-Touch-LCD-1.46
#ifdef RB_02_DISPLAY_TOUCH
#include "SPD2010_Touch.h"
#endif
#endif
#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_17
// ESP32-S3-Touch-AMOLED-1.75
#ifdef RB_02_DISPLAY_TOUCH
// TODO: we shall remove the compilation of the C file
#include "CST9217.h"
#endif
#endif
#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_28
// ESP32-S3-2.8C
#ifdef RB_02_DISPLAY_TOUCH
// TODO: we shall remove the compilation of the C file
#include "GT911.h"
#endif
#endif
#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_21
// ESP32-S3-2.1C
#include "CST820.h"
#endif
#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_40
// ESP32-S3-Touch-LCD-4
#ifdef RB_02_DISPLAY_TOUCH
#include "GT911.h"
#endif
#endif
#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_40P4
// ESP32-P4-WIFI6-Touch-LCD-4B
#ifdef RB_02_DISPLAY_TOUCH
#include "GT911.h"
#endif
#endif
#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_35
// ESP32-S3-Touch-LCD-3.5
#ifdef RB_02_DISPLAY_TOUCH
#include "FT6336.h"
#endif
#endif
#include "SD_MMC.h"
#include "LVGL_Driver.h"
#include "lvgl.h"
#include "demos/lv_demos.h"
#include "Buzzer.h"
#include "PWR_Key.h"
#include "BAT_Driver.h"
#include "nvs_flash.h"
#include "BAT_Driver.h"
#include "driver/uart.h"
#ifdef RB02_ESP_BLUETOOTH
#include "RB05_ESP_Bluetooth.h"
#endif

// 1.1.9
extern uint8_t DriverLoopMilliseconds;

extern uint8_t workflow; // When sensor is ready (After Calibration)
void Driver_Attitude_Loop(void) ;
void Driver_Barometer_Loop(void) ;

// To be moved into DriverFactory
void Driver_Loop(void *parameter)
{
    int loopThreshold = 10; // Delay the polling of certain sensors
    while (1)
    {
        PWR_Loop();
        // TODO: optimise the code
        Driver_Attitude_Loop();
        // Delay the polling of certain sensors
        if (loopThreshold == 0)
        {
            RTC_Loop();
            // 1.1.17 Improving BMP Read, by default the loop is 20Hz and read at 1Hz
            loopThreshold = 1000 / (10 + DriverLoopMilliseconds);
            // When sensor is ready (After Calibration)
            if (workflow > 100)
            {
                BAT_Get_Volts();
                Driver_Barometer_Loop();
            }
        }
        loopThreshold--;
        vTaskDelay(pdMS_TO_TICKS(10 + DriverLoopMilliseconds));
    }
    vTaskDelete(NULL);
}

uint8_t RB02_Config_NVS_Get_BluetoothSettings();
#ifdef RB_DISPLAY_DEBUG
// Due to Black Screen problem we are going to investigate the I2C: the PWM may not be ready yet. No issues found, we keep this code as debugging procedure.
void i2c_scan(void) {
    static const char *TAG = "i2c";
    ESP_LOGI(TAG, "I2C scan start");
    i2c_cmd_handle_t cmd;
    esp_err_t ret;
    for (uint8_t addr = 1; addr < 127; addr++) {
        cmd = i2c_cmd_link_create();
        i2c_master_start(cmd);
        i2c_master_write_byte(cmd, (addr << 1) | I2C_MASTER_WRITE, true);
        i2c_master_stop(cmd);
        ret = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, 50 / portTICK_PERIOD_MS);
        i2c_cmd_link_delete(cmd);

        if (ret == ESP_OK) {
            ESP_LOGI(TAG, "Found device at 0x%02X", addr);
        }
    }
    ESP_LOGI(TAG, "I2C scan done");
}
#endif

void DriverFactory_Init(void);

void Driver_Init(void)
{
    PWR_Init();
    Flash_Searching();
    I2C_Init();
#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_40
    // LCD-4: the CH32V003 owns the power rail and every reset: bring it up before any other I2C device
    EXIO_Init();
#endif
    // 1.75 AMOLED: the battery is read from the AXP2101 over I2C
    BAT_Init();
    DriverFactory_Init();
#ifdef RB_DISPLAY_DEBUG
    i2c_scan();
    vTaskDelay(pdMS_TO_TICKS(100));
#endif

#ifdef RB_ENABLE_PCF85063
    PCF85063_Init();
#else

#endif
#if RB_02_DISPLAY_SIZE != RB_02_DISPLAY_40
    EXIO_Init(); // Example Initialize EXIO
#endif
/*
    // Keep the LCD under reset after Expander has being init
    vTaskDelay(pdMS_TO_TICKS(100));
    // Black screen issue keep under reset the panel
    Set_EXIO(TCA9554_EXIO1, false);
    Set_EXIO(TCA9554_EXIO2, false);
    vTaskDelay(pdMS_TO_TICKS(1000));
*/
#ifdef RB02_ESP_BLUETOOTH
    //if (RB02_Config_NVS_Get_BluetoothSettings() != 0)
    {
        RB02_BluetoothLowEnergy_Init();
    }
#endif
    xTaskCreatePinnedToCore(
        Driver_Loop,
        "Other Driver task",
        4096,
        NULL,
        3,
        NULL,
        0);
}

#if defined(RB_DISPLAY_DEBUG) ||  defined(RB_TOUCH_DEBUG)
    lv_obj_t *RB_Touch_Debug_Label = NULL;
void RB_Debug_Update_Label(int x,int y,int c)
{
    char buf[32];
    snprintf(buf, sizeof(buf), "%d,%d,%d", x, y, c);
    lv_label_set_text(RB_Touch_Debug_Label, buf);
}
#endif

#if defined(RB_ENABLE_USB_FLARM) ||  defined(RB_ENABLE_USB_NMEA)||  defined(RB_ENABLE_EMS) ||  defined(RB_ENABLE_SLAVE_DEVICE) || defined(RB_ENABLE_CMD)
// USB Console input thread for FLARM and NMEA parsing, and for the $RBCMD of every build
#include "RB_Usb.c"
#endif

#ifdef RB_ENABLE_USB_HOST
#include "RB_UsbHost.h"
#if defined(RB_ENABLE_USB_NMEA) || defined(RB_ENABLE_USB_FLARM) || defined(RB_ENABLE_EMS) || defined(RB_ENABLE_SLAVE_DEVICE)
#error RB_ENABLE_USB_HOST: this image takes its data from a computer on the same USB port
#endif
#endif

void RB02_Main();
void Set_Backlight(uint8_t Light);
void app_main(void)
{
    // Initialize NVS.
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    Driver_Init();

#if defined(RB_ENABLE_USB_FLARM) ||  defined(RB_ENABLE_USB_NMEA)||  defined(RB_ENABLE_EMS) ||  defined(RB_ENABLE_SLAVE_DEVICE) || defined(RB_ENABLE_CMD)
    setvbuf(stdin, NULL, _IONBF, 0);
    // Create USB Console input thread
    xTaskCreatePinnedToCore(
        usb_console_input_thread,
        "USB Console Task",
        4096,
        NULL,
        5,
        NULL,
        1);
#endif
#ifdef RB_ENABLE_UART
    // 1.0.9
    // Install the UART Driver as soon as possible
    // #176 256 bytes are 22 ms at 115200: less than one turn of the main loop
    uart_driver_install(UART_N, 2048, 0, 0, NULL, 0);
    // Set PIN for Waveshare 2.8" Round based on Wiki Schematics
    uart_set_pin(UART_N, UART_PIN_NO_CHANGE, RXD_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
#endif

    LCD_Init();
// 1.1.23 Add non touch unified official support
#ifdef RB_02_DISPLAY_TOUCH
    Touch_Init();
#endif
    SD_Init();
    LVGL_Init(panel_handle, tp);
    /********************* Demo *********************/
    if (LVGL_lock(-1)) {

#if defined(RB_DISPLAY_DEBUG) ||  defined(RB_TOUCH_DEBUG)
    const int DisplayDebugTrue = true;
#else
    const int DisplayDebugTrue = false;
#endif
    if (DisplayDebugTrue) // Display test minimal routine
    {

#if defined(RB_DISPLAY_DEBUG) ||  defined(RB_TOUCH_DEBUG)
        Set_Backlight(100);
        lv_obj_set_style_bg_color(lv_scr_act(), lv_color_make(255, 0, 0), 0);

        lv_obj_t *VersionLabel = lv_label_create(lv_scr_act());
        lv_obj_set_size(VersionLabel, 480, 150);
        lv_obj_align(VersionLabel, LV_ALIGN_CENTER, 0, 0);
        lv_obj_set_style_text_font(VersionLabel, &lv_font_montserrat_48, 0);
        lv_obj_set_style_text_align(VersionLabel, LV_TEXT_ALIGN_CENTER, 0);
        lv_label_set_text(VersionLabel, "TOUCH THE SCREEN");
        lv_obj_set_style_text_color(VersionLabel, lv_color_white(), LV_PART_MAIN | LV_STATE_DEFAULT);

    RB_Touch_Debug_Label = VersionLabel;
#endif

    }
    else
    {
        RB02_Main();
    }

#ifdef RB_DISPLAY_DEBUG
    i2c_scan();
    vTaskDelay(pdMS_TO_TICKS(100));
#endif
        LVGL_unlock();
    }
#ifdef RB_ENABLE_USB_HOST
    // Last: whatever happens on the USB port, the instruments are already there
    RB_UsbHost_Start();
#endif
}
