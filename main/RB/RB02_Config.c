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
 *
 * Community edition will be free for all builders and personal use as defined by the licensing model
 * Dual licensing for commercial agreement is available
 *
*/

#include "RB02_Config.h"
#include "nvs_flash.h"
#include <lvgl.h>

RB02_Status *rb02Status = NULL;

#if LVGL_VERSION_MAJOR >=9
typedef lv_mem_alloc lv_malloc
#endif


RB02_Status *singletonConfig()
{
    if (rb02Status == NULL)
    {
        rb02Status = lv_mem_alloc(sizeof(RB02_Status));
        if (rb02Status != NULL)
        {
            lv_memset(rb02Status, 0, sizeof(RB02_Status));
        }
    }
    return rb02Status;
}
#ifdef RB_ENABLE_USB_FLARM
#include "esp_timer.h"
// A live FLARM sends $PFLAU every second. Without one for this long the USB link
// is gone: the INOP comes back instead of the targets silently ageing out.
#define RB02_FLARM_LINK_TIMEOUT_MS 5000u
// Milliseconds in 32 bits: written by the USB task, read by the LVGL task, and a
// 32-bit store cannot tear. Unsigned subtraction survives the 49-day wrap.
static volatile uint32_t flarmLastSeenMs = 0;

void RB02_Config_Set_OperativeFlarm(uint8_t operative)
{
    if (operative)
    {
        flarmLastSeenMs = (uint32_t)(esp_timer_get_time() / 1000);
    }
    singletonConfig()->Operative_Flarm = operative;
}

uint8_t RB02_Config_Get_OperativeFlarm(void)
{
    if (singletonConfig()->Operative_Flarm == 0)
    {
        return 0;
    }
    uint32_t nowMs = (uint32_t)(esp_timer_get_time() / 1000);
    return (uint32_t)(nowMs - flarmLastSeenMs) <= RB02_FLARM_LINK_TIMEOUT_MS ? 1 : 0;
}
#endif

#ifdef RB02_ESP_BLUETOOTH

void RB02_Config_Set_OperativeBluetooth(uint8_t operative)
{
    singletonConfig()->Operative_Bluetooth = operative;
}

uint8_t RB02_Config_NVS_Get_BluetoothSettings()
{
    uint8_t ret = 1;
    nvs_handle_t my_handle;
    esp_err_t err = nvs_open(NVS_STORAGE, NVS_READONLY, &my_handle);
    if (err != ESP_OK)
    {
        ret = 0;
    }
    else
    {
        err = nvs_get_u8(my_handle, NVS_KEY_BT_ENABLE, &ret);
        switch (err)
        {
        case ESP_OK:
            break;
        case ESP_ERR_NVS_NOT_FOUND:
            break;
        default:
        }
        nvs_close(my_handle);
    }
    return ret;
}

uint8_t RB02_Config_NVS_Store_BluetoothSettings()
{

    uint8_t ret = 0;
    //
    nvs_handle_t my_handle;
    esp_err_t err = nvs_open(NVS_STORAGE, NVS_READWRITE, &my_handle);
    if (err != ESP_OK)
    {
        return ret;
    }
    else
    {
        // Read
        err = nvs_set_u8(my_handle, NVS_KEY_BT_ENABLE, singletonConfig()->settingsBluetoothEnabled);
        if (err != ESP_OK)
        {
            ret = 0;
        }
        else
        {
            ret = 1;
        }
        nvs_set_u8(my_handle, NVS_KEY_BT_GPS, singletonConfig()->settingsBluetoothGPS);
        nvs_close(my_handle);
    }

    return ret;
}
#endif