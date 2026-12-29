/**
 * This file is part of RB.
 *
 * Copyright (C) 2026 XIAPROJECTS SRL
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
 * RB02_SharedSettings.c
 * See RB02_SharedSettings.h. Host tested (test/host/test_cmd_apply.c).
 */
#include "RB02_SharedSettings.h"
#include "RB02_Config.h"
#include "RB02_DriverFactory.h"
#include "nvs.h"
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

extern uint8_t isKmh;
extern uint16_t degreeStart;
extern uint16_t degreeEnd;
extern uint16_t speedKtStart;
extern uint16_t speedKtEnd;
extern uint16_t speedWhite;
extern uint16_t speedGreen;
extern uint16_t speedYellow;
extern uint16_t speedRed;
extern IMUdata PanelAlignment;

void nvsStorePCal();
void nvsStoreGyroCalibration();
void nvsStoreQNHInches(uint8_t isInches);
void nvsStoreSettingsEnableNMEAOutputChanged(uint8_t value);

static uint16_t *const inUse[RB02_DIAL_VALUES] = {&degreeStart, &degreeEnd, &speedKtStart, &speedKtEnd,
                                                  &speedWhite, &speedGreen, &speedYellow, &speedRed};
static uint16_t next[RB02_DIAL_VALUES];
static bool haveNext = false;

void RB02_Shared_SetSpeedUnit(uint8_t kmh)
{
    if (isKmh == kmh)
        return;
    isKmh = kmh;
    nvsStoreSpeedArc();
}

void RB02_Shared_SetQNHUnit(uint8_t inches)
{
    if (singletonConfig()->qnhIsInInches == inches)
        return;
    singletonConfig()->qnhIsInInches = inches;
    nvsStoreQNHInches(inches);
}

void RB02_Shared_SetAutoQNH(uint8_t on)
{
    singletonConfig()->settingsAutoQNH = on;
    nvs_handle_t h;
    uint8_t stored = on;
    esp_err_t err = nvs_open("storage", NVS_READWRITE, &h);
    if (err == ESP_OK)
    {
        err = nvs_get_u8(h, "autoQNH", &stored);
        nvs_close(h);
    }
    if (err != ESP_OK || stored != on)
        nvsStorePCal();
}

void RB02_Shared_SetNMEAOutput(uint8_t on)
{
    if (singletonConfig()->settingsEnableNMEAOutput == on)
        return;
    singletonConfig()->settingsEnableNMEAOutput = on;
    nvsStoreSettingsEnableNMEAOutputChanged(on);
}

void RB02_Shared_SetPanelAlignment(float roll, float pitch, float yaw)
{
    if (PanelAlignment.x == roll && PanelAlignment.y == pitch && PanelAlignment.z == yaw)
        return;
    PanelAlignment.x = roll;
    PanelAlignment.y = pitch;
    PanelAlignment.z = yaw;
    nvsStoreGyroCalibration();
}

void RB02_SpeedDial_Get(uint16_t dial[RB02_DIAL_VALUES])
{
    for (int k = 0; k < RB02_DIAL_VALUES; k++)
        dial[k] = haveNext ? next[k] : *inUse[k];
}

void RB02_SpeedDial_SetNext(const int16_t dial[RB02_DIAL_VALUES])
{
    uint16_t stored[RB02_DIAL_VALUES], wanted[RB02_DIAL_VALUES];
    RB02_SpeedDial_Get(stored);
    for (int k = 0; k < RB02_DIAL_VALUES; k++)
        wanted[k] = (uint16_t)dial[k];
    if (memcmp(stored, wanted, sizeof(stored)) == 0)
        return;
    memcpy(next, wanted, sizeof(next));
    haveNext = true;
    nvsStoreSpeedArc();
}

void RB02_SpeedDial_FromSliders(const uint16_t dial[RB02_DIAL_VALUES], int moved)
{
    if (!haveNext)
    {
        for (int k = 0; k < RB02_DIAL_VALUES; k++)
            *inUse[k] = dial[k];
    }
    else if (moved >= 0 && moved < RB02_DIAL_VALUES)
    {
        next[moved] = dial[moved];
    }
    nvsStoreSpeedArc();
}

void RB02_SpeedDial_DropNext(void)
{
    haveNext = false;
}

void nvsStoreSpeedArc(void)
{
    static const char *const keys[RB02_DIAL_VALUES] = {"degreeStart", "degreeEnd", "speedKtStart", "speedKtEnd",
                                                       "speedWhite", "speedGreen", "speedYellow", "speedRed"};
    nvs_handle_t my_handle;
    esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
    if (err != ESP_OK)
    {
        printf("Error (%s) opening NVS handle!\n", esp_err_to_name(err));
        return;
    }
    uint16_t dial[RB02_DIAL_VALUES];
    RB02_SpeedDial_Get(dial);
    nvs_set_u8(my_handle, "isKmh", isKmh);
    for (int k = 0; k < RB02_DIAL_VALUES; k++)
        nvs_set_u16(my_handle, keys[k], dial[k]);
    nvs_close(my_handle);
}
