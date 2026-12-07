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
#include "RB02_GUIHelpers.h"
#include <stdio.h>

float nmea_to_decimal(float nmea_coord)
{
    int degrees = (int)(nmea_coord / 100);
    double minutes = nmea_coord - (degrees * 100);
    return degrees + (minutes / 60.0);
}

uint16_t RB02_SuggestedQNH(float GPSAltitudeMeters, int32_t CurrentPressure)
{
    if (GPSAltitudeMeters < 0.001 && GPSAltitudeMeters > -0.001)
    {
        return 1013;
    }
    // Conversion table
    float ftXhPa = 27.5 + (GPSAltitudeMeters / 1500);
    // Altimeter is *100 feet
    int32_t SuggestedQNH = (((GPSAltitudeMeters * 3.28084 * 100.0) / ftXhPa) + CurrentPressure) / 100.0;
    return SuggestedQNH;
}

lv_obj_t *RB02_GUIHelpers_CreateBase(lv_obj_t *parent, const lv_img_dsc_t *backgroundImageName)
{
    lv_obj_t *backgroundImage = lv_img_create(parent);
    lv_img_set_src(backgroundImage, backgroundImageName);
    lv_obj_set_size(backgroundImage, backgroundImageName->header.w, backgroundImageName->header.h);
    // TODO: Migrate to SizeContent
    // lv_obj_set_size(backgroundImage,LV_SIZE_CONTENT,LV_SIZE_CONTENT);
    lv_obj_align(backgroundImage, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_scrollbar_mode(backgroundImage, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_scrollbar_mode(parent, LV_SCROLLBAR_MODE_OFF);
    // 1.1.9 Remove scrolling for Turbolence touch screen
    lv_obj_clear_flag(parent, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_clear_flag(backgroundImage, LV_OBJ_FLAG_CLICKABLE);
    return backgroundImage;
}

uint8_t RB02_CheckfileExists(const char *filename)
{
    uint8_t ret = 0;
    // Test file exists:
    FILE *f = fopen(filename, "r");
    if (f == NULL)
    {
    }
    else
    {
        ret = 1;
        fclose(f);
    }

    return ret;
}

const char *RB_Generate_ModelString(char *buffer, size_t bufferSize)
{
    size_t current = 0;
    memset(buffer, 0, bufferSize);
#ifdef RB_02_DISPLAY_TOUCH
    if (current < bufferSize)
    {
        buffer[current++] = 'T';
    }
#endif
#ifdef RB_ENABLE_MAP
    if (current < bufferSize)
    {
        buffer[current++] = 'M';
    }
#endif
#ifdef VIBRATION_TEST
    if (current < bufferSize)
    {
        buffer[current++] = 'V';
    }
#endif
#ifdef RB_ENABLE_SPD
    if (current < bufferSize)
    {
        buffer[current++] = 'I';
    }
#endif
#ifdef RB_ENABLE_AAT
    if (current < bufferSize)
    {
        buffer[current++] = 'A';
    }
#endif
#ifdef RB_ENABLE_EMS
    if (current < bufferSize)
    {
        buffer[current++] = 'E';
    }
#endif
#ifdef RB_ENABLE_GPS
    if (current < bufferSize)
    {
        buffer[current++] = 'G';
    }
#endif
#ifdef RB_ENABLE_USB_NMEA
    if (current < bufferSize)
    {
        buffer[current++] = 'U';
    }
#endif
#ifdef RB_ENABLE_USB_FLARM
    if (current < bufferSize)
    {
        buffer[current++] = 'F';
    }
#endif
#ifdef RB02_ESP_BLUETOOTH
    if (current < bufferSize)
    {
        buffer[current++] = 'B';
    }
#endif
#ifdef RB_ENABLE_DATALOGGER
    if (current < bufferSize)
    {
        buffer[current++] = 'D';
    }
#endif

    return buffer;
}

uint8_t nmeaChecksum(const char *s)
{
    if (s == NULL)
        return 0;
    const char *p = s;
    if (*p == '$')
        p++;
    uint8_t cs = 0;
    while (*p != '\0' && *p != '*' && *p != '\n' && *p != '\r')
    {
        cs ^= (unsigned char)(*p);
        p++;
    }
    return cs;
}

int32_t RB02_VariometerFeetMin(int32_t variometer)
{
    // 0.01 ft/s * 60 s/min / 100, rounded to nearest (the RB-09 slave stores
    // fpm * 100 / 60, and 500 ft/min must read back as 500, not 499)
    int64_t scaled = (int64_t)variometer * 60;
    return (int32_t)((scaled + (scaled >= 0 ? 50 : -50)) / 100);
}

int16_t RB02_VariometerNeedleAngle(int32_t variometer)
{
    // Face: 1000 ft/min = 90 deg, so 0.9 tenths of a degree per ft/min.
    // +/-2000 ft/min meet at 180 deg; peg short of it so climb and sink stay distinct.
    int64_t angle = ((int64_t)variometer * 60 * 9) / (100 * 10);
    if (angle > RB02_VARIO_NEEDLE_PEG)
        angle = RB02_VARIO_NEEDLE_PEG;
    if (angle < -RB02_VARIO_NEEDLE_PEG)
        angle = -RB02_VARIO_NEEDLE_PEG;
    return (int16_t)angle;
}

int16_t RB02_TurnCoordinatorAngle(float turnRateDps)
{
    // Also catches NaN: an unknown rate leaves the wings level
    if (!(turnRateDps > -RB02_TURN_PEG_DPS))
        turnRateDps = (turnRateDps < 0) ? -RB02_TURN_PEG_DPS : 0;
    if (turnRateDps > RB02_TURN_PEG_DPS)
        turnRateDps = RB02_TURN_PEG_DPS;
    float angle = -turnRateDps * RB02_TURN_STANDARD_RATE_ANGLE / RB02_TURN_STANDARD_RATE_DPS;
    return (int16_t)(angle < 0 ? angle - 0.5f : angle + 0.5f);
}

uint8_t RB02_BarometerPlausible(int32_t pressurePa, int32_t altimeterHundredthsFeet)
{
    if (pressurePa < RB02_BARO_MIN_PA || pressurePa > RB02_BARO_MAX_PA)
        return 0;
    if (altimeterHundredthsFeet < -100000)
        return 0;
    return 1;
}
