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
#include "RB02_Navigator.h"
#include <stdio.h>
#include <math.h>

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
    // 1.7.3 The inverse of RB02_PressureAltitude(): the QNH that makes the
    // altimeter read the GPS altitude, not the former linear ft/hPa table
    float base = 1.0f - GPSAltitudeMeters * 3.28084f / RB02_ISA_FEET;
    if (!(base > 0) || CurrentPressure <= 0)
    {
        return 1013;
    }
    float SuggestedQNH = CurrentPressure / 100.0f / powf(base, 1.0f / RB02_ISA_EXPONENT);
    // Also catches NaN, and anything a uint16_t cannot hold
    if (!(SuggestedQNH > 0 && SuggestedQNH < 65535))
    {
        return 1013;
    }
    return (uint16_t)(SuggestedQNH + 0.5f);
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

float RB02_PressureAltitude(float pressurePa, float qnhHpa)
{
    // Also catches NaN
    if (!(pressurePa > 0) || !(qnhHpa > 0))
        return NAN;
    return RB02_ISA_FEET * 100.0f * (1.0f - powf(pressurePa / (qnhHpa * 100.0f), RB02_ISA_EXPONENT));
}

uint8_t RB02_BarometerAltitude(float pressurePa, float qnhHpa, int32_t *altimeter)
{
    // The pressure range first, so neither cast below sees NaN or an
    // out-of-range float. Inside it the altitude is finite for any positive
    // QNH: the BMP280 floor of 300 hPa is 30,000 ft at QNH 1013.
    if (!(pressurePa >= RB02_BARO_MIN_PA && pressurePa <= RB02_BARO_MAX_PA))
        return 0;
    float altitude = RB02_PressureAltitude(pressurePa, qnhHpa);
    if (!(altitude > -2000000000.0f && altitude < 2000000000.0f))
        return 0;
    int32_t altitudeHundredthsFeet = (int32_t)altitude;
    if (RB02_BarometerPlausible((int32_t)(pressurePa + 0.5f), altitudeHundredthsFeet) == 0)
        return 0;
    *altimeter = altitudeHundredthsFeet;
    return 1;
}

float RB02_CH32BatteryVolts(uint16_t raw)
{
    if (raw > RB02_CH32_ADC_MAX)
        raw = RB02_CH32_ADC_MAX;
    return (float)raw * RB02_CH32_ADC_REF_VOLTS / (float)RB02_CH32_ADC_MAX * RB02_CH32_BATTERY_DIVIDER;
}

int RB02_FormatDeviceStatus(char *buf, size_t size, const RB02_DeviceStatus *status)
{
    return snprintf(buf, size, "$RBDSP,%d,%d,%s,%s,%llX,%d,%d,%lu,%d,%.2f,%s,%X,%lu,%lu",
                    status->productLine,
                    status->displaySize,
                    status->version != NULL ? status->version : "",
                    status->model != NULL ? status->model : "",
                    (unsigned long long)status->macId,
                    status->licenseType,
                    status->licenseStatus,
                    (unsigned long)status->uptimeSeconds,
                    status->resetReason,
                    (double)status->supplyVolts,
                    status->screen != NULL ? status->screen : "",
                    (unsigned int)status->operative,
                    (unsigned long)status->minFreeHeap,
                    (unsigned long)status->sdFreeMiB);
}

uint8_t RB02_DeviceStatusDue(int64_t nowUs, int64_t *lastUs)
{
    if (*lastUs != 0 && nowUs - *lastUs < RB02_DEVICE_STATUS_PERIOD_US)
        return 0;
    // Never 0 once sent: esp_timer_get_time() is 0 only at the very start
    *lastUs = nowUs != 0 ? nowUs : 1;
    return 1;
}

const char *RB02_ScreenCode(uint16_t tab)
{
    switch (tab)
    {
#ifdef ENABLE_VENDOR
    case RB02_TAB_SPL: return "SPL";
#endif
#ifdef RB_ENABLE_EMS
    case RB02_TAB_EMS: return "EMS";
#endif
#ifdef ENABLE_DEMO_SCREENS
    case RB02_TAB_SYS: return "SYS";
    case RB02_TAB_SYN: return "SYN";
#endif
#ifdef RB_ENABLE_SPD
    case RB02_TAB_SPD: return "SPD";
#endif
#ifdef RB_ENABLE_ATT
    case RB02_TAB_ATT: return "ATT";
#endif
#ifdef RB_ENABLE_AAT
    case RB02_TAB_AAT: return "AAT";
#endif
#ifdef RB_ENABLE_ALT
    case RB02_TAB_ALT: return "ALT";
#endif
#ifdef RB_ENABLE_ALD
    case RB02_TAB_ALD: return "ALD";
#endif
#ifdef RB_ENABLE_TRN
    case RB02_TAB_TRN: return "TRN";
#endif
#ifdef RB_ENABLE_GPS
#ifdef RB_ENABLE_TRK
    case RB02_TAB_TRK: return "TRK";
#endif
#ifdef RB_ENABLE_MAP
    case RB02_TAB_MAP: return "MAP";
#endif
#endif
#ifdef RB_ENABLE_VAR
    case RB02_TAB_VAR: return "VAR";
#endif
#ifdef RB_ENABLE_GMT
    case RB02_TAB_GMT: return "GMT";
#endif
#ifdef RB_ENABLE_CLK
    case RB02_TAB_CLK: return "CLK";
#endif
#ifdef RB_ENABLE_CHECKLIST
    case RB02_TAB_CHK: return "CHK";
#endif
#ifdef RB_ENABLE_TRAFFIC
    case RB02_TAB_RDR: return "RDR";
    case RB02_TAB_TRA: return "TRA";
#endif
    case RB02_TAB_SET: return "SET";
#ifdef VIBRATION_TEST
    case RB02_TAB_VBR: return "VBR";
#endif
#ifdef RB_ENABLE_GPS_DIAG
    case RB02_TAB_GDG: return "GDG";
#endif
#ifdef RB_ENABLE_CONSOLE
    case RB02_TAB_COS: return "COS";
#endif
    case RB02_TAB_DEV: return "DEV";
    default: return "UNK";
    }
}
