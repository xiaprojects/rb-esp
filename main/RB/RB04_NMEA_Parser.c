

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
 *
 */

#include "RB02_Config.h"
#include "freertos/FreeRTOS.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

/*
Example of parsing an NMEA sentence for EMS data. The actual implementation will depend on the specific NMEA sentences being used and the format of the data within those sentences.

$RBEMS,1234,56,78,90,12,34,56,78,79,12.6*hh

The order RB-01 (roastbeef main/ems.go makeRBEMSString) sends. Where:
- 1234 = RPM
- 56 = Manifold Pressure
- 78 = Oil Temperature
- 90 = Oil Pressure
- 12 = Coolant Temperature
- 34 = Out Temperature
- 56 = Fuel Pressure
- 78 = Fuel 1
- 79 = Fuel 2
- 12.6 = Battery Voltage, volts with one decimal (sent by RB-01 since #139;
         older RB-01s stop at Fuel 2 and the field stays untouched)
- An empty field is no reading, see below
- *hh = Checksum

$RBCYL,123,135,100,120,700,750,735,800*hh

Where:
- 123 = Cylinder 1 Temperature
- 135 = Cylinder 2 Temperature
- 100 = Cylinder 3 Temperature
- 120 = Cylinder 4 Temperature
- 700 = EGT 1 Temperature
- 750 = EGT 2 Temperature
- 735 = EGT 3 Temperature
- 800 = EGT 4 Temperature
- *hh = Checksum

*/
/*
Empty fields. An RB-11 EMS node (rb-remote-sensor, docs/protocol.md) leaves a
field empty when its probe is open, shorted or missing, and sends only the OAT
in $RBEMS:

$RBEMS,,,,,,21,,,,*hh
$RBCYL,145,,138,140,612,,640,655*hh

An empty field is no reading: the value is left as it was and its bit in
emsAvailable / chtAvailable / egtAvailable is cleared, so the screen shows "---"
for that gauge rather than 0 or a frozen value. A field past the end of the
sentence (an RB-01 before #139 stops at Fuel 2) is not mentioned at all: value
and bit stay as they were. A field that is not a number ("x", "NaN", "1e3")
drops the whole sentence, as RB-01 does: nothing in it is written.
*/

/* One field of the sentence: where it starts and how long it is */
typedef struct
{
    const char *s;
    size_t len;
} RB04_Field;

#define RB04_MAX_FIELDS 12

/* Splits the fields that start at q, up to '*', a line end, another '$' or the
 * end of the buffer. Returns how many there are, at most max: later ones are
 * ignored. *end is where the sentence stopped. */
static int RB04_SplitFields(const char *q, RB04_Field *fields, int max, const char **end)
{
    int count = 0;
    const char *tok = q;
    for (;; q++)
    {
        char c = *q;
        if (c != ',' && c != '\0' && c != '\r' && c != '\n' && c != '*' && c != '$')
            continue;
        if (count < max)
        {
            fields[count].s = tok;
            fields[count].len = (size_t)(q - tok);
            count++;
        }
        if (c != ',')
            break;
        tok = q + 1;
    }
    *end = q;
    return count;
}

/* "[-]digits[.digits]" into tenths: "12.6" -> 126, "12" -> 120, "12." -> 120,
 * "-0.5" -> -5, further decimals dropped. Returns 0 for an empty field or one
 * that is not such a number, or whose whole part does not fit an int16_t. */
static uint8_t RB04_ParseTenths(const char *s, size_t len, int32_t *tenths)
{
    size_t i = 0;
    int32_t sign = 1;
    if (i < len && s[i] == '-')
    {
        sign = -1;
        i++;
    }
    int32_t whole = 0;
    uint8_t digits = 0;
    for (; i < len && s[i] >= '0' && s[i] <= '9'; i++)
    {
        whole = whole * 10 + (s[i] - '0');
        if (++digits > 5 || whole > 32767)
            return 0;
    }
    if (digits == 0)
        return 0;
    int32_t tenth = 0;
    if (i < len && s[i] == '.')
    {
        i++;
        if (i < len && s[i] >= '0' && s[i] <= '9')
            tenth = s[i] - '0';
        while (i < len && s[i] >= '0' && s[i] <= '9')
            i++;
    }
    if (i != len)
        return 0;
    *tenths = sign * (whole * 10 + tenth);
    return 1;
}

/* Every known field empty or a number: the condition for using the sentence.
 * Fields past `known` are not read, so a newer sender may append others. */
static uint8_t RB04_FieldsAreValid(const RB04_Field *fields, int count, int known)
{
    int32_t tenths;
    for (int n = 0; n < count && n < known; n++)
    {
        if (fields[n].len != 0 && RB04_ParseTenths(fields[n].s, fields[n].len, &tenths) == 0)
            return 0;
    }
    return 1;
}

/* One $RBEMS field into emsData, by its position after the sentence name.
 * Whole numbers truncate toward zero: "2450.7" is 2450 rpm. */
static void RB04_EMS_SetField(RB04_EMSData *emsData, int field, int32_t tenths)
{
    int16_t val = (int16_t)(tenths / 10);
    switch (field)
    {
    case RB04_EMS_FIELD_RPM:
        emsData->rpm = (uint16_t)val;
        break;
    case RB04_EMS_FIELD_MAP:
        emsData->manifoldPressure = (uint8_t)val;
        break;
    case RB04_EMS_FIELD_OIL_T:
        emsData->oilTemperature = val;
        break;
    case RB04_EMS_FIELD_OIL_P:
        emsData->oilPressure = (uint8_t)val;
        break;
    case RB04_EMS_FIELD_COOLANT_T:
        emsData->coolantTemperature = val;
        break;
    case RB04_EMS_FIELD_OUT_T:
        emsData->outTemperature = val;
        break;
    case RB04_EMS_FIELD_FUEL_P:
        emsData->fuelPressure = (uint8_t)val;
        break;
    case RB04_EMS_FIELD_FUEL_1:
        emsData->fuel1 = (uint8_t)val;
        break;
    case RB04_EMS_FIELD_FUEL_2:
        emsData->fuel2 = (uint8_t)val;
        break;
    case RB04_EMS_FIELD_BATTERY:
        emsData->batteryVoltage = (uint16_t)tenths;
        break;
    default:
        break;
    }
}

static void RB04_EMS_Apply(RB04_EMSData *emsData, const RB04_Field *fields, int count)
{
    for (int n = 0; n < count && n < RB04_EMS_FIELD_COUNT; n++)
    {
        int32_t tenths;
        if (fields[n].len == 0)
        {
            emsData->emsAvailable &= (uint16_t)~(1u << n);
            continue;
        }
        RB04_ParseTenths(fields[n].s, fields[n].len, &tenths);
        RB04_EMS_SetField(emsData, n, tenths);
        emsData->emsAvailable |= (uint16_t)(1u << n);
    }
}

static void RB04_CYL_Apply(RB04_EMSData *emsData, const RB04_Field *fields, int count)
{
    for (int n = 0; n < count && n < RB_EMS_VERTICAL_BARS_NUMBER * 2; n++)
    {
        int probe = n % RB_EMS_VERTICAL_BARS_NUMBER;
        // chtCelsius is int16_t: cylinder head temperatures pass 255 C
        // routinely, so do not narrow to uint8_t here.
        int16_t *value = (n < RB_EMS_VERTICAL_BARS_NUMBER) ? &emsData->chtCelsius[probe] : &emsData->egtCelsius[probe];
        uint8_t *available = (n < RB_EMS_VERTICAL_BARS_NUMBER) ? &emsData->chtAvailable : &emsData->egtAvailable;
        int32_t tenths;
        if (fields[n].len == 0)
        {
            *available &= (uint8_t)~(1u << probe);
            continue;
        }
        RB04_ParseTenths(fields[n].s, fields[n].len, &tenths);
        *value = (int16_t)(tenths / 10);
        *available |= (uint8_t)(1u << probe);
    }
}

/* 1.7.5 #160 The USB task writes RB04_EMSData, the display task reads it: held for a copy only */
static portMUX_TYPE emsDataMux = portMUX_INITIALIZER_UNLOCKED;

/* Display task, once per tick: one tick older, and a copy of it all. More than
 * RB04_EMS_OBSOLETE_TICKS in out->obsoleteData is INOP. */
void RB04_EMS_TakeForDisplay(RB04_EMSData *emsData, RB04_EMSData *out)
{
    portENTER_CRITICAL(&emsDataMux);
    emsData->obsoleteData++;
    *out = *emsData;
    if (emsData->obsoleteData > RB04_EMS_OBSOLETE_TICKS)
        emsData->obsoleteData = RB04_EMS_OBSOLETE_TICKS;
    portEXIT_CRITICAL(&emsDataMux);
}

uint8_t RB04_NMEA_EMS_ParseData(const uint8_t *data, uint8_t len, RB04_EMSData *emsData)
{
    if (data == NULL || len == 0 || emsData == NULL)
        return 0;

    /* Copy input into a local nul-terminated buffer for safe string ops */
    char buf[256];
    size_t copyLen = (len < (sizeof(buf) - 1)) ? len : (sizeof(buf) - 1);
    memcpy(buf, data, copyLen);
    buf[copyLen] = '\0';

    uint8_t parsed = 0;
    RB04_Field fields[RB04_MAX_FIELDS];
    // Parsed into a copy: this task is the only one that changes the readings
    portENTER_CRITICAL(&emsDataMux);
    RB04_EMSData next = *emsData;
    portEXIT_CRITICAL(&emsDataMux);

    const char *p = buf;
    while ((p = strchr(p, '$')) != NULL)
    {
        uint8_t isEMS = strncmp(p + 1, "RBEMS,", 6) == 0;
        uint8_t isCYL = strncmp(p + 1, "RBCYL,", 6) == 0;
        if (isEMS || isCYL)
        {
            const char *end;
            int count = RB04_SplitFields(p + 7, fields, RB04_MAX_FIELDS, &end);
            if (RB04_FieldsAreValid(fields, count, isEMS ? RB04_EMS_FIELD_COUNT : RB_EMS_VERTICAL_BARS_NUMBER * 2))
            {
                if (isEMS)
                    RB04_EMS_Apply(&next, fields, count);
                else
                    RB04_CYL_Apply(&next, fields, count);
                parsed = 1;
            }
            p = end;
            continue;
        }

        p++;
    }
    if (parsed)
    {
        // Only an EMS sentence may mark the readings fresh. RB_Usb.c feeds
        // every console line to this parser, so a GPS sentence used to keep
        // dead engine data looking current.
        next.obsoleteData = 0;
        portENTER_CRITICAL(&emsDataMux);
        *emsData = next;
        portEXIT_CRITICAL(&emsDataMux);
    }
    return parsed;
}
