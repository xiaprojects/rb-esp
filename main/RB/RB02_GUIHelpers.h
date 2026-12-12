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
#pragma once
#include "lvgl.h"
#include "RB02.h"

#define PI 3.14159265358979323846


lv_obj_t *RB02_GUIHelpers_CreateBase(lv_obj_t *parent, const lv_img_dsc_t *backgroundImageName);
uint8_t RB02_CheckfileExists(const char *filename);

uint16_t RB02_SuggestedQNH(float GPSAltitudeMeters,int32_t CurrentPressure);
float nmea_to_decimal(float nmea_coord);
uint8_t nmeaChecksum(const char *s);

// The barometric Variometer is kept in hundredths of a foot per second (BMP280
// polled at 1 Hz). Displays labelled ft/min must convert it.
int32_t RB02_VariometerFeetMin(int32_t variometer);
// Needle angle on the analog vario face, LVGL 0.1-degree units, clamped so the
// needle pegs on its own side instead of wrapping past the +/-2000 ft/min stop.
#define RB02_VARIO_NEEDLE_PEG 1750
int16_t RB02_VariometerNeedleAngle(int32_t variometer);
// Plausibility of a barometer sample: pressure (Pa) inside the BMP280 operating
// range 300..1100 hPa, altimeter (hundredths of feet) not below -1000 ft.
#define RB02_BARO_MIN_PA 30000
#define RB02_BARO_MAX_PA 110000
uint8_t RB02_BarometerPlausible(int32_t pressurePa, int32_t altimeterHundredthsFeet);
// 1.7.3 Altitude from pressure by the ISA law, as a real altimeter reads it:
// 145366.45 ft * (1 - (P / QNH)^0.190284). No temperature correction, so it is
// indicated altitude. The former straight 30 ft/hPa read 155 ft high at 3,000 ft
// and 500 ft low at 10,000 ft.
#define RB02_ISA_FEET 145366.45f
#define RB02_ISA_EXPONENT 0.190284f
// Hundredths of feet, as Altimeter holds them. NAN when the pressure or the QNH
// is not positive.
float RB02_PressureAltitude(float pressurePa, float qnhHpa);
// One barometer sample to the Altimeter, shared by Get_BMP280() and the RB-09
// slave so both read alike: 1 and *altimeter set when RB02_BarometerPlausible()
// accepts it, 0 and *altimeter untouched otherwise. Any float is safe, NAN and
// values past int32 included.
uint8_t RB02_BarometerAltitude(float pressurePa, float qnhHpa, int32_t *altimeter);
// Turn coordinator: the airplane symbol of a real instrument puts its wing on
// the "2 MIN." mark at standard rate, 3 deg/s (360 deg in 2 minutes). On
// turn_coordinator.c that mark is 18.8 deg from level, measured about the
// dial's centre (240, 258): the same as RB-01's TurnSlip.png.
// The turn rate is $RBATT field 18, AttitudeYawDegreePerSecond: deg/s,
// positive turning left. The angle is LVGL 0.1-degree units, clockwise, so a
// left turn is negative: left wing down. It pegs at twice standard rate.
#define RB02_TURN_STANDARD_RATE_DPS 3
#define RB02_TURN_STANDARD_RATE_ANGLE 188
#define RB02_TURN_PEG_DPS (2 * RB02_TURN_STANDARD_RATE_DPS)
int16_t RB02_TurnCoordinatorAngle(float turnRateDps);
// Battery of the ESP32-S3-Touch-LCD-4, read by its CH32V003 helper: a 10 bit
// ADC on a 3.3 V reference behind a 1:3 divider (Waveshare WS_CH32_IO). Volts;
// a raw value above 1023 is clamped.
#define RB02_CH32_ADC_MAX 1023
#define RB02_CH32_ADC_REF_VOLTS 3.3f
#define RB02_CH32_BATTERY_DIVIDER 3.0f
float RB02_CH32BatteryVolts(uint16_t raw);