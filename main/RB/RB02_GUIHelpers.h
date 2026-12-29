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

// 1.7.4 $RBDSP: device identity and health, formerly the boot-only $RB hello.
// Printed once at boot and then every RB02_DEVICE_STATUS_PERIOD_US, whatever
// "Enable NMEA Output" says, so a host attaching mid-flight learns what it
// talks to. Fields are only ever appended, never reordered:
//
// $RBDSP,2,28,1.7.5,TMI,F412FA9C1E20,0,0,3600,1,12.31,ATT,7,183420,29812,1,0,esp32s3,RB-02-TOUCH-30hz-GPS-2.8-20MHz*hh
//
//  1 2             product line (RB_PRODUCT_LINE)
//  2 28            display (RB_02_DISPLAY_SIZE)
//  3 1.7.4         firmware version (RB_VERSION)
//  4 TMI           feature letters (RB_Generate_ModelString)
//  5 F412FA9C1E20  chip MAC, hex: the device serial number
//  6 0             licence type (RB_LICENSE_TYPE)
//  7 0             licence status: 0 not found, 1 valid, 2 not valid
//    --- 1.7.4 status, appended ---
//  8 3600          uptime, seconds
//  9 1             ESP-IDF esp_reset_reason_t of the last boot: 1 power on,
//                  3 software, 4 panic, 5/6/7 watchdog, 9 brownout
// 10 12.31         supply voltage, volts (BAT_analogVolts), 0.00 if not measured
// 11 ATT           screen shown, RB02_ScreenCode(): never the tab index, which
//                  differs between build variants
// 12 7             operative mask, hex: RB02_DEVICE_OPERATIVE_*
// 13 183420        lowest free internal heap since boot, bytes
// 14 29812         SD card free space, MiB, 0 if no card is mounted
//    --- 1.7.5, RBP-008: rb-platform docs/remote-commands.md ---
// 15 1             protocol version of $RBDSP and $RBCMD
// 16 21F           $RBCMD command groups obeyed, hex: RB_Cmd_Groups()
// 17 esp32s3       chip (CONFIG_IDF_TARGET)
// 18 RB-02-...     image name (RB_IMAGE_ID): which firmware file this is, the
//                  only field that tells every variant apart. Empty = unknown
#define RB02_DEVICE_PROTOCOL_VERSION 1
// Buffer for the sentence with every field at its longest
#define RB02_DEVICE_STATUS_SIZE 256
#define RB02_DEVICE_STATUS_PERIOD_US 10000000LL
#define RB02_DEVICE_OPERATIVE_BAROMETER 0x01
#define RB02_DEVICE_OPERATIVE_GPS 0x02
#define RB02_DEVICE_OPERATIVE_ATTITUDE 0x04
#define RB02_DEVICE_OPERATIVE_BLUETOOTH 0x08
typedef struct
{
    int productLine;
    int displaySize;
    const char *version;
    const char *model;
    uint64_t macId;
    int licenseType;
    int licenseStatus;
    uint32_t uptimeSeconds;
    int resetReason;
    float supplyVolts;
    const char *screen;
    uint8_t operative;
    uint32_t minFreeHeap;
    uint32_t sdFreeMiB;
    int protocolVersion;
    uint32_t commandGroups;
    const char *chip;
    const char *image;
} RB02_DeviceStatus;
// The sentence without "*hh" and line ending, as snprintf() returns its length:
// size or more means cut, and a cut image name must never be sent.
int RB02_FormatDeviceStatus(char *buf, size_t size, const RB02_DeviceStatus *status);
// 1 when $RBDSP is due at nowUs (esp_timer_get_time()), and *lastUs moves to
// nowUs; *lastUs = 0 means never sent, so the first call is due.
uint8_t RB02_DeviceStatusDue(int64_t nowUs, int64_t *lastUs);
// 1.7.4 Three letters naming a tab, registered by RB02.c as each tab is created
// (RB02_AddTab), so the code follows the tabview's own index. A string literal:
// it is kept, not copied. NULL unregisters. Tabs past RB02_SCREEN_CODES_MAX
// are ignored.
#define RB02_SCREEN_CODES_MAX 32
void RB02_ScreenCodeRegister(uint16_t tab, const char *code);
// The other way round: the tab of a code, -1 if this variant has no such screen
int RB02_ScreenTab(const char *code);
// The code registered for tab, "UNK" for an unregistered or out-of-range tab.
const char *RB02_ScreenCode(uint16_t tab);