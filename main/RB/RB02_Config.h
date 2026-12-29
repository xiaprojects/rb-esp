#pragma once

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
*/

#include "lvgl.h"

#if LVGL_VERSION_MAJOR >=9

#if LV_COLOR_DEPTH == 1
#define LV_COLOR_SIZE 8
#elif LV_COLOR_DEPTH == 8
#define LV_COLOR_SIZE 8
#elif LV_COLOR_DEPTH == 16
#define LV_COLOR_SIZE 16
#elif LV_COLOR_DEPTH == 32
#define LV_COLOR_SIZE 32
#else
#error "Invalid LV_COLOR_DEPTH in lv_conf.h! Set it to 1, 8, 16 or 32!"
#endif
/*
#if LV_COLOR_DEPTH == 1 || LV_COLOR_DEPTH == 8
#define LV_IMG_PX_SIZE_ALPHA_BYTE 2
#elif LV_COLOR_DEPTH == 16
#define LV_IMG_PX_SIZE_ALPHA_BYTE 3
#elif LV_COLOR_DEPTH == 32
#define LV_IMG_PX_SIZE_ALPHA_BYTE 4
#endif
*/
//#define LV_IMG_PX_SIZE_ALPHA_BYTE LV_COLOR_DEPTH / 8
#define LV_IMG_PX_SIZE_ALPHA_BYTE LV_COLOR_FORMAT_GET_SIZE(LV_COLOR_FORMAT_NATIVE_WITH_ALPHA)
#endif
#include "RB02_Defines.h"

#ifdef RB_ENABLE_GPS
#include "RB02_NMEA.h"
#endif

#ifdef RB_ENABLE_MAP
#include "RB02_GPSMap.h"
#endif

#ifdef RB_ENABLE_TRAFFIC
#include "RB05_Traffic.h"
#endif

#ifdef RB_ENABLE_TRK
#include "RB02_HeadingSource.h"
#endif

#ifdef RB_ENABLE_CONSOLE
void RB02_Console_AppendLog(uint8_t sourceId,uint8_t logLevel,const char *string);
#endif

#define RB02_STRUCTURE_CONFIG 1

typedef struct __IMUdata {
    float x;
    float y;
    float z;
} IMUdata;

typedef struct {
    uint16_t year;
    uint8_t month;
    uint8_t day;
    uint8_t dotw;
    uint8_t hour;
    uint8_t minute;
    uint8_t second;
}datetime_t;

#ifdef RB_ENABLE_EMS
#define RB_EMS_VERTICAL_BARS_NUMBER 4
// $RBEMS field positions, also the bits of RB04_EMSData.emsAvailable
enum
{
    RB04_EMS_FIELD_RPM,
    RB04_EMS_FIELD_MAP,
    RB04_EMS_FIELD_OIL_T,
    RB04_EMS_FIELD_OIL_P,
    RB04_EMS_FIELD_COOLANT_T,
    RB04_EMS_FIELD_OUT_T,
    RB04_EMS_FIELD_FUEL_P,
    RB04_EMS_FIELD_FUEL_1,
    RB04_EMS_FIELD_FUEL_2,
    RB04_EMS_FIELD_BATTERY,
    RB04_EMS_FIELD_COUNT
};
#define RB04_EMS_AVAILABLE(mask, bit) ((((mask) >> (bit)) & 1) != 0)
typedef struct
{
    uint16_t rpm;
    uint8_t manifoldPressure;
    int16_t oilTemperature;
    uint8_t oilPressure;
    int16_t coolantTemperature;
    int16_t outTemperature;
    uint8_t fuelPressure;    /* $RBEMS fields 7-10, named as RB-01 names them */
    uint8_t fuel1;
    uint8_t fuel2;
    uint16_t batteryVoltage; /* tenths of a volt: RB-01 sends 12.6 */
    int16_t chtCelsius[RB_EMS_VERTICAL_BARS_NUMBER];
    int16_t egtCelsius[RB_EMS_VERTICAL_BARS_NUMBER];
    uint8_t obsoleteData; /* Incremented at each update, used to detect if data is fresh or not */
    /* A bit per value, set by a number and cleared by an empty field (a lost
     * probe, or a sender without that sensor): the screen shows "---" when clear.
     * All clear at boot, before any EMS sentence. See RB04_NMEA_Parser.c */
    uint16_t emsAvailable; /* bit RB04_EMS_FIELD_* */
    uint8_t chtAvailable;  /* bit per cylinder */
    uint8_t egtAvailable;
} RB04_EMSData;
#define RB04_EMS_OBSOLETE_TICKS 30 /* display ticks without an EMS sentence, then INOP */
void RB04_EMS_TakeForDisplay(RB04_EMSData *emsData, RB04_EMSData *out);
#endif

#ifdef RB_ENABLE_SLAVE_DEVICE
// RB-09: the last $RBATT / $RBAIR received from the master, see RB09_Slave.c
typedef struct
{
    float roll;
    float pitch;
    float yaw;
    IMUdata accel;
    IMUdata gyro;
    IMUdata gpsAcceleration;
    IMUdata mag;
    float compass;
    float beta;
    float turnRate;              /* degrees/second, the master's AttitudeYawDegreePerSecond */
    uint8_t turnRatePresent;     /* the last $RBATT carried a valid turn rate */
    int64_t attitudeTick;        /* esp_timer_get_time() of the last valid $RBATT, 0 = never */
    float pressureInHg;
    float qnhInHg;
    float outsideTemperature;    /* Celsius */
    float variometerFeetMin;
    float indicatedAirSpeedKmh;
    float windKmh;
    float windDirection;         /* degrees */
    uint8_t airPresent;          /* bit RB09_RBAIR_*: that field was valid, else it reads 0 */
    int64_t airTick;             /* esp_timer_get_time() of the last valid $RBAIR, 0 = never */
    uint16_t rejected;           /* sentences dropped: cut, bad checksum or no valid field */
    float lastYaw;               /* turn rate state of RB09_Slave_Loop() */
    int64_t lastYawTick;
    uint8_t qnhChanged;          /* set when the master's QNH is adopted, cleared by the LVGL task */
} RB09_SlaveData;
#endif

#ifdef RB_ENABLE_REMOTE_MAG
// The master's compass, $RBATT fields 13-16, see RB09_Remote_ParseCompass(). Written by the USB
// task, read by the TRK screen through RB09_Remote_CompassHeading().
typedef struct
{
  IMUdata mag;                 /* uT, body FRD: X nose, Y right wing, Z down; scaled to the local field */
  float heading;               /* degrees magnetic in [0, 360), tilt compensated by the master */
  uint8_t present;             /* RB09_REMOTE_MAG_* of the last $RBATT: the rest reads 0 */
  int64_t tick;                /* esp_timer_get_time() of the last valid $RBATT, 0 = never */
} RB09_RemoteCompass;
#endif

#ifdef RB_ENABLE_TRK
typedef struct
{
    lv_obj_t *Numbers[12];
    lv_obj_t *Screen_Track_TrackSource;
    lv_obj_t *Screen_Track_TrackText;
    lv_obj_t *parent;
    // Mirrors headingSource.gyroCorrection: the radar reads it
    int16_t AttitudeYawCorrection;
    RB02_HeadingSource headingSource;
} RB02_Gyro;
#endif

#ifdef RB_ENABLE_ALT
typedef struct
{
    lv_obj_t *labelGPSAltitude;
} RB02_AltimeterAnalog;
#endif

typedef struct
{
    lv_obj_t *SettingsSpeedSummary;
    lv_obj_t *SettingsOperativeSummary;
#ifdef RB_ENABLE_TRK
    RB02_Gyro Gyro;
#endif
#ifdef RB_ENABLE_ALT
    RB02_AltimeterAnalog altimeterAnalog;
#endif
    lv_obj_t *Loading_slider;
#ifdef RB_ENABLE_EMS
    void *ems;
#endif    
#ifdef RB_ENABLE_GPS_DIAG
  lv_obj_t *tGPSDiag;
#endif
#ifdef RB_ENABLE_CONSOLE
  lv_obj_t *tConsole;
#endif
#ifdef RB_ENABLE_EMS
  lv_obj_t *tEMS;
  uint8_t displayFarenheit;
#endif
    lv_obj_t *panelMountAlignmentLabelPitch;
    lv_obj_t *panelMountAlignmentLabelRoll;
    lv_obj_t *panelMountAlignmentLabelYaw;
    lv_obj_t *panelMountAlignmentLabelHelper;
    lv_obj_t *SettingStatus2;

#ifdef RB_ENABLE_SPD
    lv_obj_t *labelGPSSpeed; // below the needle's, hidden unless air speed and GPS are both there
    lv_obj_t *labelIASSpeed; // the needle's speed: air speed, or GPS speed without one
#endif
    lv_obj_t *SettingStatus4UART;
    uint8_t SettingStatus4UARTIsFault;
} RB02_UI;

typedef struct
{
    IMUdata GyroHardwareCalibration;  
    uint8_t settingsCalibrateOnBoot;
#ifdef RB02_ESP_BLUETOOTH
    uint8_t settingsBluetoothEnabled;
    uint8_t Operative_Bluetooth;
    uint8_t settingsBluetoothGPS;
#endif
#ifdef RB_ENABLE_USB_FLARM
    uint8_t Operative_Flarm;
#endif
    uint8_t settingsAutoQNH;
    int32_t bmp280override;
    uint8_t bmp280Address;
    uint8_t qnhIsInInches;    
    uint8_t structureVersion;
#ifdef RB_ENABLE_DATALOGGER
    uint8_t settingsEnableDataLoggerRecording;
#endif
    uint8_t settingsEnableNMEAOutput;
#ifdef RB_ENABLE_GPS
    gps_t NMEA_DATA;
#endif
#ifdef RB_ENABLE_EMS
  RB04_EMSData lastEmsData;
#endif
#ifdef RB_ENABLE_SLAVE_DEVICE
  RB09_SlaveData slaveData;
#endif
#ifdef RB_ENABLE_REMOTE_MAG
  RB09_RemoteCompass remoteCompass;
#endif
#ifdef RB_ENABLE_MAP
RB02_GpsMapStatus gpsMapStatus;
#endif
#ifdef RB_ENABLE_TRAFFIC
RB05_TrafficStatus trafficStatus;
#endif
    RB02_UI ui;

#if RB_LICENSE_TYPE == RB_LICENSE_TYPE_COMMERCIAL
    bool licenseValid;
#else
#endif
} RB02_Status;

extern RB02_Status *rb02Status;

RB02_Status *singletonConfig();

#ifdef RB02_ESP_BLUETOOTH
uint8_t RB02_Config_NVS_Store_BluetoothSettings();
#define NVS_KEY_BT_ENABLE           "btenable"
#define NVS_KEY_BT_GPS              "usebtgps"

void RB02_Config_Set_OperativeBluetooth(uint8_t operative);
#endif

#ifdef RB_ENABLE_USB_FLARM
void RB02_Config_Set_OperativeFlarm(uint8_t operative);
// Operative_Flarm, cleared once $PFLAU has been missing for 5 seconds
uint8_t RB02_Config_Get_OperativeFlarm(void);
#endif


// NVS Defines
#define NVS_STORAGE             "storage"
#if LVGL_VERSION_MAJOR >=9

#define LV_IMG_CF_INDEXED_1BIT LV_COLOR_FORMAT_I1
#define LV_IMG_CF_INDEXED_2BIT LV_COLOR_FORMAT_I2
#define LV_IMG_CF_INDEXED_4BIT LV_COLOR_FORMAT_I4
#define LV_IMG_CF_INDEXED_8BIT LV_COLOR_FORMAT_I8
#define LV_IMG_CF_TRUE_COLOR_ALPHA LV_COLOR_FORMAT_NATIVE_WITH_ALPHA
#define LV_IMG_CF_TRUE_COLOR LV_COLOR_FORMAT_NATIVE
#define LV_IMG_CF_ALPHA_1BIT  LV_COLOR_FORMAT_I1
/*
#define LV_IMG_CF_INDEXED_1BIT LV_COLOR_FORMAT_RGB888
#define LV_IMG_CF_INDEXED_2BIT LV_COLOR_FORMAT_RGB888
#define LV_IMG_CF_INDEXED_4BIT LV_COLOR_FORMAT_RGB888
#define LV_IMG_CF_INDEXED_8BIT LV_COLOR_FORMAT_RGB888
#define LV_IMG_CF_TRUE_COLOR_ALPHA LV_COLOR_FORMAT_RGB888
#define LV_IMG_CF_TRUE_COLOR LV_COLOR_FORMAT_RGB888
#define LV_IMG_CF_ALPHA_1BIT  LV_COLOR_FORMAT_RGB888
*/ 

typedef uint8_t lv_img_cf_t;
#endif