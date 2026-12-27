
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
#include "RB02_DriverFactory.h"
#include "Vendor.h"
#ifdef RB_ENABLE_SLAVE_DEVICE
#include "RB09_Slave.h"
#endif
#ifdef RB_ENABLE_MAG
#include "RB02_CompassService.h"
#endif

IMUdata Accel;
IMUdata Gyro;

IMUdata AccelFiltered;
IMUdata AccelFilteredWithoutPanelAlignment;
IMUdata AccelFilteredMax;
IMUdata GyroFiltered;
IMUdata GyroFilteredWithoutPanelAlignment;
IMUdata GyroBias;
IMUdata PanelAlignment;

float GPSLateralYAcceleration = 0;
float GPSAccelerationForAttitudeCompensation = 0.0;
float GFactor = 1.0;
float GFactorMax = 0;
float GFactorMin = 1.0;
uint8_t GFactorDirty = 0;
float AttitudePitch = 0;
float AttitudeRoll = 0;
float AttitudeYaw = 0;
float AttitudeYawDegreePerSecond = 0;
// 1.1.8 Improve reliabilty
float FilterMoltiplier = VENDOR_DEFAULT_FILTER_ACC;
float FilterMoltiplierOutput = VENDOR_DEFAULT_FILTER_OUTPUT;
float FilterMoltiplierGyro = VENDOR_DEFAULT_FILTER_GYRO;
uint32_t SDCard_Size = 0;
float AttitudeBalanceAlpha = VENDOR_DEFAULT_FILTER_ATTITUDE / 250.0;
float AttitudeBalanceAlphaAerobatics = VENDOR_DEFAULT_FILTER_ATTITUDE / 250.0;
datetime_t datetime= {0};
int16_t TouchPadLastX;
int16_t TouchPadLastY;

uint8_t DriverLoopMilliseconds = 40;


/**
 * TODO We shall move the source code in C++ or into structuct-Obj pointers to make a dinamic function to manage the data
 */

#ifdef RB_ENABLE_MS4525DO
// ---- MS4525DO pitot: the Air Speed
#include "ms4525do_rb.h"
#endif

#ifdef RB_ENABLE_BME680
#include "BME680.h"
#ifdef RB_ENABLE_CODETECTOR
#endif
#endif


#ifdef RB_ENABLE_NavCore
#endif
#ifdef RB_ENABLE_IAS
#endif
#ifdef RB02_BUTTON_KNOB
#endif
#ifdef RB_ENABLE_MODBUS
#endif
#ifdef RB_ENABLE_CAN
#endif
#ifdef RB_ENABLE_BMI270
#endif

/* Integration shall provide the following functions */
#ifdef RB_NOT_COMPLETED_INTEGRATION
uint8_t LCD_Backlight = 0;
float BAT_analogVolts = 0;

void Set_Backlight(uint8_t Light)
{
    LCD_Backlight = Light;
}

void Buzzer_On()
{

}

void Buzzer_Off()
{

}
#endif
#ifdef RB_ENABLE_BMP280
#include "BMP280.h"
void Get_BMP280(void);   // Declaration
#endif

#ifdef RB_ENABLE_QMI8658
#else
void gyroHardwareCalibrationToZero()
{
}
void gyroHardwareSetCalibration(float x, float y, float z)
{
}
#endif

#ifdef RB_ENABLE_PCF85063
#else
void RTC_Loop(void)
{
}
#endif


#ifdef RB_ENABLE_BMP280
#include "BMP280.h"
void Barometer_Init(void)
{
    BMP280_Init();
}
void Barometer_Setup(void)
{
    bmp280Setup();
}
void Barometer_ReadCalibration(void)
{
    bmp280readCalibration();
}
void Barometer_Update(void)
{
#ifndef RB_ENABLE_SLAVE_DEVICE
    // RB-09 reads no BMP280, RB09_Slave_Loop() writes the barometer variables
    Get_BMP280();
#endif
}
#else
void Barometer_Init(void)
{

}
void Barometer_Setup(void)
{
}
void Barometer_Update(void)
{
}
void Barometer_ReadCalibration(void)
{
}
#endif


#ifdef RB_ENABLE_SD_MMC
#else
void Flash_Searching(void)
{
}
void SD_Init(void)
{
}
uint32_t SD_FreeSpaceMiB(void)
{
    return 0;
}
#endif


void DriverFactory_Init(void) {
#ifdef RB_ENABLE_MS4525DO
    // Optional on the external bus: probed once, the speed screen asks MS4525DO_Present()
    MS4525DO_Init();
#endif
#ifdef RB_ENABLE_QMI8658
    QMI8658_Init();
#endif
#ifdef RB_ENABLE_MAG
    // External magnetometer on the same bus: probed by chip ID, short timeouts
    RB02_CompassService_Init();
#endif
#ifdef RB_ENABLE_BMP280
    // TODO move initialisation vector from RB02.c to here
#endif
#ifdef RB_ENABLE_BME680
#endif
}

/**
 * Driver Loop for Attitude, this shall fetch all the data from chip and invoke the Matrix alignment
 */
void Driver_Attitude_Loop(void) {
#ifdef RB_ENABLE_SLAVE_DEVICE
    // RB-09 Remote display: the master's attitude and air data, the local sensors are not read
    RB09_Slave_Loop(singletonConfig());
#else
#ifdef RB_ENABLE_QMI8658
        QMI8658_Loop();
#endif
#ifdef RB_ENABLE_BMI270
        BMI270_Loop();
#endif
#ifdef RB_ENABLE_MAG
        // After the IMU: the tilt compensation uses this loop's pitch and roll
        RB02_CompassService_Loop();
#endif
#ifdef RB_ENABLE_MS4525DO
        // 20 Hz here, not in the LVGL tick: a bus timeout never stalls the UI.
        // rho = 1.225 (ISA sea level): the needle reads IAS, as a mechanical one
        MS4525DO_Loop(1.225f);
#endif
#endif
    // TODO Move the Matrix management into a dedicated function (written in DriverAttitude.c)
}


/**
 * Driver Loop for Barometer
 * RB-02 used for static pressure
 * RB-04 used to compensate the MAP
 * RB-05 used for FL 1013 comparison
 * RB-09 not used, the master sends the static pressure
 */
void Driver_Barometer_Loop(void) {
#ifdef RB_ENABLE_SLAVE_DEVICE
    // RB09_Slave_Loop() writes the barometer variables from $RBAIR
#else
#ifdef RB_ENABLE_BMP280
    Get_BMP280();
#endif
#ifdef RB_ENABLE_BME680
#endif
#endif
}