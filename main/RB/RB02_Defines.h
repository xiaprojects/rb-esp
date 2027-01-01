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


#define EXAMPLE1_LVGL_TICK_PERIOD_MS  1000


// 1.1.18 Unified single source for both displays
#define RB_02_DISPLAY_21 21
#define RB_02_DISPLAY_28 28
#define RB_02_DISPLAY_17 17
#define RB_02_DISPLAY_18 18
#define RB_02_DISPLAY_146 146 // 1.46" 412x412
#define RB_02_DISPLAY_2834 29
#define RB_02_DISPLAY_40 40
#define RB_02_DISPLAY_35 35
#define RB_02_DISPLAY_40P4 41 // 4" 720x720 on an ESP32-P4



#define RB_LICENSE_TYPE_COMMUNITY   0
#define RB_LICENSE_TYPE_COMMERCIAL  1
#define RB_LICENSE_TYPE_CERTIFIED   2
#define RB_LICENSE_TYPE_DEVELOPER   3

#include "BuildMachine.h"

// 1.7.5 Which firmware file this is, field 18 of $RBDSP: a host compares it whole to find the update.
// The build script writes RB_IMAGE_NAME, the name of the released file without its version, and never
// changes a released one. Empty = unknown: a build made by hand.
#ifndef RB_IMAGE_NAME
#define RB_IMAGE_ID ""
#elif defined(RB_COMMERCIAL_SOURCES)
#define RB_IMAGE_ID RB_IMAGE_NAME
#else
#define RB_IMAGE_ID RB_IMAGE_NAME "-public" // stub traffic, not a release
#endif
//#define RB_02_DISPLAY_TOUCH 1
#define RB_ENABLE_SETUP 1

#ifndef RB_TOUCH_WORKAROUND_MAX_X
#define RB_TOUCH_WORKAROUND_MAX_X 65534
#endif
//  1.1.3 Supports for 2.1 and 2.8 displays
//#define RB_02_DISPLAY_SIZE RB_02_DISPLAY_28

#ifndef RB_02_DISPLAY_SIZE
#error You must define the display size
#endif

#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_40
// ESP32-S3-Touch-LCD-4: Waveshare's examples draw this panel rotated by 180 degrees. 1 = flip the ST7701 scan
// direction and mirror the GT911 to match (no CPU cost), 0 = native scan direction. A template may override it.
#ifndef RB_40_PANEL_ROTATE_180
#define RB_40_PANEL_ROTATE_180 0
#endif
#define RB_02_DISPLAY_IS_SQUARE 1
#endif

#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_35
// ESP32-S3-Touch-LCD-3.5, portrait: 0 = USB connector at the bottom, 1 = USB connector at the top.
// Turns the panel, the touch and the IMU axes together. A template may override it.
#ifndef RB_35_PANEL_ROTATE_180
#define RB_35_PANEL_ROTATE_180 0
#endif
#define RB_02_DISPLAY_IS_SQUARE 1
// With the USB connector at the bottom the QMI8658 X axis points down and Y to the left wing
#if !RB_35_PANEL_ROTATE_180
#define RB_IMU_ROTATED_180 1
#endif
#endif

#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_40P4
// ESP32-P4-WIFI6-Touch-LCD-4B and ESP32-P4-86-Panel-ETH-2RO (ESP32-P4, 720x720): the 480x480 screens
// enlarged 1.5 times, so they fill the glass. The 86 panel has two relays on GPIO32 and GPIO46, active
// high: never use those pins.
#define RB_02_DISPLAY_IS_SQUARE 1
#endif

#ifndef RB_PRODUCT_LINE
#error You must define the product line
#endif

#if RB_PRODUCT_LINE == 2
#define RB_PRODUCT_TITLE "RB 02"
#elif RB_PRODUCT_LINE == 4
#define RB_PRODUCT_TITLE "RB 04"
#elif RB_PRODUCT_LINE == 5
#define RB_PRODUCT_TITLE "RB 05"
#elif RB_PRODUCT_LINE == 7
#define RB_PRODUCT_TITLE "RB 07"
#elif RB_PRODUCT_LINE == 9
#define RB_PRODUCT_TITLE "RB 09"
#else
#error Product not found
#endif


#ifndef RB_LICENSE_TYPE
#error You must define the LICENSE
#endif




// 1.1.24 int16_t
#define RB_GYRO_CALIBRATION_PRECISION 1000.0

// 1.1.19 Add Map capability
//#define RB_ENABLE_MAP 1
//#define RB_02_ENABLE_INTERNALMAP 1
//#define RB_02_ENABLE_EXTERNALMAP 1
//#define RB_ENABLE_CHECKLIST 1
//#define RB_ENABLE_DATALOGGER 1

// 1.1.20 Advanced Attitude Indicator
//#define RB_ENABLE_AAT 1


// 1.1.23 GPS Diagnostic Screen
//#define RB_ENABLE_GPS_DIAG 1
// Console screen: this device's log and the $RBDIA messages of RB-11 and other nodes: RB02_Console.c
//#define RB_ENABLE_CONSOLE 1
//#define RB_ENABLE_CONSOLE_DEBUG 1



// 1.2.1 Enble Bluetooth Services
//#define RB02_ESP_BLUETOOTH 1    // ONLY FOR PERSONAL USE this feature is under Partner contract, if you want to sell this you shall have the dual licensing

// 1.2.1 Enble Traffic Services
#ifdef RB02_ESP_BLUETOOTH
#define RB05_Flarm_SERIAL 10                     // ONLY FOR PERSONAL USE this feature is under Partner contract, if you want to sell this you shall have the dual licensing
#define RB_ENABLE_TRAFFIC RB05_Flarm_SERIAL      // ONLY FOR PERSONAL USE this feature is under Partner contract, if you want to sell this you shall have the dual licensing
#define RB02_BLUETOOTH_DIAG 1                    // ONLY FOR PERSONAL USE this feature is under Partner contract, if you want to sell this you shall have the dual licensing
#endif

#ifdef RB_ENABLE_USB_FLARM
#define RB05_Flarm_SERIAL 10
#define RB_ENABLE_TRAFFIC RB05_Flarm_SERIAL 
#endif



// 1.1.2 Version is here
// #define RB_VERSION "1.1.27"
// 1.1.1 Remove tabs with GPS if not installed
#define RB01_GPS_PROTOCOL_UART  1
#ifdef RB02_ESP_BLUETOOTH
#define RB01_GPS_PROTOCOL_BLE   2
#define RB01_GPS_PROTOCOL RB01_GPS_PROTOCOL_BLE
#endif

#ifdef RB_ENABLE_USB_NMEA
#define RB01_GPS_PROTOCOL_USB 3
#define RB01_GPS_PROTOCOL RB01_GPS_PROTOCOL_USB
#endif

#ifdef RB_ENABLE_UART
#define UART_RX_BUF_SIZE 1024
#ifdef LC76GABMD
#define TXD_PIN (GPIO_NUM_43)
#define RXD_PIN (GPIO_NUM_44)
#else
#define TXD_PIN (GPIO_NUM_43)
#define RXD_PIN (GPIO_NUM_44)
#endif
#define UART_N UART_NUM_1
#endif

// 1.1.19 Starting getting rid of demo screens
// #define ENABLE_DEMO_SCREENS 1
//#define VIBRATION_TEST 1


// 1.3.1 Enable Engine Monitoring System EMS
//#define RB_ENABLE_EMS 1      // ONLY FOR PERSONAL USE this feature is under Partner contract, if you want to sell this you shall have the dual licensing
#ifdef RB_ENABLE_EMS
#define RB_ENABLE_EMS_CHT 4      // Number of CHT Sensors
#define RB_ENABLE_EMS_EGT 4      // Number of EGT Sensors
#define RB04_PROTOCOL_SIMULATOR   0      // EMS Simulator
#define RB04_PROTOCOL_UART_TTL    1      // EMS Remote device connected via UART channel
#define RB04_PROTOCOL_BLE         2      // EMS Remote device connected via BLUETOOTH BLE CHAR channel
#define RB04_PROTOCOL_RS485       3      // EMS Remote device connected via RS485 channel
#define RB04_PROTOCOL RB04_PROTOCOL_SIMULATOR
#endif

// 1.7.4 Attitude: aviation Euler order (roll to 180, pitch to 90), averaged gyro calibration only while
// not rotating, accelerometer trusted near 1 g, GPS accelerations in the world frame: RB02_AttitudeMath.c
// 1.7.2 RB-09 Remote display SLAVE: attitude and air data from $RBATT / $RBAIR over USB, see RB09_Slave.c
//#define RB_ENABLE_SLAVE_DEVICE 1
#ifdef RB_ENABLE_SLAVE_DEVICE
#define RB_ENABLE_IAS 1      // $RBAIR carries the indicated air speed
#endif

// RB-02 magnetic compass: an external I2C magnetometer (MMC5883MA @0x30, QMC5883P @0x2C, QMC5883L @0x0D,
// HMC5883L @0x1E: every GY-85 revision; main/Magnetometer/),
// MAG on the TRK screen, Settings -> Compass. Core in RB02_Compass.c, procedure in docs/compass-calibration.md
//#define RB_ENABLE_MAG 1
#if defined(RB_ENABLE_MAG) && (!defined(RB_ENABLE_TRK) || defined(RB_ENABLE_SLAVE_DEVICE))
// The heading is shown on the TRK screen, and an RB-09 reads no local sensor
#undef RB_ENABLE_MAG
#endif
// 1.7.4 MAG from the master: the compass in fields 13-16 of an RB-01 / RB-02 $RBATT on USB, see
// RB09_Remote_ParseCompass(). An RB-09 shows it as its MAG; any other build with a TRK screen and the
// USB NMEA input shows it while its own magnetometer is not found (or none is built in)
#if defined(RB_ENABLE_SLAVE_DEVICE) || (defined(RB_ENABLE_TRK) && defined(RB_ENABLE_USB_NMEA))
#define RB_ENABLE_REMOTE_MAG 1
#endif


// 1.7.5 RBP-008: every build reads USB and obeys the $RBCMD of its groups, also without touch: RB_CmdApply.c.
// It does not change where the GPS or the traffic comes from
// 1.7.5 RBP-015: RB_ENABLE_USB_HOST turns the USB port round: this unit is the host of a remote knob
// (RB_UsbHost.c). Then nothing reads or prints on USB: no console, no hello, no $RBCMD but the knob's.
// Only in the *-USBHOST templates: BuildMachine-2.0.* gives them their own sdkconfig and component
//#define RB_ENABLE_USB_HOST 1
#ifndef RB_ENABLE_USB_HOST
#define RB_ENABLE_CMD 1
#endif
// 1.7.5 RBP-015: a remote knob, $RBCMD,NAV on USB and on the GPS port: RB_Nav.c, RB02_Knob.c.
// Not an RB-09: it prints back each line it receives
#if !defined(RB_ENABLE_SLAVE_DEVICE) && !defined(RB_ENABLE_NAV)
#define RB_ENABLE_NAV 1
#endif

//#define RB_ENABLE_REMOTE_BUTTONS 1
#ifdef RB_ENABLE_REMOTE_BUTTONS
#define RB02_BUTTON_BUTTON      1
#define RB02_BUTTON_KNOB        2
#ifdef RB02_ESP_BLUETOOTH
#define RB02_BUTTON_BLE         3
#endif
#endif

// TODO: optimise the code
//#if RB_PRODUCT_LINE == 2
//#define RB_NOT_COMPLETED_INTEGRATION 1
#define RB_ENABLE_BMP280 1
#define BMP280_DEFAULT_76 0x76
#define BMP280_DEFAULT_77 0x77
#define RB_ENABLE_QMI8658 1
#define RB_ENABLE_PCF85063 1
#define RB_ENABLE_SD_MMC 1
//#endif

#ifdef RB_ENABLE_BME680
#include "BME680.h"
#ifdef RB_ENABLE_CODETECTOR
#endif
#undef RB_ENABLE_BMP280
#endif


#ifdef RB_ENABLE_NavCore
#define RB_ENABLE_IAS 1
#define RB02_BUTTON_KNOB        2
#define RB_ENABLE_MODBUS 1
#define RB_ENABLE_CAN 1
//#define RB_ENABLE_BMI270 1
//#undef RB_ENABLE_QMI8658
#endif

// 1.7.4 MS4525DO pitot (differential pressure, I2C 0x28, main/MS4525DO/): probed at boot on every build
// with the speed screen. Found, the needle shows air speed and $RBAIR carries it; not found, GPS speed
// as before. NavCore always has it. An RB-09 reads no local sensor.
#if (defined(RB_ENABLE_SPD) || defined(RB_ENABLE_NavCore)) && !defined(RB_ENABLE_SLAVE_DEVICE)
#define RB_ENABLE_MS4525DO 1
#endif

