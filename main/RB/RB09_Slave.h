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

 * This source is part of the project RB:
 * 01 -> Display with Synthetic vision, Autopilot and ADSB
 * 02 -> Display with SixPack
 * 03 -> Display with Autopilot, ADSB, Radio, Flight Computer
 * 04 -> Display with EMS: Engine monitoring system
 * 05 -> Display with Stratux BLE Traffic
 * 06 -> Display with Android 6.25" 7" 8" 10" 10.2"
 * 07 -> Display with Stratux BLE Traffic composed by RB-05 + RB-03 in the same box
 * 08 -> Voice Recognition Box with LLM and Natural speaking and Voice Recorder
 * 09 -> Remote display SLAVE: attitude and air data from RB-Sim or RB-01 over USB
 * Cloud -> Cloud services for RB devices, including flight data recording, flight data analysis, flight sharing and more
 *
 * Community edition will be free for all builders and personal use as defined by the licensing model
 * Dual licensing for commercial agreement is available
 *
 * More about in https://www.rbavionics.com and Discord community
 *
 */
#pragma once
#include "RB02.h"

// Master side, in every build: the $RBAIR body without its checksum
int RB09_Slave_FormatAir(char *buf, size_t size, int32_t pressurePa, float qnhHpa, int32_t variometer, int iasKmh10);

// Master side, in every build: what $RBATT carries, fields in sentence order
typedef struct
{
    float roll, pitch, yaw; // degrees
    float accel[3];         // g
    float gyro[3];          // degrees/second
    float gpsAccel[2];      // g, X and Y: there is no Z
    uint8_t compassPresent; // 0: mag and compass go out empty
    float mag[3];           // uT, body FRD, calibrated
    float compass;          // degrees magnetic
    float beta;
    float turnRate;         // degrees/second
} RB09_MasterAttitude;
// The $RBATT body without its checksum
int RB09_Slave_FormatAttitude(char *buf, size_t size, const RB09_MasterAttitude *att);

// Master side, in every build: which sentences rb_increase_lvgl_tick() sends on
// one 10 Hz tick with the NMEA output on, a mask of RB09_MASTER_SEND_*.
// $RBATT every tick, $RBAIR on one tick in RB09_MASTER_RBAIR_DIVIDER, and each
// only while its sensor is operative.
// 1.7.5 #177 $RBATT also needs the GPS, as the attitude pages do for their INOP: the
// GPS takes the turns out of the accelerometer. Silence is how the reader knows.
#define RB09_MASTER_SEND_RBATT 0x01
#define RB09_MASTER_SEND_RBAIR 0x02
#ifndef RB09_MASTER_RBAIR_DIVIDER
#define RB09_MASTER_RBAIR_DIVIDER 5 // 10 Hz tick -> $RBAIR at 2 Hz
#endif
uint8_t RB09_Master_SentencesFor(uint32_t tick, uint8_t attitudeOperative, uint8_t gpsOperative, uint8_t barometerOperative);
// 1.7.5 #177 fix: Operative_GPS. sentenceUs: the last $GPRMC. bytesUs: the last bytes of a GPS
// port that the page shown reads but does not parse; there the last fix known counts (#178).
#define RB09_MASTER_GPS_TIMEOUT_US 5000000 // as RB02_GPS_TIMEOUT_US
uint8_t RB09_Master_GpsOperative(uint8_t fix, int64_t sentenceUs, int64_t bytesUs, int64_t nowUs);

#ifdef RB_ENABLE_REMOTE_MAG
// Bits of RB09_RemoteCompass.present
#define RB09_REMOTE_MAG_VECTOR  0x01 // $RBATT fields 13-15, all three
#define RB09_REMOTE_MAG_HEADING 0x02 // $RBATT field 16
// A compass older than this is not shown: as the attitude, $RBATT comes at 10 Hz
#ifndef RB09_REMOTE_COMPASS_TIMEOUT_US
#define RB09_REMOTE_COMPASS_TIMEOUT_US 1000000
#endif
// Called by RB_Usb.c with each console line, on RB-09 and on the other builds
uint8_t RB09_Remote_ParseCompass(const uint8_t *data, uint16_t len, RB09_RemoteCompass *compass);
// 1 and the heading in [0, 360) when the last $RBATT carried one and is fresh at `now`
uint8_t RB09_Remote_CompassHeading(const RB09_RemoteCompass *compass, int64_t now, float *heading);
#endif

#ifdef RB_ENABLE_SLAVE_DEVICE

// Data older than this stops driving the instruments and raises the INOP.
// RB02.c sends $RBATT at 10 Hz and $RBAIR at 2 Hz from rb_increase_lvgl_tick();
// the $RBAIR rate is up to the master, 3 s lets a 1 Hz sender miss two sentences.
#ifndef RB09_SLAVE_ATTITUDE_TIMEOUT_US
#define RB09_SLAVE_ATTITUDE_TIMEOUT_US 1000000
#endif
#ifndef RB09_SLAVE_AIR_TIMEOUT_US
#define RB09_SLAVE_AIR_TIMEOUT_US 3000000
#endif

// $RBAIR field positions, also the bits of RB09_SlaveData.airPresent
#define RB09_RBAIR_PRESSURE       0
#define RB09_RBAIR_QNH            1
#define RB09_RBAIR_OAT            2
#define RB09_RBAIR_VARIOMETER     3
#define RB09_RBAIR_IAS            4
#define RB09_RBAIR_WIND           5
#define RB09_RBAIR_WIND_DIRECTION 6

uint8_t RB09_Slave_ParseData(const uint8_t *data, uint16_t len, RB09_SlaveData *slave);
void RB09_Slave_Loop(RB02_Status *status);
uint8_t RB09_Slave_AirspeedKmh10(const RB09_SlaveData *slave, int *kmh10);
#endif
