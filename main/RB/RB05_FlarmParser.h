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
#pragma once

#include "RB02.h"


#ifdef RB05_Flarm_SERIAL

typedef struct
{
    int16_t x;
    int16_t y;
    int16_t z;
    int16_t bearing;
    uint32_t now;    
    int16_t speed;
    uint8_t identifier[6];
    char tail[8];
}FlarmObstacle;



typedef struct
{
    FlarmObstacle obstacles[RB05_Flarm_SERIAL];
    FlarmObstacle threat;
    FlarmObstacle buffer;
    
}FlarmStatus;



// Traffic is stamped with seconds-of-day, which restarts at midnight. Compute
// an age that survives that wrap. `now` is a parameter so the time source can
// be swapped (e.g. for a monotonic one) without touching the call sites.
#define RB_TRAFFIC_DAY_SECONDS 86400u
#define RB_TRAFFIC_STALE_SECONDS 60u

static inline uint32_t RB05_Traffic_Age(uint32_t now, uint32_t stamp)
{
    return (now >= stamp) ? (now - stamp) : (now + RB_TRAFFIC_DAY_SECONDS - stamp);
}

// Relative flight level of a target, FlarmObstacle.z metres to hundreds of feet,
// to the nearest. 1.7.3 Multiply before dividing: `z / (100) * 3.28084` divided
// the int16_t first, so the FL moved in 328 ft steps and read up to 3 FL short.
// Rounded to an int so a target just below prints +0FL, not -0FL.
static inline int RB05_Traffic_RelativeFL(int16_t zMeters)
{
    float fl = zMeters * 3.28084f / 100.0f;
    return (int)(fl < 0 ? fl - 0.5f : fl + 0.5f);
}

// Parse a buffer that already contains whole sentences.
void RB05_FlarmParser_ParseData(const uint8_t *data, uint16_t len);

// Feed a fragmented byte stream (e.g. BLE notifications); complete lines are
// handed to RB05_FlarmParser_ParseData. Call ResetStream when the link drops.
void RB05_FlarmParser_FeedStream(const uint8_t *data, uint16_t len);
void RB05_FlarmParser_ResetStream(void);
#endif