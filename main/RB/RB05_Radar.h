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
#pragma once
#include "lvgl.h"
#include "RB02.h"

#ifdef RB_ENABLE_TRAFFIC
#include "RB05_Traffic.h"

// Full-scale range of the radar face in NM, and the vertical filter band in
// flight levels. RB05_Radar_Tick() draws to these, so labels must use them too.
int RB05_Radar_RangeNm(const RB05_TrafficStatus *tStatus);
int RB05_Radar_FlFilter(const RB05_TrafficStatus *tStatus);

lv_obj_t *RB05_Radar_CreateScreen(RB05_TrafficStatus *tStatus);
void RB05_Radar_Tick(RB05_TrafficStatus *tStatus);
void RB05_Radar_Touch_N(RB05_TrafficStatus *tStatus);
void RB05_Radar_Touch_S(RB05_TrafficStatus *tStatus);
void RB05_Radar_Touch_Center(RB05_TrafficStatus *tStatus);
#endif