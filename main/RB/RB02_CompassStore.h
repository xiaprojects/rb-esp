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
 *
 * RB02_CompassStore.h
 * NVS persistence of the compass settings and of the TRK screen's heading
 * source. Only the NVS API: host tested against the in-memory NVS of
 * test/host/stubs.
 */
#ifndef RB02_COMPASS_STORE_H
#define RB02_COMPASS_STORE_H

#include <stdbool.h>
#include <stdint.h>
#include "RB02_Compass.h"

/* 2: calLevel and dipDeg. 3: mountSkewDeg. An older blob is read and given the
 * defaults for what it lacks. */
#define RB02_COMPASS_STORE_VERSION 3
#define RB02_COMPASS_NVS_KEY "compass"   /* blob: RB02_CompassSettings */
#define RB02_HDG_SRC_NVS_KEY "hdgsrc"    /* u8: RB02_HeadingSourceMode */

typedef struct
{
    uint8_t version;
    uint8_t mounting;       /* 0..47, RB02_Compass_MountMatrix(): 24.. are mirrored */
    uint16_t calSamples;    /* samples the fit used */
    RB02_CompassCal cal;
    float calResidualPct;
    uint32_t calDate;       /* YYYYMMDD, 0 if the clock was not set */
    float headingOffset;    /* degrees */
    float variationEast;    /* degrees, east positive: magnetic = true - variation */
    uint8_t calLevel;       /* 1: cal is a level calibration (RB02_Compass_FitLevel) */
    uint8_t filterPlus1;    /* Compass filtering + 1; 0: never set, RB02_COMPASS_FILTER_DEFAULT */
    uint8_t reserved[2];
    float dipDeg;           /* local dip, down positive: the level calibration's vertical field */
    float mountSkewDeg;     /* the chip turned on the airframe: RB02_Compass_MountMatrixSkew() */
} RB02_CompassSettings;

void RB02_CompassStore_Defaults(RB02_CompassSettings *s);
/* false (and defaults) if nothing usable is stored */
bool RB02_CompassStore_Load(RB02_CompassSettings *s);
bool RB02_CompassStore_Save(const RB02_CompassSettings *s);
/* The Compass filtering level, 0..RB02_COMPASS_FILTER_MAX */
uint8_t RB02_CompassStore_Filter(const RB02_CompassSettings *s);

/* RB02_HDG_SRC_UNSET if never stored */
uint8_t RB02_CompassStore_LoadHeadingSource(void);
bool RB02_CompassStore_SaveHeadingSource(uint8_t mode);

#endif
