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
 * RB02_CompassService.h
 * The RB-02 compass on the device (RB_ENABLE_MAG): probes the chip at boot,
 * reads it from the driver loop, runs the core (RB02_Compass.c) with the
 * attitude, collects and fits the in-flight calibration, and stores the
 * settings. The driver task is the only writer; the screens read a snapshot
 * and send commands, which the driver task executes on its next loop.
 */
#ifndef RB02_COMPASS_SERVICE_H
#define RB02_COMPASS_SERVICE_H

#include "RB02_Defines.h"
#ifdef RB_ENABLE_MAG
#include <stdbool.h>
#include <stdint.h>
#include "RB02_Compass.h"
#include "RB02_CompassStore.h"

/* Calibration is refused below this GPS ground speed: never parked or taxiing */
#define RB02_COMPASS_CAL_MIN_SPEED_KMH 55.0f
/* ALIGN TO GPS: straight and level only */
#define RB02_COMPASS_ALIGN_MAX_ROLL_DEG 5.0f
#define RB02_COMPASS_ALIGN_MIN_SPEED_KMH 55.0f

typedef enum
{
    RB02_COMPASS_CAL_IDLE = 0,
    RB02_COMPASS_CAL_COLLECTING,
    RB02_COMPASS_CAL_FIT_READY,    /* a good fit waits for ACCEPT */
    RB02_COMPASS_CAL_FIT_REJECTED, /* the fit failed; the old calibration stays */
} RB02_CompassCalState;

typedef enum
{
    RB02_COMPASS_CMD_CAL_START = 1u << 0,
    RB02_COMPASS_CMD_CAL_CANCEL = 1u << 1, /* also REJECT */
    RB02_COMPASS_CMD_CAL_ACCEPT = 1u << 2,
    RB02_COMPASS_CMD_CAL_RESET = 1u << 3,
    RB02_COMPASS_CMD_MOUNT_NEXT = 1u << 4,
    RB02_COMPASS_CMD_OFFSET_PLUS = 1u << 5,
    RB02_COMPASS_CMD_OFFSET_MINUS = 1u << 6,
    RB02_COMPASS_CMD_VAR_PLUS = 1u << 7,
    RB02_COMPASS_CMD_VAR_MINUS = 1u << 8,
    RB02_COMPASS_CMD_ALIGN_GPS = 1u << 9,
} RB02_CompassCommand;

typedef struct
{
    /* Chip */
    bool chipPresent; /* online now */
    bool chipDetectedAtBoot;
    const char *chipName; /* NULL: never found */
    uint8_t chipAddr;
    uint32_t readErrors;
    uint32_t lostCount;
    bool haveRaw;
    float raw[3]; /* uT, chip frame */
    float rawNorm;
    /* Settings in use */
    RB02_CompassSettings settings;
    /* Heading */
    bool valid;
    float heading;
    float pitch;
    float roll;
    uint32_t gateDrops;
    RB02_CompassGateResult lastGate;
    /* Calibration */
    RB02_CompassCalState calState;
    uint8_t calCoverage;
    uint16_t calSamples;
    uint32_t calOnGround;
    RB02_CompassFitResult fitResult;
    float fitResidual;
    RB02_CompassCal fitCal;
    /* Last ALIGN TO GPS: false if it was refused */
    bool alignRefused;
} RB02_CompassSnapshot;

void RB02_CompassService_Init(void);
void RB02_CompassService_Loop(void);
void RB02_CompassService_Snapshot(RB02_CompassSnapshot *out);
void RB02_CompassService_Command(RB02_CompassCommand cmd);
#endif

#endif
