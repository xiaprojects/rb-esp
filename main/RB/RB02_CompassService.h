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
#include "RB_Mag.h"

/* Calibration is refused below this GPS ground speed: never parked or taxiing.
 * The ground calibration (RB02_COMPASS_CMD_CAL_START_GROUND) skips this check:
 * for a bench unit, or an installation without GPS. */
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
    RB02_COMPASS_CAL_SWING,        /* compass swing: taking the points */
} RB02_CompassCalState;

/* Compass swing: each point is the mean of this many samples, held still */
#define RB02_COMPASS_SWING_SAMPLES 40     /* 2 s at 20 Hz */
#define RB02_COMPASS_SWING_MAX_TURN_DEG 3.0f /* the gyro heading may move this much while held */

typedef enum
{
    RB02_COMPASS_SWING_HOLD_NONE = 0,
    RB02_COMPASS_SWING_HOLD_TILTED, /* the last point was refused: not RB02_Compass_GroundAttitudeOk() */
    RB02_COMPASS_SWING_HOLD_MOVED,  /* ... the unit turned while held */
} RB02_CompassSwingHold;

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
    RB02_COMPASS_CMD_CAL_START_GROUND = 1u << 10, /* no GPS speed check: turn the unit by hand */
    RB02_COMPASS_CMD_SELF_TEST = 1u << 11,        /* the chip's self test, and which chips answer */
    RB02_COMPASS_CMD_CAL_START_LEVEL = 1u << 12,  /* one level turn: RB02_Compass_FitLevel(), no GPS */
    RB02_COMPASS_CMD_DIP_PLUS = 1u << 13,
    RB02_COMPASS_CMD_DIP_MINUS = 1u << 14,
    RB02_COMPASS_CMD_OFFSET_PLUS10 = 1u << 15,
    RB02_COMPASS_CMD_OFFSET_MINUS10 = 1u << 16,
    /* Compass swing (RB02_Compass_Swing): needs a 3D calibration. MARK takes
     * the next point (N, E, S, W); ACCEPT after two finishes early, and after
     * the result stores the mounting and the offset */
    RB02_COMPASS_CMD_SWING_START = 1u << 17,
    RB02_COMPASS_CMD_SWING_MARK = 1u << 18,
    /* One full turn of the aircraft on its wheels: RB02_Compass_FitTurn(). Needs a 3D calibration */
    RB02_COMPASS_CMD_CAL_START_TURN = 1u << 19,
} RB02_CompassCommand;

typedef enum
{
    RB02_COMPASS_SELFTEST_NONE = 0,
    RB02_COMPASS_SELFTEST_DONE,
    RB02_COMPASS_SELFTEST_UNSUPPORTED, /* the chip has no self test */
    RB02_COMPASS_SELFTEST_NO_CHIP,
    RB02_COMPASS_SELFTEST_ERROR,       /* the bus failed, or no sample came */
} RB02_CompassSelfTestState;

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
    float body[3]; /* calibrated field, unit vector, body FRD; valid with the heading */
    float pitch;
    float roll;
    uint32_t gateDrops;
    RB02_CompassGateResult lastGate;
    /* Calibration */
    RB02_CompassCalState calState;
    bool calGround; /* the calibration in progress (or its fit) is a ground one */
    bool calLevel;  /* ... a level one */
    bool calTurn;   /* ... an aircraft turn */
    bool turnRefused;   /* the last AIRCRAFT TURN: no 3D calibration */
    uint32_t calTilted; /* level, aircraft turn: samples refused for bank or pitch */
    uint8_t fitMounting; /* the mounting the level fit found */
    bool calRocking;     /* level: the turn is done, now the rocking step */
    uint16_t rockCount;  /* ... tilted samples so far, of RB02_COMPASS_LEVEL_TILT_SAMPLES */
    uint8_t calCoverage;
    uint16_t calSamples;
    uint32_t calOnGround;
    RB02_CompassFitResult fitResult;
    float fitResidual;
    RB02_CompassCal fitCal;
    /* Compass swing */
    bool calSwing;        /* the state is the swing's: taking points, or its result */
    uint8_t swingNext;    /* the point to take next: 0 N, 1 E, 2 S, 3 W */
    bool swingHolding;    /* taking it */
    uint16_t swingHeld;   /* ... samples so far, of RB02_COMPASS_SWING_SAMPLES */
    RB02_CompassSwingHold swingHold;
    RB02_CompassSwingResult swingResult;
    bool swingRefused;    /* the last SWING START: no 3D calibration */
    /* Last ALIGN TO GPS: false if it was refused */
    bool alignRefused;
    /* Last SELF TEST */
    RB02_CompassSelfTestState selfTestState;
    rb_mag_self_test_t selfTest;
    uint8_t chipsAnswering; /* magnetometers whose ID answered, of any kind */
    uint8_t mpuWhoAmI;      /* an MPU at 0x68/0x69: its WHO_AM_I (0x70 MPU-6500: no magnetometer), else 0 */
} RB02_CompassSnapshot;

void RB02_CompassService_Init(void);
void RB02_CompassService_Loop(void);
void RB02_CompassService_Snapshot(RB02_CompassSnapshot *out);
/* For $RBATT fields 13-16: the calibrated field in body FRD scaled to
 * RB02_COMPASS_NOMINAL_FIELD_UT, and the magnetic heading. false, nothing
 * written, while the TRK screen's MAG would show no heading: no chip, no
 * calibration, or a disturbed stretch over 1 s. */
#define RB02_COMPASS_NOMINAL_FIELD_UT 50.0f
bool RB02_CompassService_Field(float fieldUt[3], float *heading);
void RB02_CompassService_Command(RB02_CompassCommand cmd);
/* Settings -> Compass filtering: 0 none .. RB02_COMPASS_FILTER_MAX, applied and saved by the loop */
void RB02_CompassService_SetFilter(uint8_t level);
/* 0..RB02_COMPASS_MOUNTINGS - 1, applied and saved by the loop. Clears the skew, as MOUNT_NEXT */
void RB02_CompassService_SetMounting(uint8_t mounting);
#endif

#endif
