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
 * RB02_HeadingSource.h
 * The TRK screen's heading source: MAG (magnetometer), TRK (GPS track) or GYR
 * (directional gyro), chosen by the pilot with a centre tap. Pure C, no LVGL:
 * the screen asks Update() what to draw. Host tested (test/host/test_compass.c).
 *
 * - The centre tap cycles MAG -> TRK -> GYR -> MAG (TRK -> GYR -> TRK on a
 *   build without RB_ENABLE_MAG; MAG -> GYR -> MAG on one without
 *   RB_ENABLE_GPS, which starts on MAG: RB02_HeadingSource_WithoutGps()).
 * - A source that cannot give a heading shows "---" and says why in the label.
 *   There is no automatic fall-back: the pilot chose it.
 * - Entering GYR sets the gyro correction so the card continues from the value
 *   shown last, with no jump. N/S +-10 act only in GYR.
 * - GYR needs the attitude. While it is out the screen shows "GYRO NO DATA" and
 *   INOP; after that "GYRO ALIGN", because the turn made meanwhile is unknown,
 *   until the pilot aligns it: N/S, or MAG or TRK with a heading and back (#185).
 * - The choice is stored (the caller writes Mode to NVS) and restored at boot.
 *   Nothing stored: MAG if a calibrated chip answered at boot, otherwise TRK
 *   (a NONTOUCH build without the knob can neither change the source nor
 *   reach Settings, so it must not start on a MAG that cannot show anything).
 *   Until the pilot chooses, the screen moves to MAG once, as soon as MAG can
 *   show a heading: a chip calibrated in flight, or a master's compass that
 *   starts arriving after boot. Then it stays there, as if chosen.
 * - MAG is the chip on the device, or, while no chip of its own answers, the
 *   compass a master (RB-01, RB-02) sends in $RBATT (RB_ENABLE_REMOTE_MAG):
 *   the only MAG of an RB-09.
 * TRK is true and MAG is magnetic; the RB-02 has no variation model, and the
 * labels say which one is shown.
 */
#ifndef RB02_HEADING_SOURCE_H
#define RB02_HEADING_SOURCE_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    RB02_HDG_SRC_MAG = 0,
    RB02_HDG_SRC_TRK = 1,
    RB02_HDG_SRC_GYR = 2,
} RB02_HeadingSourceMode;

/* What NVS holds before the pilot has chosen */
#define RB02_HDG_SRC_UNSET 0xFF
/* Minimum ground speed for a GPS track, km/h (as the screen always did) */
#define RB02_HDG_TRK_MIN_SPEED_KMH 5.0f
/* N/S step in GYR, degrees */
#define RB02_HDG_GYR_STEP 10

typedef enum
{
    RB02_HDG_OK = 0,
    RB02_HDG_MAG_NO_CHIP,
    RB02_HDG_MAG_NO_DATA, /* a $RBATT build, no chip and no compass from the master */
    RB02_HDG_MAG_NOT_CAL,
    RB02_HDG_MAG_INVALID,
    RB02_HDG_TRK_NO_FIX,
    RB02_HDG_TRK_SLOW,
    RB02_HDG_GYR_NO_DATA, /* no attitude */
    RB02_HDG_GYR_ALIGN,   /* the attitude was out: the heading is unknown until aligned */
} RB02_HeadingReason;

typedef struct
{
    /* MAG */
    bool magChipPresent;
    bool magCalibrated;
    bool magValid;
    float magHeading;
    /* MAG from the master's $RBATT, used while magChipPresent is false */
    bool magRemoteBuilt; /* the build reads it: no data reads "MAG NO DATA" */
    bool magRemoteValid; /* fresh, with a compass */
    float magRemoteHeading;
    /* TRK */
    bool gpsValid;
    float gpsSpeedKmh;
    float gpsTrack;
    /* GYR: the gyro's own heading, -AttitudeYaw (arbitrary origin) */
    float gyroYaw;
    bool gyroValid; /* the attitude is not INOP */
} RB02_HeadingInputs;

typedef struct
{
    RB02_HeadingSourceMode mode;
    bool magBuilt; /* MAG is in the cycle: a chip or a master's compass can be read */
    bool noGps;    /* TRK is not in the cycle: RB02_HeadingSource_WithoutGps() */
    /* The pilot chose the mode (stored, or a centre tap): no automatic move to MAG */
    bool chosen;
    /* Added to gyroYaw in GYR. The firmware mirrors it to
     * ui.Gyro.AttitudeYawCorrection, which the radar reads. */
    int16_t gyroCorrection;
    bool gyroValid; /* now */
    bool gyroSeen;  /* valid once since power-on */
    bool gyroLost;  /* the attitude was out since the last alignment */
    bool haveLastShown; /* lastShown is of now, the gyro valid since then */
    int16_t lastShown;
} RB02_HeadingSource;

typedef struct
{
    bool valid;            /* false: draw "---", leave the card where it is */
    int16_t heading;       /* [0, 360) when valid */
    RB02_HeadingReason reason;
    const char *label;     /* for Screen_Track_TrackSource */
} RB02_HeadingDisplay;

/* storedMode: the NVS byte (RB02_HDG_SRC_UNSET if none). magChipAtBoot: a chip
 * answered the boot probe and a calibration is stored. */
void RB02_HeadingSource_Init(RB02_HeadingSource *s, bool magBuilt, uint8_t storedMode, bool magChipAtBoot);
/* A build without RB_ENABLE_GPS (the MAG templates): call it after Init(). TRK
 * leaves the cycle; when Init() picked it, MAG takes its place, calibrated or
 * not, so the label says what is missing (GYR if MAG is not built). */
void RB02_HeadingSource_WithoutGps(RB02_HeadingSource *s);
/* Centre tap. Returns the new mode, for the caller to store. */
RB02_HeadingSourceMode RB02_HeadingSource_Cycle(RB02_HeadingSource *s, const RB02_HeadingInputs *in);
/* A command: that source, chosen as with a tap, GYR with no jump too. Already on it: nothing moves.
 * false, and no change, if this build has no such source. */
bool RB02_HeadingSource_Set(RB02_HeadingSource *s, const RB02_HeadingInputs *in, RB02_HeadingSourceMode mode);
/* N/S: +-RB02_HDG_GYR_STEP. Only in GYR with an attitude; returns false otherwise.
 * It aligns: after GYRO ALIGN the heading is back. */
bool RB02_HeadingSource_Nudge(RB02_HeadingSource *s, int16_t delta);
/* The attitude is valid, or not. Call it all the time, not only with the TRK
 * screen open: a loss that nobody saw is a loss too (#185) */
void RB02_HeadingSource_GyroState(RB02_HeadingSource *s, bool valid);
/* What to draw now. Records the value shown, and in TRK keeps the gyro
 * correction aligned to the GPS track, as the screen always did. Moves to MAG
 * while the pilot has not chosen and MAG can show a heading. */
RB02_HeadingDisplay RB02_HeadingSource_Update(RB02_HeadingSource *s, const RB02_HeadingInputs *in);
const char *RB02_HeadingSource_ModeName(RB02_HeadingSourceMode mode);
const char *RB02_HeadingSource_Label(RB02_HeadingSourceMode mode, RB02_HeadingReason reason);
/* The INOP on the TRK screen: the chosen source cannot give a heading. TRK
 * without a fix; MAG without a calibration, a chip or the master's compass; GYR
 * without an attitude. Not GYRO ALIGN (the pilot ends it), GPS TRACK SLOW (a fix, on the ground) nor MAG INVALID (a disturbed
 * stretch, held 1 s): both show "---" and come back by themselves */
bool RB02_HeadingSource_Inop(RB02_HeadingReason reason);

#endif
