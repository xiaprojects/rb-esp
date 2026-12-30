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
 * RB02_HeadingSource.c
 * The TRK screen's MAG / TRK / GYR state machine. See RB02_HeadingSource.h.
 */
#include "RB02_HeadingSource.h"
#include <math.h>

static int16_t wrap360(long v)
{
    v %= 360;
    if (v < 0)
        v += 360;
    return (int16_t)v;
}

static int16_t wrap180(long v)
{
    v = wrap360(v);
    if (v > 180)
        v -= 360;
    return (int16_t)v;
}

static int16_t gyro_heading(const RB02_HeadingSource *s, const RB02_HeadingInputs *in)
{
    return wrap360(lroundf(in->gyroYaw + (float)s->gyroCorrection));
}

void RB02_HeadingSource_Init(RB02_HeadingSource *s, bool magBuilt, uint8_t storedMode, bool magChipAtBoot)
{
    *s = (RB02_HeadingSource){0};
    s->magBuilt = magBuilt;
    switch (storedMode)
    {
    case RB02_HDG_SRC_MAG:
        s->mode = magBuilt ? RB02_HDG_SRC_MAG : RB02_HDG_SRC_TRK;
        s->chosen = true;
        break;
    case RB02_HDG_SRC_TRK:
    case RB02_HDG_SRC_GYR:
        s->mode = (RB02_HeadingSourceMode)storedMode;
        s->chosen = true;
        break;
    default:
        s->mode = (magBuilt && magChipAtBoot) ? RB02_HDG_SRC_MAG : RB02_HDG_SRC_TRK;
        break;
    }
}

void RB02_HeadingSource_WithoutGps(RB02_HeadingSource *s)
{
    s->noGps = true;
    if (s->mode == RB02_HDG_SRC_TRK)
        s->mode = s->magBuilt ? RB02_HDG_SRC_MAG : RB02_HDG_SRC_GYR;
}

void RB02_HeadingSource_GyroState(RB02_HeadingSource *s, bool valid)
{
    s->gyroValid = valid;
    if (valid)
    {
        s->gyroSeen = true;
        return;
    }
    if (s->gyroSeen)
        s->gyroLost = true;
    /* The aircraft can turn before the gyro is back: what is shown now aligns nothing then */
    s->haveLastShown = false;
}

static void enter_gyro(RB02_HeadingSource *s, const RB02_HeadingInputs *in)
{
    s->mode = RB02_HDG_SRC_GYR;
    if (!s->gyroValid)
        s->gyroLost = true;
    /* Continue from what the pilot was looking at: no jump */
    else if (s->haveLastShown)
    {
        s->gyroCorrection = wrap180(lroundf((float)s->lastShown - in->gyroYaw));
        s->gyroLost = false;
    }
}

bool RB02_HeadingSource_Set(RB02_HeadingSource *s, const RB02_HeadingInputs *in, RB02_HeadingSourceMode mode)
{
    if ((mode == RB02_HDG_SRC_MAG && !s->magBuilt) || (mode == RB02_HDG_SRC_TRK && s->noGps))
        return false;
    RB02_HeadingSource_GyroState(s, in->gyroValid);
    s->chosen = true;
    if (mode == RB02_HDG_SRC_GYR && s->mode != RB02_HDG_SRC_GYR)
        enter_gyro(s, in);
    s->mode = mode;
    return true;
}

RB02_HeadingSourceMode RB02_HeadingSource_Cycle(RB02_HeadingSource *s, const RB02_HeadingInputs *in)
{
    RB02_HeadingSourceMode next = s->mode;
    switch (s->mode)
    {
    case RB02_HDG_SRC_MAG:
        next = s->noGps ? RB02_HDG_SRC_GYR : RB02_HDG_SRC_TRK;
        break;
    case RB02_HDG_SRC_TRK:
        next = RB02_HDG_SRC_GYR;
        break;
    case RB02_HDG_SRC_GYR:
    default:
        if (s->magBuilt)
            next = RB02_HDG_SRC_MAG;
        else if (!s->noGps)
            next = RB02_HDG_SRC_TRK;
        break;
    }
    RB02_HeadingSource_Set(s, in, next);
    return s->mode;
}

bool RB02_HeadingSource_Nudge(RB02_HeadingSource *s, int16_t delta)
{
    if (s->mode != RB02_HDG_SRC_GYR || !s->gyroValid)
        return false;
    s->gyroLost = false;
    s->gyroCorrection = wrap180((long)s->gyroCorrection + delta);
    return true;
}

/* MAG: the chip on the device when it answers, else the master's compass */
static RB02_HeadingReason mag_heading(const RB02_HeadingInputs *in, int16_t *heading)
{
    if (in->magChipPresent)
    {
        if (!in->magCalibrated)
            return RB02_HDG_MAG_NOT_CAL;
        if (!in->magValid || isnan(in->magHeading))
            return RB02_HDG_MAG_INVALID;
        *heading = wrap360(lroundf(in->magHeading));
        return RB02_HDG_OK;
    }
    if (in->magRemoteValid && !isnan(in->magRemoteHeading))
    {
        *heading = wrap360(lroundf(in->magRemoteHeading));
        return RB02_HDG_OK;
    }
    return in->magRemoteBuilt ? RB02_HDG_MAG_NO_DATA : RB02_HDG_MAG_NO_CHIP;
}

RB02_HeadingDisplay RB02_HeadingSource_Update(RB02_HeadingSource *s, const RB02_HeadingInputs *in)
{
    RB02_HeadingDisplay d = {0};
    d.reason = RB02_HDG_OK;
    RB02_HeadingSource_GyroState(s, in->gyroValid);
    if (!s->chosen && s->magBuilt && s->mode != RB02_HDG_SRC_MAG)
    {
        int16_t h;
        if (mag_heading(in, &h) == RB02_HDG_OK)
        {
            /* Once: from here on it is MAG, as if the pilot had chosen it */
            s->mode = RB02_HDG_SRC_MAG;
            s->chosen = true;
        }
    }
    switch (s->mode)
    {
    case RB02_HDG_SRC_MAG:
        d.reason = mag_heading(in, &d.heading);
        break;
    case RB02_HDG_SRC_TRK:
        if (!in->gpsValid)
            d.reason = RB02_HDG_TRK_NO_FIX;
        else if (!(in->gpsSpeedKmh > RB02_HDG_TRK_MIN_SPEED_KMH))
            d.reason = RB02_HDG_TRK_SLOW;
        else
        {
            d.heading = wrap360(lroundf(in->gpsTrack));
            /* Keep the gyro aligned to the track, as the screen always did */
            if (s->gyroValid)
            {
                s->gyroCorrection = wrap180(lroundf(in->gpsTrack - in->gyroYaw));
                s->gyroLost = false;
            }
        }
        break;
    case RB02_HDG_SRC_GYR:
    default:
        if (!s->gyroValid)
            d.reason = RB02_HDG_GYR_NO_DATA;
        else if (s->gyroLost)
            d.reason = RB02_HDG_GYR_ALIGN;
        else
            d.heading = gyro_heading(s, in);
        break;
    }
    d.valid = (d.reason == RB02_HDG_OK);
    if (d.valid && s->gyroValid)
    {
        s->lastShown = d.heading;
        s->haveLastShown = true;
    }
    d.label = RB02_HeadingSource_Label(s->mode, d.reason);
    return d;
}

const char *RB02_HeadingSource_ModeName(RB02_HeadingSourceMode mode)
{
    switch (mode)
    {
    case RB02_HDG_SRC_MAG:
        return "MAG";
    case RB02_HDG_SRC_TRK:
        return "TRK";
    case RB02_HDG_SRC_GYR:
        return "GYR";
    }
    return "?";
}

bool RB02_HeadingSource_Inop(RB02_HeadingReason reason)
{
    switch (reason)
    {
    case RB02_HDG_TRK_NO_FIX:
    case RB02_HDG_MAG_NOT_CAL:
    case RB02_HDG_MAG_NO_CHIP:
    case RB02_HDG_MAG_NO_DATA:
    case RB02_HDG_GYR_NO_DATA:
        return true;
    default:
        return false;
    }
}

const char *RB02_HeadingSource_Label(RB02_HeadingSourceMode mode, RB02_HeadingReason reason)
{
    switch (reason)
    {
    case RB02_HDG_MAG_NO_CHIP:
        return "MAG NO CHIP";
    case RB02_HDG_MAG_NO_DATA:
        return "MAG NO DATA";
    case RB02_HDG_MAG_NOT_CAL:
        return "MAG NOT CAL";
    case RB02_HDG_MAG_INVALID:
        return "MAG INVALID";
    case RB02_HDG_TRK_NO_FIX:
        return "GPS TRACK NO FIX";
    case RB02_HDG_TRK_SLOW:
        return "GPS TRACK SLOW";
    case RB02_HDG_GYR_NO_DATA:
        return "GYRO NO DATA";
    case RB02_HDG_GYR_ALIGN:
        return "GYRO ALIGN";
    case RB02_HDG_OK:
    default:
        break;
    }
    switch (mode)
    {
    case RB02_HDG_SRC_MAG:
        return "MAG";
    case RB02_HDG_SRC_TRK:
        return "GPS TRACK";
    case RB02_HDG_SRC_GYR:
    default:
        return "GYRO";
    }
}
