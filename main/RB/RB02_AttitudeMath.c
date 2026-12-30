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
 * RB02_AttitudeMath.c
 * See RB02_AttitudeMath.h
 */
#include "RB02_AttitudeMath.h"
#include <math.h>

#define RB02_ATT_RAD2DEG (180.0f / 3.14159265f)

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

void RB02_Att_EulerAviation(const float q[4], float *pitch, float *roll, float *yaw)
{
    const float w = q[0], x = q[1], y = q[2], z = q[3];
    // R = Rz(yaw) Rx(pitch) Ry(roll): R[2][1] = sin(pitch),
    // R[2][0] = -cos(pitch) sin(roll), R[2][2] = cos(pitch) cos(roll),
    // R[0][1] = -sin(yaw) cos(pitch), R[1][1] = cos(yaw) cos(pitch)
    *pitch = asinf(clampf(2.0f * (y * z + w * x), -1.0f, 1.0f)) * RB02_ATT_RAD2DEG;
    *roll = atan2f(2.0f * (w * y - x * z), 1.0f - 2.0f * (x * x + y * y)) * RB02_ATT_RAD2DEG;
    *yaw = atan2f(2.0f * (w * z - x * y), 1.0f - 2.0f * (x * x + z * z)) * RB02_ATT_RAD2DEG;
}

void RB02_Att_LadderPoint(float pitch, float roll, float alongLine, float below, float *x, float *y)
{
    // The horizon is turned by -roll on the screen, where y is down
    const float s = sinf(roll / RB02_ATT_RAD2DEG), c = cosf(roll / RB02_ATT_RAD2DEG);
    const float down = below + pitch * RB02_ATT_LADDER_PIXELS_PER_DEGREE;
    *x = alongLine * c + down * s;
    *y = down * c - alongLine * s;
}

void RB02_Att_SmoothQuaternion(float qf[4], const float q[4], float factor)
{
    float dot = qf[0] * q[0] + qf[1] * q[1] + qf[2] * q[2] + qf[3] * q[3];
    float n0 = qf[0] * qf[0] + qf[1] * qf[1] + qf[2] * qf[2] + qf[3] * qf[3];
    if (factor <= 0.0f || n0 == 0.0f)
    {
        for (int i = 0; i < 4; i++)
            qf[i] = q[i];
        return;
    }
    // q and -q are the same rotation: average with the nearer one
    float s = dot < 0.0f ? -1.0f : 1.0f;
    float n = 0;
    for (int i = 0; i < 4; i++)
    {
        qf[i] = (qf[i] * factor + s * q[i]) / (factor + 1.0f);
        n += qf[i] * qf[i];
    }
    n = sqrtf(n);
    if (n == 0.0f)
    {
        for (int i = 0; i < 4; i++)
            qf[i] = q[i];
        return;
    }
    for (int i = 0; i < 4; i++)
        qf[i] /= n;
}

void RB02_Att_GpsCompensation(const float q[4], float alongTrack, float rightOfTrack, float body[3])
{
    const float w = q[0], x = q[1], y = q[2], z = q[3];
    // Body to world rotation matrix
    const float R[3][3] = {
        {1.0f - 2.0f * (y * y + z * z), 2.0f * (x * y - w * z), 2.0f * (x * z + w * y)},
        {2.0f * (x * y + w * z), 1.0f - 2.0f * (x * x + z * z), 2.0f * (y * z - w * x)},
        {2.0f * (x * z - w * y), 2.0f * (y * z + w * x), 1.0f - 2.0f * (x * x + y * y)},
    };
    body[0] = body[1] = body[2] = 0.0f;

    // Track direction: the nose projected on the horizon. Near the vertical it
    // is undefined, and so is a GPS track acceleration: no compensation there.
    float hx = R[0][1], hy = R[1][1];
    float hn = sqrtf(hx * hx + hy * hy);
    if (hn < 0.2f)
    {
        return;
    }
    hx /= hn;
    hy /= hn;
    // Right of track: track x up
    const float a[3] = {alongTrack * hx + rightOfTrack * hy, alongTrack * hy - rightOfTrack * hx, 0.0f};
    // World to body: R transposed
    for (int i = 0; i < 3; i++)
        body[i] = R[0][i] * a[0] + R[1][i] * a[1] + R[2][i] * a[2];
}

float RB02_Att_AlphaForLoad(float gLoad, float alphaBase)
{
    alphaBase = clampf(alphaBase, 0.0f, 1.0f);
    float d = fabsf(gLoad - 1.0f);
    float weight;
    if (d <= RB02_ATT_LOAD_FULL)
        weight = 1.0f;
    else if (d >= RB02_ATT_LOAD_ZERO)
        weight = 0.0f;
    else
        weight = (RB02_ATT_LOAD_ZERO - d) / (RB02_ATT_LOAD_ZERO - RB02_ATT_LOAD_FULL);
    return 1.0f - (1.0f - alphaBase) * weight;
}

uint8_t RB02_Att_AgreesWithGravity(const float q[4], const float accel[3])
{
    float norm = sqrtf(accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2]);
    // gravity in the body: third row of the rotation matrix of q
    float up = 2.0f * (q[1] * q[3] - q[0] * q[2]) * accel[0] +
               2.0f * (q[2] * q[3] + q[0] * q[1]) * accel[1] +
               (1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2])) * accel[2];
    // false also when any value is NaN
    return norm > 0.0f && up >= norm * cosf(RB02_ATT_SETTLE_DEG * 3.14159265f / 180.0f);
}

void RB02_GyroCal_Start(RB02_GyroCal *cal, uint16_t windowSamples)
{
    if (windowSamples < 4)
        windowSamples = 4;
    cal->window = windowSamples;
    cal->n = 0;
    for (int i = 0; i < 3; i++)
    {
        cal->sum[i] = 0;
        cal->sumSq[i] = 0;
        cal->sumHalf[i] = 0;
    }
}

RB02_GyroCalResult RB02_GyroCal_Add(RB02_GyroCal *cal, float gx, float gy, float gz)
{
    const float g[3] = {gx, gy, gz};
    const uint16_t half = cal->window / 2;
    for (int i = 0; i < 3; i++)
    {
        cal->sum[i] += g[i];
        cal->sumSq[i] += g[i] * g[i];
        if (cal->n < half)
            cal->sumHalf[i] += g[i];
    }
    cal->n++;
    if (cal->n < cal->window)
        return RB02_GYROCAL_COLLECTING;

    uint8_t notStill = 0, tooLarge = 0, drifting = 0;
    for (int i = 0; i < 3; i++)
    {
        float mean = cal->sum[i] / cal->n;
        float var = cal->sumSq[i] / cal->n - mean * mean;
        float firstHalf = cal->sumHalf[i] / half;
        float secondHalf = (cal->sum[i] - cal->sumHalf[i]) / (cal->n - half);
        cal->mean[i] = mean;
        cal->std[i] = var > 0 ? sqrtf(var) : 0;
        cal->halfDiff[i] = firstHalf - secondHalf;
        notStill |= cal->std[i] > RB02_GYROCAL_MAX_STD;
        tooLarge |= fabsf(mean) > RB02_GYROCAL_MAX_BIAS;
        drifting |= fabsf(cal->halfDiff[i]) > RB02_GYROCAL_MAX_HALF_DIFF;
    }
    // The most telling reason first
    RB02_GyroCalReason reason = notStill ? RB02_GYROCAL_NOT_STILL
                                : tooLarge ? RB02_GYROCAL_TOO_LARGE
                                : drifting ? RB02_GYROCAL_DRIFTING
                                           : RB02_GYROCAL_OK;
    cal->reason = reason;
    RB02_GyroCal_Start(cal, cal->window);
    return reason == RB02_GYROCAL_OK ? RB02_GYROCAL_ACCEPTED : RB02_GYROCAL_REJECTED;
}

const char *RB02_GyroCal_ReasonText(RB02_GyroCalReason reason)
{
    switch (reason)
    {
    case RB02_GYROCAL_OK:
        return "ok";
    case RB02_GYROCAL_NOT_STILL:
        return "not still";
    case RB02_GYROCAL_TOO_LARGE:
        return "turning";
    case RB02_GYROCAL_DRIFTING:
        return "rate changing";
    }
    return "?";
}
