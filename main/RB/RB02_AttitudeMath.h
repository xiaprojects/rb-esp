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
 * RB02_AttitudeMath.h
 * Pure attitude math around the Madgwick filter: no I/O, no globals, host tested
 * (test/host/test_attitude.c).
 *
 * Frame: the one getAttitude() (QMI8658.c) feeds to Madgwick_UpdateIMU():
 *   x = right wing   (AccelFiltered.y)
 *   y = nose         (AccelFiltered.z)
 *   z = up           (AccelFiltered.x)
 * The quaternion q[4] = {q0, q1, q2, q3} of madgwick.c rotates body into world.
 */
#ifndef RB02_ATTITUDE_MATH_H
#define RB02_ATTITUDE_MATH_H

#include <stdint.h>

/*
 * 1.7.4 Aviation Euler angles, in degrees: heading, then pitch, then roll, as
 * the G5 and every attitude indicator. Pitch is in [-90, 90], roll and yaw in
 * (-180, 180]. Roll is positive right wing down, pitch positive nose up.
 * Until 1.7.3 getAttitude() decomposed heading, roll, pitch instead: roll could
 * not pass 90 and inverted flight came out as pitch beyond 90 (2026-12-12 flight).
 */
void RB02_Att_EulerAviation(const float q[4], float *pitch, float *roll, float *yaw);

/*
 * Where a point of the pitch ladder is on the screen, in pixels from the aircraft
 * symbol, x to the right and y down. alongLine and below give the point on the
 * ladder: from its middle along the horizon, and below the horizon. The ladder
 * turns about the aircraft symbol with the horizon, and pitch moves it at right
 * angles to the horizon, so at every bank the symbol is on the pitch it reads.
 */
#define RB02_ATT_LADDER_PIXELS_PER_DEGREE 4
void RB02_Att_LadderPoint(float pitch, float roll, float alongLine, float below, float *x, float *y);

/*
 * Low pass of the displayed attitude, done on the quaternion so that it never
 * sweeps the long way round when roll crosses 180 or pitch crosses 90.
 * factor is FilterMoltiplierOutput: 0 = no filtering. qf all zero = not started.
 */
void RB02_Att_SmoothQuaternion(float qf[4], const float q[4], float factor);

/*
 * GPS acceleration to remove from the accelerometer, in the body frame above,
 * in g. alongTrack and rightOfTrack are the horizontal accelerations derived
 * from GPS (GPSAccelerationForAttitudeCompensation, GPSLateralYAcceleration).
 * They are world quantities, so they are rotated into the body with the
 * current estimate: in a coordinated turn the centripetal acceleration is
 * mostly on the body vertical axis, not the lateral one.
 */
void RB02_Att_GpsCompensation(const float q[4], float alongTrack, float rightOfTrack, float body[3]);

/*
 * AttitudeBalanceAlphaAerobatics for a load factor: Madgwick uses
 * beta = 1 - alpha. The accelerometer is trusted (beta = 1 - alphaBase) only
 * near 1 g, and not at all from RB02_ATT_LOAD_ZERO away from it: at the top of
 * a manoeuvre (0.3 g) or in a pull it does not point at gravity.
 */
#define RB02_ATT_LOAD_FULL 0.10f
#define RB02_ATT_LOAD_ZERO 0.40f
float RB02_Att_AlphaForLoad(float gLoad, float alphaBase);

/*
 * 1.7.5 #158 The IMU can stop in flight. The attitude is INOP when the last valid
 * sample is older than MAX_AGE: 1 s less one display tick (100 ms).
 * After a gap longer than MAX_GAP the turn in between is unknown: the attitude
 * must agree with gravity within SETTLE_DEG for SETTLE_S before it is shown
 * again (as rb-remote-sensor, rs_ahrs.h).
 */
#define RB02_ATT_MAX_AGE_MS 900
#define RB02_ATT_MAX_GAP_MS 500
#define RB02_ATT_SETTLE_S 3.0f
#define RB02_ATT_SETTLE_DEG 5.0f
/* 1 when the up axis of q is within SETTLE_DEG of the accelerometer accel[3], body frame above, in g */
uint8_t RB02_Att_AgreesWithGravity(const float q[4], const float accel[3]);

/*
 * Gyro bias calibration: the mean of a window of samples, accepted only if the
 * aircraft was not rotating. With the engine running the gyro noise is about
 * 0.1 deg/s; a taxi turn is several deg/s.
 * MAX_BIAS is the largest zero-rate offset of the QMI8658 units in the field,
 * up to 15 deg/s, not a turn detector: a steady turn below it cannot be told
 * from an offset and is taken as bias. A turn being entered or left is caught
 * by MAX_HALF_DIFF, an uneven one by MAX_STD.
 */
#define RB02_GYROCAL_MAX_STD 0.30f       /* deg/s, per axis, sample standard deviation */
#define RB02_GYROCAL_MAX_BIAS 15.0f      /* deg/s, per axis, |mean|: the sensor offset */
#define RB02_GYROCAL_MAX_HALF_DIFF 0.20f /* deg/s, per axis, first half mean - second half mean */
#define RB02_GYROCAL_WINDOW_MS 5000

typedef enum
{
    RB02_GYROCAL_COLLECTING = 0,
    RB02_GYROCAL_ACCEPTED,
    RB02_GYROCAL_REJECTED,
} RB02_GyroCalResult;

typedef enum
{
    RB02_GYROCAL_OK = 0,
    RB02_GYROCAL_NOT_STILL,  /* standard deviation too high: vibration or manoeuvring */
    RB02_GYROCAL_TOO_LARGE,  /* mean too large: turning */
    RB02_GYROCAL_DRIFTING,   /* the two halves disagree: the rate is changing */
} RB02_GyroCalReason;

typedef struct
{
    uint16_t window;   /* samples per window */
    uint16_t n;        /* samples so far */
    float sum[3];
    float sumSq[3];
    float sumHalf[3];  /* sum of the first window/2 samples */
    /* Last completed window */
    float mean[3];
    float std[3];
    float halfDiff[3];
    RB02_GyroCalReason reason;
} RB02_GyroCal;

void RB02_GyroCal_Start(RB02_GyroCal *cal, uint16_t windowSamples);
/* Adds one sample in deg/s. When a window completes, its verdict is returned and
 * the next window starts: mean[] holds the bias estimate when ACCEPTED. */
RB02_GyroCalResult RB02_GyroCal_Add(RB02_GyroCal *cal, float gx, float gy, float gz);
const char *RB02_GyroCal_ReasonText(RB02_GyroCalReason reason);

#endif
