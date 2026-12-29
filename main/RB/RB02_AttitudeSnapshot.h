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
 * RB02_AttitudeSnapshot.h
 * 1.7.5 #160 The attitude as one consistent set. The driver task computes pitch,
 * roll and the rest in separate globals (RB02_DriverFactory.h) and publishes them
 * together after each sample. Those globals are its own working state: every other
 * task takes a copy with RB02_Attitude_Get() and never reads them one by one.
 */
#ifndef RB02_ATTITUDE_SNAPSHOT_H
#define RB02_ATTITUDE_SNAPSHOT_H
#include "RB02_DriverFactory.h"

typedef struct
{
    float pitch;     /* degrees, AttitudePitch */
    float roll;      /* degrees, AttitudeRoll */
    float yaw;       /* degrees, AttitudeYaw */
    float turnRate;  /* degrees/second, AttitudeYawDegreePerSecond */
    IMUdata accel;   /* g, AccelFiltered */
    IMUdata gyro;    /* degrees/second, GyroFiltered + GyroBias */
    IMUdata gyroFiltered; /* degrees/second, before the bias; 0 while the IMU has not answered */
    IMUdata gyroBias;
    IMUdata accelRaw;
    IMUdata gyroRaw;
    float gFactor;
    float beta;        /* AttitudeBalanceAlphaAerobatics */
    uint32_t sampleMs; /* esp_timer time of the sample, 0 = none yet */
    uint8_t valid;     /* the sample may be shown. How old it is, the reader judges */
} RB02_AttitudeSnapshot;

/* Driver task only: the globals as they are now, from the sample of sampleMs */
void RB02_Attitude_Publish(uint32_t sampleMs, uint8_t valid);
/* Any task. The lock is held for the copy only */
void RB02_Attitude_Get(RB02_AttitudeSnapshot *out);
#endif
