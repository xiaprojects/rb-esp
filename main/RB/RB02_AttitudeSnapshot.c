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
 * RB02_AttitudeSnapshot.c - see RB02_AttitudeSnapshot.h
 */
#include "RB02_AttitudeSnapshot.h"
#include "freertos/FreeRTOS.h"

extern float AttitudeBalanceAlphaAerobatics;

static RB02_AttitudeSnapshot shared = {.gFactor = 1.0f}; /* as GFactor before the first sample */
static portMUX_TYPE sharedMux = portMUX_INITIALIZER_UNLOCKED;

void RB02_Attitude_Publish(uint32_t sampleMs, uint8_t valid)
{
    RB02_AttitudeSnapshot next = {
        .pitch = AttitudePitch,
        .roll = AttitudeRoll,
        .yaw = AttitudeYaw,
        .turnRate = AttitudeYawDegreePerSecond,
        .accel = AccelFiltered,
        .gyro = {GyroFiltered.x + GyroBias.x, GyroFiltered.y + GyroBias.y, GyroFiltered.z + GyroBias.z},
        .gyroFiltered = GyroFiltered,
        .gyroBias = GyroBias,
        .accelRaw = Accel,
        .gyroRaw = Gyro,
        .gFactor = GFactor,
        .beta = AttitudeBalanceAlphaAerobatics,
        .sampleMs = sampleMs,
        .valid = valid,
    };
    portENTER_CRITICAL(&sharedMux);
    shared = next;
    portEXIT_CRITICAL(&sharedMux);
}

void RB02_Attitude_Get(RB02_AttitudeSnapshot *out)
{
    portENTER_CRITICAL(&sharedMux);
    *out = shared;
    portEXIT_CRITICAL(&sharedMux);
}
