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
 * RB_MagRegistry.c
 * The list of magnetometer drivers, the probe at boot, and the read loop that
 * gives up a chip that stops answering and probes again later. No I2C here: the
 * bus comes in as rb_mag_bus_t.
 */
#include "RB_Mag.h"
#include <stddef.h>

/* Probe order: the first chip whose ID matches is used. The addresses differ
 * (0x30, 0x2C, 0x0D, 0x1E), so the order only matters with two chips fitted.
 * A GY-85 carries one of the last three, depending on its revision; its gyro
 * (0x68) and accelerometer (0x53) are never touched. */
static const rb_mag_driver_t *const rb_mag_drivers[] = {
    &rb_mag_mmc5883ma,
    &rb_mag_qmc5883p,
    &rb_mag_qmc5883l,
    &rb_mag_hmc5883l,
    /* Last: behind an MPU-9250 it needs the MPU's bypass, which its probe opens */
    &rb_mag_ak8963,
};

const rb_mag_driver_t *const *RB_MagRegistry_Drivers(uint8_t *count)
{
    if (count)
        *count = (uint8_t)(sizeof(rb_mag_drivers) / sizeof(rb_mag_drivers[0]));
    return rb_mag_drivers;
}

void RB_MagRegistry_Init(rb_mag_registry_t *reg)
{
    *reg = (rb_mag_registry_t){0};
}

bool RB_MagRegistry_Probe(rb_mag_registry_t *reg, const rb_mag_bus_t *bus, uint32_t nowMs)
{
    bool first = !reg->probedOnce;
    reg->probedOnce = true;
    reg->lastProbeMs = nowMs;
    reg->online = false;
    reg->failures = 0;

    /* A chip that was found before is tried first */
    const rb_mag_driver_t *previous = reg->driver;
    if (previous != NULL && previous->probe(bus) && previous->init(bus, &reg->st) == RB_MAG_OK)
    {
        reg->online = true;
        return true;
    }

    uint8_t n = 0;
    const rb_mag_driver_t *const *list = RB_MagRegistry_Drivers(&n);
    for (uint8_t i = 0; i < n; i++)
    {
        const rb_mag_driver_t *d = list[i];
        if (d == previous)
            continue;
        if (!d->probe(bus))
            continue;
        if (d->init(bus, &reg->st) != RB_MAG_OK)
            continue;
        reg->driver = d;
        reg->online = true;
        if (first)
            reg->detectedAtBoot = true;
        return true;
    }
    return false;
}

int RB_MagRegistry_Poll(rb_mag_registry_t *reg, const rb_mag_bus_t *bus, uint32_t nowMs, float ut[3])
{
    if (!reg->online)
    {
        if (reg->probedOnce && (uint32_t)(nowMs - reg->lastProbeMs) < RB_MAG_REPROBE_MS)
            return RB_MAG_ERR_OFFLINE;
        if (!RB_MagRegistry_Probe(reg, bus, nowMs))
            return RB_MAG_ERR_OFFLINE;
    }

    int r = reg->driver->read(bus, &reg->st, ut);
    if (r == RB_MAG_OK)
    {
        reg->failures = 0;
        reg->samples++;
        return RB_MAG_OK;
    }
    if (r == RB_MAG_NO_DATA)
    {
        return r;
    }

    reg->readErrors++;
    if (++reg->failures >= RB_MAG_MAX_FAILURES)
    {
        reg->online = false;
        reg->lostCount++;
        reg->lastProbeMs = nowMs;
        reg->failures = 0;
    }
    return r;
}
