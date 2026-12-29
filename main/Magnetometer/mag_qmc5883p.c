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
 * mag_qmc5883p.c
 * QST QMC5883P at 0x2C (the newer GY-271 boards). The only magnetometer flown
 * on RB so far (RB-01, the test aircraft). Register sequence from roastbeef
 * sensors/mag_qmc5883.go and sensors/gy85.go: 50 Hz continuous, OSR 8/8,
 * 8 G range.
 */
#include "RB_Mag.h"

#define QMC5883P_ADDR 0x2C
#define QMC5883P_REG_CHIP_ID 0x00
#define QMC5883P_REG_DATA 0x01 /* X, Y, Z signed little-endian */
#define QMC5883P_REG_STATUS 0x09 /* bit0 DRDY, bit1 OVFL */
#define QMC5883P_REG_CTRL1 0x0A /* [OSR2 7:6][OSR1 5:4][ODR 3:2][MODE 1:0] */
#define QMC5883P_REG_CTRL2 0x0B /* RNG bits 3:2 */
#define QMC5883P_REG_SIGN_DEF 0x29
#define QMC5883P_CHIP_ID 0x80
#define QMC5883P_SIGN_DEF_VAL 0x06
/* OSR2 8 (0x03<<6), OSR1 8 (0x00<<4), ODR 50 Hz (0x01<<2), normal mode (0x01) */
#define QMC5883P_CTRL1_VAL 0xC5
/* 8 G range: 3750 LSB/G, 1 G = 100 uT */
#define QMC5883P_CTRL2_VAL 0x08
#define QMC5883P_UT_PER_LSB (100.0f / 3750.0f)

static bool qmc_probe(const rb_mag_bus_t *bus)
{
    uint8_t id = 0;
    if (bus->read(bus->ctx, QMC5883P_ADDR, QMC5883P_REG_CHIP_ID, &id, 1) != RB_MAG_OK)
    {
        return false;
    }
    return id == QMC5883P_CHIP_ID;
}

static int qmc_init(const rb_mag_bus_t *bus, rb_mag_state_t *st)
{
    *st = (rb_mag_state_t){0};
    static const uint8_t seq[][2] = {
        {QMC5883P_REG_SIGN_DEF, QMC5883P_SIGN_DEF_VAL},
        {QMC5883P_REG_CTRL2, QMC5883P_CTRL2_VAL},
        {QMC5883P_REG_CTRL1, QMC5883P_CTRL1_VAL},
    };
    for (unsigned i = 0; i < sizeof(seq) / sizeof(seq[0]); i++)
    {
        if (bus->write(bus->ctx, QMC5883P_ADDR, seq[i][0], &seq[i][1], 1) != RB_MAG_OK)
            return RB_MAG_ERR_BUS;
    }
    return RB_MAG_OK;
}

static float qmc_axis(const uint8_t *b)
{
    int16_t raw = (int16_t)((uint16_t)b[1] << 8 | b[0]);
    return (float)raw * QMC5883P_UT_PER_LSB;
}

static int qmc_read(const rb_mag_bus_t *bus, rb_mag_state_t *st, float ut[3])
{
    uint8_t status = 0;
    if (bus->read(bus->ctx, QMC5883P_ADDR, QMC5883P_REG_STATUS, &status, 1) != RB_MAG_OK)
        return RB_MAG_ERR_BUS;
    if ((status & 0x01) == 0)
    {
        if (!st->haveLast)
            return RB_MAG_NO_DATA;
        ut[0] = st->last[0];
        ut[1] = st->last[1];
        ut[2] = st->last[2];
        return RB_MAG_OK;
    }
    if (status & 0x02)
        return RB_MAG_ERR_OVERFLOW;

    uint8_t d[6];
    if (bus->read(bus->ctx, QMC5883P_ADDR, QMC5883P_REG_DATA, d, sizeof(d)) != RB_MAG_OK)
        return RB_MAG_ERR_BUS;
    st->last[0] = ut[0] = qmc_axis(&d[0]);
    st->last[1] = ut[1] = qmc_axis(&d[2]);
    st->last[2] = ut[2] = qmc_axis(&d[4]);
    st->haveLast = true;
    return RB_MAG_OK;
}

const rb_mag_driver_t rb_mag_qmc5883p = {
    .name = "QMC5883P",
    .addr = QMC5883P_ADDR,
    .sample_hz = 50,
    .probe = qmc_probe,
    .init = qmc_init,
    .read = qmc_read,
};
