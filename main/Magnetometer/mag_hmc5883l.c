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
 * mag_hmc5883l.c
 * Honeywell HMC5883L at 0x1E: the magnetometer of the original GY-85 (with
 * the ITG-3205 gyro and the ADXL345 accelerometer, which RB leaves alone: the
 * attitude comes from the QMI8658) and of the early GY-271. Register sequence
 * from roastbeef sensors/mag_hmc5883l.go: 8-sample average, 30 Hz continuous,
 * +/-1.3 G.
 *
 * Two traps: the data registers run X, Z, Y (not X, Y, Z), big-endian, and a
 * saturated axis reads -4096 rather than setting a status bit.
 */
#include "RB_Mag.h"

#define HMC5883L_ADDR 0x1E
#define HMC5883L_REG_CONFIG_A 0x00 /* [avg 6:5][ODR 4:2][mode 1:0] */
#define HMC5883L_REG_CONFIG_B 0x01 /* [gain 7:5] */
#define HMC5883L_REG_MODE 0x02
#define HMC5883L_REG_DATA 0x03   /* X, Z, Y signed big-endian */
#define HMC5883L_REG_STATUS 0x09 /* bit0 RDY */
#define HMC5883L_REG_ID 0x0A     /* "H43" in 0x0A..0x0C */
/* 8-sample average (0x03<<5), 30 Hz (0x05<<2), normal measurement */
#define HMC5883L_CONFIG_A_VAL 0x74
/* +/-1.3 G: 1090 LSB/G, 1 G = 100 uT */
#define HMC5883L_CONFIG_B_VAL 0x20
#define HMC5883L_MODE_CONTINUOUS 0x00
#define HMC5883L_OVERFLOW (-4096)
#define HMC5883L_UT_PER_LSB (100.0f / 1090.0f)

static bool hmc_probe(const rb_mag_bus_t *bus)
{
    uint8_t id[3] = {0};
    if (bus->read(bus->ctx, HMC5883L_ADDR, HMC5883L_REG_ID, id, sizeof(id)) != RB_MAG_OK)
    {
        return false;
    }
    return id[0] == 'H' && id[1] == '4' && id[2] == '3';
}

static int hmc_init(const rb_mag_bus_t *bus, rb_mag_state_t *st)
{
    *st = (rb_mag_state_t){0};
    static const uint8_t seq[][2] = {
        {HMC5883L_REG_CONFIG_A, HMC5883L_CONFIG_A_VAL},
        {HMC5883L_REG_CONFIG_B, HMC5883L_CONFIG_B_VAL},
        {HMC5883L_REG_MODE, HMC5883L_MODE_CONTINUOUS},
    };
    for (unsigned i = 0; i < sizeof(seq) / sizeof(seq[0]); i++)
    {
        if (bus->write(bus->ctx, HMC5883L_ADDR, seq[i][0], &seq[i][1], 1) != RB_MAG_OK)
            return RB_MAG_ERR_BUS;
    }
    return RB_MAG_OK;
}

static int16_t hmc_be16(const uint8_t *b)
{
    return (int16_t)((uint16_t)b[0] << 8 | b[1]);
}

static int hmc_read(const rb_mag_bus_t *bus, rb_mag_state_t *st, float ut[3])
{
    uint8_t status = 0;
    if (bus->read(bus->ctx, HMC5883L_ADDR, HMC5883L_REG_STATUS, &status, 1) != RB_MAG_OK)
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

    /* One burst: the chip holds the data registers until all six are read */
    uint8_t d[6];
    if (bus->read(bus->ctx, HMC5883L_ADDR, HMC5883L_REG_DATA, d, sizeof(d)) != RB_MAG_OK)
        return RB_MAG_ERR_BUS;
    int16_t x = hmc_be16(&d[0]);
    int16_t z = hmc_be16(&d[2]);
    int16_t y = hmc_be16(&d[4]);
    if (x == HMC5883L_OVERFLOW || y == HMC5883L_OVERFLOW || z == HMC5883L_OVERFLOW)
        return RB_MAG_ERR_OVERFLOW;

    st->last[0] = ut[0] = (float)x * HMC5883L_UT_PER_LSB;
    st->last[1] = ut[1] = (float)y * HMC5883L_UT_PER_LSB;
    st->last[2] = ut[2] = (float)z * HMC5883L_UT_PER_LSB;
    st->haveLast = true;
    return RB_MAG_OK;
}

const rb_mag_driver_t rb_mag_hmc5883l = {
    .name = "HMC5883L",
    .addr = HMC5883L_ADDR,
    .sample_hz = 30,
    .probe = hmc_probe,
    .init = hmc_init,
    .read = hmc_read,
};
