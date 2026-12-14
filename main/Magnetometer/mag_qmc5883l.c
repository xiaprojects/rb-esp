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
 * mag_qmc5883l.c
 * QST QMC5883L at 0x0D: the chip on most GY-85 and GY-271 boards sold as
 * "HMC5883L" since the Honeywell part went out of production. Not the same
 * chip as the QMC5883P (0x2C, mag_qmc5883p.c): other address, registers and
 * scale. Register sequence from roastbeef sensors/mag_qmc5883.go: OSR 512,
 * 8 G, 50 Hz continuous.
 *
 * The chip ID register reads 0xFF, which is also what a floating bus or an
 * unused register gives, so the probe checks a second register (SET/RESET
 * period: 0x00 at reset, 0x01 once any driver has run) before anything is
 * written.
 */
#include "RB_Mag.h"

#define QMC5883L_ADDR 0x0D
#define QMC5883L_REG_DATA 0x00    /* X, Y, Z signed little-endian */
#define QMC5883L_REG_STATUS 0x06  /* bit0 DRDY, bit1 OVL, bit2 DOR */
#define QMC5883L_REG_CTRL1 0x09   /* [OSR 7:6][RNG 5:4][ODR 3:2][MODE 1:0] */
#define QMC5883L_REG_CTRL2 0x0A   /* bit7 SOFT_RST */
#define QMC5883L_REG_SET_RST 0x0B /* SET/RESET period, 0x01 recommended */
#define QMC5883L_REG_CHIP_ID 0x0D
#define QMC5883L_CHIP_ID 0xFF
#define QMC5883L_SOFT_RESET 0x80
#define QMC5883L_SET_RST_VAL 0x01
/* OSR 512 (0x00<<6), 8 G (0x01<<4), 50 Hz (0x01<<2), continuous (0x01) */
#define QMC5883L_CTRL1_VAL 0x1D
/* 8 G range: 3000 LSB/G, 1 G = 100 uT */
#define QMC5883L_UT_PER_LSB (100.0f / 3000.0f)

static bool qmcl_probe(const rb_mag_bus_t *bus)
{
    uint8_t id = 0;
    if (bus->read(bus->ctx, QMC5883L_ADDR, QMC5883L_REG_CHIP_ID, &id, 1) != RB_MAG_OK)
        return false;
    if (id != QMC5883L_CHIP_ID)
        return false;
    uint8_t setRst = 0xFF;
    if (bus->read(bus->ctx, QMC5883L_ADDR, QMC5883L_REG_SET_RST, &setRst, 1) != RB_MAG_OK)
        return false;
    return setRst <= QMC5883L_SET_RST_VAL;
}

static int qmcl_write(const rb_mag_bus_t *bus, uint8_t reg, uint8_t v)
{
    return bus->write(bus->ctx, QMC5883L_ADDR, reg, &v, 1);
}

static int qmcl_init(const rb_mag_bus_t *bus, rb_mag_state_t *st)
{
    *st = (rb_mag_state_t){0};
    if (qmcl_write(bus, QMC5883L_REG_CTRL2, QMC5883L_SOFT_RESET) != RB_MAG_OK)
        return RB_MAG_ERR_BUS;
    bus->delay_ms(bus->ctx, 5);
    if (qmcl_write(bus, QMC5883L_REG_SET_RST, QMC5883L_SET_RST_VAL) != RB_MAG_OK)
        return RB_MAG_ERR_BUS;
    if (qmcl_write(bus, QMC5883L_REG_CTRL1, QMC5883L_CTRL1_VAL) != RB_MAG_OK)
        return RB_MAG_ERR_BUS;
    return RB_MAG_OK;
}

static float qmcl_axis(const uint8_t *b)
{
    int16_t raw = (int16_t)((uint16_t)b[1] << 8 | b[0]);
    return (float)raw * QMC5883L_UT_PER_LSB;
}

static int qmcl_read(const rb_mag_bus_t *bus, rb_mag_state_t *st, float ut[3])
{
    uint8_t status = 0;
    if (bus->read(bus->ctx, QMC5883L_ADDR, QMC5883L_REG_STATUS, &status, 1) != RB_MAG_OK)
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
    if (bus->read(bus->ctx, QMC5883L_ADDR, QMC5883L_REG_DATA, d, sizeof(d)) != RB_MAG_OK)
        return RB_MAG_ERR_BUS;
    st->last[0] = ut[0] = qmcl_axis(&d[0]);
    st->last[1] = ut[1] = qmcl_axis(&d[2]);
    st->last[2] = ut[2] = qmcl_axis(&d[4]);
    st->haveLast = true;
    return RB_MAG_OK;
}

const rb_mag_driver_t rb_mag_qmc5883l = {
    .name = "QMC5883L",
    .addr = QMC5883L_ADDR,
    .sample_hz = 50,
    .probe = qmcl_probe,
    .init = qmcl_init,
    .read = qmcl_read,
};
