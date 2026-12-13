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
 * mag_mmc5883ma.c
 * MEMSIC MMC5883MA at 0x30: an AMR magnetometer measured on demand, with SET/
 * RESET coils that restore the sensing elements after a strong field.
 * Register sequence from roastbeef sensors/mag_mmc5883ma.go. Each read collects
 * the measurement started by the previous one and starts the next; every
 * MMC5883MA_SET_INTERVAL samples a SET pulse is sent instead.
 */
#include "RB_Mag.h"

#define MMC5883MA_ADDR 0x30
#define MMC5883MA_REG_DATA 0x00   /* X, Y, Z unsigned little-endian, 32768 = 0 */
#define MMC5883MA_REG_STATUS 0x07 /* bit0 Meas_M_Done */
#define MMC5883MA_REG_CTRL0 0x08  /* bit0 TM_M, bit3 SET, bit4 RESET */
#define MMC5883MA_REG_CTRL1 0x09  /* bit7 SW_RST, bits 1:0 bandwidth */
#define MMC5883MA_REG_PRODID 0x2F
#define MMC5883MA_PRODUCT_ID 0x0C
#define MMC5883MA_TM_M 0x01
#define MMC5883MA_SET 0x08
#define MMC5883MA_SW_RESET 0x80
#define MMC5883MA_BW_100HZ 0x00     /* 10 ms per measurement */
#define MMC5883MA_UT_PER_LSB 0.025f /* 0.25 mG/LSB */
#define MMC5883MA_NULL 32768
#define MMC5883MA_SET_INTERVAL 600 /* samples between SET pulses (30 s at 20 Hz) */

static int mmc_write(const rb_mag_bus_t *bus, uint8_t reg, uint8_t v)
{
    return bus->write(bus->ctx, MMC5883MA_ADDR, reg, &v, 1);
}

static bool mmc_probe(const rb_mag_bus_t *bus)
{
    uint8_t id = 0;
    if (bus->read(bus->ctx, MMC5883MA_ADDR, MMC5883MA_REG_PRODID, &id, 1) != RB_MAG_OK)
    {
        return false;
    }
    return id == MMC5883MA_PRODUCT_ID;
}

static int mmc_init(const rb_mag_bus_t *bus, rb_mag_state_t *st)
{
    *st = (rb_mag_state_t){0};
    if (mmc_write(bus, MMC5883MA_REG_CTRL1, MMC5883MA_SW_RESET) != RB_MAG_OK)
        return RB_MAG_ERR_BUS;
    bus->delay_ms(bus->ctx, 5);
    if (mmc_write(bus, MMC5883MA_REG_CTRL1, MMC5883MA_BW_100HZ) != RB_MAG_OK)
        return RB_MAG_ERR_BUS;
    if (mmc_write(bus, MMC5883MA_REG_CTRL0, MMC5883MA_SET) != RB_MAG_OK)
        return RB_MAG_ERR_BUS;
    bus->delay_ms(bus->ctx, 1);
    if (mmc_write(bus, MMC5883MA_REG_CTRL0, MMC5883MA_TM_M) != RB_MAG_OK)
        return RB_MAG_ERR_BUS;
    st->measuring = true;
    return RB_MAG_OK;
}

static int mmc_last(const rb_mag_state_t *st, float ut[3])
{
    if (!st->haveLast)
        return RB_MAG_NO_DATA;
    ut[0] = st->last[0];
    ut[1] = st->last[1];
    ut[2] = st->last[2];
    return RB_MAG_OK;
}

static float mmc_axis(const uint8_t *b)
{
    uint16_t raw = (uint16_t)((uint16_t)b[1] << 8 | b[0]);
    return ((float)raw - (float)MMC5883MA_NULL) * MMC5883MA_UT_PER_LSB;
}

static int mmc_read(const rb_mag_bus_t *bus, rb_mag_state_t *st, float ut[3])
{
    if (!st->measuring)
    {
        /* The previous call sent a SET pulse instead of a measurement */
        if (mmc_write(bus, MMC5883MA_REG_CTRL0, MMC5883MA_TM_M) != RB_MAG_OK)
            return RB_MAG_ERR_BUS;
        st->measuring = true;
        return mmc_last(st, ut);
    }
    uint8_t status = 0;
    if (bus->read(bus->ctx, MMC5883MA_ADDR, MMC5883MA_REG_STATUS, &status, 1) != RB_MAG_OK)
        return RB_MAG_ERR_BUS;
    if ((status & 0x01) == 0)
        return mmc_last(st, ut);

    uint8_t d[6];
    if (bus->read(bus->ctx, MMC5883MA_ADDR, MMC5883MA_REG_DATA, d, sizeof(d)) != RB_MAG_OK)
        return RB_MAG_ERR_BUS;
    float x = mmc_axis(&d[0]);
    float y = mmc_axis(&d[2]);
    float z = mmc_axis(&d[4]);

    int err;
    st->sinceSet++;
    if (st->sinceSet >= MMC5883MA_SET_INTERVAL)
    {
        st->sinceSet = 0;
        st->measuring = false;
        err = mmc_write(bus, MMC5883MA_REG_CTRL0, MMC5883MA_SET);
    }
    else
    {
        err = mmc_write(bus, MMC5883MA_REG_CTRL0, MMC5883MA_TM_M);
    }
    if (err != RB_MAG_OK)
        return RB_MAG_ERR_BUS;

    st->last[0] = ut[0] = x;
    st->last[1] = ut[1] = y;
    st->last[2] = ut[2] = z;
    st->haveLast = true;
    return RB_MAG_OK;
}

const rb_mag_driver_t rb_mag_mmc5883ma = {
    .name = "MMC5883MA",
    .addr = MMC5883MA_ADDR,
    .sample_hz = 100,
    .probe = mmc_probe,
    .init = mmc_init,
    .read = mmc_read,
};
