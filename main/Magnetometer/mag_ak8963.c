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
 * mag_ak8963.c
 * Asahi Kasei AK8963 at 0x0C: the magnetometer inside the InvenSense
 * MPU-9250 / MPU-9255, as on the GY-91 (MPU-9250 + BMP280) and the GY-9250.
 * RB uses only the magnetometer: the attitude comes from the QMI8658.
 *
 * The AK8963 hangs off the MPU's auxiliary I2C bus and is invisible until the
 * MPU is put in bypass mode (INT_PIN_CFG BYPASS_EN, USER_CTRL I2C_MST_EN off).
 * The probe does that, but only after the MPU's WHO_AM_I says MPU-9250 (0x71)
 * or MPU-9255 (0x73): nothing is written to any other chip. Many "GY-91" are
 * sold with an MPU-6500 (WHO_AM_I 0x70), which has no magnetometer at all:
 * no AK8963 is found, and the probe leaves it alone.
 *
 * Datasheet AK8963 (MS1356-E-02): 16-bit output, 0.15 uT/LSB, continuous
 * mode 2 (100 Hz), little-endian X, Y, Z from HXL (0x03), ST2 (0x09) must be
 * read to release the data, and per-axis sensitivity adjustment from the fuse
 * ROM: H_adj = H * ((ASA - 128) / 256 + 1).
 */
#include "RB_Mag.h"

#define AK8963_ADDR 0x0C
#define AK8963_REG_WIA 0x00 /* 0x48 */
#define AK8963_REG_ST1 0x02 /* bit0 DRDY */
#define AK8963_REG_HXL 0x03 /* X, Y, Z little-endian, then ST2 */
#define AK8963_REG_CNTL1 0x0A
#define AK8963_REG_ASTC 0x0C /* bit6 SELF */
#define AK8963_REG_ASAX 0x10 /* fuse ROM: ASAX, ASAY, ASAZ */
#define AK8963_WIA 0x48
#define AK8963_ST2_HOFL 0x08
#define AK8963_CNTL1_POWER_DOWN 0x00
#define AK8963_CNTL1_FUSE_ROM 0x0F
#define AK8963_CNTL1_CONT2_16BIT 0x16 /* 16-bit, continuous measurement mode 2: 100 Hz */
#define AK8963_CNTL1_SELFTEST_16BIT 0x18
#define AK8963_UT_PER_LSB 0.15f
/* Self test limits, 16-bit, after the sensitivity adjustment (datasheet 8.3.13) */
#define AK8963_SELFTEST_XY_LIMIT 200
#define AK8963_SELFTEST_Z_LO (-3200)
#define AK8963_SELFTEST_Z_HI (-800)
#define AK8963_POLL_MS 5
#define AK8963_POLLS 20

/* The MPU it sits behind */
#define MPU_ADDR_LO 0x68
#define MPU_ADDR_HI 0x69
#define MPU_REG_INT_PIN_CFG 0x37
#define MPU_REG_USER_CTRL 0x6A
#define MPU_REG_PWR_MGMT_1 0x6B
#define MPU_REG_PWR_MGMT_2 0x6C
#define MPU_REG_WHO_AM_I 0x75
#define MPU9250_WHO_AM_I 0x71
#define MPU9255_WHO_AM_I 0x73
#define MPU_BYPASS_EN 0x02
#define MPU_CLOCK_AUTO 0x01      /* awake, best clock */
#define MPU_ACCEL_GYRO_OFF 0x3F  /* RB does not read them */

static bool ak_present(const rb_mag_bus_t *bus)
{
    uint8_t id = 0;
    return bus->read(bus->ctx, AK8963_ADDR, AK8963_REG_WIA, &id, 1) == RB_MAG_OK && id == AK8963_WIA;
}

static bool ak_write(const rb_mag_bus_t *bus, uint8_t addr, uint8_t reg, uint8_t value)
{
    return bus->write(bus->ctx, addr, reg, &value, 1) == RB_MAG_OK;
}

static bool ak_probe(const rb_mag_bus_t *bus)
{
    if (ak_present(bus))
        return true;
    /* Behind an MPU-9250/9255: open its bypass, only once its ID matched */
    static const uint8_t mpuAddr[2] = {MPU_ADDR_LO, MPU_ADDR_HI};
    for (unsigned i = 0; i < 2; i++)
    {
        uint8_t who = 0;
        if (bus->read(bus->ctx, mpuAddr[i], MPU_REG_WHO_AM_I, &who, 1) != RB_MAG_OK)
            continue;
        if (who != MPU9250_WHO_AM_I && who != MPU9255_WHO_AM_I)
            continue;
        if (!ak_write(bus, mpuAddr[i], MPU_REG_PWR_MGMT_1, MPU_CLOCK_AUTO) ||
            !ak_write(bus, mpuAddr[i], MPU_REG_PWR_MGMT_2, MPU_ACCEL_GYRO_OFF) ||
            !ak_write(bus, mpuAddr[i], MPU_REG_USER_CTRL, 0x00) ||
            !ak_write(bus, mpuAddr[i], MPU_REG_INT_PIN_CFG, MPU_BYPASS_EN))
            continue;
        bus->delay_ms(bus->ctx, 10);
        if (ak_present(bus))
            return true;
    }
    return false;
}

static int ak_mode(const rb_mag_bus_t *bus, uint8_t mode)
{
    /* Every mode change goes through power-down (datasheet 6.4.1) */
    if (!ak_write(bus, AK8963_ADDR, AK8963_REG_CNTL1, AK8963_CNTL1_POWER_DOWN))
        return RB_MAG_ERR_BUS;
    bus->delay_ms(bus->ctx, 1);
    if (mode != AK8963_CNTL1_POWER_DOWN)
    {
        if (!ak_write(bus, AK8963_ADDR, AK8963_REG_CNTL1, mode))
            return RB_MAG_ERR_BUS;
        bus->delay_ms(bus->ctx, 1);
    }
    return RB_MAG_OK;
}

static int ak_init(const rb_mag_bus_t *bus, rb_mag_state_t *st)
{
    *st = (rb_mag_state_t){0};
    if (ak_mode(bus, AK8963_CNTL1_FUSE_ROM) != RB_MAG_OK)
        return RB_MAG_ERR_BUS;
    uint8_t asa[3];
    if (bus->read(bus->ctx, AK8963_ADDR, AK8963_REG_ASAX, asa, sizeof(asa)) != RB_MAG_OK)
        return RB_MAG_ERR_BUS;
    for (int k = 0; k < 3; k++)
        st->adj[k] = ((float)asa[k] - 128.0f) / 256.0f + 1.0f;
    return ak_mode(bus, AK8963_CNTL1_CONT2_16BIT);
}

/* One sample: X, Y, Z in adjusted counts. RB_MAG_NO_DATA if DRDY is not set. */
static int ak_sample(const rb_mag_bus_t *bus, const rb_mag_state_t *st, float adjusted[3])
{
    uint8_t st1 = 0;
    if (bus->read(bus->ctx, AK8963_ADDR, AK8963_REG_ST1, &st1, 1) != RB_MAG_OK)
        return RB_MAG_ERR_BUS;
    if ((st1 & 0x01) == 0)
        return RB_MAG_NO_DATA;
    /* Through ST2: reading it ends the read and lets the next sample in */
    uint8_t d[7];
    if (bus->read(bus->ctx, AK8963_ADDR, AK8963_REG_HXL, d, sizeof(d)) != RB_MAG_OK)
        return RB_MAG_ERR_BUS;
    if (d[6] & AK8963_ST2_HOFL)
        return RB_MAG_ERR_OVERFLOW;
    for (int k = 0; k < 3; k++)
    {
        int16_t raw = (int16_t)((uint16_t)d[2 * k + 1] << 8 | d[2 * k]);
        adjusted[k] = (float)raw * st->adj[k];
    }
    return RB_MAG_OK;
}

static int ak_read(const rb_mag_bus_t *bus, rb_mag_state_t *st, float ut[3])
{
    float a[3];
    int r = ak_sample(bus, st, a);
    if (r == RB_MAG_NO_DATA)
    {
        if (!st->haveLast)
            return RB_MAG_NO_DATA;
        for (int k = 0; k < 3; k++)
            ut[k] = st->last[k];
        return RB_MAG_OK;
    }
    if (r != RB_MAG_OK)
        return r;
    for (int k = 0; k < 3; k++)
        st->last[k] = ut[k] = a[k] * AK8963_UT_PER_LSB;
    st->haveLast = true;
    return RB_MAG_OK;
}

static int ak_self_test(const rb_mag_bus_t *bus, rb_mag_state_t *st, rb_mag_self_test_t *out)
{
    *out = (rb_mag_self_test_t){
        .lo = {-AK8963_SELFTEST_XY_LIMIT, -AK8963_SELFTEST_XY_LIMIT, AK8963_SELFTEST_Z_LO},
        .hi = {AK8963_SELFTEST_XY_LIMIT, AK8963_SELFTEST_XY_LIMIT, AK8963_SELFTEST_Z_HI},
    };
    /* Datasheet 8.3.13: power down, SELF, self-test mode, read, SELF off */
    int r = ak_mode(bus, AK8963_CNTL1_POWER_DOWN);
    if (r == RB_MAG_OK && !ak_write(bus, AK8963_ADDR, AK8963_REG_ASTC, 0x40))
        r = RB_MAG_ERR_BUS;
    if (r == RB_MAG_OK && !ak_write(bus, AK8963_ADDR, AK8963_REG_CNTL1, AK8963_CNTL1_SELFTEST_16BIT))
        r = RB_MAG_ERR_BUS;
    float a[3] = {0, 0, 0};
    if (r == RB_MAG_OK)
    {
        r = RB_MAG_NO_DATA;
        for (int i = 0; i < AK8963_POLLS && r == RB_MAG_NO_DATA; i++)
        {
            bus->delay_ms(bus->ctx, AK8963_POLL_MS);
            r = ak_sample(bus, st, a);
        }
    }
    ak_write(bus, AK8963_ADDR, AK8963_REG_ASTC, 0x00);
    if (r == RB_MAG_OK)
    {
        out->pass = true;
        for (int k = 0; k < 3; k++)
        {
            out->counts[k] = (int16_t)a[k];
            if (out->counts[k] < out->lo[k] || out->counts[k] > out->hi[k])
                out->pass = false;
        }
    }
    /* Back to normal measurement, whatever happened */
    int ri = ak_init(bus, st);
    return r != RB_MAG_OK ? r : ri;
}

const rb_mag_driver_t rb_mag_ak8963 = {
    .name = "AK8963",
    .addr = AK8963_ADDR,
    .sample_hz = 100,
    .probe = ak_probe,
    .init = ak_init,
    .read = ak_read,
    .self_test = ak_self_test,
};
