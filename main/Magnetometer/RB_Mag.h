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
 * RB_Mag.h
 * Chip-agnostic magnetometer interface (RB-02 compass).
 *
 * A driver knows one chip only. It probes by chip ID (read-only: nothing is
 * written before the ID matches), initialises the chip and returns the field in
 * microtesla in the chip's own frame. Calibration, mounting and heading are in
 * RB02_Compass.c, which never sees a register.
 *
 * Drivers talk to the bus through rb_mag_bus_t, not I2C_Read()/I2C_Write():
 * the firmware passes an adapter with a short timeout (RB_MagBus_ESP.c), the
 * host tests a scripted register file. No ESP-IDF header is needed here.
 *
 * Adding a chip: one mag_<chip>.c defining an rb_mag_driver_t, and one line in
 * RB_MagRegistry.c.
 */
#ifndef RB_MAG_H
#define RB_MAG_H

#include <stdbool.h>
#include <stdint.h>

/* Return codes of the bus and of the drivers */
#define RB_MAG_OK 0
#define RB_MAG_NO_DATA 1     /* no sample yet (the chip has not finished its first measurement) */
#define RB_MAG_ERR_BUS -1    /* the transfer failed or timed out */
#define RB_MAG_ERR_OVERFLOW -2 /* the chip reports a saturated measurement */
#define RB_MAG_ERR_OFFLINE -3  /* registry: no chip, or the chip was given up and is not due a re-probe */

/* The bus seen by a driver. read/write return RB_MAG_OK or RB_MAG_ERR_BUS. */
typedef struct
{
    int (*read)(void *ctx, uint8_t addr, uint8_t reg, uint8_t *data, uint32_t len);
    int (*write)(void *ctx, uint8_t addr, uint8_t reg, const uint8_t *data, uint32_t len);
    void (*delay_ms)(void *ctx, uint32_t ms);
    void *ctx;
} rb_mag_bus_t;

/* Per-chip scratch, owned by the registry and handed to the driver */
typedef struct
{
    float last[3];     /* last good sample, uT */
    bool haveLast;
    bool measuring;    /* MMC5883MA: a measurement is in progress */
    uint16_t sinceSet; /* MMC5883MA: samples since the last SET pulse */
    float adj[3];      /* AK8963: fuse ROM sensitivity adjustment per axis */
} rb_mag_state_t;

/* A chip's built-in self test: it biases its own sensors with a known field */
typedef struct
{
    int16_t counts[3]; /* chip X, Y, Z: the response to the test bias, raw counts */
    int16_t pos[3];    /* the samples it comes from, where the chip has two (HMC5883L: */
    int16_t neg[3];    /* positive and negative bias; counts = (pos - neg) / 2) */
    int16_t lo[3], hi[3]; /* the datasheet's limits, per axis */
    bool pass;
} rb_mag_self_test_t;

typedef struct
{
    const char *name;
    uint8_t addr;
    uint16_t sample_hz; /* the rate the chip is configured for */
    /* true when the chip ID matches. Reads only. */
    bool (*probe)(const rb_mag_bus_t *bus);
    /* RB_MAG_OK or an error. Resets st. */
    int (*init)(const rb_mag_bus_t *bus, rb_mag_state_t *st);
    /* RB_MAG_OK with ut[] filled (a new sample, or the last one again when the
     * chip has nothing new), RB_MAG_NO_DATA before the first sample, or an error. */
    int (*read)(const rb_mag_bus_t *bus, rb_mag_state_t *st, float ut[3]);
    /* Optional (NULL: the chip has none). Runs the self test, then initialises
     * the chip again as init() does. Blocks a few hundred ms: on the ground only. */
    int (*self_test)(const rb_mag_bus_t *bus, rb_mag_state_t *st, rb_mag_self_test_t *out);
} rb_mag_driver_t;

/* The drivers, one per file */
extern const rb_mag_driver_t rb_mag_mmc5883ma;
extern const rb_mag_driver_t rb_mag_qmc5883p;
extern const rb_mag_driver_t rb_mag_qmc5883l; /* GY-85 / GY-271 clones */
extern const rb_mag_driver_t rb_mag_hmc5883l; /* original GY-85 / GY-271 */
extern const rb_mag_driver_t rb_mag_ak8963;   /* inside the MPU-9250: GY-91, GY-9250 */

/* ---- Registry (RB_MagRegistry.c) ------------------------------------------ */

/* Consecutive failed reads before the chip is given up */
#define RB_MAG_MAX_FAILURES 5
/* While no chip answers, probe again this often */
#define RB_MAG_REPROBE_MS 5000

typedef struct
{
    const rb_mag_driver_t *driver; /* NULL: no chip found yet */
    rb_mag_state_t st;
    bool online;          /* driver is set and reading */
    bool detectedAtBoot;  /* a chip answered the first probe */
    bool probedOnce;
    uint8_t failures;     /* consecutive failed reads */
    uint32_t readErrors;  /* failed reads since boot */
    uint32_t lostCount;   /* times the chip was given up */
    uint32_t lastProbeMs;
    uint32_t samples;     /* good reads since boot */
} rb_mag_registry_t;

/* The probe order */
const rb_mag_driver_t *const *RB_MagRegistry_Drivers(uint8_t *count);

void RB_MagRegistry_Init(rb_mag_registry_t *reg);

/* Walks the driver list; the first chip whose ID matches and that initialises
 * is used. Returns true if one did. */
bool RB_MagRegistry_Probe(rb_mag_registry_t *reg, const rb_mag_bus_t *bus, uint32_t nowMs);

/* One read, called from the driver loop. RB_MAG_OK with ut[] filled; otherwise
 * an error code. A chip that fails RB_MAG_MAX_FAILURES reads in a row is given
 * up, and probed again every RB_MAG_REPROBE_MS (as is a missing one), so a dead
 * chip costs at most one bounded transfer per call and never holds the loop. */
int RB_MagRegistry_Poll(rb_mag_registry_t *reg, const rb_mag_bus_t *bus, uint32_t nowMs, float ut[3]);

#endif
