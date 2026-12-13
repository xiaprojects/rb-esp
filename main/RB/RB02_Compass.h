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
 * RB02_Compass.h
 * The RB-02 compass core: calibration, mounting, tilt compensation, sample gate,
 * smoothing, the valid flag, and the in-flight calibration fit. Works on
 * microtesla vectors only: no I2C, no LVGL, no globals. Host tested
 * (test/host/test_compass.c).
 *
 * Port of roastbeef common/magnetometer.go (heading) and main/maggate.go
 * (sample gate, RB-HLR-ATT-310/312/314). The heading is a separate
 * tilt-compensated magnetic heading, as RB-01 computes it; the magnetometer is
 * not fed to the Madgwick filter.
 *
 * Frames:
 *   chip  - whatever the breakout's silkscreen says; the drivers return this
 *   body  - FRD: X forward (nose), Y right wing, Z down
 * mount[3][3] rotates chip into body: body = mount * chip.
 * Pitch is positive nose up, roll positive right wing down (AttitudePitch,
 * AttitudeRoll).
 */
#ifndef RB02_COMPASS_H
#define RB02_COMPASS_H

#include <stdbool.h>
#include <stdint.h>

/* ---- Sample gate (roastbeef main/maggate.go) ------------------------------- */
#define RB02_COMPASS_STUCK_SAMPLES 60 /* one axis unchanged while the others move: 3 s at 20 Hz */
#define RB02_COMPASS_FROZEN_READS 40  /* the identical vector: 2 s at 20 Hz */
#define RB02_COMPASS_SPIKE_LOW 0.5f
#define RB02_COMPASS_SPIKE_HIGH 1.5f
#define RB02_COMPASS_MEAN_WARMUP 20
#define RB02_COMPASS_MEAN_ALPHA (1.0f / 600.0f) /* 30 s at 20 Hz */
#define RB02_COMPASS_RESEED_READS 200           /* 10 s out of band: the field changed for good */

/* ---- Heading ------------------------------------------------------------- */
/* Samples dropped in a row by the gate before the heading goes invalid (1 s at 20 Hz) */
#define RB02_COMPASS_MAX_DROPS_IN_ROW 20
/* Exponential smoothing of the heading, per sample at 20 Hz */
#define RB02_COMPASS_SMOOTH_ALPHA 0.25f
/* Heading jump check (not in roastbeef's maggate): a sample whose heading is
 * this far from the smoothed one is held, since no aircraft turns 20 degrees in
 * 50 ms. A corrupted I2C read can turn the vector without changing its length,
 * which the magnitude band lets through (2026-11-28 replay in test_compass). */
#define RB02_COMPASS_JUMP_DEG 20.0f
/* ... unless the new heading lasts this many samples (0.5 s at 20 Hz): then it is real */
#define RB02_COMPASS_JUMP_CONFIRM 10

/* ---- Calibration fit ------------------------------------------------------ */
#define RB02_COMPASS_CAL_MAX_SAMPLES 600
/* A sample is stored once the field has moved this fraction of its magnitude
 * from the last stored one, so the points spread over the ellipsoid rather than
 * pile up in straight flight */
#define RB02_COMPASS_CAL_MIN_STEP 0.03f
#define RB02_COMPASS_CAL_SECTORS 12  /* 30 degree heading sectors, per bank direction */
#define RB02_COMPASS_CAL_BANK_DEG 15.0f
#define RB02_COMPASS_CAL_COVERAGE_PCT 80
#define RB02_COMPASS_CAL_MIN_SAMPLES 60
/* RMS of |calibrated field| - 1, in percent, above which the fit is rejected */
#define RB02_COMPASS_CAL_RESIDUAL_MAX_PCT 4.0f
/* Plausible half-axes: the earth field is 25-65 uT, soft iron moves it some more */
#define RB02_COMPASS_CAL_SCALE_MIN_UT 10.0f
#define RB02_COMPASS_CAL_SCALE_MAX_UT 120.0f
#define RB02_COMPASS_CAL_SCALE_RATIO_MAX 1.6f

#define RB02_COMPASS_MOUNTINGS 24
#define RB02_COMPASS_MOUNTING_DEFAULT 0 /* chip X forward, chip Z down: identity */

typedef struct
{
    float offset[3]; /* hard iron, uT */
    float scale[3];  /* half-axis per chip axis (diagonal soft iron), uT */
    bool valid;
} RB02_CompassCal;

typedef enum
{
    RB02_COMPASS_GATE_OK = 0,
    RB02_COMPASS_GATE_NAN,
    RB02_COMPASS_GATE_ZERO,
    RB02_COMPASS_GATE_FROZEN,
    RB02_COMPASS_GATE_STUCK_AXIS,
    RB02_COMPASS_GATE_BAD_NORM,
    RB02_COMPASS_GATE_SPIKE,
    RB02_COMPASS_GATE_JUMP, /* heading jump check, RB02_Compass_Update() only */
} RB02_CompassGateResult;

typedef struct
{
    float last[3];
    bool haveLast;
    bool lastOK;
    RB02_CompassGateResult lastWhy;
    uint16_t same[3]; /* new samples with this axis unchanged */
    uint16_t frozen;  /* reads of the identical sample */
    float mean;
    uint16_t n;
    bool calibrated; /* the magnitudes in mean are of the calibrated field */
    uint16_t outOfBand;
    uint32_t rejectedSpikes;
} RB02_CompassGate;

typedef struct
{
    RB02_CompassCal cal;
    float mount[3][3];
    float headingOffset; /* degrees, added to the computed heading */
    float smoothAlpha;   /* 1 = no smoothing */
    bool collecting;     /* a calibration is being collected: the gate uses the raw magnitude */

    RB02_CompassGate gate;
    RB02_CompassGateResult lastGate;
    uint16_t dropsInRow;
    uint32_t gateDrops; /* samples dropped since boot */
    uint16_t jumpsInRow;

    bool haveHeading;
    float heading;    /* smoothed, [0, 360) */
    float rawHeading; /* this sample, not smoothed */
    bool valid;
} RB02_Compass;

/* ---- Angles --------------------------------------------------------------- */
float RB02_Compass_NormalizeDeg(float a);       /* into [0, 360) */
float RB02_Compass_DiffDeg(float a, float b);   /* a - b, shortest, in (-180, 180] */

/* ---- Heading maths -------------------------------------------------------- */
/* (raw - offset) / scale per axis, then unit length. false if the calibration
 * is not usable or the vector is zero. */
bool RB02_Compass_Calibrate(const RB02_CompassCal *cal, const float raw[3], float out[3]);
/* The calibrated field, not normalised: about 1 for the local field */
float RB02_Compass_CalibratedNorm(const RB02_CompassCal *cal, const float raw[3]);
void RB02_Compass_ToBody(const float mount[3][3], const float chip[3], float body[3]);
/* Tilt compensated heading from a body FRD vector, [0, 360). atan2(-right, fwd):
 * without the minus east and west swap. */
float RB02_Compass_TiltHeading(float pitchDeg, float rollDeg, const float body[3]);
/* One sample: calibrate, mount, tilt compensate, add the offset. No gate, no
 * smoothing. NAN if the calibration is not usable. */
float RB02_Compass_HeadingFromRaw(const RB02_CompassCal *cal, const float mount[3][3], float offsetDeg,
                                  float pitchDeg, float rollDeg, const float raw[3]);
/* Exponential smoothing on the shortest angular difference */
float RB02_Compass_Smooth(float last, float now, float alpha);

/* ---- Mounting: the 24 right-angle orientations ----------------------------- */
/* index / 4 is where chip X points (fwd, aft, right, left, down, up), index % 4
 * picks where chip Z points among the four directions square to it. */
void RB02_Compass_MountMatrix(uint8_t index, float mount[3][3]);
/* "X FWD Z DOWN" */
const char *RB02_Compass_MountName(uint8_t index);

/* ---- Gate ------------------------------------------------------------------ */
void RB02_Compass_GateReset(RB02_CompassGate *g);
/* norm: magnitude for the spike test, of the calibrated field when calibrated
 * is true, else of raw. */
RB02_CompassGateResult RB02_Compass_GateCheck(RB02_CompassGate *g, const float raw[3], float norm, bool calibrated);
const char *RB02_Compass_GateName(RB02_CompassGateResult r);

/* ---- The compass ------------------------------------------------------------ */
void RB02_Compass_Init(RB02_Compass *c);
void RB02_Compass_SetCalibration(RB02_Compass *c, const RB02_CompassCal *cal);
void RB02_Compass_SetMounting(RB02_Compass *c, uint8_t index);
/* One sample from the driver loop. Returns c->valid. */
bool RB02_Compass_Update(RB02_Compass *c, const float raw[3], float pitchDeg, float rollDeg);
/* The chip stopped answering */
void RB02_Compass_Invalidate(RB02_Compass *c);
/* The offset that makes the current heading read gpsTrackTrue - variationEast
 * (magnetic = true - east variation). Straight and level, calm air. */
float RB02_Compass_AlignOffset(float currentOffset, float magHeading, float gpsTrackTrue, float variationEast);

/* ---- In-flight calibration ---------------------------------------------- */
typedef enum
{
    RB02_COMPASS_FIT_OK = 0,
    RB02_COMPASS_FIT_TOO_FEW,        /* fewer than RB02_COMPASS_CAL_MIN_SAMPLES */
    RB02_COMPASS_FIT_LOW_COVERAGE,   /* the turns were not flown */
    RB02_COMPASS_FIT_DEGENERATE,     /* not an ellipsoid: the data do not pin it down */
    RB02_COMPASS_FIT_IMPLAUSIBLE,    /* a half-axis out of range, or too unequal */
    RB02_COMPASS_FIT_RESIDUAL_HIGH,  /* the points are not on one ellipsoid */
} RB02_CompassFitResult;

typedef struct
{
    float (*samples)[3];
    uint16_t capacity;
    uint16_t count;
    uint32_t seen;      /* samples offered */
    uint32_t onGround;  /* offered while not flying: refused */
    uint32_t bins;      /* bit per (bank direction, heading sector) */
    float last[3];
    bool haveLast;
    bool active;
} RB02_CompassCollector;

void RB02_CompassCollector_Start(RB02_CompassCollector *col, float (*buffer)[3], uint16_t capacity);
void RB02_CompassCollector_Stop(RB02_CompassCollector *col);
/* Offer one gated raw sample. headingDeg is any heading that turns with the
 * aircraft (the gyro is fine: only the sector counts). inFlight false refuses
 * the sample: never calibrate parked or taxiing. Returns true if it was stored. */
bool RB02_CompassCollector_Add(RB02_CompassCollector *col, const float raw[3], float headingDeg, float rollDeg,
                               bool inFlight);
uint8_t RB02_CompassCollector_CoveragePct(const RB02_CompassCollector *col);
bool RB02_CompassCollector_Ready(const RB02_CompassCollector *col);

/* Least-squares fit of an axis-aligned ellipsoid (6 parameters: offset and
 * half-axis per chip axis) to the samples, centred and normalised for
 * conditioning. residualPct is the RMS of |calibrated| - 1. Never min/max. */
RB02_CompassFitResult RB02_Compass_FitEllipsoid(const float (*samples)[3], uint16_t count, RB02_CompassCal *out,
                                                float *residualPct);
/* The fit of a collection, with the coverage check */
RB02_CompassFitResult RB02_CompassCollector_Fit(const RB02_CompassCollector *col, RB02_CompassCal *out,
                                                float *residualPct);
const char *RB02_Compass_FitName(RB02_CompassFitResult r);

#endif
