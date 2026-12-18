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
/* Settings -> Compass filtering N: alpha 1 / (N + 1), 0 = none. The default
 * is the RB02_COMPASS_SMOOTH_ALPHA the heading always had */
#define RB02_COMPASS_FILTER_MAX 20
#define RB02_COMPASS_FILTER_DEFAULT 3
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
/* The collector judges the step on the mean of the last few samples offered
 * (and stores a shorter mean): the AK8963 (GY-91) has no averaging of its own and reads +-1 uT from
 * one sample to the next, more than the step above, so on 2026-12-17 it filled
 * the buffer standing still. 16 samples: 0.8 s at 20 Hz. It only decides when
 * to store, so its lag costs nothing. */
#define RB02_COMPASS_CAL_AVERAGE 16
/* ... and stores the mean of the last 4 (0.2 s): half the noise. At 1 uT a
 * level turn, which sees only the horizontal field (20-25 uT), would otherwise
 * be at the 4 % residual limit from noise alone. */
#define RB02_COMPASS_CAL_STORE_AVERAGE 4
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
/* An axis whose readings spread less than this fraction of the widest axis's
 * did not see the turns: a dead axis (an HMC5883L on the bench, 2026-12-16, its
 * Z stuck at 5.7 uT with one count of noise, which the gate's stuck-axis test
 * does not catch: 0.02 of the widest), or a chip that was not turned with the
 * unit. The calibration turns move every axis: in simulated turns at the 15
 * degree coverage minimum the stillest axis spreads 0.19 or more of the widest,
 * in every mounting (test_compass). */
#define RB02_COMPASS_CAL_AXIS_STILL_RATIO 0.05f

/* ---- Level calibration (RB-01's flat turn, fitted) --------------------------
 * One full turn held level, on the ground or on a table. The two horizontal
 * chip axes get an ellipse fit; the vertical one is never used: in flight the
 * vertical field is computed from the dip angle (RB02_Compass_SetLevel). It
 * works with a chip whose vertical axis is dead, as the 2026-12-16 bench
 * HMC5883L, and finds the mounting by itself: the axis that stays still is
 * vertical, and the gyro's turn direction says whether the chip is mirrored.
 * Which horizontal axis points at the nose the turn cannot tell, and it is not
 * just a heading offset: with the nose guessed aft, the tilt compensation is
 * wrong and the heading in a bank comes out 180 degrees off. So a second step
 * rocks the unit (nose up and down, wings left and right): of the four
 * candidates only the right one gives a tilt-compensated heading that follows
 * the gyro (RB02_Compass_LevelForward). */
#define RB02_COMPASS_LEVEL_MAX_TILT_DEG 5.0f
/* The vertical axis spreads less than this fraction of the stiller horizontal one */
#define RB02_COMPASS_LEVEL_VERTICAL_RATIO 0.25f
/* Plausible horizontal half-axes: the horizontal field is 5-40 uT on earth */
#define RB02_COMPASS_LEVEL_SCALE_MIN_UT 5.0f
/* |slope| of the field's angle against the gyro heading below which the turn
 * direction is unclear (1 when the field turns with the unit) */
#define RB02_COMPASS_LEVEL_MIN_SLOPE 0.5f
#define RB02_COMPASS_DIP_DEFAULT_DEG 60.0f /* Italy 57-60, central Europe 63-67 */
/* The rocking step: samples tilted between these, this many of them */
#define RB02_COMPASS_LEVEL_TILT_MIN_DEG 10.0f
#define RB02_COMPASS_LEVEL_TILT_MAX_DEG 45.0f
#define RB02_COMPASS_LEVEL_TILT_SAMPLES 30
/* The right candidate's heading follows the gyro within this spread (circular
 * standard deviation, degrees), and every other is at least twice as spread */
#define RB02_COMPASS_LEVEL_TILT_MAX_SPREAD_DEG 8.0f

/* ---- Aircraft turn (the installed unit, on the wheels) -----------------------
 * One full turn in place, pushed by hand, at whatever attitude the aircraft
 * sits in: nosewheel level, tailwheel 10-15 degrees nose up. It cannot be
 * banked, so the 3D fit has nothing to work on, and tilted the level fit finds
 * no still axis. But at a constant attitude the field traces a circle around the
 * true vertical, whatever way the chip is turned:
 *   its centre is the hard iron across the vertical,
 *   its radius is the horizontal field H,
 *   the hard iron along the vertical is what is left of the mean once the
 *   earth's own H tan(dip) is taken off: this is why the Dip must be right.
 * That last part does nothing in the attitude of the turn, but a tailwheel
 * flies 10-15 degrees away from it, and any aircraft banks.
 * The shape (the scale ratios) comes from the 3D calibration made by hand
 * before the installation, which is also what proved that the three axes work. */
#define RB02_COMPASS_TURN_MAX_ROLL_DEG 10.0f
#define RB02_COMPASS_TURN_MIN_PITCH_DEG (-10.0f)
#define RB02_COMPASS_TURN_MAX_PITCH_DEG 20.0f
/* Further than this from the attitude at the start: the tail was lifted */
#define RB02_COMPASS_TURN_ATTITUDE_TOL_DEG 5.0f
/* RMS distance from the circle, percent of its radius (5 % is 3 degrees) */
#define RB02_COMPASS_TURN_RESIDUAL_MAX_PCT 5.0f
/* The field strength found, H / cos(dip), against the 3D calibration's */
#define RB02_COMPASS_TURN_FIELD_MIN 0.75f
#define RB02_COMPASS_TURN_FIELD_MAX 1.33f
/* The centre may move this much from the 3D calibration's (field = 1) */
#define RB02_COMPASS_TURN_MAX_MOVE 1.5f

/* 24 right-angle rotations, then the same 24 mirrored (chip Y reversed): a
 * clone or breakout with one axis reversed reads a heading that turns the wrong
 * way, which no rotation fixes */
#define RB02_COMPASS_ROTATIONS 24
#define RB02_COMPASS_MOUNTINGS (2 * RB02_COMPASS_ROTATIONS)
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
    bool level;          /* a level calibration: the vertical field comes from tanDip */
    float tanDip;

    RB02_CompassGate gate;
    RB02_CompassGateResult lastGate;
    uint16_t dropsInRow;
    uint32_t gateDrops; /* samples dropped since boot */
    uint16_t jumpsInRow;

    bool haveHeading;
    float heading;    /* smoothed, [0, 360) */
    float rawHeading; /* this sample, not smoothed */
    float body[3];    /* the calibrated field of that sample: unit vector, body FRD, no headingOffset */
    bool valid;       /* heading and body: held together through a spike, gone together */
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
/* As HeadingFromRaw, for a level calibration: the chip axis the mounting puts
 * vertical is not read; the body's vertical field is the one that makes the
 * earth's down component tanDip (the horizontal field is 1 after calibration).
 * NAN beyond 75 degrees of bank or pitch, where that is too ill-conditioned. */
float RB02_Compass_HeadingFromRawLevel(const RB02_CompassCal *cal, const float mount[3][3], float offsetDeg,
                                       float pitchDeg, float rollDeg, const float raw[3], float tanDip);
/* The calibrated field those two read the heading from: unit length, body FRD.
 * level: as HeadingFromRawLevel, the vertical comes from tanDip. false where
 * they return NAN. */
bool RB02_Compass_BodyField(const RB02_CompassCal *cal, const float mount[3][3], bool level, float tanDip,
                            float pitchDeg, float rollDeg, const float raw[3], float body[3]);
/* Exponential smoothing on the shortest angular difference */
float RB02_Compass_Smooth(float last, float now, float alpha);
/* The smoothing alpha for filtering level n (0 = none), clamped to RB02_COMPASS_FILTER_MAX */
float RB02_Compass_FilterAlpha(uint8_t n);

/* ---- Mounting: 24 right-angle orientations, and their mirror images -------- */
/* r = index % 24: r / 4 is where chip X points (fwd, aft, right, left, down,
 * up), r % 4 picks where chip Z points among the four directions square to it.
 * index >= 24: the same, with chip Y the other way (a left-handed chip). */
void RB02_Compass_MountMatrix(uint8_t index, float mount[3][3]);
/* The same, the chip then turned skewDeg about the body's vertical, clockwise
 * seen from above (a breakout fitted at an angle): Rz(skew) * M. */
void RB02_Compass_MountMatrixSkew(uint8_t index, float skewDeg, float mount[3][3]);
/* "X FWD Z DOWN"; a mirrored one names Y too: "X FWD Y LEFT Z DOWN" */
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
void RB02_Compass_SetMountingSkew(RB02_Compass *c, uint8_t index, float skewDeg);
/* level: the calibration is a level one; dipDeg: the local dip, down positive */
void RB02_Compass_SetLevel(RB02_Compass *c, bool level, float dipDeg);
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
    RB02_COMPASS_FIT_STILL_X,        /* chip X barely moved: dead axis, or the chip was not turned */
    RB02_COMPASS_FIT_STILL_Y,
    RB02_COMPASS_FIT_STILL_Z,
    RB02_COMPASS_FIT_NOT_FLAT,       /* level: no chip axis stayed still (tilted, or not square) */
    RB02_COMPASS_FIT_NO_TURN,        /* level: the field did not follow the gyro's turn */
    RB02_COMPASS_FIT_NO_TILT,        /* level: the rocking did not tell which way is forward */
    RB02_COMPASS_FIT_SWING_FEW,      /* swing: fewer than two points a quarter turn apart */
    RB02_COMPASS_FIT_SWING_MISMATCH, /* swing: no mounting reads the points where they were */
    RB02_COMPASS_FIT_SWING_UNCLEAR,  /* swing: two different mountings read them */
    RB02_COMPASS_FIT_SWING_ORDER,    /* swing: the gyro saw no quarter turn right from one point to the next */
    RB02_COMPASS_FIT_TURN_FIELD,     /* aircraft turn: field strength off: wrong Dip, or a disturbed place */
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
    float recent[RB02_COMPASS_CAL_AVERAGE][3]; /* the samples averaged */
    uint8_t recentCount;
    uint8_t recentNext;
    bool level; /* a level calibration: one bin per heading sector, whatever the bank */
} RB02_CompassCollector;

void RB02_CompassCollector_Start(RB02_CompassCollector *col, float (*buffer)[3], uint16_t capacity);
/* The same, for a level calibration. The caller offers only level samples. */
void RB02_CompassCollector_StartLevel(RB02_CompassCollector *col, float (*buffer)[3], uint16_t capacity);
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
/* The fit of a collection, with the coverage and still axis checks */
RB02_CompassFitResult RB02_CompassCollector_Fit(const RB02_CompassCollector *col, RB02_CompassCal *out,
                                                float *residualPct);
/* Level fit: samples from one level turn, headings[i] the gyro heading when
 * sample i was stored. Gives the calibration (the vertical axis: its mean and
 * the horizontal scale, unused) and the mounting it found. */
RB02_CompassFitResult RB02_Compass_FitLevel(const float (*samples)[3], const float *headings, uint16_t count,
                                            RB02_CompassCal *out, uint8_t *mounting, float *residualPct);
/* Aircraft turn: samples from one full turn at a constant attitude, headings[i]
 * the gyro heading when sample i was stored. shape: the 3D calibration in use.
 * dipDeg: the local dip, down positive. mirrored: the chip is a left-handed one
 * (mounting >= RB02_COMPASS_ROTATIONS); the gyro's turn direction then tells
 * down from up. Gives the calibration; the mounting is not touched. */
RB02_CompassFitResult RB02_Compass_FitTurn(const RB02_CompassCal *shape, const float (*samples)[3],
                                           const float *headings, uint16_t count, float dipDeg, bool mirrored,
                                           RB02_CompassCal *out, float *residualPct);
/* The attitude an aircraft turn or a swing point is taken in */
bool RB02_Compass_GroundAttitudeOk(float pitchDeg, float rollDeg);
/* The rocking step: of the four mountings that turn `guess` about the vertical,
 * the one whose tilt-compensated heading of the n tilted samples (raw, with
 * their pitch, roll and gyro heading) keeps the steadiest difference to the
 * gyro. RB02_COMPASS_FIT_OK and *mounting, or RB02_COMPASS_FIT_NO_TILT when
 * none is clearly right. spreadDeg: the chosen one's spread. */
RB02_CompassFitResult RB02_Compass_LevelForward(const RB02_CompassCal *cal, uint8_t guess, const float (*raw)[3],
                                                const float *pitch, const float *roll, const float *gyro, uint16_t n,
                                                float tanDip, uint8_t *mounting, float *spreadDeg);
/* ---- Compass swing: the mounting and the heading offset, no gyro ---------- */
/* With a calibration (offset and scale) in hand, the unit is held level (or the
 * aircraft stands on its wheels: RB02_Compass_GroundAttitudeOk())
 * pointing magnetic North, then East, South and West (point k at 90 k
 * degrees), and each point is the mean of a still second or two. Every
 * mounting turns the points into headings: the right one reads them a quarter
 * turn apart, the right way round, with the same dip at each. The dip's sign
 * rules out the chip upside down.
 * North gives the skew: what is left once the points read a quarter turn
 * apart is the chip turned on the airframe (a breakout fitted at an angle),
 * taken into the mounting, so the tilt compensation uses the chip's real axes.
 * The four axis mountings a quarter turn apart are then one and the same:
 * the one with the smallest skew is named.
 * With three or four points the horizontal centre is also measured: held level
 * and turned, the field traces a circle, and where its centre is off the
 * calibration's the hard iron changed (the place, the unit's own current) or
 * the 3D fit missed it; that is the classic swing's B and C coefficients.
 * Needs two points a quarter turn apart; four also give the deviation at each. A turn left by mistake (West marked as East)
 * would make the mirrored mounting read the points perfectly: the gyro, which
 * only has to tell a quarter turn right from a left one, rules that out. */
#define RB02_COMPASS_SWING_POINTS 4
#define RB02_COMPASS_SWING_MAX_ERR_DEG 15.0f       /* a point read further off: not this mounting */
#define RB02_COMPASS_SWING_MAX_DIP_SPREAD_DEG 10.0f /* the dip at each point, within this of their mean */
#define RB02_COMPASS_SWING_MAX_CENTRE 0.3f         /* the centre may move this much (field = 1) */
#define RB02_COMPASS_SWING_TURN_TOL_DEG 45.0f      /* the gyro's turn between points: 90 within this */
typedef struct
{
    bool taken;
    float raw[3]; /* uT, chip frame, the mean while held */
    float pitch;
    float roll;
    float gyro; /* the gyro heading: only its turn from point to point is used */
} RB02_CompassSwingPoint;
typedef struct
{
    uint8_t mounting;
    float skewDeg;                                /* RB02_Compass_MountMatrixSkew(), within 50 */
    RB02_CompassCal cal;                          /* the calibration with the centre measured */
    float centreUt;                               /* how far the centre moved, uT */
    float dipDeg;                                 /* the dip measured: a disturbed place shows here */
    float deviation[RB02_COMPASS_SWING_POINTS];   /* reading - point; NAN: not taken */
    float errDeg;                                 /* the largest |deviation| */
} RB02_CompassSwingResult;
/* OK: out holds the mounting, the skew and the calibration. Otherwise out holds
 * the closest candidate, for the diagnostics. dipDeg: only its sign is used
 * (down positive: north). */
RB02_CompassFitResult RB02_Compass_Swing(const RB02_CompassCal *cal, const RB02_CompassSwingPoint *points,
                                         float dipDeg, RB02_CompassSwingResult *out);
RB02_CompassFitResult RB02_CompassCollector_FitLevel(const RB02_CompassCollector *col, const float *headings,
                                                     RB02_CompassCal *out, uint8_t *mounting, float *residualPct);
/* The aircraft turn's fit of a collection (StartLevel), with the coverage check */
RB02_CompassFitResult RB02_CompassCollector_FitTurn(const RB02_CompassCollector *col, const RB02_CompassCal *shape,
                                                    const float *headings, float dipDeg, bool mirrored,
                                                    RB02_CompassCal *out, float *residualPct);
const char *RB02_Compass_FitName(RB02_CompassFitResult r);

#endif
