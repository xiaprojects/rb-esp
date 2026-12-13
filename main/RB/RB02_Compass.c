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
 * RB02_Compass.c
 * The RB-02 compass core. See RB02_Compass.h. Pure C: no I2C, no LVGL, no
 * globals, so it compiles unchanged in test/host.
 */
#include "RB02_Compass.h"
#include <math.h>
#include <string.h>

#define RB02_COMPASS_DEG2RAD 0.017453292519943295f
#define RB02_COMPASS_RAD2DEG 57.29577951308232f

/* ---- Angles --------------------------------------------------------------- */

float RB02_Compass_NormalizeDeg(float a)
{
    a = fmodf(a, 360.0f);
    if (a < 0.0f)
        a += 360.0f;
    if (a >= 360.0f) /* fmodf of a tiny negative number rounds up to 360 */
        a -= 360.0f;
    return a;
}

float RB02_Compass_DiffDeg(float a, float b)
{
    float d = fmodf(a - b, 360.0f);
    if (d > 180.0f)
        d -= 360.0f;
    else if (d <= -180.0f)
        d += 360.0f;
    return d;
}

/* ---- Heading maths -------------------------------------------------------- */

static bool cal_usable(const RB02_CompassCal *cal)
{
    return cal != NULL && cal->valid && fabsf(cal->scale[0]) > 1e-9f && fabsf(cal->scale[1]) > 1e-9f &&
           fabsf(cal->scale[2]) > 1e-9f;
}

float RB02_Compass_CalibratedNorm(const RB02_CompassCal *cal, const float raw[3])
{
    if (!cal_usable(cal))
        return NAN;
    float s = 0.0f;
    for (int i = 0; i < 3; i++)
    {
        float v = (raw[i] - cal->offset[i]) / cal->scale[i];
        s += v * v;
    }
    return sqrtf(s);
}

bool RB02_Compass_Calibrate(const RB02_CompassCal *cal, const float raw[3], float out[3])
{
    if (!cal_usable(cal))
        return false;
    for (int i = 0; i < 3; i++)
        out[i] = (raw[i] - cal->offset[i]) / cal->scale[i];
    float n = sqrtf(out[0] * out[0] + out[1] * out[1] + out[2] * out[2]);
    if (!(n > 1e-9f))
        return false;
    out[0] /= n;
    out[1] /= n;
    out[2] /= n;
    return true;
}

void RB02_Compass_ToBody(const float mount[3][3], const float chip[3], float body[3])
{
    for (int r = 0; r < 3; r++)
        body[r] = mount[r][0] * chip[0] + mount[r][1] * chip[1] + mount[r][2] * chip[2];
}

float RB02_Compass_TiltHeading(float pitchDeg, float rollDeg, const float b[3])
{
    float phi = rollDeg * RB02_COMPASS_DEG2RAD;
    float theta = pitchDeg * RB02_COMPASS_DEG2RAD;
    float sinPhi = sinf(phi), cosPhi = cosf(phi);
    float sinTheta = sinf(theta), cosTheta = cosf(theta);

    /* The field on the aircraft's own forward and right-wing axes with the tilt
     * removed: Ry(-pitch) Rx(-roll) b. North round to the nose is
     * atan2(-right, fwd). */
    float fwd = b[0] * cosTheta + b[1] * sinTheta * sinPhi + b[2] * sinTheta * cosPhi;
    float right = b[1] * cosPhi - b[2] * sinPhi;
    return RB02_Compass_NormalizeDeg(atan2f(-right, fwd) * RB02_COMPASS_RAD2DEG);
}

float RB02_Compass_HeadingFromRaw(const RB02_CompassCal *cal, const float mount[3][3], float offsetDeg,
                                  float pitchDeg, float rollDeg, const float raw[3])
{
    float c[3], b[3];
    if (!RB02_Compass_Calibrate(cal, raw, c))
        return NAN;
    RB02_Compass_ToBody(mount, c, b);
    return RB02_Compass_NormalizeDeg(RB02_Compass_TiltHeading(pitchDeg, rollDeg, b) + offsetDeg);
}

float RB02_Compass_Smooth(float last, float now, float alpha)
{
    if (alpha >= 1.0f)
        return RB02_Compass_NormalizeDeg(now);
    last = RB02_Compass_NormalizeDeg(last);
    return RB02_Compass_NormalizeDeg(last + alpha * RB02_Compass_DiffDeg(now, last));
}

/* ---- Mounting --------------------------------------------------------------- */

/* Body FRD unit vectors */
enum
{
    DIR_FWD = 0,
    DIR_AFT,
    DIR_RIGHT,
    DIR_LEFT,
    DIR_DOWN,
    DIR_UP
};
static const float dirVec[6][3] = {
    {1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1},
};
static const char *const dirName[6] = {"FWD", "AFT", "RIGHT", "LEFT", "DOWN", "UP"};
/* For each direction of chip X, the four directions chip Z can take */
static const uint8_t zChoices[6][4] = {
    {DIR_DOWN, DIR_UP, DIR_RIGHT, DIR_LEFT}, /* X fwd */
    {DIR_DOWN, DIR_UP, DIR_RIGHT, DIR_LEFT}, /* X aft */
    {DIR_DOWN, DIR_UP, DIR_FWD, DIR_AFT},    /* X right */
    {DIR_DOWN, DIR_UP, DIR_FWD, DIR_AFT},    /* X left */
    {DIR_FWD, DIR_AFT, DIR_RIGHT, DIR_LEFT}, /* X down */
    {DIR_FWD, DIR_AFT, DIR_RIGHT, DIR_LEFT}, /* X up */
};

void RB02_Compass_MountMatrix(uint8_t index, float mount[3][3])
{
    if (index >= RB02_COMPASS_MOUNTINGS)
        index = RB02_COMPASS_MOUNTING_DEFAULT;
    const float *x = dirVec[index / 4];
    const float *z = dirVec[zChoices[index / 4][index % 4]];
    /* Right handed: chip Y = chip Z x chip X */
    float y[3] = {
        z[1] * x[2] - z[2] * x[1],
        z[2] * x[0] - z[0] * x[2],
        z[0] * x[1] - z[1] * x[0],
    };
    /* Column j is where chip axis j points in the body frame */
    for (int r = 0; r < 3; r++)
    {
        mount[r][0] = x[r];
        mount[r][1] = y[r];
        mount[r][2] = z[r];
    }
}

const char *RB02_Compass_MountName(uint8_t index)
{
    static char buf[24];
    if (index >= RB02_COMPASS_MOUNTINGS)
        index = RB02_COMPASS_MOUNTING_DEFAULT;
    const char *x = dirName[index / 4];
    const char *z = dirName[zChoices[index / 4][index % 4]];
    /* No snprintf: keep the core free of stdio */
    char *p = buf;
    const char *parts[] = {"X ", x, " Z ", z};
    for (unsigned i = 0; i < 4; i++)
        for (const char *s = parts[i]; *s; s++)
            *p++ = *s;
    *p = 0;
    return buf;
}

/* ---- Gate ------------------------------------------------------------------ */

void RB02_Compass_GateReset(RB02_CompassGate *g)
{
    memset(g, 0, sizeof(*g));
}

static RB02_CompassGateResult gate_verdict(RB02_CompassGate *g, RB02_CompassGateResult why)
{
    g->lastOK = (why == RB02_COMPASS_GATE_OK);
    g->lastWhy = why;
    return why;
}

RB02_CompassGateResult RB02_Compass_GateCheck(RB02_CompassGate *g, const float raw[3], float norm, bool calibrated)
{
    for (int i = 0; i < 3; i++)
    {
        if (isnan(raw[i]) || isinf(raw[i]))
            return RB02_COMPASS_GATE_NAN;
    }
    if (raw[0] == 0.0f && raw[1] == 0.0f && raw[2] == 0.0f)
        return RB02_COMPASS_GATE_ZERO;

    /* The same sample again: the driver had nothing new. It keeps the verdict of
     * the first time, until it has lasted too long. */
    if (g->haveLast && raw[0] == g->last[0] && raw[1] == g->last[1] && raw[2] == g->last[2])
    {
        if (g->frozen < UINT16_MAX)
            g->frozen++;
        if (g->frozen >= RB02_COMPASS_FROZEN_READS)
            return gate_verdict(g, RB02_COMPASS_GATE_FROZEN);
        return g->lastWhy;
    }
    g->frozen = 0;
    for (int i = 0; i < 3; i++)
    {
        if (g->haveLast && raw[i] == g->last[i])
        {
            if (g->same[i] < UINT16_MAX)
                g->same[i]++;
        }
        else
        {
            g->same[i] = 0;
        }
        g->last[i] = raw[i];
    }
    g->haveLast = true;
    for (int i = 0; i < 3; i++)
    {
        if (g->same[i] >= RB02_COMPASS_STUCK_SAMPLES)
            return gate_verdict(g, RB02_COMPASS_GATE_STUCK_AXIS);
    }

    if (isnan(norm) || isinf(norm) || norm <= 0.0f)
        return gate_verdict(g, RB02_COMPASS_GATE_BAD_NORM);
    if (calibrated != g->calibrated)
    {
        /* Raw and calibrated magnitudes are on different scales */
        g->mean = 0.0f;
        g->n = 0;
        g->outOfBand = 0;
        g->calibrated = calibrated;
    }
    if (g->n < RB02_COMPASS_MEAN_WARMUP)
    {
        g->mean = (g->mean * (float)g->n + norm) / (float)(g->n + 1);
        g->n++;
        return gate_verdict(g, RB02_COMPASS_GATE_OK);
    }
    float r = norm / g->mean;
    if (r < RB02_COMPASS_SPIKE_LOW || r > RB02_COMPASS_SPIKE_HIGH)
    {
        g->rejectedSpikes++;
        if (++g->outOfBand >= RB02_COMPASS_RESEED_READS)
        {
            g->mean = norm;
            g->n = 1;
            g->outOfBand = 0;
        }
        return gate_verdict(g, RB02_COMPASS_GATE_SPIKE);
    }
    g->outOfBand = 0;
    g->mean += RB02_COMPASS_MEAN_ALPHA * (norm - g->mean);
    return gate_verdict(g, RB02_COMPASS_GATE_OK);
}

const char *RB02_Compass_GateName(RB02_CompassGateResult r)
{
    switch (r)
    {
    case RB02_COMPASS_GATE_OK:
        return "OK";
    case RB02_COMPASS_GATE_NAN:
        return "NOT A NUMBER";
    case RB02_COMPASS_GATE_ZERO:
        return "ZERO FIELD";
    case RB02_COMPASS_GATE_FROZEN:
        return "FROZEN";
    case RB02_COMPASS_GATE_STUCK_AXIS:
        return "STUCK AXIS";
    case RB02_COMPASS_GATE_BAD_NORM:
        return "BAD MAGNITUDE";
    case RB02_COMPASS_GATE_SPIKE:
        return "SPIKE";
    case RB02_COMPASS_GATE_JUMP:
        return "JUMP";
    }
    return "?";
}

/* ---- The compass ------------------------------------------------------------ */

void RB02_Compass_Init(RB02_Compass *c)
{
    memset(c, 0, sizeof(*c));
    RB02_Compass_MountMatrix(RB02_COMPASS_MOUNTING_DEFAULT, c->mount);
    c->smoothAlpha = RB02_COMPASS_SMOOTH_ALPHA;
}

void RB02_Compass_SetCalibration(RB02_Compass *c, const RB02_CompassCal *cal)
{
    c->cal = *cal;
    c->haveHeading = false;
    c->valid = false;
}

void RB02_Compass_SetMounting(RB02_Compass *c, uint8_t index)
{
    RB02_Compass_MountMatrix(index, c->mount);
    c->haveHeading = false;
}

void RB02_Compass_Invalidate(RB02_Compass *c)
{
    c->valid = false;
    c->haveHeading = false;
    c->dropsInRow = 0;
    c->jumpsInRow = 0;
    RB02_Compass_GateReset(&c->gate);
}

bool RB02_Compass_Update(RB02_Compass *c, const float raw[3], float pitchDeg, float rollDeg)
{
    bool calibrated = cal_usable(&c->cal) && !c->collecting;
    float norm = calibrated ? RB02_Compass_CalibratedNorm(&c->cal, raw)
                            : sqrtf(raw[0] * raw[0] + raw[1] * raw[1] + raw[2] * raw[2]);
    RB02_CompassGateResult r = RB02_Compass_GateCheck(&c->gate, raw, norm, calibrated);
    c->lastGate = r;
    if (r != RB02_COMPASS_GATE_OK)
    {
        c->gateDrops++;
        if (c->dropsInRow < UINT16_MAX)
            c->dropsInRow++;
        if (r == RB02_COMPASS_GATE_SPIKE || r == RB02_COMPASS_GATE_BAD_NORM || r == RB02_COMPASS_GATE_JUMP)
        {
            /* A spike holds the last heading, for a while */
            if (c->dropsInRow >= RB02_COMPASS_MAX_DROPS_IN_ROW)
                c->valid = false;
        }
        else
        {
            /* A dead chip, not a disturbed sample */
            c->valid = false;
        }
        return c->valid;
    }

    if (!cal_usable(&c->cal))
    {
        c->valid = false;
        return false;
    }
    float h = RB02_Compass_HeadingFromRaw(&c->cal, (const float(*)[3])c->mount, c->headingOffset, pitchDeg, rollDeg,
                                          raw);
    if (isnan(h))
    {
        c->valid = false;
        return false;
    }
    c->rawHeading = h;
    if (c->haveHeading && c->valid && fabsf(RB02_Compass_DiffDeg(h, c->heading)) > RB02_COMPASS_JUMP_DEG)
    {
        if (++c->jumpsInRow < RB02_COMPASS_JUMP_CONFIRM)
        {
            /* Held, like a spike */
            c->lastGate = RB02_COMPASS_GATE_JUMP;
            c->gateDrops++;
            if (++c->dropsInRow >= RB02_COMPASS_MAX_DROPS_IN_ROW)
                c->valid = false;
            return c->valid;
        }
        /* It lasted: the heading really is there now */
        c->haveHeading = false;
    }
    c->jumpsInRow = 0;
    c->dropsInRow = 0;
    /* After an invalid stretch the smoothed value is stale: start again */
    if (c->haveHeading && c->valid)
        c->heading = RB02_Compass_Smooth(c->heading, h, c->smoothAlpha);
    else
        c->heading = h;
    c->haveHeading = true;
    c->valid = true;
    return true;
}

float RB02_Compass_AlignOffset(float currentOffset, float magHeading, float gpsTrackTrue, float variationEast)
{
    float target = RB02_Compass_NormalizeDeg(gpsTrackTrue - variationEast);
    float off = currentOffset + RB02_Compass_DiffDeg(target, magHeading);
    return RB02_Compass_DiffDeg(off, 0.0f);
}

/* ---- In-flight calibration ---------------------------------------------- */

void RB02_CompassCollector_Start(RB02_CompassCollector *col, float (*buffer)[3], uint16_t capacity)
{
    memset(col, 0, sizeof(*col));
    col->samples = buffer;
    col->capacity = capacity;
    col->active = true;
}

void RB02_CompassCollector_Stop(RB02_CompassCollector *col)
{
    col->active = false;
}

bool RB02_CompassCollector_Add(RB02_CompassCollector *col, const float raw[3], float headingDeg, float rollDeg,
                               bool inFlight)
{
    if (!col->active)
        return false;
    col->seen++;
    if (!inFlight)
    {
        col->onGround++;
        return false;
    }
    if (fabsf(rollDeg) >= RB02_COMPASS_CAL_BANK_DEG && fabsf(rollDeg) < 90.0f && !isnan(headingDeg))
    {
        unsigned sector = (unsigned)(RB02_Compass_NormalizeDeg(headingDeg) / (360.0f / RB02_COMPASS_CAL_SECTORS));
        if (sector >= RB02_COMPASS_CAL_SECTORS)
            sector = RB02_COMPASS_CAL_SECTORS - 1;
        unsigned side = rollDeg > 0.0f ? 1u : 0u;
        col->bins |= 1u << (side * RB02_COMPASS_CAL_SECTORS + sector);
    }
    if (col->count >= col->capacity)
        return false;
    float n2 = raw[0] * raw[0] + raw[1] * raw[1] + raw[2] * raw[2];
    if (col->haveLast)
    {
        float d0 = raw[0] - col->last[0], d1 = raw[1] - col->last[1], d2 = raw[2] - col->last[2];
        float step = RB02_COMPASS_CAL_MIN_STEP;
        if (d0 * d0 + d1 * d1 + d2 * d2 < step * step * n2)
            return false;
    }
    memcpy(col->samples[col->count], raw, sizeof(float) * 3);
    memcpy(col->last, raw, sizeof(col->last));
    col->haveLast = true;
    col->count++;
    return true;
}

uint8_t RB02_CompassCollector_CoveragePct(const RB02_CompassCollector *col)
{
    unsigned filled = 0;
    for (unsigned i = 0; i < 2 * RB02_COMPASS_CAL_SECTORS; i++)
        if (col->bins & (1u << i))
            filled++;
    return (uint8_t)(filled * 100u / (2u * RB02_COMPASS_CAL_SECTORS));
}

bool RB02_CompassCollector_Ready(const RB02_CompassCollector *col)
{
    return col->count >= RB02_COMPASS_CAL_MIN_SAMPLES &&
           RB02_CompassCollector_CoveragePct(col) >= RB02_COMPASS_CAL_COVERAGE_PCT;
}

/* Solves the n x n system a x = b in place, partial pivoting. false if singular. */
static bool solve(double a[6][6], double b[6], double x[6], int n)
{
    double scale = 0.0;
    for (int i = 0; i < n; i++)
        if (fabs(a[i][i]) > scale)
            scale = fabs(a[i][i]);
    if (!(scale > 0.0))
        return false;
    for (int col = 0; col < n; col++)
    {
        int piv = col;
        for (int r = col + 1; r < n; r++)
            if (fabs(a[r][col]) > fabs(a[piv][col]))
                piv = r;
        if (fabs(a[piv][col]) < 1e-12 * scale)
            return false;
        if (piv != col)
        {
            for (int k = 0; k < n; k++)
            {
                double t = a[col][k];
                a[col][k] = a[piv][k];
                a[piv][k] = t;
            }
            double t = b[col];
            b[col] = b[piv];
            b[piv] = t;
        }
        for (int r = col + 1; r < n; r++)
        {
            double f = a[r][col] / a[col][col];
            for (int k = col; k < n; k++)
                a[r][k] -= f * a[col][k];
            b[r] -= f * b[col];
        }
    }
    for (int r = n - 1; r >= 0; r--)
    {
        double s = b[r];
        for (int k = r + 1; k < n; k++)
            s -= a[r][k] * x[k];
        x[r] = s / a[r][r];
    }
    return true;
}

RB02_CompassFitResult RB02_Compass_FitEllipsoid(const float (*samples)[3], uint16_t count, RB02_CompassCal *out,
                                                float *residualPct)
{
    if (residualPct)
        *residualPct = NAN;
    if (count < RB02_COMPASS_CAL_MIN_SAMPLES)
        return RB02_COMPASS_FIT_TOO_FEW;

    /* Centre on the mean and scale to unit RMS radius: the algebraic fit is
     * badly conditioned on raw counts (the Z axis, which turns at 30 degrees of
     * bank barely move, came out 120 uT off in the prototype without this). */
    double mu[3] = {0, 0, 0};
    for (uint16_t i = 0; i < count; i++)
        for (int k = 0; k < 3; k++)
            mu[k] += samples[i][k];
    for (int k = 0; k < 3; k++)
        mu[k] /= count;
    double rr = 0;
    for (uint16_t i = 0; i < count; i++)
        for (int k = 0; k < 3; k++)
        {
            double d = samples[i][k] - mu[k];
            rr += d * d;
        }
    double kscale = sqrt(rr / count);
    if (!(kscale > 0.0))
        return RB02_COMPASS_FIT_DEGENERATE;

    /* A x^2 + B y^2 + C z^2 + D x + E y + F z = 1, least squares */
    double N[6][6] = {{0}};
    double rhs[6] = {0};
    for (uint16_t i = 0; i < count; i++)
    {
        double q[3];
        for (int k = 0; k < 3; k++)
            q[k] = (samples[i][k] - mu[k]) / kscale;
        double row[6] = {q[0] * q[0], q[1] * q[1], q[2] * q[2], q[0], q[1], q[2]};
        for (int r = 0; r < 6; r++)
        {
            rhs[r] += row[r];
            for (int c = 0; c < 6; c++)
                N[r][c] += row[r] * row[c];
        }
    }
    double p[6];
    if (!solve(N, rhs, p, 6))
        return RB02_COMPASS_FIT_DEGENERATE;
    if (!(p[0] > 0.0) || !(p[1] > 0.0) || !(p[2] > 0.0))
        return RB02_COMPASS_FIT_DEGENERATE;
    double o[3], s[3];
    double G = 1.0;
    for (int k = 0; k < 3; k++)
    {
        o[k] = -p[3 + k] / (2.0 * p[k]);
        G += p[k] * o[k] * o[k];
    }
    if (!(G > 0.0))
        return RB02_COMPASS_FIT_DEGENERATE;
    for (int k = 0; k < 3; k++)
        s[k] = sqrt(G / p[k]);

    /* Residual: how far the calibrated points are from the unit sphere */
    double ss = 0.0;
    for (uint16_t i = 0; i < count; i++)
    {
        double n2 = 0.0;
        for (int k = 0; k < 3; k++)
        {
            double v = ((samples[i][k] - mu[k]) / kscale - o[k]) / s[k];
            n2 += v * v;
        }
        double e = sqrt(n2) - 1.0;
        ss += e * e;
    }
    float residual = (float)(100.0 * sqrt(ss / count));
    if (residualPct)
        *residualPct = residual;

    RB02_CompassCal cal;
    float smin = 1e30f, smax = 0.0f;
    for (int k = 0; k < 3; k++)
    {
        cal.offset[k] = (float)(o[k] * kscale + mu[k]);
        cal.scale[k] = (float)(s[k] * kscale);
        if (cal.scale[k] < smin)
            smin = cal.scale[k];
        if (cal.scale[k] > smax)
            smax = cal.scale[k];
    }
    cal.valid = true;
    if (out)
        *out = cal;

    if (smin < RB02_COMPASS_CAL_SCALE_MIN_UT || smax > RB02_COMPASS_CAL_SCALE_MAX_UT ||
        smax > RB02_COMPASS_CAL_SCALE_RATIO_MAX * smin)
        return RB02_COMPASS_FIT_IMPLAUSIBLE;
    if (residual > RB02_COMPASS_CAL_RESIDUAL_MAX_PCT)
        return RB02_COMPASS_FIT_RESIDUAL_HIGH;
    return RB02_COMPASS_FIT_OK;
}

RB02_CompassFitResult RB02_CompassCollector_Fit(const RB02_CompassCollector *col, RB02_CompassCal *out,
                                                float *residualPct)
{
    if (residualPct)
        *residualPct = NAN;
    if (col->count < RB02_COMPASS_CAL_MIN_SAMPLES)
        return RB02_COMPASS_FIT_TOO_FEW;
    if (RB02_CompassCollector_CoveragePct(col) < RB02_COMPASS_CAL_COVERAGE_PCT)
        return RB02_COMPASS_FIT_LOW_COVERAGE;
    return RB02_Compass_FitEllipsoid((const float(*)[3])col->samples, col->count, out, residualPct);
}

const char *RB02_Compass_FitName(RB02_CompassFitResult r)
{
    switch (r)
    {
    case RB02_COMPASS_FIT_OK:
        return "OK";
    case RB02_COMPASS_FIT_TOO_FEW:
        return "TOO FEW SAMPLES";
    case RB02_COMPASS_FIT_LOW_COVERAGE:
        return "LOW COVERAGE";
    case RB02_COMPASS_FIT_DEGENERATE:
        return "NO FIT";
    case RB02_COMPASS_FIT_IMPLAUSIBLE:
        return "IMPLAUSIBLE";
    case RB02_COMPASS_FIT_RESIDUAL_HIGH:
        return "RESIDUAL HIGH";
    }
    return "?";
}
