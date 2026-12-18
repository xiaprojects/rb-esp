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
    float b[3];
    if (!RB02_Compass_BodyField(cal, mount, false, 0.0f, pitchDeg, rollDeg, raw, b))
        return NAN;
    return RB02_Compass_NormalizeDeg(RB02_Compass_TiltHeading(pitchDeg, rollDeg, b) + offsetDeg);
}

float RB02_Compass_HeadingFromRawLevel(const RB02_CompassCal *cal, const float mount[3][3], float offsetDeg,
                                       float pitchDeg, float rollDeg, const float raw[3], float tanDip)
{
    float b[3];
    if (!RB02_Compass_BodyField(cal, mount, true, tanDip, pitchDeg, rollDeg, raw, b))
        return NAN;
    return RB02_Compass_NormalizeDeg(RB02_Compass_TiltHeading(pitchDeg, rollDeg, b) + offsetDeg);
}

bool RB02_Compass_BodyField(const RB02_CompassCal *cal, const float mount[3][3], bool level, float tanDip,
                            float pitchDeg, float rollDeg, const float raw[3], float b[3])
{
    float c[3];
    if (!level)
    {
        if (!RB02_Compass_Calibrate(cal, raw, c))
            return false;
        RB02_Compass_ToBody(mount, c, b);
        return true;
    }
    if (!cal_usable(cal))
        return false;
    for (int k = 0; k < 3; k++)
        c[k] = (raw[k] - cal->offset[k]) / cal->scale[k];
    /* The chip axis the mounting puts vertical is not read */
    for (int k = 0; k < 3; k++)
        if (fabsf(mount[2][k]) > 0.5f)
            c[k] = 0.0f;
    RB02_Compass_ToBody(mount, c, b);
    float th = pitchDeg * RB02_COMPASS_DEG2RAD, ph = rollDeg * RB02_COMPASS_DEG2RAD;
    float cc = cosf(ph) * cosf(th);
    if (cc < 0.25f) /* beyond 75 degrees, or inverted */
        return false;
    /* earth down = -sin(th) bx + sin(ph) cos(th) by + cos(ph) cos(th) bz = tanDip */
    b[2] = (tanDip + sinf(th) * b[0] - sinf(ph) * cosf(th) * b[1]) / cc;
    float n = sqrtf(b[0] * b[0] + b[1] * b[1] + b[2] * b[2]);
    if (!(n > 1e-9f))
        return false;
    for (int k = 0; k < 3; k++)
        b[k] /= n;
    return true;
}

float RB02_Compass_Smooth(float last, float now, float alpha)
{
    if (alpha >= 1.0f)
        return RB02_Compass_NormalizeDeg(now);
    last = RB02_Compass_NormalizeDeg(last);
    return RB02_Compass_NormalizeDeg(last + alpha * RB02_Compass_DiffDeg(now, last));
}

float RB02_Compass_FilterAlpha(uint8_t n)
{
    if (n > RB02_COMPASS_FILTER_MAX)
        n = RB02_COMPASS_FILTER_MAX;
    return 1.0f / (float)(n + 1);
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
    bool mirrored = index >= RB02_COMPASS_ROTATIONS;
    index %= RB02_COMPASS_ROTATIONS;
    const float *x = dirVec[index / 4];
    const float *z = dirVec[zChoices[index / 4][index % 4]];
    /* Right handed: chip Y = chip Z x chip X; mirrored: the opposite */
    float sy = mirrored ? -1.0f : 1.0f;
    float y[3] = {
        sy * (z[1] * x[2] - z[2] * x[1]),
        sy * (z[2] * x[0] - z[0] * x[2]),
        sy * (z[0] * x[1] - z[1] * x[0]),
    };
    /* Column j is where chip axis j points in the body frame */
    for (int r = 0; r < 3; r++)
    {
        mount[r][0] = x[r];
        mount[r][1] = y[r];
        mount[r][2] = z[r];
    }
}

void RB02_Compass_MountMatrixSkew(uint8_t index, float skewDeg, float mount[3][3])
{
    float m[3][3];
    RB02_Compass_MountMatrix(index, m);
    float c = cosf(skewDeg * RB02_COMPASS_DEG2RAD), s = sinf(skewDeg * RB02_COMPASS_DEG2RAD);
    for (int col = 0; col < 3; col++)
    {
        mount[0][col] = c * m[0][col] - s * m[1][col];
        mount[1][col] = s * m[0][col] + c * m[1][col];
        mount[2][col] = m[2][col];
    }
}

const char *RB02_Compass_MountName(uint8_t index)
{
    static char buf[24];
    if (index >= RB02_COMPASS_MOUNTINGS)
        index = RB02_COMPASS_MOUNTING_DEFAULT;
    bool mirrored = index >= RB02_COMPASS_ROTATIONS;
    index %= RB02_COMPASS_ROTATIONS;
    const char *x = dirName[index / 4];
    const char *z = dirName[zChoices[index / 4][index % 4]];
    /* Where chip Y points: in a mirrored mounting it is not the right-handed one */
    float m[3][3];
    RB02_Compass_MountMatrix((uint8_t)(index + (mirrored ? RB02_COMPASS_ROTATIONS : 0)), m);
    const char *y = "";
    for (int d = 0; d < 6; d++)
        if (m[0][1] == dirVec[d][0] && m[1][1] == dirVec[d][1] && m[2][1] == dirVec[d][2])
            y = dirName[d];
    /* No snprintf: keep the core free of stdio */
    char *p = buf;
    const char *rot[] = {"X ", x, " Z ", z};
    const char *mir[] = {"X ", x, " Y ", y, " Z ", z};
    const char *const *parts = mirrored ? mir : rot;
    unsigned nparts = mirrored ? 6 : 4;
    for (unsigned i = 0; i < nparts; i++)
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

void RB02_Compass_SetMountingSkew(RB02_Compass *c, uint8_t index, float skewDeg)
{
    RB02_Compass_MountMatrixSkew(index, skewDeg, c->mount);
    c->haveHeading = false;
}

void RB02_Compass_SetLevel(RB02_Compass *c, bool level, float dipDeg)
{
    c->level = level;
    c->tanDip = tanf(dipDeg * RB02_COMPASS_DEG2RAD);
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
    float body[3];
    float h = NAN;
    if (RB02_Compass_BodyField(&c->cal, (const float(*)[3])c->mount, c->level, c->tanDip, pitchDeg, rollDeg, raw, body))
        h = RB02_Compass_NormalizeDeg(RB02_Compass_TiltHeading(pitchDeg, rollDeg, body) + c->headingOffset);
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
    memcpy(c->body, body, sizeof(c->body));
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

void RB02_CompassCollector_StartLevel(RB02_CompassCollector *col, float (*buffer)[3], uint16_t capacity)
{
    RB02_CompassCollector_Start(col, buffer, capacity);
    col->level = true;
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
    if (col->level && !isnan(headingDeg))
    {
        unsigned sector = (unsigned)(RB02_Compass_NormalizeDeg(headingDeg) / (360.0f / RB02_COMPASS_CAL_SECTORS));
        if (sector >= RB02_COMPASS_CAL_SECTORS)
            sector = RB02_COMPASS_CAL_SECTORS - 1;
        col->bins |= 1u << sector;
    }
    else if (fabsf(rollDeg) >= RB02_COMPASS_CAL_BANK_DEG && fabsf(rollDeg) < 90.0f && !isnan(headingDeg))
    {
        unsigned sector = (unsigned)(RB02_Compass_NormalizeDeg(headingDeg) / (360.0f / RB02_COMPASS_CAL_SECTORS));
        if (sector >= RB02_COMPASS_CAL_SECTORS)
            sector = RB02_COMPASS_CAL_SECTORS - 1;
        unsigned side = rollDeg > 0.0f ? 1u : 0u;
        col->bins |= 1u << (side * RB02_COMPASS_CAL_SECTORS + sector);
    }
    if (col->count >= col->capacity)
        return false;
    /* The mean of the last RB02_COMPASS_CAL_AVERAGE samples: chip noise is not a step */
    memcpy(col->recent[col->recentNext], raw, sizeof(col->recent[0]));
    col->recentNext = (uint8_t)((col->recentNext + 1) % RB02_COMPASS_CAL_AVERAGE);
    if (col->recentCount < RB02_COMPASS_CAL_AVERAGE)
        col->recentCount++;
    float mean[3] = {0, 0, 0};
    for (unsigned i = 0; i < col->recentCount; i++)
        for (int k = 0; k < 3; k++)
            mean[k] += col->recent[i][k];
    for (int k = 0; k < 3; k++)
        mean[k] /= col->recentCount;
    /* Has the field moved? Judged on the mean, so noise is not a step. What is
     * stored is the mean of only the last RB02_COMPASS_CAL_STORE_AVERAGE: it
     * halves the noise, where a longer one taken across a quick roll reversal
     * would sit off the ellipsoid. */
    float stored[3] = {0, 0, 0};
    unsigned ns = col->recentCount < RB02_COMPASS_CAL_STORE_AVERAGE ? col->recentCount : RB02_COMPASS_CAL_STORE_AVERAGE;
    for (unsigned i = 0; i < ns; i++)
    {
        unsigned j = (col->recentNext + RB02_COMPASS_CAL_AVERAGE - 1 - i) % RB02_COMPASS_CAL_AVERAGE;
        for (int k = 0; k < 3; k++)
            stored[k] += col->recent[j][k] / (float)ns;
    }
    float n2 = mean[0] * mean[0] + mean[1] * mean[1] + mean[2] * mean[2];
    if (col->haveLast)
    {
        float d0 = mean[0] - col->last[0], d1 = mean[1] - col->last[1], d2 = mean[2] - col->last[2];
        float step = RB02_COMPASS_CAL_MIN_STEP;
        if (d0 * d0 + d1 * d1 + d2 * d2 < step * step * n2)
            return false;
    }
    memcpy(col->samples[col->count], stored, sizeof(float) * 3);
    memcpy(col->last, mean, sizeof(col->last));
    col->haveLast = true;
    col->count++;
    return true;
}

uint8_t RB02_CompassCollector_CoveragePct(const RB02_CompassCollector *col)
{
    unsigned filled = 0;
    unsigned bins = (col->level ? 1u : 2u) * RB02_COMPASS_CAL_SECTORS;
    for (unsigned i = 0; i < bins; i++)
        if (col->bins & (1u << i))
            filled++;
    return (uint8_t)(filled * 100u / bins);
}

bool RB02_CompassCollector_Ready(const RB02_CompassCollector *col)
{
    /* A level calibration needs the whole turn: every sector */
    return col->count >= RB02_COMPASS_CAL_MIN_SAMPLES &&
           RB02_CompassCollector_CoveragePct(col) >= (col->level ? 100 : RB02_COMPASS_CAL_COVERAGE_PCT);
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

    /* Spread (standard deviation) of each chip axis over the collection */
    double mean[3] = {0, 0, 0}, var[3] = {0, 0, 0};
    for (uint16_t i = 0; i < col->count; i++)
        for (int k = 0; k < 3; k++)
            mean[k] += col->samples[i][k];
    for (int k = 0; k < 3; k++)
        mean[k] /= col->count;
    for (uint16_t i = 0; i < col->count; i++)
        for (int k = 0; k < 3; k++)
        {
            double d = col->samples[i][k] - mean[k];
            var[k] += d * d;
        }
    double widest = 0.0;
    for (int k = 0; k < 3; k++)
        if (var[k] > widest)
            widest = var[k];
    for (int k = 0; k < 3; k++)
        if (var[k] < (double)RB02_COMPASS_CAL_AXIS_STILL_RATIO * RB02_COMPASS_CAL_AXIS_STILL_RATIO * widest)
            return (RB02_CompassFitResult)(RB02_COMPASS_FIT_STILL_X + k);
    return RB02_Compass_FitEllipsoid((const float(*)[3])col->samples, col->count, out, residualPct);
}

RB02_CompassFitResult RB02_Compass_FitLevel(const float (*samples)[3], const float *headings, uint16_t count,
                                            RB02_CompassCal *out, uint8_t *mounting, float *residualPct)
{
    if (residualPct)
        *residualPct = NAN;
    if (count < RB02_COMPASS_CAL_MIN_SAMPLES)
        return RB02_COMPASS_FIT_TOO_FEW;

    /* The vertical chip axis: the one that stayed still */
    double mu[3] = {0, 0, 0}, var[3] = {0, 0, 0};
    for (uint16_t n = 0; n < count; n++)
        for (int k = 0; k < 3; k++)
            mu[k] += samples[n][k];
    for (int k = 0; k < 3; k++)
        mu[k] /= count;
    for (uint16_t n = 0; n < count; n++)
        for (int k = 0; k < 3; k++)
            var[k] += (samples[n][k] - mu[k]) * (samples[n][k] - mu[k]);
    int kv = 0;
    for (int k = 1; k < 3; k++)
        if (var[k] < var[kv])
            kv = k;
    int ki = kv == 0 ? 1 : 0;           /* forward: chip X, else Y */
    int kj = 3 - kv - ki;               /* the other horizontal axis */
    double vmin = var[ki] < var[kj] ? var[ki] : var[kj];
    double ratio = RB02_COMPASS_LEVEL_VERTICAL_RATIO;
    if (!(var[kv] < ratio * ratio * vmin))
        return RB02_COMPASS_FIT_NOT_FLAT;

    /* Ellipse A u^2 + B v^2 + C u + D v = 1 on the horizontal axes, centred and
     * scaled for conditioning as the 3D fit */
    double ks = sqrt((var[ki] + var[kj]) / count);
    if (!(ks > 0.0))
        return RB02_COMPASS_FIT_DEGENERATE;
    double N[6][6] = {{0}};
    double rhs[6] = {0};
    for (uint16_t n = 0; n < count; n++)
    {
        double u = (samples[n][ki] - mu[ki]) / ks, v = (samples[n][kj] - mu[kj]) / ks;
        double row[4] = {u * u, v * v, u, v};
        for (int r = 0; r < 4; r++)
        {
            rhs[r] += row[r];
            for (int c = 0; c < 4; c++)
                N[r][c] += row[r] * row[c];
        }
    }
    double p[6];
    if (!solve(N, rhs, p, 4) || !(p[0] > 0.0) || !(p[1] > 0.0))
        return RB02_COMPASS_FIT_DEGENERATE;
    double o[2] = {-p[2] / (2.0 * p[0]), -p[3] / (2.0 * p[1])};
    double G = 1.0 + p[0] * o[0] * o[0] + p[1] * o[1] * o[1];
    if (!(G > 0.0))
        return RB02_COMPASS_FIT_DEGENERATE;
    double s[2] = {sqrt(G / p[0]), sqrt(G / p[1])};

    RB02_CompassCal cal;
    cal.offset[ki] = (float)(o[0] * ks + mu[ki]);
    cal.offset[kj] = (float)(o[1] * ks + mu[kj]);
    cal.scale[ki] = (float)(s[0] * ks);
    cal.scale[kj] = (float)(s[1] * ks);
    cal.offset[kv] = (float)mu[kv];
    cal.scale[kv] = 0.5f * (cal.scale[ki] + cal.scale[kj]);
    cal.valid = true;

    /* Residual, and the field's angle against the gyro heading */
    double ss = 0.0, sxy = 0.0, sxx = 0.0, lastA = 0.0;
    for (uint16_t n = 0; n < count; n++)
    {
        double u = (samples[n][ki] - cal.offset[ki]) / cal.scale[ki];
        double v = (samples[n][kj] - cal.offset[kj]) / cal.scale[kj];
        double e = sqrt(u * u + v * v) - 1.0;
        ss += e * e;
        double a = atan2(v, u) / RB02_COMPASS_DEG2RAD;
        if (n > 0 && headings && !isnan(headings[n]) && !isnan(headings[n - 1]))
        {
            double da = RB02_Compass_DiffDeg((float)a, (float)lastA);
            double dh = RB02_Compass_DiffDeg(headings[n], headings[n - 1]);
            sxy += da * dh;
            sxx += dh * dh;
        }
        lastA = a;
    }
    float residual = (float)(100.0 * sqrt(ss / count));
    if (residualPct)
        *residualPct = residual;
    if (out)
        *out = cal;

    float smin = cal.scale[ki] < cal.scale[kj] ? cal.scale[ki] : cal.scale[kj];
    float smax = cal.scale[ki] > cal.scale[kj] ? cal.scale[ki] : cal.scale[kj];
    if (smin < RB02_COMPASS_LEVEL_SCALE_MIN_UT || smax > RB02_COMPASS_CAL_SCALE_MAX_UT ||
        smax > RB02_COMPASS_CAL_SCALE_RATIO_MAX * smin)
        return RB02_COMPASS_FIT_IMPLAUSIBLE;
    if (residual > RB02_COMPASS_CAL_RESIDUAL_MAX_PCT)
        return RB02_COMPASS_FIT_RESIDUAL_HIGH;

    /* With chip kj to the right wing the field's body angle atan2(right, fwd)
     * is -heading: it turns against the gyro. Turning with it, kj is left. */
    if (!(sxx > 0.0) || fabs(sxy / sxx) < RB02_COMPASS_LEVEL_MIN_SLOPE)
        return RB02_COMPASS_FIT_NO_TURN;
    float right = sxy / sxx < 0.0 ? 1.0f : -1.0f;

    /* The mounting with chip ki forward, kj right (or left), kv down (else up) */
    int found = -1;
    for (int pass = 0; pass < 2 && found < 0; pass++)
        for (uint8_t idx = 0; idx < RB02_COMPASS_MOUNTINGS && found < 0; idx++)
        {
            float m[3][3];
            RB02_Compass_MountMatrix(idx, m);
            if (m[0][ki] == 1.0f && m[1][kj] == right && m[2][kv] == (pass == 0 ? 1.0f : -1.0f))
                found = idx;
        }
    if (found < 0)
        return RB02_COMPASS_FIT_DEGENERATE;
    if (mounting)
        *mounting = (uint8_t)found;
    return RB02_COMPASS_FIT_OK;
}

bool RB02_Compass_GroundAttitudeOk(float pitchDeg, float rollDeg)
{
    return fabsf(rollDeg) <= RB02_COMPASS_TURN_MAX_ROLL_DEG && pitchDeg >= RB02_COMPASS_TURN_MIN_PITCH_DEG &&
           pitchDeg <= RB02_COMPASS_TURN_MAX_PITCH_DEG;
}

/* Eigenvectors (columns of v) of the symmetric 3x3 a, by Jacobi rotations; the
 * eigenvalues are left on a's diagonal */
static void eigen3(double a[3][3], double v[3][3])
{
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            v[i][j] = i == j ? 1.0 : 0.0;
    for (int sweep = 0; sweep < 12; sweep++)
        for (int p = 0; p < 2; p++)
            for (int q = p + 1; q < 3; q++)
            {
                if (a[p][q] == 0.0)
                    continue;
                double th = 0.5 * atan2(2.0 * a[p][q], a[q][q] - a[p][p]);
                double c = cos(th), s = sin(th);
                for (int k = 0; k < 3; k++)
                {
                    double x = a[k][p], y = a[k][q];
                    a[k][p] = c * x - s * y;
                    a[k][q] = s * x + c * y;
                }
                for (int k = 0; k < 3; k++)
                {
                    double x = a[p][k], y = a[q][k];
                    a[p][k] = c * x - s * y;
                    a[q][k] = s * x + c * y;
                }
                for (int k = 0; k < 3; k++)
                {
                    double x = v[k][p], y = v[k][q];
                    v[k][p] = c * x - s * y;
                    v[k][q] = s * x + c * y;
                }
            }
}

RB02_CompassFitResult RB02_Compass_FitTurn(const RB02_CompassCal *shape, const float (*samples)[3],
                                           const float *headings, uint16_t count, float dipDeg, bool mirrored,
                                           RB02_CompassCal *out, float *residualPct)
{
    if (residualPct)
        *residualPct = NAN;
    if (count < RB02_COMPASS_CAL_MIN_SAMPLES)
        return RB02_COMPASS_FIT_TOO_FEW;
    if (!cal_usable(shape) || !(fabsf(dipDeg) <= 85.0f))
        return RB02_COMPASS_FIT_DEGENERATE;

    /* The readings through the 3D calibration: the field is about 1 */
#define TURN_U(i, k) ((samples[i][k] - shape->offset[k]) / (double)shape->scale[k])
    double mu[3] = {0, 0, 0}, cov[3][3] = {{0}}, v[3][3];
    for (uint16_t i = 0; i < count; i++)
        for (int k = 0; k < 3; k++)
            mu[k] += TURN_U(i, k);
    for (int k = 0; k < 3; k++)
        mu[k] /= count;
    for (uint16_t i = 0; i < count; i++)
        for (int r = 0; r < 3; r++)
            for (int c = 0; c < 3; c++)
                cov[r][c] += (TURN_U(i, r) - mu[r]) * (TURN_U(i, c) - mu[c]) / count;
    eigen3(cov, v);

    /* The vertical: the direction the field did not move in */
    int kv = 0;
    for (int k = 1; k < 3; k++)
        if (cov[k][k] < cov[kv][kv])
            kv = k;
    double e1[3], e2[3], down[3];
    for (int k = 0; k < 3; k++)
    {
        down[k] = v[k][kv];
        e1[k] = v[k][(kv + 1) % 3];
    }
    e2[0] = down[1] * e1[2] - down[2] * e1[1];
    e2[1] = down[2] * e1[0] - down[0] * e1[2];
    e2[2] = down[0] * e1[1] - down[1] * e1[0];

    /* The circle in that plane: x^2 + y^2 = 2 a x + 2 b y + c, least squares */
    double N[6][6] = {{0}}, rhs[6] = {0}, p[6];
    for (uint16_t i = 0; i < count; i++)
    {
        double x = 0.0, y = 0.0;
        for (int k = 0; k < 3; k++)
        {
            x += (TURN_U(i, k) - mu[k]) * e1[k];
            y += (TURN_U(i, k) - mu[k]) * e2[k];
        }
        double row[3] = {2.0 * x, 2.0 * y, 1.0};
        for (int r = 0; r < 3; r++)
        {
            rhs[r] += row[r] * (x * x + y * y);
            for (int c = 0; c < 3; c++)
                N[r][c] += row[r] * row[c];
        }
    }
    if (!solve(N, rhs, p, 3))
        return RB02_COMPASS_FIT_DEGENERATE;
    double h2 = p[2] + p[0] * p[0] + p[1] * p[1];
    if (!(h2 > 1e-6))
        return RB02_COMPASS_FIT_DEGENERATE;
    double H = sqrt(h2);

    /* Residual, in and out of the plane, and the field's angle about `down` against the gyro */
    double ss = 0.0, sxy = 0.0, sxx = 0.0, lastA = 0.0;
    for (uint16_t i = 0; i < count; i++)
    {
        double x = -p[0], y = -p[1], z = 0.0;
        for (int k = 0; k < 3; k++)
        {
            double d = TURN_U(i, k) - mu[k];
            x += d * e1[k];
            y += d * e2[k];
            z += d * down[k];
        }
        double e = sqrt(x * x + y * y) - H;
        ss += e * e + z * z;
        double a = atan2(y, x) / RB02_COMPASS_DEG2RAD;
        if (i > 0 && !isnan(headings[i]) && !isnan(headings[i - 1]))
        {
            double da = RB02_Compass_DiffDeg((float)a, (float)lastA);
            double dh = RB02_Compass_DiffDeg(headings[i], headings[i - 1]);
            sxy += da * dh;
            sxx += dh * dh;
        }
        lastA = a;
    }
    float residual = (float)(100.0 * sqrt(ss / count) / H);
    if (residualPct)
        *residualPct = residual;
    if (residual > RB02_COMPASS_TURN_RESIDUAL_MAX_PCT)
        return RB02_COMPASS_FIT_RESIDUAL_HIGH;

    /* About down the field turns against the heading. Turning with it, the
     * normal found points up; a left-handed chip sees it the other way. */
    if (!(sxx > 0.0) || fabs(sxy / sxx) < RB02_COMPASS_LEVEL_MIN_SLOPE)
        return RB02_COMPASS_FIT_NO_TURN;
    double sign = (sxy > 0.0) != mirrored ? -1.0 : 1.0;

    double field = H / cos(dipDeg * RB02_COMPASS_DEG2RAD);
    double vertical = H * tan(dipDeg * RB02_COMPASS_DEG2RAD);
    RB02_CompassCal cal;
    double moved = 0.0;
    for (int k = 0; k < 3; k++)
    {
        double o = mu[k] + p[0] * e1[k] + p[1] * e2[k] - sign * vertical * down[k];
        moved += o * o;
        cal.offset[k] = (float)(shape->offset[k] + o * shape->scale[k]);
        cal.scale[k] = (float)(shape->scale[k] * field);
    }
#undef TURN_U
    cal.valid = true;
    if (out)
        *out = cal;
    if (field < RB02_COMPASS_TURN_FIELD_MIN || field > RB02_COMPASS_TURN_FIELD_MAX)
        return RB02_COMPASS_FIT_TURN_FIELD;
    if (sqrt(moved) > RB02_COMPASS_TURN_MAX_MOVE)
        return RB02_COMPASS_FIT_IMPLAUSIBLE;
    return RB02_COMPASS_FIT_OK;
}

RB02_CompassFitResult RB02_CompassCollector_FitTurn(const RB02_CompassCollector *col, const RB02_CompassCal *shape,
                                                    const float *headings, float dipDeg, bool mirrored,
                                                    RB02_CompassCal *out, float *residualPct)
{
    if (residualPct)
        *residualPct = NAN;
    if (col->count < RB02_COMPASS_CAL_MIN_SAMPLES)
        return RB02_COMPASS_FIT_TOO_FEW;
    if (RB02_CompassCollector_CoveragePct(col) < 100)
        return RB02_COMPASS_FIT_LOW_COVERAGE;
    return RB02_Compass_FitTurn(shape, (const float(*)[3])col->samples, headings, col->count, dipDeg, mirrored, out,
                                residualPct);
}

/* The mounting index of matrix m, or -1 */
static int mount_index(const float m[3][3])
{
    for (uint8_t idx = 0; idx < RB02_COMPASS_MOUNTINGS; idx++)
    {
        float t[3][3];
        RB02_Compass_MountMatrix(idx, t);
        bool same = true;
        for (int r = 0; r < 3 && same; r++)
            for (int c = 0; c < 3 && same; c++)
                same = fabsf(t[r][c] - m[r][c]) < 0.5f;
        if (same)
            return idx;
    }
    return -1;
}

/* Circular spread (degrees) of heading - gyro over n samples, with the mounting
 * m; level: the level calibration's heading. INFINITY if too few are usable. */
static float gyro_spread(const RB02_CompassCal *cal, const float m[3][3], bool level, float tanDip, const float (*raw)[3],
                         const float *pitch, const float *roll, const float *gyro, uint16_t n, unsigned minUsed)
{
    double sx = 0.0, sy = 0.0;
    unsigned used = 0;
    for (uint16_t i = 0; i < n; i++)
    {
        float h = level ? RB02_Compass_HeadingFromRawLevel(cal, m, 0.0f, pitch[i], roll[i], raw[i], tanDip)
                        : RB02_Compass_HeadingFromRaw(cal, m, 0.0f, pitch[i], roll[i], raw[i]);
        if (isnan(h) || isnan(gyro[i]))
            continue;
        double d = RB02_Compass_DiffDeg(h, gyro[i]) * RB02_COMPASS_DEG2RAD;
        sx += cos(d);
        sy += sin(d);
        used++;
    }
    if (used < minUsed || used == 0)
        return INFINITY;
    double R = sqrt(sx * sx + sy * sy) / used;
    if (R > 1.0)
        R = 1.0;
    return R > 0.0 ? (float)(sqrt(-2.0 * log(R)) / RB02_COMPASS_DEG2RAD) : INFINITY;
}

/* One swing point with the mounting m: the field with the tilt removed
 * (forward, right, down), not normalised: an off centre shows as it is */
static bool swing_level(const RB02_CompassCal *cal, const float m[3][3], const RB02_CompassSwingPoint *p, float e[3])
{
    if (!cal_usable(cal))
        return false;
    float c[3], b[3];
    for (int k = 0; k < 3; k++)
        c[k] = (p->raw[k] - cal->offset[k]) / cal->scale[k];
    RB02_Compass_ToBody(m, c, b);
    float th = p->pitch * RB02_COMPASS_DEG2RAD, ph = p->roll * RB02_COMPASS_DEG2RAD;
    e[0] = b[0] * cosf(th) + b[1] * sinf(th) * sinf(ph) + b[2] * sinf(th) * cosf(ph);
    e[1] = b[1] * cosf(ph) - b[2] * sinf(ph);
    e[2] = -sinf(th) * b[0] + sinf(ph) * cosf(th) * b[1] + cosf(ph) * cosf(th) * b[2];
    return true;
}

/* How well the mounting m reads the points: r's deviations, dip and errDeg,
 * and *o the mean heading - point. false: a point is not usable */
static bool swing_candidate(const RB02_CompassCal *cal, const float m[3][3], const RB02_CompassSwingPoint *points,
                            RB02_CompassSwingResult *r, float *o, float *dipSpread)
{
    float d[RB02_COMPASS_SWING_POINTS], dip[RB02_COMPASS_SWING_POINTS];
    double sx = 0.0, sy = 0.0, dipSum = 0.0;
    unsigned n = 0;
    for (int k = 0; k < RB02_COMPASS_SWING_POINTS; k++)
    {
        if (!points[k].taken)
            continue;
        float e[3];
        if (!swing_level(cal, m, &points[k], e))
            return false;
        float h = atan2f(-e[1], e[0]) * RB02_COMPASS_RAD2DEG;
        dip[k] = atan2f(e[2], sqrtf(e[0] * e[0] + e[1] * e[1])) * RB02_COMPASS_RAD2DEG;
        d[k] = RB02_Compass_DiffDeg(h, 90.0f * k);
        sx += cos(d[k] * RB02_COMPASS_DEG2RAD);
        sy += sin(d[k] * RB02_COMPASS_DEG2RAD);
        dipSum += dip[k];
        n++;
    }
    *o = (float)(atan2(sy, sx) / RB02_COMPASS_DEG2RAD);
    r->dipDeg = (float)(dipSum / n);
    r->errDeg = 0.0f;
    *dipSpread = 0.0f;
    for (int k = 0; k < RB02_COMPASS_SWING_POINTS; k++)
    {
        r->deviation[k] = NAN;
        if (!points[k].taken)
            continue;
        r->deviation[k] = RB02_Compass_DiffDeg(d[k], *o);
        if (fabsf(r->deviation[k]) > r->errDeg)
            r->errDeg = fabsf(r->deviation[k]);
        if (fabsf(dip[k] - r->dipDeg) > *dipSpread)
            *dipSpread = fabsf(dip[k] - r->dipDeg);
    }
    return true;
}

/* The horizontal centre of three or more level points, moved into the
 * calibration's offset (through the mounting m). false: too few points, or the
 * circle is not one (collinear) or too far off */
static bool swing_centre(const RB02_CompassCal *cal, const float m[3][3], const RB02_CompassSwingPoint *points,
                         RB02_CompassCal *out)
{
    *out = *cal;
    for (int iter = 0; iter < 3; iter++)
    {
        /* x^2 + y^2 = 2 a x + 2 b y + c, least squares */
        double A[3][3] = {{0}}, B[3] = {0};
        double th = 0.0, ph = 0.0; /* the attitude of the points */
        unsigned n = 0;
        for (int k = 0; k < RB02_COMPASS_SWING_POINTS; k++)
        {
            float e[3];
            if (!points[k].taken || !swing_level(out, m, &points[k], e))
                continue;
            double row[3] = {2.0 * e[0], 2.0 * e[1], 1.0}, rhs = (double)e[0] * e[0] + (double)e[1] * e[1];
            for (int i = 0; i < 3; i++)
            {
                for (int j = 0; j < 3; j++)
                    A[i][j] += row[i] * row[j];
                B[i] += row[i] * rhs;
            }
            th += points[k].pitch * RB02_COMPASS_DEG2RAD;
            ph += points[k].roll * RB02_COMPASS_DEG2RAD;
            n++;
        }
        if (n < 3)
            return false;
        /* Cramer */
        double det = A[0][0] * (A[1][1] * A[2][2] - A[1][2] * A[2][1]) -
                     A[0][1] * (A[1][0] * A[2][2] - A[1][2] * A[2][0]) +
                     A[0][2] * (A[1][0] * A[2][1] - A[1][1] * A[2][0]);
        if (fabs(det) < 1e-9)
            return false;
        double a = (B[0] * (A[1][1] * A[2][2] - A[1][2] * A[2][1]) - A[0][1] * (B[1] * A[2][2] - A[1][2] * B[2]) +
                    A[0][2] * (B[1] * A[2][1] - A[1][1] * B[2])) /
                   det;
        double b = (A[0][0] * (B[1] * A[2][2] - A[1][2] * B[2]) - B[0] * (A[1][0] * A[2][2] - A[1][2] * A[2][0]) +
                    A[0][2] * (A[1][0] * B[2] - B[1] * A[2][0])) /
                   det;
        /* The level shift (a, b, 0) into the body, swing_level() backwards at the mean
         * attitude (a tailwheel stands 10-15 degrees nose up), then to the chip */
        th /= n;
        ph /= n;
        double s[3] = {a * cos(th), a * sin(th) * sin(ph) + b * cos(ph), a * sin(th) * cos(ph) - b * sin(ph)};
        for (int k = 0; k < 3; k++)
            out->offset[k] += (float)((m[0][k] * s[0] + m[1][k] * s[1] + m[2][k] * s[2]) * out->scale[k]);
        if (fabs(a) < 1e-4 && fabs(b) < 1e-4)
            break;
    }
    float moved = 0.0f;
    for (int k = 0; k < 3; k++)
    {
        float dk = (out->offset[k] - cal->offset[k]) / cal->scale[k];
        moved += dk * dk;
    }
    return sqrtf(moved) <= RB02_COMPASS_SWING_MAX_CENTRE;
}

/* The same physical mounting: Rz(skew) M within a few degrees */
static bool same_mounting(uint8_t i1, float s1, uint8_t i2, float s2)
{
    float a[3][3], b[3][3];
    RB02_Compass_MountMatrixSkew(i1, s1, a);
    RB02_Compass_MountMatrixSkew(i2, s2, b);
    for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++)
            if (fabsf(a[r][c] - b[r][c]) > 0.2f)
                return false;
    return true;
}

RB02_CompassFitResult RB02_Compass_Swing(const RB02_CompassCal *cal, const RB02_CompassSwingPoint *points,
                                         float dipDeg, RB02_CompassSwingResult *out)
{
    RB02_CompassSwingResult none = {0};
    none.skewDeg = NAN;
    none.centreUt = NAN;
    none.dipDeg = NAN;
    none.errDeg = NAN;
    for (int k = 0; k < RB02_COMPASS_SWING_POINTS; k++)
        none.deviation[k] = NAN;
    if (out)
        *out = none;
    /* A quarter turn tells which way the heading turns: North and South alone do not */
    bool quarter = false;
    for (int k = 0; k < RB02_COMPASS_SWING_POINTS; k++)
        if (points[k].taken && points[(k + 1) % RB02_COMPASS_SWING_POINTS].taken)
            quarter = true;
    if (!quarter)
        return RB02_COMPASS_FIT_SWING_FEW;
    for (int k = 0; k + 1 < RB02_COMPASS_SWING_POINTS; k++)
        if (points[k].taken && points[k + 1].taken &&
            !(fabsf(RB02_Compass_DiffDeg(points[k + 1].gyro - points[k].gyro, 90.0f)) <
              RB02_COMPASS_SWING_TURN_TOL_DEG))
            return RB02_COMPASS_FIT_SWING_ORDER;
    for (int k = 0; k < RB02_COMPASS_SWING_POINTS; k++)
        if (points[k].taken && !RB02_Compass_GroundAttitudeOk(points[k].pitch, points[k].roll))
            return RB02_COMPASS_FIT_NOT_FLAT;
    if (!cal_usable(cal))
        return RB02_COMPASS_FIT_DEGENERATE;

    static RB02_CompassSwingResult match[RB02_COMPASS_MOUNTINGS];
    int matches = 0, best = -1;
    RB02_CompassSwingResult closest = none;
    float closestScore = INFINITY;
    for (uint8_t idx = 0; idx < RB02_COMPASS_MOUNTINGS; idx++)
    {
        RB02_CompassSwingResult r = none;
        r.mounting = idx;
        float skew = 0.0f, dipSpread = 0.0f;
        /* The points are a little tilted: the skew found is used for the tilt, and found again */
        for (int it = 0; it < 3; it++)
        {
            float m[3][3];
            RB02_Compass_MountMatrixSkew(idx, skew, m);
            /* The centre where these points put it, if they can: else the calibration's */
            if (!swing_centre(cal, m, points, &r.cal))
                r.cal = *cal;
            float o;
            if (!swing_candidate(&r.cal, m, points, &r, &o, &dipSpread))
                return RB02_COMPASS_FIT_DEGENERATE;
            skew = RB02_Compass_DiffDeg(skew + o, 0.0f); /* turned clockwise by o: heading - o reads them */
        }
        r.skewDeg = skew;
        float o = skew;
        float moved = 0.0f;
        for (int k = 0; k < 3; k++)
            moved += (r.cal.offset[k] - cal->offset[k]) * (r.cal.offset[k] - cal->offset[k]);
        r.centreUt = sqrtf(moved);
        bool sign = dipDeg == 0.0f || r.dipDeg * dipDeg > 0.0f;
        /* Only the smallest skew of the four quarter turns names the mounting (both, near 45:
         * the same one, as same_mounting() tells) */
        bool named = fabsf(o) <= 50.0f;
        float score = r.errDeg + dipSpread;
        if (sign && named && score < closestScore)
        {
            closestScore = score;
            closest = r;
        }
        if (!sign || !named || !(r.errDeg < RB02_COMPASS_SWING_MAX_ERR_DEG) ||
            !(dipSpread < RB02_COMPASS_SWING_MAX_DIP_SPREAD_DEG))
            continue;
        match[matches] = r;
        if (best < 0 || fabsf(r.skewDeg) < fabsf(match[best].skewDeg))
            best = matches;
        matches++;
    }
    if (best < 0)
    {
        if (out)
            *out = closest;
        return RB02_COMPASS_FIT_SWING_MISMATCH;
    }
    if (out)
        *out = match[best];
    /* Another that reads them is the same mounting (a skew of 45 either way), or it is not clear */
    for (int i = 0; i < matches; i++)
        if (!same_mounting(match[i].mounting, match[i].skewDeg, match[best].mounting, match[best].skewDeg))
            return RB02_COMPASS_FIT_SWING_UNCLEAR;
    return RB02_COMPASS_FIT_OK;
}

RB02_CompassFitResult RB02_Compass_LevelForward(const RB02_CompassCal *cal, uint8_t guess, const float (*raw)[3],
                                                const float *pitch, const float *roll, const float *gyro, uint16_t n,
                                                float tanDip, uint8_t *mounting, float *spreadDeg)
{
    if (spreadDeg)
        *spreadDeg = NAN;
    if (n < RB02_COMPASS_LEVEL_TILT_SAMPLES / 2)
        return RB02_COMPASS_FIT_NO_TILT;
    float g[3][3];
    RB02_Compass_MountMatrix(guess, g);
    float spread[4];
    int index[4];
    for (int q = 0; q < 4; q++)
    {
        /* Rz(90 q) * guess: the chip turned a quarter turn more about the vertical */
        static const float cs[4][2] = {{1, 0}, {0, 1}, {-1, 0}, {0, -1}};
        float c = cs[q][0], s = cs[q][1];
        float m[3][3];
        for (int col = 0; col < 3; col++)
        {
            m[0][col] = c * g[0][col] - s * g[1][col];
            m[1][col] = s * g[0][col] + c * g[1][col];
            m[2][col] = g[2][col];
        }
        index[q] = mount_index(m);
        spread[q] = index[q] < 0 ? INFINITY
                                 : gyro_spread(cal, m, true, tanDip, raw, pitch, roll, gyro, n,
                                               RB02_COMPASS_LEVEL_TILT_SAMPLES / 2);
    }
    int best = 0;
    for (int q = 1; q < 4; q++)
        if (spread[q] < spread[best])
            best = q;
    if (spreadDeg)
        *spreadDeg = spread[best];
    for (int q = 0; q < 4; q++)
        if (q != best && !(spread[q] > 2.0f * spread[best]))
            return RB02_COMPASS_FIT_NO_TILT;
    if (!(spread[best] < RB02_COMPASS_LEVEL_TILT_MAX_SPREAD_DEG))
        return RB02_COMPASS_FIT_NO_TILT;
    if (mounting)
        *mounting = (uint8_t)index[best];
    return RB02_COMPASS_FIT_OK;
}

RB02_CompassFitResult RB02_CompassCollector_FitLevel(const RB02_CompassCollector *col, const float *headings,
                                                     RB02_CompassCal *out, uint8_t *mounting, float *residualPct)
{
    if (residualPct)
        *residualPct = NAN;
    if (col->count < RB02_COMPASS_CAL_MIN_SAMPLES)
        return RB02_COMPASS_FIT_TOO_FEW;
    if (RB02_CompassCollector_CoveragePct(col) < 100)
        return RB02_COMPASS_FIT_LOW_COVERAGE;
    return RB02_Compass_FitLevel((const float(*)[3])col->samples, headings, col->count, out, mounting, residualPct);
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
    case RB02_COMPASS_FIT_STILL_X:
        return "X AXIS NOT MOVING";
    case RB02_COMPASS_FIT_STILL_Y:
        return "Y AXIS NOT MOVING";
    case RB02_COMPASS_FIT_STILL_Z:
        return "Z AXIS NOT MOVING";
    case RB02_COMPASS_FIT_NOT_FLAT:
        return "NOT FLAT";
    case RB02_COMPASS_FIT_NO_TURN:
        return "TURN UNCLEAR";
    case RB02_COMPASS_FIT_NO_TILT:
        return "TILT UNCLEAR";
    case RB02_COMPASS_FIT_SWING_FEW:
        return "NEED 2 POINTS 90 APART";
    case RB02_COMPASS_FIT_SWING_MISMATCH:
        return "POINTS DISAGREE";
    case RB02_COMPASS_FIT_SWING_UNCLEAR:
        return "MOUNTING UNCLEAR";
    case RB02_COMPASS_FIT_SWING_ORDER:
        return "TURN RIGHT: N E S W";
    case RB02_COMPASS_FIT_TURN_FIELD:
        return "DIP OR PLACE";
    }
    return "?";
}
