/*
 * RB-02 compass: the core (RB02_Compass.c), the TRK screen's heading source
 * (RB02_HeadingSource.c), NVS persistence (RB02_CompassStore.c) and the
 * magnetometer drivers and registry (main/Magnetometer/) on a scripted bus.
 *
 * Fixtures: three RB-01 flights of the test aircraft (QMC5883P on a GY-85, chip frame,
 * about mG, 1 Hz rows of a 20 Hz 7/8 EWMA), with the heading RB-01's roastbeef
 * computes for each row (ref_heading_deg, common.HeadingFromMagQ). See
 * roastbeef docs/tech-debt/rb02-compass-port.md section 5.
 */
#include "unity.h"
#include "host_stubs.h"
#include "fake_mag_bus.h"
#include "RB_Mag.h"
#include "RB02_Compass.h"
#include "RB02_CompassStore.h"
#include "RB02_HeadingSource.h"
#include "nvs.h"
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef RB_TEST_DIR
#define RB_TEST_DIR "."
#endif

static int verbose(void)
{
    const char *v = getenv("RB_TEST_VERBOSE");
    return v && *v && *v != '0';
}

/* ---- Fixtures --------------------------------------------------------------- */

typedef struct
{
    char t[32]; /* HH:MM:SS */
    float pitch, roll;
    float m[3];
    float rb01Heading;
    float track, gsKt, turnRate, gLoad;
    float ref;
} MagRow;

#define MAX_ROWS 2000
static MagRow rows[MAX_ROWS];

static int load_fixture(const char *name, MagRow *out, int max)
{
    char path[512];
    snprintf(path, sizeof(path), "%s/fixtures/%s", RB_TEST_DIR, name);
    FILE *f = fopen(path, "r");
    TEST_ASSERT_NOT_NULL_MESSAGE(f, path);
    char line[512];
    int n = 0;
    TEST_ASSERT_NOT_NULL(fgets(line, sizeof(line), f)); /* header */
    TEST_ASSERT_EQUAL_STRING_LEN("t_utc,pitch_deg,roll_deg,mx,my,mz", line, 33);
    while (fgets(line, sizeof(line), f) && n < max)
    {
        MagRow *r = &out[n];
        char *p = line;
        char *comma = strchr(p, ',');
        if (!comma)
            continue;
        /* 2026-11-14T10:39:59.88Z -> 10:39:59 */
        snprintf(r->t, sizeof(r->t), "%.8s", p + 11);
        p = comma + 1;
        float v[11];
        for (int k = 0; k < 11; k++)
        {
            v[k] = strtof(p, &p);
            if (*p == ',')
                p++;
        }
        r->pitch = v[0];
        r->roll = v[1];
        r->m[0] = v[2];
        r->m[1] = v[3];
        r->m[2] = v[4];
        r->rb01Heading = v[5];
        r->track = v[6];
        r->gsKt = v[7];
        r->turnRate = v[8];
        r->gLoad = v[9];
        r->ref = v[10];
        n++;
    }
    fclose(f);
    return n;
}

/* test aircraft calibration "A" (plan section 5): envelope X [-487, 349], Y [-310, 683],
 * Z [-637, 377] mG, offset -4 deg, chip -> body FRD = diag(1, -1, -1) R */
static const float envMin[3] = {-487, -310, -637};
static const float envMax[3] = {349, 683, 377};
static const float rvdxR[3][3] = {
    {0.048448f, -0.955330f, 0.291543f},
    {0.997775f, 0.032908f, -0.057976f},
    {0.045792f, 0.293704f, 0.954799f},
};
#define REF_OFFSET (-4.0f)
/* Local variation at LIRZ, east */
#define LIRZ_VARIATION 3.8f

static RB02_CompassCal rvdx_cal(float unit)
{
    RB02_CompassCal c = {.valid = true};
    for (int k = 0; k < 3; k++)
    {
        c.offset[k] = (envMin[k] + envMax[k]) * 0.5f * unit;
        c.scale[k] = (envMax[k] - envMin[k]) * 0.5f * unit;
    }
    return c;
}

static void rvdx_mount(float m[3][3])
{
    static const float d[3] = {1, -1, -1};
    for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++)
            m[r][c] = d[r] * rvdxR[r][c];
}

/* ---- Synthetic field ------------------------------------------------------ */

#define DEG2RAD 0.017453292519943295
#define FIELD_UT 46.0f
#define DIP_DEG 59.0f

/* The earth field (NED, unit) seen in the body frame FRD at heading, pitch, roll */
static void body_field(double h, double p, double r, float out[3])
{
    double dip = DIP_DEG * DEG2RAD;
    double n[3] = {cos(dip), 0, sin(dip)};
    h *= DEG2RAD;
    p *= DEG2RAD;
    r *= DEG2RAD;
    /* body = Rx(r)^T Ry(p)^T Rz(h)^T n */
    double a[3] = {cos(h) * n[0] + sin(h) * n[1], -sin(h) * n[0] + cos(h) * n[1], n[2]};
    double b[3] = {cos(p) * a[0] - sin(p) * a[2], a[1], sin(p) * a[0] + cos(p) * a[2]};
    double c[3] = {b[0], cos(r) * b[1] + sin(r) * b[2], -sin(r) * b[1] + cos(r) * b[2]};
    for (int k = 0; k < 3; k++)
        out[k] = (float)c[k];
}

/* chip = M^-1 body. M is a rotation, so M^T. */
static void chip_from_body(const float m[3][3], const float body[3], float chip[3])
{
    for (int c = 0; c < 3; c++)
        chip[c] = m[0][c] * body[0] + m[1][c] * body[1] + m[2][c] * body[2];
}

/* What the chip reads: the calibration's inverse */
static void raw_from_chip(const RB02_CompassCal *cal, const float chip[3], float raw[3])
{
    for (int k = 0; k < 3; k++)
        raw[k] = chip[k] * cal->scale[k] + cal->offset[k];
}

static uint32_t rngState = 1;
static double gauss(void)
{
    /* LCG + Box-Muller: the same numbers on every host */
    rngState = rngState * 1664525u + 1013904223u;
    double u1 = ((rngState >> 8) + 1.0) / 16777217.0;
    rngState = rngState * 1664525u + 1013904223u;
    double u2 = ((rngState >> 8) + 1.0) / 16777217.0;
    return sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
}

/* The calibration procedure: a 360 turn left and one right at bankDeg, with
 * pitchAmp of gentle pitch changes, 20 Hz, 3 deg/s. Feeds a collector. */
static void fly_calibration(RB02_CompassCollector *col, const RB02_CompassCal *truth, const float m[3][3],
                            float bankDeg, float pitchAmp, float noiseUt)
{
    const int perTurn = 20 * 120; /* 360 at 3 deg/s */
    for (int side = 0; side < 2; side++)
    {
        for (int i = 0; i < perTurn; i++)
        {
            double t = (double)i / perTurn;
            double h = side == 0 ? -360.0 * t + 10.0 : 360.0 * t + 10.0;
            double r = side == 0 ? -bankDeg : bankDeg;
            double p = pitchAmp * sin(2 * M_PI * 3 * t);
            float body[3], chip[3], raw[3];
            body_field(h, p, r, body);
            chip_from_body(m, body, chip);
            raw_from_chip(truth, chip, raw);
            for (int k = 0; k < 3; k++)
                raw[k] += (float)(noiseUt * gauss());
            RB02_CompassCollector_Add(col, raw, (float)h, (float)r, true);
        }
    }
}

/* Worst heading error of cal against truth, over every heading, pitch +-5, at bank */
static float worst_heading_error(const RB02_CompassCal *cal, const RB02_CompassCal *truth, const float m[3][3],
                                 float bankDeg)
{
    float worst = 0;
    for (int h = 0; h < 360; h += 5)
        for (int p = -5; p <= 5; p += 5)
        {
            float body[3], chip[3], raw[3];
            body_field(h, p, bankDeg, body);
            chip_from_body(m, body, chip);
            raw_from_chip(truth, chip, raw);
            float got = RB02_Compass_HeadingFromRaw(cal, m, 0, (float)p, bankDeg, raw);
            float e = fabsf(RB02_Compass_DiffDeg(got, (float)h));
            if (e > worst)
                worst = e;
        }
    return worst;
}

/* The test aircraft field in uT, for synthetic flights */
static RB02_CompassCal truth_cal(void)
{
    RB02_CompassCal c = rvdx_cal(0.1f);
    return c;
}

void setUp(void)
{
    host_stub_nvs_reset(0);
    fake_mag_bus_reset();
    rngState = 1;
}

void tearDown(void)
{
}

/* ======================================================================== */
/* Algorithm                                                                  */
/* ======================================================================== */

static void golden_file(const char *name, int expectedRows)
{
    int n = load_fixture(name, rows, MAX_ROWS);
    TEST_ASSERT_EQUAL_INT_MESSAGE(expectedRows, n, name);
    RB02_CompassCal cal = rvdx_cal(1.0f);
    float m[3][3];
    rvdx_mount(m);
    float worst = 0;
    int worstRow = 0;
    for (int i = 0; i < n; i++)
    {
        float h = RB02_Compass_HeadingFromRaw(&cal, m, REF_OFFSET, rows[i].pitch, rows[i].roll, rows[i].m);
        float e = fabsf(RB02_Compass_DiffDeg(h, rows[i].ref));
        if (e > worst)
        {
            worst = e;
            worstRow = i;
        }
    }
    if (verbose())
        printf("%s: %d rows, worst |core - golden| %.4f deg at %s\n", name, n, worst, rows[worstRow].t);
    char msg[128];
    snprintf(msg, sizeof(msg), "%s row %d (%s): %.3f deg from roastbeef", name, worstRow + 2, rows[worstRow].t, worst);
    TEST_ASSERT_TRUE_MESSAGE(worst < 0.1f, msg);
}

static void test_golden_leg1(void)
{
    golden_file("mag_20261114_leg1.csv", 980);
}
static void test_golden_leg2(void)
{
    golden_file("mag_20261114_leg2.csv", 663);
}
static void test_golden_flight_20261128(void)
{
    golden_file("mag_20261128_flight.csv", 1806);
}

static void test_cardinal_headings_east_is_90(void)
{
    /* Level, chip mounted X fwd Z down, ideal calibration. Without the minus in
     * atan2(-right, fwd) east and west swap: RB-01 had that bug. */
    RB02_CompassCal cal = {.offset = {0, 0, 0}, .scale = {1, 1, 1}, .valid = true};
    float m[3][3];
    RB02_Compass_MountMatrix(RB02_COMPASS_MOUNTING_DEFAULT, m);
    const float expect[] = {0, 90, 180, 270};
    for (int i = 0; i < 4; i++)
    {
        float body[3];
        body_field(expect[i], 0, 0, body);
        float h = RB02_Compass_HeadingFromRaw(&cal, m, 0, 0, 0, body);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 0, RB02_Compass_DiffDeg(h, expect[i]));
    }
}

static void test_tilt_compensation_holds_heading_in_bank_and_pitch(void)
{
    RB02_CompassCal cal = {.offset = {0, 0, 0}, .scale = {1, 1, 1}, .valid = true};
    float m[3][3];
    RB02_Compass_MountMatrix(RB02_COMPASS_MOUNTING_DEFAULT, m);
    for (int h = 0; h < 360; h += 15)
        for (int p = -20; p <= 20; p += 10)
            for (int r = -60; r <= 60; r += 15)
            {
                float body[3];
                body_field(h, p, r, body);
                float got = RB02_Compass_HeadingFromRaw(&cal, m, 0, (float)p, (float)r, body);
                TEST_ASSERT_FLOAT_WITHIN(0.01f, 0, RB02_Compass_DiffDeg(got, (float)h));
            }
}

static void test_mountings_are_24_rotations_and_their_24_mirrors(void)
{
    float m0[3][3];
    RB02_Compass_MountMatrix(0, m0);
    for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++)
            TEST_ASSERT_EQUAL_FLOAT(r == c ? 1.0f : 0.0f, m0[r][c]);
    TEST_ASSERT_EQUAL_STRING("X FWD Z DOWN", RB02_Compass_MountName(0));
    TEST_ASSERT_EQUAL_INT(48, RB02_COMPASS_MOUNTINGS);
    /* The default mirrored: chip Y to the left wing */
    TEST_ASSERT_EQUAL_STRING("X FWD Y LEFT Z DOWN", RB02_Compass_MountName(RB02_COMPASS_ROTATIONS));
    float mm[3][3];
    RB02_Compass_MountMatrix(RB02_COMPASS_ROTATIONS, mm);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, mm[0][0]);
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, mm[1][1]);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, mm[2][2]);
    /* Out of range: the default, as before */
    TEST_ASSERT_EQUAL_STRING("X FWD Z DOWN", RB02_Compass_MountName(RB02_COMPASS_MOUNTINGS));

    float all[RB02_COMPASS_MOUNTINGS][3][3];
    for (int i = 0; i < RB02_COMPASS_MOUNTINGS; i++)
    {
        float (*m)[3] = all[i];
        RB02_Compass_MountMatrix((uint8_t)i, m);
        /* orthonormal; determinant +1 (a rotation) for the first 24, -1 (a mirror) after */
        for (int a = 0; a < 3; a++)
            for (int b = 0; b < 3; b++)
            {
                float dot = m[0][a] * m[0][b] + m[1][a] * m[1][b] + m[2][a] * m[2][b];
                TEST_ASSERT_EQUAL_FLOAT(a == b ? 1.0f : 0.0f, dot);
            }
        float det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
                    m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
        TEST_ASSERT_EQUAL_FLOAT(i < RB02_COMPASS_ROTATIONS ? 1.0f : -1.0f, det);
        TEST_ASSERT_TRUE(strlen(RB02_Compass_MountName((uint8_t)i)) < 24);
        for (int j = 0; j < i; j++)
            TEST_ASSERT_FALSE_MESSAGE(memcmp(all[i], all[j], sizeof(all[i])) == 0, "two mountings are the same");

        /* A chip in this orientation, told its orientation, reads the right heading */
        RB02_CompassCal cal = {.offset = {0, 0, 0}, .scale = {1, 1, 1}, .valid = true};
        for (int h = 0; h < 360; h += 45)
        {
            float body[3], chip[3];
            body_field(h, 5, -20, body);
            chip_from_body(m, body, chip);
            float got = RB02_Compass_HeadingFromRaw(&cal, m, 0, 5, -20, chip);
            TEST_ASSERT_FLOAT_WITHIN(0.01f, 0, RB02_Compass_DiffDeg(got, (float)h));
        }
    }
}

static void test_angles_and_smoothing_wrap_the_short_way(void)
{
    TEST_ASSERT_EQUAL_FLOAT(350.0f, RB02_Compass_NormalizeDeg(-10.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, RB02_Compass_NormalizeDeg(720.0f));
    TEST_ASSERT_TRUE(RB02_Compass_NormalizeDeg(-1e-7f) < 360.0f);
    TEST_ASSERT_EQUAL_FLOAT(20.0f, RB02_Compass_DiffDeg(10.0f, 350.0f));
    TEST_ASSERT_EQUAL_FLOAT(-20.0f, RB02_Compass_DiffDeg(350.0f, 10.0f));
    TEST_ASSERT_EQUAL_FLOAT(180.0f, RB02_Compass_DiffDeg(180.0f, 0.0f));
    /* From 350 toward 10 goes through 0, not back through 180 */
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 355.0f, RB02_Compass_Smooth(350.0f, 10.0f, 0.25f));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 10.0f, RB02_Compass_Smooth(350.0f, 10.0f, 1.0f));
}

static void test_align_to_gps_sets_the_offset(void)
{
    /* MAG reads 100, GPS track true 105, variation 3.8 E: magnetic 101.2 */
    float off = RB02_Compass_AlignOffset(-4.0f, 100.0f, 105.0f, LIRZ_VARIATION);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, -2.8f, off);
    /* Across north */
    off = RB02_Compass_AlignOffset(0.0f, 358.0f, 2.0f, 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 4.0f, off);
}

/* ======================================================================== */
/* In-flight calibration                                                      */
/* ======================================================================== */

static float collectorBuf[RB02_COMPASS_CAL_MAX_SAMPLES][3];
static float fitBuf[MAX_ROWS][3];

static void test_fit_recovers_the_calibration_from_two_turns(void)
{
    /* The procedure in the manual: 360 left and right at 30 of bank, +-10 of
     * pitch, on the test aircraft field with QMC5883P-like noise */
    RB02_CompassCal truth = truth_cal();
    float m[3][3];
    rvdx_mount(m);
    RB02_CompassCollector col;
    RB02_CompassCollector_Start(&col, collectorBuf, RB02_COMPASS_CAL_MAX_SAMPLES);
    fly_calibration(&col, &truth, m, 30, 10, 0.25f);
    TEST_ASSERT_TRUE(RB02_CompassCollector_Ready(&col));
    TEST_ASSERT_EQUAL_UINT8(100, RB02_CompassCollector_CoveragePct(&col));

    RB02_CompassCal fit;
    float residual;
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_FIT_OK, RB02_CompassCollector_Fit(&col, &fit, &residual));
    float levelErr = worst_heading_error(&fit, &truth, m, 0);
    float bankErr = worst_heading_error(&fit, &truth, m, 30);
    if (verbose())
        printf("two turns: n %u residual %.2f%% offset err %.2f %.2f %.2f uT, heading err level %.2f bank30 %.2f\n",
               col.count, residual, fit.offset[0] - truth.offset[0], fit.offset[1] - truth.offset[1],
               fit.offset[2] - truth.offset[2], levelErr, bankErr);
    TEST_ASSERT_TRUE(residual < 2.0f);
    /* X and Y within a few counts (1 uT = 10 counts of the fixture); Z, which
     * 30 degrees of bank barely moves, within 3 uT */
    TEST_ASSERT_FLOAT_WITHIN(1.0f, truth.offset[0], fit.offset[0]);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, truth.offset[1], fit.offset[1]);
    TEST_ASSERT_FLOAT_WITHIN(3.0f, truth.offset[2], fit.offset[2]);
    TEST_ASSERT_TRUE(levelErr < 1.5f);
    TEST_ASSERT_TRUE(bankErr < 2.5f);
}

static void test_fit_without_pitch_changes_still_within_a_few_degrees(void)
{
    RB02_CompassCal truth = truth_cal();
    float m[3][3];
    rvdx_mount(m);
    RB02_CompassCollector col;
    RB02_CompassCollector_Start(&col, collectorBuf, RB02_COMPASS_CAL_MAX_SAMPLES);
    fly_calibration(&col, &truth, m, 30, 0, 0.25f);
    RB02_CompassCal fit;
    float residual;
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_FIT_OK, RB02_CompassCollector_Fit(&col, &fit, &residual));
    TEST_ASSERT_TRUE(worst_heading_error(&fit, &truth, m, 0) < 3.0f);
}

static void test_fit_shifts_with_a_hard_iron_offset(void)
{
    /* Leg 1 with 80 mG (8 uT) more on X: the fit moves by exactly that. The fit
     * is centred, so it does not depend on where the data sit. */
    int n = load_fixture("mag_20261114_leg1.csv", rows, MAX_ROWS);
    int k = 0;
    for (int i = 0; i < n; i++)
        if (rows[i].gsKt > 50)
        {
            for (int a = 0; a < 3; a++)
                fitBuf[k][a] = rows[i].m[a] * 0.1f;
            k++;
        }
    RB02_CompassCal a, b;
    float ra, rb;
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_FIT_OK, RB02_Compass_FitEllipsoid((const float(*)[3])fitBuf, k, &a, &ra));
    for (int i = 0; i < k; i++)
        fitBuf[i][0] += 8.0f;
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_FIT_OK, RB02_Compass_FitEllipsoid((const float(*)[3])fitBuf, k, &b, &rb));
    TEST_ASSERT_FLOAT_WITHIN(0.05f, a.offset[0] + 8.0f, b.offset[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, a.offset[1], b.offset[1]);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, a.offset[2], b.offset[2]);
    for (int i = 0; i < 3; i++)
        TEST_ASSERT_FLOAT_WITHIN(0.05f, a.scale[i], b.scale[i]);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, ra, rb);
}

/* Level cruise on leg 2: mean and SD of MAG - (track - variation) */
static void cruise_stats(const RB02_CompassCal *cal, float unit, float *mean, float *sd, int *count)
{
    int n = load_fixture("mag_20261114_leg2.csv", rows, MAX_ROWS);
    float m[3][3];
    rvdx_mount(m);
    double s = 0, s2 = 0;
    int c = 0;
    for (int i = 0; i < n; i++)
    {
        if (fabsf(rows[i].roll) >= 3 || fabsf(rows[i].turnRate) >= 0.5f || rows[i].gsKt <= 60)
            continue;
        float raw[3] = {rows[i].m[0] * unit, rows[i].m[1] * unit, rows[i].m[2] * unit};
        float h = RB02_Compass_HeadingFromRaw(cal, m, REF_OFFSET, rows[i].pitch, rows[i].roll, raw);
        double e = RB02_Compass_DiffDeg(h, rows[i].track - LIRZ_VARIATION);
        s += e;
        s2 += e * e;
        c++;
    }
    *mean = (float)(s / c);
    *sd = (float)sqrt(s2 / c - (s / c) * (s / c));
    *count = c;
}

static void test_fit_on_real_flight_keeps_cruise_against_track(void)
{
    /* Fitted on leg 1 (cruise and some turns, not the procedure), checked on
     * leg 2's level cruise against the GPS track: within 2 deg of what the
     * test aircraft calibration gives on the same rows. The track comparison includes
     * the wind crab: plausibility, not truth. */
    int n = load_fixture("mag_20261114_leg1.csv", rows, MAX_ROWS);
    int k = 0;
    for (int i = 0; i < n; i++)
        if (rows[i].gsKt > 50)
        {
            for (int a = 0; a < 3; a++)
                fitBuf[k][a] = rows[i].m[a] * 0.1f;
            k++;
        }
    RB02_CompassCal fit;
    float residual;
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_FIT_OK, RB02_Compass_FitEllipsoid((const float(*)[3])fitBuf, k, &fit, &residual));

    RB02_CompassCal env = rvdx_cal(0.1f);
    float mf, sf, me, se;
    int cf, ce;
    cruise_stats(&fit, 0.1f, &mf, &sf, &cf);
    cruise_stats(&env, 0.1f, &me, &se, &ce);
    if (verbose())
        printf("leg2 cruise (%d rows): fit on leg1 %.1f +- %.1f, the test aircraft cal %.1f +- %.1f (plan: -0.4 +- 5.2); "
               "fit residual %.2f%%\n",
               cf, mf, sf, me, se, residual);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, me, mf);
    TEST_ASSERT_TRUE(sf < 6.0f);
}

static void test_fit_rejects_cruise_only_data(void)
{
    /* Leg 2's straight and level rows: a few headings, no bank. The ellipsoid
     * is not pinned down. (Leg 2 as a whole, with its few turns, does fit:
     * the collector's coverage check is what stops a cruise-only calibration.) */
    int n = load_fixture("mag_20261114_leg2.csv", rows, MAX_ROWS);
    int k = 0;
    for (int i = 0; i < n; i++)
        if (fabsf(rows[i].roll) < 3 && fabsf(rows[i].turnRate) < 0.5f)
        {
            for (int a = 0; a < 3; a++)
                fitBuf[k][a] = rows[i].m[a] * 0.1f;
            k++;
        }
    TEST_ASSERT_TRUE(k > RB02_COMPASS_CAL_MIN_SAMPLES);
    RB02_CompassCal fit;
    float residual;
    RB02_CompassFitResult r = RB02_Compass_FitEllipsoid((const float(*)[3])fitBuf, k, &fit, &residual);
    if (verbose())
        printf("straight and level only (%d rows): %s\n", k, RB02_Compass_FitName(r));
    TEST_ASSERT_NOT_EQUAL(RB02_COMPASS_FIT_OK, r);

    /* The whole leg through the collector never gets as far as a fit */
    RB02_CompassCollector col;
    RB02_CompassCollector_Start(&col, collectorBuf, RB02_COMPASS_CAL_MAX_SAMPLES);
    for (int i = 0; i < n; i++)
    {
        float raw[3] = {rows[i].m[0] * 0.1f, rows[i].m[1] * 0.1f, rows[i].m[2] * 0.1f};
        RB02_CompassCollector_Add(&col, raw, rows[i].track, rows[i].roll, true);
    }
    TEST_ASSERT_TRUE(RB02_CompassCollector_CoveragePct(&col) < RB02_COMPASS_CAL_COVERAGE_PCT);
    TEST_ASSERT_FALSE(RB02_CompassCollector_Ready(&col));
}

static void test_fit_rejects_a_noisy_collection(void)
{
    RB02_CompassCal truth = truth_cal();
    float m[3][3];
    rvdx_mount(m);
    RB02_CompassCollector col;
    RB02_CompassCollector_Start(&col, collectorBuf, RB02_COMPASS_CAL_MAX_SAMPLES);
    fly_calibration(&col, &truth, m, 30, 10, 4.0f); /* about 10% of the field */
    RB02_CompassCal fit;
    float residual;
    RB02_CompassFitResult r = RB02_CompassCollector_Fit(&col, &fit, &residual);
    if (verbose())
        printf("noisy: %s residual %.2f%%\n", RB02_Compass_FitName(r), residual);
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_FIT_RESIDUAL_HIGH, r);
}

/* Spread of the stillest chip axis over that of the widest, as the collector fit measures it */
static float stillest_axis_ratio(const float (*samples)[3], int count)
{
    double mean[3] = {0, 0, 0}, var[3] = {0, 0, 0};
    for (int i = 0; i < count; i++)
        for (int k = 0; k < 3; k++)
            mean[k] += samples[i][k] / count;
    for (int i = 0; i < count; i++)
        for (int k = 0; k < 3; k++)
            var[k] += (samples[i][k] - mean[k]) * (samples[i][k] - mean[k]);
    double lo = var[0], hi = var[0];
    for (int k = 1; k < 3; k++)
    {
        if (var[k] < lo)
            lo = var[k];
        if (var[k] > hi)
            hi = var[k];
    }
    return (float)sqrt(lo / hi);
}

/* The bench HMC5883L of 2026-12-16 (RB-02 2.8, ground calibration by hand):
 * Z stuck at 5.7 uT with one count of noise while X and Y swung 80 uT. The
 * fit called it IMPLAUSIBLE at 19.9 %, which sent the search the wrong way;
 * it is a dead axis, and says so. The samples are the firmware's MAGCAL dump. */
static void test_collector_names_a_dead_axis_bench_hmc5883l(void)
{
    char path[512];
    snprintf(path, sizeof(path), "%s/fixtures/mag_20261216_hmc5883l_dead_z.csv", RB_TEST_DIR);
    FILE *f = fopen(path, "r");
    TEST_ASSERT_NOT_NULL_MESSAGE(f, path);
    char line[128];
    TEST_ASSERT_NOT_NULL(fgets(line, sizeof(line), f));
    TEST_ASSERT_EQUAL_STRING_LEN("i,mx,my,mz", line, 10);
    RB02_CompassCollector col;
    RB02_CompassCollector_Start(&col, collectorBuf, RB02_COMPASS_CAL_MAX_SAMPLES);
    while (fgets(line, sizeof(line), f) && col.count < col.capacity)
    {
        char *p = strchr(line, ',');
        TEST_ASSERT_NOT_NULL(p);
        for (int k = 0; k < 3; k++)
        {
            collectorBuf[col.count][k] = strtof(p + 1, &p);
        }
        col.count++;
    }
    fclose(f);
    TEST_ASSERT_EQUAL_UINT16(352, col.count);
    col.bins = (1u << (2 * RB02_COMPASS_CAL_SECTORS)) - 1; /* the dump came at 80 % coverage or more */

    RB02_CompassCal fit;
    float residual;
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_FIT_STILL_Z, RB02_CompassCollector_Fit(&col, &fit, &residual));
    TEST_ASSERT_EQUAL_STRING("Z AXIS NOT MOVING", RB02_Compass_FitName(RB02_COMPASS_FIT_STILL_Z));
    /* Without the check: what the bench showed */
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_FIT_IMPLAUSIBLE,
                          RB02_Compass_FitEllipsoid((const float(*)[3])collectorBuf, col.count, &fit, &residual));
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 19.9f, residual);
}

/* A good chip in the calibration turns moves every axis well above the still
 * limit, in every mounting, at 30 degrees of bank and at the 15 degree coverage
 * minimum; the same turns with chip Z
 * dead are refused by name. */
static void test_collector_still_axis_limit_against_simulated_turns(void)
{
    RB02_CompassCal truth = truth_cal();
    float worstRatio = 1.0f;
    for (uint8_t run = 0; run < 2 * RB02_COMPASS_MOUNTINGS; run++)
    {
        uint8_t mount = run % RB02_COMPASS_MOUNTINGS;
        float bank = run < RB02_COMPASS_MOUNTINGS ? 30.0f : 16.0f; /* the turns, and the coverage minimum */
        float m[3][3];
        RB02_Compass_MountMatrix(mount, m);
        RB02_CompassCollector col;
        RB02_CompassCollector_Start(&col, collectorBuf, RB02_COMPASS_CAL_MAX_SAMPLES);
        fly_calibration(&col, &truth, m, bank, 0.0f, 0.3f);
        float ratio = stillest_axis_ratio((const float(*)[3])collectorBuf, col.count);
        if (ratio < worstRatio)
            worstRatio = ratio;
        RB02_CompassCal fit;
        float residual;
        RB02_CompassFitResult r = RB02_CompassCollector_Fit(&col, &fit, &residual);
        TEST_ASSERT_TRUE_MESSAGE(r < RB02_COMPASS_FIT_STILL_X || r > RB02_COMPASS_FIT_STILL_Z,
                                 RB02_Compass_MountName(mount));
    }
    if (verbose())
        printf("stillest axis / widest, 16 and 30 deg turns, worst mounting: %.2f\n", worstRatio);
    TEST_ASSERT_TRUE(worstRatio > 2.0f * RB02_COMPASS_CAL_AXIS_STILL_RATIO);

    /* Chip Z dead: a constant and one HMC5883L count of noise */
    float m[3][3];
    rvdx_mount(m);
    RB02_CompassCollector col;
    RB02_CompassCollector_Start(&col, collectorBuf, RB02_COMPASS_CAL_MAX_SAMPLES);
    fly_calibration(&col, &truth, m, 30.0f, 10.0f, 0.3f);
    for (uint16_t i = 0; i < col.count; i++)
        collectorBuf[i][2] = 5.7f + 0.092f * (float)((i * 7) % 3 - 1);
    RB02_CompassCal fit;
    float residual;
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_FIT_STILL_Z, RB02_CompassCollector_Fit(&col, &fit, &residual));
}

/* One level turn on a table, as the level calibration asks: heading 0..360 at
 * a tilt of a degree or two, the gyro's heading with its own origin. The
 * vertical chip axis is dead (5.7 uT, the bench HMC5883L) when deadVertical. */
static float levelHeadings[RB02_COMPASS_CAL_MAX_SAMPLES];
static void level_turn(RB02_CompassCollector *col, const RB02_CompassCal *truth, const float m[3][3],
                       bool deadVertical, double gyroOrigin, bool turnRight)
{
    RB02_CompassCollector_StartLevel(col, collectorBuf, RB02_COMPASS_CAL_MAX_SAMPLES);
    for (int i = 0; i <= 720; i++)
    {
        double h = turnRight ? i * 0.5 : -i * 0.5;
        double p = 1.5 * sin(i * 0.05), r = 1.5 * cos(i * 0.03);
        float body[3], chip[3], raw[3];
        body_field(h, p, r, body);
        chip_from_body(m, body, chip);
        raw_from_chip(truth, chip, raw);
        for (int k = 0; k < 3; k++)
        {
            raw[k] += (float)(0.1 * gauss());
            if (deadVertical && fabsf(m[2][k]) > 0.5f)
                raw[k] = 5.7f + (float)(0.09 * gauss());
        }
        float gyro = RB02_Compass_NormalizeDeg((float)(h + gyroOrigin));
        if (RB02_CompassCollector_Add(col, raw, gyro, (float)r, true))
            levelHeadings[col->count - 1] = gyro;
    }
}

/* The rocking step: nose up and down, wings left and right, at a few headings */
#define ROCK_N 40
static float rockRaw[ROCK_N][3], rockPitch[ROCK_N], rockRoll[ROCK_N], rockGyro[ROCK_N];
static void rock(const RB02_CompassCal *truth, const float m[3][3], bool deadVertical, double gyroOrigin)
{
    for (int i = 0; i < ROCK_N; i++)
    {
        double h = 25.0 + 9.0 * i;
        double p = (i % 4 == 0) ? 20 : (i % 4 == 1) ? -15 : 3;
        double r = (i % 4 == 2) ? 25 : (i % 4 == 3) ? -30 : 2;
        float body[3], chip[3];
        body_field(h, p, r, body);
        chip_from_body(m, body, chip);
        raw_from_chip(truth, chip, rockRaw[i]);
        for (int k = 0; k < 3; k++)
        {
            rockRaw[i][k] += (float)(0.1 * gauss());
            if (deadVertical && fabsf(m[2][k]) > 0.5f)
                rockRaw[i][k] = 5.7f + (float)(0.09 * gauss());
        }
        rockPitch[i] = (float)p + (float)(0.3 * gauss());
        rockRoll[i] = (float)r + (float)(0.3 * gauss());
        rockGyro[i] = RB02_Compass_NormalizeDeg((float)(h + gyroOrigin + 0.5 * gauss()));
    }
}

/* The GY-91 bench session of 2026-12-17: an AK8963 reads +-1 uT from one
 * sample to the next. Held still for a minute it must not fill the buffer,
 * and the turn after must still calibrate. */
static void test_collector_is_not_filled_by_chip_noise(void)
{
    RB02_CompassCal truth = truth_cal();
    float m[3][3];
    RB02_Compass_MountMatrix(RB02_COMPASS_MOUNTING_DEFAULT, m);
    RB02_CompassCollector col;
    RB02_CompassCollector_StartLevel(&col, collectorBuf, RB02_COMPASS_CAL_MAX_SAMPLES);
    float body[3], chip[3], still[3];
    body_field(155.0, 0, 0, body);
    chip_from_body(m, body, chip);
    raw_from_chip(&truth, chip, still);
    for (int i = 0; i < 20 * 60; i++)
    {
        float raw[3];
        for (int k = 0; k < 3; k++)
            raw[k] = still[k] + (float)(1.0 * gauss());
        RB02_CompassCollector_Add(&col, raw, 155.0f, 0, true);
    }
    if (verbose())
        printf("a minute held still, 1 uT noise: %u samples stored\n", col.count);
    TEST_ASSERT_TRUE(col.count < 20);
    /* Then one slow level turn, 12 s, with the same noise */
    uint16_t before = col.count;
    for (int i = 0; i <= 240; i++)
    {
        double h = 155.0 + i * 1.5;
        float raw[3];
        body_field(h, 0, 0, body);
        chip_from_body(m, body, chip);
        raw_from_chip(&truth, chip, raw);
        for (int k = 0; k < 3; k++)
            raw[k] += (float)(1.0 * gauss());
        float g = RB02_Compass_NormalizeDeg((float)h);
        if (RB02_CompassCollector_Add(&col, raw, g, 0, true))
            levelHeadings[col.count - 1] = g;
    }
    for (uint16_t i = 0; i < before; i++)
        levelHeadings[i] = 155.0f;
    TEST_ASSERT_TRUE(RB02_CompassCollector_Ready(&col));
    RB02_CompassCal fit;
    uint8_t found;
    float residual;
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_FIT_OK, RB02_CompassCollector_FitLevel(&col, levelHeadings, &fit, &found, &residual));
    TEST_ASSERT_EQUAL_STRING("X FWD Z DOWN", RB02_Compass_MountName(found));
}

/* Heading error of a level calibration against the truth, after taking out the
 * constant the forward guess leaves (returned in *offset), worst over every
 * heading at the given attitude */
static float level_heading_error(const RB02_CompassCal *fit, uint8_t mounting, const RB02_CompassCal *truth,
                                 const float m[3][3], bool deadVertical, float pitch, float roll, float *offset)
{
    float mf[3][3];
    RB02_Compass_MountMatrix(mounting, mf);
    float tanDip = tanf(DIP_DEG * (float)DEG2RAD);
    float worst = 0, off = NAN;
    for (int h = 0; h < 360; h += 10)
    {
        float body[3], chip[3], raw[3];
        body_field(h, pitch, roll, body);
        chip_from_body(m, body, chip);
        raw_from_chip(truth, chip, raw);
        if (deadVertical)
            for (int k = 0; k < 3; k++)
                if (fabsf(m[2][k]) > 0.5f)
                    raw[k] = 5.7f;
        float got = RB02_Compass_HeadingFromRawLevel(fit, mf, 0, pitch, roll, raw, tanDip);
        if (isnan(off))
            off = RB02_Compass_DiffDeg((float)h, got);
        float e = fabsf(RB02_Compass_DiffDeg(got + off, (float)h));
        if (e > worst)
            worst = e;
    }
    if (offset)
        *offset = off;
    return worst;
}

/* Every mounting, mirrored or not, vertical axis alive or dead: the level fit
 * finds which chip axis is vertical and whether the chip is mirrored; the
 * heading is right up to a multiple of 90 degrees (the forward guess), level
 * and banked, with the vertical field from the dip. */
static void test_level_calibration_finds_the_mounting_without_a_vertical_axis(void)
{
    RB02_CompassCal truth = truth_cal();
    float worstLevel = 0, worstBank = 0;
    for (uint8_t idx = 0; idx < RB02_COMPASS_MOUNTINGS; idx++)
    {
        float m[3][3];
        RB02_Compass_MountMatrix(idx, m);
        bool dead = (idx % 2) == 1;
        RB02_CompassCollector col;
        level_turn(&col, &truth, m, dead, 37.0 + idx, (idx % 3) != 0);
        TEST_ASSERT_TRUE_MESSAGE(RB02_CompassCollector_Ready(&col), RB02_Compass_MountName(idx));
        RB02_CompassCal fit;
        uint8_t found = 255;
        float residual;
        RB02_CompassFitResult r = RB02_CompassCollector_FitLevel(&col, levelHeadings, &fit, &found, &residual);
        TEST_ASSERT_EQUAL_INT_MESSAGE(RB02_COMPASS_FIT_OK, r, RB02_Compass_MountName(idx));
        /* The +-1.5 degree wobble leaks the vertical field (1.66 x the horizontal at
         * 59 degrees of dip) into the horizontal axes: about 2.4 % */
        TEST_ASSERT_TRUE(residual < RB02_COMPASS_CAL_RESIDUAL_MAX_PCT);
        /* The rocking step picks forward: then nothing is left to the offset */
        rock(&truth, m, dead, 37.0 + idx);
        uint8_t forward = 255;
        float spread;
        TEST_ASSERT_EQUAL_INT_MESSAGE(RB02_COMPASS_FIT_OK,
                                      RB02_Compass_LevelForward(&fit, found, (const float(*)[3])rockRaw, rockPitch,
                                                                rockRoll, rockGyro, ROCK_N, tanf(DIP_DEG * (float)DEG2RAD),
                                                                &forward, &spread),
                                      RB02_Compass_MountName(idx));
        float off;
        float eLevel = level_heading_error(&fit, forward, &truth, m, dead, 0, 0, &off);
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(1.5f, 0.0f, off, RB02_Compass_MountName(idx));
        float eBank = level_heading_error(&fit, forward, &truth, m, dead, 5, 30, NULL);
        float eBank2 = level_heading_error(&fit, forward, &truth, m, dead, -5, -30, NULL);
        /* Forward and right as the truth; only the unused vertical's sign may differ */
        float mf[3][3];
        RB02_Compass_MountMatrix(forward, mf);
        for (int k = 0; k < 3; k++)
        {
            TEST_ASSERT_EQUAL_FLOAT(m[0][k], mf[0][k]);
            TEST_ASSERT_EQUAL_FLOAT(m[1][k], mf[1][k]);
        }
        if (eLevel > worstLevel)
            worstLevel = eLevel;
        if (eBank > worstBank)
            worstBank = eBank;
        if (eBank2 > worstBank)
            worstBank = eBank2;
    }
    if (verbose())
        printf("level calibration + rocking, 48 mountings: worst %.2f deg level, %.2f deg at 30 bank\n", worstLevel,
               worstBank);
    TEST_ASSERT_TRUE(worstLevel < 1.5f);
    TEST_ASSERT_TRUE(worstBank < 3.0f);
}

/* A wrong dip costs accuracy in a bank, not when level */
static void test_level_calibration_dip_error_matters_only_banked(void)
{
    RB02_CompassCal truth = truth_cal();
    float m[3][3];
    RB02_Compass_MountMatrix(RB02_COMPASS_MOUNTING_DEFAULT, m);
    RB02_CompassCollector col;
    level_turn(&col, &truth, m, true, 0.0, true);
    RB02_CompassCal fit;
    uint8_t found = 255;
    float residual;
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_FIT_OK, RB02_CompassCollector_FitLevel(&col, levelHeadings, &fit, &found, &residual));
    /* chip X was forward, Z down, not mirrored: found as is */
    TEST_ASSERT_EQUAL_STRING("X FWD Z DOWN", RB02_Compass_MountName(found));
    float mf[3][3];
    RB02_Compass_MountMatrix(found, mf);
    float worst = 0;
    for (int h = 0; h < 360; h += 10)
    {
        float body[3], chip[3], raw[3];
        body_field(h, 0, 30, body);
        chip_from_body(m, body, chip);
        raw_from_chip(&truth, chip, raw);
        raw[2] = 5.7f;
        float got = RB02_Compass_HeadingFromRawLevel(&fit, mf, 0, 0, 30, raw, tanf(64.0f * (float)DEG2RAD));
        float e = fabsf(RB02_Compass_DiffDeg(got, (float)h));
        if (e > worst)
            worst = e;
        float level[3];
        body_field(h, 0, 0, body);
        chip_from_body(m, body, chip);
        raw_from_chip(&truth, chip, level);
        float gotLevel = RB02_Compass_HeadingFromRawLevel(&fit, mf, 0, 0, 0, level, tanf(64.0f * (float)DEG2RAD));
        TEST_ASSERT_FLOAT_WITHIN(1.5f, 0.0f, RB02_Compass_DiffDeg(gotLevel, (float)h));
    }
    if (verbose())
        printf("level calibration, dip 5 deg wrong: worst %.1f deg at 30 bank\n", worst);
    TEST_ASSERT_TRUE(worst < 15.0f);
    /* Inverted or beyond 75 degrees: no heading */
    TEST_ASSERT_TRUE(isnan(RB02_Compass_HeadingFromRawLevel(&fit, mf, 0, 0, 80, collectorBuf[0], 1.66f)));
}

static void test_level_calibration_refuses_what_it_cannot_use(void)
{
    RB02_CompassCal truth = truth_cal();
    float m[3][3];
    RB02_Compass_MountMatrix(RB02_COMPASS_MOUNTING_DEFAULT, m);
    RB02_CompassCollector col;
    RB02_CompassCal fit;
    uint8_t found;
    float residual;

    /* The gyro did not see the turn (frozen heading): the hand cannot be told */
    level_turn(&col, &truth, m, false, 0.0, true);
    for (uint16_t i = 0; i < col.count; i++)
        levelHeadings[i] = 10.0f;
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_FIT_NO_TURN,
                          RB02_Compass_FitLevel((const float(*)[3])collectorBuf, levelHeadings, col.count, &fit, &found,
                                                &residual));

    /* Tumbled rather than turned level: no axis stays still */
    RB02_CompassCollector_StartLevel(&col, collectorBuf, RB02_COMPASS_CAL_MAX_SAMPLES);
    for (int i = 0; i < 720; i++)
    {
        float body[3], chip[3], raw[3];
        body_field(i * 0.5, 40 * sin(i * 0.07), 40 * cos(i * 0.05), body);
        chip_from_body(m, body, chip);
        raw_from_chip(&truth, chip, raw);
        if (RB02_CompassCollector_Add(&col, raw, (float)(i * 0.5), 0, true))
            levelHeadings[col.count - 1] = (float)(i * 0.5);
    }
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_FIT_NOT_FLAT,
                          RB02_Compass_FitLevel((const float(*)[3])collectorBuf, levelHeadings, col.count, &fit, &found,
                                                &residual));

    /* Half a turn: not ready, and the fit says so */
    RB02_CompassCollector_StartLevel(&col, collectorBuf, RB02_COMPASS_CAL_MAX_SAMPLES);
    for (int i = 0; i < 360; i++)
    {
        float body[3], chip[3], raw[3];
        body_field(i * 0.5, 0, 0, body);
        chip_from_body(m, body, chip);
        raw_from_chip(&truth, chip, raw);
        RB02_CompassCollector_Add(&col, raw, (float)(i * 0.5), 0, true);
    }
    TEST_ASSERT_FALSE(RB02_CompassCollector_Ready(&col));
    TEST_ASSERT_EQUAL_UINT8(50, RB02_CompassCollector_CoveragePct(&col));
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_FIT_LOW_COVERAGE,
                          RB02_CompassCollector_FitLevel(&col, levelHeadings, &fit, &found, &residual));
    /* Rocked too little to tell forward: refused, not guessed */
    level_turn(&col, &truth, m, true, 0.0, true);
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_FIT_OK, RB02_CompassCollector_FitLevel(&col, levelHeadings, &fit, &found, &residual));
    rock(&truth, m, true, 0.0);
    for (int i = 0; i < ROCK_N; i++)
    {
        float body[3], chip[3];
        double h = 25.0 + 9.0 * i;
        body_field(h, 0.5, -0.5, body);
        chip_from_body(m, body, chip);
        raw_from_chip(&truth, chip, rockRaw[i]);
        rockRaw[i][2] = 5.7f;
        rockPitch[i] = 0.5f;
        rockRoll[i] = -0.5f;
    }
    uint8_t forward;
    float spread;
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_FIT_NO_TILT,
                          RB02_Compass_LevelForward(&fit, found, (const float(*)[3])rockRaw, rockPitch, rockRoll,
                                                    rockGyro, ROCK_N, tanf(DIP_DEG * (float)DEG2RAD), &forward, &spread));
    TEST_ASSERT_EQUAL_STRING("TILT UNCLEAR", RB02_Compass_FitName(RB02_COMPASS_FIT_NO_TILT));
    TEST_ASSERT_EQUAL_STRING("NOT FLAT", RB02_Compass_FitName(RB02_COMPASS_FIT_NOT_FLAT));
    TEST_ASSERT_EQUAL_STRING("TURN UNCLEAR", RB02_Compass_FitName(RB02_COMPASS_FIT_NO_TURN));
}

/* The compass itself, level calibration set: heading through Update() */
static void test_level_calibration_through_the_compass(void)
{
    RB02_CompassCal truth = truth_cal();
    float m[3][3];
    RB02_Compass_MountMatrix(RB02_COMPASS_MOUNTING_DEFAULT, m);
    RB02_CompassCollector col;
    level_turn(&col, &truth, m, true, 123.0, true);
    RB02_CompassCal fit;
    uint8_t found;
    float residual;
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_FIT_OK, RB02_CompassCollector_FitLevel(&col, levelHeadings, &fit, &found, &residual));
    RB02_Compass c;
    RB02_Compass_Init(&c);
    RB02_Compass_SetCalibration(&c, &fit);
    RB02_Compass_SetMounting(&c, found);
    RB02_Compass_SetLevel(&c, true, DIP_DEG);
    c.smoothAlpha = 1.0f;
    for (int i = 0; i < 200; i++)
    {
        float body[3], chip[3], raw[3];
        double h = 200.0 + i * 0.5;
        body_field(h, 3, 25, body);
        chip_from_body(m, body, chip);
        raw_from_chip(&truth, chip, raw);
        raw[2] = 5.7f + (float)(0.09 * gauss());
        RB02_Compass_Update(&c, raw, 3, 25);
        if (i > 30)
        {
            TEST_ASSERT_TRUE(c.valid);
            TEST_ASSERT_FLOAT_WITHIN(3.0f, 0.0f, RB02_Compass_DiffDeg(c.heading, (float)h));
        }
    }
}

/* The vector $RBATT sends with the heading (RB02_CompassService_Field): the
 * earth's field in the body frame, for a 3D and for a level calibration, whose
 * vertical is computed. The heading offset is not in it, as RB-01's MagBody. */
static void test_body_field_is_published_with_the_heading(void)
{
    const double att[][3] = {{0, 0, 0}, {90, 0, 0}, {200, 8, 25}, {300, -10, -40}};
    for (int level = 0; level < 2; level++)
        for (unsigned i = 0; i < sizeof(att) / sizeof(att[0]); i++)
        {
            RB02_CompassCal cal = truth_cal();
            float want[3], chip[3], raw[3];
            RB02_Compass c;
            RB02_Compass_Init(&c);
            body_field(att[i][0], att[i][1], att[i][2], want);
            const uint8_t mounting = 5;
            RB02_Compass_SetMounting(&c, mounting);
            chip_from_body((const float(*)[3])c.mount, want, chip);
            raw_from_chip(&cal, chip, raw);
            float dip = 0;
            if (level)
            {
                /* A level calibration reads the horizontal field as 1, and its vertical axis is dead */
                float flat[3];
                body_field(0, 0, 0, flat);
                dip = atan2f(flat[2], flat[0]) / (float)DEG2RAD;
                for (int k = 0; k < 3; k++)
                {
                    cal.scale[k] *= flat[0];
                    if (fabsf(c.mount[2][k]) > 0.5f)
                        raw[k] = 5.7f;
                }
            }
            RB02_Compass_SetCalibration(&c, &cal);
            RB02_Compass_SetLevel(&c, level != 0, dip);
            c.headingOffset = 10;
            TEST_ASSERT_TRUE(RB02_Compass_Update(&c, raw, (float)att[i][1], (float)att[i][2]));
            for (int k = 0; k < 3; k++)
                TEST_ASSERT_FLOAT_WITHIN(0.002f, want[k], c.body[k]);
            TEST_ASSERT_FLOAT_WITHIN(0.1f, 0, RB02_Compass_DiffDeg(c.heading, (float)att[i][0] + 10));
            if (i == 0)
                TEST_ASSERT_TRUE_MESSAGE(c.body[0] > 0 && c.body[2] > 0, "nose north, level: forward and down");

            /* A spike holds both; uncalibrated there is neither */
            float held[3];
            for (int k = 0; k < RB02_COMPASS_MEAN_WARMUP; k++)
            {
                raw[0] += (k & 1) ? 0.01f : -0.01f; /* not frozen */
                RB02_Compass_Update(&c, raw, (float)att[i][1], (float)att[i][2]);
            }
            memcpy(held, c.body, sizeof(held));
            float spike[3] = {raw[0] * 9 + 500, raw[1] + 500, raw[2] + 500};
            TEST_ASSERT_TRUE(RB02_Compass_Update(&c, spike, (float)att[i][1], (float)att[i][2]));
            TEST_ASSERT_EQUAL_FLOAT_ARRAY(held, c.body, 3);
            RB02_CompassCal none = {0};
            RB02_Compass_SetCalibration(&c, &none);
            TEST_ASSERT_FALSE(RB02_Compass_Update(&c, raw, (float)att[i][1], (float)att[i][2]));
        }
}


/* A compass swing as the service takes it: the unit held level-ish pointing
 * pointError degrees right of each of N, E, S, W (the ones in `which`), each
 * point the mean of 40 noisy samples, the gyro with its own origin */
static void swing_points(RB02_CompassSwingPoint *pts, const RB02_CompassCal *truth, const float m[3][3],
                         float pointError, unsigned which, double gyroOrigin)
{
    for (int k = 0; k < RB02_COMPASS_SWING_POINTS; k++)
    {
        pts[k] = (RB02_CompassSwingPoint){0};
        if (!(which & (1u << k)))
            continue;
        double h = 90.0 * k + pointError, p = 3.0 - k, r = -2.0 + 1.5 * k;
        double sum[3] = {0, 0, 0};
        for (int i = 0; i < 40; i++)
        {
            float body[3], chip[3], raw[3];
            body_field(h, p, r, body);
            chip_from_body(m, body, chip);
            raw_from_chip(truth, chip, raw);
            for (int c = 0; c < 3; c++)
                sum[c] += raw[c] + 0.6 * gauss();
        }
        for (int c = 0; c < 3; c++)
            pts[k].raw[c] = (float)(sum[c] / 40);
        pts[k].pitch = (float)(p + 0.3 * gauss());
        pts[k].roll = (float)(r + 0.3 * gauss());
        pts[k].gyro = RB02_Compass_NormalizeDeg((float)(h + gyroOrigin + 4.0 * k)); /* drifting */
        pts[k].taken = true;
    }
}

/* Every mounting, from four points or from two, with no gyro but its turn */
static void test_swing_finds_every_mounting_and_the_offset(void)
{
    RB02_CompassCal truth = truth_cal();
    float worstErr = 0.0f, worstOffset = 0.0f;
    for (uint8_t idx = 0; idx < RB02_COMPASS_MOUNTINGS; idx++)
    {
        float m[3][3];
        RB02_Compass_MountMatrix(idx, m);
        static const unsigned sets[3] = {0xF, 0x3, 0x6}; /* NESW, NE, ES */
        for (int set = 0; set < 3; set++)
        {
            RB02_CompassSwingPoint pts[RB02_COMPASS_SWING_POINTS];
            swing_points(pts, &truth, m, 7.0f, sets[set], 100.0 + idx);
            RB02_CompassSwingResult r;
            RB02_CompassFitResult res = RB02_Compass_Swing(&truth, pts, DIP_DEG, &r);
            TEST_ASSERT_EQUAL_INT_MESSAGE(RB02_COMPASS_FIT_OK, res, RB02_Compass_MountName(idx));
            TEST_ASSERT_EQUAL_UINT8_MESSAGE(idx, r.mounting, RB02_Compass_MountName(idx));
            /* Pointed 7 degrees right of North: it reads as the chip turned 7 */
            TEST_ASSERT_FLOAT_WITHIN(2.0f, 7.0f, r.skewDeg);
            TEST_ASSERT_FLOAT_WITHIN(2.0f, DIP_DEG, r.dipDeg);
            if (fabsf(r.skewDeg - 7.0f) > worstOffset)
                worstOffset = fabsf(r.skewDeg - 7.0f);
            if (r.errDeg > worstErr)
                worstErr = r.errDeg;
            for (int k = 0; k < RB02_COMPASS_SWING_POINTS; k++)
                TEST_ASSERT_TRUE(((sets[set] >> k) & 1) ? !isnan(r.deviation[k]) : isnan(r.deviation[k]));
        }
    }
    if (verbose())
        printf("swing, 48 mountings: worst point error %.2f deg, worst skew error %.2f deg\n", worstErr,
               worstOffset);
    /* The 7 degrees off North are taken as the chip turned 7: the slight tilt of
     * each point is then judged on axes 7 degrees off, a degree or two */
    TEST_ASSERT_TRUE(worstErr < 3.0f);
}

/* A breakout fitted turned 30 degrees, with a calibration whose centre is 6 uT
 * off where the swing is done: the swing finds the turn and the centre, and
 * the heading holds at attitudes it never saw */
static void test_swing_finds_a_turned_chip_and_the_centre(void)
{
    RB02_CompassCal truth = truth_cal();
    float worstHeading = 0.0f, worstCentre = 0.0f;
    static const float skews[4] = {30.0f, -30.0f, 44.0f, -12.0f};
    for (uint8_t idx = 0; idx < RB02_COMPASS_MOUNTINGS; idx++)
        for (int q = 0; q < 4; q++)
        {
            float m[3][3];
            RB02_Compass_MountMatrixSkew(idx, skews[q], m);
            RB02_CompassSwingPoint pts[RB02_COMPASS_SWING_POINTS];
            swing_points(pts, &truth, m, 0.0f, 0xF, 50.0 * q);
            /* The centre off on the two horizontal chip axes, as the bench showed: a level
             * swing cannot see the vertical one's */
            RB02_CompassCal off = truth;
            float shift = 2.0f;
            for (int k = 0; k < 3; k++)
                if (fabsf(m[2][k]) < 0.5f)
                {
                    off.offset[k] += shift;
                    shift = -6.0f;
                }
            RB02_CompassSwingResult r;
            RB02_CompassFitResult res = RB02_Compass_Swing(&off, pts, DIP_DEG, &r);
            TEST_ASSERT_EQUAL_INT_MESSAGE(RB02_COMPASS_FIT_OK, res, RB02_Compass_MountName(idx));
            TEST_ASSERT_EQUAL_UINT8_MESSAGE(idx, r.mounting, RB02_Compass_MountName(idx));
            TEST_ASSERT_FLOAT_WITHIN(1.5f, skews[q], r.skewDeg);
            /* The horizontal centre is back; the vertical axis's is not measured level */
            float mr[3][3];
            RB02_Compass_MountMatrixSkew(r.mounting, r.skewDeg, mr);
            for (int k = 0; k < 3; k++)
                if (fabsf(mr[2][k]) < 0.5f)
                {
                    float e = fabsf(r.cal.offset[k] - truth.offset[k]);
                    if (e > worstCentre)
                        worstCentre = e;
                }
            for (double h = 0; h < 360; h += 30)
                for (double bank = -30; bank <= 30; bank += 30)
                {
                    float body[3], chip[3], raw[3];
                    body_field(h, 5.0, bank, body);
                    chip_from_body(m, body, chip);
                    raw_from_chip(&truth, chip, raw);
                    float got = RB02_Compass_HeadingFromRaw(&r.cal, mr, 0.0f, 5.0f, (float)bank, raw);
                    float e = fabsf(RB02_Compass_DiffDeg(got, (float)h));
                    if (e > worstHeading)
                        worstHeading = e;
                }
        }
    if (verbose())
        printf("swing, turned chips: worst heading in bank %.2f deg, centre left %.2f uT\n", worstHeading,
               worstCentre);
    TEST_ASSERT_TRUE(worstHeading < 3.0f);
    TEST_ASSERT_TRUE(worstCentre < 1.0f);
}

static void test_swing_refuses_what_it_cannot_use(void)
{
    RB02_CompassCal truth = truth_cal();
    float m[3][3];
    RB02_Compass_MountMatrix(RB02_COMPASS_MOUNTING_DEFAULT, m);
    RB02_CompassSwingPoint pts[RB02_COMPASS_SWING_POINTS];
    RB02_CompassSwingResult r;

    /* North and South alone: which way the heading turns is unknown */
    swing_points(pts, &truth, m, 0.0f, 0x5, 0.0);
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_FIT_SWING_FEW, RB02_Compass_Swing(&truth, pts, DIP_DEG, &r));
    swing_points(pts, &truth, m, 0.0f, 0x1, 0.0);
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_FIT_SWING_FEW, RB02_Compass_Swing(&truth, pts, DIP_DEG, &r));

    /* A point taken tilted */
    swing_points(pts, &truth, m, 0.0f, 0xF, 0.0);
    pts[2].roll = 14.0f;
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_FIT_NOT_FLAT, RB02_Compass_Swing(&truth, pts, DIP_DEG, &r));

    /* Turned left: West marked as East. The mirror would read it perfectly; the gyro saw the turn */
    swing_points(pts, &truth, m, 0.0f, 0x3, 0.0);
    {
        float body[3], chip[3];
        body_field(270.0, 2.0, -0.5, body);
        chip_from_body(m, body, chip);
        raw_from_chip(&truth, chip, pts[1].raw);
        pts[1].gyro = RB02_Compass_NormalizeDeg(pts[0].gyro - 90.0f);
    }
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_FIT_SWING_ORDER, RB02_Compass_Swing(&truth, pts, DIP_DEG, &r));
    /* Without that check the mirror is what it finds: the reason for it */
    pts[1].gyro = RB02_Compass_NormalizeDeg(pts[0].gyro + 90.0f);
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_FIT_OK, RB02_Compass_Swing(&truth, pts, DIP_DEG, &r));
    TEST_ASSERT_TRUE(r.mounting >= RB02_COMPASS_ROTATIONS);

    /* Pointed 50 degrees off North: the chip looks turned, -40 from the next quarter */
    swing_points(pts, &truth, m, 50.0f, 0xF, 0.0);
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_FIT_OK, RB02_Compass_Swing(&truth, pts, DIP_DEG, &r));
    TEST_ASSERT_FLOAT_WITHIN(2.0f, -40.0f, r.skewDeg);
    TEST_ASSERT_TRUE(r.mounting != RB02_COMPASS_MOUNTING_DEFAULT);

    /* A disturbed point (steel nearby): nothing reads them all */
    swing_points(pts, &truth, m, 0.0f, 0xF, 0.0);
    pts[1].raw[0] += 25.0f;
    pts[1].raw[2] -= 20.0f;
    pts[3].raw[1] += 15.0f;
    RB02_CompassFitResult res = RB02_Compass_Swing(&truth, pts, DIP_DEG, &r);
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_FIT_SWING_MISMATCH, res);
    TEST_ASSERT_FALSE(isnan(r.errDeg)); /* the closest, for the screen */

    /* The southern hemisphere's sign: the chip upside down reads up there */
    swing_points(pts, &truth, m, 0.0f, 0xF, 0.0);
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_FIT_OK, RB02_Compass_Swing(&truth, pts, -DIP_DEG, &r));
    TEST_ASSERT_TRUE(r.mounting != RB02_COMPASS_MOUNTING_DEFAULT);
    TEST_ASSERT_TRUE(r.dipDeg < 0.0f);

    /* No calibration */
    RB02_CompassCal none = {0};
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_FIT_DEGENERATE, RB02_Compass_Swing(&none, pts, DIP_DEG, &r));
}

/* The aircraft turned once on its wheels, pitch nose up, 20 Hz, 4 deg/s, on an
 * apron sloping a degree */
static void aircraft_turn(RB02_CompassCollector *col, const RB02_CompassCal *truth, const float m[3][3], double pitch,
                          double gyroOrigin, bool turnRight)
{
    RB02_CompassCollector_StartLevel(col, collectorBuf, RB02_COMPASS_CAL_MAX_SAMPLES);
    for (int i = 0; i <= 1800; i++)
    {
        double h = (turnRight ? 0.2 : -0.2) * i;
        double p = pitch + cos(h * DEG2RAD), r = sin(h * DEG2RAD);
        float body[3], chip[3], raw[3];
        body_field(h, p, r, body);
        chip_from_body(m, body, chip);
        raw_from_chip(truth, chip, raw);
        for (int k = 0; k < 3; k++)
            raw[k] += (float)(0.5 * gauss());
        float gyro = RB02_Compass_NormalizeDeg((float)(h + gyroOrigin + 0.005 * i)); /* drifting */
        if (RB02_CompassCollector_Add(col, raw, gyro, (float)r, true))
            levelHeadings[col->count - 1] = gyro;
    }
}

/* The by-hand calibration before the installation: no aircraft in it */
static RB02_CompassCal before_installation(const RB02_CompassCal *installed)
{
    RB02_CompassCal c = *installed;
    c.offset[0] -= 14.0f;
    c.offset[1] += 11.0f;
    c.offset[2] -= 16.0f;
    return c;
}

/* Nosewheel and tailwheel, every mounting, left and right turns: calibrated on
 * the ground, checked level and banked in flight */
static void test_aircraft_turn_nosewheel_and_tailwheel(void)
{
    RB02_CompassCal truth = truth_cal();
    RB02_CompassCal bench = before_installation(&truth);
    static const double groundPitch[3] = {0.0, 8.0, 14.0};
    for (int g = 0; g < 3; g++)
    {
        float worstLevel = 0.0f, worstBank = 0.0f, worstBefore = 0.0f;
        for (uint8_t idx = 0; idx < RB02_COMPASS_MOUNTINGS; idx++)
        {
            float m[3][3];
            RB02_Compass_MountMatrixSkew(idx, 12.0f, m);
            RB02_CompassCollector col;
            aircraft_turn(&col, &truth, m, groundPitch[g], 40.0 + idx, idx % 2 == 0);
            TEST_ASSERT_TRUE(RB02_CompassCollector_Ready(&col));
            RB02_CompassCal fit;
            float residual;
            TEST_ASSERT_EQUAL_INT_MESSAGE(RB02_COMPASS_FIT_OK,
                                          RB02_CompassCollector_FitTurn(&col, &bench, levelHeadings, DIP_DEG,
                                                                        idx >= RB02_COMPASS_ROTATIONS, &fit, &residual),
                                          RB02_Compass_MountName(idx));
            worstLevel = fmaxf(worstLevel, worst_heading_error(&fit, &truth, m, 0.0f));
            worstBank = fmaxf(worstBank, worst_heading_error(&fit, &truth, m, 30.0f));
            worstBefore = fmaxf(worstBefore, worst_heading_error(&bench, &truth, m, 0.0f));
        }
        if (verbose())
            printf("aircraft turn, %.0f nose up: worst level %.2f, 30 deg bank %.2f; not calibrated %.0f\n",
                   groundPitch[g], worstLevel, worstBank, worstBefore);
        TEST_ASSERT_TRUE(worstLevel < 3.0f);
        TEST_ASSERT_TRUE(worstBank < 4.0f);
        TEST_ASSERT_TRUE(worstBefore > 20.0f);
    }
}

/* What a wrong Dip costs in level flight: next to nothing on a nosewheel, degrees on a tailwheel */
static void test_aircraft_turn_dip_error(void)
{
    RB02_CompassCal truth = truth_cal();
    RB02_CompassCal bench = before_installation(&truth);
    float m[3][3];
    RB02_Compass_MountMatrix(RB02_COMPASS_MOUNTING_DEFAULT, m);
    float worst[2];
    for (int g = 0; g < 2; g++)
    {
        RB02_CompassCollector col;
        aircraft_turn(&col, &truth, m, g == 0 ? 0.0 : 13.0, 0.0, true);
        RB02_CompassCal fit;
        TEST_ASSERT_EQUAL_INT(RB02_COMPASS_FIT_OK, RB02_CompassCollector_FitTurn(&col, &bench, levelHeadings,
                                                                                 DIP_DEG + 4.0f, false, &fit, NULL));
        worst[g] = 0.0f;
        for (int h = 0; h < 360; h += 5)
        {
            float body[3], chip[3], raw[3];
            body_field(h, 0, 0, body);
            chip_from_body(m, body, chip);
            raw_from_chip(&truth, chip, raw);
            float got = RB02_Compass_HeadingFromRaw(&fit, m, 0, 0, 0, raw);
            worst[g] = fmaxf(worst[g], fabsf(RB02_Compass_DiffDeg(got, (float)h)));
        }
    }
    if (verbose())
        printf("aircraft turn, dip 4 deg wrong, level flight: nosewheel %.2f, tailwheel %.2f\n", worst[0], worst[1]);
    TEST_ASSERT_TRUE(worst[0] < 2.0f);
    TEST_ASSERT_TRUE(worst[1] < 8.0f);
    TEST_ASSERT_TRUE(worst[1] > worst[0]);
}

/* The whole ground procedure on a tailwheel: turn, then the swing nose up */
static void test_aircraft_turn_then_swing_on_a_tailwheel(void)
{
    RB02_CompassCal truth = truth_cal();
    RB02_CompassCal bench = before_installation(&truth);
    float worst = 0.0f;
    for (uint8_t idx = 0; idx < RB02_COMPASS_MOUNTINGS; idx++)
    {
        float m[3][3];
        RB02_Compass_MountMatrixSkew(idx, -20.0f, m);
        RB02_CompassCollector col;
        aircraft_turn(&col, &truth, m, 13.0, 0.0, true);
        RB02_CompassCal fit;
        TEST_ASSERT_EQUAL_INT(RB02_COMPASS_FIT_OK,
                              RB02_CompassCollector_FitTurn(&col, &bench, levelHeadings, DIP_DEG,
                                                            idx >= RB02_COMPASS_ROTATIONS, &fit, NULL));
        RB02_CompassSwingPoint pts[RB02_COMPASS_SWING_POINTS];
        for (int k = 0; k < RB02_COMPASS_SWING_POINTS; k++)
        {
            float body[3], chip[3];
            body_field(90.0 * k, 13.0, 1.0, body);
            chip_from_body(m, body, chip);
            raw_from_chip(&truth, chip, pts[k].raw);
            pts[k].pitch = 13.0f;
            pts[k].roll = 1.0f;
            pts[k].gyro = RB02_Compass_NormalizeDeg(200.0f + 91.0f * k);
            pts[k].taken = true;
        }
        RB02_CompassSwingResult r;
        TEST_ASSERT_EQUAL_INT_MESSAGE(RB02_COMPASS_FIT_OK, RB02_Compass_Swing(&fit, pts, DIP_DEG, &r),
                                      RB02_Compass_MountName(idx));
        TEST_ASSERT_EQUAL_UINT8(idx, r.mounting);
        float mr[3][3];
        RB02_Compass_MountMatrixSkew(r.mounting, r.skewDeg, mr);
        for (int h = 0; h < 360; h += 15)
        {
            float body[3], chip[3], raw[3];
            body_field(h, 0, 0, body); /* tail up, in flight */
            chip_from_body(m, body, chip);
            raw_from_chip(&truth, chip, raw);
            float got = RB02_Compass_HeadingFromRaw(&r.cal, mr, 0, 0, 0, raw);
            worst = fmaxf(worst, fabsf(RB02_Compass_DiffDeg(got, (float)h)));
        }
    }
    if (verbose())
        printf("tailwheel, turn and swing 13 nose up: worst in level flight %.2f deg\n", worst);
    TEST_ASSERT_TRUE(worst < 3.0f);
}

static void test_aircraft_turn_refuses_what_it_cannot_use(void)
{
    RB02_CompassCal truth = truth_cal();
    RB02_CompassCal bench = before_installation(&truth);
    float m[3][3];
    RB02_Compass_MountMatrix(RB02_COMPASS_MOUNTING_DEFAULT, m);
    RB02_CompassCollector col;
    RB02_CompassCal fit;
    float residual;

    /* The attitudes: a tailwheel stands nose up, nothing stands banked */
    TEST_ASSERT_TRUE(RB02_Compass_GroundAttitudeOk(14.0f, 2.0f));
    TEST_ASSERT_FALSE(RB02_Compass_GroundAttitudeOk(25.0f, 0.0f));
    TEST_ASSERT_FALSE(RB02_Compass_GroundAttitudeOk(-12.0f, 0.0f));
    TEST_ASSERT_FALSE(RB02_Compass_GroundAttitudeOk(0.0f, 12.0f));

    aircraft_turn(&col, &truth, m, 13.0, 0.0, true);
    /* No 3D calibration */
    RB02_CompassCal none = {0};
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_FIT_DEGENERATE,
                          RB02_CompassCollector_FitTurn(&col, &none, levelHeadings, DIP_DEG, false, &fit, &residual));
    /* A Dip from another part of the world */
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_FIT_TURN_FIELD,
                          RB02_CompassCollector_FitTurn(&col, &bench, levelHeadings, 25.0f, false, &fit, &residual));
    /* Half a turn */
    uint32_t bins = col.bins;
    col.bins &= 0x3F;
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_FIT_LOW_COVERAGE,
                          RB02_CompassCollector_FitTurn(&col, &bench, levelHeadings, DIP_DEG, false, &fit, &residual));
    col.bins = bins;
    /* Past a steel hangar door for a third of it */
    for (uint16_t i = 0; i < col.count / 3; i++)
        collectorBuf[i][0] += 12.0f;
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_FIT_RESIDUAL_HIGH,
                          RB02_CompassCollector_FitTurn(&col, &bench, levelHeadings, DIP_DEG, false, &fit, &residual));
}

static void test_collector_refuses_ground_and_needs_both_turns(void)
{
    RB02_CompassCal truth = truth_cal();
    float m[3][3];
    rvdx_mount(m);
    RB02_CompassCollector col;
    RB02_CompassCollector_Start(&col, collectorBuf, RB02_COMPASS_CAL_MAX_SAMPLES);

    /* A ground circle: taxiing round, never stored */
    for (int h = 0; h < 360; h++)
    {
        float body[3], chip[3], raw[3];
        body_field(h, 0, 0, body);
        chip_from_body(m, body, chip);
        raw_from_chip(&truth, chip, raw);
        TEST_ASSERT_FALSE(RB02_CompassCollector_Add(&col, raw, (float)h, 0, false));
    }
    TEST_ASSERT_EQUAL_UINT16(0, col.count);
    TEST_ASSERT_EQUAL_UINT32(360, col.onGround);

    /* One turn, to the left only: half the sectors */
    for (int i = 0; i < 2400; i++)
    {
        float h = -360.0f * i / 2400;
        float body[3], chip[3], raw[3];
        body_field(h, 0, -30, body);
        chip_from_body(m, body, chip);
        raw_from_chip(&truth, chip, raw);
        RB02_CompassCollector_Add(&col, raw, h, -30, true);
    }
    TEST_ASSERT_EQUAL_UINT8(50, RB02_CompassCollector_CoveragePct(&col));
    RB02_CompassCal fit;
    float residual;
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_FIT_LOW_COVERAGE, RB02_CompassCollector_Fit(&col, &fit, &residual));
    /* Spatial decimation: straight samples of the same field are not hoarded */
    TEST_ASSERT_TRUE(col.count < 400);
}

/* ======================================================================== */
/* Gate                                                                       */
/* ======================================================================== */

static RB02_Compass calibrated_compass(void)
{
    RB02_Compass c;
    RB02_Compass_Init(&c);
    RB02_CompassCal cal = truth_cal();
    RB02_Compass_SetCalibration(&c, &cal);
    float m[3][3];
    rvdx_mount(m);
    memcpy(c.mount, m, sizeof(m));
    return c;
}

static void synth_raw(double h, float raw[3])
{
    RB02_CompassCal truth = truth_cal();
    float m[3][3];
    rvdx_mount(m);
    float body[3], chip[3];
    body_field(h, 0, 0, body);
    chip_from_body(m, body, chip);
    raw_from_chip(&truth, chip, raw);
}

static void test_gate_frozen_vector_goes_invalid_after_40_reads(void)
{
    RB02_Compass c = calibrated_compass();
    float raw[3];
    for (int i = 0; i < 30; i++)
    {
        synth_raw(100 + i * 0.5, raw);
        TEST_ASSERT_TRUE(RB02_Compass_Update(&c, raw, 0, 0));
    }
    /* The same sample again and again: the chip stopped measuring */
    for (int i = 1; i < RB02_COMPASS_FROZEN_READS; i++)
        TEST_ASSERT_TRUE_MESSAGE(RB02_Compass_Update(&c, raw, 0, 0), "a few repeats are normal");
    TEST_ASSERT_FALSE(RB02_Compass_Update(&c, raw, 0, 0));
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_GATE_FROZEN, c.lastGate);
    /* A new sample brings it back */
    synth_raw(120, raw);
    TEST_ASSERT_TRUE(RB02_Compass_Update(&c, raw, 0, 0));
}

static void test_gate_stuck_axis_goes_invalid_after_60_samples(void)
{
    RB02_Compass c = calibrated_compass();
    float raw[3];
    synth_raw(100, raw);
    TEST_ASSERT_TRUE(RB02_Compass_Update(&c, raw, 0, 0));
    float stuckX = raw[0];
    int i;
    for (i = 1; i <= 200; i++)
    {
        synth_raw(100 + i * 0.2, raw);
        raw[0] = stuckX;
        bool ok = RB02_Compass_Update(&c, raw, 0, 0);
        if (!ok)
            break;
    }
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_STUCK_SAMPLES, i);
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_GATE_STUCK_AXIS, c.lastGate);
}

static void test_gate_spike_holds_the_heading_then_times_out(void)
{
    RB02_Compass c = calibrated_compass();
    float raw[3];
    for (int i = 0; i < 100; i++)
    {
        synth_raw(200, raw);
        for (int a = 0; a < 3; a++)
            raw[a] += (float)(0.1 * gauss());
        TEST_ASSERT_TRUE(RB02_Compass_Update(&c, raw, 0, 0));
    }
    float before = c.heading;
    float spike[3] = {raw[0] * 3, raw[1] * 3, raw[2] * 3};
    TEST_ASSERT_TRUE_MESSAGE(RB02_Compass_Update(&c, spike, 0, 0), "a spike holds, it does not invalidate");
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_GATE_SPIKE, c.lastGate);
    TEST_ASSERT_EQUAL_FLOAT(before, c.heading);
    for (int i = 2; i < RB02_COMPASS_MAX_DROPS_IN_ROW; i++)
    {
        spike[1] += 0.1f;
        TEST_ASSERT_TRUE(RB02_Compass_Update(&c, spike, 0, 0));
    }
    spike[1] += 0.1f;
    TEST_ASSERT_FALSE_MESSAGE(RB02_Compass_Update(&c, spike, 0, 0), "a second of spikes is not a heading");
    synth_raw(200, raw);
    TEST_ASSERT_TRUE(RB02_Compass_Update(&c, raw, 0, 0));
}

static void test_jump_check_lets_real_turns_and_changes_through(void)
{
    RB02_Compass c = calibrated_compass();
    float raw[3];
    /* A 60 deg/s turn (3 deg a sample at 20 Hz): never held */
    for (int i = 0; i < 400; i++)
    {
        double h = 3.0 * i;
        RB02_CompassCal truth = truth_cal();
        float m[3][3], body[3], chip[3];
        rvdx_mount(m);
        body_field(h, 0, 45, body);
        chip_from_body(m, body, chip);
        raw_from_chip(&truth, chip, raw);
        TEST_ASSERT_TRUE(RB02_Compass_Update(&c, raw, 0, 45));
        TEST_ASSERT_NOT_EQUAL(RB02_COMPASS_GATE_JUMP, c.lastGate);
    }
    TEST_ASSERT_EQUAL_UINT32(0, c.gateDrops);

    /* A real step (a new offset or mounting, a magnet put on the glare shield):
     * held for 0.5 s, then followed */
    c = calibrated_compass();
    for (int i = 0; i < 50; i++)
    {
        synth_raw(10 + 0.01 * i, raw);
        RB02_Compass_Update(&c, raw, 0, 0);
    }
    for (int i = 1; i < RB02_COMPASS_JUMP_CONFIRM; i++)
    {
        synth_raw(90 + 0.01 * i, raw);
        TEST_ASSERT_TRUE(RB02_Compass_Update(&c, raw, 0, 0));
        TEST_ASSERT_EQUAL_INT(RB02_COMPASS_GATE_JUMP, c.lastGate);
        TEST_ASSERT_FLOAT_WITHIN(0.5f, 10.0f, c.heading);
    }
    synth_raw(90.2, raw);
    TEST_ASSERT_TRUE(RB02_Compass_Update(&c, raw, 0, 0));
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 90.2f, c.heading);
}

static void test_clean_flights_replay_without_drops(void)
{
    /* The two 2026-11-14 legs at 20 Hz (field and attitude interpolated between
     * rows): turns, climbs, cruise, and 10:49:23 where the roll goes -77, -154,
     * +57 in three seconds, never trip the gate or the jump check */
    const char *files[] = {"mag_20261114_leg1.csv", "mag_20261114_leg2.csv"};
    for (int f = 0; f < 2; f++)
    {
        int n = load_fixture(files[f], rows, MAX_ROWS);
        RB02_Compass c;
        RB02_Compass_Init(&c);
        RB02_CompassCal cal = rvdx_cal(1.0f);
        RB02_Compass_SetCalibration(&c, &cal);
        rvdx_mount(c.mount);
        c.headingOffset = REF_OFFSET;
        uint32_t invalid = 0;
        for (int i = 0; i + 1 < n; i++)
            for (int s = 0; s < 20; s++)
            {
                float raw[3];
                for (int a = 0; a < 3; a++)
                    raw[a] = rows[i].m[a] + (rows[i + 1].m[a] - rows[i].m[a]) * s / 20.0f;
                float pitch = rows[i].pitch + (rows[i + 1].pitch - rows[i].pitch) * s / 20.0f;
                float roll = rows[i].roll + RB02_Compass_DiffDeg(rows[i + 1].roll, rows[i].roll) * s / 20.0f;
                if (!RB02_Compass_Update(&c, raw, pitch, roll))
                    invalid++;
            }
        if (verbose())
            printf("%s at 20 Hz: %u drops, %u invalid samples\n", files[f], (unsigned)c.gateDrops, (unsigned)invalid);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, c.gateDrops, files[f]);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, invalid, files[f]);
    }
}

static void test_not_calibrated_is_never_valid(void)
{
    RB02_Compass c;
    RB02_Compass_Init(&c);
    float raw[3];
    for (int i = 0; i < 50; i++)
    {
        synth_raw(i, raw);
        TEST_ASSERT_FALSE(RB02_Compass_Update(&c, raw, 0, 0));
    }
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_GATE_OK, c.lastGate);
}

/*
 * 2026-11-28, 12:10-12:13:25Z: I2C corruption on the test aircraft, one-second heading
 * jumps of 15-43 deg in level flight. The fixture is the 1 Hz output of a 20 Hz
 * 7/8 EWMA, so a bad row is a corrupted raw sample seen through the EWMA: the
 * row is off its neighbours by D, and the raw sample was off by 8 D (the
 * smallest spike that explains the row). The replay rebuilds 20 Hz from the
 * clean rows and puts those raw spikes back in, with and without the gate.
 *
 * At 12:13:25.68Z the bus hung for good: from there to the end of the file
 * (12:21:18Z, 467 rows) magnetometer and attitude repeat the same values. The
 * frozen-vector check has to take MAG away within 2 s and keep it away.
 */
#define SPIKE_ROW_MG 40.0f /* a row this far off the mean of its neighbours is a corrupted row */
#define SPIKES_FROM "12:10:00"
#define SPIKES_TO "12:13:25"  /* the last row before the bus hung */
#define FROZEN_BY "12:13:28"  /* 40 identical reads at 20 Hz after the last new sample */

/* How far row i is off the mean of its neighbours, mG */
static float row_deviation(int i, int n)
{
    if (i < 1 || i >= n - 1)
        return 0;
    float d2 = 0;
    for (int a = 0; a < 3; a++)
    {
        float d = rows[i].m[a] - 0.5f * (rows[i - 1].m[a] + rows[i + 1].m[a]);
        d2 += d * d;
    }
    return sqrtf(d2);
}

/* A corrupted row stands out of its neighbours, which are off by half as much:
 * flag the local maxima only */
static int is_spike_row(int i, int n)
{
    if (i < 2 || i >= n - 2)
        return 0;
    if (strcmp(rows[i].t, SPIKES_FROM) < 0 || strcmp(rows[i].t, SPIKES_TO) >= 0)
        return 0;
    float d = row_deviation(i, n);
    return d > SPIKE_ROW_MG && d > row_deviation(i - 1, n) && d >= row_deviation(i + 1, n);
}

static float replay_spikes(bool gate, int *spikeRows, uint32_t *drops, char *frozenAt, bool *invalidToEnd)
{
    int n = load_fixture("mag_20261128_flight.csv", rows, MAX_ROWS);
    static float clean[MAX_ROWS][3];
    static int spike[MAX_ROWS];
    int spikes = 0;
    for (int i = 0; i < n; i++)
    {
        spike[i] = is_spike_row(i, n);
        spikes += spike[i];
    }
    for (int i = 0; i < n; i++)
    {
        for (int a = 0; a < 3; a++)
            clean[i][a] = rows[i].m[a];
        if (spike[i])
        {
            /* the mean of the nearest clean rows */
            int lo = i - 1, hi = i + 1;
            while (lo > 0 && spike[lo])
                lo--;
            while (hi < n - 1 && spike[hi])
                hi++;
            for (int a = 0; a < 3; a++)
                clean[i][a] = rows[lo].m[a] + (rows[hi].m[a] - rows[lo].m[a]) * (float)(i - lo) / (float)(hi - lo);
        }
    }

    RB02_Compass dirty, ref;
    RB02_Compass_Init(&dirty);
    RB02_Compass_Init(&ref);
    RB02_CompassCal cal = rvdx_cal(1.0f);
    RB02_Compass_SetCalibration(&dirty, &cal);
    RB02_Compass_SetCalibration(&ref, &cal);
    float m[3][3];
    rvdx_mount(m);
    memcpy(dirty.mount, m, sizeof(m));
    memcpy(ref.mount, m, sizeof(m));
    dirty.headingOffset = ref.headingOffset = REF_OFFSET;

    float worst = 0;
    int byBand = 0, byJump = 0;
    frozenAt[0] = 0;
    for (int i = 0; i + 1 < n; i++)
    {
        for (int s = 0; s < 20; s++)
        {
            float f = s / 20.0f;
            float raw[3], bad[3];
            for (int a = 0; a < 3; a++)
                raw[a] = clean[i][a] + (clean[i + 1][a] - clean[i][a]) * f;
            memcpy(bad, raw, sizeof(bad));
            if (spike[i] && s == 0)
                for (int a = 0; a < 3; a++)
                    bad[a] = clean[i][a] + 8.0f * (rows[i].m[a] - clean[i][a]);
            float pitch = rows[i].pitch + (rows[i + 1].pitch - rows[i].pitch) * f;
            float roll = rows[i].roll + RB02_Compass_DiffDeg(rows[i + 1].roll, rows[i].roll) * f;
            RB02_Compass_Update(&ref, raw, pitch, roll);
            if (gate)
            {
                RB02_Compass_Update(&dirty, bad, pitch, roll);
                if (spike[i] && s == 0)
                {
                    if (dirty.lastGate == RB02_COMPASS_GATE_SPIKE)
                        byBand++;
                    else if (dirty.lastGate == RB02_COMPASS_GATE_JUMP)
                        byJump++;
                }
            }
            else
            {
                /* the same smoothing, no gate */
                float h = RB02_Compass_HeadingFromRaw(&cal, m, REF_OFFSET, pitch, roll, bad);
                dirty.heading = dirty.haveHeading ? RB02_Compass_Smooth(dirty.heading, h, dirty.smoothAlpha) : h;
                dirty.haveHeading = true;
                dirty.valid = true;
            }
            if (gate && !dirty.valid && frozenAt[0] == 0 && strcmp(rows[i].t, SPIKES_TO) >= 0)
            {
                strcpy(frozenAt, rows[i].t);
                TEST_ASSERT_EQUAL_INT(RB02_COMPASS_GATE_FROZEN, dirty.lastGate);
            }
            if (frozenAt[0] != 0 && dirty.valid)
                *invalidToEnd = false;
            if (strcmp(rows[i].t, SPIKES_FROM) >= 0 && strcmp(rows[i].t, SPIKES_TO) < 0)
            {
                TEST_ASSERT_TRUE_MESSAGE(dirty.valid, "the spikes never take the heading away");
                float e = fabsf(RB02_Compass_DiffDeg(dirty.heading, ref.heading));
                if (e > worst)
                    worst = e;
            }
        }
    }
    *spikeRows = spikes;
    *drops = dirty.gateDrops;
    if (verbose() && gate)
        printf("  injected spikes held by the magnitude band %d, by the heading jump check %d, passed %d\n", byBand,
               byJump, spikes - byBand - byJump);
    return worst;
}

static void test_gate_rejects_the_20261128_i2c_spikes(void)
{
    int spikes;
    uint32_t drops;
    char frozenAt[32];
    bool invalidToEnd = true;
    float ungated = replay_spikes(false, &spikes, &drops, frozenAt, &invalidToEnd);
    invalidToEnd = true;
    float gated = replay_spikes(true, &spikes, &drops, frozenAt, &invalidToEnd);
    if (verbose())
        printf("20261128 %s-%s: %d corrupted rows; smoothed heading moved up to %.1f deg without the gate, "
               "%.2f deg with it; bus hang caught at %s\n",
               SPIKES_FROM, SPIKES_TO, spikes, ungated, gated, frozenAt);
    /* The plan lists 12 spike seconds; the data show more */
    TEST_ASSERT_TRUE(spikes >= 12);
    TEST_ASSERT_TRUE_MESSAGE(ungated > 10.0f, "the replay reproduces the jumps");
    /* X from the data: 22.5 deg without the gate, 0.74 with it (a held sample
     * while the reference turns on). The magnitude band holds 17 of the 25
     * injected samples; the other 8 turn the field without changing its
     * length, and only the heading jump check holds them. */
    TEST_ASSERT_TRUE_MESSAGE(gated < 1.5f, "the gate keeps the card still");
    /* Each corrupted sample dropped, and then every read of the hung bus */
    TEST_ASSERT_TRUE((uint32_t)spikes <= drops);
    TEST_ASSERT_TRUE_MESSAGE(frozenAt[0] != 0, "the bus hang is caught");
    TEST_ASSERT_TRUE_MESSAGE(strcmp(frozenAt, FROZEN_BY) <= 0, frozenAt);
    TEST_ASSERT_TRUE_MESSAGE(invalidToEnd, "MAG stays invalid while the bus is hung");
}

/* ======================================================================== */
/* TRK screen: MAG / TRK / GYR                                                 */
/* ======================================================================== */

static RB02_HeadingInputs good_inputs(void)
{
    RB02_HeadingInputs in = {
        .magChipPresent = true,
        .magCalibrated = true,
        .magValid = true,
        .magHeading = 250.4f,
        .gpsValid = true,
        .gpsSpeedKmh = 180,
        .gpsTrack = 123.2f,
        .gyroYaw = 37.4f,
        .gyroValid = true,
    };
    return in;
}

static void test_heading_source_default_and_restore(void)
{
    RB02_HeadingSource s;
    RB02_HeadingSource_Init(&s, true, RB02_HDG_SRC_UNSET, true);
    TEST_ASSERT_EQUAL_INT(RB02_HDG_SRC_MAG, s.mode);
    RB02_HeadingSource_Init(&s, true, RB02_HDG_SRC_UNSET, false);
    TEST_ASSERT_EQUAL_INT(RB02_HDG_SRC_TRK, s.mode);
    RB02_HeadingSource_Init(&s, true, RB02_HDG_SRC_GYR, true);
    TEST_ASSERT_EQUAL_INT(RB02_HDG_SRC_GYR, s.mode);
    /* The pilot chose MAG and the chip is gone: MAG, saying so */
    RB02_HeadingSource_Init(&s, true, RB02_HDG_SRC_MAG, false);
    TEST_ASSERT_EQUAL_INT(RB02_HDG_SRC_MAG, s.mode);
    /* MAG stored, firmware without RB_ENABLE_MAG */
    RB02_HeadingSource_Init(&s, false, RB02_HDG_SRC_MAG, false);
    TEST_ASSERT_EQUAL_INT(RB02_HDG_SRC_TRK, s.mode);
    RB02_HeadingSource_Init(&s, true, 0x42, false);
    TEST_ASSERT_EQUAL_INT(RB02_HDG_SRC_TRK, s.mode);
}

static void test_heading_source_centre_tap_cycles(void)
{
    RB02_HeadingInputs in = good_inputs();
    RB02_HeadingSource s;
    RB02_HeadingSource_Init(&s, true, RB02_HDG_SRC_MAG, true);
    TEST_ASSERT_EQUAL_INT(RB02_HDG_SRC_TRK, RB02_HeadingSource_Cycle(&s, &in));
    TEST_ASSERT_EQUAL_INT(RB02_HDG_SRC_GYR, RB02_HeadingSource_Cycle(&s, &in));
    TEST_ASSERT_EQUAL_INT(RB02_HDG_SRC_MAG, RB02_HeadingSource_Cycle(&s, &in));

    RB02_HeadingSource_Init(&s, false, RB02_HDG_SRC_UNSET, false);
    TEST_ASSERT_EQUAL_INT(RB02_HDG_SRC_GYR, RB02_HeadingSource_Cycle(&s, &in));
    TEST_ASSERT_EQUAL_INT(RB02_HDG_SRC_TRK, RB02_HeadingSource_Cycle(&s, &in));
}

static void test_heading_source_without_gps(void)
{
    RB02_HeadingInputs in = good_inputs();
    RB02_HeadingSource s;
    /* Nothing stored and no calibration: MAG, not a GPS TRACK that never comes */
    RB02_HeadingSource_Init(&s, true, RB02_HDG_SRC_UNSET, false);
    RB02_HeadingSource_WithoutGps(&s);
    in.gpsValid = false;
    in.magCalibrated = false;
    TEST_ASSERT_EQUAL_STRING("MAG NOT CAL", RB02_HeadingSource_Update(&s, &in).label);
    in.magCalibrated = true;
    RB02_HeadingDisplay mag = RB02_HeadingSource_Update(&s, &in);
    TEST_ASSERT_TRUE(mag.valid);
    /* MAG -> GYR, with no jump, -> MAG */
    TEST_ASSERT_EQUAL_INT(RB02_HDG_SRC_GYR, RB02_HeadingSource_Cycle(&s, &in));
    TEST_ASSERT_EQUAL_INT16(mag.heading, RB02_HeadingSource_Update(&s, &in).heading);
    TEST_ASSERT_EQUAL_INT(RB02_HDG_SRC_MAG, RB02_HeadingSource_Cycle(&s, &in));
    /* TRK stored by a build with GPS */
    RB02_HeadingSource_Init(&s, true, RB02_HDG_SRC_TRK, true);
    RB02_HeadingSource_WithoutGps(&s);
    TEST_ASSERT_EQUAL_INT(RB02_HDG_SRC_MAG, s.mode);
    /* GYR stored is kept */
    RB02_HeadingSource_Init(&s, true, RB02_HDG_SRC_GYR, true);
    RB02_HeadingSource_WithoutGps(&s);
    TEST_ASSERT_EQUAL_INT(RB02_HDG_SRC_GYR, s.mode);
    /* No MAG either: only the gyro */
    RB02_HeadingSource_Init(&s, false, RB02_HDG_SRC_UNSET, false);
    RB02_HeadingSource_WithoutGps(&s);
    TEST_ASSERT_EQUAL_INT(RB02_HDG_SRC_GYR, s.mode);
    TEST_ASSERT_EQUAL_INT(RB02_HDG_SRC_GYR, RB02_HeadingSource_Cycle(&s, &in));
}

static void expect_display(RB02_HeadingSource *s, const RB02_HeadingInputs *in, bool valid, int heading,
                           const char *label)
{
    RB02_HeadingDisplay d = RB02_HeadingSource_Update(s, in);
    TEST_ASSERT_EQUAL_STRING(label, d.label);
    TEST_ASSERT_EQUAL(valid, d.valid);
    if (valid)
        TEST_ASSERT_EQUAL_INT16(heading, d.heading);
}

static void test_heading_source_shows_dashes_and_the_reason(void)
{
    RB02_HeadingSource s;
    RB02_HeadingInputs in = good_inputs();
    RB02_HeadingSource_Init(&s, true, RB02_HDG_SRC_MAG, true);
    expect_display(&s, &in, true, 250, "MAG");
    in.magValid = false;
    expect_display(&s, &in, false, 0, "MAG INVALID");
    in.magCalibrated = false;
    expect_display(&s, &in, false, 0, "MAG NOT CAL");
    in.magChipPresent = false;
    expect_display(&s, &in, false, 0, "MAG NO CHIP");

    RB02_HeadingSource_Cycle(&s, &in);
    expect_display(&s, &in, true, 123, "GPS TRACK");
    in.gpsSpeedKmh = 4;
    expect_display(&s, &in, false, 0, "GPS TRACK SLOW");
    in.gpsValid = false;
    /* No fall-back to the gyro: the pilot chose the track */
    expect_display(&s, &in, false, 0, "GPS TRACK NO FIX");

    RB02_HeadingSource_Cycle(&s, &in);
    RB02_HeadingDisplay d = RB02_HeadingSource_Update(&s, &in);
    TEST_ASSERT_TRUE(d.valid);
    TEST_ASSERT_EQUAL_STRING("GYRO", d.label);
}

static void test_heading_source_entering_gyro_does_not_jump(void)
{
    RB02_HeadingInputs in = good_inputs();
    RB02_HeadingSource s;
    RB02_HeadingSource_Init(&s, true, RB02_HDG_SRC_TRK, true);
    for (float yaw = -179.6f; yaw < 180.0f; yaw += 7.3f)
    {
        for (float trk = 0.4f; trk < 360.0f; trk += 41.1f)
        {
            RB02_HeadingSource_Init(&s, true, RB02_HDG_SRC_TRK, true);
            s.gyroCorrection = 77; /* whatever it was */
            in.gpsTrack = trk;
            in.gyroYaw = yaw;
            RB02_HeadingDisplay before = RB02_HeadingSource_Update(&s, &in);
            /* the gyro drifted since the last GPS update: the tap must still not jump */
            in.gyroYaw = yaw + 3.3f;
            RB02_HeadingSource_Cycle(&s, &in);
            RB02_HeadingDisplay after = RB02_HeadingSource_Update(&s, &in);
            TEST_ASSERT_TRUE(after.valid);
            TEST_ASSERT_INT_WITHIN(1, 0, RB02_Compass_DiffDeg(after.heading, before.heading));
        }
    }
    /* Then it turns with the gyro */
    float yaw0 = in.gyroYaw;
    int16_t h0 = RB02_HeadingSource_Update(&s, &in).heading;
    in.gyroYaw = yaw0 + 25;
    int16_t h1 = RB02_HeadingSource_Update(&s, &in).heading;
    TEST_ASSERT_INT_WITHIN(1, 25, RB02_Compass_DiffDeg(h1, h0));
}

static void test_heading_source_gyro_continues_from_mag_when_trk_had_nothing(void)
{
    RB02_HeadingInputs in = good_inputs();
    RB02_HeadingSource s;
    RB02_HeadingSource_Init(&s, true, RB02_HDG_SRC_MAG, true);
    expect_display(&s, &in, true, 250, "MAG");
    RB02_HeadingSource_Cycle(&s, &in);
    in.gpsValid = false;
    expect_display(&s, &in, false, 0, "GPS TRACK NO FIX");
    RB02_HeadingSource_Cycle(&s, &in);
    expect_display(&s, &in, true, 250, "GYRO");
}

static void test_heading_source_north_south_only_in_gyro(void)
{
    RB02_HeadingInputs in = good_inputs();
    RB02_HeadingSource s;
    RB02_HeadingSource_Init(&s, true, RB02_HDG_SRC_MAG, true);
    TEST_ASSERT_FALSE(RB02_HeadingSource_Nudge(&s, RB02_HDG_GYR_STEP));
    RB02_HeadingSource_Cycle(&s, &in);
    TEST_ASSERT_FALSE(RB02_HeadingSource_Nudge(&s, RB02_HDG_GYR_STEP));
    expect_display(&s, &in, true, 123, "GPS TRACK");
    RB02_HeadingSource_Cycle(&s, &in);
    expect_display(&s, &in, true, 123, "GYRO");
    TEST_ASSERT_TRUE(RB02_HeadingSource_Nudge(&s, RB02_HDG_GYR_STEP));
    expect_display(&s, &in, true, 133, "GYRO");
    TEST_ASSERT_TRUE(RB02_HeadingSource_Nudge(&s, -RB02_HDG_GYR_STEP));
    TEST_ASSERT_TRUE(RB02_HeadingSource_Nudge(&s, -RB02_HDG_GYR_STEP));
    expect_display(&s, &in, true, 113, "GYRO");
}

static void test_heading_source_trk_keeps_the_gyro_aligned(void)
{
    /* As the screen always did: while the track is shown, the gyro follows it
     * (the radar reads this correction) */
    RB02_HeadingInputs in = good_inputs();
    RB02_HeadingSource s;
    RB02_HeadingSource_Init(&s, true, RB02_HDG_SRC_TRK, false);
    RB02_HeadingSource_Update(&s, &in);
    TEST_ASSERT_INT_WITHIN(1, 0, RB02_Compass_DiffDeg(in.gyroYaw + s.gyroCorrection, in.gpsTrack));
}

/* No chip on the device, a master's $RBATT compass (RB_ENABLE_REMOTE_MAG):
 * the RB-09, or an RB-02 whose own chip is not found */
static RB02_HeadingInputs remote_inputs(void)
{
    RB02_HeadingInputs in = good_inputs();
    in.magChipPresent = false;
    in.magCalibrated = false;
    in.magValid = false;
    in.magRemoteBuilt = true;
    in.magRemoteValid = true;
    in.magRemoteHeading = 91.6f;
    return in;
}

static void test_heading_source_mag_from_the_master(void)
{
    RB02_HeadingSource s;
    RB02_HeadingInputs in = remote_inputs();
    RB02_HeadingSource_Init(&s, true, RB02_HDG_SRC_MAG, false);
    expect_display(&s, &in, true, 92, "MAG");
    in.magRemoteHeading = 359.7f;
    expect_display(&s, &in, true, 0, "MAG");
    in.magRemoteHeading = NAN;
    expect_display(&s, &in, false, 0, "MAG NO DATA");
    in.magRemoteValid = false;
    in.magRemoteHeading = 91.6f;
    expect_display(&s, &in, false, 0, "MAG NO DATA");
    /* A build without $RBATT: as before */
    in.magRemoteBuilt = false;
    expect_display(&s, &in, false, 0, "MAG NO CHIP");
}

/* The chip on the device, once found, is the MAG: its state is shown even
 * while a master sends a compass */
static void test_heading_source_own_chip_comes_before_the_master(void)
{
    RB02_HeadingSource s;
    RB02_HeadingInputs in = remote_inputs();
    in.magChipPresent = true;
    in.magCalibrated = true;
    in.magValid = true;
    RB02_HeadingSource_Init(&s, true, RB02_HDG_SRC_MAG, true);
    expect_display(&s, &in, true, 250, "MAG");
    in.magValid = false;
    expect_display(&s, &in, false, 0, "MAG INVALID");
    in.magCalibrated = false;
    expect_display(&s, &in, false, 0, "MAG NOT CAL");
    /* The chip is lost in flight: the master's compass takes over */
    in.magChipPresent = false;
    expect_display(&s, &in, true, 92, "MAG");
}

/* Nothing chosen: the screen starts on the track (no compass at boot on an
 * RB-09) and moves to MAG once when the master's compass arrives */
static void test_heading_source_mag_by_default_when_it_arrives(void)
{
    RB02_HeadingSource s;
    RB02_HeadingInputs in = remote_inputs();
    in.magRemoteValid = false;
    RB02_HeadingSource_Init(&s, true, RB02_HDG_SRC_UNSET, false);
    expect_display(&s, &in, true, 123, "GPS TRACK");
    expect_display(&s, &in, true, 123, "GPS TRACK");
    in.magRemoteValid = true;
    expect_display(&s, &in, true, 92, "MAG");
    TEST_ASSERT_EQUAL_INT(RB02_HDG_SRC_MAG, s.mode);
    /* Then it stays: a gap shows the gap, it does not flip back to the track */
    in.magRemoteValid = false;
    expect_display(&s, &in, false, 0, "MAG NO DATA");
    in.magRemoteValid = true;
    expect_display(&s, &in, true, 92, "MAG");
    /* And the tap cycles as ever */
    TEST_ASSERT_EQUAL_INT(RB02_HDG_SRC_TRK, RB02_HeadingSource_Cycle(&s, &in));
    expect_display(&s, &in, true, 123, "GPS TRACK");
}

/* Same with a chip of its own calibrated in flight */
static void test_heading_source_mag_by_default_after_calibration(void)
{
    RB02_HeadingSource s;
    RB02_HeadingInputs in = good_inputs();
    in.magCalibrated = false;
    RB02_HeadingSource_Init(&s, true, RB02_HDG_SRC_UNSET, false);
    expect_display(&s, &in, true, 123, "GPS TRACK");
    in.magCalibrated = true;
    expect_display(&s, &in, true, 250, "MAG");
}

/* The pilot's choice, stored or tapped, is never overridden */
static void test_heading_source_pilot_choice_is_kept_when_mag_arrives(void)
{
    RB02_HeadingSource s;
    RB02_HeadingInputs in = remote_inputs();
    RB02_HeadingSource_Init(&s, true, RB02_HDG_SRC_TRK, false);
    expect_display(&s, &in, true, 123, "GPS TRACK");
    RB02_HeadingSource_Init(&s, true, RB02_HDG_SRC_GYR, false);
    TEST_ASSERT_EQUAL_STRING("GYRO", RB02_HeadingSource_Update(&s, &in).label);

    in.magRemoteValid = false;
    RB02_HeadingSource_Init(&s, true, RB02_HDG_SRC_UNSET, false);
    expect_display(&s, &in, true, 123, "GPS TRACK");
    RB02_HeadingSource_Cycle(&s, &in); /* GYR */
    RB02_HeadingSource_Cycle(&s, &in); /* MAG */
    RB02_HeadingSource_Cycle(&s, &in); /* TRK, chosen */
    in.magRemoteValid = true;
    expect_display(&s, &in, true, 123, "GPS TRACK");

    /* A build with no MAG at all never moves there */
    RB02_HeadingSource_Init(&s, false, RB02_HDG_SRC_UNSET, false);
    expect_display(&s, &in, true, 123, "GPS TRACK");
}

static void test_heading_source_choice_round_trips_through_nvs(void)
{
    host_stub_nvs_reset(1);
    TEST_ASSERT_EQUAL_UINT8(RB02_HDG_SRC_UNSET, RB02_CompassStore_LoadHeadingSource());
    RB02_HeadingInputs in = good_inputs();
    RB02_HeadingSource s;
    RB02_HeadingSource_Init(&s, true, RB02_CompassStore_LoadHeadingSource(), true);
    TEST_ASSERT_EQUAL_INT(RB02_HDG_SRC_MAG, s.mode);
    TEST_ASSERT_TRUE(RB02_CompassStore_SaveHeadingSource(RB02_HeadingSource_Cycle(&s, &in)));
    TEST_ASSERT_TRUE(RB02_CompassStore_SaveHeadingSource(RB02_HeadingSource_Cycle(&s, &in)));
    /* reboot */
    RB02_HeadingSource_Init(&s, true, RB02_CompassStore_LoadHeadingSource(), true);
    TEST_ASSERT_EQUAL_INT(RB02_HDG_SRC_GYR, s.mode);

    /* A device whose NVS cannot be opened keeps the default */
    host_stub_nvs_reset(0);
    TEST_ASSERT_FALSE(RB02_CompassStore_SaveHeadingSource(RB02_HDG_SRC_GYR));
    TEST_ASSERT_EQUAL_UINT8(RB02_HDG_SRC_UNSET, RB02_CompassStore_LoadHeadingSource());
}

static void test_compass_settings_round_trip_through_nvs(void)
{
    host_stub_nvs_reset(1);
    RB02_CompassSettings s;
    TEST_ASSERT_FALSE(RB02_CompassStore_Load(&s));
    TEST_ASSERT_FALSE(s.cal.valid);
    TEST_ASSERT_EQUAL_UINT8(RB02_COMPASS_MOUNTING_DEFAULT, s.mounting);

    s.cal = truth_cal();
    s.calResidualPct = 1.25f;
    s.calSamples = 321;
    s.calDate = 20261213;
    s.mounting = 17;
    s.headingOffset = -4.0f;
    s.variationEast = LIRZ_VARIATION;
    TEST_ASSERT_TRUE(RB02_CompassStore_Save(&s));
    RB02_CompassSettings back;
    TEST_ASSERT_TRUE(RB02_CompassStore_Load(&back));
    TEST_ASSERT_EQUAL_MEMORY(&s, &back, sizeof(s));

    TEST_ASSERT_EQUAL_FLOAT(RB02_COMPASS_DIP_DEFAULT_DEG, back.dipDeg);
    TEST_ASSERT_EQUAL_UINT8(0, back.calLevel);
    s.calLevel = 1;
    s.dipDeg = 63.0f;
    TEST_ASSERT_TRUE(RB02_CompassStore_Save(&s));
    TEST_ASSERT_TRUE(RB02_CompassStore_Load(&back));
    TEST_ASSERT_EQUAL_UINT8(1, back.calLevel);
    TEST_ASSERT_EQUAL_FLOAT(63.0f, back.dipDeg);
    s.mountSkewDeg = -31.5f;
    TEST_ASSERT_TRUE(RB02_CompassStore_Save(&s));
    TEST_ASSERT_TRUE(RB02_CompassStore_Load(&back));
    TEST_ASSERT_EQUAL_FLOAT(-31.5f, back.mountSkewDeg);

    /* A version 2 blob (before the compass swing): all of it, and no skew */
    {
        RB02_CompassSettings v2 = s;
        v2.version = 2;
        nvs_handle_t h2;
        TEST_ASSERT_EQUAL_INT(ESP_OK, nvs_open("storage", NVS_READWRITE, &h2));
        TEST_ASSERT_EQUAL_INT(ESP_OK,
                              nvs_set_blob(h2, RB02_COMPASS_NVS_KEY, &v2, offsetof(RB02_CompassSettings, mountSkewDeg)));
        TEST_ASSERT_TRUE(RB02_CompassStore_Load(&back));
        TEST_ASSERT_EQUAL_UINT8(RB02_COMPASS_STORE_VERSION, back.version);
        TEST_ASSERT_EQUAL_FLOAT(63.0f, back.dipDeg);
        TEST_ASSERT_EQUAL_UINT8(1, back.calLevel);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, back.mountSkewDeg);
    }
    s.mountSkewDeg = 0.0f;

    /* A version 1 blob (firmware before the level calibration) keeps its calibration */
    {
        struct
        {
            uint8_t version, mounting;
            uint16_t calSamples;
            RB02_CompassCal cal;
            float calResidualPct;
            uint32_t calDate;
            float headingOffset, variationEast;
        } v1 = {1, 17, 321, truth_cal(), 1.25f, 20261213, -4.0f, LIRZ_VARIATION};
        nvs_handle_t h1;
        TEST_ASSERT_EQUAL_INT(ESP_OK, nvs_open("storage", NVS_READWRITE, &h1));
        TEST_ASSERT_EQUAL_INT(ESP_OK, nvs_set_blob(h1, RB02_COMPASS_NVS_KEY, &v1, sizeof(v1)));
        TEST_ASSERT_TRUE(RB02_CompassStore_Load(&back));
        TEST_ASSERT_EQUAL_UINT8(RB02_COMPASS_STORE_VERSION, back.version);
        TEST_ASSERT_EQUAL_UINT8(17, back.mounting);
        TEST_ASSERT_EQUAL_MEMORY(&v1.cal, &back.cal, sizeof(v1.cal));
        TEST_ASSERT_EQUAL_FLOAT(-4.0f, back.headingOffset);
        TEST_ASSERT_EQUAL_UINT8(0, back.calLevel);
        TEST_ASSERT_EQUAL_FLOAT(RB02_COMPASS_DIP_DEFAULT_DEG, back.dipDeg);
    }

    /* A blob of another layout is not trusted */
    s.version = 99;
    nvs_handle_t h;
    TEST_ASSERT_EQUAL_INT(ESP_OK, nvs_open("storage", NVS_READWRITE, &h));
    TEST_ASSERT_EQUAL_INT(ESP_OK, nvs_set_blob(h, RB02_COMPASS_NVS_KEY, &s, sizeof(s)));
    TEST_ASSERT_FALSE(RB02_CompassStore_Load(&back));
    TEST_ASSERT_FALSE(back.cal.valid);
}

/* The TRK screen's INOP: the chosen source cannot give a heading */
static void test_heading_source_inop(void)
{
    RB02_HeadingSource s;
    RB02_HeadingInputs in = {0};
    in.magChipPresent = true;
    in.gyroYaw = 10.0f;
    in.gyroValid = true;
    RB02_HeadingSource_Init(&s, true, RB02_HDG_SRC_MAG, true);

    /* MAG, not calibrated: INOP even with a GPS fix */
    in.gpsValid = true;
    in.gpsSpeedKmh = 100.0f;
    in.gpsTrack = 90.0f;
    RB02_HeadingDisplay d = RB02_HeadingSource_Update(&s, &in);
    TEST_ASSERT_EQUAL(RB02_HDG_MAG_NOT_CAL, d.reason);
    TEST_ASSERT_TRUE(RB02_HeadingSource_Inop(d.reason));
    /* MAG calibrated and valid: no INOP without a GPS fix */
    in.magCalibrated = true;
    in.magValid = true;
    in.magHeading = 45.0f;
    in.gpsValid = false;
    d = RB02_HeadingSource_Update(&s, &in);
    TEST_ASSERT_TRUE(d.valid);
    TEST_ASSERT_FALSE(RB02_HeadingSource_Inop(d.reason));
    /* A disturbed stretch is "---" but not INOP */
    in.magValid = false;
    d = RB02_HeadingSource_Update(&s, &in);
    TEST_ASSERT_EQUAL(RB02_HDG_MAG_INVALID, d.reason);
    TEST_ASSERT_FALSE(RB02_HeadingSource_Inop(d.reason));
    /* No chip */
    in.magChipPresent = false;
    d = RB02_HeadingSource_Update(&s, &in);
    TEST_ASSERT_TRUE(RB02_HeadingSource_Inop(d.reason));
    in.magChipPresent = true;
    in.magValid = true;

    /* TRK: INOP without a fix, not when only slow */
    RB02_HeadingSource_Cycle(&s, &in);
    TEST_ASSERT_EQUAL(RB02_HDG_SRC_TRK, s.mode);
    d = RB02_HeadingSource_Update(&s, &in);
    TEST_ASSERT_EQUAL(RB02_HDG_TRK_NO_FIX, d.reason);
    TEST_ASSERT_TRUE(RB02_HeadingSource_Inop(d.reason));
    in.gpsValid = true;
    in.gpsSpeedKmh = 0.0f;
    d = RB02_HeadingSource_Update(&s, &in);
    TEST_ASSERT_EQUAL(RB02_HDG_TRK_SLOW, d.reason);
    TEST_ASSERT_FALSE(RB02_HeadingSource_Inop(d.reason));
    in.gpsSpeedKmh = 100.0f;
    d = RB02_HeadingSource_Update(&s, &in);
    TEST_ASSERT_FALSE(RB02_HeadingSource_Inop(d.reason));

    /* GYRO: not for the GPS or MAG, only without an attitude (#185) */
    RB02_HeadingSource_Cycle(&s, &in);
    TEST_ASSERT_EQUAL(RB02_HDG_SRC_GYR, s.mode);
    in.gpsValid = false;
    in.magCalibrated = false;
    d = RB02_HeadingSource_Update(&s, &in);
    TEST_ASSERT_FALSE(RB02_HeadingSource_Inop(d.reason));
    in.gyroValid = false;
    d = RB02_HeadingSource_Update(&s, &in);
    TEST_ASSERT_FALSE(d.valid);
    TEST_ASSERT_TRUE(RB02_HeadingSource_Inop(d.reason));
    /* Back, not aligned: "---" and no INOP, the pilot can end it */
    in.gyroValid = true;
    d = RB02_HeadingSource_Update(&s, &in);
    TEST_ASSERT_FALSE(d.valid);
    TEST_ASSERT_FALSE(RB02_HeadingSource_Inop(d.reason));
}

/* ---- #185: GYRO and an attitude sensor that stops ---- */

/* On GYRO, aligned to the track of 123 */
static RB02_HeadingSource on_gyro(const RB02_HeadingInputs *in)
{
    RB02_HeadingSource s;
    RB02_HeadingSource_Init(&s, true, RB02_HDG_SRC_TRK, true);
    expect_display(&s, in, true, 123, "GPS TRACK");
    RB02_HeadingSource_Cycle(&s, in);
    expect_display(&s, in, true, 123, "GYRO");
    return s;
}

static void test_gyro_heading_is_lost_with_the_attitude(void)
{
    RB02_HeadingInputs in = good_inputs();
    RB02_HeadingSource s = on_gyro(&in);
    in.gyroValid = false;
    for (int i = 0; i < 50; i++)
        expect_display(&s, &in, false, 0, "GYRO NO DATA");
    /* The sensor is back and the aircraft has turned: nobody knows how much */
    in.gyroValid = true;
    for (int i = 0; i < 50; i++)
        expect_display(&s, &in, false, 0, "GYRO ALIGN");
}

/* The page is updated only while it is open */
static void test_gyro_heading_lost_while_another_page_was_open(void)
{
    RB02_HeadingInputs in = good_inputs();
    RB02_HeadingSource s = on_gyro(&in);
    RB02_HeadingSource_GyroState(&s, false);
    RB02_HeadingSource_GyroState(&s, true);
    expect_display(&s, &in, false, 0, "GYRO ALIGN");
}

static void test_gyro_heading_aligned_by_touch(void)
{
    RB02_HeadingInputs in = good_inputs();
    RB02_HeadingSource s = on_gyro(&in);
    in.gyroValid = false;
    expect_display(&s, &in, false, 0, "GYRO NO DATA");
    /* Nothing to align yet: the touch does nothing */
    TEST_ASSERT_FALSE(RB02_HeadingSource_Nudge(&s, RB02_HDG_GYR_STEP));
    in.gyroValid = true;
    expect_display(&s, &in, false, 0, "GYRO ALIGN");
    TEST_ASSERT_TRUE(RB02_HeadingSource_Nudge(&s, RB02_HDG_GYR_STEP));
    expect_display(&s, &in, true, 133, "GYRO");
    in.gyroYaw += 20.0f;
    expect_display(&s, &in, true, 153, "GYRO");
}

static void test_gyro_heading_aligned_by_the_track_and_by_mag(void)
{
    RB02_HeadingInputs in = good_inputs();
    RB02_HeadingSource s = on_gyro(&in);
    in.gyroValid = false;
    expect_display(&s, &in, false, 0, "GYRO NO DATA");
    in.gyroValid = true;
    in.gpsTrack = 200.0f;
    TEST_ASSERT_TRUE(RB02_HeadingSource_Set(&s, &in, RB02_HDG_SRC_TRK));
    expect_display(&s, &in, true, 200, "GPS TRACK");
    TEST_ASSERT_TRUE(RB02_HeadingSource_Set(&s, &in, RB02_HDG_SRC_GYR));
    expect_display(&s, &in, true, 200, "GYRO");

    in.gyroValid = false;
    expect_display(&s, &in, false, 0, "GYRO NO DATA");
    in.gyroValid = true;
    TEST_ASSERT_TRUE(RB02_HeadingSource_Set(&s, &in, RB02_HDG_SRC_MAG));
    expect_display(&s, &in, true, 250, "MAG");
    TEST_ASSERT_TRUE(RB02_HeadingSource_Set(&s, &in, RB02_HDG_SRC_GYR));
    expect_display(&s, &in, true, 250, "GYRO");
}

/* Once round the sources with none that gives a heading: what the card showed
 * before the loss aligns nothing */
static void test_gyro_heading_is_not_aligned_by_an_old_value(void)
{
    RB02_HeadingInputs in = good_inputs();
    in.magValid = false;
    RB02_HeadingSource s = on_gyro(&in);
    in.gyroValid = false;
    in.gpsValid = false;
    expect_display(&s, &in, false, 0, "GYRO NO DATA");
    in.gyroValid = true;
    RB02_HeadingSource_Cycle(&s, &in);
    expect_display(&s, &in, false, 0, "MAG INVALID");
    RB02_HeadingSource_Cycle(&s, &in);
    expect_display(&s, &in, false, 0, "GPS TRACK NO FIX");
    RB02_HeadingSource_Cycle(&s, &in);
    expect_display(&s, &in, false, 0, "GYRO ALIGN");
    /* Nor does one that MAG gave while the sensor was still out */
    in.gyroValid = false;
    in.magValid = true;
    RB02_HeadingSource_Cycle(&s, &in);
    expect_display(&s, &in, true, 250, "MAG");
    RB02_HeadingSource_Cycle(&s, &in);
    in.gyroValid = true;
    expect_display(&s, &in, false, 0, "GPS TRACK NO FIX");
    RB02_HeadingSource_Cycle(&s, &in);
    expect_display(&s, &in, false, 0, "GYRO ALIGN");
}

static void test_gyro_chosen_while_the_attitude_is_out(void)
{
    RB02_HeadingInputs in = good_inputs();
    in.gyroValid = false;
    RB02_HeadingSource s;
    RB02_HeadingSource_Init(&s, true, RB02_HDG_SRC_MAG, true);
    expect_display(&s, &in, true, 250, "MAG");
    RB02_HeadingSource_Set(&s, &in, RB02_HDG_SRC_GYR);
    expect_display(&s, &in, false, 0, "GYRO NO DATA");
    in.gyroValid = true;
    expect_display(&s, &in, false, 0, "GYRO ALIGN");
}

/* MAG and the track do not need the IMU; the gyro follows the track again only
 * when it is back */
static void test_mag_and_track_without_the_attitude(void)
{
    RB02_HeadingInputs in = good_inputs();
    RB02_HeadingSource s;
    RB02_HeadingSource_Init(&s, true, RB02_HDG_SRC_MAG, true);
    in.gyroValid = false;
    expect_display(&s, &in, true, 250, "MAG");
    RB02_HeadingSource_Init(&s, true, RB02_HDG_SRC_TRK, true);
    s.gyroCorrection = 77;
    expect_display(&s, &in, true, 123, "GPS TRACK");
    TEST_ASSERT_EQUAL_INT16(77, s.gyroCorrection);
    in.gyroValid = true;
    expect_display(&s, &in, true, 123, "GPS TRACK");
    TEST_ASSERT_EQUAL_INT16(86, s.gyroCorrection);
}

/* GYRO stored, at power-on: INOP until the attitude is there, then as before */
static void test_gyro_heading_at_power_on(void)
{
    RB02_HeadingInputs in = good_inputs();
    RB02_HeadingSource s;
    RB02_HeadingSource_Init(&s, true, RB02_HDG_SRC_GYR, true);
    in.gyroValid = false;
    expect_display(&s, &in, false, 0, "GYRO NO DATA");
    in.gyroValid = true;
    expect_display(&s, &in, true, 37, "GYRO");
}

/* Settings -> Compass filtering: 0 none, N alpha 1/(N+1); a unit that never set it keeps the old smoothing */
static void test_compass_filter_setting(void)
{
    TEST_ASSERT_EQUAL_FLOAT(1.0f, RB02_Compass_FilterAlpha(0));
    TEST_ASSERT_EQUAL_FLOAT(RB02_COMPASS_SMOOTH_ALPHA, RB02_Compass_FilterAlpha(RB02_COMPASS_FILTER_DEFAULT));
    TEST_ASSERT_EQUAL_FLOAT(RB02_Compass_FilterAlpha(RB02_COMPASS_FILTER_MAX), RB02_Compass_FilterAlpha(255));
    TEST_ASSERT_EQUAL_FLOAT(42.0f, RB02_Compass_Smooth(10.0f, 42.0f, RB02_Compass_FilterAlpha(0)));

    host_stub_nvs_reset(1);
    RB02_CompassSettings s, back;
    RB02_CompassStore_Defaults(&s);
    TEST_ASSERT_EQUAL_UINT8(RB02_COMPASS_FILTER_DEFAULT, RB02_CompassStore_Filter(&s));
    s.filterPlus1 = 0 + 1; /* none */
    TEST_ASSERT_TRUE(RB02_CompassStore_Save(&s));
    TEST_ASSERT_TRUE(RB02_CompassStore_Load(&back));
    TEST_ASSERT_EQUAL_UINT8(0, RB02_CompassStore_Filter(&back));
    s.filterPlus1 = RB02_COMPASS_FILTER_MAX + 1;
    TEST_ASSERT_TRUE(RB02_CompassStore_Save(&s));
    TEST_ASSERT_TRUE(RB02_CompassStore_Load(&back));
    TEST_ASSERT_EQUAL_UINT8(RB02_COMPASS_FILTER_MAX, RB02_CompassStore_Filter(&back));
    /* Out of range: not this layout */
    s.filterPlus1 = RB02_COMPASS_FILTER_MAX + 2;
    TEST_ASSERT_TRUE(RB02_CompassStore_Save(&s));
    TEST_ASSERT_FALSE(RB02_CompassStore_Load(&back));
}

/* ======================================================================== */
/* Drivers on a scripted bus                                                  */
/* ======================================================================== */

#define QMC 0x2C
#define MMC 0x30

static void set_le16(uint8_t addr, uint8_t reg, uint16_t v)
{
    fake_mag_bus_set_reg(addr, reg, (uint8_t)(v & 0xFF));
    fake_mag_bus_set_reg(addr, (uint8_t)(reg + 1), (uint8_t)(v >> 8));
}

static void expect_write(int i, uint8_t addr, uint8_t reg, uint8_t value)
{
    const fake_mag_write_t *w = fake_mag_bus_write_log(i);
    TEST_ASSERT_NOT_NULL(w);
    TEST_ASSERT_EQUAL_HEX8(addr, w->addr);
    TEST_ASSERT_EQUAL_HEX8(reg, w->reg);
    TEST_ASSERT_EQUAL_HEX8(value, w->value);
}

static void test_qmc5883p_probe_reads_only_and_checks_the_id(void)
{
    TEST_ASSERT_FALSE(rb_mag_qmc5883p.probe(&fake_mag_bus));
    fake_mag_bus_add(QMC);
    TEST_ASSERT_FALSE(rb_mag_qmc5883p.probe(&fake_mag_bus));
    fake_mag_bus_set_reg(QMC, 0x00, 0x80);
    TEST_ASSERT_TRUE(rb_mag_qmc5883p.probe(&fake_mag_bus));
    TEST_ASSERT_EQUAL_INT(0, fake_mag_bus_write_count());
    TEST_ASSERT_EQUAL_HEX8(0x2C, rb_mag_qmc5883p.addr);
}

static void test_qmc5883p_init_and_read(void)
{
    fake_mag_bus_add(QMC);
    fake_mag_bus_set_reg(QMC, 0x00, 0x80);
    rb_mag_state_t st;
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, rb_mag_qmc5883p.init(&fake_mag_bus, &st));
    TEST_ASSERT_EQUAL_INT(3, fake_mag_bus_write_count());
    expect_write(0, QMC, 0x29, 0x06);
    expect_write(1, QMC, 0x0B, 0x08); /* 8 G */
    expect_write(2, QMC, 0x0A, 0xC5); /* OSR 8/8, 50 Hz, normal */

    float ut[3];
    TEST_ASSERT_EQUAL_INT(RB_MAG_NO_DATA, rb_mag_qmc5883p.read(&fake_mag_bus, &st, ut));
    /* +3750, -3750, 1875 counts at 3750 LSB/G: +100, -100, +50 uT. Little-endian, signed */
    set_le16(QMC, 0x01, 3750);
    set_le16(QMC, 0x03, (uint16_t)-3750);
    set_le16(QMC, 0x05, 1875);
    fake_mag_bus_set_reg(QMC, 0x09, 0x01);
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, rb_mag_qmc5883p.read(&fake_mag_bus, &st, ut));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 100.0f, ut[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -100.0f, ut[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 50.0f, ut[2]);
    /* Nothing new: the last sample again */
    fake_mag_bus_set_reg(QMC, 0x09, 0x00);
    set_le16(QMC, 0x01, 0);
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, rb_mag_qmc5883p.read(&fake_mag_bus, &st, ut));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 100.0f, ut[0]);
    /* Overflow */
    fake_mag_bus_set_reg(QMC, 0x09, 0x03);
    TEST_ASSERT_EQUAL_INT(RB_MAG_ERR_OVERFLOW, rb_mag_qmc5883p.read(&fake_mag_bus, &st, ut));
}

static void test_mmc5883ma_probe_and_init(void)
{
    TEST_ASSERT_FALSE(rb_mag_mmc5883ma.probe(&fake_mag_bus));
    fake_mag_bus_add(MMC);
    TEST_ASSERT_FALSE(rb_mag_mmc5883ma.probe(&fake_mag_bus));
    fake_mag_bus_set_reg(MMC, 0x2F, 0x0C);
    TEST_ASSERT_TRUE(rb_mag_mmc5883ma.probe(&fake_mag_bus));
    TEST_ASSERT_EQUAL_INT(0, fake_mag_bus_write_count());

    rb_mag_state_t st;
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, rb_mag_mmc5883ma.init(&fake_mag_bus, &st));
    TEST_ASSERT_EQUAL_INT(4, fake_mag_bus_write_count());
    expect_write(0, MMC, 0x09, 0x80); /* SW reset */
    expect_write(1, MMC, 0x09, 0x00); /* 100 Hz bandwidth */
    expect_write(2, MMC, 0x08, 0x08); /* SET */
    expect_write(3, MMC, 0x08, 0x01); /* TM_M: first measurement */
    TEST_ASSERT_EQUAL_UINT32(6, fake_mag_bus_delay_total_ms());
}

static void test_mmc5883ma_read_scaling_and_set_pulse(void)
{
    fake_mag_bus_add(MMC);
    fake_mag_bus_set_reg(MMC, 0x2F, 0x0C);
    rb_mag_state_t st;
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, rb_mag_mmc5883ma.init(&fake_mag_bus, &st));
    float ut[3];
    /* Measurement not done yet, nothing before */
    TEST_ASSERT_EQUAL_INT(RB_MAG_NO_DATA, rb_mag_mmc5883ma.read(&fake_mag_bus, &st, ut));
    /* Unsigned, 32768 = 0, 0.025 uT/LSB, little-endian */
    set_le16(MMC, 0x00, 32768 + 4000);
    set_le16(MMC, 0x02, 32768 - 4000);
    set_le16(MMC, 0x04, 32768 + 1);
    fake_mag_bus_set_reg(MMC, 0x07, 0x01);
    int w0 = fake_mag_bus_write_count();
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, rb_mag_mmc5883ma.read(&fake_mag_bus, &st, ut));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 100.0f, ut[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -100.0f, ut[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.025f, ut[2]);
    /* ... and the next measurement started */
    expect_write(w0, MMC, 0x08, 0x01);

    /* Every 600 samples a SET pulse instead of a measurement, then the read after
     * starts measuring again and gives the last sample */
    for (int i = 2; i < 600; i++)
        TEST_ASSERT_EQUAL_INT(RB_MAG_OK, rb_mag_mmc5883ma.read(&fake_mag_bus, &st, ut));
    int w = fake_mag_bus_write_count();
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, rb_mag_mmc5883ma.read(&fake_mag_bus, &st, ut));
    TEST_ASSERT_EQUAL_HEX8(0x08, fake_mag_bus_reg(MMC, 0x08));
    TEST_ASSERT_EQUAL_INT(w + 1, fake_mag_bus_write_count());
    set_le16(MMC, 0x00, 32768);
    int t = fake_mag_bus_transfers();
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, rb_mag_mmc5883ma.read(&fake_mag_bus, &st, ut));
    TEST_ASSERT_EQUAL_INT_MESSAGE(t + 1, fake_mag_bus_transfers(), "only the TM_M write after a SET");
    TEST_ASSERT_EQUAL_HEX8(0x01, fake_mag_bus_reg(MMC, 0x08));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 100.0f, ut[0]);
}

#define QMCL 0x0D
#define HMC 0x1E

static void set_be16(uint8_t addr, uint8_t reg, uint16_t v)
{
    fake_mag_bus_set_reg(addr, reg, (uint8_t)(v >> 8));
    fake_mag_bus_set_reg(addr, (uint8_t)(reg + 1), (uint8_t)(v & 0xFF));
}

static void add_hmc(void)
{
    fake_mag_bus_add(HMC);
    fake_mag_bus_set_reg(HMC, 0x0A, 'H');
    fake_mag_bus_set_reg(HMC, 0x0B, '4');
    fake_mag_bus_set_reg(HMC, 0x0C, '3');
}

static void add_qmcl(void)
{
    fake_mag_bus_add(QMCL);
    fake_mag_bus_set_reg(QMCL, 0x0D, 0xFF);
}

static void test_qmc5883l_probe_needs_both_registers_and_never_writes(void)
{
    TEST_ASSERT_FALSE(rb_mag_qmc5883l.probe(&fake_mag_bus));
    fake_mag_bus_add(QMCL);
    TEST_ASSERT_FALSE(rb_mag_qmc5883l.probe(&fake_mag_bus));
    /* 0xFF in the ID register alone is not enough: a register file of 0xFF
     * (a foreign chip, a floating bus) must not pass */
    for (int r = 0; r < 256; r++)
        fake_mag_bus_set_reg(QMCL, (uint8_t)r, 0xFF);
    TEST_ASSERT_FALSE(rb_mag_qmc5883l.probe(&fake_mag_bus));
    fake_mag_bus_set_reg(QMCL, 0x0B, 0x00); /* SET/RESET period at reset */
    TEST_ASSERT_TRUE(rb_mag_qmc5883l.probe(&fake_mag_bus));
    fake_mag_bus_set_reg(QMCL, 0x0B, 0x01); /* ... and after a driver ran */
    TEST_ASSERT_TRUE(rb_mag_qmc5883l.probe(&fake_mag_bus));
    TEST_ASSERT_EQUAL_INT(0, fake_mag_bus_write_count());
    TEST_ASSERT_EQUAL_HEX8(0x0D, rb_mag_qmc5883l.addr);
}

static void test_qmc5883l_init_and_read(void)
{
    add_qmcl();
    rb_mag_state_t st;
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, rb_mag_qmc5883l.init(&fake_mag_bus, &st));
    TEST_ASSERT_EQUAL_INT(3, fake_mag_bus_write_count());
    expect_write(0, QMCL, 0x0A, 0x80); /* soft reset */
    expect_write(1, QMCL, 0x0B, 0x01); /* SET/RESET period */
    expect_write(2, QMCL, 0x09, 0x1D); /* OSR 512, 8 G, 50 Hz, continuous */
    TEST_ASSERT_EQUAL_UINT32(5, fake_mag_bus_delay_total_ms());

    float ut[3];
    TEST_ASSERT_EQUAL_INT(RB_MAG_NO_DATA, rb_mag_qmc5883l.read(&fake_mag_bus, &st, ut));
    /* 3000 LSB/G at 8 G: +3000, -3000, 1500 counts = +100, -100, +50 uT. Little-endian, signed */
    set_le16(QMCL, 0x00, 3000);
    set_le16(QMCL, 0x02, (uint16_t)-3000);
    set_le16(QMCL, 0x04, 1500);
    fake_mag_bus_set_reg(QMCL, 0x06, 0x01);
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, rb_mag_qmc5883l.read(&fake_mag_bus, &st, ut));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 100.0f, ut[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -100.0f, ut[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 50.0f, ut[2]);
    /* Nothing new: the last sample again */
    fake_mag_bus_set_reg(QMCL, 0x06, 0x00);
    set_le16(QMCL, 0x00, 0);
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, rb_mag_qmc5883l.read(&fake_mag_bus, &st, ut));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 100.0f, ut[0]);
    /* Overflow */
    fake_mag_bus_set_reg(QMCL, 0x06, 0x03);
    TEST_ASSERT_EQUAL_INT(RB_MAG_ERR_OVERFLOW, rb_mag_qmc5883l.read(&fake_mag_bus, &st, ut));
}

static void test_hmc5883l_probe_reads_only_and_checks_h43(void)
{
    TEST_ASSERT_FALSE(rb_mag_hmc5883l.probe(&fake_mag_bus));
    fake_mag_bus_add(HMC);
    TEST_ASSERT_FALSE(rb_mag_hmc5883l.probe(&fake_mag_bus));
    fake_mag_bus_set_reg(HMC, 0x0A, 'H');
    fake_mag_bus_set_reg(HMC, 0x0B, '4');
    TEST_ASSERT_FALSE(rb_mag_hmc5883l.probe(&fake_mag_bus));
    fake_mag_bus_set_reg(HMC, 0x0C, '3');
    TEST_ASSERT_TRUE(rb_mag_hmc5883l.probe(&fake_mag_bus));
    TEST_ASSERT_EQUAL_INT(0, fake_mag_bus_write_count());
    TEST_ASSERT_EQUAL_HEX8(0x1E, rb_mag_hmc5883l.addr);
}

static void test_hmc5883l_init_and_read_xzy_big_endian(void)
{
    add_hmc();
    rb_mag_state_t st;
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, rb_mag_hmc5883l.init(&fake_mag_bus, &st));
    TEST_ASSERT_EQUAL_INT(3, fake_mag_bus_write_count());
    expect_write(0, HMC, 0x00, 0x74); /* 8-sample average, 30 Hz, normal */
    expect_write(1, HMC, 0x01, 0x20); /* +/-1.3 G, 1090 LSB/G */
    expect_write(2, HMC, 0x02, 0x00); /* continuous */

    float ut[3];
    TEST_ASSERT_EQUAL_INT(RB_MAG_NO_DATA, rb_mag_hmc5883l.read(&fake_mag_bus, &st, ut));
    /* The registers run X, Z, Y, big-endian: 1090 = 100 uT */
    set_be16(HMC, 0x03, 1090);           /* X */
    set_be16(HMC, 0x05, 545);            /* Z */
    set_be16(HMC, 0x07, (uint16_t)-1090); /* Y */
    fake_mag_bus_set_reg(HMC, 0x09, 0x01);
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, rb_mag_hmc5883l.read(&fake_mag_bus, &st, ut));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 100.0f, ut[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -100.0f, ut[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 50.0f, ut[2]);
    /* Not ready: the last sample again */
    fake_mag_bus_set_reg(HMC, 0x09, 0x00);
    set_be16(HMC, 0x03, 0);
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, rb_mag_hmc5883l.read(&fake_mag_bus, &st, ut));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 100.0f, ut[0]);
    /* A saturated axis reads -4096, on any of the three */
    fake_mag_bus_set_reg(HMC, 0x09, 0x01);
    set_be16(HMC, 0x05, (uint16_t)-4096);
    TEST_ASSERT_EQUAL_INT(RB_MAG_ERR_OVERFLOW, rb_mag_hmc5883l.read(&fake_mag_bus, &st, ut));
}

/* An HMC5883L in the fake bus: a write of 1 to the mode register makes a
 * single measurement of the field below plus the CRA bias, at the CRB gain.
 * zDead: Z reads 64 counts whatever the field, as the bench chip did. */
static float simHmcField[3] = {0.25f, -0.17f, 0.45f}; /* gauss, chip X Y Z */
static bool simHmcZDead;
static int simHmcMeasurements;

static void sim_hmc_write(uint8_t addr, uint8_t reg, uint8_t value)
{
    if (addr != HMC || reg != 0x02 || value != 0x01)
        return;
    simHmcMeasurements++;
    static const float lsbPerGauss[8] = {1370, 1090, 820, 660, 440, 390, 330, 230};
    uint8_t cra = fake_mag_bus_reg(HMC, 0x00);
    float gain = lsbPerGauss[fake_mag_bus_reg(HMC, 0x01) >> 5];
    float bias = (cra & 0x03) == 1 ? 1.1f : (cra & 0x03) == 2 ? -1.1f : 0.0f;
    int16_t c[3];
    for (int k = 0; k < 3; k++)
        c[k] = (int16_t)lroundf((simHmcField[k] + bias) * gain);
    if (simHmcZDead)
        c[2] = 64;
    set_be16(HMC, 0x03, (uint16_t)c[0]);
    set_be16(HMC, 0x05, (uint16_t)c[2]);
    set_be16(HMC, 0x07, (uint16_t)c[1]);
    fake_mag_bus_set_reg(HMC, 0x09, 0x01);
}

/* Datasheet self test at gain 5, positive and negative bias, single
 * measurements: every axis must answer 243..575 counts. */
static void test_hmc5883l_self_test(void)
{
    add_hmc();
    fake_mag_bus_on_write(sim_hmc_write);
    simHmcZDead = false;
    simHmcMeasurements = 0;
    rb_mag_state_t st;
    rb_mag_self_test_t t;
    TEST_ASSERT_NOT_NULL(rb_mag_hmc5883l.self_test);
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, rb_mag_hmc5883l.self_test(&fake_mag_bus, &st, &t));
    TEST_ASSERT_TRUE(t.pass);
    /* 1.1 G at 390 LSB/G; the earth's field cancels */
    for (int k = 0; k < 3; k++)
        TEST_ASSERT_INT_WITHIN(1, 429, t.counts[k]);
    TEST_ASSERT_INT_WITHIN(1, (int)lroundf((0.25f + 1.1f) * 390), t.pos[0]);
    TEST_ASSERT_INT_WITHIN(1, (int)lroundf((0.25f - 1.1f) * 390), t.neg[0]);
    TEST_ASSERT_EQUAL_INT16(243, t.lo[2]);
    TEST_ASSERT_EQUAL_INT16(575, t.hi[2]);
    /* Two samples per bias, the first discarded */
    TEST_ASSERT_EQUAL_INT(4, simHmcMeasurements);
    /* Gain, then per bias: CRA, single, single */
    expect_write(0, HMC, 0x01, 0xA0);
    expect_write(1, HMC, 0x00, 0x71);
    expect_write(2, HMC, 0x02, 0x01);
    expect_write(3, HMC, 0x02, 0x01);
    expect_write(4, HMC, 0x00, 0x72);
    expect_write(5, HMC, 0x02, 0x01);
    expect_write(6, HMC, 0x02, 0x01);
    /* Normal measurement again */
    TEST_ASSERT_EQUAL_INT(10, fake_mag_bus_write_count());
    expect_write(7, HMC, 0x00, 0x74);
    expect_write(8, HMC, 0x01, 0x20);
    expect_write(9, HMC, 0x02, 0x00);

    /* A strong field on one axis (a magnet near the chip) still passes: it cancels */
    simHmcField[0] = 0.9f;
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, rb_mag_hmc5883l.self_test(&fake_mag_bus, &st, &t));
    TEST_ASSERT_TRUE(t.pass);
    simHmcField[0] = 0.25f;

    /* The bench chip: Z does not answer */
    simHmcZDead = true;
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, rb_mag_hmc5883l.self_test(&fake_mag_bus, &st, &t));
    TEST_ASSERT_FALSE(t.pass);
    TEST_ASSERT_EQUAL_INT16(0, t.counts[2]);
    TEST_ASSERT_INT_WITHIN(1, 429, t.counts[0]);
    simHmcZDead = false;

    /* A chip that never measures again (the first version's failure: the
     * latched sample read as if biased) fails rather than passing on stale data */
    fake_mag_bus_on_write(NULL);
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, rb_mag_hmc5883l.self_test(&fake_mag_bus, &st, &t));
    TEST_ASSERT_FALSE(t.pass);

    /* No sample ever: an error, a bounded wait, and still restored */
    fake_mag_bus_set_reg(HMC, 0x09, 0x00);
    int before = fake_mag_bus_write_count();
    uint32_t delayBefore = fake_mag_bus_delay_total_ms();
    TEST_ASSERT_EQUAL_INT(RB_MAG_NO_DATA, rb_mag_hmc5883l.self_test(&fake_mag_bus, &st, &t));
    TEST_ASSERT_FALSE(t.pass);
    TEST_ASSERT_TRUE(fake_mag_bus_delay_total_ms() - delayBefore <= 200);
    expect_write(fake_mag_bus_write_count() - 3, HMC, 0x00, 0x74);
    TEST_ASSERT_TRUE(fake_mag_bus_write_count() > before);

    TEST_ASSERT_NULL(rb_mag_qmc5883p.self_test);
    TEST_ASSERT_NULL(rb_mag_qmc5883l.self_test);
    TEST_ASSERT_NULL(rb_mag_mmc5883ma.self_test);
}

/* ---- AK8963 behind an MPU-9250 (GY-91) ---------------------------------- */
#define AK 0x0C
static uint8_t simMpuAddr;
/* The MPU's bypass switch: the AK8963 appears on the bus once it is set */
static void sim_mpu_write(uint8_t addr, uint8_t reg, uint8_t value)
{
    if (addr == simMpuAddr && reg == 0x37 && (value & 0x02))
    {
        fake_mag_bus_add(AK);
        fake_mag_bus_set_reg(AK, 0x00, 0x48);
        fake_mag_bus_set_reg(AK, 0x10, 128); /* ASA: adj 1 */
        fake_mag_bus_set_reg(AK, 0x11, 176); /* 1.1875 */
        fake_mag_bus_set_reg(AK, 0x12, 64);  /* 0.75 */
    }
}

static void add_mpu(uint8_t addr, uint8_t whoAmI)
{
    simMpuAddr = addr;
    fake_mag_bus_add(addr);
    fake_mag_bus_set_reg(addr, 0x75, whoAmI);
    fake_mag_bus_on_write(sim_mpu_write);
}

static void test_ak8963_probe_opens_the_bypass_of_an_mpu9250_only(void)
{
    /* Nothing on the bus */
    TEST_ASSERT_FALSE(rb_mag_ak8963.probe(&fake_mag_bus));
    TEST_ASSERT_EQUAL_INT(0, fake_mag_bus_write_count());
    /* An MPU-6500 (most "GY-91"): no magnetometer, and never written to */
    add_mpu(0x68, 0x70);
    TEST_ASSERT_FALSE(rb_mag_ak8963.probe(&fake_mag_bus));
    TEST_ASSERT_EQUAL_INT(0, fake_mag_bus_write_count());
    /* Something else at 0x68 (a DS3231 RTC, say): not written to either */
    fake_mag_bus_set_reg(0x68, 0x75, 0x00);
    TEST_ASSERT_FALSE(rb_mag_ak8963.probe(&fake_mag_bus));
    TEST_ASSERT_EQUAL_INT(0, fake_mag_bus_write_count());
    fake_mag_bus_remove(0x68);

    /* An MPU-9250 at 0x69 (AD0 high): bypass, then the AK8963 answers */
    add_mpu(0x69, 0x71);
    TEST_ASSERT_TRUE(rb_mag_ak8963.probe(&fake_mag_bus));
    TEST_ASSERT_EQUAL_INT(4, fake_mag_bus_write_count());
    expect_write(0, 0x69, 0x6B, 0x01); /* awake */
    expect_write(1, 0x69, 0x6C, 0x3F); /* accel and gyro off: RB does not read them */
    expect_write(2, 0x69, 0x6A, 0x00); /* its I2C master off */
    expect_write(3, 0x69, 0x37, 0x02); /* bypass */
    TEST_ASSERT_EQUAL_HEX8(0x0C, rb_mag_ak8963.addr);
    /* Next time it is already visible: no writes */
    TEST_ASSERT_TRUE(rb_mag_ak8963.probe(&fake_mag_bus));
    TEST_ASSERT_EQUAL_INT(4, fake_mag_bus_write_count());
}

static void test_ak8963_init_read_with_sensitivity_adjustment(void)
{
    add_mpu(0x68, 0x73); /* MPU-9255 */
    TEST_ASSERT_TRUE(rb_mag_ak8963.probe(&fake_mag_bus));
    int w0 = fake_mag_bus_write_count();
    rb_mag_state_t st;
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, rb_mag_ak8963.init(&fake_mag_bus, &st));
    /* power down, fuse ROM, power down, 16-bit continuous 100 Hz */
    TEST_ASSERT_EQUAL_INT(w0 + 4, fake_mag_bus_write_count());
    expect_write(w0 + 0, AK, 0x0A, 0x00);
    expect_write(w0 + 1, AK, 0x0A, 0x0F);
    expect_write(w0 + 2, AK, 0x0A, 0x00);
    expect_write(w0 + 3, AK, 0x0A, 0x16);

    float ut[3];
    TEST_ASSERT_EQUAL_INT(RB_MAG_NO_DATA, rb_mag_ak8963.read(&fake_mag_bus, &st, ut));
    set_le16(AK, 0x03, 1000);
    set_le16(AK, 0x05, (uint16_t)-1000);
    set_le16(AK, 0x07, 500);
    fake_mag_bus_set_reg(AK, 0x02, 0x01);
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, rb_mag_ak8963.read(&fake_mag_bus, &st, ut));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 150.0f, ut[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -178.125f, ut[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 56.25f, ut[2]);
    /* No new sample: the last one again */
    fake_mag_bus_set_reg(AK, 0x02, 0x00);
    set_le16(AK, 0x03, 0);
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, rb_mag_ak8963.read(&fake_mag_bus, &st, ut));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 150.0f, ut[0]);
    /* Magnetic overflow (ST2 HOFL) */
    fake_mag_bus_set_reg(AK, 0x02, 0x01);
    fake_mag_bus_set_reg(AK, 0x09, 0x08);
    TEST_ASSERT_EQUAL_INT(RB_MAG_ERR_OVERFLOW, rb_mag_ak8963.read(&fake_mag_bus, &st, ut));
}

static void test_ak8963_self_test(void)
{
    add_mpu(0x68, 0x71);
    TEST_ASSERT_TRUE(rb_mag_ak8963.probe(&fake_mag_bus));
    rb_mag_state_t st;
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, rb_mag_ak8963.init(&fake_mag_bus, &st));
    /* The self-test field, as a good chip reports it */
    set_le16(AK, 0x03, 50);
    set_le16(AK, 0x05, (uint16_t)-40);
    set_le16(AK, 0x07, (uint16_t)-2000);
    fake_mag_bus_set_reg(AK, 0x02, 0x01);
    int w0 = fake_mag_bus_write_count();
    rb_mag_self_test_t t;
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, rb_mag_ak8963.self_test(&fake_mag_bus, &st, &t));
    TEST_ASSERT_TRUE(t.pass);
    TEST_ASSERT_EQUAL_INT16(50, t.counts[0]);
    TEST_ASSERT_EQUAL_INT16(-47, t.counts[1]); /* -40 x 1.1875 */
    TEST_ASSERT_EQUAL_INT16(-1500, t.counts[2]); /* -2000 x 0.75 */
    TEST_ASSERT_EQUAL_INT16(-200, t.lo[0]);
    TEST_ASSERT_EQUAL_INT16(-3200, t.lo[2]);
    TEST_ASSERT_EQUAL_INT16(-800, t.hi[2]);
    expect_write(w0 + 0, AK, 0x0A, 0x00); /* power down */
    expect_write(w0 + 1, AK, 0x0C, 0x40); /* SELF */
    expect_write(w0 + 2, AK, 0x0A, 0x18); /* self-test mode */
    expect_write(w0 + 3, AK, 0x0C, 0x00); /* SELF off */
    /* ... and back to continuous measurement */
    const fake_mag_write_t *last = fake_mag_bus_write_log(fake_mag_bus_write_count() - 1);
    TEST_ASSERT_EQUAL_HEX8(0x0A, last->reg);
    TEST_ASSERT_EQUAL_HEX8(0x16, last->value);

    /* A dead Z: no answer to the self-test field */
    set_le16(AK, 0x07, (uint16_t)-10);
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, rb_mag_ak8963.self_test(&fake_mag_bus, &st, &t));
    TEST_ASSERT_FALSE(t.pass);
}

static void test_registry_finds_the_ak8963_of_a_gy91(void)
{
    add_mpu(0x68, 0x71);
    rb_mag_registry_t reg;
    RB_MagRegistry_Init(&reg);
    TEST_ASSERT_TRUE(RB_MagRegistry_Probe(&reg, &fake_mag_bus, 0));
    TEST_ASSERT_EQUAL_STRING("AK8963", reg.driver->name);
    TEST_ASSERT_TRUE(reg.detectedAtBoot);
}

static void test_registry_finds_every_gy85_revision(void)
{
    /* Each GY-85 carries the ITG-3205 (0x68) and the ADXL345 (0x53), plus one
     * magnetometer. The registry must pick the magnetometer and never write to
     * the other two. */
    struct
    {
        void (*add)(void);
        const rb_mag_driver_t *expect;
    } boards[] = {
        {add_hmc, &rb_mag_hmc5883l},
        {add_qmcl, &rb_mag_qmc5883l},
    };
    for (unsigned i = 0; i < sizeof(boards) / sizeof(boards[0]); i++)
    {
        fake_mag_bus_reset();
        fake_mag_bus_add(0x68);
        fake_mag_bus_set_reg(0x68, 0x00, 0x69); /* ITG-3205 WHO_AM_I */
        fake_mag_bus_add(0x53);
        fake_mag_bus_set_reg(0x53, 0x00, 0xE5); /* ADXL345 DEVID */
        boards[i].add();
        rb_mag_registry_t reg;
        RB_MagRegistry_Init(&reg);
        TEST_ASSERT_TRUE(RB_MagRegistry_Probe(&reg, &fake_mag_bus, 0));
        TEST_ASSERT_EQUAL_PTR(boards[i].expect, reg.driver);
        for (int w = 0; w < fake_mag_bus_write_count(); w++)
            TEST_ASSERT_EQUAL_HEX8(boards[i].expect->addr, fake_mag_bus_write_log(w)->addr);
    }
}

static void add_qmc_with_sample(void)
{
    fake_mag_bus_add(QMC);
    fake_mag_bus_set_reg(QMC, 0x00, 0x80);
    set_le16(QMC, 0x01, 1000);
    set_le16(QMC, 0x03, 500);
    set_le16(QMC, 0x05, (uint16_t)-1500);
    fake_mag_bus_set_reg(QMC, 0x09, 0x01);
}

static void test_registry_probe_order_and_no_chip(void)
{
    rb_mag_registry_t reg;
    RB_MagRegistry_Init(&reg);
    TEST_ASSERT_FALSE(RB_MagRegistry_Probe(&reg, &fake_mag_bus, 0));
    TEST_ASSERT_FALSE(reg.detectedAtBoot);
    TEST_ASSERT_NULL(reg.driver);

    add_qmc_with_sample();
    RB_MagRegistry_Init(&reg);
    TEST_ASSERT_TRUE(RB_MagRegistry_Probe(&reg, &fake_mag_bus, 0));
    TEST_ASSERT_EQUAL_PTR(&rb_mag_qmc5883p, reg.driver);
    TEST_ASSERT_TRUE(reg.detectedAtBoot);

    fake_mag_bus_add(MMC);
    fake_mag_bus_set_reg(MMC, 0x2F, 0x0C);
    RB_MagRegistry_Init(&reg);
    TEST_ASSERT_TRUE(RB_MagRegistry_Probe(&reg, &fake_mag_bus, 0));
    TEST_ASSERT_EQUAL_STRING("MMC5883MA", reg.driver->name);
}

static void test_registry_gives_up_a_dead_chip_and_finds_it_again(void)
{
    add_qmc_with_sample();
    rb_mag_registry_t reg;
    RB_MagRegistry_Init(&reg);
    TEST_ASSERT_TRUE(RB_MagRegistry_Probe(&reg, &fake_mag_bus, 0));
    float ut[3];
    uint32_t now = 0;
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, RB_MagRegistry_Poll(&reg, &fake_mag_bus, now, ut));

    /* The chip stops answering: each poll costs one failed transfer, and after
     * RB_MAG_MAX_FAILURES the chip is given up */
    fake_mag_bus_fail(QMC, true);
    for (int i = 0; i < RB_MAG_MAX_FAILURES; i++)
    {
        now += 50;
        int t = fake_mag_bus_transfers();
        TEST_ASSERT_EQUAL_INT(RB_MAG_ERR_BUS, RB_MagRegistry_Poll(&reg, &fake_mag_bus, now, ut));
        TEST_ASSERT_EQUAL_INT(t + 1, fake_mag_bus_transfers());
    }
    TEST_ASSERT_FALSE(reg.online);
    TEST_ASSERT_EQUAL_UINT32(1, reg.lostCount);
    TEST_ASSERT_EQUAL_UINT32(RB_MAG_MAX_FAILURES, reg.readErrors);

    /* Given up: no transfer at all until the re-probe is due */
    int t = fake_mag_bus_transfers();
    for (uint32_t ms = 50; ms < RB_MAG_REPROBE_MS; ms += 50)
        TEST_ASSERT_EQUAL_INT(RB_MAG_ERR_OFFLINE, RB_MagRegistry_Poll(&reg, &fake_mag_bus, now + ms, ut));
    TEST_ASSERT_EQUAL_INT(t, fake_mag_bus_transfers());

    /* Re-probe while still dead: one ID read per driver, and the AK8963 two more
     * (the WHO_AM_I of an MPU at 0x68 and 0x69, which nobody answers) */
    now += RB_MAG_REPROBE_MS;
    uint8_t drivers;
    RB_MagRegistry_Drivers(&drivers);
    TEST_ASSERT_EQUAL_INT(RB_MAG_ERR_OFFLINE, RB_MagRegistry_Poll(&reg, &fake_mag_bus, now, ut));
    TEST_ASSERT_EQUAL_INT(t + drivers + 2, fake_mag_bus_transfers());

    /* Back: found at the next re-probe, and reading */
    fake_mag_bus_fail(QMC, false);
    now += RB_MAG_REPROBE_MS;
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, RB_MagRegistry_Poll(&reg, &fake_mag_bus, now, ut));
    TEST_ASSERT_TRUE(reg.online);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 1000 * 100.0f / 3750.0f, ut[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -1500 * 100.0f / 3750.0f, ut[2]);
}

static void test_registry_finds_a_chip_plugged_in_later(void)
{
    rb_mag_registry_t reg;
    RB_MagRegistry_Init(&reg);
    TEST_ASSERT_FALSE(RB_MagRegistry_Probe(&reg, &fake_mag_bus, 0));
    float ut[3];
    add_qmc_with_sample();
    TEST_ASSERT_EQUAL_INT(RB_MAG_ERR_OFFLINE, RB_MagRegistry_Poll(&reg, &fake_mag_bus, 1000, ut));
    TEST_ASSERT_EQUAL_INT(RB_MAG_OK, RB_MagRegistry_Poll(&reg, &fake_mag_bus, RB_MAG_REPROBE_MS, ut));
    TEST_ASSERT_FALSE_MESSAGE(reg.detectedAtBoot, "the default source stays what it was at boot");
}

int main(void)
{
    UNITY_BEGIN();
    /* algorithm */
    RUN_TEST(test_golden_leg1);
    RUN_TEST(test_golden_leg2);
    RUN_TEST(test_golden_flight_20261128);
    RUN_TEST(test_cardinal_headings_east_is_90);
    RUN_TEST(test_tilt_compensation_holds_heading_in_bank_and_pitch);
    RUN_TEST(test_mountings_are_24_rotations_and_their_24_mirrors);
    RUN_TEST(test_angles_and_smoothing_wrap_the_short_way);
    RUN_TEST(test_align_to_gps_sets_the_offset);
    /* in-flight calibration */
    RUN_TEST(test_fit_recovers_the_calibration_from_two_turns);
    RUN_TEST(test_fit_without_pitch_changes_still_within_a_few_degrees);
    RUN_TEST(test_fit_shifts_with_a_hard_iron_offset);
    RUN_TEST(test_fit_on_real_flight_keeps_cruise_against_track);
    RUN_TEST(test_fit_rejects_cruise_only_data);
    RUN_TEST(test_fit_rejects_a_noisy_collection);
    RUN_TEST(test_collector_refuses_ground_and_needs_both_turns);
    RUN_TEST(test_level_calibration_finds_the_mounting_without_a_vertical_axis);
    RUN_TEST(test_level_calibration_dip_error_matters_only_banked);
    RUN_TEST(test_level_calibration_refuses_what_it_cannot_use);
    RUN_TEST(test_level_calibration_through_the_compass);
    RUN_TEST(test_body_field_is_published_with_the_heading);
    RUN_TEST(test_collector_is_not_filled_by_chip_noise);
    RUN_TEST(test_swing_finds_every_mounting_and_the_offset);
    RUN_TEST(test_swing_finds_a_turned_chip_and_the_centre);
    RUN_TEST(test_swing_refuses_what_it_cannot_use);
    RUN_TEST(test_aircraft_turn_nosewheel_and_tailwheel);
    RUN_TEST(test_aircraft_turn_dip_error);
    RUN_TEST(test_aircraft_turn_then_swing_on_a_tailwheel);
    RUN_TEST(test_aircraft_turn_refuses_what_it_cannot_use);
    RUN_TEST(test_collector_names_a_dead_axis_bench_hmc5883l);
    RUN_TEST(test_collector_still_axis_limit_against_simulated_turns);
    /* gate */
    RUN_TEST(test_gate_frozen_vector_goes_invalid_after_40_reads);
    RUN_TEST(test_gate_stuck_axis_goes_invalid_after_60_samples);
    RUN_TEST(test_gate_spike_holds_the_heading_then_times_out);
    RUN_TEST(test_jump_check_lets_real_turns_and_changes_through);
    RUN_TEST(test_clean_flights_replay_without_drops);
    RUN_TEST(test_not_calibrated_is_never_valid);
    RUN_TEST(test_gate_rejects_the_20261128_i2c_spikes);
    /* TRK screen */
    RUN_TEST(test_heading_source_default_and_restore);
    RUN_TEST(test_heading_source_centre_tap_cycles);
    RUN_TEST(test_heading_source_without_gps);
    RUN_TEST(test_heading_source_shows_dashes_and_the_reason);
    RUN_TEST(test_heading_source_entering_gyro_does_not_jump);
    RUN_TEST(test_heading_source_gyro_continues_from_mag_when_trk_had_nothing);
    RUN_TEST(test_heading_source_north_south_only_in_gyro);
    RUN_TEST(test_heading_source_trk_keeps_the_gyro_aligned);
    RUN_TEST(test_heading_source_choice_round_trips_through_nvs);
    RUN_TEST(test_heading_source_mag_from_the_master);
    RUN_TEST(test_heading_source_own_chip_comes_before_the_master);
    RUN_TEST(test_heading_source_mag_by_default_when_it_arrives);
    RUN_TEST(test_heading_source_mag_by_default_after_calibration);
    RUN_TEST(test_heading_source_pilot_choice_is_kept_when_mag_arrives);
    RUN_TEST(test_compass_settings_round_trip_through_nvs);
    RUN_TEST(test_compass_filter_setting);
    RUN_TEST(test_heading_source_inop);
    RUN_TEST(test_gyro_heading_is_lost_with_the_attitude);
    RUN_TEST(test_gyro_heading_lost_while_another_page_was_open);
    RUN_TEST(test_gyro_heading_aligned_by_touch);
    RUN_TEST(test_gyro_heading_aligned_by_the_track_and_by_mag);
    RUN_TEST(test_gyro_heading_is_not_aligned_by_an_old_value);
    RUN_TEST(test_gyro_chosen_while_the_attitude_is_out);
    RUN_TEST(test_mag_and_track_without_the_attitude);
    RUN_TEST(test_gyro_heading_at_power_on);
    /* drivers */
    RUN_TEST(test_qmc5883p_probe_reads_only_and_checks_the_id);
    RUN_TEST(test_qmc5883p_init_and_read);
    RUN_TEST(test_mmc5883ma_probe_and_init);
    RUN_TEST(test_mmc5883ma_read_scaling_and_set_pulse);
    RUN_TEST(test_qmc5883l_probe_needs_both_registers_and_never_writes);
    RUN_TEST(test_qmc5883l_init_and_read);
    RUN_TEST(test_hmc5883l_probe_reads_only_and_checks_h43);
    RUN_TEST(test_hmc5883l_init_and_read_xzy_big_endian);
    RUN_TEST(test_hmc5883l_self_test);
    RUN_TEST(test_ak8963_probe_opens_the_bypass_of_an_mpu9250_only);
    RUN_TEST(test_ak8963_init_read_with_sensitivity_adjustment);
    RUN_TEST(test_ak8963_self_test);
    RUN_TEST(test_registry_finds_the_ak8963_of_a_gy91);
    RUN_TEST(test_registry_finds_every_gy85_revision);
    RUN_TEST(test_registry_probe_order_and_no_chip);
    RUN_TEST(test_registry_gives_up_a_dead_chip_and_finds_it_again);
    RUN_TEST(test_registry_finds_a_chip_plugged_in_later);
    return UNITY_END();
}
