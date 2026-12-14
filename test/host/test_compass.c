/*
 * RB-02 compass: the core (RB02_Compass.c), the TRK screen's heading source
 * (RB02_HeadingSource.c), NVS persistence (RB02_CompassStore.c) and the
 * magnetometer drivers and registry (main/Magnetometer/) on a scripted bus.
 *
 * Fixtures: three RB-01 flights of I-RVDX (QMC5883P on a GY-85, chip frame,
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

/* I-RVDX calibration "A" (plan section 5): envelope X [-487, 349], Y [-310, 683],
 * Z [-637, 377] mG, offset -4 deg, chip -> body FRD = diag(1, -1, -1) R */
static const float envMin[3] = {-487, -310, -637};
static const float envMax[3] = {349, 683, 377};
static const float rvdxR[3][3] = {
    {0.048448f, -0.955330f, 0.291543f},
    {0.997775f, 0.032908f, -0.057976f},
    {0.045792f, 0.293704f, 0.954799f},
};
#define RVDX_OFFSET (-4.0f)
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

/* The I-RVDX field in uT, for synthetic flights */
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
        float h = RB02_Compass_HeadingFromRaw(&cal, m, RVDX_OFFSET, rows[i].pitch, rows[i].roll, rows[i].m);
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

static void test_mountings_are_24_distinct_rotations(void)
{
    float m0[3][3];
    RB02_Compass_MountMatrix(0, m0);
    for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++)
            TEST_ASSERT_EQUAL_FLOAT(r == c ? 1.0f : 0.0f, m0[r][c]);
    TEST_ASSERT_EQUAL_STRING("X FWD Z DOWN", RB02_Compass_MountName(0));

    float all[RB02_COMPASS_MOUNTINGS][3][3];
    for (int i = 0; i < RB02_COMPASS_MOUNTINGS; i++)
    {
        float (*m)[3] = all[i];
        RB02_Compass_MountMatrix((uint8_t)i, m);
        /* orthonormal, determinant +1: a rotation, never a mirror */
        for (int a = 0; a < 3; a++)
            for (int b = 0; b < 3; b++)
            {
                float dot = m[0][a] * m[0][b] + m[1][a] * m[1][b] + m[2][a] * m[2][b];
                TEST_ASSERT_EQUAL_FLOAT(a == b ? 1.0f : 0.0f, dot);
            }
        float det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
                    m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
        TEST_ASSERT_EQUAL_FLOAT(1.0f, det);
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
     * pitch, on the I-RVDX field with QMC5883P-like noise */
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
        float h = RB02_Compass_HeadingFromRaw(cal, m, RVDX_OFFSET, rows[i].pitch, rows[i].roll, raw);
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
     * I-RVDX calibration gives on the same rows. The track comparison includes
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
        printf("leg2 cruise (%d rows): fit on leg1 %.1f +- %.1f, I-RVDX cal %.1f +- %.1f (plan: -0.4 +- 5.2); "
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
        c.headingOffset = RVDX_OFFSET;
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
 * 2026-11-28, 12:10-12:13:25Z: I2C corruption on I-RVDX, one-second heading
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
    dirty.headingOffset = ref.headingOffset = RVDX_OFFSET;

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
                float h = RB02_Compass_HeadingFromRaw(&cal, m, RVDX_OFFSET, pitch, roll, bad);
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

    /* A blob of another layout is not trusted */
    s.version = 99;
    nvs_handle_t h;
    TEST_ASSERT_EQUAL_INT(ESP_OK, nvs_open("storage", NVS_READWRITE, &h));
    TEST_ASSERT_EQUAL_INT(ESP_OK, nvs_set_blob(h, RB02_COMPASS_NVS_KEY, &s, sizeof(s)));
    TEST_ASSERT_FALSE(RB02_CompassStore_Load(&back));
    TEST_ASSERT_FALSE(back.cal.valid);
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

    /* Re-probe while still dead: one ID read per driver */
    now += RB_MAG_REPROBE_MS;
    uint8_t drivers;
    RB_MagRegistry_Drivers(&drivers);
    TEST_ASSERT_EQUAL_INT(RB_MAG_ERR_OFFLINE, RB_MagRegistry_Poll(&reg, &fake_mag_bus, now, ut));
    TEST_ASSERT_EQUAL_INT(t + drivers, fake_mag_bus_transfers());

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
    RUN_TEST(test_mountings_are_24_distinct_rotations);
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
    /* drivers */
    RUN_TEST(test_qmc5883p_probe_reads_only_and_checks_the_id);
    RUN_TEST(test_qmc5883p_init_and_read);
    RUN_TEST(test_mmc5883ma_probe_and_init);
    RUN_TEST(test_mmc5883ma_read_scaling_and_set_pulse);
    RUN_TEST(test_qmc5883l_probe_needs_both_registers_and_never_writes);
    RUN_TEST(test_qmc5883l_init_and_read);
    RUN_TEST(test_hmc5883l_probe_reads_only_and_checks_h43);
    RUN_TEST(test_hmc5883l_init_and_read_xzy_big_endian);
    RUN_TEST(test_registry_finds_every_gy85_revision);
    RUN_TEST(test_registry_probe_order_and_no_chip);
    RUN_TEST(test_registry_gives_up_a_dead_chip_and_finds_it_again);
    RUN_TEST(test_registry_finds_a_chip_plugged_in_later);
    return UNITY_END();
}
