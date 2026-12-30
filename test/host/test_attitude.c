/*
 * Attitude pipeline: main/RB/RB02_AttitudeMath.c, and main/QMI8658/QMI8658.c
 * driven through a fake sensor on the I2C bus (sim/fake_qmi8658.c), with the
 * real main/RB/madgwick.c.
 *
 * The 2026-12-12 flight (roastbeef docs/tech-debt/flight-20261212/04) found:
 *  - the Euler angles came out heading, roll, pitch: roll stopped at 90 and
 *    inverted flight was sent as pitch beyond 90, which the RB-01 rejected;
 *  - the boot calibration, taken while taxiing, left an 8 deg/s yaw-axis bias;
 *    in a bank it tilted the estimate by up to 60 deg;
 *  - the accelerometer was trusted most at 0 g, and the GPS lateral
 *    acceleration was taken off the lateral axis also in a 60 deg bank;
 *  - the gyro low pass fed back the panel-aligned value.
 * The fixtures are windows of that flight's $RBATT stream (tools/extract_rbatt.py).
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "unity.h"
#include "host_stubs.h"
#include "fixture_lines.h"
#include "fake_qmi8658.h"
#include "madgwick.h"
#include "QMI8658.h"
#include "RB02_AttitudeMath.h"
#include "RB02_DriverFactory.h"

/* ---- Firmware globals: RB02_DriverFactory.c and RB02.c in the firmware ---- */
IMUdata Accel, Gyro, AccelFiltered, GyroFiltered, AccelFilteredWithoutPanelAlignment, AccelFilteredMax,
    GyroFilteredWithoutPanelAlignment, GyroBias, PanelAlignment;
float AttitudeBalanceAlpha = 1.0f / 250.0f;
float AttitudeBalanceAlphaAerobatics = 1.0f / 250.0f;
float GFactor, GFactorMax, GFactorMin;
float AttitudePitch, AttitudeRoll, AttitudeYaw, AttitudeYawDegreePerSecond;
float FilterMoltiplier, FilterMoltiplierOutput, FilterMoltiplierGyro;
float GPSLateralYAcceleration, GPSAccelerationForAttitudeCompensation;
uint8_t GFactorDirty;
uint32_t SDCard_Size;
datetime_t datetime;
uint8_t EnableAttitudeMadgwick = 1;
int64_t GPSLastSpeedKmhReceivedTick;
float GPSLastTrack;
uint8_t DriverLoopMilliseconds = 40;

extern float q0, q1, q2, q3;
extern float accelScales, gyroScales;
void PanelAlignmentMatrixApply(IMUdata aS, IMUdata *aB_out, IMUdata ref);

#define D2R ((float)M_PI / 180.0f)
#define R2D (180.0f / (float)M_PI)
#define FIXTURE(name) RB_TEST_DIR "/fixtures/" name

static int verbose(void)
{
    const char *v = getenv("RB_TEST_VERBOSE");
    return v != NULL && v[0] == '1';
}

/* ---- Quaternion helpers (the tests' own) ---------------------------------- */
typedef struct { float w, x, y, z; } quat_t;

static quat_t qmul(quat_t a, quat_t b)
{
    return (quat_t){a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
                    a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                    a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
                    a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

static quat_t qaxis(float ax, float ay, float az, float deg)
{
    float h = deg * D2R / 2;
    return (quat_t){cosf(h), ax * sinf(h), ay * sinf(h), az * sinf(h)};
}

/* Aviation attitude: heading about up, then pitch about the right wing, then
 * roll about the nose (x right, y nose, z up) */
static quat_t from_aviation(float pitch, float roll, float yaw)
{
    return qmul(qmul(qaxis(0, 0, 1, yaw), qaxis(1, 0, 0, pitch)), qaxis(0, 1, 0, roll));
}

/* The angles as sent until 1.7.3: heading, then roll about the nose, then
 * pitch about the right wing */
static quat_t from_old_order(float pitch, float roll)
{
    return qmul(qaxis(0, 1, 0, roll), qaxis(1, 0, 0, pitch));
}

static void q_to_array(quat_t q, float a[4])
{
    a[0] = q.w; a[1] = q.x; a[2] = q.y; a[3] = q.z;
}

/* Angle between the "up" axes of two attitudes: the attitude-indicator error */
static float tilt_between(float p1, float r1, float p2, float r2)
{
    float a[4], b[4];
    q_to_array(from_aviation(p1, r1, 0), a);
    q_to_array(from_aviation(p2, r2, 0), b);
    /* world z of body z: R[2][2] row; the up vector of the body in the world */
    float u1[3] = {2 * (a[1] * a[3] + a[0] * a[2]), 2 * (a[2] * a[3] - a[0] * a[1]), 1 - 2 * (a[1] * a[1] + a[2] * a[2])};
    float u2[3] = {2 * (b[1] * b[3] + b[0] * b[2]), 2 * (b[2] * b[3] - b[0] * b[1]), 1 - 2 * (b[1] * b[1] + b[2] * b[2])};
    float c = u1[0] * u2[0] + u1[1] * u2[1] + u1[2] * u2[2];
    return acosf(fmaxf(-1, fminf(1, c))) * R2D;
}

static float wrap180(float a)
{
    while (a > 180) a -= 360;
    while (a <= -180) a += 360;
    return a;
}

/* ---- Fake sensor stepping --------------------------------------------------- */
static int64_t clockUs = 0;

/* Feeds one driver loop. Axes as AccelFiltered / GyroFiltered: accel x up,
 * y right wing, z nose (g); gyro x yaw, y pitch, z roll (deg/s). With the
 * driver filters at 0 and no panel alignment, GyroFiltered is exactly this. */
static void driver_step(float up, float right, float nose, float yawRate, float pitchRate, float rollRate, uint32_t dtMs)
{
    fake_qmi8658_set_raw((int16_t)lrintf(up / accelScales), (int16_t)lrintf(right / accelScales),
                         (int16_t)lrintf(nose / accelScales), (int16_t)lrintf(yawRate / gyroScales),
                         (int16_t)lrintf(pitchRate / gyroScales), (int16_t)lrintf(rollRate / gyroScales));
    clockUs += (int64_t)dtMs * 1000;
    host_stub_set_time_us(clockUs);
    QMI8658_Loop();
}

/* Deterministic noise in [-a, a] */
static uint32_t noiseState = 1;
static float noise(float a)
{
    noiseState = noiseState * 1664525u + 1013904223u;
    return ((noiseState >> 8) / (float)(1u << 24) * 2.0f - 1.0f) * a;
}

void setUp(void)
{
    fake_qmi8658_reset();
    memset(&PanelAlignment, 0, sizeof(PanelAlignment));
    memset(&GyroBias, 0, sizeof(GyroBias));
    memset(&GyroFilteredWithoutPanelAlignment, 0, sizeof(IMUdata));
    memset(&AccelFilteredWithoutPanelAlignment, 0, sizeof(IMUdata));
    FilterMoltiplier = 0;
    FilterMoltiplierGyro = 0;
    FilterMoltiplierOutput = 0;
    AttitudeBalanceAlpha = 1.0f / 250.0f;
    GPSLateralYAcceleration = 0;
    GPSAccelerationForAttitudeCompensation = 0;
    DriverLoopMilliseconds = 40;
    noiseState = 1;
    QMI8658_Init();
    (void)QMI8658_GyroCalibrationTakeEvent(NULL);
}

void tearDown(void) {}

/* =============================================================================
 * Euler angles
 * ========================================================================== */

void test_euler_round_trips_aviation_attitudes(void)
{
    const float cases[][3] = {
        {0, 0, 0}, {10, 0, 0}, {0, 30, 0}, {20, 60, 45}, {-15, -45, -120}, {45, 45, 170},
        {0, 120, 0}, {23, -155, 0}, {34, -134, 30}, {-10, -59, 0}, {60, 0, 0}, {89, 0, 0},
        {-89, 0, 0}, {30, 180, 0}, {-30, 179, 90}, {5, -179, -90},
    };
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++)
    {
        float q[4], p, r, y;
        q_to_array(from_aviation(cases[i][0], cases[i][1], cases[i][2]), q);
        RB02_Att_EulerAviation(q, &p, &r, &y);
        char msg[64];
        snprintf(msg, sizeof msg, "case %u: %.0f/%.0f/%.0f", i, cases[i][0], cases[i][1], cases[i][2]);
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.05f, cases[i][0], p, msg);
        if (fabsf(cases[i][0]) < 89)
        {
            TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.05f, 0.0f, wrap180(r - cases[i][1]), msg);
            TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.05f, 0.0f, wrap180(y - cases[i][2]), msg);
        }
    }
}

void test_euler_small_angles_keep_the_signs_sent_until_1_7_3(void)
{
    /* RB-01 and the screens must see the same signs in normal flight: the
     * old decomposition, Madgwick_GetEuler(&pitch, &roll, ...), and the new one
     * agree to first order */
    const float cases[][2] = {{5, 0}, {-5, 0}, {0, 8}, {0, -8}, {4, -6}, {-3, 7}};
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++)
    {
        float q[4], p, r, y, oldPitch, oldRoll, oldYaw;
        q_to_array(from_aviation(cases[i][0], cases[i][1], 0), q);
        RB02_Att_EulerAviation(q, &p, &r, &y);
        q0 = q[0]; q1 = q[1]; q2 = q[2]; q3 = q[3];
        Madgwick_GetEuler(&oldPitch, &oldRoll, &oldYaw);
        TEST_ASSERT_FLOAT_WITHIN(0.3f, oldPitch, p);
        TEST_ASSERT_FLOAT_WITHIN(0.3f, oldRoll, r);
    }
}

void test_inverted_is_roll_beyond_90_not_pitch_beyond_90(void)
{
    /* 14:04:57Z: the G5 read pitch 23, roll -155. Until 1.7.3 that was sent
     * as pitch 154.9, roll -22.9; the RB-01 rejected it (|pitch| > 90) */
    float q[4], p, r, y, oldPitch, oldRoll, oldYaw;
    q_to_array(from_aviation(23, -155, 0), q);
    q0 = q[0]; q1 = q[1]; q2 = q[2]; q3 = q[3];
    Madgwick_GetEuler(&oldPitch, &oldRoll, &oldYaw);
    TEST_ASSERT_FLOAT_WITHIN(0.2f, 154.9f, oldPitch);
    TEST_ASSERT_FLOAT_WITHIN(0.2f, -22.9f, oldRoll);

    RB02_Att_EulerAviation(q, &p, &r, &y);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 23.0f, p);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, -155.0f, r);
}

void test_euler_pitch_never_leaves_plus_minus_90(void)
{
    float q[4], p, r, y;
    for (int pitch = -180; pitch <= 180; pitch += 7)
        for (int roll = -180; roll <= 180; roll += 11)
        {
            q_to_array(from_aviation((float)pitch, (float)roll, 33), q);
            RB02_Att_EulerAviation(q, &p, &r, &y);
            TEST_ASSERT_TRUE(p >= -90.0f && p <= 90.0f);
            TEST_ASSERT_TRUE(r > -180.01f && r <= 180.01f);
        }
}

/* =============================================================================
 * Output smoothing
 * ========================================================================== */

void test_smoothing_with_factor_zero_passes_through(void)
{
    float qf[4] = {0}, q[4];
    q_to_array(from_aviation(10, 20, 30), q);
    RB02_Att_SmoothQuaternion(qf, q, 0);
    for (int i = 0; i < 4; i++)
        TEST_ASSERT_EQUAL_FLOAT(q[i], qf[i]);
}

void test_smoothing_takes_the_short_way_through_roll_180(void)
{
    /* Inverted, rolling from 170 through 180 to -170: averaging the angles,
     * as until 1.7.3, swept the horizon through 0, upright */
    float qf[4] = {0}, q[4], p, r, y;
    q_to_array(from_aviation(0, 170, 0), q);
    RB02_Att_SmoothQuaternion(qf, q, 5);
    for (int roll = 170; roll <= 190; roll++)
    {
        q_to_array(from_aviation(0, (float)roll, 0), q);
        RB02_Att_SmoothQuaternion(qf, q, 5);
        RB02_Att_EulerAviation(qf, &p, &r, &y);
        TEST_ASSERT_TRUE_MESSAGE(fabsf(r) > 160.0f, "the smoothed roll stays inverted");
    }
}

void test_smoothing_treats_q_and_minus_q_alike(void)
{
    float qf[4] = {0}, q[4], qn[4], p, r, y;
    q_to_array(from_aviation(10, 40, 0), q);
    for (int i = 0; i < 4; i++)
        qn[i] = -q[i];
    RB02_Att_SmoothQuaternion(qf, q, 5);
    for (int i = 0; i < 20; i++)
        RB02_Att_SmoothQuaternion(qf, (i & 1) ? qn : q, 5);
    RB02_Att_EulerAviation(qf, &p, &r, &y);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 10.0f, p);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 40.0f, r);
}

/* =============================================================================
 * GPS compensation
 * ========================================================================== */

void test_gps_compensation_level_matches_the_old_axes(void)
{
    /* Wings level the result is what 1.7.3 subtracted: lateral from the right
     * wing axis, along-track from the nose axis */
    float q[4] = {1, 0, 0, 0}, body[3];
    RB02_Att_GpsCompensation(q, 0.2f, -0.5f, body);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -0.5f, body[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.2f, body[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, body[2]);
}

void test_gps_compensation_restores_gravity_in_a_coordinated_turn(void)
{
    /* 60 deg left bank, coordinated: the accelerometer reads 2 g straight up
     * the body, the GPS track rate gives a -tan(60) g centripetal acceleration.
     * Compensated, the reading must be gravity as seen by a 60 deg banked body */
    for (int bank = -75; bank <= 75; bank += 15)
    {
        float q[4], body[3];
        q_to_array(from_aviation(0, (float)bank, 77), q);
        float lat = tanf(bank * D2R); /* right bank turns right */
        float load = 1.0f / cosf(bank * D2R);
        RB02_Att_GpsCompensation(q, 0, lat, body);
        float f[3] = {0 - body[0], 0 - body[1], load - body[2]};
        /* gravity in the body: R^T (0, 0, 1) = third row of R */
        float expect[3] = {2 * (q[1] * q[3] - q[0] * q[2]), 2 * (q[2] * q[3] + q[0] * q[1]), 1 - 2 * (q[1] * q[1] + q[2] * q[2])};
        for (int i = 0; i < 3; i++)
            TEST_ASSERT_FLOAT_WITHIN(1e-3f, expect[i], f[i]);
    }
}

void test_gps_compensation_is_off_near_the_vertical(void)
{
    float q[4], body[3];
    q_to_array(from_aviation(85, 0, 0), q);
    RB02_Att_GpsCompensation(q, 1.0f, 1.0f, body);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, body[0]);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, body[1]);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, body[2]);
}

/* =============================================================================
 * Accelerometer trust against load factor
 * ========================================================================== */

void test_accelerometer_trust_is_full_at_1g(void)
{
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.96f, RB02_Att_AlphaForLoad(1.0f, 0.96f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.96f, RB02_Att_AlphaForLoad(1.0f + RB02_ATT_LOAD_FULL, 0.96f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.96f, RB02_Att_AlphaForLoad(1.0f - RB02_ATT_LOAD_FULL, 0.96f));
}

void test_accelerometer_is_ignored_at_the_top_of_a_manoeuvre_and_in_a_pull(void)
{
    /* Until 1.7.3 trust grew as the load fell: highest at 0 g */
    TEST_ASSERT_EQUAL_FLOAT(1.0f, RB02_Att_AlphaForLoad(0.4f, 0.96f));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, RB02_Att_AlphaForLoad(0.0f, 0.96f));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, RB02_Att_AlphaForLoad(1.5f, 0.96f));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, RB02_Att_AlphaForLoad(3.0f, 0.96f));
}

void test_accelerometer_trust_fades_monotonically(void)
{
    float last = RB02_Att_AlphaForLoad(1.0f, 0.5f);
    for (float g = 1.0f; g <= 1.6f; g += 0.01f)
    {
        float a = RB02_Att_AlphaForLoad(g, 0.5f);
        TEST_ASSERT_TRUE(a >= last - 1e-6f);
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, a, RB02_Att_AlphaForLoad(2.0f - g, 0.5f));
        last = a;
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.75f, RB02_Att_AlphaForLoad(1.25f, 0.5f));
}

/* =============================================================================
 * Gyro calibration, pure
 * ========================================================================== */

static RB02_GyroCalResult feed_window(RB02_GyroCal *cal, float bx, float by, float bz, float n,
                                     float rateStart, float rateEnd)
{
    RB02_GyroCalResult res = RB02_GYROCAL_COLLECTING;
    for (uint16_t i = 0; i < cal->window && res == RB02_GYROCAL_COLLECTING; i++)
    {
        float rate = rateStart + (rateEnd - rateStart) * i / cal->window;
        res = RB02_GyroCal_Add(cal, bx + rate + noise(n), by + noise(n), bz + noise(n));
    }
    return res;
}

void test_gyrocal_accepts_a_still_aircraft_with_engine_vibration(void)
{
    RB02_GyroCal cal;
    RB02_GyroCal_Start(&cal, 125);
    TEST_ASSERT_EQUAL(RB02_GYROCAL_ACCEPTED, feed_window(&cal, 0.2f, -0.15f, 0.1f, 0.3f, 0, 0));
    TEST_ASSERT_FLOAT_WITHIN(0.03f, 0.2f, cal.mean[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.03f, -0.15f, cal.mean[1]);
    TEST_ASSERT_FLOAT_WITHIN(0.03f, 0.1f, cal.mean[2]);
}

void test_gyrocal_accepts_a_large_sensor_offset(void)
{
    /* The 2026-12-14 1.75" bench unit: -1.75 deg/s on X at rest, every window
     * was rejected as a turn with the former 1 deg/s limit and CAGE gave up.
     * Units in the field have offsets up to 15 deg/s. */
    RB02_GyroCal cal;
    RB02_GyroCal_Start(&cal, 125);
    TEST_ASSERT_EQUAL(RB02_GYROCAL_ACCEPTED, feed_window(&cal, -1.75f, -0.32f, -0.05f, 0.1f, 0, 0));
    TEST_ASSERT_FLOAT_WITHIN(0.03f, -1.75f, cal.mean[0]);
    TEST_ASSERT_EQUAL(RB02_GYROCAL_ACCEPTED, feed_window(&cal, 14.5f, -14.5f, 0, 0.1f, 0, 0));
    TEST_ASSERT_FLOAT_WITHIN(0.03f, 14.5f, cal.mean[0]);
}

void test_gyrocal_rejects_a_rate_beyond_the_sensor_offset(void)
{
    RB02_GyroCal cal;
    RB02_GyroCal_Start(&cal, 125);
    TEST_ASSERT_EQUAL(RB02_GYROCAL_REJECTED, feed_window(&cal, 0.1f, 0, 0, 0.1f, 16.0f, 16.0f));
    TEST_ASSERT_EQUAL(RB02_GYROCAL_TOO_LARGE, cal.reason);
}

void test_gyrocal_rejects_a_turn_starting_in_the_window(void)
{
    RB02_GyroCal cal;
    RB02_GyroCal_Start(&cal, 125);
    /* 0 to 0.8 deg/s: the mean stays under the bias limit, the halves differ */
    TEST_ASSERT_EQUAL(RB02_GYROCAL_REJECTED, feed_window(&cal, 0, 0, 0, 0.05f, 0, 0.8f));
    TEST_ASSERT_EQUAL(RB02_GYROCAL_DRIFTING, cal.reason);
}

void test_gyrocal_rejects_heavy_vibration_or_manoeuvring(void)
{
    RB02_GyroCal cal;
    RB02_GyroCal_Start(&cal, 125);
    TEST_ASSERT_EQUAL(RB02_GYROCAL_REJECTED, feed_window(&cal, 0, 0, 0, 1.5f, 0, 0));
    TEST_ASSERT_EQUAL(RB02_GYROCAL_NOT_STILL, cal.reason);
}

void test_gyrocal_on_the_ground_with_the_engine_running(void)
{
    /* 30 s of the 2026-12-12 flight on the ground, engine running, as logged at
     * 10 Hz: every 5 s window is accepted and agrees with the 30 s mean. The
     * 3 samples 0.5 s apart of 1.7.3 were off by up to 0.38 deg/s on such data. */
    fixture_lines_t f = fixture_lines_load(FIXTURE("attitude_20261212_engine_ground.nmea"));
    char fields[20][FIXTURE_FIELD_MAX];
    float all[3] = {0};
    int n = 0;
    for (int i = 0; i < f.count; i++)
    {
        TEST_ASSERT_TRUE(fixture_fields(f.line[i], fields, 20) >= 18);
        for (int a = 0; a < 3; a++)
            all[a] += (float)atof(fields[7 + a]);
        n++;
    }
    TEST_ASSERT_EQUAL(300, n);

    RB02_GyroCal cal;
    RB02_GyroCal_Start(&cal, 50);
    int accepted = 0;
    for (int i = 0; i < f.count; i++)
    {
        fixture_fields(f.line[i], fields, 20);
        RB02_GyroCalResult res = RB02_GyroCal_Add(&cal, (float)atof(fields[7]), (float)atof(fields[8]), (float)atof(fields[9]));
        TEST_ASSERT_NOT_EQUAL(RB02_GYROCAL_REJECTED, res);
        if (res == RB02_GYROCAL_ACCEPTED)
        {
            accepted++;
            for (int a = 0; a < 3; a++)
                TEST_ASSERT_FLOAT_WITHIN(0.08f, all[a] / n, cal.mean[a]);
        }
    }
    TEST_ASSERT_EQUAL(6, accepted);
    fixture_lines_free(&f);
}

/* =============================================================================
 * Driver (QMI8658.c on the fake sensor)
 * ========================================================================== */

void test_driver_gyro_full_scale_is_512_dps(void)
{
    TEST_ASSERT_EQUAL_FLOAT(512.0f / 32768.0f, gyroScales);
}

void test_driver_keeps_both_low_pass_filters_enabled(void)
{
    /* setGyroLPF() cleared CTRL5 with `&= !MASK` (= 0), switching the
     * accelerometer filter enabled by setAccLPF() off again */
    uint8_t ctrl5 = fake_qmi8658_reg(0x06);
    TEST_ASSERT_EQUAL_HEX8(0x01, ctrl5 & 0x01);
    TEST_ASSERT_EQUAL_HEX8(0x10, ctrl5 & 0x10);
}

static int count_events(QMI8658_GyroCalEvent *last, QMI8658_GyroCalEvent wanted)
{
    QMI8658_GyroCalEvent e = QMI8658_GyroCalibrationTakeEvent(NULL);
    if (e != QMI8658_GYROCAL_EVENT_NONE)
        *last = e;
    return e == wanted;
}

void test_driver_boot_calibration_waits_out_a_taxi_turn(void)
{
    const float bias[3] = {0.25f, -0.15f, 0.1f};
    QMI8658_GyroCalibrationStart(QMI8658_GYROCAL_BOOT_WINDOWS);
    QMI8658_GyroCalEvent last = QMI8658_GYROCAL_EVENT_NONE;
    int rejected = 0;
    /* 20 s of taxi turn at 20 deg/s, engine vibration. A steady turn under
     * RB02_GYROCAL_MAX_BIAS (15 deg/s, the largest sensor offset in the field)
     * cannot be told from an offset: the 4 deg/s of the 2026-12-12 L3 boot
     * would be taken as bias again */
    for (int i = 0; i < 500; i++)
    {
        driver_step(1, 0, 0, bias[0] + 20.0f + noise(0.2f), bias[1] + noise(0.2f), bias[2] + noise(0.2f), 40);
        rejected += count_events(&last, QMI8658_GYROCAL_EVENT_REJECTED);
    }
    TEST_ASSERT_EQUAL(4, rejected);
    TEST_ASSERT_TRUE(QMI8658_GyroCalibrationActive());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, GyroBias.x);

    /* Stopped at the holding point */
    for (int i = 0; i < 250 && QMI8658_GyroCalibrationActive(); i++)
    {
        driver_step(1, 0, 0, bias[0] + noise(0.2f), bias[1] + noise(0.2f), bias[2] + noise(0.2f), 40);
        count_events(&last, QMI8658_GYROCAL_EVENT_ACCEPTED);
    }
    TEST_ASSERT_EQUAL(QMI8658_GYROCAL_EVENT_ACCEPTED, last);
    TEST_ASSERT_FALSE(QMI8658_GyroCalibrationActive());
    TEST_ASSERT_FLOAT_WITHIN(0.04f, -bias[0], GyroBias.x);
    TEST_ASSERT_FLOAT_WITHIN(0.04f, -bias[1], GyroBias.y);
    TEST_ASSERT_FLOAT_WITHIN(0.04f, -bias[2], GyroBias.z);
}

void test_driver_calibration_does_not_write_the_sensor_offset(void)
{
    /* Until 1.7.3 the boot calibration also wrote the bias into the sensor
     * (CTRL9 0x0A), so it was subtracted twice */
    QMI8658_GyroCalibrationStart(QMI8658_GYROCAL_BOOT_WINDOWS);
    for (int i = 0; i < 200; i++)
        driver_step(1, noise(0.002f), 0, 0.3f, 0, 0, 40);
    TEST_ASSERT_FALSE(QMI8658_GyroCalibrationActive());
    TEST_ASSERT_EQUAL(0, fake_qmi8658_ctrl9_count(0x0A));
}

void test_driver_manual_calibration_gives_up_and_keeps_the_bias(void)
{
    GyroBias.x = -0.2f;
    QMI8658_GyroCalibrationStart(QMI8658_GYROCAL_MANUAL_WINDOWS);
    QMI8658_GyroCalEvent last = QMI8658_GYROCAL_EVENT_NONE;
    for (int i = 0; i < 1000 && QMI8658_GyroCalibrationActive(); i++)
    {
        driver_step(1, noise(0.002f), 0, 20.0f, 0, 0, 40); /* a turn beyond any sensor offset, all the time */
        count_events(&last, QMI8658_GYROCAL_EVENT_GAVE_UP);
    }
    TEST_ASSERT_EQUAL(QMI8658_GYROCAL_EVENT_GAVE_UP, last);
    TEST_ASSERT_EQUAL_FLOAT(-0.2f, GyroBias.x);
}

void test_driver_gyro_low_pass_applies_the_panel_alignment_once(void)
{
    /* A 5 degree panel alignment with FilterMoltiplierGyro = 4: until 1.7.3 the
     * filter fed back the aligned value and the axes ended up turned by about
     * 24 degrees */
    PanelAlignment.y = 5;
    FilterMoltiplierGyro = 4;
    for (int i = 0; i < 300; i++)
        driver_step(1, noise(0.002f), 0, 0, 0, 100.0f, 40); /* roll rate on the sensor's z */

    IMUdata aS = {.x = 100.0f, .y = 0, .z = 0}, expect;
    PanelAlignmentMatrixApply(aS, &expect, PanelAlignment);
    /* GyroFiltered = (out.z, out.y, out.x) */
    float e[3] = {expect.z, expect.y, expect.x};
    float g[3] = {GyroFiltered.x, GyroFiltered.y, GyroFiltered.z};
    float dot = 0, ne = 0, ng = 0;
    for (int i = 0; i < 3; i++)
    {
        dot += e[i] * g[i];
        ne += e[i] * e[i];
        ng += g[i] * g[i];
    }
    float angle = acosf(fminf(1, dot / sqrtf(ne * ng))) * R2D;
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 0.0f, angle);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 100.0f, sqrtf(ng));
    /* and the alignment is there: the roll axis turned by 5 degrees */
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 5.0f, acosf(GyroFiltered.z / sqrtf(ng)) * R2D);
}

/* =============================================================================
 * #158 An IMU that stops answering. The display task asks QMI8658_AttitudeValid()
 * ========================================================================== */

/* The driver loop for ms, level, with the noise of a live sensor */
static void fly(uint32_t ms)
{
    for (uint32_t t = 0; t < ms; t += 40)
        driver_step(1 + noise(0.003f), noise(0.003f), noise(0.003f), noise(0.1f), noise(0.1f), noise(0.1f), 40);
}

/* Time passes without the driver loop */
static void only_time(uint32_t ms)
{
    clockUs += (int64_t)ms * 1000;
    host_stub_set_time_us(clockUs);
}

static void level_and_valid(void)
{
    AttitudeBalanceAlpha = 0.92f; /* what an RB-02 runs with nothing stored */
    q0 = 1;
    q1 = q2 = q3 = 0;
    fly(2000);
    TEST_ASSERT_TRUE(QMI8658_AttitudeValid());
}

/* ms until valid, or -1 */
static int fly_until_valid(uint32_t maxMs)
{
    for (uint32_t t = 0; t < maxMs; t += 40)
    {
        fly(40);
        if (QMI8658_AttitudeValid())
            return (int)t + 40;
    }
    return -1;
}

/* Covers: #158-10 */
void test_imu_failed_read_is_never_a_sample(void)
{
    const int what[] = {FAKE_QMI8658_FAIL_ALL, FAKE_QMI8658_FAIL_ACCEL, FAKE_QMI8658_FAIL_GYRO};
    for (unsigned i = 0; i < 3; i++)
    {
        level_and_valid();
        IMUdata accel = AccelFiltered, gyro = GyroFiltered;
        float q[4] = {q0, q1, q2, q3}, pitch = AttitudePitch, roll = AttitudeRoll, g = GFactorMax;
        fake_qmi8658_fail(what[i]);
        fly(40);
        TEST_ASSERT_EQUAL_MEMORY(&accel, &AccelFiltered, sizeof(accel));
        TEST_ASSERT_EQUAL_MEMORY(&gyro, &GyroFiltered, sizeof(gyro));
        TEST_ASSERT_EQUAL_FLOAT(q[1], q1);
        TEST_ASSERT_EQUAL_FLOAT(pitch, AttitudePitch);
        TEST_ASSERT_EQUAL_FLOAT(roll, AttitudeRoll);
        TEST_ASSERT_EQUAL_FLOAT(g, GFactorMax);
        /* One lost sample is no INOP, and the next one is used */
        TEST_ASSERT_TRUE(QMI8658_AttitudeValid());
        fake_qmi8658_fail(FAKE_QMI8658_FAIL_NONE);
        fly(400);
        TEST_ASSERT_TRUE(QMI8658_AttitudeValid());
        /* For longer it is one, whichever sensor fails */
        fake_qmi8658_fail(what[i]);
        fly(1000);
        TEST_ASSERT_FALSE(QMI8658_AttitudeValid());
        fake_qmi8658_fail(FAKE_QMI8658_FAIL_NONE);
        fly(5000);
    }
}

/* A lost sample does not lose the turn: the next one covers its time */
void test_imu_one_lost_sample_keeps_the_roll(void)
{
    level_and_valid();
    float before = AttitudeRoll;
    for (int i = 0; i < 25; i++) /* 1 s at 30 deg/s, one sample in five lost */
    {
        fake_qmi8658_fail(i % 5 == 2 ? FAKE_QMI8658_FAIL_ALL : FAKE_QMI8658_FAIL_NONE);
        driver_step(2, noise(0.003f), 0, 0, 0, 30, 40); /* 2 g: the accelerometer is not trusted */
    }
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 30.0f, fabsf(AttitudeRoll - before));
}

/* Covers: #158-20 */
void test_imu_inop_within_1s_with_the_sensor_task_blocked(void)
{
    level_and_valid();
    only_time(900);
    TEST_ASSERT_TRUE(QMI8658_AttitudeValid());
    /* The display looks every 100 ms: the one at 1 s sees it */
    only_time(1);
    TEST_ASSERT_FALSE(QMI8658_AttitudeValid());
    only_time(199);
    TEST_ASSERT_FALSE(QMI8658_AttitudeValid());
    /* Covers: #158-50. The task is back: not valid at once, the turn meanwhile is unknown */
    fly(1000);
    TEST_ASSERT_FALSE(QMI8658_AttitudeValid());
}

/* Covers: #158-30 */
void test_imu_repeated_data_is_a_failure(void)
{
    level_and_valid();
    for (int t = 0; t < 1040; t += 40)
        driver_step(1, 0.1f, 0, 0.5f, 0, 0, 40);
    TEST_ASSERT_FALSE(QMI8658_AttitudeValid());
    /* One bit that moves, on one axis, is a live sensor */
    TEST_ASSERT_TRUE(fly_until_valid(10000) > 0);
    for (int i = 0; i < 500; i++)
    {
        driver_step(1 + ((i / 10) & 1) * accelScales, 0, 0, 0.5f, 0, 0, 40);
        TEST_ASSERT_TRUE(QMI8658_AttitudeValid());
    }
}

/* Covers: #158-30 */
void test_imu_quiet_sensor_is_never_inop(void)
{
    level_and_valid();
    for (int i = 0; i < 90000; i++) /* one hour, less than a bit of noise on every axis */
    {
        driver_step(1 + noise(0.7f) * accelScales, noise(0.7f) * accelScales, noise(0.7f) * accelScales,
                    noise(0.7f) * gyroScales, noise(0.7f) * gyroScales, noise(0.7f) * gyroScales, 40);
        TEST_ASSERT_TRUE(QMI8658_AttitudeValid());
    }
}

/* Covers: #158-50 */
void test_imu_recovery_waits_for_the_attitude_to_settle(void)
{
    level_and_valid();
    fake_qmi8658_fail(FAKE_QMI8658_FAIL_ALL);
    fly(5000);
    TEST_ASSERT_FALSE(QMI8658_AttitudeValid());
    /* Meanwhile the aircraft has banked 40 degrees: the old attitude is wrong */
    fake_qmi8658_fail(FAKE_QMI8658_FAIL_NONE);
    int valid = -1;
    for (int t = 40; t <= 60000 && valid < 0; t += 40)
    {
        driver_step(cosf(40 * D2R) + noise(0.003f), sinf(40 * D2R), 0, noise(0.1f), noise(0.1f), noise(0.1f), 40);
        if (QMI8658_AttitudeValid())
            valid = t;
    }
    TEST_ASSERT_TRUE_MESSAGE(valid >= 3000, "at least the settling time");
    TEST_ASSERT_FLOAT_WITHIN(6.0f, 40.0f, fabsf(AttitudeRoll));
}

/* Covers: #158-50 */
void test_imu_gap_is_not_integrated(void)
{
    level_and_valid();
    only_time(30000);
    driver_step(2, noise(0.003f), 0, 0, 0, 20, 40); /* 20 deg/s now is not 600 degrees */
    TEST_ASSERT_TRUE(fabsf(AttitudeRoll) < 5);
}

/* Covers: #158-50. The chip restarts with its sensors off and the default ranges */
void test_imu_power_loss_sets_the_chip_up_again(void)
{
    level_and_valid();
    uint8_t ctrl[9];
    for (uint8_t r = QMI8658_CTRL1; r <= QMI8658_CTRL7; r++)
        ctrl[r] = fake_qmi8658_reg(r);
    GyroBias.x = 3; /* of before: the chip measures its own offset at boot, and lost it */
    fake_qmi8658_fail(FAKE_QMI8658_FAIL_ALL);
    fly(3000);
    fake_qmi8658_power_cycle();
    fake_qmi8658_fail(FAKE_QMI8658_FAIL_NONE);
    int valid = fly_until_valid(60000);
    TEST_ASSERT_TRUE_MESSAGE(valid > RB02_GYROCAL_WINDOW_MS, "not before the gyro bias is measured again");
    for (uint8_t r = QMI8658_CTRL1; r <= QMI8658_CTRL7; r++)
        TEST_ASSERT_EQUAL_HEX8(ctrl[r], fake_qmi8658_reg(r));
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.0f, GyroBias.x);
}

/* CAGE in a turn, after a loss of power: it gives up on the old bias only when there is one */
void test_imu_power_loss_then_cage_in_a_turn_still_recovers(void)
{
    level_and_valid();
    fake_qmi8658_power_cycle();
    fly(4000);
    QMI8658_GyroCalibrationStart(QMI8658_GYROCAL_MANUAL_WINDOWS);
    for (int t = 0; t < 40000; t += 40)
    {
        driver_step(1, noise(0.003f), 0, 20 + noise(0.1f), noise(0.1f), noise(0.1f), 40);
        TEST_ASSERT_FALSE(QMI8658_AttitudeValid());
    }
    TEST_ASSERT_TRUE(fly_until_valid(20000) > 0);
}

/* A gap that is no loss of power keeps the bias and starts no calibration */
void test_imu_recovery_keeps_the_bias(void)
{
    level_and_valid();
    GyroBias.x = -0.02f;
    fake_qmi8658_fail(FAKE_QMI8658_FAIL_ALL);
    fly(10000);
    fake_qmi8658_fail(FAKE_QMI8658_FAIL_NONE);
    TEST_ASSERT_TRUE(fly_until_valid(10000) > 0);
    TEST_ASSERT_FALSE(QMI8658_GyroCalibrationActive());
    TEST_ASSERT_EQUAL_FLOAT(-0.02f, GyroBias.x);
}

/* Covers: #158-60 */
void test_imu_failed_read_holds_the_loop_100ms_at_most(void)
{
    const int what[] = {FAKE_QMI8658_FAIL_ALL, FAKE_QMI8658_FAIL_ACCEL, FAKE_QMI8658_FAIL_GYRO};
    for (unsigned i = 0; i < 3; i++)
    {
        level_and_valid();
        fake_qmi8658_fail(what[i]);
        (void)fake_qmi8658_waited_ms();
        for (int loop = 0; loop < 250; loop++)
        {
            fly(40);
            uint32_t waited = fake_qmi8658_waited_ms();
            TEST_ASSERT_TRUE(waited > 0 && waited <= 100);
        }
        fake_qmi8658_fail(FAKE_QMI8658_FAIL_NONE);
        fly(5000);
    }
}

/* No IMU on this board (LCD-4): never valid */
void test_imu_absent_is_never_valid(void)
{
    fake_qmi8658_fail(FAKE_QMI8658_FAIL_ALL);
    QMI8658_Init();
    fake_qmi8658_fail(FAKE_QMI8658_FAIL_NONE);
    fly(5000);
    TEST_ASSERT_FALSE(QMI8658_AttitudeValid());
}

/* =============================================================================
 * Replays of the 2026-12-12 flight through the driver
 * ========================================================================== */

typedef struct
{
    float roll, pitch, accel[3], gyro[3], gpsAlong, gpsRight;
} rbatt_row_t;

static int load_rbatt(const char *path, rbatt_row_t *rows, int max)
{
    fixture_lines_t f = fixture_lines_load(path);
    char fields[20][FIXTURE_FIELD_MAX];
    int n = 0;
    for (int i = 0; i < f.count && n < max; i++)
    {
        if (!fixture_is(f.line[i], "RBATT") || fixture_fields(f.line[i], fields, 20) < 18)
            continue;
        rbatt_row_t *r = &rows[n++];
        r->roll = (float)atof(fields[1]);
        r->pitch = (float)atof(fields[2]);
        for (int a = 0; a < 3; a++)
        {
            r->accel[a] = (float)atof(fields[4 + a]);
            r->gyro[a] = (float)atof(fields[7 + a]);
        }
        r->gpsAlong = (float)atof(fields[10]);
        r->gpsRight = (float)atof(fields[11]);
    }
    fixture_lines_free(&f);
    return n;
}

/* The logged values are already filtered and aligned: the driver filters are
 * off, so GyroFiltered and AccelFiltered are the logged numbers. The pilot's
 * filter setting, alpha 0.98 at 1 g in the old schedule, is 0.96. */
static void replay_start(const rbatt_row_t *first)
{
    AttitudeBalanceAlpha = 0.96f;
    FilterMoltiplierOutput = 5;
    quat_t q = from_old_order(first->pitch, first->roll);
    q0 = q.w; q1 = q.x; q2 = q.y; q3 = q.z;
}

static void replay_row(const rbatt_row_t *r, float yawGyroOffset)
{
    GPSAccelerationForAttitudeCompensation = r->gpsAlong;
    GPSLateralYAcceleration = r->gpsRight;
    driver_step(r->accel[0], r->accel[1], r->accel[2], r->gyro[0] + yawGyroOffset, r->gyro[1], r->gyro[2], 100);
}

void test_replay_slow_roll_goes_inverted_without_pitch_beyond_90(void)
{
    /* 14:04:57Z: a slow roll, -75 deg/s for 4.5 s at 0.4 g. The RB-02 sent
     * roll -47 then pitch 110..145, the RB-01 rejected 22 sentences. */
    static rbatt_row_t rows[400];
    int n = load_rbatt(FIXTURE("attitude_20261212_slow_roll.nmea"), rows, 400);
    TEST_ASSERT_EQUAL(271, n);
    int loggedRejected = 0;
    for (int i = 0; i < n; i++)
        loggedRejected += fabsf(rows[i].pitch) > 90;
    TEST_ASSERT_EQUAL(22, loggedRejected);

    replay_start(&rows[0]);
    float maxAbsRoll = 0, maxAbsPitch = 0;
    for (int i = 0; i < n; i++)
    {
        replay_row(&rows[i], 0);
        maxAbsRoll = fmaxf(maxAbsRoll, fabsf(AttitudeRoll));
        maxAbsPitch = fmaxf(maxAbsPitch, fabsf(AttitudePitch));
        if (verbose() && i % 5 == 0)
            printf("row %3d logged %6.1f/%6.1f  now %6.1f/%7.1f\n", i, rows[i].pitch, rows[i].roll, AttitudePitch, AttitudeRoll);
    }
    TEST_ASSERT_TRUE_MESSAGE(maxAbsRoll > 170.0f, "the roll passes through inverted");
    TEST_ASSERT_TRUE_MESSAGE(maxAbsPitch < 60.0f, "the nose stays below 60 degrees");
    /* Back to level at the end, as the logged attitude */
    TEST_ASSERT_TRUE(tilt_between(AttitudePitch, AttitudeRoll, rows[n - 1].pitch, rows[n - 1].roll) < 8.0f);
}

typedef struct
{
    int row;
    float pitch, roll;
} g5_row_t;

static int load_g5(g5_row_t *rows, int max)
{
    FILE *f = fopen(FIXTURE("attitude_20261212_wingover_g5.csv"), "r");
    TEST_ASSERT_NOT_NULL(f);
    char line[160];
    int n = 0;
    while (fgets(line, sizeof line, f) && n < max)
    {
        float t;
        if (line[0] == '#' || line[0] == 'r')
            continue;
        if (sscanf(line, "%d,%f,%f,%f", &rows[n].row, &t, &rows[n].pitch, &rows[n].roll) == 4)
            n++;
    }
    fclose(f);
    return n;
}

/* The G5 reads about 5 degrees more pitch than this RB-02 in level flight */
#define G5_MOUNT_PITCH 5.0f

static float replay_wingover(float yawGyroOffset, float *errDuring, float *errAfter)
{
    static rbatt_row_t rows[1000];
    static g5_row_t g5[200];
    int n = load_rbatt(FIXTURE("attitude_20261212_wingover.nmea"), rows, 1000);
    int ng = load_g5(g5, 200);
    TEST_ASSERT_EQUAL(961, n);
    TEST_ASSERT_TRUE(ng > 90);

    replay_start(&rows[0]);
    int k = 0;
    float worst = 0;
    *errDuring = *errAfter = 0;
    for (int i = 0; i < n; i++)
    {
        replay_row(&rows[i], yawGyroOffset);
        while (k < ng && g5[k].row < i)
            k++;
        if (k < ng && g5[k].row == i)
        {
            float err = tilt_between(AttitudePitch + G5_MOUNT_PITCH, AttitudeRoll, g5[k].pitch, g5[k].roll);
            /* rows 120..320: the wingover and its roll-out, G5 time 53514..53534 s */
            if (i >= 120 && i <= 320)
                *errDuring = fmaxf(*errDuring, err);
            else if (i > 330)
                *errAfter = fmaxf(*errAfter, err);
            worst = fmaxf(worst, err);
            if (verbose())
                printf("row %3d G5 %6.1f/%6.1f  RB-02 %6.1f/%6.1f  err %5.1f\n", i, g5[k].pitch, g5[k].roll,
                       AttitudePitch + G5_MOUNT_PITCH, AttitudeRoll, err);
        }
    }
    return worst;
}

void test_replay_wingover_follows_the_g5(void)
{
    /* 14:52Z: with the calibration error the RB-02 read pitch 60 against the
     * G5's 2, for 35 s. The logged gyro still carries the -3.7 deg/s yaw offset
     * the 1.7.3 boot calibration wrote into the sensor (stationary after
     * landing, dump row 105688); a 1.7.4 calibration would not have, so it is
     * taken off here. */
    float during, after;
    replay_wingover(3.7f, &during, &after);
    if (verbose())
        printf("worst error: %.1f during, %.1f after\n", during, after);
    /* As flown: 58 degrees in pitch, 36 in roll */
    TEST_ASSERT_TRUE_MESSAGE(during < 15.0f, "within 15 degrees of the G5 through the wingover");
    TEST_ASSERT_TRUE_MESSAGE(after < 10.0f, "within 10 degrees of the G5 after it");
}

/* ---- The pitch ladder of the attitude page ---------------------------------- */
/* What the aircraft symbol, at 0,0, reads on the ladder: the point of the ladder under it */
static void ladder_read_at_the_symbol(float pitch, float roll, float *read, float *aside)
{
    float ox, oy, ax, ay, bx, by;
    RB02_Att_LadderPoint(pitch, roll, 0, 0, &ox, &oy);
    RB02_Att_LadderPoint(pitch, roll, 1, 0, &ax, &ay);
    RB02_Att_LadderPoint(pitch, roll, 0, -1, &bx, &by); /* one pixel up the ladder */
    *aside = -(ox * (ax - ox) + oy * (ay - oy));
    *read = -(ox * (bx - ox) + oy * (by - oy)) / RB02_ATT_LADDER_PIXELS_PER_DEGREE;
}

void test_ladder_reads_the_pitch_at_every_bank(void)
{
    for (int pitch = -30; pitch <= 30; pitch += 10)
        for (int roll = -180; roll <= 180; roll += 15)
        {
            float read, aside;
            ladder_read_at_the_symbol(pitch, roll, &read, &aside);
            TEST_ASSERT_FLOAT_WITHIN(0.01f, pitch, read);
            TEST_ASSERT_FLOAT_WITHIN(0.01f, 0, aside);
        }
}

/* Right wing down: the horizon goes up on the right. Nose up: it is below the symbol, inverted above it */
void test_ladder_turns_with_the_horizon(void)
{
    float x, y;
    RB02_Att_LadderPoint(0, 30, 100, 0, &x, &y);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 86.60f, x);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -50, y);
    RB02_Att_LadderPoint(10, 0, 0, 0, &x, &y);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 40, y);
    RB02_Att_LadderPoint(10, 180, 0, 0, &x, &y);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -40, y);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_euler_round_trips_aviation_attitudes);
    RUN_TEST(test_euler_small_angles_keep_the_signs_sent_until_1_7_3);
    RUN_TEST(test_inverted_is_roll_beyond_90_not_pitch_beyond_90);
    RUN_TEST(test_euler_pitch_never_leaves_plus_minus_90);
    RUN_TEST(test_smoothing_with_factor_zero_passes_through);
    RUN_TEST(test_smoothing_takes_the_short_way_through_roll_180);
    RUN_TEST(test_smoothing_treats_q_and_minus_q_alike);
    RUN_TEST(test_gps_compensation_level_matches_the_old_axes);
    RUN_TEST(test_gps_compensation_restores_gravity_in_a_coordinated_turn);
    RUN_TEST(test_gps_compensation_is_off_near_the_vertical);
    RUN_TEST(test_accelerometer_trust_is_full_at_1g);
    RUN_TEST(test_accelerometer_is_ignored_at_the_top_of_a_manoeuvre_and_in_a_pull);
    RUN_TEST(test_accelerometer_trust_fades_monotonically);
    RUN_TEST(test_gyrocal_accepts_a_still_aircraft_with_engine_vibration);
    RUN_TEST(test_gyrocal_accepts_a_large_sensor_offset);
    RUN_TEST(test_gyrocal_rejects_a_rate_beyond_the_sensor_offset);
    RUN_TEST(test_gyrocal_rejects_a_turn_starting_in_the_window);
    RUN_TEST(test_gyrocal_rejects_heavy_vibration_or_manoeuvring);
    RUN_TEST(test_gyrocal_on_the_ground_with_the_engine_running);
    RUN_TEST(test_driver_gyro_full_scale_is_512_dps);
    RUN_TEST(test_driver_keeps_both_low_pass_filters_enabled);
    RUN_TEST(test_driver_boot_calibration_waits_out_a_taxi_turn);
    RUN_TEST(test_driver_calibration_does_not_write_the_sensor_offset);
    RUN_TEST(test_driver_manual_calibration_gives_up_and_keeps_the_bias);
    RUN_TEST(test_driver_gyro_low_pass_applies_the_panel_alignment_once);
    RUN_TEST(test_imu_failed_read_is_never_a_sample);
    RUN_TEST(test_imu_one_lost_sample_keeps_the_roll);
    RUN_TEST(test_imu_inop_within_1s_with_the_sensor_task_blocked);
    RUN_TEST(test_imu_repeated_data_is_a_failure);
    RUN_TEST(test_imu_quiet_sensor_is_never_inop);
    RUN_TEST(test_imu_recovery_waits_for_the_attitude_to_settle);
    RUN_TEST(test_imu_gap_is_not_integrated);
    RUN_TEST(test_imu_power_loss_sets_the_chip_up_again);
    RUN_TEST(test_imu_power_loss_then_cage_in_a_turn_still_recovers);
    RUN_TEST(test_imu_recovery_keeps_the_bias);
    RUN_TEST(test_imu_failed_read_holds_the_loop_100ms_at_most);
    RUN_TEST(test_imu_absent_is_never_valid);
    RUN_TEST(test_replay_slow_roll_goes_inverted_without_pitch_beyond_90);
    RUN_TEST(test_replay_wingover_follows_the_g5);
    RUN_TEST(test_ladder_reads_the_pitch_at_every_bank);
    RUN_TEST(test_ladder_turns_with_the_horizon);
    return UNITY_END();
}
