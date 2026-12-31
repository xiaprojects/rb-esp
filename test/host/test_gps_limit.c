/*
 * #186, analysis only: the attitude filter takes the turn out of the accelerometer with the GPS. When the GPS
 * stops, the last turn stays in until a time limit (5 s today, RB02_GPS_TIMEOUT_US). What does a shorter limit
 * give, and what does it cost in false INOP? The result and the recommendation are in
 * certification/gps-attitude-limit.md: this program prints its tables again.
 *
 *   ./build/host-tests/test_gps_limit [hours of flight for the last tables, 5 if none]
 *
 * Real: the QMI8658 driver, the Madgwick filter, the settings of a new RB-02, and the GPS code of RB02.c.
 * Simulated: the aircraft, a sensor with a little noise and no bias, and the losses of the receiver. The
 * limit is applied here, so the firmware is not changed and any limit can be tried.
 */
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "unity.h"
#include "host_stubs.h"
#include "esp_timer.h"
#include "fake_qmi8658.h"
#include "madgwick.h"
#include "QMI8658.h"
#include "RB02_AttitudeMath.h"
#include "RB02_AttitudeSnapshot.h"
#include "RB02_Config.h"
#include "RB02_DriverFactory.h"
#include "RB02_GUIHelpers.h"
#include "RB02_GpsRate.h"
#include "RB02_RBDia.h"
#include "RB_Nav.h"
#include "Vendor.h"

/* ---- Firmware globals: RB02_DriverFactory.c and RB02.c in the firmware ---- */
IMUdata Accel, Gyro, AccelFiltered, GyroFiltered, AccelFilteredWithoutPanelAlignment, AccelFilteredMax,
    GyroFilteredWithoutPanelAlignment, GyroBias, PanelAlignment;
float AttitudeBalanceAlpha, AttitudeBalanceAlphaAerobatics;
float GFactor, GFactorMax, GFactorMin;
float AttitudePitch, AttitudeRoll, AttitudeYaw, AttitudeYawDegreePerSecond;
float FilterMoltiplier, FilterMoltiplierOutput, FilterMoltiplierGyro;
float GPSLateralYAcceleration, GPSAccelerationForAttitudeCompensation;
uint8_t GFactorDirty;
uint32_t SDCard_Size;
datetime_t datetime;
uint8_t EnableAttitudeMadgwick = 1;
uint8_t DriverLoopMilliseconds;
extern float q0, q1, q2, q3, accelScales, gyroScales;

uint8_t Operative_GPS, Operative_BMP280;
int32_t Variometer, bmp280Pressure = 101325;
float QNH = 1013;
int64_t GPSDT, GPSLastSpeedKmhReceivedTick;
float FusionAHRSDeltaTrackFromGPS, GPSLastTrack, GPSLastSpeedKmhForAttitudeComponesation,
    GPSCurrentSpeedKmhForAttitudeComponesation;
bool GPSAccelerationForAttitudeCompensationEnabled;
static RB02_Status status;
RB02_Status *singletonConfig(void) { return &status; }
static void RB02_AltimeterQNHUpdated(void) {}
#ifdef RB_ENABLE_GPS_DIAG
lv_obj_t *GPSDiag_NMEADebugLine, *GPSDiag_NMEADebugRMC, *GPSDiag_NMEADebugGGA, *GPSDiag_NMEADebugSummary;
#ifndef UART_RX_BUF_SIZE
#define UART_RX_BUF_SIZE 1024
#endif
#endif
#undef RB_ENABLE_UART
#pragma GCC diagnostic ignored "-Wunused-function"
#include "rb02_gps_slice.inc"
#undef G

/* ---- The aircraft: attitude as a body to world matrix, x right, y nose, z up ----- */
#define RAD 0.017453292519943295
#define G0 9.80665
#define STEP_MS 50 /* Driver_Loop(): 10 + DriverLoopMilliseconds */

typedef struct { double pitch, roll, heading; } angles_t; /* degrees; heading clockwise from north */

static void matrix(angles_t a, double R[3][3])
{
    const double ch = cos(a.heading * RAD), sh = sin(a.heading * RAD), cp = cos(a.pitch * RAD), sp = sin(a.pitch * RAD),
                 cr = cos(a.roll * RAD), sr = sin(a.roll * RAD);
    /* world: x east, y north, z up. Columns: right wing, nose, up */
    const double nose[3] = {sh * cp, ch * cp, sp};
    const double right0[3] = {ch, -sh, 0};
    const double up0[3] = {-sh * sp, -ch * sp, cp};
    for (int i = 0; i < 3; i++)
    {
        R[i][0] = cr * right0[i] - sr * up0[i];
        R[i][1] = nose[i];
        R[i][2] = sr * right0[i] + cr * up0[i];
    }
}

static uint32_t noiseState;
static double noise(double a)
{
    noiseState = noiseState * 1664525u + 1013904223u;
    return ((noiseState >> 8) / (double)(1u << 24) * 2.0 - 1.0) * a;
}
static int16_t counts(double v, float scale)
{
    const double c = v / scale;
    return (int16_t)lrint(fmax(-32768, fmin(32767, c)));
}

static int64_t clockUs;
static double before[3][3];
static float shownRoll;
static bool shownValid;

/* One sample of the driver. accel: the aircraft's own acceleration, world frame, m/s2. The rates are the
 * turn from the last attitude to this one, so a mistake in a formula of the manoeuvre cannot hide here */
static void sample(const double now[3][3], const double accel[3])
{
    const double force[3] = {accel[0] / G0, accel[1] / G0, accel[2] / G0 + 1};
    double f[3], D[3][3];
    for (int i = 0; i < 3; i++)
    {
        f[i] = now[0][i] * force[0] + now[1][i] * force[1] + now[2][i] * force[2];
        for (int j = 0; j < 3; j++)
            D[i][j] = before[0][i] * now[0][j] + before[1][i] * now[1][j] + before[2][i] * now[2][j];
    }
    const double angle = acos(fmax(-1, fmin(1, (D[0][0] + D[1][1] + D[2][2] - 1) / 2)));
    const double k = (angle < 1e-9 ? 0.5 : angle / (2 * sin(angle))) / RAD * 1000 / STEP_MS;
    const double rate[3] = {(D[2][1] - D[1][2]) * k, (D[0][2] - D[2][0]) * k, (D[1][0] - D[0][1]) * k};
    memcpy(before, now, sizeof(before));
    /* the sensor's x is up, y the right wing, z the nose */
    fake_qmi8658_set_raw(counts(f[2] + noise(0.003), accelScales), counts(f[0] + noise(0.003), accelScales),
                         counts(f[1] + noise(0.003), accelScales), counts(rate[2] + noise(0.1), gyroScales),
                         counts(rate[0] + noise(0.1), gyroScales), counts(rate[1] + noise(0.1), gyroScales));
    clockUs += STEP_MS * 1000;
    host_stub_set_time_us(clockUs);
    QMI8658_Loop();
    RB02_AttitudeSnapshot s;
    RB02_Attitude_Get(&s);
    shownRoll = s.roll;
    shownValid = QMI8658_AttitudeValid();
}

static double wrap(double a) { return a - 360 * floor((a + 180) / 360); }

/* ---- Steady flight and turns ------------------------------------------------------ */
static int gpsPeriodMs, gpsPhaseMs, gpsLateMs; /* period 0: no GPS. Late: from the fix to its sentence */
static double heading, bank;
static int64_t flown;

/* The sentences of a receiver, from the velocity over the ground in m/s: they arrive gpsLateMs after the fix */
static void gps(double east, double north)
{
    static char line[112];
    static int64_t due = -1;
    if (flown == 0)
        due = -1;
    if (gpsPeriodMs != 0 && (flown + gpsPhaseMs) % gpsPeriodMs == 0)
    {
        char body[96];
        const int s = (int)(flown / 1000);
        const double track = atan2(east, north) / RAD;
        snprintf(body, sizeof(body), "GPRMC,%02d%02d%02d.%02d,A,45%08.5f,N,00900.00000,E,%.3f,%.2f,301226,,,A", 10 + s / 3600,
                 s / 60 % 60, s % 60, (int)(flown % 1000 / 10),
                 /* any new position will do: the same one would be a fix sent again (#176) */
                 (double)(flown % 1000000) * 0.00005, hypot(east, north) / 0.514444, track < 0 ? track + 360 : track);
        snprintf(line, sizeof(line), "$%s*%02X\r\n", body, nmeaChecksum(body));
        due = flown + gpsLateMs;
    }
    if (due == flown)
        NMEA_ParseBuffer((const uint8_t *)line, (int)strlen(line), RB01_GPS_PROTOCOL_UART);
}

/* One step of coordinated, level flight: the bank gives the rate of turn */
static void fly(double knots, double bankNow)
{
    const double v = knots * 0.514444, turn = G0 * tan(bankNow * RAD) / v;
    double R[3][3];
    bank = bankNow;
    heading += turn / RAD * STEP_MS / 1000;
    const double side = G0 * tan(bank * RAD); /* to the right of the track */
    const double accel[3] = {side * cos(heading * RAD), -side * sin(heading * RAD), 0};
    matrix((angles_t){0, bank, heading}, R);
    gps(v * sin(heading * RAD), v * cos(heading * RAD));
    sample(R, accel);
    flown += STEP_MS;
}

static void start(int gpsMs, int phaseMs, int lateMs)
{
    double R[3][3];
    /* a new RB-02: VendorMakeDefaultsDefault() */
    FilterMoltiplier = VENDOR_DEFAULT_FILTER_ACC;
    FilterMoltiplierGyro = VENDOR_DEFAULT_FILTER_GYRO;
    FilterMoltiplierOutput = VENDOR_DEFAULT_FILTER_OUTPUT;
    DriverLoopMilliseconds = 40;
    GPSAccelerationForAttitudeCompensationEnabled = true;
    GPSLateralYAcceleration = GPSAccelerationForAttitudeCompensation = 0;
    RB02_GpsRate_Init(&GPSRealRate);
    noiseState = 1;
    host_stub_nvs_reset(1);
    fake_qmi8658_reset();
    QMI8658_Init();
    (void)QMI8658_GyroCalibrationTakeEvent(NULL);
    AttitudeBalanceAlpha = VENDOR_DEFAULT_FILTER_ATTITUDE / 250.0;
    q0 = 1;
    q1 = q2 = q3 = 0;
    gpsPeriodMs = gpsMs;
    gpsPhaseMs = phaseMs;
    gpsLateMs = lateMs;
    flown = 0;
    heading = 40;
    matrix((angles_t){0, 0, heading}, R);
    memcpy(before, R, sizeof(before));
    for (int t = 0; t < 30000; t += STEP_MS)
        fly(156, 0);
    TEST_ASSERT_TRUE(shownValid);
}


#define LIMITS 7
static const double limits[LIMITS] = {1, 1.5, 2, 2.5, 3, 3.5, 5};

void setUp(void) {}
void tearDown(void) {}

static void print_limits(const char *what)
{
    printf("  %-28s", what);
    for (int k = 0; k < LIMITS; k++)
        printf("%7.1f s", limits[k]);
    printf("\n");
}

/* ---- 1. The error on the screen before the INOP ------------------------------------------ */
typedef enum { ROLLS_OUT, ROLLS_OUT_LATER, TURN_BEGINS, GOES_ON, SCENARIOS } scenario_t;
static const char *const scenarioNames[SCENARIOS] = {"rolls out at once", "rolls out after 2 s", "turn begins",
                                                     "goes on turning"};

/* The receiver stops after a sentence. worst[k]: the largest bank error until limits[k] after it */
static void gps_stops(scenario_t what, double steep, int side, int gpsMs, double worst[LIMITS])
{
    const double step = 10.0 * STEP_MS / 1000; /* rolls with 10 deg/s */
    double b = 0;
    start(gpsMs, 0, 0);
    if (what != TURN_BEGINS)
        while (b < steep)
            fly(156, side * (b = fmin(steep, b + step)));
    for (int t = 0; t < 20000 || (flown - STEP_MS) % gpsMs != 0; t += STEP_MS)
        fly(156, side * b);
    gpsPeriodMs = 0;
    double w = 0;
    for (int t = STEP_MS, k = 0; k < LIMITS; t += STEP_MS)
    {
        if (what == ROLLS_OUT || (what == ROLLS_OUT_LATER && t > 2000))
            b = fmax(0, b - step);
        if (what == TURN_BEGINS)
            b = fmin(steep, b + step);
        fly(156, side * b);
        TEST_ASSERT_TRUE(shownValid);
        w = fmax(w, fabs(wrap(shownRoll - side * b)));
        if (t >= limits[k] * 1000)
            worst[k++] = w;
    }
}

void test_bank_error_before_the_inop(void)
{
    static const int periods[2] = {200, 1000};
    static const double steeps[2] = {23, 45};
    for (int g = 0; g < 2; g++)
        for (int s = 0; s < 2; s++)
        {
            char title[64];
            snprintf(title, sizeof(title), "GPS %d Hz, %.0f deg of bank", 1000 / periods[g], steeps[s]);
            print_limits(title);
            for (int what = 0; what < SCENARIOS; what++)
            {
                double right[LIMITS], left[LIMITS];
                gps_stops((scenario_t)what, steeps[s], 1, periods[g], right);
                gps_stops((scenario_t)what, steeps[s], -1, periods[g], left);
                printf("    %-26s", scenarioNames[what]);
                for (int k = 0; k < LIMITS; k++)
                    printf("%9.1f", fmax(right[k], left[k]));
                printf("\n");
                if (what == ROLLS_OUT && s == 0)
                {
                    TEST_ASSERT_TRUE_MESSAGE(right[LIMITS - 1] > 15, "5 s: over 15 degrees");
                    TEST_ASSERT_TRUE_MESSAGE(right[3] < 0.7 * right[LIMITS - 1], "2.5 s: clearly less");
                }
            }
        }
}

/* ---- 2. How many sentences in a row may be missing ------------------------------------------ */
/* RMC and GGA through the real parser, the age judged at the display's tick of 100 ms */
static void sentences(int64_t fixMs)
{
    char body[96], line[112];
    const int s = (int)(fixMs / 1000 % 36000), h = s / 3600, m = s / 60 % 60, c = (int)(fixMs % 1000 / 10);
    snprintf(body, sizeof(body), "GPRMC,%02d%02d%02d.%02d,A,4500.00000,N,00900.00000,E,156.0,90.00,301226,,,A", h, m, s % 60, c);
    snprintf(line, sizeof(line), "$%s*%02X\r\n", body, nmeaChecksum(body));
    NMEA_ParseBuffer((const uint8_t *)line, (int)strlen(line), RB01_GPS_PROTOCOL_UART);
}

static uint32_t dice;
static double chance(void)
{
    dice ^= dice << 13;
    dice ^= dice >> 17;
    dice ^= dice << 5;
    return dice / 4294967296.0;
}

typedef struct { int64_t due, fix; } pending_t;

/* A flight with a sentence every periodMs, each up to jitterMs late and lost with the chance `lost`; or, with
 * missing > 0, that many in a row lost once. Counts the times that the age passes each limit */
static void receiver(int periodMs, int jitterMs, double lost, int missing, int64_t durationMs, long inop[LIMITS])
{
    bool out[LIMITS] = {false};
    pending_t next = {0, 0};
    int64_t n = 0;
    memset(inop, 0, LIMITS * sizeof(inop[0]));
    RB02_GpsRate_Init(&GPSRealRate);
    /* the ticks and the seconds of the receiver have no common start: 37 ms */
    for (int64_t t = 0; t < durationMs; t += 100)
    {
        clockUs += 100000;
        host_stub_set_time_us(clockUs);
        while (next.due <= t)
        {
            const bool gone = missing > 0 ? (n >= 20 && n < 20 + missing) : (n > 0 && chance() < lost);
            if (!gone)
                sentences(next.fix);
            n++;
            next.fix = n * periodMs;
            next.due = next.fix + 37 + (int64_t)(chance() * jitterMs);
        }
        const int64_t age = clockUs - GPSLastSpeedKmhReceivedTick;
        for (int k = 0; k < LIMITS; k++)
        {
            const bool now = age > (int64_t)(limits[k] * 1000000);
            inop[k] += now && !out[k];
            out[k] = now;
        }
    }
}

void test_missing_sentences_before_the_inop(void)
{
    static const int periods[2] = {1000, 200};
    static const int lates[2] = {150, 400};
    int most[2][2][LIMITS];
    long inop[LIMITS];
    print_limits("sentences missing in a row");
    for (int g = 0; g < 2; g++)
        for (int l = 0; l < 2; l++)
        {
            int *m = most[g][l];
            memset(m, 0, sizeof(most[g][l]));
            for (int missing = 1; missing <= 30; missing++)
            {
                long any[LIMITS] = {0};
                for (int seed = 1; seed <= 40; seed++)
                {
                    dice = (uint32_t)seed * 2654435761u;
                    receiver(periods[g], lates[l], 0, missing, 40000, inop);
                    for (int k = 0; k < LIMITS; k++)
                        any[k] += inop[k];
                }
                for (int k = 0; k < LIMITS; k++)
                    if (any[k] == 0 && m[k] == missing - 1)
                        m[k] = missing;
            }
            printf("    %d Hz, up to %d ms late   ", 1000 / periods[g], lates[l]);
            for (int k = 0; k < LIMITS; k++)
                printf("%9d", m[k]);
            printf("\n");
        }
    TEST_ASSERT_EQUAL_INT_MESSAGE(1, most[0][1][3], "1 Hz, 2.5 s: one missing sentence is no INOP, two are");
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, most[0][0][1], "1 Hz, 1.5 s: each missing sentence is an INOP");
}

/* ---- 3. False INOP in an hour ------------------------------------------------------------------ */
static int hours = 5;

void test_false_inop_per_hour(void)
{
    static const int periods[2] = {1000, 200};
    static const double lost[4] = {0, 0.001, 0.01, 0.05};
    for (int g = 0; g < 2; g++)
    {
        char title[64];
        snprintf(title, sizeof(title), "false INOP per hour, %d Hz", 1000 / periods[g]);
        print_limits(title);
        for (int l = 0; l < 4; l++)
        {
            long inop[LIMITS];
            dice = 12345;
            receiver(periods[g], 150, lost[l], 0, hours * 3600000LL, inop);
            printf("    %4.1f %% lost              ", lost[l] * 100);
            for (int k = 0; k < LIMITS; k++)
                printf("%9.3f", inop[k] / (double)hours);
            printf("\n");
            if (l == 0)
                for (int k = 1; k < LIMITS; k++)
                    TEST_ASSERT_EQUAL_INT64_MESSAGE(0, inop[k], "no loss, no INOP");
        }
    }
}

int main(int argc, char **argv)
{
    /* no atoi() here either: digits only */
    if (argc > 1)
        for (hours = 0; *argv[1] >= '0' && *argv[1] <= '9'; argv[1]++)
            hours = hours * 10 + *argv[1] - '0';
    if (hours == 0)
        return 2;
    UNITY_BEGIN();
    RUN_TEST(test_bank_error_before_the_inop);
    RUN_TEST(test_missing_sentences_before_the_inop);
    RUN_TEST(test_false_inop_per_hour);
    return UNITY_END();
}
