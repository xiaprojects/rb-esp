/*
 * RBP-008: from a $RBCMD line on USB to the function of the button, main/RB/RB_CmdApply.c.
 *
 * Real: the parser, the queue, RB02_SharedSettings.c, RB02_Gyro.c with RB02_HeadingSource.c,
 * RB02_CompassService.c with a QMC5883P on the scripted bus, and QMI8658.c with a fake sensor.
 * Fake: what RB02.c does with the screens, at the end of the fakes below.
 * Which commands a variant obeys: RB_CmdGroups.c, compiled for the real templates (CMakeLists.txt).
 */
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "unity.h"
#include "host_stubs.h"
#include "nvs.h"
#include "fake_mag_bus.h"
#include "fake_qmi8658.h"
#include "madgwick.h"
#include "QMI8658.h"
#include "RB02_AttitudeMath.h"
#include "RB02_AttitudeSnapshot.h"
#include "RB02_CompassStore.h"
#include "RB_Mag.h"
#include "RB02_Config.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

/* What the device prints, line by line */
static char printed[1 << 17]; /* a calibration prints its samples too */
static int capture(const char *fmt, ...)
{
    size_t at = strlen(printed);
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(printed + at, sizeof(printed) - at, fmt, ap);
    va_end(ap);
    return n;
}
#define printf capture
#include "RB02_CompassService.c" /* for calState and settings */
#include "RB_CmdApply.c"
#undef printf

/* ---- Firmware globals ------------------------------------------------------ */
IMUdata Accel, Gyro, AccelFiltered, GyroFiltered, AccelFilteredWithoutPanelAlignment, AccelFilteredMax,
    GyroFilteredWithoutPanelAlignment, GyroBias, PanelAlignment;
float AttitudeBalanceAlpha = 1.0f / 250.0f, AttitudeBalanceAlphaAerobatics = 1.0f / 250.0f;
float GFactor, GFactorMax, GFactorMin;
float AttitudePitch, AttitudeRoll, AttitudeYaw, AttitudeYawDegreePerSecond;
float FilterMoltiplier, FilterMoltiplierOutput, FilterMoltiplierGyro;
float GPSLateralYAcceleration, GPSAccelerationForAttitudeCompensation, GPSLastTrack;
uint8_t GFactorDirty, EnableAttitudeMadgwick = 1, DriverLoopMilliseconds = 40, Operative_GPS, Operative_Attitude;
uint32_t SDCard_Size;
int64_t GPSLastSpeedKmhReceivedTick;
datetime_t datetime;
extern float accelScales, gyroScales;

uint8_t isKmh;
uint16_t degreeStart, degreeEnd, speedKtStart, speedKtEnd, speedWhite, speedGreen, speedYellow, speedRed;
float QNH;
static RB02_Status status;
RB02_Status *singletonConfig(void) { return &status; }

/* The bus of the service is the scripted one */
static int busRead(void *c, uint8_t a, uint8_t r, uint8_t *d, uint32_t n) { return fake_mag_bus.read(c, a, r, d, n); }
static int busWrite(void *c, uint8_t a, uint8_t r, const uint8_t *d, uint32_t n) { return fake_mag_bus.write(c, a, r, d, n); }
static void busDelay(void *c, uint32_t ms) { fake_mag_bus.delay_ms(c, ms); }
const rb_mag_bus_t RB_MagBus_ESP = {busRead, busWrite, busDelay, NULL};

/* ---- Fakes: the storage functions still in RB02.c and RB02_Setup.c ---------- */
static void put_u8(const char *key, uint8_t v)
{
    nvs_handle_t h;
    if (nvs_open("storage", NVS_READWRITE, &h) == ESP_OK)
        nvs_set_u8(h, key, v);
}
void nvsStorePCal() { put_u8("autoQNH", status.settingsAutoQNH); }
void nvsStoreQNHInches(uint8_t v) { put_u8("qnhInches", v); }
void nvsStoreSettingsEnableNMEAOutputChanged(uint8_t v) { put_u8("nmeaOut", v); }
void nvsStoreGyroCalibration() { put_u8("panAX", (uint8_t)PanelAlignment.x); }

/* ---- Fakes: RB02.c and the engine screen ------------------------------------ */
static int screen, backlight, qnhDrawn, settingsShown, emsKind;
static bool emsStores;
static RB04_EmsScale emsScale;
static int emsGauge;
static RB04_EmsLimits emsLimits;
static RB04_SetResult emsNumResult;
bool RB02_ShowScreen(const char *code)
{
    int tab = RB02_ScreenTab(code);
    if (tab >= 0)
        screen = tab;
    return tab >= 0;
}
void RB02_SetBacklight(uint8_t percent) { backlight = percent; }
void RB02_SetQNH(float hPa) { QNH = hPa; status.settingsAutoQNH = 0; }
void RB02_QNHUnitChanged(void) { qnhDrawn++; }
void RB02_CageStart(void) { QMI8658_GyroCalibrationStart(QMI8658_GYROCAL_MANUAL_WINDOWS); }
void RB02_ShowSettings(void) { settingsShown++; }
bool RB04_EMS_SetScale(RB04_EmsBarKind kind, const RB04_EmsScale *scale)
{
    if (!emsStores)
        return false;
    emsKind = kind;
    emsScale = *scale;
    return true;
}
RB04_SetResult RB04_EMS_SetLimits(RB04_EmsGauge gauge, const RB04_EmsLimits *limits)
{
    if (emsNumResult == RB04_SET_OK)
    {
        emsGauge = gauge;
        emsLimits = *limits;
    }
    return emsNumResult;
}

/* ---- The variants ----------------------------------------------------------- */
#define VARIANT(n) bool RB_Cmd_Obeys_##n(RB_CmdId id); uint16_t RB_Cmd_Groups_##n(void);
VARIANT(gps) VARIANT(mag) VARIANT(ems) VARIANT(traffic) VARIANT(slave) VARIANT(usb) VARIANT(usb40) VARIANT(light) VARIANT(nogps) VARIANT(off)
static bool (*obeys)(RB_CmdId);
bool RB_Cmd_Obeys(RB_CmdId id) { return obeys(id); }

/* ---- Steps ------------------------------------------------------------------- */
#define QMC 0x2C
static const RB02_CompassCal TRUTH = {.valid = true, .offset = {12, -8, 20}, .scale = {46, 46, 46}};
static RB02_CompassCal chipIs; /* what the chip reads: its offset and scale */
static int64_t clockUs;

/* A line, with its checksum, as RB_Usb.c gives it */
static const char *line(const char *body)
{
    static char buf[128];
    char head[112];
    snprintf(head, sizeof(head), "$RBCMD,%s", body);
    snprintf(buf, sizeof(buf), "%s*%02X", head, nmeaChecksum(head));
    return buf;
}
static void receive(const char *body)
{
    const char *l = line(body);
    RB_Cmd_Receive((const uint8_t *)l, (uint16_t)strlen(l));
}
static void loop(void) /* one turn of the driver task */
{
    clockUs += 40000;
    host_stub_set_time_us(clockUs);
    RB02_CompassService_Loop();
}
static void run(const char *body)
{
    printed[0] = 0;
    receive(body);
    RB_Cmd_Process();
    loop();
}
static const char *confirmation(const char *body)
{
    static char buf[REPLY_SIZE + 1];
    const char *l = line(body);
    TEST_ASSERT_GREATER_THAN(0, RB_Cmd_Confirm(buf, REPLY_SIZE, (const uint8_t *)l, (uint16_t)strlen(l)));
    return strcat(buf, "\n");
}
/* Exactly the confirmation, then exactly this reason */
static void expect(const char *body, const char *component, int level, const char *text)
{
    char want[256];
    snprintf(want, sizeof(want), "%s", confirmation(body));
    if (component != NULL)
    {
        char reply[REPLY_SIZE];
        snprintf(reply, sizeof(reply), "$RBDIA,%d,%s,%s", level, component, text);
        snprintf(want + strlen(want), sizeof(want) - strlen(want), "%s*%02X\n", reply, nmeaChecksum(reply));
    }
    TEST_ASSERT_EQUAL_STRING(want, printed);
}

/* All that a command can change */
typedef struct
{
    int kmh, inches, autoQNH, nmea, screen, backlight, source, mounting, calState, cage, emsKind, emsGauge;
    float qnh, roll, pitch, yaw, skew;
    uint16_t dial[8], next[8];
    RB04_EmsScale ems;
    RB04_EmsLimits limits;
} State;
static State now(void)
{
    State s;
    memset(&s, 0, sizeof(s));
    s.kmh = isKmh;
    s.inches = status.qnhIsInInches;
    s.autoQNH = status.settingsAutoQNH;
    s.nmea = status.settingsEnableNMEAOutput;
    s.screen = screen;
    s.backlight = backlight;
    s.source = status.ui.Gyro.headingSource.mode;
    s.mounting = settings.mounting;
    s.calState = calState;
    s.cage = QMI8658_GyroCalibrationActive();
    s.emsKind = emsKind;
    s.qnh = QNH;
    s.roll = PanelAlignment.x;
    s.pitch = PanelAlignment.y;
    s.yaw = PanelAlignment.z;
    s.skew = settings.mountSkewDeg;
    const uint16_t d[8] = {degreeStart, degreeEnd, speedKtStart, speedKtEnd, speedWhite, speedGreen, speedYellow, speedRed};
    memcpy(s.dial, d, sizeof(d));
    RB02_SpeedDial_Get(s.next);
    s.ems = emsScale;
    s.emsGauge = emsGauge;
    s.limits = emsLimits;
    return s;
}
#define SAME(want)                                    \
    do                                                \
    {                                                 \
        State got_ = now();                           \
        TEST_ASSERT_EQUAL_MEMORY(&(want), &got_, sizeof(State)); \
    } while (0)

static void chip(bool fitted)
{
    fake_mag_bus_reset();
    if (fitted)
    {
        fake_mag_bus_add(QMC);
        fake_mag_bus_set_reg(QMC, 0x00, 0x80);
        fake_mag_bus_set_reg(QMC, 0x09, 0x01);
        fake_mag_bus_set_reg(QMC, 0x02, 0x03);
    }
    pendingCommands = pendingMounting = 0;
    calState = RB02_COMPASS_CAL_IDLE;
    RB02_CompassService_Init();
    loop();
}

void setUp(void)
{
    obeys = RB_Cmd_Obeys_gps;
    host_stub_nvs_reset(1);
    host_stub_lvgl_reset();
    memset(&status, 0, sizeof(status));
    memset(&PanelAlignment, 0, sizeof(PanelAlignment));
    memset(&GyroBias, 0, sizeof(GyroBias));
    isKmh = 0;
    degreeStart = 0; degreeEnd = 320; speedKtStart = 0; speedKtEnd = 200;
    speedWhite = 60; speedGreen = 105; speedYellow = 225; speedRed = 315;
    RB02_SpeedDial_DropNext();
    QNH = 1013;
    Operative_GPS = 0;
    Operative_Attitude = 1;
    screen = 0; backlight = 100; qnhDrawn = settingsShown = 0; emsKind = -1; emsStores = true;
    memset(&emsScale, 0, sizeof(emsScale));
    emsGauge = -1; emsNumResult = RB04_SET_OK;
    memset(&emsLimits, 0, sizeof(emsLimits));
    RB_Cmd cmd;
    while (take(&cmd)) {}
    cageAsked = false;
    for (int k = 0; k < RB02_SCREEN_CODES_MAX; k++)
        RB02_ScreenCodeRegister(k, NULL);
    RB02_ScreenCodeRegister(0, "SPD");
    RB02_ScreenCodeRegister(1, "ALT");
    RB02_ScreenCodeRegister(2, "TRK");
    chipIs = TRUTH;
    AttitudePitch = AttitudeRoll = AttitudeYaw = 0;
    chip(true);
    RB02_Gyro_CreateScreen(lv_obj_create(NULL));
    fake_qmi8658_reset();
    QMI8658_Init();
    QMI8658_GyroCalibrationTakeEvent(NULL);
    printed[0] = 0;
}
void tearDown(void) {}

static void quiet_calibration_off(void)
{
    /* No interface stops a calibration: let it end, standing still */
    for (int i = 0; i < 300 && QMI8658_GyroCalibrationActive(); i++)
    {
        clockUs += 40000;
        host_stub_set_time_us(clockUs);
        fake_qmi8658_set_raw((int16_t)lrintf(1 / accelScales), (int16_t)(i & 1), 0, 0, 0, 0);
        QMI8658_Loop();
    }
    TEST_ASSERT_FALSE(QMI8658_GyroCalibrationActive());
}

/* ---- each command: its value, nothing else, and the flash once ---------------- */

/* Covers: RBP-008-30, RBP-008-36 */
static void once(const char *body, State want, int stored)
{
    TEST_MESSAGE(body);
    int before = host_stub_nvs_writes();
    run(body);
    expect(body, NULL, 0, NULL);
    SAME(want);
    int after = host_stub_nvs_writes();
    TEST_ASSERT_EQUAL_INT_MESSAGE(stored, after > before, body);
    run(body);
    expect(body, NULL, 0, NULL);
    SAME(want);
    TEST_ASSERT_EQUAL_INT_MESSAGE(after, host_stub_nvs_writes(), body);
}

void test_each_setting_changes_its_value_and_nothing_else(void)
{
    nvsStorePCal(); /* the automatic QNH is stored, as off */
    State s = now();
    s.screen = 1; once("SCR,ALT", s, 0);
    s.backlight = 0; once("LIGHT,0", s, 0);
    s.backlight = 60; once("LIGHT,60", s, 0);
    s.kmh = 1; once("UNITSPD,KMH", s, 1);
    s.kmh = 0; once("UNITSPD,KT", s, 1);
    s.inches = 1; once("UNITQNH,INHG", s, 1);
    TEST_ASSERT_EQUAL_INT(2, qnhDrawn);
    s.inches = 0; once("UNITQNH,HPA", s, 1);
    s.autoQNH = 1; once("QNHAUTO,1", s, 1);
    s.qnh = 1021.5f; s.autoQNH = 0; once("QNH,1021.5", s, 0);
    s.roll = 1.5f; s.pitch = -2; s.yaw = 64; once("PANEL,1.5,-2,64", s, 1);
    s.nmea = 1; once("NMEAOUT,1", s, 1);
    s.nmea = 0; once("NMEAOUT,0", s, 1);
    s.mounting = 47; once("MAGMOUNT,47", s, 1);
    s.mounting = 0; once("MAGMOUNT,0", s, 1);
    s.source = RB02_HDG_SRC_MAG; once("HDG,MAG", s, 1);
    s.source = RB02_HDG_SRC_GYR; once("HDG,GYR", s, 1);
    s.source = RB02_HDG_SRC_TRK; once("HDG,TRK", s, 1);
    s.calState = RB02_COMPASS_CAL_COLLECTING; once("MAGCAL,GROUND", s, 0);
    TEST_ASSERT_TRUE(calGround && !calLevel);
    once("MAGCAL,LEVEL", s, 0);
    TEST_ASSERT_TRUE(calLevel);
    once("MAGCAL,START", s, 0);
    TEST_ASSERT_TRUE(!calGround && !calLevel);
    s.calState = RB02_COMPASS_CAL_IDLE; once("MAGCAL,CANCEL", s, 0);
    s.cage = 1; once("CAGE", s, 0);
    quiet_calibration_off();
}

/* The widgets of the settings screen follow, or the next touch writes the old value. Covers: RBP-008-30 */
void test_the_settings_screen_follows(void)
{
    static const char *const bodies[] = {"UNITSPD,KMH", "UNITQNH,INHG", "QNH,1000", "QNHAUTO,1", "PANEL,1,2,3",
                                         "NMEAOUT,1", "ARC,0,300,0,160,60,90,210,300"};
    for (unsigned i = 0; i < sizeof(bodies) / sizeof(bodies[0]); i++)
    {
        settingsShown = 0;
        run(bodies[i]);
        TEST_ASSERT_EQUAL_INT_MESSAGE(1, settingsShown, bodies[i]);
    }
}

/* QNH by hand turns the automatic one off in RAM only: QNHAUTO,0 after it must still reach the flash. Covers: RBP-008-30 */
void test_qnhauto_off_after_a_qnh_is_stored(void)
{
    run("QNHAUTO,1");
    run("QNH,1000");
    run("QNHAUTO,0");
    uint8_t stored = 9;
    TEST_ASSERT_EQUAL_INT(ESP_OK, nvs_get_u8(1, "autoQNH", &stored));
    TEST_ASSERT_EQUAL_INT(0, stored);
}

/* ---- refused ------------------------------------------------------------------ */

/* Covers: RBP-008-38 */
void test_a_screen_this_variant_lacks(void)
{
    State s = now();
    run("SCR,EMS");
    expect("SCR,EMS", "SYS", 1, "no screen");
    SAME(s);
}

static void quick_driver(float yawRate)
{
    clockUs += 40000;
    host_stub_set_time_us(clockUs);
    static int k;
    k++;
    fake_qmi8658_set_raw((int16_t)lrintf(1 / accelScales), (int16_t)(k & 1), 0, (int16_t)lrintf(yawRate / gyroScales), 0, 0);
    QMI8658_Loop();
    /* as rb_increase_lvgl_tick() */
    RB02_GyroCal window;
    QMI8658_GyroCalEvent e = QMI8658_GyroCalibrationTakeEvent(&window);
    if (e == QMI8658_GYROCAL_EVENT_ACCEPTED || e == QMI8658_GYROCAL_EVENT_GAVE_UP)
        RB_Cmd_CageEnded(e == QMI8658_GYROCAL_EVENT_ACCEPTED, RB02_GyroCal_ReasonText(window.reason));
}

/* Covers: RBP-008-34, RBP-008-38 */
void test_cage_while_rotating_gives_up_and_says_why(void)
{
    GyroBias.x = -0.2f;
    run("CAGE");
    expect("CAGE", NULL, 0, NULL);
    for (int i = 0; i < 1000 && QMI8658_GyroCalibrationActive(); i++)
        quick_driver(20);
    TEST_ASSERT_FALSE(QMI8658_GyroCalibrationActive());
    expect("CAGE", "ATT", 1, "turning");
    TEST_ASSERT_EQUAL_FLOAT(-0.2f, GyroBias.x);
    TEST_ASSERT_EQUAL_FLOAT(0, GyroBias.y);
}

/* Covers: RBP-008-30 */
void test_cage_standing_still(void)
{
    run("CAGE");
    for (int i = 0; i < 1000 && QMI8658_GyroCalibrationActive(); i++)
        quick_driver(0.5f);
    expect("CAGE", "ATT", 0, "gyro calibrated");
    TEST_ASSERT_FLOAT_WITHIN(0.05f, -0.5f, GyroBias.x);
}

/* The boot and the button print nothing new */
void test_a_calibration_no_command_asked_for_is_silent(void)
{
    QMI8658_GyroCalibrationStart(QMI8658_GYROCAL_MANUAL_WINDOWS);
    for (int i = 0; i < 1000 && QMI8658_GyroCalibrationActive(); i++)
        quick_driver(0);
    TEST_ASSERT_FALSE(QMI8658_GyroCalibrationActive());
    TEST_ASSERT_EQUAL_STRING("", printed);
}

/* Covers: RBP-008-38 */
void test_magcal_without_a_chip(void)
{
    chip(false);
    static const char *const bodies[] = {"MAGCAL,START", "MAGCAL,GROUND", "MAGCAL,LEVEL", "MAGCAL,ACCEPT", "MAGCAL,CANCEL"};
    State s = now();
    for (unsigned i = 0; i < 5; i++)
    {
        run(bodies[i]);
        expect(bodies[i], "MAG", 1, "no compass chip");
        SAME(s);
    }
}

void test_a_chip_lost_during_a_calibration_can_still_be_cancelled(void)
{
    run("MAGCAL,GROUND");
    fake_mag_bus_fail(QMC, true);
    for (int i = 0; i < 10; i++)
        loop();
    RB02_CompassSnapshot s;
    RB02_CompassService_Snapshot(&s);
    TEST_ASSERT_FALSE(s.chipPresent);
    run("MAGCAL,CANCEL");
    expect("MAGCAL,CANCEL", NULL, 0, NULL);
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_CAL_IDLE, calState);
}

/* Covers: RBP-008-34, RBP-008-38 */
void test_magcal_accept_needs_a_finished_fit(void)
{
    static const RB02_CompassCalState not_yet[] = {RB02_COMPASS_CAL_IDLE, RB02_COMPASS_CAL_COLLECTING,
                                                   RB02_COMPASS_CAL_FIT_REJECTED, RB02_COMPASS_CAL_SWING};
    for (unsigned i = 0; i < 4; i++)
    {
        calState = not_yet[i];
        loop();
        run("MAGCAL,ACCEPT");
        expect("MAGCAL,ACCEPT", "MAG", 1, "no calibration to accept");
        TEST_ASSERT_FALSE(settings.cal.valid);
    }
    calState = RB02_COMPASS_CAL_FIT_READY;
    fitCal = (RB02_CompassCal){.valid = true, .offset = {1, 2, 3}, .scale = {1, 1, 1}};
    loop();
    run("MAGCAL,ACCEPT");
    expect("MAGCAL,ACCEPT", NULL, 0, NULL);
    TEST_ASSERT_TRUE(settings.cal.valid);
    TEST_ASSERT_EQUAL_FLOAT(2, settings.cal.offset[1]);
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_CAL_IDLE, calState);
}

/* ACCEPT then CANCEL, both before the driver task runs: the service takes CANCEL first. Covers: RBP-008-30 */
void test_compass_commands_keep_their_order(void)
{
    calState = RB02_COMPASS_CAL_FIT_READY;
    fitCal = (RB02_CompassCal){.valid = true, .offset = {1, 2, 3}, .scale = {1, 1, 1}};
    loop();
    receive("MAGCAL,ACCEPT");
    receive("MAGCAL,CANCEL");
    for (int i = 0; i < 2; i++)
    {
        RB_Cmd_Process();
        loop();
    }
    TEST_ASSERT_TRUE(settings.cal.valid);
}

/* ---- how a compass calibration ends: RBP-021-20 --------------------------------- */

/* One turn of the driver task with the unit in this attitude */
static void stand(double heading, double pitch, double roll)
{
    const double d = 0.017453292519943295, dip = 59 * d;
    double h = heading * d, p = pitch * d, r = roll * d;
    double a[3] = {cos(h) * cos(dip), -sin(h) * cos(dip), sin(dip)};
    double b[3] = {cos(p) * a[0] - sin(p) * a[2], a[1], sin(p) * a[0] + cos(p) * a[2]};
    double body[3] = {b[0], cos(r) * b[1] + sin(r) * b[2], -sin(r) * b[1] + cos(r) * b[2]};
    float m[3][3];
    RB02_Compass_MountMatrix(RB02_COMPASS_MOUNTING_DEFAULT, m);
    static int k;
    k++;
    for (int c = 0; c < 3; c++)
    {
        double chip = m[0][c] * body[0] + m[1][c] * body[1] + m[2][c] * body[2];
        double ut = chip * chipIs.scale[c] + chipIs.offset[c] + ((k + c) % 3) * 0.05; /* never frozen */
        int16_t raw = (int16_t)lrint(ut * 37.5);
        fake_mag_bus_set_reg(QMC, (uint8_t)(1 + 2 * c), (uint8_t)(raw & 0xFF));
        fake_mag_bus_set_reg(QMC, (uint8_t)(2 + 2 * c), (uint8_t)((uint16_t)raw >> 8));
    }
    AttitudeYaw = (float)-heading;
    AttitudePitch = (float)pitch;
    AttitudeRoll = (float)roll;
    loop();
}
/* A turn left and one right, banked, until the samples are complete */
static void turn_banked(void)
{
    for (int side = -1; side <= 1; side += 2)
    {
        for (int i = -60; i < 0 && calState == RB02_COMPASS_CAL_COLLECTING; i++)
            stand(0, 0, side < 0 ? -30 : i + 30); /* rolls over slowly between the turns */
        for (int i = 0; i < 2400 && calState == RB02_COMPASS_CAL_COLLECTING; i++)
            stand(side * i * 0.15, 8 * sin(i * 0.007854), side * 30);
    }
}
static void turn_flat(void)
{
    for (int i = 0; i <= 900 && calState == RB02_COMPASS_CAL_COLLECTING && !levelRocking; i++)
        stand(i * 0.5, 1.5 * sin(i * 0.05), 1.5 * cos(i * 0.03));
}
static void tilt_all_ways(void)
{
    for (int i = 0; i < 4000 && calState == RB02_COMPASS_CAL_COLLECTING; i++)
        stand(i * 0.3, 25 * sin(i * 0.02), 25 * cos(i * 0.02));
}

/* The $RBDIA of the compass among all that was printed: exactly this one, or none (NULL) */
static void told(int level, const char *text)
{
    static char got[1024];
    char want[REPLY_SIZE + 8] = "";
    got[0] = 0;
    for (const char *p = printed; (p = strstr(p, "$RBDIA,")) != NULL; p++)
        if (strncmp(p + 8, ",MAG,", 5) == 0)
            strncat(got, p, strcspn(p, "\n") + 1);
    if (text != NULL)
    {
        snprintf(want, sizeof(want), "$RBDIA,%d,MAG,%s", level, text);
        snprintf(want + strlen(want), 6, "*%02X\n", nmeaChecksum(want));
        TEST_ASSERT_LESS_OR_EQUAL_INT_MESSAGE(62, strlen(text), "RB-01 cuts it");
        TEST_ASSERT_NULL(strpbrk(text, ",*$"));
    }
    TEST_ASSERT_EQUAL_STRING(want, got);
}
static void more_turns(void)
{
    for (int i = 0; i < 200; i++)
        stand(i, 0, 20);
}
/* As run(), and forgets what was printed. The unit stands where the next turn starts: the field does not jump */
static void begin(const char *body)
{
    bool level = strcmp(body, "MAGCAL,LEVEL") == 0;
    for (int i = 0; i < 40; i++)
        stand(0, 0, level ? 1.5 : -30);
    printed[0] = 0;
    run(body);
    expect(body, NULL, 0, NULL);
    printed[0] = 0;
}

/* Covers: RBP-021-20 */
void test_a_good_ground_calibration_says_that_it_waits_for_accept(void)
{
    begin("MAGCAL,GROUND");
    turn_banked();
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_CAL_FIT_READY, calState);
    told(0, "calibration OK; ACCEPT to keep it");
    more_turns();
    told(0, "calibration OK; ACCEPT to keep it"); /* once */
    TEST_ASSERT_FALSE(settings.cal.valid);
    printed[0] = 0;
    run("MAGCAL,ACCEPT");
    expect("MAGCAL,ACCEPT", NULL, 0, NULL); /* the right time to say it: ACCEPT is not refused */
    TEST_ASSERT_TRUE(settings.cal.valid);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 12, settings.cal.offset[0]);
    more_turns();
    told(0, NULL);
}

/* Covers: RBP-021-20 */
void test_an_inflight_calibration_says_how_it_ended(void)
{
    begin("MAGCAL,START");
    turn_banked(); /* no GPS speed: no samples */
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_CAL_COLLECTING, calState);
    told(0, NULL);
    Operative_GPS = 1;
    status.NMEA_DATA.speed = 180;
    turn_banked();
    told(0, "calibration OK; ACCEPT to keep it");
}

/* Covers: RBP-021-20 */
void test_a_failed_calibration_says_why(void)
{
    chipIs.scale[2] = 1; /* a dead axis */
    begin("MAGCAL,GROUND");
    turn_banked();
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_CAL_FIT_REJECTED, calState);
    told(1, "calibration failed: Z AXIS NOT MOVING");
    more_turns();
    told(1, "calibration failed: Z AXIS NOT MOVING");
    /* The next one speaks again, also with the same reason */
    begin("MAGCAL,GROUND");
    turn_banked();
    told(1, "calibration failed: Z AXIS NOT MOVING");
}

/* The flat turn alone is not the end. Covers: RBP-021-20 */
void test_a_level_calibration_speaks_after_the_rocking(void)
{
    begin("MAGCAL,LEVEL");
    turn_flat();
    TEST_ASSERT_TRUE(levelRocking);
    told(0, NULL);
    tilt_all_ways();
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_CAL_FIT_READY, calState);
    told(0, "level calibration OK; ACCEPT to keep it");
}

/* Covers: RBP-021-20 */
void test_a_failed_level_calibration_says_why(void)
{
    begin("MAGCAL,LEVEL");
    turn_flat();
    chipIs.offset[0] += 40; /* iron came near after the turn */
    tilt_all_ways();
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_CAL_FIT_REJECTED, calState);
    told(1, "level calibration failed: TILT UNCLEAR");
}

/* The buttons of the Setup page. Covers: RBP-021-20 */
void test_a_calibration_from_the_screen_speaks_too(void)
{
    begin("MAGCAL,CANCEL");
    RB02_CompassService_Command(RB02_COMPASS_CMD_CAL_START_GROUND);
    loop();
    turn_banked();
    told(0, "calibration OK; ACCEPT to keep it");
    RB02_CompassService_Command(RB02_COMPASS_CMD_CAL_ACCEPT);
    loop();
    printed[0] = 0;
    /* A swing with two points: ACCEPT ends it, a second one keeps it */
    RB02_CompassService_Command(RB02_COMPASS_CMD_SWING_START);
    loop();
    for (int point = 0; point < 2; point++)
    {
        for (int i = 0; i < 60; i++)
            stand(point * 90, 0, 0);
        RB02_CompassService_Command(RB02_COMPASS_CMD_SWING_MARK);
        for (int i = 0; i < 60; i++)
            stand(point * 90, 0, 0);
    }
    TEST_ASSERT_EQUAL_INT(2, swingNext);
    told(0, NULL);
    RB02_CompassService_Command(RB02_COMPASS_CMD_CAL_ACCEPT);
    loop();
    told(0, "swing OK; ACCEPT to keep it");
}

/* Covers: RBP-021-20 */
void test_nothing_is_said_after_a_cancel(void)
{
    begin("MAGCAL,GROUND");
    for (int i = 0; i < 1000; i++)
        stand(-i * 0.15, 0, -30);
    begin("MAGCAL,CANCEL");
    turn_banked();
    more_turns();
    told(0, NULL);
    /* A result that was waiting */
    begin("MAGCAL,GROUND");
    turn_banked();
    begin("MAGCAL,CANCEL");
    more_turns();
    told(0, NULL);
}

/* CANCEL arrives while the driver task computes the fit: the confirmation is out already */
void test_a_cancel_that_meets_the_result(void)
{
    calState = RB02_COMPASS_CAL_FIT_READY;
    RB02_CompassService_Command(RB02_COMPASS_CMD_CAL_CANCEL);
    tell_result();
    told(0, NULL);
    loop();
    TEST_ASSERT_EQUAL_INT(RB02_COMPASS_CAL_IDLE, calState);
    more_turns();
    told(0, NULL);
}

/* Covers: RBP-021-20 */
void test_started_twice_speaks_once(void)
{
    begin("MAGCAL,GROUND");
    for (int i = 0; i < 1000; i++)
        stand(-i * 0.15, 0, -30);
    begin("MAGCAL,GROUND");
    turn_banked();
    told(0, "calibration OK; ACCEPT to keep it");
    /* Started again with a result waiting: a new result, a new message */
    begin("MAGCAL,GROUND");
    told(0, NULL);
    turn_banked();
    told(0, "calibration OK; ACCEPT to keep it");
}

/* Covers: RBP-008-30 */
void test_magmount_clears_the_skew(void)
{
    static const struct { const char *body; int mounting; } cases[] = {{"MAGMOUNT,47", 47}, {"MAGMOUNT,0", 0}, {"MAGMOUNT,0", 0}};
    for (unsigned i = 0; i < 3; i++)
    {
        settings.mountSkewDeg = 12; /* a swing found it */
        run(cases[i].body);
        TEST_ASSERT_EQUAL_INT(cases[i].mounting, settings.mounting);
        TEST_ASSERT_EQUAL_FLOAT(0, settings.mountSkewDeg);
        RB02_CompassSettings stored;
        TEST_ASSERT_TRUE(RB02_CompassStore_Load(&stored));
        TEST_ASSERT_EQUAL_INT(cases[i].mounting, stored.mounting);
        TEST_ASSERT_EQUAL_FLOAT(0, stored.mountSkewDeg);
    }
}

/* ---- HDG ---------------------------------------------------------------------- */

static void gyro_yaw(float yaw)
{
    AttitudeYaw = yaw;
    RB02_Attitude_Publish(1, 1);
}

/* Covers: RBP-008-30 */
void test_hdg_all_nine_changes(void)
{
    static const char *const names[] = {"HDG,MAG", "HDG,TRK", "HDG,GYR"};
    RB02_HeadingSource *source = &status.ui.Gyro.headingSource;
    Operative_GPS = 1;
    status.NMEA_DATA.speed = 200;
    for (int from = 0; from < 3; from++)
        for (int to = 0; to < 3; to++)
        {
            run(names[from]);
            TEST_ASSERT_EQUAL_INT(from, source->mode);
            status.NMEA_DATA.cog = 90;
            gyro_yaw(-200);
            RB02_Gyro_Tick(&status.ui.Gyro);
            if (from == RB02_HDG_SRC_MAG)
                source->lastShown = 33; /* the compass showed it: nothing like the GPS track */
            int shown = source->lastShown;
            run(names[to]);
            expect(names[to], NULL, 0, NULL);
            TEST_ASSERT_EQUAL_INT(to, source->mode);
            TEST_ASSERT_TRUE(source->chosen);
            TEST_ASSERT_EQUAL_INT(to, RB02_CompassStore_LoadHeadingSource());
            TEST_ASSERT_EQUAL_INT(source->gyroCorrection, status.ui.Gyro.AttitudeYawCorrection);
            if (to == RB02_HDG_SRC_GYR)
            {
                RB02_Gyro_Tick(&status.ui.Gyro);
                TEST_ASSERT_EQUAL_INT_MESSAGE(shown, source->lastShown, "the card jumped");
            }
        }
}

/* #185: the command is obeyed, and the page says that there is no heading */
void test_hdg_gyr_without_an_attitude(void)
{
    RB02_HeadingSource *source = &status.ui.Gyro.headingSource;
    Operative_GPS = 1;
    status.NMEA_DATA.speed = 200;
    status.NMEA_DATA.cog = 90;
    run("HDG,TRK");
    RB02_Gyro_Tick(&status.ui.Gyro);
    Operative_Attitude = 0;
    run("HDG,GYR");
    expect("HDG,GYR", NULL, 0, NULL);
    TEST_ASSERT_TRUE_MESSAGE(RB02_Gyro_Tick(&status.ui.Gyro), "no INOP");
    Operative_Attitude = 1;
    TEST_ASSERT_FALSE(RB02_Gyro_Tick(&status.ui.Gyro));
    TEST_ASSERT_TRUE(source->gyroLost);
    /* The track and back aligns it */
    run("HDG,TRK");
    RB02_Gyro_Tick(&status.ui.Gyro);
    run("HDG,GYR");
    RB02_Gyro_Tick(&status.ui.Gyro);
    TEST_ASSERT_FALSE(source->gyroLost);
    TEST_ASSERT_EQUAL_INT(90, source->lastShown);
}

/* Covers: RBP-008-38 */
void test_hdg_a_source_this_build_lacks(void)
{
    RB02_HeadingSource *source = &status.ui.Gyro.headingSource;
    RB02_HeadingSource_Init(source, true, RB02_HDG_SRC_UNSET, false);
    RB02_HeadingSource_WithoutGps(source);
    run("HDG,TRK");
    expect("HDG,TRK", "TRK", 1, "no such heading source");
    TEST_ASSERT_EQUAL_INT(RB02_HDG_SRC_MAG, source->mode);
    TEST_ASSERT_FALSE(source->chosen);
    RB02_HeadingSource_Init(source, false, RB02_HDG_SRC_UNSET, false);
    run("HDG,MAG");
    expect("HDG,MAG", "TRK", 1, "no such heading source");
    TEST_ASSERT_EQUAL_INT(RB02_HDG_SRC_TRK, source->mode);
    TEST_ASSERT_EQUAL_INT(RB02_HDG_SRC_UNSET, RB02_CompassStore_LoadHeadingSource());
}

/* The screen moved to MAG by itself, which is not stored: the command is. Covers: RBP-008-30 */
void test_hdg_stores_what_the_screen_chose_by_itself(void)
{
    status.ui.Gyro.headingSource.mode = RB02_HDG_SRC_MAG;
    status.ui.Gyro.headingSource.chosen = true;
    run("HDG,MAG");
    TEST_ASSERT_EQUAL_INT(RB02_HDG_SRC_MAG, RB02_CompassStore_LoadHeadingSource());
}

/* ---- ARC ---------------------------------------------------------------------- */

static void stored_dial_is(int a, int b, int c, int d, int w, int g, int y, int r)
{
    static const char *const keys[] = {"degreeStart", "degreeEnd", "speedKtStart", "speedKtEnd",
                                       "speedWhite", "speedGreen", "speedYellow", "speedRed"};
    const int want[] = {a, b, c, d, w, g, y, r};
    for (int k = 0; k < 8; k++)
    {
        uint16_t v = 9999;
        TEST_ASSERT_EQUAL_INT_MESSAGE(ESP_OK, nvs_get_u16(1, keys[k], &v), keys[k]);
        TEST_ASSERT_EQUAL_INT_MESSAGE(want[k], v, keys[k]);
    }
}
#define NEW_DIAL "ARC,10,300,20,165,60,90,210,290"
static void old_dial_in_use(void)
{
    const uint16_t want[] = {0, 320, 0, 200, 60, 105, 225, 315};
    TEST_ASSERT_EQUAL_MEMORY(want, now().dial, sizeof(want));
}

/* Covers: RBP-008-30 */
void test_arc_waits_for_the_next_power_on(void)
{
    State s = now();
    const uint16_t next8[8] = {10, 300, 20, 165, 60, 90, 210, 290};
    memcpy(s.next, next8, sizeof(next8));
    for (int i = 0; i < 2; i++)
    {
        int before = host_stub_nvs_writes();
        run(NEW_DIAL);
        expect(NEW_DIAL, "SPD", 0, "dial changes at the next power-on");
        SAME(s);
        stored_dial_is(10, 300, 20, 165, 60, 90, 210, 290);
        TEST_ASSERT_EQUAL_INT(i == 0, host_stub_nvs_writes() > before);
    }
}

/* Covers: RBP-008-30 */
void test_unitspd_after_arc_keeps_the_new_dial(void)
{
    run(NEW_DIAL);
    run("UNITSPD,KMH");
    stored_dial_is(10, 300, 20, 165, 60, 90, 210, 290);
    old_dial_in_use();
    uint8_t kmh = 0;
    nvs_get_u8(1, "isKmh", &kmh);
    TEST_ASSERT_EQUAL_INT(1, kmh);
}

/* Covers: RBP-008-30 */
void test_a_slider_after_arc_changes_only_its_value(void)
{
    run(NEW_DIAL);
    /* The sliders stand on the new dial, in their steps of 15 and 10: 10 reads 0, 165 reads 160 */
    const uint16_t sliders[8] = {0, 300, 20, 160, 60, 90, 225, 285};
    RB02_SpeedDial_FromSliders(sliders, RB02_DIAL_YELLOW);
    stored_dial_is(10, 300, 20, 165, 60, 90, 225, 290);
    old_dial_in_use();
}

void test_a_slider_without_arc_is_as_it_was(void)
{
    const uint16_t sliders[8] = {15, 300, 10, 160, 60, 90, 225, 285};
    RB02_SpeedDial_FromSliders(sliders, RB02_DIAL_YELLOW);
    TEST_ASSERT_EQUAL_MEMORY(sliders, now().dial, sizeof(sliders));
    stored_dial_is(15, 300, 10, 160, 60, 90, 225, 285);
}

void test_back_to_defaults_forgets_the_dial_that_waits(void)
{
    run(NEW_DIAL);
    RB02_SpeedDial_DropNext(); /* as VendorMakeDefaultsDefault() */
    nvsStoreSpeedArc();
    stored_dial_is(0, 320, 0, 200, 60, 105, 225, 315);
}

/* ---- the engine ----------------------------------------------------------------- */

/* Covers: RBP-008-30, RBP-008-38 */
void test_emsbar(void)
{
    obeys = RB_Cmd_Obeys_ems;
    State s = now();
    s.emsKind = RB04_EMS_EGT;
    s.ems = (RB04_EmsScale){400, 950, 410, 850, 880};
    run("EMSBAR,EGT,400,950,410,850,880");
    expect("EMSBAR,EGT,400,950,410,850,880", NULL, 0, NULL);
    SAME(s);
    emsStores = false;
    run("EMSBAR,CHT,40,170,40,135,150");
    expect("EMSBAR,CHT,40,170,40,135,150", "CHT", 1, "not stored");
    run("EMSBAR,EGT,400,900,400,850,880");
    expect("EMSBAR,EGT,400,900,400,850,880", "EGT", 1, "not stored");
    SAME(s);
}

/* Covers: RBP-008-30, RBP-008-35, RBP-008-38 */
void test_emsnum(void)
{
    static const struct { const char *name, *limits; RB04_EmsLimits want; } G[RB04_GAUGES] = {
        [RB04_OILT] = {"OILT", "50,90,110,140", {50, 90, 110, 140}}, [RB04_OILP] = {"OILP", "25,55,95,95", {25, 55, 95, 95}},
        [RB04_RPM] = {"RPM", "0,1400,5500,5800", {0, 1400, 5500, 5800}}, [RB04_MAP] = {"MAP", "0,0,255,255", {0, 0, 255, 255}},
        [RB04_VOLT] = {"VOLT", "12.0,13.0,14.8,15.5", {120, 130, 148, 155}}};
    obeys = RB_Cmd_Obeys_ems;
    for (int g = 0; g < RB04_GAUGES; g++)
    {
        char body[48];
        snprintf(body, sizeof(body), "EMSNUM,%s,%s", G[g].name, G[g].limits);
        State s = now();
        emsNumResult = RB04_SET_NOT_STORED;
        run(body);
        expect(body, G[g].name, 1, "not stored");
        emsNumResult = RB04_SET_NOT_SHOWN;
        run(body);
        expect(body, G[g].name, 1, "not shown");
        SAME(s);
        emsNumResult = RB04_SET_OK;
        s.emsGauge = g;
        s.limits = G[g].want;
        run(body);
        expect(body, NULL, 0, NULL);
        SAME(s);
    }
    State s = now();
    run("EMSNUM,OILT,50,120,110,140"); /* not in order: dropped */
    TEST_ASSERT_EQUAL_STRING("", printed);
    obeys = RB_Cmd_Obeys_gps; /* no engine: an unknown command */
    run("EMSNUM,OILP,25,55,95,95");
    TEST_ASSERT_EQUAL_STRING("", printed);
    SAME(s);
}

/* ---- lines and queue --------------------------------------------------------------- */

/* Covers: RBP-008-30, RBP-008-36 */
void test_a_dropped_line_is_silent(void)
{
    static const char *const lines[] = {
        "$RBCMD,LIGHT,60*03", "$RBCMD,LIGHT,60", "$RBCMD,LIGHT,101*34", "$RBCMD,LIGHT*2E", "$RBCMD,NOPE,1*00",
        "Slave Data: $RBCMD;LIGHT;60*02", "$RBATT,1,2,3", "", "hello",
    };
    State s = now();
    for (unsigned i = 0; i < sizeof(lines) / sizeof(lines[0]); i++)
    {
        RB_Cmd_Receive((const uint8_t *)lines[i], (uint16_t)strlen(lines[i]));
        RB_Cmd_Process();
        loop();
        TEST_ASSERT_EQUAL_STRING_MESSAGE("", printed, lines[i]);
        SAME(s);
    }
    /* A good command that this variant does not obey is unknown to it */
    run("EMSBAR,CHT,40,170,40,135,150");
    TEST_ASSERT_EQUAL_STRING("", printed);
    SAME(s);
}

/* The USB task confirms, and changes nothing. Covers: RBP-008-36 */
void test_nothing_is_applied_before_the_display_task(void)
{
    State s = now();
    receive("LIGHT,60");
    loop();
    expect("LIGHT,60", NULL, 0, NULL);
    SAME(s);
    RB_Cmd_Process();
    TEST_ASSERT_EQUAL_INT(60, backlight);
}

/* Covers: RBP-008-36, RBP-008-38 */
void test_a_full_queue(void)
{
    for (int round = 0; round < 3; round++) /* also when it wraps around */
    {
        char body[16];
        for (int i = 0; i < RB_CMD_QUEUE_SIZE; i++)
        {
            printed[0] = 0;
            snprintf(body, sizeof(body), "LIGHT,%d", i);
            receive(body);
            expect(body, NULL, 0, NULL);
        }
        printed[0] = 0;
        receive("LIGHT,99");
        char want[REPLY_SIZE];
        RB_Cmd_Refuse(want, sizeof(want), "SYS", "busy");
        strcat(want, "\n");
        TEST_ASSERT_EQUAL_STRING(want, printed);
        RB_Cmd_Process();
        TEST_ASSERT_EQUAL_INT(RB_CMD_QUEUE_SIZE - 1, backlight); /* in order, and not 99 */
        RB_Cmd cmd;
        TEST_ASSERT_FALSE(take(&cmd));
        run("LIGHT,50"); /* so that the next round starts at another place */
        TEST_ASSERT_EQUAL_INT(50, backlight);
    }
}

/* ---- the hello ------------------------------------------------------------------------ */

/* Covers: RBP-008-30 */
void test_the_groups_of_each_variant(void)
{
    TEST_ASSERT_EQUAL_HEX16(0x023F, RB_Cmd_Groups_gps());
    TEST_ASSERT_EQUAL_HEX16(0x0239, RB_Cmd_Groups_mag());     /* no altimeter, no speed dial */
    TEST_ASSERT_EQUAL_HEX16(0x5001, RB_Cmd_Groups_ems());
    TEST_ASSERT_EQUAL_HEX16(0x0001, RB_Cmd_Groups_traffic());
    TEST_ASSERT_EQUAL_HEX16(0x020D, RB_Cmd_Groups_slave());
    TEST_ASSERT_EQUAL_HEX16(0x021F, RB_Cmd_Groups_usb());     /* the example of interfaces.md: no compass */
    TEST_ASSERT_EQUAL_HEX16(0x020F, RB_Cmd_Groups_usb40());   /* that board has no IMU */
    TEST_ASSERT_EQUAL_HEX16(0x0219, RB_Cmd_Groups_light());
    /* QNH is obeyed, QNHAUTO is not: so no ALTIMETER */
    TEST_ASSERT_TRUE(RB_Cmd_Obeys_nogps(RB_CMD_QNH));
    TEST_ASSERT_FALSE(RB_Cmd_Obeys_nogps(RB_CMD_QNHAUTO));
    TEST_ASSERT_EQUAL_HEX16(0x023D, RB_Cmd_Groups_nogps());
    TEST_ASSERT_EQUAL_HEX16(0x0000, RB_Cmd_Groups_off());     /* without RB_ENABLE_CMD */
    for (int id = 0; id < 64; id++)
        TEST_ASSERT_FALSE(RB_Cmd_Obeys_off((RB_CmdId)id));
}

/* What the hello announces is obeyed. Covers: RBP-008-30 */
void test_an_announced_group_is_obeyed(void)
{
    for (int id = RB_CMD_SCR; id <= RB_CMD_EMSNUM; id++)
    {
        uint16_t group = RB_Cmd_Group((RB_CmdId)id);
        if ((RB_Cmd_Groups_gps() & group) != 0)
            TEST_ASSERT_TRUE(RB_Cmd_Obeys_gps((RB_CmdId)id));
        if ((RB_Cmd_Groups_ems() & group) == 0)
            TEST_ASSERT_FALSE(RB_Cmd_Obeys_ems((RB_CmdId)id));
    }
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_each_setting_changes_its_value_and_nothing_else);
    RUN_TEST(test_the_settings_screen_follows);
    RUN_TEST(test_qnhauto_off_after_a_qnh_is_stored);
    RUN_TEST(test_a_screen_this_variant_lacks);
    RUN_TEST(test_cage_while_rotating_gives_up_and_says_why);
    RUN_TEST(test_cage_standing_still);
    RUN_TEST(test_a_calibration_no_command_asked_for_is_silent);
    RUN_TEST(test_magcal_without_a_chip);
    RUN_TEST(test_a_chip_lost_during_a_calibration_can_still_be_cancelled);
    RUN_TEST(test_magcal_accept_needs_a_finished_fit);
    RUN_TEST(test_compass_commands_keep_their_order);
    RUN_TEST(test_a_good_ground_calibration_says_that_it_waits_for_accept);
    RUN_TEST(test_an_inflight_calibration_says_how_it_ended);
    RUN_TEST(test_a_failed_calibration_says_why);
    RUN_TEST(test_a_level_calibration_speaks_after_the_rocking);
    RUN_TEST(test_a_failed_level_calibration_says_why);
    RUN_TEST(test_a_calibration_from_the_screen_speaks_too);
    RUN_TEST(test_nothing_is_said_after_a_cancel);
    RUN_TEST(test_a_cancel_that_meets_the_result);
    RUN_TEST(test_started_twice_speaks_once);
    RUN_TEST(test_magmount_clears_the_skew);
    RUN_TEST(test_hdg_all_nine_changes);
    RUN_TEST(test_hdg_gyr_without_an_attitude);
    RUN_TEST(test_hdg_a_source_this_build_lacks);
    RUN_TEST(test_hdg_stores_what_the_screen_chose_by_itself);
    RUN_TEST(test_arc_waits_for_the_next_power_on);
    RUN_TEST(test_unitspd_after_arc_keeps_the_new_dial);
    RUN_TEST(test_a_slider_after_arc_changes_only_its_value);
    RUN_TEST(test_a_slider_without_arc_is_as_it_was);
    RUN_TEST(test_back_to_defaults_forgets_the_dial_that_waits);
    RUN_TEST(test_emsbar);
    RUN_TEST(test_emsnum);
    RUN_TEST(test_a_dropped_line_is_silent);
    RUN_TEST(test_nothing_is_applied_before_the_display_task);
    RUN_TEST(test_a_full_queue);
    RUN_TEST(test_the_groups_of_each_variant);
    RUN_TEST(test_an_announced_group_is_obeyed);
    return UNITY_END();
}
