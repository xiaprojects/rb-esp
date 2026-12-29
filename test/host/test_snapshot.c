/*
 * The flight data that passes between tasks (#160): one thread writes sets of
 * linked values through the firmware's own functions, as the driver or the USB
 * task, another reads, as the display. A set with values of two writes is a
 * failure. Built with -DRB_TEST_NO_LOCK=ON (no critical sections) these fail.
 */
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>
#include "unity.h"
#include "host_stubs.h"
#include "RB02_AttitudeSnapshot.h"
#include "RB02_GUIHelpers.h"
#include "RB09_Slave.h"

IMUdata Accel, Gyro, AccelFiltered, GyroFiltered, GyroBias;
float AttitudePitch, AttitudeRoll, AttitudeYaw, AttitudeYawDegreePerSecond;
float AttitudeBalanceAlphaAerobatics, GFactor = 1.0f, QNH;
int32_t bmp280Pressure, bmp280Temperature, Altimeter, Variometer;
uint8_t Operative_Attitude, Operative_BMP280;
void getGFactor(void) {}
float unwrapAngle(float prev, float current) { return current - prev; }
uint8_t RB04_NMEA_EMS_ParseData(const uint8_t *data, uint8_t len, RB04_EMSData *emsData);

#ifdef __SANITIZE_THREAD__
#define READS 20000 /* it sees a race without the reader having to hit it */
#else
#define READS 300000
#endif
#define LINES 128

static RB02_Status status;
static atomic_int stop;
static char lines[LINES][200];

void setUp(void)
{
    memset(&status, 0, sizeof(status));
    memset(&GyroBias, 0, sizeof(GyroBias));
    atomic_store(&stop, 0);
    host_stub_set_time_us(10000000);
}
void tearDown(void) {}

static void seal(char *line)
{
    size_t len = strlen(line);
    snprintf(line + len, 200 - len, "*%02X", nmeaChecksum(line));
}

/* Reads until READS were taken and at least 100 different sets were seen */
static void run(void *(*writer)(void *), int (*read_set)(int *mixed))
{
    pthread_t thread;
    TEST_ASSERT_EQUAL_INT(0, pthread_create(&thread, NULL, writer, NULL));
    int mixed = 0, changes = 0, last = -1;
    for (int i = 0; i < READS || (changes < 100 && i < READS * 100); i++)
    {
        int n = read_set(&mixed);
        changes += n != last;
        last = n;
    }
    atomic_store(&stop, 1);
    pthread_join(thread, NULL);
    TEST_ASSERT_GREATER_OR_EQUAL_INT_MESSAGE(100, changes, "the reader never ran beside the writer");
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, mixed, "sets with values of two writes");
}

/* ---- attitude: the driver task publishes, the display task reads ----------- */

static void *attitude_writer(void *arg)
{
    for (int i = 1; !atomic_load(&stop); i = i % 1000 + 1)
    {
        IMUdata v = {i, i, i};
        AttitudePitch = AttitudeRoll = AttitudeYaw = AttitudeYawDegreePerSecond = GFactor = i;
        AttitudeBalanceAlphaAerobatics = i;
        Accel = Gyro = AccelFiltered = GyroFiltered = GyroBias = v;
        RB02_Attitude_Publish(i, i & 1);
    }
    return arg;
}

static int attitude_read(int *mixed)
{
    RB02_AttitudeSnapshot a;
    RB02_Attitude_Get(&a);
    float n = a.sampleMs;
    if (n == 0)
        return 0; /* nothing published yet */
    *mixed += a.pitch != n || a.roll != n || a.yaw != n || a.turnRate != n || a.gFactor != n || a.beta != n ||
              a.accel.x != n || a.accel.z != n || a.accelRaw.x != n || a.accelRaw.z != n || a.gyroRaw.x != n ||
              a.gyroRaw.z != n || a.gyroFiltered.x != n || a.gyroFiltered.z != n || a.gyroBias.x != n ||
              a.gyroBias.z != n || a.gyro.x != 2 * n || a.gyro.z != 2 * n || a.valid != (a.sampleMs & 1);
    return n;
}

/* Covers: rb-esp#160-10, rb-esp#160-20 */
void test_attitude_is_one_sample(void)
{
    run(attitude_writer, attitude_read);
}

/* ---- engine: the USB task parses, the display task reads ------------------- */

static void *ems_writer(void *arg)
{
    while (!atomic_load(&stop))
        for (int i = 0; i < LINES; i++)
            RB04_NMEA_EMS_ParseData((const uint8_t *)lines[i], strlen(lines[i]), &status.lastEmsData);
    return arg;
}

/* Every engine sentence carries one number, with a lost probe on the odd ones */
static int ems_read(int *mixed)
{
    RB04_EMSData e;
    RB04_EMS_TakeForDisplay(&status.lastEmsData, &e);
    if (e.emsAvailable == 0)
        return 0;
    int n = e.rpm;
    *mixed += e.manifoldPressure != n || e.oilTemperature != n || e.oilPressure != n || e.coolantTemperature != n ||
              e.outTemperature != n || e.fuelPressure != n || e.fuel1 != n || e.batteryVoltage != n * 10 ||
              RB04_EMS_AVAILABLE(e.emsAvailable, RB04_EMS_FIELD_FUEL_2) != !(n & 1);
    return n;
}

static int cylinders_read(int *mixed)
{
    RB04_EMSData e;
    RB04_EMS_TakeForDisplay(&status.lastEmsData, &e);
    if (e.chtAvailable == 0)
        return 0;
    int n = e.chtCelsius[0];
    for (int i = 1; i < RB_EMS_VERTICAL_BARS_NUMBER; i++)
        *mixed += e.chtCelsius[i] != n || e.egtCelsius[i] != n;
    return n;
}

/* Covers: rb-esp#160-30 */
void test_engine_data_is_one_sentence(void)
{
    for (int i = 0; i < LINES; i++)
    {
        int n = i + 1;
        char fuel2[8] = "";
        if (!(n & 1))
            snprintf(fuel2, sizeof(fuel2), "%d", n);
        snprintf(lines[i], 200, "$RBEMS,%d,%d,%d,%d,%d,%d,%d,%d,%s,%d.0", n, n, n, n, n, n, n, n, fuel2, n);
        seal(lines[i]);
    }
    run(ems_writer, ems_read);
}

/* Covers: rb-esp#160-30 */
void test_cylinders_are_one_sentence(void)
{
    for (int i = 0; i < LINES; i++)
    {
        int n = i + 1;
        snprintf(lines[i], 200, "$RBCYL,%d,%d,%d,%d,%d,%d,%d,%d", n, n, n, n, n, n, n, n);
        seal(lines[i]);
    }
    run(ems_writer, cylinders_read);
}

/* The age the display counts, as before #160: INOP from tick 31, and live again
 * with the first sentence. Covers: rb-esp#160-50 */
void test_engine_data_age_counts_as_before(void)
{
    static const char sentence[] = "$RBEMS,2400,24,90,60,80,15,30,40,41,13.8";
    RB04_EMSData shown;
    RB04_NMEA_EMS_ParseData((const uint8_t *)sentence, strlen(sentence), &status.lastEmsData);
    for (int tick = 1; tick <= 400; tick++)
    {
        RB04_EMS_TakeForDisplay(&status.lastEmsData, &shown);
        TEST_ASSERT_EQUAL_INT(tick > 30, shown.obsoleteData > RB04_EMS_OBSOLETE_TICKS);
        TEST_ASSERT_EQUAL_UINT16(2400, shown.rpm);
    }
    RB04_NMEA_EMS_ParseData((const uint8_t *)sentence, strlen(sentence), &status.lastEmsData);
    RB04_EMS_TakeForDisplay(&status.lastEmsData, &shown);
    TEST_ASSERT_EQUAL_UINT8(1, shown.obsoleteData);
}

/* ---- RB-09: the USB task parses, the driver task reads --------------------- */

static void *slave_writer(void *arg)
{
    while (!atomic_load(&stop))
        for (int i = 0; i < LINES; i++)
            RB09_Slave_ParseData((const uint8_t *)lines[i], strlen(lines[i]), &status.slaveData);
    return arg;
}

static int slave_attitude_read(int *mixed)
{
    RB09_Slave_Loop(&status);
    if (!Operative_Attitude)
        return 0;
    RB02_AttitudeSnapshot a;
    RB02_Attitude_Get(&a);
    float n = a.roll;
    *mixed += !a.valid || a.pitch != n || a.yaw != n || a.turnRate != n || a.gyro.x != n || a.gyro.z != n ||
              a.accel.x != a.accel.y || a.accel.y != a.accel.z || (int)(a.accel.x * 10 + 0.5f) != (int)n % 100;
    return n;
}

/* Covers: rb-esp#160-30 */
void test_master_attitude_is_one_sentence(void)
{
    for (int i = 0; i < LINES; i++)
    {
        int n = i + 1, g = n % 100;
        snprintf(lines[i], 200, "$RBATT,%d,%d,%d,%d.%d,%d.%d,%d.%d,%d,%d,%d,0,0,0,,,,,0.04,%d", n, n, n, g / 10, g % 10,
                 g / 10, g % 10, g / 10, g % 10, n, n, n, n);
        seal(lines[i]);
    }
    run(slave_writer, slave_attitude_read);
}

/* The odd ones have no air speed: a 0 shown is one sentence's flag with another's value */
static int slave_air_read(int *mixed)
{
    int kmh10 = -1;
    if (!RB09_Slave_AirspeedKmh10(&status.slaveData, &kmh10))
        return 0;
    *mixed += kmh10 == 0; /* 0 is only sent with an empty field */
    return kmh10;
}

/* Covers: rb-esp#160-30 */
void test_master_air_speed_is_one_sentence(void)
{
    for (int i = 0; i < LINES; i++)
    {
        int n = i + 1;
        if (n & 1)
            snprintf(lines[i], 200, "$RBAIR,29.921,29.92,15.0,500,,,");
        else
            snprintf(lines[i], 200, "$RBAIR,29.921,29.92,15.0,500,%d,,", n);
        seal(lines[i]);
    }
    run(slave_writer, slave_air_read);
}

static void *compass_writer(void *arg)
{
    while (!atomic_load(&stop))
        for (int i = 0; i < LINES; i++)
            RB09_Remote_ParseCompass((const uint8_t *)lines[i], strlen(lines[i]), &status.remoteCompass);
    return arg;
}

static int compass_read(int *mixed)
{
    float heading = 0;
    if (!RB09_Remote_CompassHeading(&status.remoteCompass, 10000000, &heading))
        return 0;
    *mixed += heading == 0;
    return heading;
}

/* Covers: rb-esp#160-30 */
void test_master_compass_is_one_sentence(void)
{
    for (int i = 0; i < LINES; i++)
    {
        int n = i + 1;
        if (n & 1)
            snprintf(lines[i], 200, "$RBATT,1,1,1,0,0,1,0,0,0,0,0,0,,,,,0.04,0");
        else
            snprintf(lines[i], 200, "$RBATT,1,1,1,0,0,1,0,0,0,0,0,0,20,1,40,%d,0.04,0", n);
        seal(lines[i]);
    }
    run(compass_writer, compass_read);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_attitude_is_one_sample);
    RUN_TEST(test_engine_data_is_one_sentence);
    RUN_TEST(test_cylinders_are_one_sentence);
    RUN_TEST(test_engine_data_age_counts_as_before);
    RUN_TEST(test_master_attitude_is_one_sentence);
    RUN_TEST(test_master_air_speed_is_one_sentence);
    RUN_TEST(test_master_compass_is_one_sentence);
    return UNITY_END();
}
